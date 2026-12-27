/* SPDX-License-Identifier: GPL-3.0-or-later
 * @impl [SPEC-IR-23] docs/SPECIFICATION.md
 * INAV's blackbox bytes go into the recording of INAV_TRACE instead of a file: INAV's Linux build writes that file on the flight thread.
 * INAV makes the bytes and decides when to log; only its device "FILE" is replaced, through the linker (--wrap). */
// @from inav blackbox/blackbox_io.c: blackboxWrite, blackboxPrint, blackboxDeviceFlush, blackboxDeviceFlushForce, blackboxDeviceOpen, blackboxDeviceClose, isBlackboxDeviceWorking, blackboxReplenishHeaderBudget | different [SPEC-IR-23]: device FILE goes into the recording
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "platform.h"
#include "blackbox/blackbox.h"
#include "blackbox/blackbox_io.h"
#include "common/maths.h"
#include "drivers/time.h"
#include "inav_port.h"

void __real_blackboxWrite(uint8_t value);
int __real_blackboxPrint(const char *s);
void __real_blackboxDeviceFlush(void);
bool __real_blackboxDeviceFlushForce(void);
bool __real_blackboxDeviceOpen(void);
void __real_blackboxDeviceClose(void);
bool __real_isBlackboxDeviceWorking(void);
void __real_blackboxReplenishHeaderBudget(void);

static uint8_t part[ABX_BLACKBOX_PART];
static int used;
static uint32_t offset;                  /* of part[0] in this log. It counts lost bytes too, so a reader sees where they are missing */
static uint16_t logNumber;
static bool isOpen;
static timeMs_t firstByteAt;

static bool ours(void) { return blackboxConfig()->device == BLACKBOX_DEVICE_FILE; }
/* For a test: INAV writes its own file as well, to compare */
static bool both(void)
{
    static int is = -1;
    if (is < 0) is = sim_enabled() && getenv("INAV_SIM_BLACKBOX_BOTH") != NULL;
    return is;
}
static void handOver(void)
{
    if (!used) return;
    abx_blackbox(logNumber, offset, part, used);
    offset += used;
    used = 0;
}
/* Before the program ends */
void port_blackbox_finish(void) { handOver(); }

void __wrap_blackboxWrite(uint8_t value)
{
    if (!ours() || both()) __real_blackboxWrite(value);
    if (!ours()) return;
    if (!used) firstByteAt = millis();
    part[used++] = value;
    if (used == ABX_BLACKBOX_PART) handOver();
}
int __wrap_blackboxPrint(const char *s)
{
    if (!ours()) return __real_blackboxPrint(s);
    const int length = strlen(s);
    for (int i = 0; i < length; i++) __wrap_blackboxWrite(s[i]);
    return length;
}
void __wrap_blackboxDeviceFlush(void)
{
    if (!ours()) { __real_blackboxDeviceFlush(); return; }
    if (used && millis() - firstByteAt >= 100) handOver();       /* a crash loses no more than this */
}
bool __wrap_blackboxDeviceFlushForce(void)
{
    if (!ours()) return __real_blackboxDeviceFlushForce();
    handOver();
    return !both() || __real_blackboxDeviceFlushForce();
}
bool __wrap_blackboxDeviceOpen(void)
{
    if (!ours()) return __real_blackboxDeviceOpen();
    if (!abx_recording()) return false;                          /* no recording: INAV flies without a blackbox */
    if (both() && !__real_blackboxDeviceOpen()) return false;
    logNumber++;
    offset = 0;
    used = 0;
    isOpen = true;
    return true;
}
void __wrap_blackboxDeviceClose(void)
{
    if (!ours()) { __real_blackboxDeviceClose(); return; }
    handOver();
    isOpen = false;
    if (both()) __real_blackboxDeviceClose();
}
bool __wrap_isBlackboxDeviceWorking(void) { return ours() ? isOpen : __real_isBlackboxDeviceWorking(); }
void __wrap_blackboxReplenishHeaderBudget(void)
{
    if (!ours()) { __real_blackboxReplenishHeaderBudget(); return; }
    blackboxHeaderBudget = MIN(blackboxHeaderBudget + BLACKBOX_TARGET_HEADER_BUDGET_PER_ITERATION, BLACKBOX_MAX_ACCUMULATED_HEADER_BUDGET);
}
