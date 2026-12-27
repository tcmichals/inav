// @impl [SPEC-IR-04] docs/SPECIFICATION.md
/* SPDX-License-Identifier: GPL-3.0-or-later
 * Comparison build (-DINAV_OWN_SCHEDULER=ON): INAV's scheduler.c decides what runs. Packets only leave their data here.
 * Used to show that the AbstractX scheduler does not change how INAV flies. Never for the aircraft. */
#include "platform.h"
#include "scheduler/scheduler.h"
#include "drivers/time.h"
#include "inav_port.h"
int port_task_index(port_task_t t) { return -1 - (int)t; }
int port_task_count(void) { return 0; }                       /* no coroutine per task */
bool port_task_enabled(int i) { (void)i; return false; }
uint32_t port_task_period_us(int i) { (void)i; return 1000000; }
uint64_t port_task_last_run_us(int i) { (void)i; return micros(); }
uint64_t port_micros(void) { return micros(); }
uint32_t port_pid_divider(void) { return 1; }
bool port_looptime_changed(void) { return false; }
void port_realtime_callbacks(void) {}
void port_run_task(int i) { (void)i; }
uint32_t port_tasks_run(void) { return 0; }
/* called by INAV's main loop before each scheduler() */
void __real_serialProxyProcess(void);
void __wrap_serialProxyProcess(void) { __real_serialProxyProcess(); abx_run_once(); }
const char *port_task_name(int i) { (void)i; return ""; }
