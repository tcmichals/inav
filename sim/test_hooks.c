// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-14] docs/SPECIFICATION.md
/* What the simulated flights change or ask inside INAV. Only in the simulator build: the program for the aircraft has none of it
 * (checked by test/aircraft_program.py). */
#include <math.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include "platform.h"
#include "blackbox/blackbox.h"
#include "blackbox/blackbox_io.h"
#include "common/axis.h"
#include "common/maths.h"
#include "config/feature.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/adc.h"
#include "drivers/compass/compass.h"
#include "drivers/time.h"
#include "fc/config.h"
#include "fc/fc_msp.h"
#include "msp/msp.h"
#include "msp/msp_protocol.h"
#include "fc/fc_core.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fc/settings.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/mixer_profile.h"
#include "io/gps.h"
#include "io/gps_private.h"
#include "io/serial.h"
#include "navigation/navigation.h"
#include "navigation/navigation_private.h"
#include "rx/rx.h"
#include "rx/sim.h"
#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"
#include "inav_port.h"
#include <stdio.h>
#include <stdlib.h>
#include "config/parameter_group.h"
#include "fc/cli.h"

/* Settings that INAV accepts and that must not reach the motors, for a test */
void port_sim_bad_settings(void)
{
    featureSet(FEATURE_REVERSIBLE_MOTORS);
    gyroConfigMutable()->looptime = 0;
}
/* What a pilot would set after calibration and a hover: values of the simulated aircraft. */
void port_sim_settings(int throttle)
{
    accelerometerConfigMutable()->accZero.raw[X] = 1;    /* the simulated accelerometer has this offset */
    compassConfigMutable()->magZero.raw[X] = 1;          /* calibrated: not the default */
    compassConfigMutable()->mag_align = CW0_DEG;         /* INAV assumes 270 deg flipped unless told; the real mounting is open */
    batteryProfilesMutable(0)->nav.mc.hover_throttle = 1390;
    batteryProfilesMutable(0)->failsafe_throttle = throttle;
}
void port_sim_lands_in_failsafe(void) { failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING; }
/* One thing a new aircraft has not been given yet, for a test; true: given */
void port_sim_prepared(bool compass, bool accelerometer, int failsafe_throttle)
{
    compassConfigMutable()->magZero.raw[X] = compass;
    accelerometerConfigMutable()->accZero.raw[X] = accelerometer;
    accSetCalibrationValues();                           /* INAV looks at this one only when it loads the settings */
    batteryProfilesMutable(0)->failsafe_throttle = failsafe_throttle;
}
/* Every gyro filter this build has, so that one flight goes through all of them. */
void port_sim_all_filters(void)
{
    gyroConfigMutable()->gyroLuluEnabled = true;
    gyroConfigMutable()->gyroFilterMode = GYRO_FILTER_MODE_DYNAMIC;
}

/* The throttle rises as the voltage falls: one of INAV's options, for a test */
void port_sim_throttle_compensation(void) { featureSet(FEATURE_THR_VBAT_COMP); }
bool port_sim_throttle_compensated(void) { return feature(FEATURE_THR_VBAT_COMP); }

/* A message from a ground station, for a test in flight; true: INAV obeyed */
bool port_sim_message(int what, const uint8_t *data, int size)
{
    static uint8_t in[64], out[8192];
    memcpy(in, data, size);
    mspPacket_t cmd = { .buf = { .ptr = in, .end = in + size }, .cmd = what };
    mspPacket_t reply = { .buf = { .ptr = out, .end = out + sizeof out } };
    mspPostProcessFnPtr after = NULL;
    return mspFcProcessCommand(&cmd, &reply, &after) == MSP_RESULT_ACK;
}
/* What INAV does with the motors before it starts again */
void port_sim_stop_motors(void) { stopMotors(); }
/* INAV opens its console now, for a test; true: it is open */
bool port_sim_console(void)
{
    cliEnter(findSerialPortUsageByIdentifier(SERIAL_PORT_USART1)->serialPort);
    return cliMode;
}
/* A sum over all settings in memory */
uint32_t port_sim_settings_sum(void)
{
    uint32_t sum = 2166136261u;
    PG_FOREACH(reg) for (int i = 0; i < pgSize(reg) * (pgIsSystem(reg) ? 1 : MAX_PROFILE_COUNT); i++) sum = (sum ^ reg->address[i]) * 16777619u;
    return sum;
}
