/* SPDX-License-Identifier: GPL-3.0-or-later
 * @impl [SPEC-IR-12] docs/SPECIFICATION.md
 * In flight a ground station may look, not touch. INAV itself obeys most messages while armed: one that moved the range of the arm switch
 * stopped the motors in the air, another one changed the time between two control steps. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "platform.h"
#include "config/parameter_group.h"
#include "fc/cli.h"
#include "fc/config.h"
#include "fc/fc_msp.h"
#include "fc/runtime_config.h"
#include "io/serial.h"
#include "msp/msp.h"
#include "msp/msp_protocol.h"
#include "inav_port.h"

/* Every question that INAV answers without changing anything: all of mspFcProcessOutCommand(), and the reading half of
 * mspFCProcessInOutCommand(). A message that a new INAV adds is refused in flight until it is written here. */
static bool onlyReads(uint16_t what)
{
    switch (what) {
    case MSP_API_VERSION: case MSP_FC_VARIANT: case MSP_FC_VERSION: case MSP_BOARD_INFO: case MSP_BUILD_INFO: case MSP_SENSOR_STATUS:
    case MSP_ACTIVEBOXES: case MSP_STATUS_EX: case MSP_STATUS: case MSP2_INAV_STATUS: case MSP_RAW_IMU: case MSP_SERVO: case MSP_SERVO_CONFIGURATIONS:
    case MSP2_INAV_SERVO_CONFIG: case MSP_SERVO_MIX_RULES: case MSP2_INAV_SERVO_MIXER: case MSP2_INAV_LOGIC_CONDITIONS:
    case MSP2_INAV_LOGIC_CONDITIONS_STATUS: case MSP2_INAV_LOGIC_CONDITIONS_CONFIGURED: case MSP2_INAV_GVAR_STATUS: case MSP2_INAV_PROGRAMMING_PID:
    case MSP2_INAV_PROGRAMMING_PID_STATUS: case MSP2_COMMON_MOTOR_MIXER: case MSP_MOTOR: case MSP_RC: case MSP_ATTITUDE: case MSP_ALTITUDE:
    case MSP2_INAV_FULL_LOCAL_POSE: case MSP_SONAR_ALTITUDE: case MSP2_INAV_OPTICAL_FLOW: case MSP_ANALOG: case MSP2_INAV_ANALOG:
    case MSP2_INAV_GET_LINK_STATS: case MSP_LOOP_TIME: case MSP_RC_TUNING: case MSP2_INAV_RATE_PROFILE: case MSP2_PID: case MSP_PIDNAMES:
    case MSP_MODE_RANGES: case MSP_ADJUSTMENT_RANGES: case MSP_BOXNAMES: case MSP_BOXIDS: case MSP_MISC: case MSP2_INAV_MISC: case MSP2_INAV_MISC2:
    case MSP2_INAV_BATTERY_CONFIG: case MSP_RAW_GPS: case MSP_COMP_GPS: case MSP_NAV_STATUS: case MSP_GPSSVINFO: case MSP_GPSSTATISTICS:
    case MSP2_ADSB_VEHICLE_LIST: case MSP_DEBUG: case MSP2_INAV_DEBUG: case MSP_UID: case MSP_FEATURE: case MSP_BOARD_ALIGNMENT:
    case MSP_VOLTAGE_METER_CONFIG: case MSP_CURRENT_METER_CONFIG: case MSP_MIXER: case MSP_RX_CONFIG: case MSP_FAILSAFE_CONFIG: case MSP_RSSI_CONFIG:
    case MSP_RX_MAP: case MSP2_COMMON_SERIAL_CONFIG: case MSP_LED_COLORS: case MSP_LED_STRIP_CONFIG: case MSP2_INAV_LED_STRIP_CONFIG_EX:
    case MSP_LED_STRIP_MODECOLOR: case MSP_DATAFLASH_SUMMARY: case MSP_BLACKBOX_CONFIG: case MSP2_BLACKBOX_CONFIG: case MSP_SDCARD_SUMMARY:
    case MSP_BATTERY_STATE: case MSP_OSD_CONFIG: case MSP_3D: case MSP_RC_DEADBAND: case MSP_SENSOR_ALIGNMENT: case MSP_ADVANCED_CONFIG:
    case MSP_FILTER_CONFIG: case MSP_PID_ADVANCED: case MSP_INAV_PID: case MSP_SENSOR_CONFIG: case MSP_NAV_POSHOLD: case MSP_RTH_AND_LAND_CONFIG:
    case MSP_FW_CONFIG: case MSP_CALIBRATION_DATA: case MSP_POSITION_ESTIMATION_CONFIG: case MSP_WP_GETINFO: case MSP_TX_INFO: case MSP_RTC:
    case MSP_VTX_CONFIG: case MSP_NAME: case MSP2_COMMON_TZ: case MSP2_INAV_AIR_SPEED: case MSP2_INAV_WIND: case MSP2_INAV_MIXER:
    case MSP2_INAV_OSD_ALARMS: case MSP2_INAV_OSD_PREFERENCES: case MSP2_INAV_OUTPUT_MAPPING: case MSP2_INAV_OUTPUT_MAPPING_EXT:
    case MSP2_INAV_OUTPUT_MAPPING_EXT2: case MSP2_INAV_MC_BRAKING: case MSP2_INAV_TEMP_SENSOR_CONFIG: case MSP2_INAV_TEMPERATURES:
    case MSP2_INAV_ESC_RPM: case MSP2_INAV_ESC_TELEM: case MSP2_INAV_EZ_TUNE: case MSP2_INAV_RATE_DYNAMICS: case MSP2_INAV_CUSTOM_OSD_ELEMENTS:
    case MSP2_COMMON_GET_RADAR_GPS:
    case MSP_WP: case MSP_DATAFLASH_READ: case MSP2_COMMON_SETTING: case MSP2_COMMON_SETTING_INFO: case MSP2_COMMON_PG_LIST:
    case MSP2_INAV_OSD_LAYOUTS: case MSP2_INAV_LOGIC_CONDITIONS_SINGLE: case MSP2_INAV_CUSTOM_OSD_ELEMENT: case MSP2_INAV_SAFEHOME:
    case MSP2_INAV_FW_APPROACH: case MSP2_INAV_GEOZONE: case MSP2_INAV_GEOZONE_VERTEX: case MSP2_INAV_TIMER_OUTPUT_MODE:
        return true;
    default:
        return false;
    }
}

// @from inav fc/fc_msp.c: mspFcProcessCommand | different [SPEC-IR-12]: while armed only questions pass; INAV's function does the rest
mspResult_e __real_mspFcProcessCommand(mspPacket_t *cmd, mspPacket_t *reply, mspPostProcessFnPtr *after);
mspResult_e __wrap_mspFcProcessCommand(mspPacket_t *cmd, mspPacket_t *reply, mspPostProcessFnPtr *after)
{
    const uint16_t what = (uint16_t)cmd->cmd;
    /* MSP_SIMULATOR takes sensors and motors away. Passthrough gives the port away and never comes back; there is nothing behind it here. */
    if (what == MSP_SIMULATOR || what == MSP_SET_PASSTHROUGH || (ARMING_FLAG(ARMED) && !onlyReads(what))) {
        reply->cmd = cmd->cmd;
        reply->flags = cmd->flags;
        reply->result = (cmd->flags & MSP_FLAG_DONT_REPLY) ? MSP_RESULT_NO_REPLY : MSP_RESULT_ERROR;
        return reply->result;
    }
    return __real_mspFcProcessCommand(cmd, reply, after);
}

// @from inav fc/cli.c: cliEnter | different [SPEC-IR-12]: not while armed; INAV looks when '#' comes, and opens the console 100 ms later
void __real_cliEnter(serialPort_t *port);
void __wrap_cliEnter(serialPort_t *port) { if (!ARMING_FLAG(ARMED)) __real_cliEnter(port); }

// @from inav io/serial.c: serialPassthrough | dropped [SPEC-IR-12]: a loop without end; the console's command would stop the flight thread too
void __wrap_serialPassthrough(serialPort_t *left, serialPort_t *right, serialConsumer *leftC, serialConsumer *rightC)
{
    (void)left; (void)right; (void)leftC; (void)rightC;
    fprintf(stderr, "passthrough is not possible\n");
}
// @from inav target/SITL/target.c: systemResetToBootloader | different [SPEC-IR-12]: no boot loader here; INAV's version ends the program, this one starts it again
void __wrap_systemReset(void);
void __wrap_systemResetToBootloader(void) { __wrap_systemReset(); }

// @from inav target/SITL/sim/xplane.c: simXPlaneInit, simXPlaneClose | dropped [SPEC-IR-14]: it would feed INAV with a simulator's data
// @from inav target/SITL/sim/realFlight.c: simRealFlightInit, simRealFlightClose | dropped [SPEC-IR-14]: the same
static bool noSimulator(void) { fprintf(stderr, "--sim: this program flies an aircraft, it has no connection to a simulator\n"); exit(1); }
bool simXPlaneInit(char *ip, int port, uint8_t *mapping, uint8_t count, bool imu) { (void)ip; (void)port; (void)mapping; (void)count; (void)imu; return noSimulator(); }
bool simRealFlightInit(char *ip, uint8_t *mapping, uint8_t count, bool imu) { (void)ip; (void)mapping; (void)count; (void)imu; return noSimulator(); }
void simXPlaneClose(void) {}
void simRealFlightClose(void) {}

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
