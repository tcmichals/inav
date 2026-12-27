/* SPDX-License-Identifier: GPL-3.0-or-later
 * @impl [SPEC-IR-02] [SPEC-IR-12] [SPEC-IR-13] docs/SPECIFICATION.md
 * INAV-side half of the adapter ([SPEC-FLIGHT-17]). The __wrap_ functions stand in for INAV's simulated drivers through the
 * linker (--wrap), so INAV's files stay as they are. Unlike those, these report "no new data" when there is none. */
// @from inav target/SITL/config.c: targetConfiguration | different [SPEC-IR-02]: our settings
// @from inav drivers/accgyro/accgyro_fake.c: fakeGyroDetect, fakeAccDetect | different [SPEC-IR-02]: values come from IMU packets
// @from inav drivers/compass/compass_fake.c: fakeMagDetect | different [SPEC-IR-02]: values come from compass packets
// @from inav io/gps_fake.c: gpsFakeHandle | different [SPEC-IR-02]: values come from GPS packets
// @from inav flight/mixer.c: writeMotors | different [SPEC-IR-02]: scales motor[] to DShot and sends a packet; INAV's Linux version is empty
// @from inav target/SITL/target.c: lockMainPID | different [SPEC-IR-02]: always true, one thread runs everything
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

uint32_t port_tasks_run(void);

/* ---- IMU: ICM-42688-P counts, +-2000 deg/s and +-16 g ---- */
static int16_t gyroRaw[3], accRaw[3];
static bool imuSeen, gyroFresh;
void port_imu(const int16_t g[3], const int16_t a[3])
{
    memcpy(gyroRaw, g, sizeof gyroRaw);
    memcpy(accRaw, a, sizeof accRaw);
    imuSeen = gyroFresh = true;
}
static void gyroInitFn(gyroDev_t *d) { UNUSED(d); }
static bool gyroStatusFn(gyroDev_t *d) { UNUSED(d); return true; }
static bool gyroTempFn(gyroDev_t *d, int16_t *t) { UNUSED(d); UNUSED(t); return false; }
static bool gyroReadFn(gyroDev_t *d)
{
    if (!gyroFresh) return false;
    gyroFresh = false;
    for (int i = 0; i < 3; i++) d->gyroADCRaw[i] = gyroRaw[i];
    return true;
}
bool __wrap_fakeGyroDetect(gyroDev_t *d)
{
    d->initFn = gyroInitFn;
    d->intStatusFn = gyroStatusFn;
    d->readFn = gyroReadFn;
    d->temperatureFn = gyroTempFn;
    d->scale = 1.0f / 16.4f;
    d->gyroAlign = ALIGN_DEFAULT;
    return true;
}
static void accInitFn(accDev_t *d) { d->acc_1G = 2048; }
static bool accReadFn(accDev_t *d)
{
    if (!imuSeen) return false;
    for (int i = 0; i < 3; i++) d->ADCRaw[i] = accRaw[i];
    return true;
}
bool __wrap_fakeAccDetect(accDev_t *d)
{
    d->initFn = accInitFn;
    d->readFn = accReadFn;
    d->accAlign = ALIGN_DEFAULT;
    return true;
}

/* ---- compass ---- */
static int16_t magRaw[3];
static bool magFresh;
void port_mag(const int16_t f[3]) { memcpy(magRaw, f, sizeof magRaw); magFresh = true; }
static bool magInitFn(magDev_t *d) { UNUSED(d); return true; }
static bool magReadFn(magDev_t *d)
{
    if (!magFresh) return false;
    magFresh = false;
    for (int i = 0; i < 3; i++) d->magADCRaw[i] = magRaw[i];
    return true;
}
bool __wrap_fakeMagDetect(magDev_t *d) { d->init = magInitFn; d->read = magReadFn; return true; }

/* An axis whose value stands still: INAV says "hardware failure" and does not arm. In flight nothing changes ([SPEC-IR-24]). */
// @from inav sensors/diagnostics.c: isHardwareHealthy | different [SPEC-IR-24]: also false for a dead IMU axis
static bool imuAxisDead;
void port_imu_axis_dead(bool dead) { imuAxisDead = dead; }
bool __real_isHardwareHealthy(void);
bool __wrap_isHardwareHealthy(void) { return !imuAxisDead && __real_isHardwareHealthy(); }

/* INAV's Linux build calls every compass calibrated. This is the check of INAV's other builds: never calibrated means default values. */
// @from inav sensors/compass.c: compassUpdate | different [SPEC-IR-22]: INAV's function runs, then its own calibration check is put back
void __real_compassUpdate(timeUs_t now);
void __wrap_compassUpdate(timeUs_t now)
{
    __real_compassUpdate(now);
    const compassConfig_t *c = compassConfig();
    bool never = true;
    for (int i = 0; i < 3; i++) never = never && c->magZero.raw[i] == 0 && c->magGain[i] == 1024;
    if (never) DISABLE_STATE(COMPASS_CALIBRATED);
    else ENABLE_STATE(COMPASS_CALIBRATED);
}

/* ---- GPS ---- */
static bool gpsFresh;
void port_gps(const port_gps_t *g)
{
    gpsSolDRV.fixType = g->fix >= 3 ? GPS_FIX_3D : g->fix == 2 ? GPS_FIX_2D : GPS_NO_FIX;
    gpsSolDRV.numSat = g->sats;
    gpsSolDRV.llh.lat = g->lat_1e7;
    gpsSolDRV.llh.lon = g->lon_1e7;
    gpsSolDRV.llh.alt = g->alt_cm;
    memcpy(gpsSolDRV.velNED, g->vel_ned_cms, sizeof gpsSolDRV.velNED);
    gpsSolDRV.groundSpeed = g->ground_speed_cms;
    gpsSolDRV.groundCourse = g->course_decideg;
    gpsSolDRV.hdop = g->hdop;
    gpsSolDRV.eph = g->eph_cm;
    gpsSolDRV.epv = g->epv_cm;
    gpsSolDRV.flags.validVelNE = gpsSolDRV.flags.validVelD = true;
    gpsSolDRV.flags.validEPE = g->eph_cm && g->epv_cm;
    gpsFresh = true;
}
void __wrap_gpsFakeHandle(void)
{
    if (!gpsFresh) return;            /* no solution: INAV's own timeout runs */
    gpsFresh = false;
    gpsProcessNewDriverData();
    gpsProcessNewSolutionData(false);
}

/* ---- battery: the power board's two analog signals, through a converter ([SPEC-IR-31]). INAV's own scales and filters do the rest. ---- */
// @from inav drivers/adc.c: adcGetChannel | different [SPEC-IR-31]: values come from battery packets, 0 when they stop
// @from inav sensors/battery.c: calculateThrottleCompensationFactor | different [SPEC-IR-31]: 1 without a battery reading; INAV divides by the voltage
static uint16_t batteryMv[2];
static timeUs_t batteryAt;
bool port_battery(uint16_t voltage_mv, uint16_t current_mv)
{
    if (voltage_mv > 3300 || current_mv > 3300) return false;   /* more than the power board can give */
    batteryMv[0] = voltage_mv;
    batteryMv[1] = current_mv;
    batteryAt = micros();
    return true;
}
uint16_t __wrap_adcGetChannel(uint8_t function)
{
    if ((function != ADC_BATTERY && function != ADC_CURRENT) || batteryAt == 0 || micros() - batteryAt > 500000) return 0;
    return batteryMv[function == ADC_CURRENT] * 0xFFF / 3300;    /* as INAV's 12-bit converter counts */
}
float __real_calculateThrottleCompensationFactor(void);
float __wrap_calculateThrottleCompensationFactor(void)
{
    return getBatteryState() == BATTERY_NOT_PRESENT || getBatterySagCompensatedVoltage() == 0 ? 1.0f : __real_calculateThrottleCompensationFactor();
}

/* ---- RC ---- */
void port_rc(const uint16_t *us, int count) { rxSimSetChannelValue((uint16_t *)us, count); }

/* INAV's default failsafe_throttle, 1000, stops the motors in the air when RC and height are lost. INAV arms with it; this program does not.
 * Shown like INAV's other wrong settings, and taken back only if we said it and INAV has no wrong setting of its own. */
static void refuseDeadlyFailsafe(void)
{
    static bool refused;
    const bool deadly = currentBatteryProfile->failsafe_throttle <= getThrottleIdleValue();
    if (deadly && !ARMING_FLAG(ARMED)) ENABLE_ARMING_FLAG(ARMING_DISABLED_INVALID_SETTING);
    else if (refused && !deadly && settingsValidate(NULL)) DISABLE_ARMING_FLAG(ARMING_DISABLED_INVALID_SETTING);
    refused = deadly;
}

/* ---- motors: INAV's own DShot scaling (flight/mixer.c, not compiled for Linux) ---- */
void __real_writeMotors(void);
void __wrap_writeMotors(void)
{
    __real_writeMotors();
    refuseDeadlyFailsafe();                              /* every control step, also while disarmed */
    uint16_t out[4] = { 0 };
    if (feature(FEATURE_REVERSIBLE_MOTORS)) { abx_motors(out, 4); return; }   /* its idle value would spin them; see validateAndFixTargetConfig() */
    const int idle = getThrottleIdleValue(), low = motorConfig()->mincommand, high = getMaxThrottle();
    for (int i = 0; i < 4 && i < getMotorCount(); i++) {
        if (motor[i] >= idle) out[i] = constrain((int)scaleRangef(motor[i], low, high, DSHOT_MIN_THROTTLE, DSHOT_MAX_THROTTLE), DSHOT_MIN_THROTTLE, DSHOT_MAX_THROTTLE);
    }
    abx_motors(out, 4);
}
/* INAV's Linux build lets a desktop simulator hold this lock; nobody holds it here. */
bool __wrap_lockMainPID(void) { return true; }

void port_disarm_no_imu(void) { if (ARMING_FLAG(ARMED)) disarm(DISARM_FAILSAFE); }

/* ---- settings of this aircraft: replaces target/SITL/config.c ---- */
static void mode(int slot, boxId_e box, int aux, int from, int to)
{
    modeActivationCondition_t *m = modeActivationConditionsMutable(slot);
    m->modeId = box;
    m->auxChannelIndex = aux;
    m->range.startStep = CHANNEL_VALUE_TO_STEP(from);
    m->range.endStep = CHANNEL_VALUE_TO_STEP(to);
}
void targetConfiguration(void)
{
    serialConfigMutable()->portConfigs[1].functionMask = FUNCTION_MSP;
    serialConfigMutable()->portConfigs[1].msp_baudrateIndex = BAUD_57600;
    featureClear(FEATURE_OSD);
    featureSet(FEATURE_VBAT | FEATURE_CURRENT_METER);
    batteryMetersConfigMutable()->voltage.scale = 2100;  /* Matek FCHUB-12S V2: divider 1:21, 7.5 mV per ampere (its manual) */
    batteryMetersConfigMutable()->current.scale = 75;
    featureSet(FEATURE_GPS);
    featureSet(FEATURE_BLACKBOX);                        /* into the recording, when there is one ([SPEC-IR-23]) */
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_FILE;
    rxConfigMutable()->receiverType = RX_TYPE_SIM;       /* channels come from port_rc() */
    gpsConfigMutable()->provider = GPS_FAKE;             /* solutions come from port_gps() */
    barometerConfigMutable()->baro_hardware = BARO_NONE;
    /* roll, pitch, yaw as INAV's quad X preset: 1 rear right, 2 front right, 3 rear left, 4 front left */
    static const motorMixer_t quadX[4] = { {1, -1, 1, -1}, {1, -1, -1, 1}, {1, 1, 1, 1}, {1, 1, -1, -1} };
    for (int i = 0; i < 4; i++) *primaryMotorMixerMutable(i) = quadX[i];
    /* channel 5: arm. channel 6: low angle, middle position hold, high return home */
    mode(0, BOXARM, 0, 1700, 2100);
    mode(1, BOXANGLE, 1, 900, 2100);
    mode(2, BOXNAVPOSHOLD, 1, 1300, 1700);
    mode(3, BOXNAVRTH, 1, 1700, 2100);
    if (sim_enabled()) sim_settings_hook();
}
/* INAV calls this each time it loads the settings: what this program can not fly with is put right ([SPEC-IR-13]) */
void validateAndFixTargetConfig(void)
{
    featureClear(FEATURE_REVERSIBLE_MOTORS);             /* only INAV's normal motor scaling is carried over */
    const int step = 250;                                /* the control loop runs on IMU packets, one every 250 us; INAV accepts even 0 */
    gyroConfigMutable()->looptime = constrain((gyroConfig()->looptime + step / 2) / step * step, step, 4000);
}
/* Settings that INAV accepts and that must not reach the motors, for a test */
void port_sim_bad_settings(void)
{
    featureSet(FEATURE_REVERSIBLE_MOTORS);
    gyroConfigMutable()->looptime = 0;
}
/* What a pilot would set after calibration and a hover: values of the simulated aircraft. */
void port_sim_settings(int procedure, int throttle)
{
    accelerometerConfigMutable()->accZero.raw[X] = 1;    /* the simulated accelerometer has this offset */
    compassConfigMutable()->magZero.raw[X] = 1;          /* calibrated: not the default */
    compassConfigMutable()->mag_align = CW0_DEG;         /* INAV assumes 270 deg flipped unless told; the real mounting is open */
    batteryProfilesMutable(0)->nav.mc.hover_throttle = 1390;
    batteryProfilesMutable(0)->failsafe_throttle = throttle;
    failsafeConfigMutable()->failsafe_procedure = procedure;
}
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

void port_status(port_status_t *s)
{
    memset(s, 0, sizeof *s);
    s->armed = ARMING_FLAG(ARMED);
    s->failsafe = FLIGHT_MODE(FAILSAFE_MODE);
    s->rth = FLIGHT_MODE(NAV_RTH_MODE);
    s->poshold = FLIGHT_MODE(NAV_POSHOLD_MODE);
    s->emergency_landing = navigationIsExecutingAnEmergencyLanding();
    s->gps_fix = STATE(GPS_FIX);
    s->mag_ok = compassIsHealthy();
    s->height_ok = posControl.flags.estAltStatus >= EST_USABLE;
    s->position_ok = posControl.flags.estPosStatus >= EST_USABLE;
    s->arming_flags = armingFlags;
    s->tasks_run = port_tasks_run();
    s->roll_deg = attitude.values.roll / 10.0f;
    s->pitch_deg = attitude.values.pitch / 10.0f;
    s->heading_deg = attitude.values.yaw / 10.0f;
    for (int i = 0; i < 3; i++) s->pos_neu_cm[i] = getEstimatedActualPosition(i);
    s->battery_volt = getBatteryVoltage() / 100.0f;
    s->battery_ampere = getAmperage() / 100.0f;
    s->battery_mah = getMAhDrawn();
    s->battery_cells = getBatteryCellCount();
    s->battery = (port_battery_state_t)getBatteryState();
}

/* ---- ground station ----
 * INAV's drivers/serial_tcp.c sends on a socket that waits when the other side does not read, and a broken connection ends the program with a
 * signal. Here a message that does not fit is lost instead; MSP has checksums and the ground station asks again ([SPEC-IR-12]). */
// @from inav drivers/serial_tcp.c: tcpWritBuf | same [SPEC-IR-12]: INAV's function runs, only the send() inside it never waits
ssize_t __real_send(int fd, const void *data, size_t size, int flags);
ssize_t __wrap_send(int fd, const void *data, size_t size, int flags) { return __real_send(fd, data, size, flags | MSG_DONTWAIT | MSG_NOSIGNAL); }

/* INAV obeys two messages that end a flight, without asking whether it is armed: MSP_SIMULATOR takes the motors and sensors away or restarts
 * the program, passthrough gives the serial port away. The first is never obeyed, the second only while disarmed. */
// @from inav fc/fc_msp.c: mspFcProcessCommand | different [SPEC-IR-12]: two messages are refused, INAV's function does the rest
mspResult_e __real_mspFcProcessCommand(mspPacket_t *cmd, mspPacket_t *reply, mspPostProcessFnPtr *after);
mspResult_e __wrap_mspFcProcessCommand(mspPacket_t *cmd, mspPacket_t *reply, mspPostProcessFnPtr *after)
{
    const uint16_t what = (uint16_t)cmd->cmd;
    if (what == MSP_SIMULATOR || (what == MSP_SET_PASSTHROUGH && ARMING_FLAG(ARMED))) {
        reply->cmd = cmd->cmd;
        reply->result = MSP_RESULT_ERROR;
        return (cmd->flags & MSP_FLAG_DONT_REPLY) ? MSP_RESULT_NO_REPLY : MSP_RESULT_ERROR;
    }
    return __real_mspFcProcessCommand(cmd, reply, after);
}
/* A message from a ground station, for a test in flight; true: INAV obeyed */
bool port_sim_message(int what, const uint8_t *data, int size)
{
    uint8_t in[16], out[512];
    memcpy(in, data, size);
    mspPacket_t cmd = { .buf = { .ptr = in, .end = in + size }, .cmd = what };
    mspPacket_t reply = { .buf = { .ptr = out, .end = out + sizeof out } };
    mspPostProcessFnPtr after = NULL;
    return mspFcProcessCommand(&cmd, &reply, &after) == MSP_RESULT_ACK;
}

/* ---- simulated clock ---- */
int __real_clock_gettime(clockid_t id, struct timespec *t);
int __wrap_clock_gettime(clockid_t id, struct timespec *t)
{
    if (id != CLOCK_MONOTONIC || !sim_enabled()) return __real_clock_gettime(id, t);
    const uint64_t us = sim_now_us();
    t->tv_sec = us / 1000000;
    t->tv_nsec = (us % 1000000) * 1000;
    return 0;
}
int __real_usleep(useconds_t us);
int __wrap_usleep(useconds_t us)
{
    if (!sim_enabled() || !sim_on_flight_thread()) return __real_usleep(us);
    sim_sleep_us(us);
    return 0;
}
