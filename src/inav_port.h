/* SPDX-License-Identifier: GPL-3.0-or-later
 * The border between INAV (C) and AbstractX (C++). Units and directions: [SPEC-FLIGHT-17].
 * Body axes: x forward, y left, z up. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* ---- C++ calls INAV ---- */
typedef enum { PORT_TASK_GYRO, PORT_TASK_PID, PORT_TASK_RX, PORT_TASK_GPS, PORT_TASK_COMPASS } port_task_t;

typedef struct {
    int32_t lat_1e7, lon_1e7, alt_cm;
    int16_t vel_ned_cms[3], ground_speed_cms;
    uint16_t course_decideg, hdop, eph_cm, epv_cm;
    uint8_t fix, sats;                      /* fix: 0 none, 2 = 2D, 3 = 3D */
} port_gps_t;

typedef enum { PORT_BATTERY_OK, PORT_BATTERY_LOW, PORT_BATTERY_EMPTY, PORT_BATTERY_NONE } port_battery_state_t;   /* as INAV's batteryState_e */

typedef struct {
    bool armed, failsafe, rth, poshold, emergency_landing, gps_fix, mag_ok, height_ok, position_ok;
    uint32_t arming_flags, tasks_run;
    float roll_deg, pitch_deg, heading_deg; /* roll + right down, pitch + nose down, heading clockwise */
    float pos_neu_cm[3];
    float battery_volt, battery_ampere, battery_mah;
    int battery_cells;
    port_battery_state_t battery;
} port_status_t;

void port_imu(const int16_t gyro[3], const int16_t acc[3]);
void port_imu_faulty(bool axis_dead, bool wrong_rate);    /* INAV reports a hardware fault and does not arm */
void port_mag(const int16_t field[3]);
void port_gps(const port_gps_t *g);
void port_rc(const uint16_t *us, int count);
bool port_battery(uint16_t voltage_mv, uint16_t current_mv);   /* at the converter's inputs; false: impossible, not used */

int      port_task_index(port_task_t t);     /* index into INAV's cfTasks[] */
int      port_task_count(void);
bool     port_task_enabled(int index);
uint32_t port_task_period_us(int index);
const char *port_task_name(int index);
uint64_t port_task_last_run_us(int index);
void     port_run_task(int index);           /* runs INAV's own task function (and its check, if it has one) */
uint32_t port_pid_divider(void);             /* IMU samples per control step */
void     port_realtime_callbacks(void);
void     port_disarm_no_imu(void);
void     port_status(port_status_t *s);
uint64_t port_micros(void);

/* ---- INAV calls C++ ---- */
void abx_run_once(void);                              /* takes the place of INAV's scheduler() */
bool port_looptime_changed(void);                   /* since the start: the control loop and its filters still run with the old one */
bool abx_no_realtime(void);                         /* INAV_REALTIME is not set: no arming ([SPEC-IR-17]) */
void abx_stop_motors(void);                         /* before the program ends: stop, and disarmed */
void abx_motors(const uint16_t *dshot, bool armed);    /* four values: 0 = stop, 48..2047 = running */

/* ---- INAV's blackbox bytes into the recording ---- */
enum { ABX_BLACKBOX_PART = 900 };                     /* fits into one packet of the recording */
void port_blackbox_finish(void);
bool abx_recording(void);
void abx_blackbox(uint16_t log, uint32_t offset, const uint8_t *data, int size);   /* never waits; no room: lost and counted */

/* ---- the settings file ---- */
enum { ABX_SETTINGS_MAX = 32768 };
int  abx_settings_load(const char *path, uint8_t *data, int size);   /* once. Bytes read; 0 = no file; -1 = can not be used */
void abx_settings_set_aside(void);                    /* keeps an unusable file under another name */
void abx_settings_save(const uint8_t *data, int size);   /* never waits */

bool abx_settings_finish(void);                       /* before the program ends: waits; false = not saved */
void abx_before_restart(void);                        /* the recording is written out, the thread is an ordinary one again */

/* ---- simulated clock ---- */
bool sim_enabled(void);
bool sim_on_flight_thread(void);
uint64_t sim_now_us(void);
void sim_sleep_us(uint64_t us);
void sim_settings_hook(void);                         /* called at the end of targetConfiguration() */
void port_sim_settings(int failsafe_throttle);
void port_sim_lands_in_failsafe(void);
void port_sim_stop_motors(void);
bool port_sim_console(void);
void port_sim_all_filters(void);
void port_sim_throttle_compensation(void);
bool port_sim_throttle_compensated(void);
void port_sim_prepared(bool compass, bool accelerometer, int failsafe_throttle);
void port_sim_bad_settings(void);
bool port_sim_message(int what, const uint8_t *data, int size);
uint32_t port_sim_settings_sum(void);
#ifdef __cplusplus
}
#endif
