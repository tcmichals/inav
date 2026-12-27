/* INAV's flight/kalman.c once more, with the branch it has for Linux (SITL_BUILD), under other names */
#define SITL_BUILD
#define gyroKalmanInitialize linux_kalman_init
#define gyroKalmanUpdate linux_update
#define gyroKalmanUpdateSetpoint linux_setpoint
#define kalman_process linux_process
#define kalmanFilterStateRate linux_state
#include "flight/kalman.c"
float linux_kalman(float rate, float setpoint) { linux_setpoint(0, setpoint); return linux_update(0, rate); }
