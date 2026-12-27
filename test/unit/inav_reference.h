/* INAV's own gyro filter chain, compiled from its files at the pin. */
#pragma once
#ifdef __cplusplus
extern "C" {
#endif
#include "sensors/gyro.h"
void reference_init(const gyroConfig_t *c, uint32_t looptime_us);
void reference_run(float rate[3]);
void reference_cutoff(float hz);
void reference_setpoint(int axis, float rate);                /* wanted rate, for the Kalman filter */
void linux_kalman_init(uint16_t q);                           /* kalman.c as INAV would compile it for Linux */
float linux_kalman(float rate, float setpoint);
float reference_peak_hz(int axis, int peak);
void reference_fft(float data[64], float magnitude[64]);      /* data is overwritten */
float reference_peak_bin(int bin, float left, float peak, float right);   /* INAV: computeParabolaMean() */
void reference_dterm(int type, float hz, uint32_t looptime_us, filter_t *f, filterApplyFnPtr *run);
#ifdef __cplusplus
}
#endif
