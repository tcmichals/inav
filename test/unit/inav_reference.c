#include <string.h>
#include "platform.h"
#include "inav_reference.h"
#include "build/debug.h"
#include "common/maths.h"
#include "common/time.h"
#include "flight/dynamic_gyro_notch.h"
#include "flight/gyroanalyse.h"
#include "flight/kalman.h"
#include "flight/secondary_dynamic_gyro_notch.h"
static gyroConfig_t config;
static uint32_t looptime;
const gyroConfig_t *gyroConfig(void) { return &config; }
uint32_t getLooptime(void) { return looptime; }
uint32_t getGyroLooptime(void) { return looptime; }
/* the variables of sensors/gyro.c that the functions below use */
static struct { bool initialized; float gyroADCf[3]; } gyro;
static filterApplyFnPtr gyroLpfApplyFn, gyroLpf2ApplyFn, gyroLuluApplyFn;
static filter_t gyroLpfState[3], gyroLpf2State[3], gyroLuluState[3];
static gyroAnalyseState_t gyroAnalyseState;
static dynamicGyroNotchState_t dynamicGyroNotchState;
static secondaryDynamicGyroNotchState_t secondaryDynamicGyroNotchState;
#include "gyro_functions.inc"      /* cut out of INAV's sensors/gyro.c and flight/gyroanalyse.c by CMake */
void reference_init(const gyroConfig_t *c, uint32_t us)
{
    config = *c;
    looptime = us;
    memset(&gyroAnalyseState, 0, sizeof gyroAnalyseState);
    memset(&dynamicGyroNotchState, 0, sizeof dynamicGyroNotchState);
    memset(&secondaryDynamicGyroNotchState, 0, sizeof secondaryDynamicGyroNotchState);
    gyroInitFilters();
    dynamicGyroNotchFiltersInit(&dynamicGyroNotchState);
    secondaryDynamicGyroNotchFiltersInit(&secondaryDynamicGyroNotchState);
    gyroDataAnalyseStateInit(&gyroAnalyseState, config.dynamicGyroNotchMinHz, looptime);
    gyroKalmanInitialize(config.kalman_q);
    gyro.initialized = true;
}
void reference_setpoint(int axis, float rate) { gyroKalmanUpdateSetpoint(axis, rate); }
void reference_run(float rate[3]) { memcpy(gyro.gyroADCf, rate, sizeof gyro.gyroADCf); gyroFilter(); memcpy(rate, gyro.gyroADCf, sizeof gyro.gyroADCf); }
void reference_cutoff(float hz) { gyroUpdateDynamicLpf(hz); }
float reference_peak_hz(int axis, int peak) { return gyroAnalyseState.centerFrequency[axis][peak]; }
void reference_dterm(int type, float hz, uint32_t us, filter_t *f, filterApplyFnPtr *run) { initFilter(type, f, hz, us); assignFilterApplyFn(type, hz, run); }
float reference_peak_bin(int bin, float left, float peak, float right)
{
    static gyroAnalyseState_t s;
    s.fftData[bin - 1] = left; s.fftData[bin] = peak; s.fftData[bin + 1] = right;
    return computeParabolaMean(&s, bin);
}
/* the same calls as gyroDataAnalyseUpdate() */
void stage_rfft_f32(arm_rfft_fast_instance_f32 *S, float32_t *p, float32_t *pOut);
void arm_cfft_radix8by4_f32(arm_cfft_instance_f32 *S, float32_t *p1);
void arm_bitreversal_32(uint32_t *pSrc, const uint16_t bitRevLen, const uint16_t *pBitRevTable);
void reference_fft(float data[64], float magnitude[64])
{
    static arm_rfft_fast_instance_f32 s;
    float spectrum[64];
    arm_rfft_fast_init_f32(&s, 64);
    arm_cfft_radix8by4_f32(&s.Sint, data);
    arm_bitreversal_32((uint32_t *)data, s.Sint.bitRevLength, s.Sint.pBitRevTable);
    stage_rfft_f32(&s, data, spectrum);
    arm_cmplx_mag_f32(spectrum, magnitude, 32);
}
/* CMSIS has this only in ARM assembler: swaps pairs of complex numbers; the table holds byte offsets */
void arm_bitreversal_32(uint32_t *p, const uint16_t len, const uint16_t *table)
{
    for (int i = 0; i < len; i += 2) {
        const int a = table[i] >> 2, b = table[i + 1] >> 2;
        for (int k = 0; k < 2; k++) { const uint32_t t = p[a + k]; p[a + k] = p[b + k]; p[b + k] = t; }
    }
}
