/* SPDX-License-Identifier: GPL-3.0-or-later
 * INAV's side of the C++ gyro filters ([SPEC-IR-07]): INAV's calls arrive here through the linker (--wrap). */
#include <string.h>
#include "platform.h"
#include "fc/config.h"
#include "sensors/gyro.h"
#include "gyro_filters.h"
#include "inav_port.h"

#if defined(USE_RPM_FILTER) || defined(USE_GYRO_KALMAN) || defined(USE_ADAPTIVE_FILTER) || defined(USE_DYNAMIC_FILTERS)
#error "INAV now builds a gyro filter on Linux that it left out before: read docs/INAV_ISSUES.md, then change this file"
#endif

bool __real_gyroInit(void);
void __real_gyroFilter(void);
void __real_gyroUpdateDynamicLpf(float hz);

bool __wrap_gyroInit(void)
{
    const bool ok = __real_gyroInit();
    const gyroConfig_t *c = gyroConfig();
    const int notch = gyro_notch_choice();
    const gyro_filter_settings_t s = {
        .looptime_us = getLooptime(),
        .main_lpf_hz = c->gyroFilterMode != GYRO_FILTER_MODE_OFF ? c->gyro_main_lpf_hz : 0,
        .lulu_samples = c->gyroLuluEnabled ? c->gyroLuluSampleCount : 0,
        /* INAV's Linux build has no settings for these. INAV: its defaults for real boards. Betaflight: docs/GYRO_FILTERS.md */
        .notch = notch != 0 && gyro_filters_mode() != GYRO_FILTERS_CHECK,
        .betaflight_notch = notch == 2,
        .notch_q = notch == 2 ? 200 : 120,
        .notch_min_hz = 50,
    };
    if (gyro.initialized) gyro_filters_init(&s);
    return ok;
}

void __wrap_gyroUpdateDynamicLpf(float hz)
{
    __real_gyroUpdateDynamicLpf(hz);
    gyro_filters_cutoff(hz);
}

void __wrap_gyroFilter(void)
{
    const gyro_filters_mode_t mode = gyro_filters_mode();
    if (gyro.initialized && sim_enabled()) gyro_filters_record(gyro.gyroADCf);
    if (mode == GYRO_FILTERS_INAV || !gyro.initialized) {
        __real_gyroFilter();
        return;
    }
    float rate[3];
    memcpy(rate, gyro.gyroADCf, sizeof rate);
    gyro_filters_run(rate);
    if (mode == GYRO_FILTERS_CHECK) {
        __real_gyroFilter();
        gyro_filters_compare(gyro.gyroADCf, rate);
    }
    memcpy(gyro.gyroADCf, rate, sizeof rate);
}
