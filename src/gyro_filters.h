/* SPDX-License-Identifier: GPL-3.0-or-later
 * The border to the C++ gyro filters ([SPEC-IR-07]). INAV_FILTERS=inav|cpp|check chooses at start; cpp is the default.
 * INAV_NOTCH=off|inav|betaflight chooses the vibration notches; betaflight is the default (docs/GYRO_FILTERS.md).
 * GYRO_RECORD=<file> keeps every sample that goes into the filters and writes them at the end; simulator only. The unit tests read it.
 * check: both filter the same samples and every result is compared. The vibration notches are off then, because INAV's Linux build has
 * none; test/unit compares those. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    uint32_t looptime_us;
    uint16_t main_lpf_hz, notch_q, second_notch_q, notch_min_hz;
    uint8_t lulu_samples;
    bool notch, second_notch, betaflight_notch;
} gyro_filter_settings_t;
typedef enum { GYRO_FILTERS_INAV, GYRO_FILTERS_CPP, GYRO_FILTERS_CHECK } gyro_filters_mode_t;

gyro_filters_mode_t gyro_filters_mode(void);
int gyro_notch_choice(void);        /* 0 off, 1 INAV, 2 Betaflight */
void gyro_filters_init(const gyro_filter_settings_t *s);
void gyro_filters_cutoff(float hz);
void gyro_filters_run(float rate[3]);
void gyro_filters_compare(const float inav[3], const float cpp[3]);
void gyro_filters_record(const float rate[3]);
void gyro_filters_report(void);     /* writes the recording; check mode: one line on stderr; stops the program if a sample differed */
#ifdef __cplusplus
}
#endif
