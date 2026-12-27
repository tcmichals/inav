// SPDX-License-Identifier: GPL-3.0-or-later
#include "gyro_filters.h"
#include "gyro_filters.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>
#include <vector>

static gyro::Filters<> filters;
static uint64_t samples, different;
static float largest;

gyro_filters_mode_t gyro_filters_mode() {
    static const gyro_filters_mode_t mode = [] {
        const char* e = std::getenv("INAV_FILTERS");
        const std::string_view v = e ? e : "cpp";
        if (v == "inav") return GYRO_FILTERS_INAV;
        if (v == "cpp") return GYRO_FILTERS_CPP;
        if (v == "check") return GYRO_FILTERS_CHECK;
        std::fprintf(stderr, "INAV_FILTERS is '%s'; use inav, cpp or check\n", e);
        std::exit(2);
    }();
    return mode;
}
int gyro_notch_choice() {
    const char* e = std::getenv("INAV_NOTCH");
    const std::string_view v = e ? e : "betaflight";
    if (v == "off") return 0;
    if (v == "inav") return 1;
    if (v == "betaflight") return 2;
    std::fprintf(stderr, "INAV_NOTCH is '%s'; use off, inav or betaflight\n", e);
    std::exit(2);
}
void gyro_filters_init(const gyro_filter_settings_t* s) {
    filters.init({.looptime_us = s->looptime_us, .main_lpf_hz = s->main_lpf_hz, .lulu_samples = s->lulu_samples, .notch = s->notch,
                  .second_notch = s->second_notch, .notch_q = s->notch_q, .second_notch_q = s->second_notch_q, .notch_min_hz = s->notch_min_hz,
                  .method = s->betaflight_notch ? gyro::NotchMethod::Betaflight : gyro::NotchMethod::Inav});
}
void gyro_filters_cutoff(float hz) { filters.set_main_cutoff(hz); }
void gyro_filters_run(float rate[3]) { filters.run(std::span<float, 3>(rate, 3)); }
void gyro_filters_compare(const float inav[3], const float cpp[3]) {
    ++samples;
    float d = 0;
    for (int i = 0; i < 3; ++i) d = std::max(d, std::isfinite(cpp[i]) ? std::fabs(inav[i] - cpp[i]) : INFINITY);
    if (std::memcmp(inav, cpp, 3 * sizeof(float)) != 0 && ++different == 1)
        std::fprintf(stderr, "gyro filters: C++ differs from INAV at sample %llu by %g deg/s\n", (unsigned long long)samples, double(d));
    largest = std::max(largest, d);
}
static std::vector<float> recording;
void gyro_filters_record(const float rate[3]) {
    static const bool on = std::getenv("GYRO_RECORD") != nullptr;
    if (on) recording.insert(recording.end(), rate, rate + 3);
}
void gyro_filters_report() {
    if (!recording.empty()) {
        std::FILE* f = std::fopen(std::getenv("GYRO_RECORD"), "w");
        if (!f) { std::fprintf(stderr, "can not write GYRO_RECORD\n"); std::exit(2); }
        for (size_t i = 0; i < recording.size(); i += 3) std::fprintf(f, "%.9g %.9g %.9g\n", double(recording[i]), double(recording[i + 1]), double(recording[i + 2]));
        std::fclose(f);
    }
    if (gyro_filters_mode() != GYRO_FILTERS_CHECK) return;
    std::fprintf(stderr, "gyro filters: %llu samples, %llu differ, largest difference %g deg/s\n",
                 (unsigned long long)samples, (unsigned long long)different, double(largest));
    if (different || samples < 1000) std::exit(3);
}
