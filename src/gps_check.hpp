// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-29] docs/SPECIFICATION.md
// A GPS position that jumps. The GPS measures speed separately from position (Doppler), so a position that moves without speed is false. The aircraft
// has no barometer, so nothing else would contradict it. INAV follows such a jump; here the step is taken out and the flight goes on where it is.
// The limits are the ones INAV still names but no longer uses: INAV_GPS_GLITCH_RADIUS and INAV_GPS_GLITCH_ACCEL.
#pragma once
#include "inav_port.h"
#include <array>
#include <cmath>

class GpsCheck {
public:
    uint32_t jumps = 0, false_speeds = 0, repeated = 0;
    // A receiver that sends its last solution again and again measures nothing: noise alone changes a working one every time.
    bool stands_still(const port_gps_t& g, uint64_t now_us) {
        const bool same = g.fix >= 3 && g.lat_1e7 == seen_.lat_1e7 && g.lon_1e7 == seen_.lon_1e7 && g.alt_cm == seen_.alt_cm &&
                          g.vel_ned_cms[0] == seen_.vel_ned_cms[0] && g.vel_ned_cms[1] == seen_.vel_ned_cms[1] && g.vel_ned_cms[2] == seen_.vel_ned_cms[2];
        if (!same) { seen_ = g; seen_us_ = now_us; return false; }
        if (now_us - seen_us_ < kStandsStillUs) return false;
        ++repeated;
        return true;
    }
    // Changes g if it is false. Only while armed: before, INAV shall see what the GPS says.
    void operator()(port_gps_t& g, uint64_t now_us, bool armed) {
        if (g.fix < 3) return;                                       // no height; INAV knows what to do without a fix
        if (!armed || !running_) { start(g, now_us); return; }
        const double dt = static_cast<double>(now_us - last_us_) * 1e-6;
        last_us_ = now_us;
        const Three v{g.vel_ned_cms[0] * 0.01, g.vel_ned_cms[1] * 0.01, -g.vel_ned_cms[2] * 0.01};   // north, east, up
        since_speed_ += dt;
        const double most = 3.0 + kAccel * since_speed_;
        if (std::hypot(v[0] - speed_[0], v[1] - speed_[1]) > most || std::fabs(v[2] - speed_[2]) > most) {
            ++false_speeds;                                          // the last good one, with the accuracy it came with
            const port_gps_t now = g;
            g = good_;
            g.lat_1e7 = now.lat_1e7; g.lon_1e7 = now.lon_1e7; g.alt_cm = now.alt_cm;
        } else { speed_ = v; since_speed_ = 0; good_ = g; }

        const Three raw = metres(g);
        const double limit = kRadius + 0.5 * kAccel * dt * dt, follow = std::fmin(dt / kFollow, 1.0);
        for (size_t i = 0; i < 3; ++i) expected_[i] += speed_[i] * dt;
        // sideways and height each for themselves
        if (std::hypot(raw[0] - expected_[0], raw[1] - expected_[1]) <= limit) shift_[0] = shift_[1] = 0;            // true, or true again
        else if (std::hypot(raw[0] + shift_[0] - expected_[0], raw[1] + shift_[1] - expected_[1]) > limit) {
            shift_[0] = expected_[0] - raw[0]; shift_[1] = expected_[1] - raw[1]; ++jumps;
        }
        if (std::fabs(raw[2] - expected_[2]) <= limit) shift_[2] = 0;
        else if (std::fabs(raw[2] + shift_[2] - expected_[2]) > limit) { shift_[2] = expected_[2] - raw[2]; ++jumps; }
        for (size_t i = 0; i < 3; ++i) expected_[i] += (raw[i] + shift_[i] - expected_[i]) * follow;
        if (shift_[0] != 0 || shift_[1] != 0) {
            g.lat_1e7 = static_cast<int32_t>(std::llround(lat0_ + (raw[0] + shift_[0]) / kPerUnit));
            g.lon_1e7 = static_cast<int32_t>(std::llround(lon0_ + (raw[1] + shift_[1]) / (kPerUnit * narrow_)));
        }
        if (shift_[2] != 0) g.alt_cm = static_cast<int32_t>(std::lround((raw[2] + shift_[2]) * 100));
    }
private:
    using Three = std::array<double, 3>;
    static constexpr uint64_t kStandsStillUs = 1'000'000;
    static constexpr double kRadius = 2.5, kAccel = 10.0;            // m, m/s^2
    static constexpr double kFollow = 3.0;                           // s. Position may creep away from speed by 2.5 m in this time
    static constexpr double kPerUnit = 0.0111319;                    // m per 1e-7 degree
    void start(const port_gps_t& g, uint64_t now_us) {
        lat0_ = g.lat_1e7; lon0_ = g.lon_1e7;
        narrow_ = std::fmax(std::cos(lat0_ * 1e-7 * M_PI / 180), 0.01);
        shift_ = {}; expected_ = metres(g);
        speed_ = {g.vel_ned_cms[0] * 0.01, g.vel_ned_cms[1] * 0.01, -g.vel_ned_cms[2] * 0.01};
        good_ = g; since_speed_ = 0; last_us_ = now_us; running_ = true;
    }
    Three metres(const port_gps_t& g) const { return {(g.lat_1e7 - lat0_) * kPerUnit, (g.lon_1e7 - lon0_) * kPerUnit * narrow_, g.alt_cm * 0.01}; }
    bool running_ = false;
    uint64_t last_us_ = 0;
    double lat0_ = 0, lon0_ = 0, narrow_ = 1, since_speed_ = 0;
    Three expected_{}, shift_{}, speed_{};
    port_gps_t good_{}, seen_{};
    uint64_t seen_us_ = 0;
};
