/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Height when the barometer is noisy, wrong, silent and back.
 *  1. a real climb of 5 m/s with an accelerometer bias is followed
 *  2. one bad reading, in flight or as the very first one, does not move the height
 *  3. silent: not healthy after 0.2 s; back after 60 s: the barometer's height, no jump in speed
 *  4. silent with GPS: GPS holds the height, without a step
 *  5. any reading: the estimate stays finite
 */
#undef NDEBUG
#include "attitude.hpp"
#include "pos_estimator.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

using namespace abstractx::flight;

namespace {
// 1 kHz IMU, 50 Hz barometer, 10 Hz GPS; a level vehicle whose accelerometer reads 0.2 m/s^2 too much
struct Rig {
    InertialPosEstimator est{};
    InavImu level{};
    uint32_t ms{0};
    double height{0.0}, climb{0.0};
    bool baro{true}, gps{false};

    void run(int count, float accel = 0.0f) {
        for (int i = 0; i < count; ++i, ++ms) {
            climb += static_cast<double>(accel) * 0.001;
            height += climb * 0.001;
            est.predict_imu(Axis3f{0.0f, 0.0f, 1.0f + (accel + 0.2f) / 9.80665f}, level, 0.001f);
            const float noise = 0.3f * std::sin(static_cast<float>(ms) * 0.37f);
            if (baro && ms % 20 == 0) est.correct_baro(151.0f + static_cast<float>(height) + noise);
            if (gps && ms % 100 == 0) {
                est.correct_gps(37.0, -122.0, 0.0f, 0.0f, 0.0f, 1.0f, 12);
                est.correct_gps_height(180.0f + static_cast<float>(height), -static_cast<float>(climb), 2.0f);
            }
        }
    }
    [[nodiscard]] float error() const { return est.altitude_m() - static_cast<float>(height); }
};
} // namespace

int main() {
    {
        Rig r{};
        r.run(20000);
        r.run(1000, 5.0f);
        r.run(8000);
        r.run(1000, -5.0f);
        r.run(5000);
        std::printf("[+] 1 climb to %.1f m: error %.2f m, speed %.2f m/s\n", r.height, static_cast<double>(r.error()),
                    static_cast<double>(r.est.state().vel_d_m_s));
        assert(std::fabs(r.error()) < 2.0f && std::fabs(r.est.state().vel_d_m_s) < 0.5f);
    }
    for (const float bad : {-9000.0f, 451.0f, 44330.0f}) {
        Rig r{};
        r.run(20000);
        const float before = r.est.altitude_m();
        r.est.correct_baro(bad);
        assert(std::fabs(r.est.altitude_m() - before) < 0.1f && std::fabs(r.est.state().vel_d_m_s) < 0.5f);
        Rig first{};
        first.est.correct_baro(bad);
        first.run(20000);
        assert(std::fabs(first.error()) < 2.0f && "a bad first reading is not the ground");
    }
    std::puts("[+] 2 one bad reading has no effect");
    {
        Rig r{};
        r.run(20000);
        r.baro = false;
        r.run(150);
        assert(r.est.state().height_healthy);
        r.run(100);
        assert(!r.est.state().baro_healthy && !r.est.state().height_healthy && "silence is noticed");
        r.run(60000);
        const float drift = r.error();
        r.baro = true;
        r.run(200);
        std::printf("[+] 3 silent for 60 s: drifted %.0f m and marked; back: error %.2f m\n", static_cast<double>(drift),
                    static_cast<double>(r.error()));
        assert(r.est.state().height_healthy && std::fabs(r.error()) < 2.0f && std::fabs(r.est.state().vel_d_m_s) < 1.0f);
        // moved 40 m while it was silent
        r.baro = false;
        r.run(1000, 10.0f);
        r.run(3000);
        r.run(1000, -10.0f);
        r.baro = true;
        r.run(300);
        assert(r.est.state().height_healthy && std::fabs(r.error()) < 2.0f);
    }
    {
        Rig r{};
        r.gps = true;
        r.run(20000);
        r.run(1000, 5.0f);
        r.run(6000);
        r.run(1000, -5.0f);
        r.run(3000);
        r.baro = false;
        float worst = 0.0f;
        for (int i = 0; i < 30000; ++i) {
            const float last = r.est.altitude_m();
            r.run(1);
            worst = std::fmax(worst, std::fabs(r.est.altitude_m() - last));
        }
        std::printf("[+] 4 GPS holds the height: error %.2f m, largest step %.3f m\n", static_cast<double>(r.error()), static_cast<double>(worst));
        assert(r.est.state().height_healthy && !r.est.state().baro_healthy && std::fabs(r.error()) < 3.0f && worst < 0.2f);
    }
    {
        Rig r{};
        r.run(1000);
        for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                                std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()}) {
            for (int i = 0; i < 3; ++i) r.est.correct_baro(bad);
        }
        r.run(5000);
        assert(std::isfinite(r.est.altitude_m()) && std::fabs(r.error()) < 2.0f);
        std::puts("[+] 5 useless readings are ignored");
    }
    return 0;
}
