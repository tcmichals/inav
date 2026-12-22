/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * A NaN must not reach the motors as an undefined integer, and must not survive PidController::reset().
 *  1. mixer: NaN or infinite PID or throttle input gives the minimum (1000) on every output
 *  2. mixer: normal input is unchanged by the check
 *  3. PID: after one NaN setpoint, reset() gives finite output again
 */
#undef NDEBUG
#include "flight/mixer.hpp"
#include "flight/pid.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

using namespace abstractx::flight;

int main() {
    const std::array<MixRule, 4> quad_x{{
        {1.0f, -1.0f, 1.0f, -1.0f}, {1.0f, -1.0f, -1.0f, 1.0f},
        {1.0f, 1.0f, 1.0f, 1.0f},   {1.0f, 1.0f, -1.0f, -1.0f}}};
    const Mixer<4> mixer(quad_x);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    for (const float bad : {nan, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            PidState pid{};
            pid.total_out[axis] = bad;
            for (const uint16_t m : mixer.mix(0.5f, pid, true)) assert(m == 1000);
            for (const uint16_t m : mixer.mix(0.5f, pid, false)) assert(m == 1000);
        }
        for (const uint16_t m : mixer.mix(bad, PidState{}, true)) assert(m == 1000);
    }
    for (const uint16_t m : mixer.mix(0.5f, PidState{}, true)) assert(m == 1500);

    PidController pid;
    const Axis3f zero{};
    (void)pid.update(Axis3f{nan, nan, nan}, zero, 0.5f, 0.001f);
    pid.reset();
    const PidState after = pid.update(zero, zero, 0.5f, 0.001f);
    for (int axis = 0; axis < 3; ++axis) assert(std::isfinite(after.total_out[axis]));

    std::printf("test_nan_safety: PASS\n");
    return 0;
}
