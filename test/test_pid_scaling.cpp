/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * PID output scaling, I-term rotation and PT2/PT3 cutoff, against values worked out by hand from
 * the constants in Betaflight d593400a0 (pid.h: PTERM_SCALE 0.032029, ITERM_SCALE 0.244381,
 * DTERM_SCALE 0.000529, FEEDFORWARD_SCALE 0.013754, PID_MIXER_SCALING 1000; filter.c:
 * CUTOFF_CORRECTION_PT2 1.553773974, CUTOFF_CORRECTION_PT3 1.961459177). Output 1.0 is the whole
 * motor range.
 *  1. P: gain 45, error 100 deg/s -> 100 * 45 * 0.032029 / 1000 = 0.1441305; error 1 -> 0.0014413
 *  2. I: gain 40, error 100 deg/s, 100 steps of 1 ms -> 100 * 40 * 0.244381 * 0.1 / 1000 = 0.0977524
 *  3. D: gain 30, gyro 0 -> 1 deg/s in 1 ms (1000 deg/s^2) -> -1000 * 30 * 0.000529 / 1000 = -0.01587
 *  4. F: gain 60, setpoint 0 -> 1 deg/s in 1 ms -> 1000 * 60 * 0.013754 * 0.01 / 1000 = 0.0082524
 *  5. a 1 deg/s error with the default gains moves a motor by about 1 us, not to its limit
 *  6. I rotation: I = (0, Ip, 0), roll rate +100 deg/s for 1 ms -> yaw I = -Ip * 0.00174533
 *  7. PT2 100 Hz at 1 kHz: k = w / (w + 1), w = 2 pi * 100 * 1.553773974 * 0.001 = 0.976265,
 *     k = 0.493995, first output of a unit step = k^2 = 0.244031
 *  8. PT2 and PT3 pass a sine at their cutoff with amplitude 0.7071 (-3 dB)
 */
#undef NDEBUG
#include "flight/mixer.hpp"
#include "flight/pid.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace abstractx::flight;

namespace {

bool near(float got, float want, float tol) { return std::fabs(got - want) <= tol; }

// One term alone: the other gains 0, every filter and gain modifier off.
PidConfig bare() {
    PidConfig c{};
    c.kp = Axis3f{0.0f, 0.0f, 0.0f};
    c.ki = Axis3f{0.0f, 0.0f, 0.0f};
    c.kd = Axis3f{0.0f, 0.0f, 0.0f};
    c.kff = Axis3f{0.0f, 0.0f, 0.0f};
    c.d_min = Axis3f{0.0f, 0.0f, 0.0f};
    c.d_max = Axis3f{0.0f, 0.0f, 0.0f};
    c.d_boost_gain = 0.0f;
    c.anti_gravity_gain = 0.0f;
    c.iterm_relax_type = 0u;
    c.ff_smooth_cutoff_hz = 0.0f;
    c.dterm_lpf1_hz = 0.0f;
    c.dterm_lpf2_hz = 0.0f;
    return c;
}

template <typename Filter>
float sine_gain(float cutoff_hz) {
    constexpr float dt = 1.0e-5f;
    Filter f{};
    f.set_cutoff(cutoff_hz, dt);
    float peak = 0.0f;
    for (int i = 0; i < 20000; ++i) {   // 20 periods of 100 Hz; the peak is taken over the last 5
        const float out = f.update(std::sin(2.0f * PI_F * cutoff_hz * dt * static_cast<float>(i)));
        if (i >= 15000 && std::fabs(out) > peak) peak = std::fabs(out);
    }
    return peak;
}

} // namespace

// An argument runs one numbered case alone.
int main(int argc, char** argv) {
    const int only = (argc > 1) ? std::atoi(argv[1]) : 0;
    const Axis3f zero{};
    constexpr float dt = 0.001f;

    if (only == 0 || only == 1) {   // 1
        PidConfig c = bare();
        c.kp = Axis3f{45.0f, 50.0f, 65.0f};
        PidController pid{c};
        PidState s = pid.update(Axis3f{100.0f, 0.0f, 100.0f}, zero, 0.5f, dt);
        assert(near(s.p_out.roll, 0.1441305f, 1e-6f) && near(s.total_out.roll, 0.1441305f, 1e-6f));
        assert(near(s.p_out.yaw, 0.2081885f, 1e-6f) && s.p_out.pitch == 0.0f);
        s = pid.update(Axis3f{1.0f, 0.0f, 0.0f}, zero, 0.5f, dt);
        assert(near(s.p_out.roll, 0.001441305f, 1e-8f));
        std::puts("[+] 1 P: 100 deg/s x 45 = 0.1441, 1 deg/s = 0.00144");
    }
    if (only == 0 || only == 2) {   // 2
        PidConfig c = bare();
        c.ki = Axis3f{40.0f, 45.0f, 45.0f};
        PidController pid{c};
        PidState s{};
        for (int i = 0; i < 100; ++i) s = pid.update(Axis3f{100.0f, 0.0f, 0.0f}, zero, 0.5f, dt);
        assert(near(s.i_out.roll, 0.0977524f, 1e-5f) && s.i_out.pitch == 0.0f);
        std::puts("[+] 2 I: 100 deg/s x 40 for 0.1 s = 0.0978");
    }
    if (only == 0 || only == 3) {   // 3
        PidConfig c = bare();
        c.kd = Axis3f{30.0f, 32.0f, 0.0f};
        PidController pid{c};
        (void)pid.update(zero, zero, 0.5f, dt);
        const PidState s = pid.update(zero, Axis3f{1.0f, 0.0f, 0.0f}, 0.5f, dt);
        assert(near(s.d_out.roll, -0.01587f, 1e-6f));
        std::puts("[+] 3 D: 1000 deg/s^2 x 30 = -0.01587");
    }
    if (only == 0 || only == 4) {   // 4
        PidConfig c = bare();
        c.kff = Axis3f{60.0f, 65.0f, 60.0f};
        PidController pid{c};
        (void)pid.update(zero, zero, 0.5f, dt);
        const PidState s = pid.update(Axis3f{1.0f, 0.0f, 0.0f}, Axis3f{1.0f, 0.0f, 0.0f}, 0.5f, dt);
        assert(near(s.ff_out.roll, 0.0082524f, 1e-6f));
        std::puts("[+] 4 F: 1000 deg/s^2 x 60 = 0.00825");
    }
    if (only == 0 || only == 5) {   // 5
        PidController pid;   // default gains
        // a steady 1 deg/s roll error, the setpoint held from the start (no D or F kick left)
        PidState s{};
        for (int i = 0; i < 50; ++i) s = pid.update(Axis3f{1.0f, 0.0f, 0.0f}, zero, 0.5f, dt);
        assert(std::fabs(s.total_out.roll) < 0.01f && "1 deg/s does not saturate the output");
        const Mixer<4> mixer{presets::QuadX};
        for (const uint16_t m : mixer.mix(0.5f, s)) assert(m >= 1490 && m <= 1510);
        std::printf("[+] 5 default gains, 1 deg/s error: output %.5f of the motor range\n",
                    static_cast<double>(s.total_out.roll));
    }
    if (only == 0 || only == 6) {   // 6
        PidConfig c = bare();
        c.ki = Axis3f{40.0f, 45.0f, 45.0f};
        PidController pid{c};
        PidState s{};
        for (int i = 0; i < 100; ++i) s = pid.update(Axis3f{0.0f, 100.0f, 0.0f}, zero, 0.5f, dt);
        const float ip = s.i_out.pitch;
        assert(ip > 0.05f && s.i_out.yaw == 0.0f);
        // roll at +100 deg/s with no error on any axis: only the rotation changes I
        s = pid.update(Axis3f{100.0f, 0.0f, 0.0f}, Axis3f{100.0f, 0.0f, 0.0f}, 0.5f, dt);
        assert(near(s.i_out.yaw, -ip * 0.00174533f, 1e-7f) && "pitch I moves to -yaw for +roll rate");
        assert(near(s.i_out.pitch, ip, 1e-6f) && s.i_out.roll == 0.0f);
        std::puts("[+] 6 I-term rotation: +roll rate turns pitch I towards -yaw");
    }
    if (only == 0 || only == 7) {   // 7
        Pt2Filter f{};
        f.set_cutoff(100.0f, 0.001f);
        assert(near(f.update(1.0f), 0.244031f, 2e-5f));
        std::puts("[+] 7 PT2 100 Hz at 1 kHz: first step output 0.2440");
    }
    if (only == 0 || only == 8) {   // 8
        const float g2 = sine_gain<Pt2Filter>(100.0f);
        const float g3 = sine_gain<Pt3Filter>(100.0f);
        assert(near(g2, 0.7071f, 0.01f) && near(g3, 0.7071f, 0.01f));
        std::printf("[+] 8 gain at the cutoff: PT2 %.4f, PT3 %.4f\n", static_cast<double>(g2), static_cast<double>(g3));
    }
    std::puts("test_pid_scaling: PASS");
    return 0;
}
