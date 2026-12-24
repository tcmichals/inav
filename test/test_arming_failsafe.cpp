/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Arming, RC loss and failsafe (ArmSwitch, flight::FlightControl, FailsafeEngine, MSP_SET_RAW_RC):
 *  1. MSP_SET_RAW_RC: a frame with a channel outside 750..2250 us changes nothing; accepted
 *     channels are limited to 1000..2000 us
 *  2. MspServer: RC has a receive age; no frame, or an old frame, is not fresh
 *  3. failsafe: after stage 2 (RTH) and RC recovery the nav mode is the one from before
 *  4. arm switch high from the start, throttle low: not armed, every motor 1000
 *  5. switch low then high with the throttle up: not armed; the same transition does not arm
 *     later when the throttle comes down; low and high again with low throttle arms
 *  6. armed with throttle: motors above 1000; switch low: disarmed, every motor 1000
 *  7. no RC frame at all: a high switch value does not arm
 *  8. armed, RC lost, with a stage 1 configured: stage 1 holds level (rate setpoint against the tilt), stage 2 far from
 *     home with GPS sets RTH; RC back: Idle, pilot's mode again; still armed until the switch is low
 *  9. tilted over 25 degrees: arming refused
 * 17. armed with the throttle low: motors stopped and no wind-up (seen on the A7Z: 1931 us at throttle 1000)
 * 16. calibrating or no RC: refused, with INAV's flags; without a home the RTH switch is angle mode and failsafe lands
 */
#undef NDEBUG
#include "arming_checker.hpp"
#include "failsafe.hpp"
#include "msp_protocol.hpp"
#include "msp_server.hpp"
#include "flight_control.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <span>

using namespace abstractx;

namespace {

constexpr uint64_t kMs = 1000000ULL;

std::array<uint8_t, 32> rc_payload(const std::array<uint16_t, 16>& ch) {
    std::array<uint8_t, 32> p{};
    for (size_t i = 0; i < 16; ++i) {
        p[i * 2] = static_cast<uint8_t>(ch[i] & 0xFFu);
        p[i * 2 + 1] = static_cast<uint8_t>(ch[i] >> 8);
    }
    return p;
}

struct FakeTransport {
    std::function<void(std::span<const uint8_t>)> cb;
    template <typename F> void set_on_bytes_received(F f) { cb = std::move(f); }
    bool start(uint16_t) { return true; }
    void stop() {}
    void poll() {}
    bool send(std::span<const uint8_t>) { return true; }
    bool has_client() { return true; }
};

// MSP v1 request: $M< len cmd payload xor
std::array<uint8_t, 38> set_raw_rc_frame(const std::array<uint16_t, 16>& ch) {
    std::array<uint8_t, 38> f{};
    f[0] = '$'; f[1] = 'M'; f[2] = '<'; f[3] = 32; f[4] = 200;
    const auto p = rc_payload(ch);
    uint8_t x = f[3] ^ f[4];
    for (size_t i = 0; i < 32; ++i) {
        f[5 + i] = p[i];
        x ^= p[i];
    }
    f[37] = x;
    return f;
}

// roll, pitch, throttle, yaw, arm, mode
std::array<uint16_t, 16> sticks(uint16_t throttle, uint16_t arm, uint16_t mode = 1000) {
    std::array<uint16_t, 16> rc{};
    rc.fill(1500);
    rc[2] = throttle;
    rc[4] = arm;
    rc[5] = mode;
    return rc;
}

flight::ControlInput input(const std::array<uint16_t, 16>& rc, bool fresh, uint64_t now_ns) {
    flight::ControlInput in{};
    in.rc = rc;
    in.rc_fresh = fresh;
    in.now_ns = now_ns;
    return in;
}

bool all_stopped(const flight::ControlOutput& o) {
    for (const uint16_t m : o.motors) {
        if (m != 1000) return false;
    }
    return true;
}

} // namespace

// An argument runs one numbered case alone.
int main(int argc, char** argv) {
    const int only = (argc > 1) ? std::atoi(argv[1]) : 0;

    if (only == 0 || only == 1) {   // 1
        msp::MspLiveState live{};
        msp::MspFrame tx{};
        auto ch = sticks(1000, 1000);
        ch[0] = 2600;   // outside the valid pulse range
        ch[2] = 1800;
        const auto bad = rc_payload(ch);
        const bool handled = msp::MspEngine::process_command(msp::Cmd::SetRawRc, std::span<const uint8_t>(bad), tx, live);
        assert(!handled && "a frame with a 2600 us channel is refused");
        assert(live.rc_channels[0] == 1500 && live.rc_channels[2] == 1000 && "and it changes no channel");

        ch = sticks(1000, 1000);
        ch[0] = 2100;   // valid pulse, outside the stick range
        ch[1] = 900;
        ch[3] = 0xFFFF; // garbage
        const auto garbage = rc_payload(ch);
        assert(!msp::MspEngine::process_command(msp::Cmd::SetRawRc, std::span<const uint8_t>(garbage), tx, live));
        ch[3] = 1500;
        const auto ok = rc_payload(ch);
        assert(msp::MspEngine::process_command(msp::Cmd::SetRawRc, std::span<const uint8_t>(ok), tx, live));
        assert(live.rc_channels[0] == 2000 && live.rc_channels[1] == 1000 && "limited to 1000..2000");
        std::puts("[+] 1 MSP_SET_RAW_RC: out-of-range frame refused, accepted values limited");
    }
    if (only == 0 || only == 2) {   // 2
        msp::MspServer<FakeTransport> server{5760};
        auto in = server.rc_input(10 * kMs);
        assert(!in.received && !in.fresh(300 * kMs) && "no frame yet: RC is lost");
        const auto frame = set_raw_rc_frame(sticks(1200, 1800));
        server.transport().cb(std::span<const uint8_t>(frame));
        in = server.rc_input(20 * kMs);
        assert(in.received && in.age_ns == 0 && in.fresh(300 * kMs) && in.channels[2] == 1200);
        in = server.rc_input(320 * kMs);
        assert(in.age_ns == 300 * kMs && in.fresh(300 * kMs));
        in = server.rc_input(321 * kMs);
        assert(!in.fresh(300 * kMs) && in.channels[4] == 1800 && "the old values are still there, but stale");
        server.transport().cb(std::span<const uint8_t>(frame));
        in = server.rc_input(400 * kMs);
        assert(in.fresh(300 * kMs) && in.age_ns == 0 && "a new frame is fresh again");
        std::puts("[+] 2 MspServer: RC has an age, stale RC is not fresh");
    }
    if (only == 0 || only == 3) {   // 3
        flight::FailsafeEngine fs{flight::FailsafeConfig{.procedure = flight::FailsafeProcedure::ReturnToHome}};
        flight::NavMode mode = flight::NavMode::PositionHold;
        uint64_t t = 1000 * kMs;
        (void)fs.update(true, true, 50.0f, t, mode);
        t += 3500 * kMs;
        (void)fs.update(false, true, 50.0f, t, mode);
        assert(fs.state() == flight::FailsafeState::Stage2Rth && mode == flight::NavMode::ReturnToHome);
        t += 500 * kMs;
        (void)fs.update(false, true, 50.0f, t, mode);
        assert(mode == flight::NavMode::ReturnToHome);
        t += 10 * kMs;
        (void)fs.update(true, true, 50.0f, t, mode);
        assert(fs.state() == flight::FailsafeState::Idle);
        assert(mode == flight::NavMode::PositionHold && "RC recovery gives back the mode from before stage 2");
        std::puts("[+] 3 failsafe: nav mode restored after RC recovery");
    }
    if (only == 0 || only == 4) {   // 4
        flight::FlightControl fc{};
        uint64_t t = 1000 * kMs;
        for (int i = 0; i < 100; ++i, t += kMs) {
            const auto out = fc.step(input(sticks(1000, 1800), true, t));
            assert(!out.armed && all_stopped(out) && "a switch that is high from the start does not arm");
        }
        std::puts("[+] 4 switch high from the start: not armed, motors 1000");
    }
    if (only == 0 || only == 5) {   // 5
        flight::FlightControl fc{};
        uint64_t t = 1000 * kMs;
        auto out = fc.step(input(sticks(1600, 1000), true, t));
        t += kMs;
        out = fc.step(input(sticks(1600, 1800), true, t));
        assert(!out.armed && all_stopped(out) && "no arming with the throttle up");
        assert((out.arming_prevent_flags & static_cast<uint32_t>(flight::ArmingPreventReason::ThrottleNotZero)) != 0u);
        t += kMs;
        out = fc.step(input(sticks(1000, 1800), true, t));
        assert(!out.armed && all_stopped(out) && "lowering the throttle under a high switch does not arm");
        t += kMs;
        out = fc.step(input(sticks(1000, 1000), true, t));
        t += kMs;
        out = fc.step(input(sticks(1000, 1800), true, t));
        assert(out.armed && "low throttle and a new low-to-high transition arm");
        std::puts("[+] 5 arming needs low throttle at a switch transition");
    }
    if (only == 0 || only == 6) {   // 6
        flight::FlightControl fc{};
        uint64_t t = 1000 * kMs;
        (void)fc.step(input(sticks(1000, 1000), true, t));
        t += kMs;
        auto out = fc.step(input(sticks(1000, 1800), true, t));
        assert(out.armed);
        t += kMs;
        out = fc.step(input(sticks(1500, 1800), true, t));
        for (const uint16_t m : out.motors) assert(m > 1400 && m < 1600);
        t += kMs;
        out = fc.step(input(sticks(1500, 1000), true, t));
        assert(!out.armed && all_stopped(out) && "switch low: disarmed, motors 1000 whatever the throttle");
        std::puts("[+] 6 armed flies, switch low stops every motor");
    }
    if (only == 0 || only == 7) {   // 7
        flight::FlightControl fc{};
        uint64_t t = 1000 * kMs;
        (void)fc.step(input(sticks(1000, 1000), false, t));
        for (int i = 0; i < 50; ++i) {
            t += kMs;
            const auto out = fc.step(input(sticks(1000, 1800), false, t));
            assert(!out.armed && all_stopped(out) && "stale RC never arms");
        }
        // RC comes back with the switch still high: still no arming
        t += kMs;
        const auto out = fc.step(input(sticks(1000, 1800), true, t));
        assert(!out.armed && all_stopped(out));
        std::puts("[+] 7 stale RC does not arm");
    }
    if (only == 0 || only == 8) {   // 8
        flight::FlightControl fc{flight::FailsafeConfig{.procedure = flight::FailsafeProcedure::ReturnToHome,
                                                         .stage1_delay_ns = 1000 * kMs, .stage2_delay_ns = 3000 * kMs}};
        uint64_t t = 1000 * kMs;
        auto in = input(sticks(1000, 1000), true, t);
        in.gps_healthy = true;   // home is where it stands disarmed
        (void)fc.step(in);
        assert(fc.home_set());
        t += kMs;
        in.rc = sticks(1000, 1800);
        in.now_ns = t;
        (void)fc.step(in);
        t += kMs;
        in.rc = sticks(1500, 1800);   // acro, hover throttle
        in.now_ns = t;
        auto out = fc.step(in);
        assert(out.armed && out.failsafe == flight::FailsafeState::Idle && out.nav_mode == flight::NavMode::Manual);

        // RC lost: the last values stay in the buffer, the vehicle is 100 m north, tilted 10 deg
        in.rc_fresh = false;
        in.gps_healthy = true;
        in.height_ok = true;
        in.pos_ned_m = {100.0f, 0.0f, -30.0f};
        in.attitude.roll_deg = 10.0f;
        t += 1500 * kMs;
        in.now_ns = t;
        out = fc.step(in);
        assert(out.failsafe == flight::FailsafeState::Stage1Active && out.armed);
        assert(out.rate_setpoint_dps.roll < -40.0f && out.rate_setpoint_dps.roll > -60.0f && "stage 1 levels: 5 x (0 - 10)");
        t += 2000 * kMs;
        in.now_ns = t;
        out = fc.step(in);
        assert(out.failsafe == flight::FailsafeState::Stage2Rth && out.nav_mode == flight::NavMode::ReturnToHome);
        assert(out.armed && !all_stopped(out));

        // RC back
        in.rc_fresh = true;
        t += 100 * kMs;
        in.now_ns = t;
        out = fc.step(in);
        assert(out.failsafe == flight::FailsafeState::Idle && out.nav_mode == flight::NavMode::Manual);
        assert(out.armed && "the pilot has control again and is still armed");
        in.rc = sticks(1500, 1000);
        t += kMs;
        in.now_ns = t;
        out = fc.step(in);
        assert(!out.armed && all_stopped(out));
        std::puts("[+] 8 RC loss: stage 1 level, stage 2 RTH, recovery gives the pilot's mode back");
    }
    if (only == 0 || only == 9) {   // 9
        flight::FlightControl fc{};
        uint64_t t = 1000 * kMs;
        auto in = input(sticks(1000, 1000), true, t);
        in.attitude.roll_deg = 40.0f;
        (void)fc.step(in);
        in.rc = sticks(1000, 1800);
        in.now_ns = t + kMs;
        const auto out = fc.step(in);
        assert(!out.armed && all_stopped(out));
        assert((out.arming_prevent_flags & static_cast<uint32_t>(flight::ArmingPreventReason::AngleTilted)) != 0u);
        std::puts("[+] 9 tilted 40 degrees: arming refused");
    }
    if (only == 0 || only == 16) {   // 16
        const auto has = [](uint32_t flags, unsigned bit) { return ((flags >> bit) & 1u) != 0u; };
        // The return-to-home switch without a home flies as angle mode, and starts nothing later in RC loss
        flight::FlightControl fc{flight::FailsafeConfig{.procedure = flight::FailsafeProcedure::ReturnToHome}};
        uint64_t t = 1000 * kMs;
        auto in = input(sticks(1000, 1000), true, t);
        in.calibrating = true;
        (void)fc.step(in);
        in.rc = sticks(1000, 1800);
        in.now_ns += kMs;
        auto out = fc.step(in);
        assert(!out.armed && all_stopped(out) && "no arming while the gyro is calibrated");
        const uint32_t shown = flight::inav_arming_flags(out.arming_prevent_flags, out.armed);
        assert(has(shown, 9) && has(shown, 14) && !has(shown, 18) && !has(shown, 2));
        in.rc_fresh = false;
        out = fc.step(in);
        assert(has(flight::inav_arming_flags(out.arming_prevent_flags, false), 18) && "no RC is shown as INAV's RC_LINK");
        in.calibrating = false;
        in.rc_fresh = true;
        in.rc = sticks(1000, 1000);
        in.now_ns += kMs;
        (void)fc.step(in);
        in.rc = sticks(1000, 1800);
        in.now_ns += kMs;
        out = fc.step(in);
        assert(out.armed && flight::inav_arming_flags(out.arming_prevent_flags, true) == 4u);
        in.rc = sticks(1500, 1800);
        in.rc[flight::FlightControl::kChMode] = 1900;
        in.attitude.roll_deg = 10.0f;
        in.now_ns += kMs;
        out = fc.step(in);
        assert(!fc.home_set() && out.nav_mode == flight::NavMode::Manual);
        assert(out.rate_setpoint_dps.roll < -40.0f && "levels like angle mode");
        in.rc_fresh = false;
        in.now_ns += 1000 * kMs;
        out = fc.step(in);
        assert(out.failsafe == flight::FailsafeState::Stage2Land && "no home: failsafe lands");
        std::puts("[+] 16 calibration and RC reasons as INAV shows them; no home, no return to home");
    }
    if (only == 0 || only == 17) {   // 17
        // Armed on a bench, tilted 4 degrees: it cannot level itself, so the integrator would run away
        flight::FlightControl fc{};
        auto in = input(sticks(1000, 1000), true, 1000 * kMs);
        in.rc[flight::FlightControl::kChMode] = 1500;
        in.attitude.roll_deg = -4.4f;
        (void)fc.step(in);
        const auto run = [&](uint16_t throttle, int ms) {
            in.rc[flight::FlightControl::kChThrottle] = throttle;
            in.rc[flight::FlightControl::kChArm] = 1800;
            flight::ControlOutput out{};
            for (int i = 0; i < ms; ++i) {
                in.now_ns += kMs;
                out = fc.step(in);
                if (throttle < 1100) assert(out.armed && all_stopped(out) && "armed, throttle low: every motor stopped");
                else for (const uint16_t m : out.motors) assert(m >= 1080 && "a running motor is at idle or above");
            }
            return out;
        };
        (void)run(1000, 3000);
        const auto first = run(1300, 1);
        for (const uint16_t m : first.motors) assert(m < 1450 && "nothing was wound up while stopped");
        (void)run(1300, 3000);
        (void)run(1050, 10);
        const auto again = run(1300, 1);
        for (const uint16_t m : again.motors) assert(m < 1450 && "low throttle clears the integrator");
        std::puts("[+] 17 armed with the throttle low: motors stopped, no wind-up; running motors keep idle");
    }
    // A vehicle with weight, drag and a ground: hover at 1500 us
    struct Flyer {
        flight::FlightControl fc;
        flight::ControlInput in{};
        flight::ControlOutput o{};
        bool shaky = true;
        float height = 0.0f, vel_up = 0.0f, ground = 0.0f, impact = 0.0f;
        explicit Flyer(const flight::FailsafeConfig& cfg = {}) : fc{cfg} {
            in.rc = sticks(1000, 1000);
            in.gps_healthy = true;
            in.height_ok = true;
            in.rc_fresh = true;
            in.now_ns = 1000 * kMs;
        }
        void run(int ms) {
            for (int i = 0; i < ms; ++i) {
                in.now_ns += kMs;
                in.pos_ned_m[2] = -height;
                in.vel_ned_m_s[2] = -vel_up;
                const float shake = ((in.now_ns / (20 * kMs)) % 2 != 0) ? 12.0f : -12.0f;
                in.gyro_dps = (height > ground + 0.05f && shaky) ? flight::Axis3f{shake, shake, 0.0f} : flight::Axis3f{};
                o = fc.step(in);
                float mean = 0.0f;
                for (const uint16_t m : o.motors) mean += static_cast<float>(m) / 4.0f;
                const float acc = 9.81f * ((mean - 1000.0f) / 500.0f - 1.0f) - 0.3f * vel_up;
                vel_up += acc * 0.001f;
                height += vel_up * 0.001f;
                if (height <= ground) {
                    if (vel_up < 0.0f) impact = std::max(impact, -vel_up);
                    height = ground;
                    vel_up = std::max(vel_up, 0.0f);
                }
            }
        }
        void arm() {
            run(50);
            in.rc[4] = 1800;
            run(50);
            assert(o.armed);
        }
    };
    if (only == 0 || only == 10) {   // armed on the ground, throttle at zero, RC lost
        for (const int idle_ms : {100, 6000}) {
            Flyer f;
            f.arm();
            f.run(idle_ms);
            f.in.rc_fresh = false;
            int ms = 0;
            while (f.o.armed && ms < 60000) {
                f.run(10);
                ms += 10;
                assert(f.height == 0.0f && "never leaves the ground");
            }
            // INAV's landing, however long the throttle was low: the detector needs 2 s after 0.7 s
            assert(ms > 2000 && ms <= 2900);
            f.in.rc_fresh = true;
            f.run(100);
            assert(!f.o.armed && "RC back with the switch still high does not arm again");
            std::printf("    throttle low for %d ms before the loss: disarmed after %d ms\n", idle_ms, ms);
        }
        std::puts("[+] 10 RC lost on the ground: stays down and disarms");
    }
    // Flies up to about top_m, hovers, and loses RC over ground at the given height
    const auto lose_rc = [](Flyer& f, int climb_ms, float ground) {
        f.arm();
        f.in.rc[2] = 1700;
        f.run(climb_ms);
        f.in.rc[2] = 1500;
        f.run(8000);
        f.ground = ground;
        f.in.rc_fresh = false;
        f.run(690);
        assert(f.o.failsafe == flight::FailsafeState::Monitoring && f.o.armed && "INAV: nothing before 0.7 s");
        f.run(20);
        assert(f.o.failsafe == flight::FailsafeState::Stage2Land && f.o.armed && "INAV: lands from 0.7 s");
        f.impact = 0.0f;
    };
    if (only == 0 || only == 11) {   // RC lost in flight: INAV's emergency landing, whatever the ground height
        for (const float ground : {0.0f, -4.0f, 4.0f}) {
            Flyer f;
            lose_rc(f, 1200, ground);
            const float start = f.height;
            int ms = 0;
            while (f.o.armed && ms < 60000) {
                f.run(10);
                ms += 10;
                assert((f.o.armed || f.height <= ground) && "never disarms in the air");
            }
            assert(!f.o.armed && all_stopped(f.o) && "disarms after touchdown");
            assert(f.impact > 0.5f && f.impact < 1.5f && "INAV's last part: 1 m/s");
            f.in.rc_fresh = true;
            f.run(100);
            assert(!f.o.armed && "RC back with the switch high does not arm again");
            std::printf("    from %.1f m to ground at %+.0f m: touchdown at %.2f m/s, disarmed after %.1f s\n", static_cast<double>(start),
                        static_cast<double>(ground), static_cast<double>(f.impact), static_cast<double>(ms) / 1000.0);
        }
        std::puts("[+] 11 RC lost in flight: INAV's emergency landing, then disarmed on the ground");
    }
    if (only == 0 || only == 17) {   // failsafe_off_delay: 20 s after stage 2 began the motors stop, as in INAV
        Flyer f;
        lose_rc(f, 6000, 0.0f);
        const float start = f.height;
        f.run(19700);
        assert(f.o.armed);
        f.run(400);
        assert(!f.o.armed && f.height > 1.0f);
        std::printf("[+] 17 from %.0f m: failsafe_off_delay (20 s) stops the motors at %.0f m\n", static_cast<double>(start), static_cast<double>(f.height));
    }
    if (only == 0 || only == 12) {   // throttle low before the loss: lands (INAV's default); with the delay set to 5 s, 6 s disarms
        struct Case { uint64_t delay_ms; int low_ms; bool disarms; };
        for (const Case c : {Case{0, 6000, false}, Case{5000, 6000, true}, Case{5000, 2000, false}}) {
            Flyer f{flight::FailsafeConfig{.throttle_low_delay_ns = c.delay_ms * kMs}};
            f.ground = -1000.0f;   // stays in the air
            f.arm();
            f.in.rc[2] = 1700;
            f.run(1000);
            assert(f.fc.has_flown());
            f.in.rc[2] = 1000;
            f.run(c.low_ms);
            f.in.rc_fresh = false;
            f.run(800);
            if (c.disarms) {
                assert(!f.o.armed && f.o.failsafe == flight::FailsafeState::Stage2Disarmed);
            } else {
                assert(f.o.armed && f.o.failsafe == flight::FailsafeState::Stage2Land);
            }
        }
        std::puts("[+] 12 throttle low before RC loss: lands, disarms only when throttle_low_delay is set");
    }
    if (only == 0 || only == 13) {   // pilot's RTH switch with the stick at zero
        Flyer f;
        f.in.rc[5] = 1900;
        f.arm();
        f.run(2000);
        assert(f.o.nav_mode == flight::NavMode::ReturnToHome && all_stopped(f.o) && "no throttle before take-off");
        f.in.rc[5] = 1000;
        f.in.rc[2] = 1700;
        f.run(1000);
        f.in.rc[5] = 1900;
        f.in.rc[2] = 1000;
        f.run(10);
        assert(!all_stopped(f.o) && "in flight the RTH switch still gives hover throttle");
        std::puts("[+] 13 RTH switch at zero stick: no throttle before take-off, hover throttle in flight");
    }
    if (only == 0 || only == 14) {   // INAV's landing detector: 1 s + nav_auto_disarm_delay of quiet
        const flight::McAltitudeConfig cfg{};
        using Mode = flight::McAltitudeController::Mode;
        flight::McLandingDetector d{};
        const auto hold = [&](int ms, float vel_up, float gyro, bool height) {
            bool landed = false;
            for (int k = 0; k < ms; ++k) landed = d.update(cfg, Mode::Emergency, vel_up, 0.0f, gyro, 1300.0f, height, 0.001f);
            return landed;
        };
        assert(!hold(1950, 0.0f, 0.0f, true) && hold(100, 0.0f, 0.0f, true));
        assert(!hold(5000, -120.0f, 0.0f, true) && "sinking faster than 1 m/s");
        assert(!hold(5000, 0.0f, 5.0f, true) && "still turning");
        assert(!hold(5900, 0.0f, 0.0f, false) && hold(200, 0.0f, 0.0f, false) && "5 s more without a height");
        std::puts("[+] 14 landing detector: speed, turn rate and time as in INAV");
    }
    if (only == 0 || only == 15) {   // no height sensor: INAV's failsafe_throttle (1000 by default)
        Flyer f;
        f.shaky = false;
        f.arm();
        f.in.rc[2] = 1700;
        f.run(1000);
        f.in.rc_fresh = false;
        f.in.height_ok = false;
        f.run(3100);
        assert(f.o.failsafe == flight::FailsafeState::Stage2Land && f.o.armed);
        float mean = 0.0f;
        for (const uint16_t m : f.o.motors) mean += static_cast<float>(m) / 4.0f;
        assert(mean < 1060.0f && "no thrust: the quad drops, as INAV does with its default");
        std::puts("[+] 15 landing without a height sensor: failsafe_throttle");
    }
    if (only == 0 || only == 16) {   // height that wanders on the ground is not a take-off
        Flyer f;
        f.in.rc[5] = 1900;
        f.arm();
        f.height = 5.0f;
        f.ground = 5.0f;
        f.run(1000);
        assert(!f.fc.has_flown() && all_stopped(f.o));
        std::puts("[+] 16 5 m of GPS height error on the ground: no throttle from the RTH switch");
    }
    std::puts("test_arming_failsafe: PASS");
    return 0;
}
