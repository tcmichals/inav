/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - SITL control step: RC, arming, failsafe, flight mode, PID and mixer for one
 * IMU sample. No I/O and no clock of its own, so it runs the same in the SITL program and in a test.
 */

#ifndef SITL_FLIGHT_CONTROL_HPP
#define SITL_FLIGHT_CONTROL_HPP

#include "arming_checker.hpp"
#include "attitude.hpp"
#include "failsafe.hpp"
#include "mixer.hpp"
#include "navigation.hpp"
#include "pid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace abstractx::sitl {

struct ControlInput {
    std::array<uint16_t, 16> rc{};       // last received channels (stale when rc_fresh is false)
    bool rc_fresh{false};                // a frame came within kRcMaxAgeNs
    uint64_t now_ns{0};                  // monotonic time
    float dt_s{0.001f};
    flight::AttitudeAngles attitude{};
    flight::Axis3f gyro_dps{};
    std::array<float, 3> pos_ned_m{};
    std::array<float, 3> vel_ned_m_s{};
    bool gps_healthy{false};
    bool height_ok{false};               // height and vertical speed are corrected by a sensor
    bool imu_ok{true};
};

struct ControlOutput {
    std::array<uint16_t, 4> motors{1000, 1000, 1000, 1000};
    bool armed{false};
    uint32_t arming_prevent_flags{0};
    flight::FailsafeState failsafe{flight::FailsafeState::Idle};
    flight::NavMode nav_mode{flight::NavMode::Manual};
    flight::Axis3f rate_setpoint_dps{};
};

class FlightControl {
public:
    // RC older than this is lost. 300 ms is also the failsafe engine's monitoring delay.
    static constexpr uint64_t kRcMaxAgeNs = 300000000ULL;
    static constexpr uint16_t kMotorStopUs = 1000;

    // Channel map (as before): 0 roll, 1 pitch, 2 throttle, 3 yaw, 4 arm switch, 5 mode switch
    static constexpr size_t kChRoll = 0, kChPitch = 1, kChThrottle = 2, kChYaw = 3, kChArm = 4, kChMode = 5;

    static constexpr uint16_t kThrottleLowUs = 1050;

    FlightControl() noexcept = default;
    explicit FlightControl(const flight::FailsafeConfig& config) noexcept : failsafe_(config) {}

    [[nodiscard]] bool has_flown() const noexcept { return has_flown_; }

    void set_home(float lat, float lon, float alt_cm) noexcept { nav_.set_home(lat, lon, alt_cm); }

    [[nodiscard]] ControlOutput step(const ControlInput& in) noexcept {
        ControlOutput out{};
        const auto& rc = in.rc;

        // 1. Flight mode and failsafe. The pilot's mode is the mode switch of the last fresh frame.
        // Failsafe stage 2 overrides it (RTH or EmergencyLand); when RC is back it applies again.
        if (in.rc_fresh) {
            pilot_mode_ = (rc[kChMode] > 1700) ? flight::NavMode::ReturnToHome : flight::NavMode::Manual;
        }
        const bool was_stage2 = in_stage2(failsafe_.state());
        if (!was_stage2) nav_mode_ = pilot_mode_;
        track_flight(in);
        const uint64_t low_delay = failsafe_.config().throttle_low_delay_ns;
        const bool throttle_was_low = low_delay != 0u && throttle_low_ns_ >= low_delay;
        const float dist_home_m = std::sqrt(in.pos_ned_m[0] * in.pos_ned_m[0] + in.pos_ned_m[1] * in.pos_ned_m[1]);
        const flight::FailsafeState fs =
            failsafe_.update(in.rc_fresh, in.gps_healthy, dist_home_m, in.now_ns, nav_mode_, throttle_was_low);
        if (fs == flight::FailsafeState::Idle) nav_mode_ = pilot_mode_;
        if (in_stage2(fs) && !was_stage2) nav_.restart();
        out.failsafe = fs;

        // 2. Arming: ArmingChecker's flags, low throttle included, and a switch transition.
        out.arming_prevent_flags = flight::ArmingChecker::evaluate_arming_flags(
            in.imu_ok, true, false, in.gps_healthy, false, rc[kChThrottle], false, 0.0f, false,
            in.attitude.roll_deg, in.attitude.pitch_deg);
        if (fs == flight::FailsafeState::Stage2Disarmed) arm_.disarm();
        const bool armed = arm_.update(rc[kChArm], in.rc_fresh, out.arming_prevent_flags);
        out.armed = armed;
        out.nav_mode = nav_mode_;

        if (!armed) {
            // Disarmed: every motor at the stop value, and no integrator carried into the next flight
            pid_.reset();
            has_flown_ = false;
            out.motors.fill(kMotorStopUs);
            return out;
        }

        // 3. Throttle: 1000..2000 us mapped to 0.0..1.0 (the held value while RC is lost)
        float throttle = 0.0f;
        const float raw_th = static_cast<float>(rc[kChThrottle]);
        if (raw_th > 1050.0f) {
            throttle = std::clamp((raw_th - 1000.0f) / 1000.0f, 0.0f, 1.0f);
        }

        const flight::Axis3f attitude_deg{in.attitude.roll_deg, in.attitude.pitch_deg, in.attitude.yaw_deg};
        flight::Axis3f target_rates{0.0f, 0.0f, 0.0f};
        const uint16_t mode_ch = rc[kChMode];

        if (nav_mode_ != flight::NavMode::Manual) {
            // Navigation (pilot's RTH switch, or failsafe stage 2: RTH or EmergencyLand).
            // The navigation engine gives target ANGLES; the angle loop turns them into rates:
            // rate setpoint = level gain x (target angle - attitude), limited (pid.hpp).
            flight::NavState nav_state{};
            nav_state.pos_x_m = in.pos_ned_m[0];
            nav_state.pos_y_m = in.pos_ned_m[1];
            nav_state.pos_z_m = in.pos_ned_m[2];
            nav_state.vel_x_m_s = in.vel_ned_m_s[0];
            nav_state.vel_y_m_s = in.vel_ned_m_s[1];
            nav_state.vel_z_m_s = in.vel_ned_m_s[2];
            nav_state.avg_gyro_dps = flight::average_abs_gyro(in.gyro_dps.roll, in.gyro_dps.pitch, in.gyro_dps.yaw);
            nav_state.height_valid = in.height_ok;
            nav_state.mode = nav_mode_;
            nav_state.home_set = true;

            const flight::NavCommand nav_cmd = nav_.update(nav_state, in.dt_s);
            target_rates = pid_.calculate_angle_mode_rates(
                flight::Axis3f{nav_cmd.target_roll_deg, nav_cmd.target_pitch_deg, 0.0f},
                attitude_deg, nav_cmd.target_yaw_rate_deg_s);
            if (in_stage2(fs)) {
                // Nobody holds the stick: the navigation engine has the throttle, and says when the
                // vehicle is down.
                throttle = (static_cast<float>(nav_cmd.target_throttle) - 1000.0f) / 1000.0f;
                if (nav_cmd.request_disarm) {
                    arm_.disarm();
                    pid_.reset();
                    out.armed = false;
                    out.motors.fill(kMotorStopUs);
                    return out;
                }
            } else if (throttle == 0.0f && has_flown_) {
                // The pilot's RTH switch with the stick at zero: hover throttle, only after take-off
                throttle = 0.5f;
            }
        } else if (fs == flight::FailsafeState::Stage1Active) {
            // Failsafe stage 1 (guard time): hold level, no yaw; the throttle stays as last received
            target_rates = pid_.calculate_angle_mode_rates(flight::Axis3f{}, attitude_deg, 0.0f);
        } else if (mode_ch >= 1300) {
            // Flight Mode: Angle Mode (Self-Leveling / Stabilized)
            // Stick mapping: 1000..2000 us (center 1500) -> +-45 deg target roll/pitch, +-200 deg/s yaw
            const float target_roll_deg  = (static_cast<float>(rc[kChRoll]) - 1500.0f) * (45.0f / 500.0f);
            const float target_pitch_deg = (static_cast<float>(rc[kChPitch]) - 1500.0f) * (45.0f / 500.0f);
            const float target_yaw_dps   = (static_cast<float>(rc[kChYaw]) - 1500.0f) * (200.0f / 500.0f);
            target_rates = pid_.calculate_angle_mode_rates(
                flight::Axis3f{target_roll_deg, target_pitch_deg, 0.0f}, attitude_deg, target_yaw_dps);
        } else {
            // Flight Mode: Acro / Rate Mode
            target_rates = flight::Axis3f{
                (static_cast<float>(rc[kChRoll]) - 1500.0f) * (400.0f / 500.0f),
                (static_cast<float>(rc[kChPitch]) - 1500.0f) * (400.0f / 500.0f),
                (static_cast<float>(rc[kChYaw]) - 1500.0f) * (300.0f / 500.0f)
            };
        }
        out.rate_setpoint_dps = target_rates;

        // 4. Rate PID and QuadX mixing
        const flight::PidState pid_out = pid_.update(target_rates, in.gyro_dps, throttle, in.dt_s);
        out.motors = mixer_.mix(throttle, pid_out);
        return out;
    }

    [[nodiscard]] bool armed() const noexcept { return arm_.armed(); }

private:
    [[nodiscard]] static constexpr bool in_stage2(flight::FailsafeState s) noexcept {
        return s == flight::FailsafeState::Stage2Rth || s == flight::FailsafeState::Stage2Land ||
               s == flight::FailsafeState::Stage2Disarmed;
    }

    // Uses the state of the step before: armed or not, and the last fresh RC frame
    void track_flight(const ControlInput& in) noexcept {
        if (in.rc_fresh) {
            if (in.rc[kChThrottle] > kThrottleLowUs || !arm_.armed()) low_since_ns_ = in.now_ns;
            throttle_low_ns_ = in.now_ns - low_since_ns_;
        }
        if (!arm_.armed()) return;
        // isMulticopterFlying()
        if (flight::is_multicopter_flying(flight::McAltitudeConfig{}, static_cast<float>(in.rc[kChThrottle]),
                flight::average_abs_gyro(in.gyro_dps.roll, in.gyro_dps.pitch, in.gyro_dps.yaw))) {
            has_flown_ = true;
        }
    }

    bool has_flown_{false};
    uint64_t low_since_ns_{0};
    uint64_t throttle_low_ns_{0};   // how long the throttle was low when the last frame came
    flight::PidController pid_{};
    flight::NavigationEngine nav_{};
    flight::Mixer<4> mixer_{flight::presets::QuadX};
    flight::FailsafeEngine failsafe_{};
    flight::ArmSwitch arm_{};
    flight::NavMode nav_mode_{flight::NavMode::Manual};
    flight::NavMode pilot_mode_{flight::NavMode::Manual};   // from the last fresh frame
};

} // namespace abstractx::sitl

#endif // SITL_FLIGHT_CONTROL_HPP
