/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Control step: RC, arming, failsafe, flight mode, PID and mixer for one IMU
 * sample. No I/O and no clock of its own: FlightEngine, the SITL program and the tests run the same code.
 */

#ifndef FLIGHT_CONTROL_HPP
#define FLIGHT_CONTROL_HPP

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

namespace abstractx::flight {

struct ControlInput {
    std::array<uint16_t, 16> rc{};       // last received channels (stale when rc_fresh is false)
    bool rc_fresh{false};                // a frame came within kRcMaxAgeNs
    uint64_t now_ns{0};                  // monotonic time
    float dt_s{0.001f};
    AttitudeAngles attitude{};
    Axis3f gyro_dps{};
    std::array<float, 3> pos_ned_m{};
    std::array<float, 3> vel_ned_m_s{};
    bool gps_healthy{false};
    bool height_ok{false};               // height and vertical speed are corrected by a sensor
    bool imu_ok{true};
    bool calibrating{false};             // gyro calibration or loop time not finished: no arming
};

struct ControlOutput {
    std::array<uint16_t, 4> motors{1000, 1000, 1000, 1000};
    bool armed{false};
    uint32_t arming_prevent_flags{0};
    FailsafeState failsafe{FailsafeState::Idle};
    NavMode nav_mode{NavMode::Manual};
    Axis3f rate_setpoint_dps{};
};

class FlightControl {
public:
    // RC older than this is lost. 300 ms is also the failsafe engine's monitoring delay.
    static constexpr uint64_t kRcMaxAgeNs = 300000000ULL;
    static constexpr uint16_t kMotorStopUs = 1000;

    // Channel map (as before): 0 roll, 1 pitch, 2 throttle, 3 yaw, 4 arm switch, 5 mode switch
    static constexpr size_t kChRoll = 0, kChPitch = 1, kChThrottle = 2, kChYaw = 3, kChArm = 4, kChMode = 5;

    static constexpr uint16_t kThrottleLowUs = 1100;   // INAV min_check
    static constexpr uint16_t kMotorIdleUs = 1080;     // INAV throttle_idle: 8 %

    FlightControl() noexcept = default;
    explicit FlightControl(const FailsafeConfig& config) noexcept : failsafe_(config) {}

    [[nodiscard]] bool has_flown() const noexcept { return has_flown_; }

    // The PID filters' sample time. Before flight only: it restarts the filters.
    void set_loop_time(float dt_s) noexcept { pid_.set_loop_time(dt_s); }

    [[nodiscard]] bool home_set() const noexcept { return home_set_; }

    // Ends the flight now: no motor runs until the arm switch goes low and high again.
    void disarm() noexcept {
        arm_.disarm();
        pid_.reset();
        has_flown_ = false;
    }

    [[nodiscard]] ControlOutput step(const ControlInput& in) noexcept {
        ControlOutput out{};
        const auto& rc = in.rc;

        // 1. Flight mode and failsafe. The pilot's mode is the mode switch of the last fresh frame.
        // Failsafe stage 2 overrides it (RTH or EmergencyLand); when RC is back it applies again.
        // As INAV, return to home starts only with a home and a GPS position; without them the switch
        // position flies as angle mode.
        update_home(in);
        if (in.rc_fresh) {
            const bool rth = rc[kChMode] > 1700 &&
                             (pilot_mode_ == NavMode::ReturnToHome || (home_set_ && in.gps_healthy));
            pilot_mode_ = rth ? NavMode::ReturnToHome : NavMode::Manual;
        }
        const bool was_stage2 = in_stage2(failsafe_.state());
        if (!was_stage2) nav_mode_ = pilot_mode_;
        track_flight(in);
        const uint64_t low_delay = failsafe_.config().throttle_low_delay_ns;
        const bool throttle_was_low = low_delay != 0u && throttle_low_ns_ >= low_delay;
        const float dist_home_m = std::hypot(in.pos_ned_m[0] - home_ned_m_[0], in.pos_ned_m[1] - home_ned_m_[1]);
        const FailsafeState fs =
            failsafe_.update(in.rc_fresh, in.gps_healthy && home_set_, dist_home_m, in.now_ns, nav_mode_, throttle_was_low);
        if (fs == FailsafeState::Idle) nav_mode_ = pilot_mode_;
        if (in_stage2(fs) && !was_stage2) nav_.restart();
        out.failsafe = fs;

        // 2. Arming: ArmingChecker's flags, low throttle included, and a switch transition.
        out.arming_prevent_flags = ArmingChecker::evaluate_arming_flags(
            in.imu_ok, true, false, in.gps_healthy, false, rc[kChThrottle], in.calibrating, 0.0f, false,
            in.attitude.roll_deg, in.attitude.pitch_deg);
        if (!in.rc_fresh) out.arming_prevent_flags |= static_cast<uint32_t>(ArmingPreventReason::NoRcLink);
        if (fs == FailsafeState::Stage2Disarmed) arm_.disarm();
        const bool armed = arm_.update(rc[kChArm], in.rc_fresh, out.arming_prevent_flags);
        out.armed = armed;
        out.nav_mode = nav_mode_;

        if (!armed) {
            if (in.rc_fresh && rc[kChArm] > ArmSwitch::kSwitchOnUs) {
                out.arming_prevent_flags |= static_cast<uint32_t>(ArmingPreventReason::ArmSwitchOn);
            }
            // Disarmed: every motor at the stop value, and no integrator carried into the next flight
            pid_.reset();
            has_flown_ = false;
            out.motors.fill(kMotorStopUs);
            return out;
        }

        // INAV's default without airmode: throttle low stops the motors and keeps the integrators at 0,
        // unless failsafe or navigation has the throttle. A vehicle that never took off stays stopped.
        const bool pilot_throttle = (fs == FailsafeState::Idle || fs == FailsafeState::Monitoring) &&
                                    (nav_mode_ == NavMode::Manual || !has_flown_);
        if (pilot_throttle && rc[kChThrottle] < kThrottleLowUs) {
            pid_.reset();
            out.motors.fill(kMotorStopUs);
            return out;
        }

        // 3. Throttle: 1000..2000 us mapped to 0.0..1.0 (the held value while RC is lost)
        float throttle = 0.0f;
        const float raw_th = static_cast<float>(rc[kChThrottle]);
        if (raw_th > 1050.0f) {
            throttle = std::clamp((raw_th - 1000.0f) / 1000.0f, 0.0f, 1.0f);
        }

        const Axis3f attitude_deg{in.attitude.roll_deg, in.attitude.pitch_deg, in.attitude.yaw_deg};
        Axis3f target_rates{0.0f, 0.0f, 0.0f};
        const uint16_t mode_ch = rc[kChMode];

        if (nav_mode_ != NavMode::Manual) {
            // Navigation (pilot's RTH switch, or failsafe stage 2: RTH or EmergencyLand).
            // The navigation engine gives target ANGLES; the angle loop turns them into rates:
            // rate setpoint = level gain x (target angle - attitude), limited (pid.hpp).
            NavState nav_state{};
            nav_state.pos_x_m = in.pos_ned_m[0] - home_ned_m_[0];   // the navigation engine has home at 0
            nav_state.pos_y_m = in.pos_ned_m[1] - home_ned_m_[1];
            nav_state.pos_z_m = in.pos_ned_m[2] - home_ned_m_[2];
            nav_state.vel_x_m_s = in.vel_ned_m_s[0];
            nav_state.vel_y_m_s = in.vel_ned_m_s[1];
            nav_state.vel_z_m_s = in.vel_ned_m_s[2];
            nav_state.avg_gyro_dps = average_abs_gyro(in.gyro_dps.roll, in.gyro_dps.pitch, in.gyro_dps.yaw);
            nav_state.height_valid = in.height_ok;
            nav_state.yaw_deg = in.attitude.yaw_deg;
            nav_state.mode = nav_mode_;
            nav_state.home_set = home_set_;

            const NavCommand nav_cmd = nav_.update(nav_state, in.dt_s);
            target_rates = pid_.calculate_angle_mode_rates(
                Axis3f{nav_cmd.target_roll_deg, nav_cmd.target_pitch_deg, 0.0f},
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
        } else if (fs == FailsafeState::Stage1Active) {
            // Failsafe stage 1 (guard time): hold level, no yaw; the throttle stays as last received
            target_rates = pid_.calculate_angle_mode_rates(Axis3f{}, attitude_deg, 0.0f);
        } else if (mode_ch >= 1300) {
            // Flight Mode: Angle Mode (Self-Leveling / Stabilized)
            // Stick mapping: 1000..2000 us (center 1500) -> +-45 deg target roll/pitch, +-200 deg/s yaw
            // Yaw is negated as in INAV and Betaflight: stick right is a negative rate, gyro z + turns left
            const float target_roll_deg  = (static_cast<float>(rc[kChRoll]) - 1500.0f) * (45.0f / 500.0f);
            const float target_pitch_deg = (static_cast<float>(rc[kChPitch]) - 1500.0f) * (45.0f / 500.0f);
            const float target_yaw_dps   = -(static_cast<float>(rc[kChYaw]) - 1500.0f) * (200.0f / 500.0f);
            target_rates = pid_.calculate_angle_mode_rates(
                Axis3f{target_roll_deg, target_pitch_deg, 0.0f}, attitude_deg, target_yaw_dps);
        } else {
            // Flight Mode: Acro / Rate Mode
            target_rates = Axis3f{
                (static_cast<float>(rc[kChRoll]) - 1500.0f) * (400.0f / 500.0f),
                (static_cast<float>(rc[kChPitch]) - 1500.0f) * (400.0f / 500.0f),
                -(static_cast<float>(rc[kChYaw]) - 1500.0f) * (300.0f / 500.0f)
            };
        }
        out.rate_setpoint_dps = target_rates;

        // 4. Rate PID and QuadX mixing
        const PidState pid_out = pid_.update(target_rates, in.gyro_dps, throttle, in.dt_s);
        out.motors = mixer_.mix(throttle, pid_out);
        // A running motor never goes below idle. All at stop is the mixer's answer to a useless input.
        if (std::any_of(out.motors.begin(), out.motors.end(), [](uint16_t m) { return m > kMotorStopUs; })) {
            for (uint16_t& m : out.motors) m = std::max(m, kMotorIdleUs);
        }
        return out;
    }

    [[nodiscard]] bool armed() const noexcept { return arm_.armed(); }

private:
    [[nodiscard]] static constexpr bool in_stage2(FailsafeState s) noexcept {
        return s == FailsafeState::Stage2Rth || s == FailsafeState::Stage2Land ||
               s == FailsafeState::Stage2Disarmed;
    }

    // INAV's rule (updateHomePosition, reset on first arm): home follows the vehicle while it is disarmed
    // and has a position, until it was armed once with a home.
    void update_home(const ControlInput& in) noexcept {
        if (arm_.armed()) {
            home_fixed_ = home_fixed_ || home_set_;
            return;
        }
        if (home_fixed_) return;
        if (in.height_ok) home_ned_m_[2] = in.pos_ned_m[2];
        if (in.gps_healthy) {
            home_ned_m_[0] = in.pos_ned_m[0];
            home_ned_m_[1] = in.pos_ned_m[1];
            home_set_ = true;
        }
    }

    // Uses the state of the step before: armed or not, and the last fresh RC frame
    void track_flight(const ControlInput& in) noexcept {
        if (in.rc_fresh) {
            if (in.rc[kChThrottle] > kThrottleLowUs || !arm_.armed()) low_since_ns_ = in.now_ns;
            throttle_low_ns_ = in.now_ns - low_since_ns_;
        }
        if (!arm_.armed()) return;
        // isMulticopterFlying()
        if (is_multicopter_flying(McAltitudeConfig{}, static_cast<float>(in.rc[kChThrottle]),
                average_abs_gyro(in.gyro_dps.roll, in.gyro_dps.pitch, in.gyro_dps.yaw))) {
            has_flown_ = true;
        }
    }

    bool has_flown_{false};
    std::array<float, 3> home_ned_m_{};
    bool home_set_{false};
    bool home_fixed_{false};
    uint64_t low_since_ns_{0};
    uint64_t throttle_low_ns_{0};   // how long the throttle was low when the last frame came
    PidController pid_{};
    NavigationEngine nav_{};
    Mixer<4> mixer_{presets::QuadX};
    FailsafeEngine failsafe_{};
    ArmSwitch arm_{};
    NavMode nav_mode_{NavMode::Manual};
    NavMode pilot_mode_{NavMode::Manual};   // from the last fresh frame
};

} // namespace abstractx::flight

#endif // FLIGHT_CONTROL_HPP
