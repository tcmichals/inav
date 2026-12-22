/*
 * Copyright (C) 2026 Tim Michals
 * Copyright (C) 2015-2026 INAV Contributors (Konstantin Sharlaimov, et al.)
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Multirotor altitude control and landing detection, ported from INAV at 940b9281 with its default
 * settings. Units as in INAV: cm, cm/s, us of throttle, positive up.
 *   navigation/sqrt_controller.c            sqrtControllerInverse / Init / Apply
 *   common/fp_pid.c                         navPidInit / navPidApply3
 *   navigation/navigation.c                 getDesiredClimbRate
 *   navigation/navigation_multicopter.c     updateAltitudeVelocityController_MC,
 *                                           updateAltitudeThrottleController_MC,
 *                                           applyMulticopterEmergencyLandingController,
 *                                           isMulticopterFlying, isMulticopterLandingDetected
 * Not ported: G bump detection (needs a barometer, off by default), surface sensor, terrain follow.
 */

#ifndef FLIGHT_MC_ALTITUDE_CONTROL_HPP
#define FLIGHT_MC_ALTITUDE_CONTROL_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace abstractx::flight {

struct McAltitudeConfig {
    float pos_z_p{50.0f};                 // nav_mc_pos_z_p
    float vel_z_p{100.0f};                // nav_mc_vel_z_p
    float vel_z_i{50.0f};                 // nav_mc_vel_z_i
    float vel_z_d{10.0f};                 // nav_mc_vel_z_d
    float max_auto_climb_rate{500.0f};    // nav_mc_auto_climb_rate, cm/s
    float emerg_descent_rate{500.0f};     // nav_emerg_landing_speed, cm/s
    float land_minalt_vspd{50.0f};        // nav_land_minalt_vspd, cm/s
    float land_maxalt_vspd{200.0f};       // nav_land_maxalt_vspd, cm/s
    float land_slowdown_minalt{500.0f};   // nav_land_slowdown_minalt, cm
    float land_slowdown_maxalt{2000.0f};  // nav_land_slowdown_maxalt, cm
    float hover_throttle{1300.0f};        // nav_mc_hover_thr, us
    float idle_throttle{1080.0f};         // 1000 + 8 % (throttle_idle) of max_throttle - 1000, us
    float max_throttle{2000.0f};          // MAX_THROTTLE, us
    float failsafe_throttle{1000.0f};     // failsafe_throttle: landing without a height sensor, us
    float auto_disarm_delay_ms{1000.0f};  // nav_auto_disarm_delay
    float land_detect_sensitivity{5.0f};  // nav_land_detect_sensitivity
};

// navigation/sqrt_controller.c
class SqrtController {
public:
    void init(float kp, float output_min, float output_max, float derivative_out_max) noexcept {
        kp_ = kp;
        derivative_max_ = (derivative_out_max > 0.0f) ? derivative_out_max : 0.0f;
        error_min_ = (output_min < 0.0f && kp > 0.0f) ? inverse(output_min) : 0.0f;
        error_max_ = (output_max > 0.0f && kp > 0.0f) ? inverse(output_max) : 0.0f;
    }

    [[nodiscard]] float apply(float target, float measurement, float dt) const noexcept {
        float error = target - measurement;
        if (error_min_ < 0.0f && error < error_min_) {
            error = error_min_;
        } else if (error_max_ > 0.0f && error > error_max_) {
            error = error_max_;
        }
        float rate = error * kp_;
        if (derivative_max_ > 0.0f && kp_ != 0.0f) {
            const float linear_dist = derivative_max_ / (kp_ * kp_);
            if (error > linear_dist) {
                rate = std::sqrt(2.0f * derivative_max_ * (error - linear_dist / 2.0f));
            } else if (error < -linear_dist) {
                rate = -std::sqrt(2.0f * derivative_max_ * (-error - linear_dist / 2.0f));
            }
        }
        if (dt != 0.0f) return std::clamp(rate, -std::fabs(error) / dt, std::fabs(error) / dt);
        return rate;
    }

private:
    [[nodiscard]] float inverse(float output) const noexcept {
        if (derivative_max_ <= 0.0f) return output / kp_;
        const float linear_velocity = derivative_max_ / kp_;
        if (std::fabs(output) < linear_velocity) return output / kp_;
        const float linear_dist = derivative_max_ / (kp_ * kp_);
        const float stopping = linear_dist * 0.5f + output * output / (2.0f * derivative_max_);
        return (output > 0.0f) ? stopping : -stopping;
    }

    float kp_{0.0f}, derivative_max_{0.0f}, error_min_{0.0f}, error_max_{0.0f};
};

class McAltitudeController {
public:
    enum class Mode : uint8_t { Emergency, Land };

    // resetMulticopterAltitudeController()
    void reset(const McAltitudeConfig& cfg, float vel_up) noexcept {
        kp_ = cfg.vel_z_p / 66.7f;
        ki_ = cfg.vel_z_i / 20.0f;
        kd_ = cfg.vel_z_d / 100.0f;
        kt_ = 2.0f / (kp_ / ki_ + kd_ / kp_);
        integrator_ = 0.0f;
        error_f_ = 0.0f;
        dterm_f_ = 0.0f;
        throttle_f_ = 0.0f;
        first_ = true;
        desired_vel_ = vel_up;
        sqrt_.init(cfg.pos_z_p / 100.0f, -cfg.max_auto_climb_rate, cfg.max_auto_climb_rate, cfg.max_auto_climb_rate);
    }

    // Throttle in us
    [[nodiscard]] float update(const McAltitudeConfig& cfg, Mode mode, float alt, float vel_up, float dt) noexcept {
        // getDesiredClimbRate()
        float target_vel;
        if (mode == Mode::Emergency) {
            // Towards 2 x the descent rate above take-off, then 1 m/s down from there
            const float target_alt = 2.0f * cfg.emerg_descent_rate;
            target_vel = (target_alt - alt > -50.0f)
                ? -100.0f
                : std::clamp(sqrt_.apply(target_alt, alt, dt), -cfg.emerg_descent_rate, cfg.emerg_descent_rate);
        } else {
            // navOnEnteringState_NAV_STATE_RTH_LANDING: slows down with the height
            const float span = cfg.land_slowdown_maxalt - cfg.land_slowdown_minalt;
            const float a = std::clamp(alt, cfg.land_slowdown_minalt, cfg.land_slowdown_maxalt);
            target_vel = -(cfg.land_minalt_vspd +
                           (cfg.land_maxalt_vspd - cfg.land_minalt_vspd) * (a - cfg.land_slowdown_minalt) / span);
        }

        // updateAltitudeVelocityController_MC(): at most 0.8 G down and 0.5 G up
        const float change = target_vel - desired_vel_;
        const float small = dt * (kGravity * 0.1f);
        if (change <= -small) {
            const float m = dt * (kGravity * 0.8f);
            desired_vel_ = std::clamp(target_vel, desired_vel_ - m, desired_vel_ + m);
        } else if (change >= small) {
            const float m = dt * (kGravity * 0.5f);
            desired_vel_ = std::clamp(target_vel, desired_vel_ - m, desired_vel_ + m);
        } else {
            desired_vel_ = target_vel;
        }

        // updateAltitudeThrottleController_MC()
        const float out_min = cfg.idle_throttle - cfg.hover_throttle;
        const float out_max = cfg.max_throttle - cfg.hover_throttle;
        const float out = pid(desired_vel_, vel_up, dt, out_min, out_max);
        throttle_f_ = pt1(throttle_f_, out, 4.0f, dt);   // NAV_THROTTLE_CUTOFF_FREQENCY_HZ
        return std::clamp(cfg.hover_throttle + std::clamp(throttle_f_, out_min, out_max), cfg.idle_throttle, cfg.max_throttle);
    }

private:
    static constexpr float kGravity = 980.665f;   // cm/s^2

    [[nodiscard]] static float pt1(float state, float in, float cut_hz, float dt) noexcept {
        const float rc = 1.0f / (2.0f * 3.14159265f * cut_hz);
        return state + dt / (rc + dt) * (in - state);
    }

    // navPidApply3() with the derivative from the measurement, error and derivative cut at 5 Hz
    [[nodiscard]] float pid(float setpoint, float meas, float dt, float out_min, float out_max) noexcept {
        error_f_ = pt1(error_f_, setpoint - meas, 5.0f, dt);
        const float p = error_f_ * kp_;
        if (first_) {
            last_input_ = meas;
            first_ = false;
        }
        dterm_f_ = pt1(dterm_f_, -(meas - last_input_) / dt, 5.0f, dt);
        last_input_ = meas;
        const float out = p + integrator_ + kd_ * dterm_f_;
        const float limited = std::clamp(out, out_min, out_max);
        float back_calc = limited - out;
        if ((back_calc < 0.0f) == (integrator_ < 0.0f)) back_calc = 0.0f;   // only shrinks the integrator
        integrator_ += error_f_ * ki_ * dt + back_calc * kt_ * dt;
        return limited;
    }

    SqrtController sqrt_{};
    float kp_{0.0f}, ki_{0.0f}, kd_{0.0f}, kt_{0.0f};
    float integrator_{0.0f}, error_f_{0.0f}, dterm_f_{0.0f}, last_input_{0.0f}, throttle_f_{0.0f};
    float desired_vel_{0.0f};
    bool first_{true};
};

// averageAbsGyroRates(): deg/s
[[nodiscard]] inline float average_abs_gyro(float roll, float pitch, float yaw) noexcept {
    return (std::fabs(roll) + std::fabs(pitch) + std::fabs(yaw)) / 3.0f;
}

// isMulticopterFlying()
[[nodiscard]] inline bool is_multicopter_flying(const McAltitudeConfig& cfg, float throttle_us, float avg_gyro_dps) noexcept {
    return throttle_us > cfg.hover_throttle && avg_gyro_dps > 7.0f;
}

// isMulticopterLandingDetected()
class McLandingDetector {
public:
    void reset() noexcept { *this = McLandingDetector{}; }

    [[nodiscard]] bool update(const McAltitudeConfig& cfg, McAltitudeController::Mode mode, float vel_up,
                              float vel_xy, float avg_gyro_dps, float throttle_us, bool height_valid, float dt) noexcept {
        const float sens = cfg.land_detect_sensitivity / 5.0f;
        const bool vel_ok = std::fabs(vel_up) < 100.0f * sens && vel_xy < 100.0f * sens;
        bool possible = false;
        if (mode == McAltitudeController::Mode::Land) {
            // 40 us below the average descent throttle, once the throttle had 1 s to settle
            settle_ms_ += dt * 1000.0f;
            if (settle_ms_ < 1000.0f) return false;
            thr_sum_ += static_cast<double>(throttle_us);
            thr_n_ += 1.0;
            possible = throttle_us < static_cast<float>(thr_sum_ / thr_n_) - 40.0f && vel_ok;
        } else {
            possible = vel_ok && avg_gyro_dps < 4.0f * sens;
        }
        held_ms_ = possible ? held_ms_ + dt * 1000.0f : 0.0f;
        return held_ms_ > (height_valid ? 1000.0f : 5000.0f) + cfg.auto_disarm_delay_ms;
    }

private:
    float held_ms_{0.0f}, settle_ms_{0.0f};
    double thr_sum_{0.0}, thr_n_{0.0};
};

} // namespace abstractx::flight

#endif // FLIGHT_MC_ALTITUDE_CONTROL_HPP
