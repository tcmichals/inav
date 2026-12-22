/*
 * Copyright (C) 2026 Tim Michals
 * Copyright (C) 2016-2026 INAV Contributors (Konstantin Sharlaimov, et al.)
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `inav-abstractx` - Production Inertial-Complementary 3D Position & Altitude Estimator
 *
 * Ported / derived from upstream reference C source files:
 *   - Upstream INAV: src/main/navigation/navigation_pos_estimator.c
 *
 * Features:
 * 1. 2nd-Order Earth-Frame Inertial Kinematic Integration (1kHz–16kHz).
 * 2. Barometer Altitude Innovation Fusion (100Hz) with Continuous Accel Z-Bias (b_a,z) Tracking.
 * 3. GPS 3D Position & Velocity Innovation Fusion (10Hz) with Glitch Gating & HDOP Validation.
 * 4. Earth-Frame Coordinate Acceleration with Centrifugal & Gravity Removal.
 * 5. Ground Zero & Barometer Surface Calibration.
 *
 * Standards: MISRA C++:2023, NASA/JPL Power of 10 (Zero dynamic allocation, [[nodiscard]], const noexcept)
 */

#ifndef FLIGHT_POS_ESTIMATOR_HPP
#define FLIGHT_POS_ESTIMATOR_HPP


#include <cstdint>
#include <array>
#include <cmath>
#include <algorithm>
#include "attitude.hpp"

namespace abstractx::flight {

struct EstimatorState {
    // Position in Earth NED frame (meters)
    float pos_n_m{0.0f}; // North
    float pos_e_m{0.0f}; // East
    float pos_d_m{0.0f}; // Down (-altitude)

    // Velocity in Earth NED frame (m/s)
    float vel_n_m_s{0.0f};
    float vel_e_m_s{0.0f};
    float vel_d_m_s{0.0f};

    // Estimated Accelerometer Biases (m/s^2)
    float bias_acc_x{0.0f};
    float bias_acc_y{0.0f};
    float bias_acc_z{0.0f};

    // Health & Validation Status
    bool is_healthy{true};
    bool baro_healthy{false};
    bool height_healthy{false};     // height and vertical speed are corrected by a barometer or by GPS
    bool gps_healthy{false};
    bool gps_glitch_detected{false};
    uint8_t satellites{0};
    float eph_m{99.0f};             // horizontal accuracy of the last GPS fix
};

struct EstimatorConfig {
    // Barometer Fusion Weights (INAV defaults)
    float w_z_baro_pos{0.35f};      // Altitude innovation weight
    float w_z_baro_vel{0.15f};      // Vertical velocity innovation weight
    float w_z_baro_bias{0.02f};     // Accelerometer Z-bias learning rate

    // GPS weights, per second: INAV's defaults and formulas (navigation_pos_estimator.c)
    float w_xy_gps_pos{1.0f};       // inav_w_xy_gps_p
    float w_xy_gps_vel{2.0f};       // inav_w_xy_gps_v
    float w_z_gps_pos{0.35f};       // inav_w_z_gps_p
    float w_z_gps_vel{0.35f};       // inav_w_z_gps_v
    float w_acc_bias{0.01f};        // inav_w_acc_bias
    float gps_timeout_s{1.5f};      // INAV_GPS_TIMEOUT_MS

    // GPS Glitch & Health Gating
    float max_eph_epv_m{10.0f};     // inav_max_eph_epv
    uint8_t min_satellites{6};      // gps_min_sats
    float max_gps_pos_jump_m{15.0f};// Maximum allowable single-frame position jump (m)
    uint8_t gps_reaccept_frames{10};// Consistent rejected fixes in a row that re-seat the estimate (0 = never)
};

class InertialPosEstimator {
public:
    using Config = EstimatorConfig;

    constexpr InertialPosEstimator() noexcept = default;
    constexpr explicit InertialPosEstimator(const Config& config) noexcept
        : config_(config) {}

    void set_config(const Config& config) noexcept {
        config_ = config;
    }

    [[nodiscard]] const Config& get_config() const noexcept {
        return config_;
    }

    void reset() noexcept {
        state_ = EstimatorState{};
        baro_ground_alt_m_ = 0.0f;
        baro_calibrated_ = false;
        gps_ground_set_ = false;
        gps_age_s_ = 0.0f;
        gps_dt_s_ = 0.0f;
        gps_height_age_s_ = 0.0f;
        gps_origin_lat_ = 0.0;
        gps_origin_lon_ = 0.0;
        gps_origin_set_ = false;
        rejected_count_ = 0u;
        rejected_pos_n_m_ = 0.0f;
        rejected_pos_e_m_ = 0.0f;
    }

    // -------------------------------------------------------------------------
    // 1. Inertial Prediction Step (Runs at Flight Loop Rate: 1kHz–16kHz)
    // -------------------------------------------------------------------------
    void predict_imu(const Axis3f& accel_body_g, const InavImu& ahrs, float dt_s) noexcept {
        if (dt_s <= 0.00001f || dt_s > 0.1f) dt_s = 0.001f;

        constexpr float GRAVITY_MSS = 9.80665f;

        // Convert body acceleration from Gs to m/s^2
        Axis3f acc_body_mss{
            accel_body_g.roll  * GRAVITY_MSS,
            accel_body_g.pitch * GRAVITY_MSS,
            accel_body_g.yaw   * GRAVITY_MSS
        };

        // Rotate the measured specific force into the earth frame. rotate_body_to_earth() gives
        // (North, East, Up): the body is x forward, y left, z up, and only y is negated, so a level
        // vehicle at rest reads +1 g on the third axis.
        Axis3f acc_earth = ahrs.rotate_body_to_earth(acc_body_mss);

        // Acceleration Down = gravity - specific force Up: 0 at rest, negative in a climb
        // (1.2 g level: 9.80665 - 11.76798 = -1.96133 m/s^2, the height grows).
        acc_earth.yaw = GRAVITY_MSS - acc_earth.yaw;

        // Apply learned accelerometer biases
        acc_earth.roll  -= state_.bias_acc_x;
        acc_earth.pitch -= state_.bias_acc_y;
        acc_earth.yaw   -= state_.bias_acc_z;

        // 2nd-Order Kinematic Integration:
        // p = p + v*dt + 0.5*a*dt^2
        // v = v + a*dt
        state_.pos_n_m += state_.vel_n_m_s * dt_s + 0.5f * acc_earth.roll  * dt_s * dt_s;
        state_.pos_e_m += state_.vel_e_m_s * dt_s + 0.5f * acc_earth.pitch * dt_s * dt_s;
        state_.pos_d_m += state_.vel_d_m_s * dt_s + 0.5f * acc_earth.yaw   * dt_s * dt_s;

        state_.vel_n_m_s += acc_earth.roll  * dt_s;
        state_.vel_e_m_s += acc_earth.pitch * dt_s;
        state_.vel_d_m_s += acc_earth.yaw   * dt_s;

        // A receiver that stops sending must not stay healthy
        gps_age_s_ += dt_s;
        gps_height_age_s_ += dt_s;
        if (gps_age_s_ > config_.gps_timeout_s) state_.gps_healthy = false;
        state_.height_healthy = state_.baro_healthy || (gps_ground_set_ && gps_height_age_s_ <= config_.gps_timeout_s);
    }



    // -------------------------------------------------------------------------
    // 2. Barometer Altitude Correction Step (50Hz – 100Hz)
    // -------------------------------------------------------------------------
    void correct_baro(float raw_baro_alt_m) noexcept {
        if (!baro_calibrated_) {
            baro_ground_alt_m_ = raw_baro_alt_m;
            baro_calibrated_ = true;
            state_.baro_healthy = true;
            return;
        }

        // Relative altitude above ground (Z is Down in NED, so height is -pos_d_m)
        const float relative_baro_alt = raw_baro_alt_m - baro_ground_alt_m_;
        const float estimated_height = -state_.pos_d_m;

        // Innovation residual
        const float innov_alt = relative_baro_alt - estimated_height;

        // Apply complementary correction to Down position and velocity
        state_.pos_d_m -= config_.w_z_baro_pos * innov_alt;
        state_.vel_d_m_s -= config_.w_z_baro_vel * innov_alt;

        // Track continuous accelerometer Z bias
        state_.bias_acc_z += config_.w_z_baro_bias * innov_alt;
        state_.bias_acc_z = std::clamp(state_.bias_acc_z, -1.5f, 1.5f); // Bias safety limit (m/s^2)

        state_.baro_healthy = true;
    }

    // -------------------------------------------------------------------------
    // 3. GPS 3D Position & Velocity Correction Step (5Hz – 10Hz)
    // -------------------------------------------------------------------------
    void correct_gps(
        double lat_deg, 
        double lon_deg, 
        float alt_msl_m,   // see correct_gps_height()
        float vel_n_m_s, 
        float vel_e_m_s, 
        float eph_m,        // horizontal accuracy
        uint8_t satellites) noexcept {

        (void)alt_msl_m;
        state_.satellites = satellites;
        state_.eph_m = eph_m;

        // GPS Glitch & Quality Gating
        if (!(eph_m < config_.max_eph_epv_m) || satellites < config_.min_satellites) {
            state_.gps_healthy = false;
            state_.gps_glitch_detected = true;
            return; // Reject low-quality GPS frames
        }

        // Initialize GPS home origin on first valid 3D fix
        if (!gps_origin_set_) {
            gps_origin_lat_ = lat_deg;
            gps_origin_lon_ = lon_deg;
            gps_origin_set_ = true;
            accept_fix();
            state_.gps_glitch_detected = false;
            return;
        }

        // Convert WGS84 Lat/Lon to local Flat-Earth NED meters relative to origin
        constexpr double DEG_TO_RAD = 0.017453292519943295;
        constexpr double EARTH_RADIUS_M = 6371000.0;

        const double d_lat = (lat_deg - gps_origin_lat_) * DEG_TO_RAD;
        const double d_lon = (lon_deg - gps_origin_lon_) * DEG_TO_RAD;
        const double lat_rad = gps_origin_lat_ * DEG_TO_RAD;

        const float gps_pos_n = static_cast<float>(d_lat * EARTH_RADIUS_M);
        const float gps_pos_e = static_cast<float>(d_lon * EARTH_RADIUS_M * std::cos(lat_rad));

        // Glitch detection: Check for unrealistic single-frame position jump
        const float pos_diff_n = gps_pos_n - state_.pos_n_m;
        const float pos_diff_e = gps_pos_e - state_.pos_e_m;
        const float jump_distance = std::sqrt(pos_diff_n * pos_diff_n + pos_diff_e * pos_diff_e);

        if (jump_distance > config_.max_gps_pos_jump_m) {
            // A fix far from the estimate is a glitch, unless the receiver keeps reporting the same
            // place: then the estimate is the one that is wrong (it drifted with no correction), and
            // rejecting for ever would leave it wrong for ever. After gps_reaccept_frames rejected
            // fixes in a row, each within the jump limit of the one before, the estimate is set to
            // the GPS position and velocity.
            const float step_n = gps_pos_n - rejected_pos_n_m_;
            const float step_e = gps_pos_e - rejected_pos_e_m_;
            const bool consistent = (rejected_count_ > 0u) &&
                (std::sqrt(step_n * step_n + step_e * step_e) <= config_.max_gps_pos_jump_m);
            rejected_count_ = consistent ? static_cast<uint8_t>(rejected_count_ + 1u) : uint8_t{1u};
            rejected_pos_n_m_ = gps_pos_n;
            rejected_pos_e_m_ = gps_pos_e;

            if (config_.gps_reaccept_frames == 0u || rejected_count_ < config_.gps_reaccept_frames) {
                state_.gps_glitch_detected = true;
                return; // Reject glitch frame
            }
            state_.pos_n_m = gps_pos_n;
            state_.pos_e_m = gps_pos_e;
            state_.vel_n_m_s = vel_n_m_s;
            state_.vel_e_m_s = vel_e_m_s;
            rejected_count_ = 0u;
            state_.gps_glitch_detected = false;
            accept_fix();
            return;
        }

        rejected_count_ = 0u;
        state_.gps_glitch_detected = false;
        accept_fix();

        correct_axis(pos_diff_n, vel_n_m_s - state_.vel_n_m_s, config_.w_xy_gps_pos, config_.w_xy_gps_vel,
                     state_.pos_n_m, state_.vel_n_m_s, state_.bias_acc_x);
        correct_axis(pos_diff_e, vel_e_m_s - state_.vel_e_m_s, config_.w_xy_gps_pos, config_.w_xy_gps_vel,
                     state_.pos_e_m, state_.vel_e_m_s, state_.bias_acc_y);
    }

    // Height and vertical speed from GPS, for a vehicle without a barometer. Call it after
    // correct_gps() with the same fix: a fix that was refused there is not used here.
    void correct_gps_height(float alt_msl_m, float vel_d_m_s, float epv_m) noexcept {
        if (!(epv_m < config_.max_eph_epv_m)) return;
        if (state_.baro_healthy || !state_.gps_healthy || state_.gps_glitch_detected) return;
        gps_height_age_s_ = 0.0f;
        if (!gps_ground_set_) {
            // First fix: this height is zero, and the estimate is set to GPS (EST_Z_VALID not set in INAV)
            gps_ground_alt_m_ = alt_msl_m;
            gps_ground_set_ = true;
            state_.pos_d_m = 0.0f;
            state_.vel_d_m_s = vel_d_m_s;
            return;
        }
        correct_axis(-(alt_msl_m - gps_ground_alt_m_) - state_.pos_d_m, vel_d_m_s - state_.vel_d_m_s,
                     config_.w_z_gps_pos, config_.w_z_gps_vel, state_.pos_d_m, state_.vel_d_m_s, state_.bias_acc_z);
    }

    [[nodiscard]] const EstimatorState& state() const noexcept { return state_; }
    [[nodiscard]] float altitude_m() const noexcept { return -state_.pos_d_m; }
    [[nodiscard]] float speed_horizontal_m_s() const noexcept {
        return std::sqrt(state_.vel_n_m_s * state_.vel_n_m_s + state_.vel_e_m_s * state_.vel_e_m_s);
    }

private:
    static constexpr float kMaxAccBias = 9.80665f * 0.25f;   // INAV_ACC_BIAS_ACCEPTANCE_VALUE

    void accept_fix() noexcept {
        state_.gps_healthy = true;
        gps_dt_s_ = std::min(gps_age_s_, config_.gps_timeout_s);
        gps_age_s_ = 0.0f;
    }

    // One axis of INAV's GPS correction. INAV adds its bias to the acceleration, here it is
    // subtracted, so the sign is the other way round.
    void correct_axis(float pos_res, float vel_res, float w_p, float w_v, float& pos, float& vel, float& bias) const noexcept {
        pos += pos_res * w_p * gps_dt_s_;
        vel += vel_res * w_v * gps_dt_s_;
        const float corr = gps_dt_s_ * (pos_res * w_p * w_p + vel_res * w_v * w_v);
        bias = std::clamp(bias - corr * config_.w_acc_bias, -kMaxAccBias, kMaxAccBias);
    }

    Config config_{};
    EstimatorState state_{};

    float baro_ground_alt_m_{0.0f};
    bool baro_calibrated_{false};
    float gps_ground_alt_m_{0.0f};
    bool gps_ground_set_{false};
    float gps_age_s_{0.0f};         // since the last accepted fix
    float gps_height_age_s_{0.0f};  // since the last height from GPS
    float gps_dt_s_{0.0f};          // between the last two accepted fixes

    double gps_origin_lat_{0.0};
    double gps_origin_lon_{0.0};
    bool gps_origin_set_{false};

    // Glitch re-acceptance: the last rejected fix and how many consistent ones came in a row
    uint8_t rejected_count_{0};
    float rejected_pos_n_m_{0.0f};
    float rejected_pos_e_m_{0.0f};
};

// INAV Position Estimator Aliases
using PosEstimator = InertialPosEstimator;
using InavPosEstimator = InertialPosEstimator;

} // namespace abstractx::flight

#endif // FLIGHT_POS_ESTIMATOR_HPP

