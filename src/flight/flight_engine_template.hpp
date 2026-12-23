/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Compile-Time C++20 Templated Flight Control Engine Driver
 *
 * Eliminates preprocessor #ifdefs and virtual function vtables entirely.
 * Uses C++20 Concepts, Variadic Parameter Packs, and Fold Expressions.
 */

#ifndef FLIGHT_ENGINE_TEMPLATE_HPP
#define FLIGHT_ENGINE_TEMPLATE_HPP

#include "gps_tlp.hpp"
#include "asp_coro.hpp"
#include "tlp_ring.hpp"
#include "pcie_bar_map.hpp"
#include "imu_pcie_driver.hpp"
#include "baro_driver.hpp"
#include "mag_driver.hpp"
#include "gps_types.hpp"
#include "attitude.hpp"
#include "pos_estimator.hpp"
#include "gyro_analyse.hpp"
#include "loop_rate.hpp"
#include "pid.hpp"
#include "navigation.hpp"
#include "mixer.hpp"
#include "failsafe.hpp"
#include "arming_checker.hpp"
#include "ez_tune.hpp"
#include "wind_estimator.hpp"
#include <concepts>
#include <tuple>
#include <type_traits>
#include <cstring>
#include <cmath>
#include <algorithm>

namespace abstractx::flight {

// ---------------------------------------------------------------------------
// C++20 Concept Definitions
// ---------------------------------------------------------------------------

template <typename T>
concept IsImuDriver = requires(const Tlp64& tlp) {
    { T::parse_tlp(tlp) };
};

template <typename T>
concept IsBaroDriver = requires(const Tlp64& tlp) {
    { T::parse_tlp(tlp) };
};

template <typename T>
concept IsGpsDriver = requires(T driver) {
    { driver.latest_sample() };
};

// ---------------------------------------------------------------------------
// C++20 Compile-Time Flight Control Engine Driver (100% INAV State Pipeline)
// ---------------------------------------------------------------------------
template <
    typename TargetPlatform,
    IsImuDriver  ImuDriver,
    IsBaroDriver BaroDriver,
    IsGpsDriver  GpsDriver,
    size_t MotorCount = 4
>
class FlightEngine {
public:
    constexpr FlightEngine(TargetPlatform& target, GpsDriver& gps) noexcept
        : target_(target), gps_driver_(gps) {}

    // Sensor packets for the flight loop. Filled on the AbstractX thread only: by the IMU stream
    // task, and by feed_telemetry() for a ring another thread or core writes.
    using TelemetryQueue = coro::AsyncQueue<Tlp64, 64>;

    // The flight loop, on AbstractX's runtime: spawned once (abstractx::spawn), then it waits for
    // the next sensor packet. Nothing calls resume() on it.
    coro::Task<void> run_loop(TelemetryQueue& telemetry, SpscTlpRing<64>& logging_ring) {
        ahrs_imu_.reset();
        pos_estimator_.reset();
        loop_rate_.reset();
        set_loop_time(1000u);
        nav_engine_.set_home(37.7749f, -122.4194f, 1000.0f);
        nav_engine_.set_mode(NavMode::ReturnToHome);
        wind_estimator_.init();

        // Execute INAV EZ-Tune Initialization (fc_init.c:524)
        auto ez_profile = ezTuneUpdate();
        (void)ez_profile;

        while (system_running_) {
            {
                // 1. Wait for the next TLP of the telemetry stream
                Tlp64 tlp = co_await telemetry.pop();

                // Asynchronous BAR Address Demultiplexing & Auto-DMA Stream Ingestion
                const uint32_t bar_id = tlp.wire.target_address & 0xF000u;
                const uint8_t tlp_type = tlp.wire.type;
                const uint8_t tag = tlp.tag();
                const bool is_stream = (tlp_type == ASP_TLP_TYPE_DMA_STREAM) || (tlp.channel() == Channel::Telemetry);

                // Event-Driven Barometer Altitude Correction (Asynchronous I2C DMA completion or Tag 4)
                if (bar_id == bar::BaroBase || (is_stream && tag == 4)) {
                    drivers::BaroSample baro = BaroDriver::parse_tlp(tlp);
                    pos_estimator_.correct_baro(static_cast<float>(baro.altitude_cm) * 0.01f);
                    (void)logging_ring.push(tlp);
                    continue;
                }

                // Event-Driven GPS Position & Velocity Correction (Asynchronous UART DMA completion or Tag 2)
                if (bar_id == bar::GpsBase || (is_stream && tag == drivers::gps::kGpsSampleTag) || (tlp.wire.target_address == 0x40005000u)) {
                    gps_driver_.accept(drivers::gps::gps_from_tlp(tlp));

                    const auto& gps_sample = gps_driver_.latest_sample();
                    if (gps_sample.valid) {
                        double lat_deg = static_cast<double>(gps_sample.latitude_1e7) / 1e7;
                        double lon_deg = static_cast<double>(gps_sample.longitude_1e7) / 1e7;
                        float alt_m  = static_cast<float>(gps_sample.altitude_cm) * 0.01f;
                        float vel_n = static_cast<float>(gps_sample.vel_n_cms) * 0.01f;
                        float vel_e = static_cast<float>(gps_sample.vel_e_cms) * 0.01f;
                        pos_estimator_.correct_gps(lat_deg, lon_deg, alt_m, vel_n, vel_e, static_cast<float>(gps_sample.eph_cm) * 0.01f, gps_sample.num_sats);
                        pos_estimator_.correct_gps_height(alt_m, static_cast<float>(gps_sample.vel_d_cms) * 0.01f, static_cast<float>(gps_sample.epv_cm) * 0.01f);
                    }
                    (void)logging_ring.push(tlp);
                    continue;
                }

                // Event-Driven Magnetometer 3D Vector Correction (Asynchronous I2C DMA completion or Tag 3)
                if (bar_id == bar::MagBase || (is_stream && tag == 3) || (tlp.wire.target_address == 0x40003000u)) {
                    drivers::MagSample mag = drivers::MagDriver::parse_tlp(tlp);
                    latest_mag_bf_ = Vector3f{mag.mag_mgauss[0], mag.mag_mgauss[1], mag.mag_mgauss[2]};
                    has_mag_ = true;
                    (void)logging_ring.push(tlp);
                    continue;
                }

                // Event-Driven Airspeed Dynamic Pressure (Asynchronous I2C DMA completion or Tag 5)
                if (bar_id == bar::PitotBase || (is_stream && tag == 5) || (tlp.wire.target_address == 0x4000A000u)) {
                    const uint8_t* raw = tlp.wire.payload;
                    uint16_t dp_raw = static_cast<uint16_t>(((raw[0] & 0x3Fu) << 8u) | raw[1]);
                    const float dp_psi = (static_cast<float>(dp_raw) - 1638.3f) * (1.0f / 13106.4f) - 0.5f;
                    const float dp_pa = dp_psi * 6894.757f;
                    if (dp_pa > 0.0f) {
                        latest_airspeed_m_s_ = std::sqrt((2.0f * dp_pa) / 1.225f);
                        has_airspeed_ = true;
                    }
                    (void)logging_ring.push(tlp);
                    continue;
                }

                // High-Rate IMU Path (DRDY Auto-DMA: Tag 1, bar::ImuBase, or default stream)
                auto imu = ImuDriver::parse_tlp(tlp);

                // Step time from the sample's own timestamp. The first sample, a timestamp that
                // does not advance and a gap over 0.1 s use the nominal 1 ms.
                float dt_s = 0.001f;
                if (last_imu_timestamp_ns_ != 0u && imu.timestamp_ns > last_imu_timestamp_ns_) {
                    const float measured = static_cast<float>(imu.timestamp_ns - last_imu_timestamp_ns_) * 1e-9f;
                    if (measured <= 0.1f) dt_s = measured;
                }
                if (loop_rate_.add(imu.timestamp_ns)) set_loop_time(loop_rate_.period_us());
                last_imu_timestamp_ns_ = imu.timestamp_ns;

                // 2. Dynamic Gyro Notch Spectral Analysis (INAV gyroanalyse.c)
                gyro_spectral_.push(0, imu.gyro_deg_s[0]);
                gyro_spectral_.push(1, imu.gyro_deg_s[1]);
                gyro_spectral_.push(2, imu.gyro_deg_s[2]);
                gyro_spectral_.update();

                if (gyro_spectral_.has_filter_update()) {
                    const size_t ax = gyro_spectral_.filter_update_axis();
                    std::array<float, DYN_NOTCH_PEAK_COUNT> peaks{
                        gyro_spectral_.center_frequency(ax, 0),
                        gyro_spectral_.center_frequency(ax, 1),
                        gyro_spectral_.center_frequency(ax, 2)
                    };
                    dynamic_notch_.update_frequencies(ax, peaks);
                }

                // Filter Gyro through Dynamic Notch
                Axis3f notch_filtered_gyro{
                    dynamic_notch_.apply(0, imu.gyro_deg_s[0]),
                    dynamic_notch_.apply(1, imu.gyro_deg_s[1]),
                    dynamic_notch_.apply(2, imu.gyro_deg_s[2])
                };

                Axis3f accel_g{
                    imu.accel_g[0],
                    imu.accel_g[1],
                    imu.accel_g[2]
                };

                last_accel_g_ = accel_g;
                last_gyro_dps_ = notch_filtered_gyro;

                // 3. INAV AHRS IMU State Estimation with Mag Fusion (INAV imu.c)
                Vector3f accel_v{accel_g.roll, accel_g.pitch, accel_g.yaw};
                Vector3f gyro_v{notch_filtered_gyro.roll, notch_filtered_gyro.pitch, notch_filtered_gyro.yaw};
                auto attitude = ahrs_imu_.update(
                    accel_v,
                    gyro_v,
                    dt_s,
                    has_mag_ ? &latest_mag_bf_ : nullptr
                );

                // Inertial Accel Prediction
                pos_estimator_.predict_imu(accel_g, ahrs_imu_, dt_s);

                // 5. INAV 3D Autonomous Guidance (INAV navigation.c)
                const auto& est_state = pos_estimator_.state();
                NavState nav_state{};
                nav_state.pos_x_m = est_state.pos_n_m;
                nav_state.pos_y_m = est_state.pos_e_m;
                nav_state.pos_z_m = est_state.pos_d_m;
                nav_state.vel_x_m_s = est_state.vel_n_m_s;
                nav_state.vel_y_m_s = est_state.vel_e_m_s;
                nav_state.vel_z_m_s = est_state.vel_d_m_s;
                nav_state.mode = NavMode::ReturnToHome;
                nav_state.home_set = true;

                NavCommand nav_cmd = nav_engine_.update(nav_state, dt_s);

                // Wind Velocity Estimation (INAV wind_estimator.c)
                (void)wind_estimator_.update(
                    nav_state.vel_x_m_s,
                    nav_state.vel_y_m_s,
                    attitude.yaw_deg,
                    latest_airspeed_m_s_,
                    has_airspeed_,
                    dt_s
                );

                // 6. Rate Control & PID Dynamics (INAV pid.c)
                // The navigation engine gives target ANGLES. The angle loop makes the rate setpoint:
                // level gain x (target angle - attitude), limited (PidController, pid.hpp).
                const Axis3f target_rates = pid_controller_.calculate_angle_mode_rates(
                    Axis3f{nav_cmd.target_roll_deg, nav_cmd.target_pitch_deg, 0.0f},
                    Axis3f{attitude.roll_deg, attitude.pitch_deg, attitude.yaw_deg},
                    nav_cmd.target_yaw_rate_deg_s);
                last_rate_setpoint_ = target_rates;

                PidState pid_out = pid_controller_.update(target_rates, notch_filtered_gyro, 0.5f, dt_s);

                // 7. Motor Mixing & DShot Telemetry Output (INAV mixer.c)
                // The mixer result is not sent to any motor: this engine has no arming and no failsafe.
                (void)quad_mixer_.mix(0.5f, pid_out);
                (void)logging_ring.push(tlp);
            }
        }

        co_return;
    }

    void stop() noexcept { system_running_ = false; }

    [[nodiscard]] const InavImu& ahrs_imu() const noexcept { return ahrs_imu_; }
    [[nodiscard]] const InavPosEstimator& pos_estimator() const noexcept { return pos_estimator_; }
    [[nodiscard]] const NavigationEngine& nav_engine() const noexcept { return nav_engine_; }
    [[nodiscard]] const Axis3f& last_rate_setpoint() const noexcept { return last_rate_setpoint_; }

    [[nodiscard]] const Axis3f& accel_g() const noexcept { return last_accel_g_; }
    [[nodiscard]] const Axis3f& gyro_dps() const noexcept { return last_gyro_dps_; }
    [[nodiscard]] const Vector3f& mag_mgauss() const noexcept { return latest_mag_bf_; }
    [[nodiscard]] uint32_t loop_time_us() const noexcept { return loop_rate_.period_us(); }

private:
    // INAV gives every filter the gyro loop time. Here it is the IMU's sample time, measured.
    void set_loop_time(uint32_t period_us) noexcept {
        const float dt_s = static_cast<float>(period_us) * 1e-6f;
        gyro_spectral_.init(100, period_us);
        dynamic_notch_.init(dt_s);
        pid_controller_.set_loop_time(dt_s);
    }

    TargetPlatform& target_;
    GpsDriver& gps_driver_;
    bool system_running_{true};

    InavImu ahrs_imu_{};
    InavPosEstimator pos_estimator_{};
    LoopRate loop_rate_{};
    GyroSpectralAnalyzer gyro_spectral_{};
    DynamicGyroNotchBank dynamic_notch_{};
    PidController pid_controller_{};
    NavigationEngine nav_engine_{};
    Mixer<MotorCount> quad_mixer_{presets::QuadX};
    FailsafeEngine failsafe_engine_{};
    WindEstimator wind_estimator_{};

    Vector3f latest_mag_bf_{0.0f, 0.0f, 0.0f};
    bool has_mag_{false};
    float latest_airspeed_m_s_{0.0f};
    bool has_airspeed_{false};
    uint64_t last_imu_timestamp_ns_{0};
    Axis3f last_rate_setpoint_{};
    Axis3f last_accel_g_{};
    Axis3f last_gyro_dps_{};
};

// Moves the packets waiting in a ring that another thread or core fills into the flight loop's
// queue. Call it on the AbstractX thread (the one that calls step()). Stops when the queue is full:
// the rest stays in the ring. Returns the number moved.
template <size_t N, size_t QueueCapacity>
inline size_t feed_telemetry(SpscTlpRing<N>& ring, coro::AsyncQueue<Tlp64, QueueCapacity>& queue) noexcept {
    size_t moved = 0u;
    Tlp64 tlp{};
    while (moved < N && !queue.full() && ring.pop(tlp)) {
        (void)queue.try_push(tlp);
        ++moved;
    }
    return moved;
}

} // namespace abstractx::flight

#endif // FLIGHT_ENGINE_TEMPLATE_HPP

