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
#include "flight_control.hpp"
#include "rc_tlp.hpp"
#include "sensors/sensor_calibration.hpp"
#include "abstractx/hal/platform.hpp"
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

                // RC channels (Tag 6). A packet with a bad pulse is no packet: the link then goes stale.
                if (is_stream && tag == drivers::rc::kRcSampleTag) {
                    if (drivers::rc::rc_from_tlp(tlp, rc_channels_)) {
                        rc_received_ = true;
                        rc_last_ns_ = now_ns_;
                    }
                    (void)logging_ring.push(tlp);
                    continue;
                }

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
                uint64_t step_ns = 1000000u;
                if (last_imu_timestamp_ns_ != 0u && imu.timestamp_ns > last_imu_timestamp_ns_) {
                    step_ns = imu.timestamp_ns - last_imu_timestamp_ns_;
                    const float measured = static_cast<float>(imu.timestamp_ns - last_imu_timestamp_ns_) * 1e-9f;
                    if (measured <= 0.1f) dt_s = measured;
                }
                now_ns_ += step_ns;   // the engine's time, for the age of the RC and the failsafe delays
                if (loop_rate_.add(imu.timestamp_ns)) {
                    set_loop_time(loop_rate_.period_us());
                    start_gyro_calibration(loop_rate_.period_us());
                }
                last_imu_timestamp_ns_ = imu.timestamp_ns;

                // Gyro zero at start-up, as INAV (sensors/gyro.c): 2 s at rest, again if it moved. Until it
                // is known the rates are 0 and arming is refused.
                if (loop_rate_.known() && !gyro_ready_) {
                    gyro_ready_ = gyro_zero_.update_gyro_calibration(
                        Axis3f{imu.gyro_deg_s[0], imu.gyro_deg_s[1], imu.gyro_deg_s[2]});
                }
                const Axis3f gyro_dps = gyro_ready_
                    ? gyro_zero_.calibrate_gyro(Axis3f{imu.gyro_deg_s[0], imu.gyro_deg_s[1], imu.gyro_deg_s[2]}, imu.temperature_c)
                    : Axis3f{};

                // 2. Dynamic Gyro Notch Spectral Analysis (INAV gyroanalyse.c)
                gyro_spectral_.push(0, gyro_dps.roll);
                gyro_spectral_.push(1, gyro_dps.pitch);
                gyro_spectral_.push(2, gyro_dps.yaw);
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
                    dynamic_notch_.apply(0, gyro_dps.roll),
                    dynamic_notch_.apply(1, gyro_dps.pitch),
                    dynamic_notch_.apply(2, gyro_dps.yaw)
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
                // As INAV: the 10x start-up gain only while disarmed and within 20 s of the start
                ahrs_imu_.set_armed_state(output_.armed);
                ahrs_imu_.update_boot_time(static_cast<uint32_t>(now_ns_ / 1000000u));
                auto attitude = ahrs_imu_.update(
                    accel_v,
                    gyro_v,
                    dt_s,
                    has_mag_ ? &latest_mag_bf_ : nullptr
                );

                // Inertial Accel Prediction
                pos_estimator_.predict_imu(accel_g, ahrs_imu_, dt_s);

                const auto& est_state = pos_estimator_.state();

                // Wind Velocity Estimation (INAV wind_estimator.c)
                (void)wind_estimator_.update(est_state.vel_n_m_s, est_state.vel_e_m_s, attitude.yaw_deg,
                                             latest_airspeed_m_s_, has_airspeed_, dt_s);

                // 6. RC, arming, failsafe, flight mode, PID and mixer (flight_control.hpp). Nothing sends
                // output_.motors to an ESC yet.
                ControlInput in{};
                in.rc = rc_channels_;
                in.rc_fresh = rc_received_ && now_ns_ - rc_last_ns_ <= FlightControl::kRcMaxAgeNs;
                in.now_ns = now_ns_;
                in.dt_s = dt_s;
                in.attitude = attitude;
                in.gyro_dps = notch_filtered_gyro;
                in.pos_ned_m = {est_state.pos_n_m, est_state.pos_e_m, est_state.pos_d_m};
                in.vel_ned_m_s = {est_state.vel_n_m_s, est_state.vel_e_m_s, est_state.vel_d_m_s};
                in.gps_healthy = est_state.gps_healthy;
                in.height_ok = est_state.height_healthy;
                in.calibrating = !gyro_ready_;
                output_ = control_.step(in);
                ++imu_samples_;
                (void)logging_ring.push(tlp);
            }
        }

        co_return;
    }

    // The flight loop runs only when a sample comes, so another task has to see that none comes. Spawn it
    // beside run_loop(). 20 to 30 ms without an IMU sample: motors stop. 200 ms: disarmed.
    coro::Task<void> watch_imu() {
        uint32_t seen = 0u;
        uint32_t quiet = 0u;
        while (system_running_) {
            (void)co_await hal::get_timer_driver().sleep_ms_async(kWatchPeriodMs);
            quiet = (imu_samples_ != seen) ? 0u : quiet + 1u;
            seen = imu_samples_;
            if (quiet >= kDisarmAfter) control_.disarm();
            if (quiet >= kStopAfter) {
                output_.motors.fill(FlightControl::kMotorStopUs);
                output_.armed = control_.armed();
                output_.arming_prevent_flags |= static_cast<uint32_t>(ArmingPreventReason::NoImu);
            }
        }
        co_return;
    }

    void stop() noexcept { system_running_ = false; }

    [[nodiscard]] const ControlOutput& output() const noexcept { return output_; }
    [[nodiscard]] const std::array<uint16_t, 16>& rc_channels() const noexcept { return rc_channels_; }
    [[nodiscard]] bool home_set() const noexcept { return control_.home_set(); }

    [[nodiscard]] const InavImu& ahrs_imu() const noexcept { return ahrs_imu_; }
    [[nodiscard]] const InavPosEstimator& pos_estimator() const noexcept { return pos_estimator_; }
    [[nodiscard]] const Axis3f& last_rate_setpoint() const noexcept { return output_.rate_setpoint_dps; }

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
        control_.set_loop_time(dt_s);
    }

    void start_gyro_calibration(uint32_t period_us) noexcept {
        sensors::GyroCalConfig cfg{};
        cfg.sample_target = static_cast<uint16_t>(kGyroCalibrationUs / period_us);   // 100..10000 us: 200..20000
        gyro_zero_.init(cfg);
        gyro_ready_ = false;
    }

    static constexpr uint32_t kGyroCalibrationUs = 2000000u;   // INAV's CALIBRATING_GYRO_TIME_MS
    static constexpr uint32_t kWatchPeriodMs = 10u, kStopAfter = 2u, kDisarmAfter = 20u;

    TargetPlatform& target_;
    GpsDriver& gps_driver_;
    bool system_running_{true};

    InavImu ahrs_imu_{};
    InavPosEstimator pos_estimator_{};
    LoopRate loop_rate_{};
    GyroSpectralAnalyzer gyro_spectral_{};
    DynamicGyroNotchBank dynamic_notch_{};
    static_assert(MotorCount == 4, "FlightControl mixes a quad");
    FlightControl control_{};
    ControlOutput output_{.arming_prevent_flags = static_cast<uint32_t>(ArmingPreventReason::NoImu) |
                                                  static_cast<uint32_t>(ArmingPreventReason::NoRcLink)};
    sensors::SensorCalibrationEngine gyro_zero_{};
    bool gyro_ready_{false};
    std::array<uint16_t, 16> rc_channels_{1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000,
                                          1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000};
    bool rc_received_{false};
    uint64_t rc_last_ns_{0};
    uint64_t now_ns_{0};
    uint32_t imu_samples_{0};
    WindEstimator wind_estimator_{};

    Vector3f latest_mag_bf_{0.0f, 0.0f, 0.0f};
    bool has_mag_{false};
    float latest_airspeed_m_s_{0.0f};
    bool has_airspeed_{false};
    uint64_t last_imu_timestamp_ns_{0};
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

