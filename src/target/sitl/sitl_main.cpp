/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Dedicated Linux SITL Desktop Entry Point
 *
 * Runs the hardware simulator, Boost.Asio MSP TCP server (port 5760),
 * EKF3 fusion, PID controller, 3D RTH navigation, and background blackbox logger.
 */

#include <iostream>
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>
#include <variant>

#include "posix_tcp_transport.hpp"
#include "abstractx/abstractx.hpp"
#include "abstractx/host/posix_host.hpp"
#include "asp_tlp64.hpp"
#include "pcie_bar_map.hpp"
#include "tlp_ring.hpp"
#include "config_registry.hpp"
#include "msp_protocol.hpp"
#include "msp_server.hpp"
#include "msp_transport.hpp"
#include "blackbox_logger.hpp"
#include "target_interface.hpp"
#include "pid.hpp"
#include "attitude.hpp"
#include "navigation.hpp"
#include "mixer.hpp"
#include "ekf3.hpp"
#include "failsafe.hpp"
#include "arming_checker.hpp"
#include "icm42688p.hpp"
#include "imu_board.hpp"
#include "esc_dshot_driver.hpp"
#include "gps_driver.hpp"
#include "hardware_simulator.hpp"
#include "flight_control.hpp"
#include "linux_rt_hardener.hpp"

using namespace abstractx;

// Global System State & SPSC Rings
static std::atomic<bool> g_system_running{true};
static SpscTlpRing<64> g_logging_ring;

// The bus to the simulated board: the driver's requests go out, completions and the IMU's
// DMA_STREAM samples come back. The simulator answers it as a board's IoEngine does.
static SpscTlpRing<> g_bus_tx;
static SpscTlpRing<> g_bus_rx;
static coro::CoroutineIoEngine g_io{g_bus_tx, g_bus_rx};
static std::atomic<uint32_t> g_imu_samples{0};

// SITL Peripherals & GPS Driver
static sitl::HardwareSimulator g_hw_sim;
static drivers::gps::GpsDriver g_gps_driver;

// Flight Control Engine Modules
static flight::Ekf3Filter g_ekf3;
// RC, arming (ArmingChecker + arm switch transition), failsafe, flight modes, PID and mixer
static flight::FlightControl g_flight_control;

// POSIX TCP MSP Server & Blackbox Logger
static msp::MspServer<msp::PosixTcpTransport> g_msp_server{5760};
static logging::BlackboxLogger g_blackbox_logger;
static msp::MspLiveState g_msp_live_state;

static void signal_handler(int /*sig*/) {
    g_system_running.store(false, std::memory_order_relaxed);
    posix_host::stop();   // an atomic store and a write(): safe in a signal handler
}

static void update_msp_live_state(bool is_armed, const std::array<uint16_t, 4>& motors, const std::array<uint16_t, 16>& rc) {
    const auto& ekf_state = g_ekf3.state();
    g_msp_live_state.roll_decideg  = static_cast<int16_t>(ekf_state.attitude.roll_deg * 10.0f);
    g_msp_live_state.pitch_decideg = static_cast<int16_t>(ekf_state.attitude.pitch_deg * 10.0f);
    g_msp_live_state.yaw_deg       = static_cast<int16_t>(ekf_state.attitude.yaw_deg);
    g_msp_live_state.altitude_cm   = static_cast<int32_t>(g_hw_sim.altitude_m() * 100.0f);
    g_msp_live_state.vario_cms     = static_cast<int16_t>(g_hw_sim.vario_m_s() * 100.0f);
    g_msp_live_state.sensor_flags  = 0x31; // ACC | BARO | GPS
    g_msp_live_state.cycle_time_us = 1000;
    g_msp_live_state.arming_flags  = is_armed ? 1 : 0;
    for (size_t i = 0; i < 4; ++i) {
        g_msp_live_state.motor_us[i] = motors[i];
    }
    g_msp_live_state.rc_channels = rc;
}

// ---------------------------------------------------------------------------
// Tasks on AbstractX's runtime: spawned once, then the host steps the runtime
// ---------------------------------------------------------------------------

// The SITL aircraft has no barometer (docs/SITL_SIMULATOR.md): the simulator sends IMU samples
// only, and no telemetry packet is read as barometer data.

// GPS correction from the driver's latest fix, when it has one
static void correct_from_gps() noexcept {
    const drivers::gps::GpsSample gps_sample = g_gps_driver.latest_sample();
    if (!gps_sample.valid) {
        return;
    }
    float lat_deg = static_cast<float>(gps_sample.latitude_1e7) / 1e7f;
    float lon_deg = static_cast<float>(gps_sample.longitude_1e7) / 1e7f;
    float alt_cm  = static_cast<float>(gps_sample.altitude_cm);
    std::array<float, 3> vel_ned_cms{
        static_cast<float>(gps_sample.vel_n_cms),
        static_cast<float>(gps_sample.vel_e_cms),
        static_cast<float>(gps_sample.vel_d_cms)
    };
    g_ekf3.correct_gps(lat_deg, lon_deg, alt_cm * 0.01f, vel_ned_cms[0] * 0.01f, vel_ned_cms[1] * 0.01f, static_cast<float>(gps_sample.eph_cm) * 0.01f, gps_sample.num_sats);
}

// The simulated board, 1 kHz: answers the bus, steps the physics (one IMU sample per step once
// the driver has armed the stream) and hands completions and samples to the waiting coroutines.
static coro::Task<void> simulator_task() {
    while (g_system_running.load(std::memory_order_relaxed)) {
        g_hw_sim.service_bus(g_bus_tx, g_bus_rx);
        g_hw_sim.step(1000, g_bus_rx);
        (void)g_io.poll_completions();
        (void)co_await hal::get_timer_driver().sleep_ms_async(1u);
    }
    co_return;
}

static void stop_system(const char* why) noexcept {
    std::cerr << "SITL: " << why << "\n";
    g_system_running.store(false, std::memory_order_relaxed);
    posix_host::stop();
}

// Flight loop: brings the IMU up with INAV's driver, then runs once per IMU sample
static coro::Task<void> run_flight_loop() {
    g_ekf3.reset();

    const auto& sc = ConfigRegistry::get().sensor;
    const target::common::ImuBoard board = target::common::imu_board(sc);
    drivers::imu::Icm42688p imu_driver{g_io, board.dev, target::common::imu_config(sc)};

    // A completion that never arrives must not hang the boot: both steps are bounded.
    constexpr uint32_t kImuInitTimeoutUs = 1'000'000u;
    const auto init = co_await coro::with_timeout(imu_driver.init_async(), hal::get_timer_driver(), kImuInitTimeoutUs);
    const auto* init_result = std::get_if<0>(&init);
    if (init_result == nullptr || *init_result != drivers::imu::ImuInitResult::Ok) {
        stop_system(init_result == nullptr ? "IMU init timed out" : "IMU init failed");
        co_return;
    }
    const auto armed = co_await coro::with_timeout(imu_driver.arm_drdy_stream(board.drdy), hal::get_timer_driver(),
                                                   kImuInitTimeoutUs);
    const auto* armed_ok = std::get_if<0>(&armed);
    if (armed_ok == nullptr || !*armed_ok) {
        stop_system("IMU DRDY stream not armed");
        co_return;
    }

    uint64_t step_count = 0;
    while (g_system_running.load(std::memory_order_relaxed)) {
        {
            // Wait for the next IMU sample (one DMA_STREAM TLP per DRDY edge)
            Tlp64 tlp = co_await g_io.async_await_stream(Channel::Telemetry);
            if (tlp.wire.type != ASP_TLP_TYPE_DMA_STREAM) {
                stop_system("IMU stream refused");   // a second waiter on the channel
                co_return;
            }
            step_count++;
            g_imu_samples.fetch_add(1u, std::memory_order_relaxed);

            drivers::imu::ImuSample imu = drivers::imu::Icm42688p::parse_sample(tlp);
            g_ekf3.predict_imu(imu);

            if (step_count % 5 == 0) {
                correct_from_gps();
            }

            // 3. RC from the MSP server with its receive age: stale RC is lost RC
            const uint64_t now_ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
            const auto rc_in = g_msp_server.rc_input(now_ns);

            const auto& ekf_state = g_ekf3.state();
            flight::ControlInput in{};
            in.rc = rc_in.channels;
            in.rc_fresh = rc_in.fresh(flight::FlightControl::kRcMaxAgeNs);
            in.now_ns = now_ns;
            in.dt_s = 0.001f;
            in.attitude = ekf_state.attitude;
            in.gyro_dps = flight::Axis3f{imu.gyro_deg_s[0], imu.gyro_deg_s[1], imu.gyro_deg_s[2]};
            in.pos_ned_m = {ekf_state.pos_ned_cm[0] / 100.0f, ekf_state.pos_ned_cm[1] / 100.0f,
                            ekf_state.pos_ned_cm[2] / 100.0f};
            in.vel_ned_m_s = {g_ekf3.pos_estimator().state().vel_n_m_s, g_ekf3.pos_estimator().state().vel_e_m_s,
                              g_ekf3.pos_estimator().state().vel_d_m_s};
            in.gps_healthy = g_ekf3.pos_estimator().state().gps_healthy;
            in.height_ok = g_ekf3.pos_estimator().state().height_healthy;
            in.imu_ok = ekf_state.is_healthy;

            // 4. Arming, failsafe, flight mode, rate PID and QuadX mixing. Disarmed: 1000 on all motors.
            const flight::ControlOutput out = g_flight_control.step(in);
            g_ekf3.set_armed_state(out.armed);
            for (size_t i = 0; i < 4; ++i) {
                g_hw_sim.set_motor(i, out.motors[i]);
            }

            update_msp_live_state(out.armed, out.motors, in.rc);
            g_msp_live_state.inav_arming_flags = flight::inav_arming_flags(out.arming_prevent_flags, out.armed);
            g_msp_server.update_live_state(g_msp_live_state);

            (void)g_logging_ring.push(tlp);
        }
    }

    co_return;
}

int main() {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    // Harden Linux Real-Time Environment (Isolated Core 3, SCHED_FIFO 99)
    target::sitl::LinuxRtHardener::harden_single_realtime_core(3);

    // 1. Config Registry Init
    bool config_loaded = ConfigRegistry::load_from_file("config.bin");
    if (!config_loaded) {
        std::cerr << "Warning: Created default config.bin\n";
    }

    // 2. Start MSP TCP Server (TCP 5760)
    if (!g_msp_server.start()) {
        std::cerr << "Error: Failed to start MSP server on TCP 5760\n";
        return 1;
    }

    // 3. Start Blackbox Disk Logger Thread (Core 0)
    g_blackbox_logger.start(g_logging_ring, "blackbox");

    // 4. The simulated board carries the IMU where the run-time configuration says
    const target::common::ImuBoard board = target::common::imu_board(ConfigRegistry::get().sensor);
    g_hw_sim.use_chip_model(board.dev.bus_id, board.dev.cs);

    std::cout << "SITL Flight Engine Running (Linux Desktop) — TCP 5760 — Press Ctrl+C to Stop.\n";

    // 5. Spawn the tasks once; AbstractX's POSIX host steps the runtime and waits between events
    if (!abstractx::spawn(simulator_task(), "sim") || !abstractx::spawn(run_flight_loop(), "flight")) {
        std::cerr << "Error: Failed to spawn the SITL tasks\n";
        return 1;
    }
    if (g_system_running.load(std::memory_order_relaxed)) {
        posix_host::run();
    }
    g_system_running.store(false, std::memory_order_relaxed);

    // 6. Clean Shutdown
    g_msp_server.stop();
    g_blackbox_logger.stop();

    std::cout << "SITL Flight Engine Stopped Cleanly. IMU samples: "
              << g_imu_samples.load(std::memory_order_relaxed)
              << ", stream drops: " << g_io.stream_drops(static_cast<uint8_t>(Channel::Telemetry)).no_consumer
              << ", logged TLPs: " << g_blackbox_logger.total_tlps_written() << "\n";
    return 0;
}
