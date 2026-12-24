/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Dedicated Linux Quad-Core SBC Hardware Entry Point
 *
 * One real-time thread (SCHED_FIFO 99, `--core N`, default 3) does all flight work: AbstractX's POSIX
 * host sleeps until a packet from the co-processor, a UDP packet or a deadline is there. No polling.
 * MSP and the blackbox logger keep their own normal-priority threads.
 *
 * Not connected yet: motors and LEDs (they are on the FPGA). RC comes as tag 6 packets (rc_tlp.hpp); without
 * them the engine runs and refuses to arm. `--stats` prints one line a second. `--link shm` takes the
 * co-processor's packets from shared memory, `--link rpmsg` (default for now) from RPMsg.
 */

#include "flight_engine_template.hpp"
#include "abstractx/abstractx.hpp"
#include "config_registry.hpp"
#include "msp_server.hpp"
#include "posix_tcp_transport.hpp"
#include "blackbox_logger.hpp"
#include "linux_rt_hardener.hpp"
#include "icm42688p.hpp"
#include "dps310.hpp"
#include "gps_driver.hpp"

#include "abstractx/reactor/epoll_reactor.hpp"
#include "abstractx/reactor/async_socket.hpp"
#include "abstractx/reactor/async_rpmsg.hpp"
#include "abstractx/reactor/async_shm_link.hpp"
#include "abstractx/reactor/post_ready.hpp"
#include "abstractx/host/posix_host.hpp"


#include <iostream>
#include <csignal>
#include <atomic>
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <span>
#include <string_view>

using namespace abstractx;

static std::atomic<bool> g_system_running{true};
static SpscTlpRing<64> g_logging_ring;

static drivers::gps::GpsDriver g_gps_driver;
static msp::MspServer<msp::PosixTcpTransport> g_msp_server{5760};
static logging::BlackboxLogger g_blackbox_logger;
static msp::MspLiveState g_msp_live_state;

// Minimal Dummy SBC Target for FlightEngine concept
struct LinuxSbcTarget {
    std::string_view name() const noexcept { return "LINUX_SBC"; }
    bool init() noexcept { return true; }
};

static void signal_handler(int /*sig*/) {
    g_system_running.store(false, std::memory_order_relaxed);
    posix_host::stop();
}

using SbcEngine = flight::FlightEngine<LinuxSbcTarget, drivers::imu::Icm42688p, drivers::baro::Dps310,
                                       drivers::gps::GpsDriver, 4>;

// All of this belongs to the flight thread.
static reactor::EpollReactor g_reactor;
static SbcEngine::TelemetryQueue g_flight_queue;

struct SensorCount {
    uint32_t imu{0}, compass{0}, gps{0}, baro{0};
    uint32_t missed{0};          // IMU samples that did not come, from the gaps in their time stamps
    uint64_t last_imu_ns{0};
    uint32_t period_us{0};       // shortest time between two samples in this second
    int64_t offset_ns{INT64_MAX};   // smallest (our clock - sample's clock): the fastest delivery seen
    uint32_t worst_late_us{0};   // most a sample came later than that
};
static SensorCount g_count;

static void count_sample(const Tlp64& t) noexcept {
    switch (t.wire.tag) {
        case 2: ++g_count.gps; return;
        case 3: ++g_count.compass; return;
        case 4: ++g_count.baro; return;
        case 1: break;
        default: return;
    }
    ++g_count.imu;
    const uint64_t ts = t.wire.timestamp_ns;
    if (g_count.last_imu_ns != 0u && ts > g_count.last_imu_ns) {
        const auto gap = static_cast<uint32_t>((ts - g_count.last_imu_ns) / 1000u);
        if (g_count.period_us == 0u || gap < g_count.period_us) g_count.period_us = std::max(gap, 1u);
        if (gap > g_count.period_us + g_count.period_us / 2u) g_count.missed += (gap + g_count.period_us / 2u) / g_count.period_us - 1u;
    }
    if (ts < g_count.last_imu_ns) g_count.offset_ns = INT64_MAX;   // the co-processor restarted, and its clock too
    g_count.last_imu_ns = ts;
    const int64_t offset = static_cast<int64_t>(hal::get_timer_driver().get_time_us() * 1000u) - static_cast<int64_t>(ts);
    g_count.offset_ns = std::min(g_count.offset_ns, offset);
    g_count.worst_late_us = std::max(g_count.worst_late_us, static_cast<uint32_t>((offset - g_count.offset_ns) / 1000));
}

// Whole TLPs from one message into the flight loop's queue; waits for room, so nothing is dropped here.
static coro::Task<void> deliver(std::span<const uint8_t> data) {
    for (size_t off = 0; off + sizeof(asp_tlp64_t) <= data.size(); off += sizeof(asp_tlp64_t)) {
        Tlp64 tlp{};
        std::memcpy(&tlp.wire, data.data() + off, sizeof(asp_tlp64_t));
        count_sample(tlp);
        (void)co_await g_flight_queue.push(tlp);
    }
}

// The co-processor's packets. It may start later than we do, or restart: open the device again.
static coro::Task<void> rpmsg_task() {
    std::array<uint8_t, 512> buf{};
    for (;;) {
        reactor::AsyncRpmsgEndpoint link{g_reactor};
        // The co-processor's channel; a board whose image already made the device has /dev/rpmsg0
        if (link.open_channel("abstractx-tlp", 1024u) || link.open("/dev/rpmsg0")) {
            constexpr std::array<uint8_t, 4> hello{'h', 'e', 'l', 'o'};
            (void)co_await link.send_async(hello);
            std::puts("[INAV SBC] co-processor connected");
            for (;;) {
                const ssize_t n = co_await link.recv_async(buf);
                if (n > 0) {
                    co_await deliver(std::span<const uint8_t>(buf.data(), static_cast<size_t>(n)));
                } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
                    break;
                }
            }
            std::puts("[INAV SBC] co-processor lost");
        }
        (void)co_await hal::get_timer_driver().sleep_ms_async(500u);
    }
}

// The co-processor's packets through shared memory: the kernel only wakes us, the data does not pass it.
static reactor::AsyncShmLink g_shm{g_reactor};
static coro::Task<void> shm_task() {
    bool running = false;
    for (;;) {
        Tlp64 tlp{};
        while (g_shm.pop(tlp)) {
            count_sample(tlp);
            (void)co_await g_flight_queue.push(tlp);
        }
        if (g_shm.running() != running) {
            running = !running;
            std::puts(running ? "[INAV SBC] co-processor connected (shared memory)" : "[INAV SBC] co-processor lost");
        }
        if (!co_await g_shm.wait()) co_return;
    }
}

// Bench input: single TLPs on UDP 9870, from this machine only.
static coro::Task<void> udp_task() {
    reactor::AsyncUdpSocket sock{g_reactor};
    if (!sock.bind(9870, "127.0.0.1")) co_return;
    std::array<uint8_t, 512> buf{};
    for (;;) {
        const ssize_t n = co_await sock.recv_async(buf);
        if (n == static_cast<ssize_t>(sizeof(asp_tlp64_t))) {
            co_await deliver(std::span<const uint8_t>(buf.data(), static_cast<size_t>(n)));
        } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
            co_return;
        }
    }
}

// What the Configurator shows, 50 times a second
static coro::Task<void> msp_state_task(const SbcEngine& engine) {
    for (;;) {
        (void)co_await hal::get_timer_driver().sleep_ms_async(20u);
        const auto& angles = engine.ahrs_imu().angles();
        const auto& pos = engine.pos_estimator().state();
        const auto& gps = g_gps_driver.latest_sample();
        auto& live = g_msp_live_state;
        live.roll_decideg = angles.roll_decideg;
        live.pitch_decideg = angles.pitch_decideg;
        live.yaw_deg = static_cast<int16_t>(angles.yaw_deg);
        live.altitude_cm = static_cast<int32_t>(-pos.pos_d_m * 100.0f);
        live.vario_cms = static_cast<int16_t>(-pos.vel_d_m_s * 100.0f);
        live.cycle_time_us = engine.loop_time_us();
        // INAV's MSP_STATUS sensor bits: 0 acc, 1 baro, 2 compass, 3 GPS
        live.sensor_flags = static_cast<uint16_t>((g_count.imu != 0u ? 1u : 0u) | (g_count.baro != 0u ? 2u : 0u) |
                                                  (g_count.compass != 0u ? 4u : 0u) | (g_count.gps != 0u ? 8u : 0u));
        const auto raw = [](float v) { return static_cast<int16_t>(std::lrintf(std::clamp(v, -32767.0f, 32767.0f))); };
        const auto& acc = engine.accel_g();
        const auto& gyro = engine.gyro_dps();
        const auto& mag = engine.mag_mgauss();
        live.accel_x = raw(acc.roll * 512.0f);   // MSP_RAW_IMU: 512 = 1 g, gyro in deg/s
        live.accel_y = raw(acc.pitch * 512.0f);
        live.accel_z = raw(acc.yaw * 512.0f);
        live.gyro_x = raw(gyro.roll);
        live.gyro_y = raw(gyro.pitch);
        live.gyro_z = raw(gyro.yaw);
        live.mag_x = raw(mag.x);
        live.mag_y = raw(mag.y);
        live.mag_z = raw(mag.z);
        const auto& out = engine.output();
        live.arming_flags = out.armed ? 1u : 0u;
        live.inav_arming_flags = flight::inav_arming_flags(out.arming_prevent_flags, out.armed);
        std::copy(out.motors.begin(), out.motors.end(), live.motor_us.begin());
        live.rc_channels = engine.rc_channels();
        live.gps_lat = gps.latitude_1e7;
        live.gps_lon = gps.longitude_1e7;
        live.gps_alt_m = static_cast<int16_t>(gps.altitude_cm / 100);
        live.gps_speed_cms = static_cast<uint16_t>(std::hypot(static_cast<float>(gps.vel_n_cms), static_cast<float>(gps.vel_e_cms)));
        live.gps_ground_course = gps.ground_course_decideg;
        live.gps_num_sats = gps.num_sats;
        live.gps_fix = gps.fix_type == drivers::gps::GpsFixType::Fix3D ? 2 : (gps.fix_type == drivers::gps::GpsFixType::Fix2D ? 1 : 0);
        live.gps_hdop = gps.hdop_centi;
        live.gps_eph_cm = gps.eph_cm;
        live.gps_epv_cm = gps.epv_cm;
        g_msp_server.update_live_state(live, true);
    }
}

static coro::Task<void> stats_task(const SbcEngine& engine) {
    SensorCount last{};
    for (;;) {
        (void)co_await hal::get_timer_driver().sleep_ms_async(1000u);
        const auto& a = engine.ahrs_imu().angles();
        const auto& gps = g_gps_driver.latest_sample();
        std::printf("imu %u/s missed %u loop %u us worst late %u us | compass %u/s | gps %u/s sats %u | roll %.1f pitch %.1f yaw %.1f | %s 0x%x home %d motors %u %u %u %u\n",
                    g_count.imu - last.imu, g_count.missed - last.missed, engine.loop_time_us(), g_count.worst_late_us,
                    g_count.compass - last.compass, g_count.gps - last.gps, static_cast<unsigned>(gps.num_sats),
                    static_cast<double>(a.roll_deg), static_cast<double>(a.pitch_deg), static_cast<double>(a.yaw_deg),
                    engine.output().armed ? "ARMED" : "not armed",
                    flight::inav_arming_flags(engine.output().arming_prevent_flags, engine.output().armed), engine.home_set() ? 1 : 0,
                    engine.output().motors[0], engine.output().motors[1], engine.output().motors[2], engine.output().motors[3]);
        std::fflush(stdout);
        last = g_count;
        g_count.worst_late_us = 0u;
    }
}

int main(int argc, char** argv) {
    uint32_t core = 3;
    bool stats = false;
    bool shm = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "--stats") stats = true;
        else if (arg == "--link" && i + 1 < argc) {
            const std::string_view link{argv[++i]};
            if (link != "shm" && link != "rpmsg") {
                std::cerr << "--link takes shm or rpmsg\n";
                return 2;
            }
            shm = link == "shm";
        }
        else if (arg == "--core" && i + 1 < argc) core = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
    }
    // No quiet change to the other link: the two differ in timing
    if (shm && !g_shm.open()) {
        std::cerr << "Error: no shared-memory device (mbox-shmem) in this image. Use --link rpmsg\n";
        return 1;
    }
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    ConfigRegistry::load_from_file("config.bin");

    // The MSP and logger threads start first: a thread inherits the core and priority of its creator.
    if (!g_msp_server.start()) std::cerr << "Error: MSP server not started on TCP 5760\n";
    g_blackbox_logger.start(g_logging_ring, "blackbox");

    target::sitl::LinuxRtHardener::harden_single_realtime_core(core);
    target::sitl::LinuxRtHardener::lock_process_memory();
    // The co-processor's wake-up belongs on this core too. It stays there after we end.
    if (target::sitl::LinuxRtHardener::move_interrupts("mailbox", core) == 0) {
        std::cerr << "Note: no mailbox interrupt was moved to core " << core << " (none here, or not root)\n";
    }

    abstractx::Config ax_cfg{};
    ax_cfg.trace.status_period_ms = 0;
    LinuxSbcTarget sbc_target{};
    static SbcEngine engine{sbc_target, g_gps_driver};
    const bool started = abstractx::init(ax_cfg) &&
                         posix_host::watch(g_reactor.fd(), &reactor::post_ready, &g_reactor) &&
                         abstractx::spawn(engine.run_loop(g_flight_queue, g_logging_ring), "flight") &&
                         abstractx::spawn(engine.watch_imu(), "imu watch") &&
                         (shm ? abstractx::spawn(shm_task(), "shm") : abstractx::spawn(rpmsg_task(), "rpmsg")) && abstractx::spawn(udp_task(), "udp") &&
                         abstractx::spawn(msp_state_task(engine), "msp state") &&
                         (!stats || abstractx::spawn(stats_task(engine), "stats"));
    if (started) {
        std::cout << "Linux SBC flight engine on core " << core << ". No motor output yet.\n" << std::flush;
        if (g_system_running.load(std::memory_order_relaxed)) posix_host::run();
    } else {
        std::cerr << "Error: AbstractX or a task did not start\n";
    }

    engine.stop();
    g_msp_server.stop();
    g_blackbox_logger.stop();
    std::cout << "Linux SBC Flight Engine Stopped.\n";
    return started ? 0 : 1;
}
