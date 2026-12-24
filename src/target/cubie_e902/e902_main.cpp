/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Sensor program for the XuanTie E902 of the Cubie A7Z (A733)
 *
 * Linux loads it with remoteproc. INAV's chip drivers run on AbstractX's E902 target, and every sample
 * goes to INAV on Linux (inav_linux_sbc) as a 64-byte packet in shared memory, and also on the RPMsg endpoint
 * "abstractx-tlp" while a Linux program uses that (`inav_linux_sbc --link rpmsg`).
 * No flight code: the E902 has no floating point unit.
 */
// @impl [SPEC-E902-01] docs/HARDWARE_DRIVERS.md

#include "gps_tlp.hpp"
#include "hmc5883l.hpp"
#include "icm42688p.hpp"
#include "ublox_gps.hpp"

#include "abstractx/abstractx.hpp"
#include "abstractx/wake.hpp"
#include "hal/flight_shm.hpp"
#include "hal/io_processor.hpp"
#include "hal/rpmsg_endpoints.hpp"
#include "hal/trace.hpp"

#include <variant>

namespace abstractx::hal {
extern ::hal::RpmsgTlpChannel g_tlp_channel;   // AbstractX's E902 platform
}

namespace {

namespace ax = abstractx;
using ax::Tlp64;
using namespace ax::drivers;

// Wiring of the A7Z: AbstractX docs/tier3_targets/hardware/CUBIE_A7Z_E902_WIRING.md
constexpr imu::SpiDevice  kImu{0u, 0u};                        // S_SPI0, chip select 0
constexpr imu::DrdyStream kImuStream{0u, static_cast<uint16_t>(hal::kImuDrdyPin), 1u};
constexpr uint32_t        kImuSpiHz = 10'000'000u;
constexpr uint8_t         kCompassBus = 1u;
constexpr uint32_t        kCompassPeriodMs = 100u;             // INAV reads the compass at 10 Hz
constexpr uint32_t        kRetryMs = 1000u;                    // a sensor that does not answer
constexpr uint32_t        kBusTimeoutUs = 500'000u;

ax::MpscTlpRing<> g_requests;
ax::MpscTlpRing<> g_results;
ax::coro::CoroutineIoEngine g_io{g_requests, g_results};

struct Counters {
    uint32_t imu{0}, gps{0}, compass{0}, compass_errors{0};
    const char* imu_state{"starting"};
    const char* compass_state{"starting"};
} g_count;
gps::UbloxGps* g_gps = nullptr;
hal::FlightShm g_shm;

void send(const Tlp64& t) noexcept {
    g_shm.send(t);
    if (ax::hal::g_tlp_channel.host_connected()) ax::hal::platform_send_telemetry(reinterpret_cast<const uint8_t*>(&t), sizeof(t));
}

ax::coro::Task<void> imu_task() {
    auto& timer = ax::hal::get_timer_driver();
    imu::ImuConfig cfg{};
    cfg.odr_hz = 4000u;
    imu::Icm42688p dev{g_io, kImu, cfg};
    for (;;) {
        const auto init = co_await ax::coro::with_timeout(dev.init_async(), timer, kBusTimeoutUs);
        const auto* r = std::get_if<0>(&init);
        if (r != nullptr && *r == imu::ImuInitResult::Ok) {
            const auto armed = co_await ax::coro::with_timeout(dev.arm_drdy_stream(kImuStream), timer, kBusTimeoutUs);
            const auto* ok = std::get_if<0>(&armed);
            if (ok != nullptr && *ok) break;
        }
        g_count.imu_state = r == nullptr ? "no answer" : (*r == imu::ImuInitResult::WhoAmIMismatch ? "wrong chip" : "bus error");
        (void)co_await timer.sleep_ms_async(kRetryMs);
    }
    g_count.imu_state = "on";
    for (;;) {
        const Tlp64 t = co_await g_io.async_await_stream(ax::Channel::Telemetry);
        if (t.wire.type != ASP_TLP_TYPE_DMA_STREAM) co_return;
        send(t);
        ++g_count.imu;
    }
}

ax::coro::Task<void> compass_task() {
    auto& timer = ax::hal::get_timer_driver();
    mag::Hmc5883l dev{g_io, kCompassBus};
    while (!co_await dev.init_async()) {
        g_count.compass_state = "not found";
        (void)co_await timer.sleep_ms_async(kRetryMs);
    }
    g_count.compass_state = "on";
    for (;;) {
        (void)co_await timer.sleep_ms_async(kCompassPeriodMs);
        const auto raw = co_await dev.read_async();
        if (!raw) {
            ++g_count.compass_errors;
            continue;
        }
        send(mag::Hmc5883l::to_tlp(*raw, timer.get_time_us() * 1000u));
        ++g_count.compass;
    }
}

ax::coro::Task<void> gps_task() {
    static gps::UbloxGps receiver{ax::hal::get_uart_driver(), ax::hal::get_timer_driver()};
    g_gps = &receiver;
    co_await receiver.run([](void*, const gps::GpsSample& s) { send(gps::gps_to_tlp(s)); ++g_count.gps; }, nullptr);
}

// Once a second into remoteproc's trace0. trace0 is 1 KB: every report starts at the top.
ax::coro::Task<void> report_task() {
    for (uint32_t s = 0;; ++s) {
        hal::drdy_guard();
        hal::Trace::init();
        hal::Trace::printf("inav E902 %u s, linux %s\n", s, ax::hal::g_tlp_channel.host_connected() ? "connected" : "not connected");
        hal::Trace::printf("imu %s: %u samples, bus busy %u\n", g_count.imu_state, g_count.imu, hal::auto_busy_drops());
        hal::Trace::printf("compass %s: %u samples, %u errors\n", g_count.compass_state, g_count.compass, g_count.compass_errors);
        hal::Trace::printf("gps u-blox %u state %u: %u samples, lost %u, dma %u\n", g_gps ? g_gps->version().hw : 0U,
                           g_gps ? static_cast<uint32_t>(g_gps->state()) : 0U, g_count.gps, g_gps ? g_gps->timeouts() : 0U,
                           ax::hal::get_uart_driver().capabilities().rx_dma ? 1U : 0U);
        hal::Trace::printf("not sent %u\n", ax::hal::g_tlp_channel.tx_dropped());
        (void)co_await ax::hal::get_timer_driver().sleep_ms_async(1000u);
    }
}

} // namespace

int main() {
    static ax::hal::AutoChannelConfig channels[1]{};
    const asp_tlp_auto_dma_cfg_t d = imu::Icm42688p::auto_dma_cfg(kImu, kImuStream);
    channels[0].channel_id = d.channel_id;
    channels[0].auto_mode = false;   // the driver enables it
    channels[0].trigger_mode = ax::hal::TriggerMode::GpioEdge;
    channels[0].trigger_pin = kImuStream.trigger_pin;
    channels[0].trigger_rising = true;
    channels[0].bus_type = ax::hal::BusType::Spi;
    channels[0].bus_index = d.bus_id;
    channels[0].bus_speed_hz = kImuSpiHz;
    channels[0].cs_pin = kImu.cs;
    channels[0].tx_cmd[0] = d.tx_cmd[0];
    channels[0].tx_len = d.tx_len;
    channels[0].rx_len = d.rx_len;
    channels[0].tlp_channel = d.tlp_channel;
    channels[0].tlp_tag = d.tlp_tag;

    ax::Config cfg{};
    cfg.io_setup.channels = channels;
    cfg.io_setup.egress_tx_ring = &g_requests;
    cfg.io_setup.ingress_rx_ring = &g_results;
    cfg.io_setup.on_rx_pushed = etl::delegate<void()>::create<&ax::wake_from_isr>();
    if (!ax::init(cfg)) {
        hal::Trace::printf("inav E902: AbstractX did not start\n");
        for (;;) __asm__ volatile("wfi");
    }
    g_shm.init(static_cast<uint32_t>(ax::hal::get_timer_driver().get_time_us()));
    // The bus belongs to these drivers: requests from Linux would mix with their answers.
    ax::hal::g_tlp_channel.set_ingress_ring(nullptr);

    if (!ax::spawn(imu_task(), "imu") || !ax::spawn(compass_task(), "compass") || !ax::spawn(gps_task(), "gps") ||
        !ax::spawn(report_task(), "report")) {
        hal::Trace::printf("inav E902: a task was not started\n");
    }
    for (;;) {
        (void)g_io.poll_completions();
        const uint64_t next = ax::step();
        if (next != ax::kNow && g_results.empty() && !ax::Dispatcher::has_pending_resumes()) ax::hal::platform_idle_wait();
    }
}
