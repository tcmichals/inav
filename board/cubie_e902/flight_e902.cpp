// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-34] docs/SPECIFICATION.md
// The program of the XuanTie E902 (Cubie A7Z, A733), loaded by Linux with remoteproc: INAV's chip drivers and the FPGA link on AbstractX.
// Sensors and RC go to INAV on Linux through shared memory, INAV's motor packets go to the FPGA. No flight code, no flight decisions.
// Grown from the inav repository's src/target/cubie_e902/e902_main.cpp, which has the sensors only and was measured on the board.

#include "gps_packet.hpp"
#include "hmc5883l.hpp"
#include "icm42688p.hpp"
#include "motor_rc_bridge.hpp"
#include "ublox_gps.hpp"

#include "abstractx/abstractx.hpp"
#include "abstractx/wake.hpp"
#include "hal/flight_shm.hpp"
#include "hal/fpga_link.hpp"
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

void send(const Tlp64& t) noexcept { g_shm.send(t); }

void from_fpga(const Tlp64& t);
hal::FpgaLink g_link{hal::FpgaLink::OnTlp::create<&from_fpga>()};
bool to_fpga(const Tlp64& t) noexcept { return g_link.send(t); }
board::MotorRcBridge g_bridge{&to_fpga, &send};
void from_fpga(const Tlp64& t) { g_bridge.from_fpga(t); }

// INAV's answer to an IMU sample comes within a few hundred microseconds, at any moment. Linux can not wake the E902 yet: it looks.
constexpr uint32_t kLookUs = 50u;
ax::coro::Task<void> motor_task() {
    auto& timer = ax::hal::get_timer_driver();
    for (;;) {
        const uint64_t now = timer.get_time_us();
        g_bridge.from_linux([](Tlp64& t) { return g_shm.receive(t); }, now * 1000u);
        g_bridge.poll(now);
        (void)co_await timer.sleep_us_async(kLookUs);
    }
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
        if (t.wire.type != ASP_TLP_TYPE_DMA_STREAM) {             // not a sample, or the wait was refused: the task never ends, and never spins
            (void)co_await timer.sleep_ms_async(1);
            continue;
        }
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
    co_await receiver.run([](void*, const gps::GpsSample& s) { send(board::gps_packet(s)); ++g_count.gps; }, nullptr);
}

// Once a second into remoteproc's trace0. trace0 is 1 KB: every report starts at the top.
ax::coro::Task<void> report_task() {
    for (uint32_t s = 0;; ++s) {
        hal::drdy_guard();
        hal::Trace::init();
        hal::Trace::printf("flight E902 %u s\n", s);
        hal::Trace::printf("imu %s: %u samples, bus busy %u\n", g_count.imu_state, g_count.imu, hal::auto_busy_drops());
        hal::Trace::printf("compass %s: %u samples, %u errors\n", g_count.compass_state, g_count.compass, g_count.compass_errors);
        hal::Trace::printf("gps u-blox %u state %u: %u samples, lost %u, dma %u\n", g_gps ? g_gps->version().hw : 0U,
                           g_gps ? static_cast<uint32_t>(g_gps->state()) : 0U, g_count.gps, g_gps ? g_gps->timeouts() : 0U,
                           ax::hal::get_uart_driver().capabilities().rx_dma ? 1U : 0U);
        const auto& b = g_bridge.counters();
        const auto& l = g_link.counters();
        hal::Trace::printf("motors: %u from INAV, %u passed, %u replaced, %u bad, %u old, %u no room, worst %u us, outputs on %u, held %u%s\n",
                           b.commands, b.passed, b.replaced, b.bad, b.old, b.no_room, b.worst_us, b.enabled,
                           b.held, g_bridge.holds_motors() ? " NOW: disarm first" : "");
        hal::Trace::printf("rc: %u sent, %u bad, %u no answer\n", b.rc_sent, b.rc_bad, b.no_answer);
        hal::Trace::printf("fpga %s: crc %u, errors %u, status %u, bus %u\n", g_link.alive() ? "on" : "NO ANSWER", l.bad_crc,
                           l.fpga_errors, l.bad_status, l.bus_errors);
        g_bridge.reported();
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
        hal::Trace::printf("flight E902: AbstractX did not start\n");
        for (;;) __asm__ volatile("wfi");
    }
    g_shm.init(static_cast<uint32_t>(ax::hal::get_timer_driver().get_time_us()));
    // The bus belongs to these drivers: requests from Linux would mix with their answers.
    ax::hal::g_tlp_channel.set_ingress_ring(nullptr);
    const bool fpga = g_link.init();

    if (!fpga || !ax::spawn(g_link.run(), "fpga") || !ax::spawn(motor_task(), "motors") ||
        !ax::spawn(imu_task(), "imu") || !ax::spawn(compass_task(), "compass") || !ax::spawn(gps_task(), "gps") ||
        !ax::spawn(report_task(), "report")) {
        hal::Trace::printf("flight E902: a task was not started\n");
    }
    for (;;) {
        (void)g_io.poll_completions();
        const uint64_t next = ax::step();
        g_link.service();
        if (next != ax::kNow && g_results.empty() && !g_io.has_carry() && !ax::Dispatcher::has_pending_resumes()) ax::hal::platform_idle_wait();
    }
}
