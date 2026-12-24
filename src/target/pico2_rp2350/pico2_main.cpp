/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - RP2350 Pico 2 W Bare-Metal Entry Point
 *
 * Core 0: Wi-Fi / lwIP MSP Server (TCP 5760) + QSPI flash blackbox logging
 * Core 1: Isolated RT flight loop on AbstractX's runtime — IMU driver and DRDY stream, flight engine
 *
 * Boot sequence (Core 0, before multicore launch):
 *   1. stdio + CYW43439 Wi-Fi init
 *   2. Load MasterConfig (incl. SensorConfig) from flash sector 0x1F0000
 *   3. Init the I2C1 peripheral bus from SensorConfig
 *   4. Launch Core 1 flight loop
 *   5. Core 0 background: lwIP poll + MSP server
 *
 * Core 1:
 *   1. AbstractX: SPI1 with DMA, DRDY interrupt, the IMU's auto channel (pico2_abstractx.hpp)
 *   2. ICM-42688-P (INAV's one driver, [SPEC-DRV-01]): WHO_AM_I → reset → banks → AAF → INT1,
 *      then the DRDY stream; both bounded by a timeout
 *   3. BMP280: still the old I2C bus variant on INAV's old coroutine engine (not moved yet)
 *   4. Flight engine: one pass per sensor packet
 */

#if defined(PICO_BOARD)

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/cyw43_arch.h"

#include "pico2_abstractx.hpp"
#include "coroutine_task.hpp"   // old engine: the BMP280 driver only
#include "asp_tlp64.hpp"
#include "tlp_ring.hpp"
#include "config_registry.hpp"
#include "bus_concepts.hpp"
#include "pico2_target.hpp"
#include "imu_base.hpp"
#include "icm42688p.hpp"
#include "bmp280.hpp"
#include "gps_driver.hpp"
#include "gps_tlp.hpp"
#include "ublox_gps.hpp"
#include "msp_protocol.hpp"
#include "msp_server.hpp"
#include "lwip_msp_transport.hpp"
#include "flight_engine_template.hpp"
#include <cstdio>
#include <variant>

using namespace abstractx;

// ---------------------------------------------------------------------------
// Dedicated Point-to-Point SPSC Channels (Strictly 1 Producer : 1 Consumer)
// Sized for RP2350 520 KB SRAM (g_logging_channel retains 64 frames = 4 KB
// of boot diagnostics and calibration before TCP client attaches).
// ---------------------------------------------------------------------------
static DedicatedSpscChannel<64u> g_telemetry_ring;
static DedicatedSpscChannel<64u> g_logging_ring;

// ---------------------------------------------------------------------------
// Singleton driver instances (constructed from SensorConfig)
// ---------------------------------------------------------------------------
static drivers::gps::GpsDriver g_gps_driver;
static msp::MspServer<msp::LwipMspTransport> g_msp_server{5760u};

// ---------------------------------------------------------------------------
// Core 1: tasks on AbstractX's runtime. Each is spawned once; run_host() steps the runtime.
// ---------------------------------------------------------------------------
using BaroDriverT  = drivers::baro::Bmp280Driver<drivers::bus::Pico2I2cBus>;
using PicoPlatform = target::TargetAdapter<target::pico2::Pico2Target>;
using PicoEngine   = flight::FlightEngine<PicoPlatform, drivers::imu::Icm42688p, BaroDriverT,
                                          drivers::gps::GpsDriver, 4u>;

static PicoEngine::TelemetryQueue g_flight_queue;   // Core 1 only
static uint32_t g_imu_samples_dropped{0u};          // Core 1 only: flight queue full

constexpr uint32_t kImuTimeoutUs  = 500'000u;   // a missing chip or a dead bus ends the wait
constexpr uint32_t kBaroInitMaxMs = 2'000u;

// ICM-42688-P: configure the chip, arm the DRDY stream, then pass each sample to the flight loop.
static coro::Task<void> imu_task() {
    const auto& sc = ConfigRegistry::get().sensor;
    const target::common::ImuBoard board = target::common::imu_board(sc);
    drivers::imu::Icm42688p imu_driver{target::pico2::g_io, board.dev, target::common::imu_config(sc)};

    const auto init = co_await coro::with_timeout(imu_driver.init_async(), abstractx::hal::get_timer_driver(), kImuTimeoutUs);
    const auto* init_result = std::get_if<0>(&init);
    if (init_result == nullptr || *init_result != drivers::imu::ImuInitResult::Ok) {
        printf("[IMU] ICM-42688-P init failed (%s)\n", init_result == nullptr ? "no answer" : "wrong chip or bus error");
        co_return;
    }
    const auto armed = co_await coro::with_timeout(imu_driver.arm_drdy_stream(board.drdy), abstractx::hal::get_timer_driver(),
                                                   kImuTimeoutUs);
    const auto* armed_ok = std::get_if<0>(&armed);
    if (armed_ok == nullptr || !*armed_ok) {
        printf("[IMU] DRDY stream not armed\n");
        co_return;
    }

    while (true) {
        const Tlp64 tlp = co_await target::pico2::g_io.async_await_stream(Channel::Telemetry);
        if (tlp.wire.type != ASP_TLP_TYPE_DMA_STREAM) {
            co_return;   // refused: another waiter holds the channel
        }
        if (!g_flight_queue.try_push(tlp)) {
            ++g_imu_samples_dropped;
        }
    }
}

// u-blox GPS on AbstractX's UART: each solution goes into the flight loop's queue.
static void on_gps_sample(void*, const drivers::gps::GpsSample& sample) {
    (void)g_flight_queue.try_push(drivers::gps::gps_to_tlp(sample));
}

static coro::Task<void> gps_task() {
    const auto& sc = ConfigRegistry::get().sensor;
    const auto& port = ::hal::ports::kUart0;
    if (sc.gps_tx_pin != port.tx_pin || sc.gps_rx_pin != port.rx_pin) {
        printf("[GPS] the GPS pins must be GP%u/GP%u\n", static_cast<unsigned>(port.tx_pin), static_cast<unsigned>(port.rx_pin));
        co_return;
    }
    drivers::gps::UbloxConfig cfg{};
    cfg.baud = sc.gps_baud;
    static drivers::gps::UbloxGps gps{abstractx::hal::get_uart_driver(), abstractx::hal::get_timer_driver(), cfg};
    co_await gps.run(&on_gps_sample, nullptr);
    printf("[GPS] the UART cannot receive\n");
}

// BMP280: not moved to AbstractX's bus yet. Its driver is the old I2C bus variant and its tasks
// belong to INAV's old coroutine engine, which runs a task only when resume() is called. This task
// calls it once per millisecond and moves the samples into the flight loop's queue.
static coro::Task<void> baro_old_engine_task() {
    const auto& sc = ConfigRegistry::get().sensor;
    static BaroDriverT baro_driver{target::pico2::Pico2Target::get_baro_mag_i2c_bus(), sc.baro_i2c_addr};
    {
        auto init = baro_driver.async_init();
        for (uint32_t ms = 0u; ms < kBaroInitMaxMs && !init.done(); ++ms) {
            init.resume();
            (void)co_await abstractx::hal::get_timer_driver().sleep_ms_async(1u);
        }
    }
    auto sample_loop = baro_driver.sample_loop(g_telemetry_ring);
    while (true) {
        sample_loop.resume();
        (void)flight::feed_telemetry(g_telemetry_ring, g_flight_queue);
        (void)co_await abstractx::hal::get_timer_driver().sleep_ms_async(1u);
    }
}

void core1_flight_loop_entry() {
    const auto& sc = ConfigRegistry::get().sensor;

    // AbstractX on this core: platform, timer, SPI1 with DMA, DRDY interrupt, the IMU's auto channel
    if (!target::pico2::start_abstractx(sc)) {
        printf("[CORE1] AbstractX did not start (IMU SPI pins must be GP10/11/12/13)\n");
        while (true) { ::sleep_ms(1000u); }
    }

    // Static: Core 1 runs on the SDK's small default stack
    static target::pico2::Pico2Target pico_target{};
    static PicoPlatform platform_adapter{pico_target};
    static PicoEngine pico_engine{platform_adapter, g_gps_driver};

    const bool spawned = abstractx::spawn(imu_task(), "imu") &&
                         abstractx::spawn(gps_task(), "gps") &&
                         abstractx::spawn(baro_old_engine_task(), "baro") &&
                         abstractx::spawn(pico_engine.run_loop(g_flight_queue, g_logging_ring), "flight") &&
                         abstractx::spawn(pico_engine.watch_imu(), "imu watch");
    if (!spawned) {
        printf("[CORE1] a task was not spawned\n");
    }

    // One cooperative runtime on Core 1: no preemption, no OS. The loop sleeps between events.
    target::pico2::run_host();
}

// ---------------------------------------------------------------------------
// Core 0: Peripherals, Wi-Fi, lwIP MSP TCP Server + Flash Storage
// ---------------------------------------------------------------------------
int main() {
    stdio_init_all();

    // 1. Init CYW43439 Wi-Fi chip + lwIP stack
    if (cyw43_arch_init() != 0) { return 1; }
    cyw43_arch_enable_sta_mode();

    // 2. Load MasterConfig (SensorConfig + PID + Nav) from flash
    storage::FlashStorageAdapter flash{storage::FlashMediumType::Pico2OnChip};
    ConfigRegistry::load_from_storage(flash);

    // 3. Init all physical peripheral buses from SensorConfig
    //    Must happen on Core 0 before Core 1 touches the bus singletons
    target::pico2::Pico2Target::init_core0_peripherals();

    // 4. Start lwIP MSP TCP Server on port 5760
    g_msp_server.start();

    // 5. Launch Core 1 — dedicated real-time flight engine
    multicore_launch_core1(core1_flight_loop_entry);

    // 6. Core 0 background: Wi-Fi + MSP polling + pre-connect backlog offload
    while (true) {
        cyw43_arch_poll();
        g_msp_server.poll();

        // Offload retained boot & runtime blackbox TLPs if client is attached
        if (g_msp_server.is_running()) {
            uint32_t drained = 0u;
            while (!g_logging_ring.empty() && drained < 16u) {
                auto opt_tlp = g_logging_ring.pop();
                if (!opt_tlp.has_value()) { break; }
                const auto& tlp = opt_tlp.value();
                g_msp_server.transport().send(
                    std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&tlp.wire), sizeof(TlpWire64)));
                drained++;
            }
        }

        ::sleep_ms(1u);
    }

    return 0;
}

#endif // PICO_BOARD
