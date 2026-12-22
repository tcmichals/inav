/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - AbstractX on the Pico 2 W: the IMU's bus and the loop that steps the runtime.
 *
 * AbstractX's Pico target owns SPI1 (with DMA), the DRDY interrupt and the timer. INAV's chip driver
 * talks to it only with TLPs through coro::CoroutineIoEngine ([SPEC-DRV-01]).
 */

#ifndef PICO2_ABSTRACTX_HPP
#define PICO2_ABSTRACTX_HPP

#include "abstractx/abstractx.hpp"
#include "abstractx/wake.hpp"
#include "abstractx/hal/platform.hpp"
#include "hal/ports.hpp"
#include "imu_board.hpp"
#include "tlp_ring.hpp"
#include <array>
#include <cstdint>

namespace abstractx::target::pico2 {

// Requests to the board's IoProcessor, and its completions and DMA_STREAM samples back.
inline MpscTlpRing<> g_io_requests;
inline MpscTlpRing<> g_io_results;
inline coro::CoroutineIoEngine g_io{g_io_requests, g_io_results};
inline std::array<hal::AutoChannelConfig, 1> g_auto_channels{};

// AbstractX's SPI1 port has fixed pins and one chip select. A configuration that names other pins
// cannot be served: refuse it instead of driving the wrong pins.
[[nodiscard]] inline bool imu_pins_match_port(const SensorConfig& sc) noexcept {
    const auto& port = ::hal::ports::kSpi1;
    return sc.imu_spi.sck_pin == port.sck_pin && sc.imu_spi.mosi_pin == port.mosi_pin &&
           sc.imu_spi.miso_pin == port.miso_pin && sc.imu_spi.cs_pin == port.cs_pin;
}

// Interrupt or thread context: a completion or a sample is in g_io_results, end the host's wait.
inline void on_io_result() noexcept { abstractx::wake_from_isr(); }

// Starts AbstractX on the calling core (the one that will call run_host()): the platform, the timer
// and the IoProcessor with the IMU's auto channel, left disabled until the driver arms it.
[[nodiscard]] inline bool start_abstractx(const SensorConfig& sc) noexcept {
    if (!imu_pins_match_port(sc)) {
        return false;
    }
    g_auto_channels[0] = common::imu_auto_channel(common::imu_board(sc));

    Config cfg{};
    cfg.trace.status_period_ms = 0u;   // no trace sink on this firmware
    cfg.trace.profile_hz = 0u;
    cfg.trace.timeline = false;
    cfg.io_setup.channels = g_auto_channels;
    cfg.io_setup.egress_tx_ring = &g_io_requests;
    cfg.io_setup.ingress_rx_ring = &g_io_results;
    cfg.io_setup.on_rx_pushed = etl::delegate<void()>::create<&on_io_result>();
    return abstractx::init(cfg);
}

// The host loop of the flight core: hands results to the waiting coroutines, steps the runtime and
// sleeps (wfe) only when nothing is ready. The timer alarm, the SPI DMA and DRDY interrupts and
// on_io_result() end the sleep; an event that arrives before the wfe is latched, not lost.
[[noreturn]] inline void run_host() noexcept {
    for (;;) {
        (void)g_io.poll_completions();
        const uint64_t next = abstractx::step();
        if (next == kNow || !g_io_results.empty() || Dispatcher::has_pending_resumes()) {
            continue;
        }
        hal::platform_idle_wait();
    }
}

} // namespace abstractx::target::pico2

#endif // PICO2_ABSTRACTX_HPP
