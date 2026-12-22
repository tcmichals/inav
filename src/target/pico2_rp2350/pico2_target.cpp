/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - RP2350 Pico 2 W Platform Target Implementation
 *
 * Core 0 peripherals:
 *   - (SPI1 and the IMU DRDY pin belong to AbstractX's Pico target: its SPI driver and
 *     IoProcessor set them up on the flight core, [SPEC-DRV-01])
 *   - I2C1 bus init (GP6/GP7) for BMP280 + QMC5883L at 400 kHz
 *
 * All pin assignments loaded from ConfigRegistry::get().sensor at runtime.
 */

#include "pico2_target.hpp"
#include "pio_imu_reader.hpp"
#include "config_registry.hpp"
#include "bus_concepts.hpp"
#include <chrono>

#if defined(PICO_BOARD)
#  include "hardware/spi.h"
#  include "hardware/i2c.h"
#  include "hardware/uart.h"
#  include "hardware/gpio.h"
#  include "pico/time.h"
#endif

namespace abstractx::target::pico2 {

// ---------------------------------------------------------------------------
// Singleton bus instances constructed from SensorConfig defaults.
// Constructed once on first use; zero dynamic allocation.
// ---------------------------------------------------------------------------
static drivers::bus::Pico2I2cBus& baro_mag_i2c_bus() noexcept {
    const auto& sc = ConfigRegistry::get().sensor;
    static drivers::bus::Pico2I2cBus instance{sc.baro_mag_i2c};
    return instance;
}

// ---------------------------------------------------------------------------
// Core 0: Init all physical buses from SensorConfig (called before multicore)
// ---------------------------------------------------------------------------
void Pico2Target::init_core0_peripherals() noexcept {
    // 1. SPI1 (IMU) is not set up here: AbstractX's SPI driver owns it.

    // 2. I2C1 — Barometer + Magnetometer (400 kHz Fast-Mode)
    (void)baro_mag_i2c_bus().init();

    // 3. UART0 (GPS) is not set up here: AbstractX's UART driver owns it.
}

void Pico2Target::init_core1_flight_loop() noexcept {
    // Core 1 is launched via multicore_launch_core1() in pico2_main.cpp.
    // The flight engine coroutine is started there — nothing needed here.
}

uint64_t Pico2Target::get_hardware_timestamp_ns() noexcept {
#if defined(PICO_BOARD)
    return static_cast<uint64_t>(time_us_64()) * 1000u;
#else
    auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
#endif
}

bool Pico2Target::flash_write(uint32_t offset,
                               std::span<const uint8_t> data) noexcept {
#if defined(PICO_BOARD)
    // RP2350 QSPI flash page-program (256-byte aligned writes)
    // flash_range_erase / flash_range_program from pico-sdk
    (void)offset; (void)data;
    // TODO: implement flash_range_program wrapper
    return true;
#else
    (void)offset; (void)data;
    return true;
#endif
}

bool Pico2Target::flash_read(uint32_t offset,
                              std::span<uint8_t> data) noexcept {
#if defined(PICO_BOARD)
    // RP2350 XIP base: 0x10000000 + offset (memory-mapped read, no SPI needed)
    static constexpr uint32_t FLASH_XIP_BASE = 0x10000000u;
    const uint8_t* src = reinterpret_cast<const uint8_t*>(FLASH_XIP_BASE + offset);
    for (size_t i = 0u; i < data.size(); ++i) { data[i] = src[i]; }
    return true;
#else
    (void)offset; (void)data;
    return true;
#endif
}

// ---------------------------------------------------------------------------
// Accessors for main.cpp to obtain the singleton buses (no new/malloc)
// ---------------------------------------------------------------------------
drivers::bus::Pico2I2cBus& Pico2Target::get_baro_mag_i2c_bus() noexcept {
    return baro_mag_i2c_bus();
}

} // namespace abstractx::target::pico2
