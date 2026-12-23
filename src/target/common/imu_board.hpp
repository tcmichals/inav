/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Where the IMU is on the board, from the run-time configuration.
 */

#ifndef IMU_BOARD_HPP
#define IMU_BOARD_HPP

#include "config_registry.hpp"
#include "icm42688p.hpp"
#include "abstractx/hal/io_processor.hpp"

namespace abstractx::target::common {

// @impl [SPEC-DRV-01] docs/HARDWARE_DRIVERS.md (bus, chip select, interrupt pin and auto channel
// come from the board configuration at run time)
struct ImuBoard {
    drivers::imu::SpiDevice  dev{};       // AbstractX SPI port and chip-select index
    drivers::imu::DrdyStream drdy{};      // auto channel, INT1 pin, sample tag
    uint32_t                 spi_hz{0};
};

// SensorConfig::imu_spi is SPI1 with one chip select (index 0). The IMU has auto channel 0 and
// its samples carry tag 1: FlightEngine reads tag 2 as GPS and tag 4 as the barometer.
inline constexpr uint8_t kImuSpiPort     = 1u;
inline constexpr uint8_t kImuChipSelect  = 0u;
inline constexpr uint8_t kImuAutoChannel = 0u;
inline constexpr uint8_t kImuSampleTag   = 1u;

[[nodiscard]] inline ImuBoard imu_board(const SensorConfig& sc) noexcept {
    ImuBoard b{};
    b.dev = drivers::imu::SpiDevice{kImuSpiPort, kImuChipSelect};
    b.drdy = drivers::imu::DrdyStream{kImuAutoChannel, sc.imu_spi.drdy_pin, kImuSampleTag};
    b.spi_hz = sc.imu_spi.baud_hz;
    return b;
}

[[nodiscard]] inline drivers::imu::ImuConfig imu_config(const SensorConfig& sc) noexcept {
    drivers::imu::ImuConfig c{};
    c.odr_hz          = sc.imu_odr_hz;
    c.accel_range_g   = sc.imu_accel_range_g;
    c.gyro_range_dps  = sc.imu_gyro_range_dps;
    c.enable_drdy_int = sc.imu_enable_drdy;
    return c;
}

// The auto channel a board's IoProcessor needs before the driver can arm it with DMA_CFG. It starts
// disabled: an enabled auto channel locks the bus, and the driver's init needs the bus first.
[[nodiscard]] inline hal::AutoChannelConfig imu_auto_channel(const ImuBoard& b) noexcept {
    const asp_tlp_auto_dma_cfg_t d = drivers::imu::Icm42688p::auto_dma_cfg(b.dev, b.drdy);
    hal::AutoChannelConfig c{};
    c.channel_id     = d.channel_id;
    c.auto_mode      = false;
    c.trigger_mode   = hal::TriggerMode::GpioEdge;
    c.trigger_pin    = b.drdy.trigger_pin;
    c.trigger_rising = true;
    c.bus_type       = hal::BusType::Spi;
    c.bus_index      = d.bus_id;
    c.bus_speed_hz   = b.spi_hz;
    c.cs_pin         = b.dev.cs;
    c.tx_cmd[0]      = d.tx_cmd[0];
    c.tx_len         = d.tx_len;
    c.rx_len         = d.rx_len;
    c.tlp_channel    = d.tlp_channel;
    c.tlp_tag        = d.tlp_tag;
    return c;
}

} // namespace abstractx::target::common

#endif // IMU_BOARD_HPP
