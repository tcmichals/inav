/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - TDK ICM-42688-P on AbstractX's TLP bus: the one driver for every board and SITL.
 */

#ifndef ICM42688P_DRIVER_HPP
#define ICM42688P_DRIVER_HPP

#include "icm42688p_regs.hpp"
#include "imu_base.hpp"
#include "asp_coro.hpp"
#include "asp_tlp64.hpp"
#include "abstractx/hal/platform.hpp"
#include <array>
#include <cstdint>
#include <span>

namespace abstractx::drivers::imu {

// Where the chip is on the board (run-time configuration, never the preprocessor).
struct SpiDevice {
    uint8_t bus_id{0};
    uint8_t cs{0};
};

struct DrdyStream {
    uint8_t auto_channel{0};   // the board's auto channel for this IMU (IoProcessorSetup::channels)
    uint16_t trigger_pin{0};   // INT1 GPIO
    uint8_t source_tag{1};     // tag carried by every sample TLP
};

// @impl [SPEC-DRV-01] docs/HARDWARE_DRIVERS.md
// @from inav drivers/accgyro/accgyro_icm42605.c: icm42605AccAndGyroInit | different [SPEC-DRV-01]: same registers, order, values and delays; a soft reset comes first
// @from inav drivers/accgyro/accgyro_icm42605.c: icm42605AccRead, icm42605GyroRead | different [SPEC-DRV-01]: one read for temperature, acc and gyro, so they belong to the same moment
// @from inav drivers/accgyro/accgyro_icm42605.c: icm42605DeviceDetect | unchecked [SPEC-DRV-01]: finds the chip; ours asks once
// Register access is SPI bridge TLPs (ASP_ADDR_SPI_BASE), which every target's IoEngine (Linux,
// Pico 2 W, E906) and the SITL plugin answer; samples are an auto-DMA stream armed with DMA_CFG,
// one DMA_STREAM TLP per DRDY edge.
class Icm42688p {
public:
    static constexpr uint8_t kSpiRead = 0x80u;

    Icm42688p(coro::CoroutineIoEngine& io, SpiDevice dev, const ImuConfig& cfg = ImuConfig{}) noexcept
        : io_{io}, dev_{dev}, cfg_{cfg} {}

    // One write of the init sequence. Bits in `keep` are read from the chip first and stay as they are.
    struct InitStep {
        uint8_t reg;
        uint8_t value;
        uint8_t delay_ms{0};
        uint8_t keep{0};
    };

    // The writes after the soft reset: INAV's icm42605AccAndGyroInit(), same order, values and delays.
    [[nodiscard]] static constexpr std::array<InitStep, 19> init_steps(const ImuConfig& cfg, uint8_t who_am_i) noexcept {
        using namespace icm42688p_regs;
        const uint8_t odr = icm42688p::odr_from_hz(cfg.odr_hz);
        const uint8_t gfs = icm42688p::gyro_fs_from_dps(cfg.gyro_range_dps);
        const uint8_t afs = icm42688p::accel_fs_from_g(cfg.accel_range_g);
        const AafConfig aaf = (who_am_i == WHO_AM_I_ICM42605) ? AAF_42605_249HZ : AAF_42688P_258HZ;
        const auto deltsqr_l = static_cast<uint8_t>(aaf.deltsqr & 0xFFu);
        const auto aaf5 = static_cast<uint8_t>((aaf.deltsqr >> 8u) | (aaf.bitshift << 4u));
        return {{
            {REG_BANK_SEL, 0x00u},
            {REG_PWR_MGMT0, static_cast<uint8_t>(ACCEL_MODE_LN | GYRO_MODE_LN), 15u},
            {REG_GYRO_CONFIG0, static_cast<uint8_t>((gfs << 5u) | odr), 15u},
            {REG_ACCEL_CONFIG0, static_cast<uint8_t>((afs << 5u) | odr), 15u},
            {REG_GYRO_ACCEL_CFG0, UI_FILT_BW_LOW_LATENCY, 15u},
            {REG_BANK_SEL, 0x01u},
            {B1_GYRO_CONFIG_STATIC3, aaf.delt},
            {B1_GYRO_CONFIG_STATIC4, deltsqr_l},
            {B1_GYRO_CONFIG_STATIC5, aaf5},
            {REG_BANK_SEL, 0x02u},
            {B2_ACCEL_CONFIG_STATIC2, static_cast<uint8_t>(aaf.delt << 1u)},   // the accel field starts at bit 1
            {B2_ACCEL_CONFIG_STATIC3, deltsqr_l},
            {B2_ACCEL_CONFIG_STATIC4, aaf5},
            {REG_BANK_SEL, 0x00u},
            {REG_INT_CONFIG, static_cast<uint8_t>(INT1_DRIVE_PP | INT1_POLARITY_HIGH | INT1_MODE_PULSED), 15u},
            {REG_INT_CONFIG0, 0x00u, 100u},
            {REG_INT_SOURCE0, UI_DRDY_INT1_EN},
            {REG_INT_CONFIG1, static_cast<uint8_t>(INT_TPULSE_8US | INT_TDEASSERT_DISABLED), 15u,
             static_cast<uint8_t>(~(INT_TPULSE_8US | INT_TDEASSERT_DISABLED | INT_ASYNC_RESET_BIT))},
            {REG_INTF_CONFIG1, AFSR_DISABLE, 15u, static_cast<uint8_t>(~AFSR_MASK)},
        }};
    }

    // Takes about 210 ms (INAV's delays). A lost completion never arrives: the caller bounds this with coro::with_timeout.
    [[nodiscard]] coro::Task<ImuInitResult> init_async() noexcept {
        using namespace icm42688p_regs;
        initialized_ = false;
        const Tlp64 who = co_await io_.async_transact(read_req(REG_WHO_AM_I));
        if (!ok(who)) co_return ImuInitResult::BusError;
        const uint8_t id = data(who, 1);
        if (id != WHO_AM_I_ICM42688P && id != WHO_AM_I_ICM42605) co_return ImuInitResult::WhoAmIMismatch;

        if (!ok(co_await io_.async_transact(write_req(REG_DEVICE_CONFIG, 0x01u)))) co_return ImuInitResult::BusError;
        (void)co_await hal::get_timer_driver().sleep_ms_async(2u);   // oscillator lock after reset

        for (const InitStep& w : init_steps(cfg_, id)) {
            uint8_t value = w.value;
            if (w.keep != 0u) {
                const Tlp64 old = co_await io_.async_transact(read_req(w.reg));
                if (!ok(old)) co_return ImuInitResult::BusError;
                value = static_cast<uint8_t>(value | (data(old, 1) & w.keep));
            }
            if (!ok(co_await io_.async_transact(write_req(w.reg, value)))) co_return ImuInitResult::BusError;
            if (w.delay_ms != 0u) (void)co_await hal::get_timer_driver().sleep_ms_async(w.delay_ms);
        }
        initialized_ = true;
        co_return ImuInitResult::Ok;
    }

    // Arms the board's auto channel: on each INT1 edge it reads the 14-byte burst and sends it as one
    // DMA_STREAM TLP on the Telemetry channel, read with io.async_await_stream().
    [[nodiscard]] coro::Task<bool> arm_drdy_stream(DrdyStream s) noexcept {
        if (!ok(co_await io_.async_transact(Tlp64::make_hw_fusion_setup(auto_dma_cfg(dev_, s))))) co_return false;
        co_return ok(co_await io_.async_transact(Tlp64::make_hw_fusion_control(s.auto_channel, true)));
    }

    [[nodiscard]] static constexpr asp_tlp_auto_dma_cfg_t auto_dma_cfg(SpiDevice dev, DrdyStream s) noexcept {
        asp_tlp_auto_dma_cfg_t c{};
        c.cmd = ASP_DMA_CMD_SETUP;
        c.channel_id = s.auto_channel;
        c.trigger_pin = static_cast<uint8_t>(s.trigger_pin & 0xFFu);
        c.trigger_pin_hi = static_cast<uint8_t>(s.trigger_pin >> 8u);
        c.trigger_edge = ASP_GPIO_EDGE_RISING;   // INT1 push-pull, active high
        c.bus_type = 0;                          // SPI
        c.bus_id = dev.bus_id;
        c.tx_len = 1;
        c.rx_len = icm42688p::kBurstLen;
        c.tx_cmd[0] = static_cast<uint8_t>(icm42688p::kBurstReg | kSpiRead);
        c.tlp_channel = ASP_CHANNEL_TELEMETRY;
        c.tlp_tag = s.source_tag;
        return c;
    }

    [[nodiscard]] bool is_initialized() const noexcept { return initialized_; }

    // A DMA_STREAM sample TLP from the armed auto channel.
    [[nodiscard]] static ImuSample parse_sample(const Tlp64& tlp) noexcept {
        return icm42688p::parse_burst(std::span<const uint8_t>(tlp.wire.payload, icm42688p::kBurstLen),
                                      tlp.wire.timestamp_ns);
    }

    [[nodiscard]] static constexpr ImuAutoDmaProfile auto_dma_profile() noexcept {
        return ImuAutoDmaProfile{
            .burst_reg = icm42688p_regs::REG_TEMP_DATA1,
            .burst_len = icm42688p::kBurstLen,
            .trigger_edge_rising = true,
        };
    }

    [[nodiscard]] static ImuSample parse_raw_burst(std::span<const uint8_t> raw, uint64_t timestamp_ns) noexcept {
        return icm42688p::parse_burst(raw, timestamp_ns);
    }

    [[nodiscard]] static ImuSample parse_tlp(const Tlp64& tlp) noexcept {
        if (tlp.wire.type == ASP_TLP_TYPE_DMA_STREAM) {
            return parse_raw_burst(tlp.payload(), tlp.wire.timestamp_ns);
        }

        ImuSample sample{};
        sample.timestamp_ns = tlp.wire.timestamp_ns;

        const uint8_t* p = tlp.wire.payload;

        int16_t raw_ax = static_cast<int16_t>((static_cast<int16_t>(p[0])  << 8) | p[1]);
        int16_t raw_ay = static_cast<int16_t>((static_cast<int16_t>(p[2])  << 8) | p[3]);
        int16_t raw_az = static_cast<int16_t>((static_cast<int16_t>(p[4])  << 8) | p[5]);
        int16_t raw_gx = static_cast<int16_t>((static_cast<int16_t>(p[6])  << 8) | p[7]);
        int16_t raw_gy = static_cast<int16_t>((static_cast<int16_t>(p[8])  << 8) | p[9]);
        int16_t raw_gz = static_cast<int16_t>((static_cast<int16_t>(p[10]) << 8) | p[11]);
        int16_t raw_t  = static_cast<int16_t>((static_cast<int16_t>(p[12]) << 8) | p[13]);

        sample.accel_g[0] = static_cast<float>(raw_ax) * (1.0f / 2048.0f);
        sample.accel_g[1] = static_cast<float>(raw_ay) * (1.0f / 2048.0f);
        sample.accel_g[2] = static_cast<float>(raw_az) * (1.0f / 2048.0f);

        sample.gyro_deg_s[0] = static_cast<float>(raw_gx) * (1.0f / 16.4f);
        sample.gyro_deg_s[1] = static_cast<float>(raw_gy) * (1.0f / 16.4f);
        sample.gyro_deg_s[2] = static_cast<float>(raw_gz) * (1.0f / 16.4f);

        sample.temperature_c = (static_cast<float>(raw_t) / 132.48f) + 25.0f;

        return sample;
    }

    [[nodiscard]] Tlp64 read_req(uint8_t reg) const noexcept {
        const uint8_t tx[1] = {static_cast<uint8_t>(reg | kSpiRead)};
        return Tlp64::make_spi_transfer(dev_.bus_id, dev_.cs, tx, 2u);   // byte 1 clocks the value in
    }

    [[nodiscard]] Tlp64 write_req(uint8_t reg, uint8_t value) const noexcept {
        const uint8_t tx[2] = {static_cast<uint8_t>(reg & 0x7Fu), value};
        return Tlp64::make_spi_transfer(dev_.bus_id, dev_.cs, tx, 0u);
    }

    // A bridge or DMA_CFG completion succeeded (a refused request comes back with flags 1).
    [[nodiscard]] static bool ok(const Tlp64& cpl) noexcept {
        return cpl.wire.flags == 0u && cpl.wire.payload[0] == ASP_STATUS_OK;
    }

    // Byte i clocked in during an SPI bridge transfer (after the 4-byte completion header).
    [[nodiscard]] static uint8_t data(const Tlp64& cpl, size_t i) noexcept {
        return cpl.wire.payload[sizeof(asp_tlp_spi_cpl_header_t) + i];
    }

private:
    coro::CoroutineIoEngine& io_;
    SpiDevice dev_{};
    ImuConfig cfg_{};
    bool initialized_{false};
};

} // namespace abstractx::drivers::imu

#endif // ICM42688P_DRIVER_HPP
