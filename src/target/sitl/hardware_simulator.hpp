/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Linux 6-DOF Quadcopter Hardware Simulation Engine (SITL / HIL)
 */

#ifndef HARDWARE_SIMULATOR_HPP
#define HARDWARE_SIMULATOR_HPP

#include "asp_tlp64.hpp"
#include "pcie_bar_map.hpp"
#include "tlp_ring.hpp"
#include "blackbox_logger.hpp"
#include <cstdint>
#include <cmath>
#include <array>
#include <algorithm>
#include <cstring>
#include <span>

namespace abstractx::sitl {

class HardwareSimulator {
public:
    HardwareSimulator() noexcept : current_timestamp_ns_(1000000000ULL) {}

    void set_motor(size_t index, uint16_t pwm) noexcept {
        if (index < 4) {
            motor_pwm_[index] = std::clamp(pwm, static_cast<uint16_t>(1000), static_cast<uint16_t>(2000));
        }
    }

    // Step 6-DOF physics and hardware simulation by `dt_us` microseconds
    template <typename TelemetryRing>
    void step(uint64_t dt_us, TelemetryRing& telemetry_ring) noexcept {
        const float dt_s = static_cast<float>(dt_us) * 1e-6f;
        current_timestamp_ns_ += (dt_us * 1000ULL);
        step_count_++;

        // 1. Calculate normalized thrust for QuadX motors (0.0 to 1.0)
        std::array<float, 4> thrust{};
        for (size_t i = 0; i < 4; ++i) {
            thrust[i] = static_cast<float>(motor_pwm_[i] - 1000) / 1000.0f;
        }

        // 2. QuadX Rigid-Body Dynamics:
        // Body x forward, y left, z up: roll + is right side down, pitch + is nose down, yaw rate + turns left.
        // The vehicle turns against its motors: a faster clockwise motor turns it left.
        // Motor 0: Rear-Right,  clockwise         (-Roll, +Pitch, +Yaw)
        // Motor 1: Front-Right, counter-clockwise (-Roll, -Pitch, -Yaw)
        // Motor 2: Rear-Left,   counter-clockwise (+Roll, +Pitch, -Yaw)
        // Motor 3: Front-Left,  clockwise         (+Roll, -Pitch, +Yaw)
        constexpr float TORQUE_GAIN = 1500.0f; // deg/s^2 per unit differential thrust
        constexpr float YAW_GAIN    = 600.0f;
        constexpr float DAMPING     = 4.0f;    // Aerodynamic rotational drag

        float torque_roll  = TORQUE_GAIN * ((thrust[2] + thrust[3]) - (thrust[0] + thrust[1]));
        float torque_pitch = TORQUE_GAIN * ((thrust[0] + thrust[2]) - (thrust[1] + thrust[3]));
        float torque_yaw   = YAW_GAIN    * ((thrust[0] + thrust[3]) - (thrust[1] + thrust[2]));

        // Angular acceleration -> rate integration (deg/s)
        gyro_rate_deg_s_[0] += (torque_roll  - DAMPING * gyro_rate_deg_s_[0]) * dt_s;
        gyro_rate_deg_s_[1] += (torque_pitch - DAMPING * gyro_rate_deg_s_[1]) * dt_s;
        gyro_rate_deg_s_[2] += (torque_yaw   - DAMPING * gyro_rate_deg_s_[2]) * dt_s;

        // Rate -> Attitude Angle integration (deg)
        roll_deg_  += gyro_rate_deg_s_[0] * dt_s;
        pitch_deg_ += gyro_rate_deg_s_[1] * dt_s;
        yaw_deg_   -= gyro_rate_deg_s_[2] * dt_s;   // heading: clockwise

        // Clamp attitudes to realistic domain
        roll_deg_  = std::clamp(roll_deg_,  -85.0f, 85.0f);
        pitch_deg_ = std::clamp(pitch_deg_, -85.0f, 85.0f);

        // 3. Vertical Dynamics (Z axis / Altitude)
        // Total thrust normalized: 0.0 to 1.0 (hover ~ 0.50)
        constexpr float DEG2RAD = 0.0174532925f;
        float sin_p = std::sin(pitch_deg_ * DEG2RAD);
        float cos_p = std::cos(pitch_deg_ * DEG2RAD);
        float sin_r = std::sin(roll_deg_ * DEG2RAD);
        float cos_r = std::cos(roll_deg_ * DEG2RAD);

        float avg_thrust = (thrust[0] + thrust[1] + thrust[2] + thrust[3]) * 0.25f;
        float thrust_acc_z = (avg_thrust * 19.62f) * cos_r * cos_p;
        float net_acc_z = thrust_acc_z - 9.81f; // gravity down

        vel_z_m_s_ += net_acc_z * dt_s;
        vel_z_m_s_ -= 0.2f * vel_z_m_s_ * dt_s; // Aerodynamic drag
        alt_m_ += vel_z_m_s_ * dt_s;

        if (alt_m_ <= 0.0f) {
            alt_m_ = 0.0f;
            if (vel_z_m_s_ < 0.0f) vel_z_m_s_ = 0.0f;
            if (avg_thrust < 0.2f) {
                roll_deg_ *= 0.95f;
                pitch_deg_ *= 0.95f;
                gyro_rate_deg_s_[0] *= 0.9f;
                gyro_rate_deg_s_[1] *= 0.9f;
                gyro_rate_deg_s_[2] *= 0.9f;
            }
        }

        // 4. Simulated Body-Frame Accelerometer (1G gravity vector rotated into body frame)
        float acc_x_g = -sin_p;
        float acc_y_g =  sin_r * cos_p;
        float acc_z_g =  cos_r * cos_p;

        // 4. The chip's 14-byte burst from TEMP_DATA1 (2048 LSB/g, 16.4 LSB/(deg/s)): temperature
        // [0..1] (0 = 25 degC), accel [2..7], gyro [8..13], each big-endian. It is kept in the
        // chip's register file, where a burst read finds it.
        const int16_t raw[6] = {
            static_cast<int16_t>(acc_x_g * 2048.0f), static_cast<int16_t>(acc_y_g * 2048.0f),
            static_cast<int16_t>(acc_z_g * 2048.0f), static_cast<int16_t>(gyro_rate_deg_s_[0] * 16.4f),
            static_cast<int16_t>(gyro_rate_deg_s_[1] * 16.4f), static_cast<int16_t>(gyro_rate_deg_s_[2] * 16.4f)};
        auto& bank0 = chip_regs_[0];
        bank0[kBurstReg] = 0u;
        bank0[kBurstReg + 1u] = 0u;
        for (size_t i = 0; i < 6u; ++i) {
            bank0[kBurstReg + 2u + 2u * i] = static_cast<uint8_t>(static_cast<uint16_t>(raw[i]) >> 8);
            bank0[kBurstReg + 3u + 2u * i] = static_cast<uint8_t>(static_cast<uint16_t>(raw[i]) & 0xFFu);
        }

        if (chip_model_) {
            // One DMA_STREAM TLP per DRDY edge, as a board's auto channel sends it: the bytes the
            // armed command reads, on the armed TLP channel with the armed tag.
            if (stream_enabled_ && drdy_active()) {
                std::array<uint8_t, 36> burst{};
                const size_t n = std::min<size_t>(stream_cfg_.rx_len, burst.size());
                const uint8_t reg = static_cast<uint8_t>(stream_cfg_.tx_cmd[0] & 0x7Fu);
                const bool is_read = (stream_cfg_.tx_cmd[0] & 0x80u) != 0u;
                for (size_t i = 0; i < n; ++i) {
                    burst[i] = is_read ? read_reg(static_cast<uint8_t>(reg + i)) : 0u;
                }
                Tlp64 imu_tlp = Tlp64::make_stream_tx(static_cast<Channel>(stream_cfg_.tlp_channel),
                                                      static_cast<uint16_t>(step_count_),
                                                      std::span<const uint8_t>(burst.data(), n), stream_cfg_.tlp_tag);
                imu_tlp.wire.timestamp_ns = current_timestamp_ns_;
                (void)telemetry_ring.push(imu_tlp);
            }
        } else if (imu_enabled_) {
            Tlp64 imu_tlp{};
            imu_tlp.wire.type = static_cast<uint8_t>(TlpType::DmaStream);
            imu_tlp.wire.channel = static_cast<uint8_t>(Channel::Telemetry);
            imu_tlp.wire.target_address = bar::ImuBase + reg::imu::ContinuousAddr;
            imu_tlp.wire.timestamp_ns = current_timestamp_ns_;
            imu_tlp.wire.sequence = static_cast<uint16_t>(step_count_);
            for (size_t i = 0; i < kBurstLen; ++i) {
                imu_tlp.wire.payload[i] = bank0[kBurstReg + i];
            }
            imu_tlp.wire.length_dw = 4u;   // 14 bytes, in 32-bit words
            (void)telemetry_ring.push(imu_tlp);
        }
    }

    // ---- The ICM-42688-P behind AbstractX's SPI bridge ----------------------------------------
    // With the chip model on, the simulator answers what a board's IoEngine answers: SPI bridge
    // transfers reach the chip's register file (4 banks, WHO_AM_I 0x47) and DMA_CFG arms the DRDY
    // stream. Samples are sent only while the stream is enabled and the registers that the driver
    // must write make the chip raise DRDY, so SITL flies on the same driver as a board.
    void use_chip_model(uint8_t bus_id, uint8_t cs) noexcept {
        chip_model_ = true;
        chip_bus_ = bus_id;
        chip_cs_ = cs;
    }

    // Answers every request waiting in `requests`; completions go to `completions`.
    template <typename RequestRing, typename CompletionRing>
    void service_bus(RequestRing& requests, CompletionRing& completions) noexcept {
        Tlp64 req{};
        for (size_t n = 0; n < kMaxRequestsPerService && requests.pop(req); ++n) {
            if (req.wire.type == ASP_TLP_TYPE_DMA_CFG) {
                asp_tlp_auto_dma_cfg_t c{};
                std::memcpy(&c, req.wire.payload, sizeof(c));
                uint8_t status = ASP_STATUS_OK;
                if (c.cmd == ASP_DMA_CMD_SETUP) {
                    stream_cfg_ = c;
                    stream_set_up_ = true;
                } else if ((c.cmd == ASP_DMA_CMD_ENABLE || c.cmd == ASP_DMA_CMD_DISABLE) && stream_set_up_ &&
                           c.channel_id == stream_cfg_.channel_id) {
                    stream_enabled_ = (c.cmd == ASP_DMA_CMD_ENABLE);
                } else {
                    status = ASP_STATUS_DMA_ERROR;
                }
                (void)completions.push(Tlp64::make_hw_fusion_cpl(req.wire.tag, status, c.cmd, c.channel_id));
                continue;
            }
            if (req.wire.target_address != (ASP_ADDR_SPI_BASE | ASP_REG_XFER)) {
                continue;   // nothing else is on this bus: no completion, the caller's timeout ends the wait
            }
            asp_tlp_spi_req_header_t h{};
            std::memcpy(&h, req.wire.payload, sizeof(h));
            const uint8_t* tx = req.wire.payload + sizeof(h);
            const size_t n_bytes = std::min<size_t>(h.tx_len > h.rx_len ? h.tx_len : h.rx_len, 36u);
            std::array<uint8_t, 36> rx{};
            if (h.bus_id == chip_bus_ && h.cs_pin == chip_cs_ && h.tx_len >= 1u) {   // else: no chip, MISO reads 0
                const uint8_t reg = static_cast<uint8_t>(tx[0] & 0x7Fu);
                if ((tx[0] & 0x80u) != 0u) {
                    for (size_t i = 1; i < n_bytes; ++i) {
                        rx[i] = read_reg(static_cast<uint8_t>(reg + i - 1u));
                    }
                } else if (h.tx_len >= 2u) {
                    write_reg(reg, tx[1]);
                }
            }
            (void)completions.push(Tlp64::make_spi_cpl(req.wire.tag, ASP_STATUS_OK,
                                                       std::span<const uint8_t>(rx.data(), n_bytes)));
        }
    }

    [[nodiscard]] bool stream_enabled() const noexcept { return stream_enabled_; }
    [[nodiscard]] uint32_t chip_register_writes() const noexcept { return chip_writes_; }

    void handle_mem_write(uint32_t addr, uint32_t value) noexcept {
        if (addr == (bar::ImuBase + reg::imu::Control)) {
            imu_enabled_ = (value & 0x01) != 0;
        }
    }

    uint64_t timestamp_ns() const noexcept { return current_timestamp_ns_; }
    float roll_deg() const noexcept { return roll_deg_; }
    float pitch_deg() const noexcept { return pitch_deg_; }
    float yaw_deg() const noexcept { return yaw_deg_; }
    float altitude_m() const noexcept { return alt_m_; }
    float vario_m_s() const noexcept { return vel_z_m_s_; }

private:
    // ICM-42688-P register addresses used by the model (datasheet DS-000347, register map)
    static constexpr uint8_t kRegDeviceConfig = 0x11u;
    static constexpr uint8_t kBurstReg        = 0x1Du;   // TEMP_DATA1, 14 bytes to GYRO_DATA_Z0
    static constexpr size_t  kBurstLen        = 14u;
    static constexpr uint8_t kRegPwrMgmt0     = 0x4Eu;
    static constexpr uint8_t kRegIntSource0   = 0x65u;
    static constexpr uint8_t kRegWhoAmI       = 0x75u;
    static constexpr uint8_t kRegBankSel      = 0x76u;
    static constexpr uint8_t kWhoAmI          = 0x47u;
    static constexpr size_t  kMaxRequestsPerService = 64u;

    [[nodiscard]] uint8_t read_reg(uint8_t reg) const noexcept {
        const uint8_t r = static_cast<uint8_t>(reg & 0x7Fu);
        if (r == kRegBankSel) { return chip_bank_; }
        if (chip_bank_ == 0u && r == kRegWhoAmI) { return kWhoAmI; }
        return chip_regs_[chip_bank_][r];
    }

    void write_reg(uint8_t reg, uint8_t value) noexcept {
        ++chip_writes_;
        if (reg == kRegBankSel) {
            chip_bank_ = static_cast<uint8_t>(value & 0x03u);
        } else if (chip_bank_ == 0u && reg == kRegDeviceConfig && (value & 0x01u) != 0u) {
            chip_regs_ = {};   // soft reset: every register back to 0, bank 0
            chip_bank_ = 0u;
        } else {
            chip_regs_[chip_bank_][reg] = value;
        }
    }

    // The chip raises DRDY on INT1 only with accel and gyro in low-noise mode and DRDY routed.
    [[nodiscard]] bool drdy_active() const noexcept {
        return (chip_regs_[0][kRegPwrMgmt0] & 0x0Fu) == 0x0Fu && (chip_regs_[0][kRegIntSource0] & 0x08u) != 0u;
    }

    bool chip_model_{false};
    uint8_t chip_bus_{0};
    uint8_t chip_cs_{0};
    uint8_t chip_bank_{0};
    std::array<std::array<uint8_t, 128>, 4> chip_regs_{};
    uint32_t chip_writes_{0};
    asp_tlp_auto_dma_cfg_t stream_cfg_{};
    bool stream_set_up_{false};
    bool stream_enabled_{false};

    uint64_t current_timestamp_ns_{0};
    uint64_t step_count_{0};
    bool imu_enabled_{true};

    std::array<uint16_t, 4> motor_pwm_{1000, 1000, 1000, 1000};
    std::array<float, 3> gyro_rate_deg_s_{0.0f, 0.0f, 0.0f};

    float roll_deg_{0.0f};
    float pitch_deg_{0.0f};
    float yaw_deg_{0.0f};
    float alt_m_{0.0f};
    float vel_z_m_s_{0.0f};
};

} // namespace abstractx::sitl

#endif // HARDWARE_SIMULATOR_HPP
