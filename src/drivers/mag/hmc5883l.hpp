/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - HMC5883L compass on AbstractX's bus
 *
 * Port of INAV's drivers/compass/compass_hmc5883l.c (external/inav).
 */

#ifndef HMC5883L_HPP
#define HMC5883L_HPP

#include "abstractx/coro.hpp"
#include "abstractx/hal/platform.hpp"
#include "asp_tlp64.hpp"
#include <array>
#include <cstring>
#include <optional>
#include <span>

namespace abstractx::drivers::mag {

inline constexpr uint8_t kMagSampleTag = 3u;

// @impl [SPEC-DRV-03] docs/HARDWARE_DRIVERS.md
// @from inav drivers/compass/compass_hmc5883l.c: deviceDetect, hmc5883lInit, hmc5883lRead | same [SPEC-DRV-03]: the compass on the A7Z; waits do not block
class Hmc5883l {
public:
    static constexpr uint8_t kAddress = 0x1E;

    struct Raw {
        int16_t x{0}, y{0}, z{0};
    };

    Hmc5883l(coro::CoroutineIoEngine& io, uint8_t bus) noexcept : io_(io), bus_(bus) {}

    // deviceDetect() and hmc5883lInit(); false when no HMC5883L answers in 200 tries of 10 ms
    [[nodiscard]] coro::Task<bool> init_async() {
        auto& timer = hal::get_timer_driver();
        bool found = false;
        for (int i = 0; i < 200 && !found; ++i) {
            (void)co_await timer.sleep_ms_async(10u);
            const Tlp64 id = co_await io_.async_transact(Tlp64::make_i2c_read_reg(bus_, kAddress, 0x0A, 1));
            found = ok(id) && data(id)[0] == 'H';
        }
        if (!found) co_return false;
        // A: average of 8, 75 Hz, normal. B: 1.3 Ga (1090 LSB/Ga). Mode: continuous.
        constexpr std::array<std::array<uint8_t, 3>, 3> kSetup{{{0x00, 0x78, 5}, {0x01, 0x20, 5}, {0x02, 0x00, 100}}};
        for (const auto& [reg, value, wait_ms] : kSetup) {
            const uint8_t data[1] = {value};
            if (!ok(co_await io_.async_transact(Tlp64::make_i2c_write_reg(bus_, kAddress, reg, data)))) co_return false;
            (void)co_await timer.sleep_ms_async(wait_ms);
        }
        co_return true;
    }

    // hmc5883lRead(): the registers are X, Z, Y
    [[nodiscard]] coro::Task<std::optional<Raw>> read_async() {
        const Tlp64 r = co_await io_.async_transact(Tlp64::make_i2c_read_reg(bus_, kAddress, 0x03, 6));
        if (!ok(r)) co_return std::nullopt;
        const uint8_t* b = data(r);
        const auto word = [b](size_t i) { return static_cast<int16_t>(static_cast<uint16_t>((b[i] << 8) | b[i + 1])); };
        co_return Raw{word(0), word(4), word(2)};
    }

    // Telemetry packet (tag 3): X, Y, Z big-endian, as MagDriver::parse_tlp() reads it
    [[nodiscard]] static Tlp64 to_tlp(const Raw& m, uint64_t timestamp_ns) noexcept {
        Tlp64 t{};
        t.wire.type = static_cast<uint8_t>(TlpType::DmaStream);
        t.wire.channel = static_cast<uint8_t>(Channel::Telemetry);
        t.wire.tag = kMagSampleTag;
        t.wire.timestamp_ns = timestamp_ns;
        const int16_t v[3] = {m.x, m.y, m.z};
        for (size_t i = 0; i < 3u; ++i) {
            t.wire.payload[2u * i] = static_cast<uint8_t>(static_cast<uint16_t>(v[i]) >> 8);
            t.wire.payload[2u * i + 1u] = static_cast<uint8_t>(static_cast<uint16_t>(v[i]) & 0xFFu);
        }
        return t;
    }

private:
    static bool ok(const Tlp64& cpl) noexcept {
        return cpl.wire.flags == 0u && cpl.wire.payload[0] == ASP_STATUS_OK;
    }
    static const uint8_t* data(const Tlp64& cpl) noexcept { return cpl.wire.payload + sizeof(asp_tlp_i2c_cpl_header_t); }

    coro::CoroutineIoEngine& io_;
    uint8_t bus_;
};

} // namespace abstractx::drivers::mag

#endif // HMC5883L_HPP
