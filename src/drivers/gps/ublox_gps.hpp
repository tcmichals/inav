/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - The u-blox receiver on AbstractX's UART
 *
 * Port of INAV's gpsProtocolStateThread() and gpsConfigure() (external/inav, io/gps_ublox.c): baud
 * rate switch, version, setup, then samples; one second of silence starts it again. Every wait is
 * bounded and none blocks.
 */

#ifndef UBLOX_GPS_HPP
#define UBLOX_GPS_HPP

#include "ubx_parser.hpp"
#include "abstractx/coro.hpp"
#include "abstractx/hal/platform.hpp"
#include "abstractx/hal/uart.hpp"
#include <array>
#include <string_view>

namespace abstractx::drivers::gps {

struct UbloxConfig {
    uint32_t baud{115200};   // the rate the receiver is switched to
    uint8_t  nav_hz{8};      // gps_ublox_nav_hz
    bool     auto_baud{true};
    bool     auto_config{true};
};

// @impl [SPEC-DRV-02] docs/HARDWARE_DRIVERS.md
// @from inav io/gps_ublox.c: gpsConfigure, gpsProtocolStateThread | unchecked [SPEC-DRV-02]: receiver set-up and restart after silence
class UbloxGps {
public:
    enum class State : uint8_t { Idle, Initializing, Receiving, LostCommunication, NoUart };
    using OnSample = void (*)(void* ctx, const GpsSample& sample);

    UbloxGps(hal::IUart& uart, hal::ITimer& timer, const UbloxConfig& cfg = {}) noexcept
        : uart_(uart), timer_(timer), cfg_(cfg) {}

    // The driver task: spawn it once. on_sample gets every solution, also one without a fix.
    coro::Task<void> run(OnSample on_sample, void* ctx) {
        uart_.init(cfg_.baud);
        while (!stop_) {
            state_ = State::Initializing;
            (void)co_await timer_.sleep_ms_async(kInitDelayMs);
            if (co_await start_receiver()) {
                while (!stop_ && co_await wait_for(Event::Sample, kTimeoutMs)) {
                    state_ = State::Receiving;
                    on_sample(ctx, parser_.latest_sample());
                }
            }
            if (state_ == State::NoUart) co_return;
            state_ = State::LostCommunication;
            ++timeouts_;
        }
    }

    void stop() noexcept { stop_ = true; }
    [[nodiscard]] State state() const noexcept { return state_; }
    [[nodiscard]] uint32_t timeouts() const noexcept { return timeouts_; }
    [[nodiscard]] const UbxVersion& version() const noexcept { return parser_.version(); }

private:
    static constexpr uint32_t kInitDelayMs = 500;         // GPS_INIT_DELAY
    static constexpr uint32_t kTimeoutMs = 1000;          // GPS_TIMEOUT
    static constexpr uint32_t kCommandTimeoutMs = 500;    // GPS_CFG_CMD_TIMEOUT_MS, GPS_SHORT_TIMEOUT
    static constexpr uint32_t kBaudChangeDelayMs = 100;   // GPS_BAUD_CHANGE_DELAY
    static constexpr int      kVersionTries = 3;          // GPS_VERSION_RETRY_TIMES

    enum class Event : uint8_t { Sample, Answer, Version };
    enum class Need : uint8_t { Ack, AckOrNak, Nothing };   // Nothing: go on after the timeout too

    struct BaudCommand {
        uint32_t         baud;
        std::string_view text;
    };
    // baudInitDataNMEA, up to gps_auto_baud_max_supported (230400)
    static constexpr std::array<BaudCommand, 6> kBauds{{
        {115200, "$PUBX,41,1,0003,0001,115200,0*1E\r\n"}, {57600, "$PUBX,41,1,0003,0001,57600,0*2D\r\n"},
        {38400, "$PUBX,41,1,0003,0001,38400,0*26\r\n"},   {19200, "$PUBX,41,1,0003,0001,19200,0*23\r\n"},
        {9600, "$PUBX,41,1,0003,0001,9600,0*16\r\n"},     {230400, "$PUBX,41,1,0003,0001,230400,0*1C\r\n"}}};

    // Feed received bytes to the parser until the event or the time is over
    coro::Task<bool> wait_for(Event event, uint32_t timeout_ms) {
        const uint64_t end_us = timer_.get_time_us() + uint64_t{timeout_ms} * 1000u;
        while (true) {
            if (event == Event::Answer && parser_.ack() != UbxAck::Waiting) co_return true;
            if (event == Event::Version && parser_.version().hw != 0u) co_return true;
            const uint64_t now_us = timer_.get_time_us();
            if (now_us >= end_us) co_return false;

            const hal::UartRxView view = co_await uart_.read_async(1, static_cast<uint32_t>(end_us - now_us));
            if (view.status != hal::UartStatus::Ok && view.status != hal::UartStatus::Timeout) {
                state_ = State::NoUart;   // no receive ring or no timer on this port, or cancelled
                co_return false;
            }
            const uint64_t stamp_ns = timer_.get_time_us() * 1000u;
            size_t used = 0;
            bool sample = false;
            while (used < view.size() && !sample) sample = parser_.parse_byte(view[used++], stamp_ns);
            if (uart_.release_rx(used) != hal::UartStatus::Ok) {
                parser_.reset();          // some of these bytes were overwritten while they were read
            } else if (sample && event == Event::Sample) {
                co_return true;
            }
        }
    }

    coro::Task<bool> send(UbxWirePacket packet, Need need) {
        tx_ = packet;
        parser_.expect_ack(tx_.data[3]);
        (void)co_await uart_.write_async(std::span<const uint8_t>(tx_.data.data(), tx_.len));
        (void)co_await wait_for(Event::Answer, kCommandTimeoutMs);
        const UbxAck a = parser_.ack();
        co_return state_ != State::NoUart &&
            (need == Need::Nothing || a == UbxAck::Ack || (need == Need::AckOrNak && a == UbxAck::Nak));
    }

    coro::Task<bool> start_receiver() {
        if (cfg_.auto_baud) {
            std::string_view command{};
            for (const BaudCommand& b : kBauds) {
                if (b.baud == cfg_.baud) command = b.text;
            }
            for (const BaudCommand& b : kBauds) {   // tell it at every rate it may be using
                if (!uart_.set_baud_rate(b.baud)) continue;
                (void)co_await uart_.write_async(command);
                (void)co_await timer_.sleep_ms_async(kBaudChangeDelayMs);
            }
        }
        if (!uart_.set_baud_rate(cfg_.baud)) co_return false;
        parser_.reset();
        if (!cfg_.auto_config) co_return true;

        parser_.clear_version();
        for (int i = 0; i < kVersionTries && parser_.version().hw == 0u; ++i) {
            tx_ = UbxParser::make_mon_ver_poll();
            (void)co_await uart_.write_async(std::span<const uint8_t>(tx_.data.data(), tx_.len));
            (void)co_await wait_for(Event::Version, kCommandTimeoutMs);
            if (state_ == State::NoUart) co_return false;
        }
        co_return co_await configure();
    }

    // gpsConfigure() without SBAS and constellations: those stay as the receiver has them
    coro::Task<bool> configure() {
        const UbxVersion v = parser_.version();
        if (v.gt(23, 1)) {   // M9 and later
            static constexpr std::array<UbxKeyValue, 2> kNav{{{0x20110021, UbxParser::kDynModelAir2g}, {0x20110011, 3}}};
            static constexpr std::array<UbxKeyValue, 5> kNmeaOff{{
                {0x209100bb, 0}, {0x209100ca, 0}, {0x209100c0, 0}, {0x209100ac, 0}, {0x209100b1, 0}}};
            static constexpr std::array<UbxKeyValue, 7> kMessages{{
                {0x2091002a, 0}, {0x2091001b, 0}, {0x20910043, 0}, {0x2091005c, 0}, {0x20910007, 1}, {0x20910346, 0}, {0x20910016, 0}}};
            if (!co_await send(UbxParser::make_cfg_valset(kNav, 1), Need::Ack)) co_return false;
            if (!co_await send(UbxParser::make_cfg_valset(kNmeaOff, 1), Need::Nothing)) co_return false;
            if (!co_await send(UbxParser::make_cfg_valset(kMessages, 1), Need::Nothing)) co_return false;
        } else {
            if (!co_await send(UbxParser::make_cfg_nav5(), Need::Ack)) co_return false;
            for (uint8_t nmea = 0; nmea <= 5u; ++nmea) {
                if (!co_await send(UbxParser::make_cfg_msg(0xF0, nmea, 0), Need::Ack)) co_return false;
            }
            const uint8_t old = v.gte(15, 0) ? 0u : 1u;   // u-blox 6 and 7: no NAV-PVT, four messages instead
            for (const uint8_t id : std::array<uint8_t, 4>{0x02, 0x03, 0x06, 0x12}) {
                if (!co_await send(UbxParser::make_cfg_msg(0x01, id, old), Need::Ack)) co_return false;
            }
            if (old == 0u && !co_await send(UbxParser::make_cfg_msg(0x01, 0x07, 1), Need::AckOrNak)) co_return false;
        }
        const uint16_t period_ms = v.hw >= 7u && cfg_.nav_hz != 0u ? static_cast<uint16_t>(1000u / cfg_.nav_hz) : uint16_t{200};
        if (!co_await send(rate_packet(v, period_ms), Need::AckOrNak)) co_return false;
        if (parser_.ack() == UbxAck::Nak) co_return co_await send(rate_packet(v, 200), Need::Ack);   // safe 5 Hz
        co_return true;
    }

    static UbxWirePacket rate_packet(const UbxVersion& v, uint16_t period_ms) noexcept {
        const uint16_t ms = std::max<uint16_t>(v.major >= 24u ? 25u : 50u, period_ms);
        if (!v.gt(23, 1)) return UbxParser::make_cfg_rate(ms);
        return UbxParser::make_cfg_valset(std::array<UbxKeyValue, 2>{{{0x30210001, ms}, {0x30210002, 1}}}, 2);
    }

    hal::IUart&   uart_;
    hal::ITimer&  timer_;
    UbloxConfig   cfg_{};
    UbxParser     parser_{};
    UbxWirePacket tx_{};
    State         state_{State::Idle};
    uint32_t      timeouts_{0};
    bool          stop_{false};
};

} // namespace abstractx::drivers::gps

#endif // UBLOX_GPS_HPP
