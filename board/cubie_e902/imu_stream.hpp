// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-37] docs/SPECIFICATION.md
// The IMU's samples to Linux, and the chip set up again when they stop: a dip of its supply gives it its power-on settings, and then it is silent.
// It waits longer than INAV does (0.2 s), so INAV has disarmed before samples come again. The same code runs in the tests on a PC.
#pragma once
#include "icm42688p.hpp"
#include "abstractx/coro.hpp"
#include <cstdint>
#include <variant>

namespace board {
namespace ax = abstractx;
namespace imu = abstractx::drivers::imu;

class ImuStream {
public:
    using Send = void (*)(const ax::Tlp64&);
    using BeforeSetUp = void (*)() noexcept;
    ImuStream(ax::coro::CoroutineIoEngine& io, imu::SpiDevice chip, imu::DrdyStream stream, uint32_t odr_hz, Send send, BeforeSetUp before) noexcept
        : io_(io), stream_(stream), chip_(io, chip, config(odr_hz)), send_(send), before_(before) {}

    // The task: spawn it once. It never ends.
    ax::coro::Task<void> run() {
        auto& timer = ax::hal::get_timer_driver();
        for (;;) {
            before_();
            // While the stream is on, the bus belongs to it and every other request to the chip is refused.
            (void)co_await ax::coro::with_timeout(stream_off(), timer, kBusTimeoutUs);
            const auto init = co_await ax::coro::with_timeout(chip_.init_async(), timer, kBusTimeoutUs);
            const auto* r = std::get_if<0>(&init);
            if (r != nullptr && *r == imu::ImuInitResult::Ok) {
                const auto armed = co_await ax::coro::with_timeout(chip_.arm_drdy_stream(stream_), timer, kBusTimeoutUs);
                const auto* ok = std::get_if<0>(&armed);
                if (ok != nullptr && *ok) {
                    state_ = "on";
                    (void)co_await ax::coro::when_any(forward(), silent());
                    state_ = "SILENT";
                    ++lost_;
                    continue;
                }
            }
            state_ = r == nullptr ? "no answer" : (*r == imu::ImuInitResult::WhoAmIMismatch ? "wrong chip" : "bus error");
            (void)co_await timer.sleep_ms_async(kRetryMs);
        }
    }
    const char* state() const noexcept { return state_; }
    uint32_t samples() const noexcept { return samples_; }
    uint32_t lost() const noexcept { return lost_; }          // times the samples stopped

private:
    static constexpr uint32_t kBusTimeoutUs = 500'000u, kRetryMs = 1000u;
    static constexpr uint32_t kLookMs = 100u, kQuietLooks = 3u;   // silent for 0.3 to 0.4 s: more than the 0.2 s after which INAV disarms

    static imu::ImuConfig config(uint32_t odr_hz) noexcept { imu::ImuConfig c{}; c.odr_hz = odr_hz; return c; }
    ax::coro::Task<bool> stream_off() {
        co_return imu::Icm42688p::ok(co_await io_.async_transact(ax::Tlp64::make_hw_fusion_control(stream_.auto_channel, false)));
    }
    ax::coro::Task<bool> forward() {
        for (;;) {
            const ax::Tlp64 t = co_await io_.async_await_stream(ax::Channel::Telemetry);
            if (t.wire.type != ASP_TLP_TYPE_DMA_STREAM) {         // not a sample, or the wait was refused: never spins
                (void)co_await ax::hal::get_timer_driver().sleep_ms_async(1);
                continue;
            }
            send_(t);
            ++samples_;
        }
    }
    // Ends when no sample came. It looks at the count, so a sample costs nothing more than before.
    ax::coro::Task<bool> silent() {
        uint32_t seen = samples_;
        for (uint32_t quiet = 0; quiet < kQuietLooks;) {
            (void)co_await ax::hal::get_timer_driver().sleep_ms_async(kLookMs);
            quiet = samples_ == seen ? quiet + 1 : 0;
            seen = samples_;
        }
        co_return true;
    }

    ax::coro::CoroutineIoEngine& io_;
    imu::DrdyStream stream_;
    imu::Icm42688p chip_;
    Send send_;
    BeforeSetUp before_;
    const char* state_{"starting"};
    uint32_t samples_{0}, lost_{0};
};
}  // namespace board
