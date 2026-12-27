// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-34] docs/SPECIFICATION.md
// The E902's part between INAV and the FPGA: motor packets become throttle registers, the FPGA's RC registers become RC packets.
// No flight decisions. It never repeats a motor command: when INAV stops sending, the FPGA stops the motors after 20 ms.
// Motors that were stopped because the FPGA was gone stay stopped until INAV has disarmed: the aircraft may lie on the ground by then.
// Send: bool(const Tlp64&) to the FPGA. ToLinux: void(const Tlp64&). The same code runs in the tests on a PC.
#pragma once
#include "asp_tlp64.hpp"
#include <cstdint>

namespace board {
using abstractx::Tlp64;

inline constexpr uint32_t kDshotEnable = 0x40000204u, kThrottle0 = 0x40000210u, kRcChannel1 = 0x40000304u;   // abstractx-fpga cores/*.json
inline constexpr uint32_t kMotors = 4, kRcChannels = 6, kAllMotors = 0xFu;
inline constexpr uint8_t  kTagRc = 6, kTagMotors = 7, kTagHeld = 9;  // [SPEC-FLIGHT-17]
inline constexpr uint8_t  kTagRead = 0xE0;                           // + number of the register; not used by anyone else on this link
inline constexpr uint32_t kRoundUs = 20'000;                         // one RC packet, and one look at the motor enable register
inline constexpr uint64_t kQuietUs = 60'000;                         // three rounds without an answer: no command passes until one comes
inline constexpr uint64_t kSilentUs = 200'000;                       // as long as INAV flies on without IMU data: after that only a disarm helps
inline constexpr uint32_t kArmedAt = 8;                              // byte of the motor packet: bit 0 set while INAV is armed
inline constexpr uint64_t kOldestSampleNs = 10'000'000;              // a command from an older IMU sample is not passed on

struct BridgeCounters {
    uint32_t commands{0}, passed{0}, replaced{0};    // replaced: a newer one was there already
    uint32_t bad{0}, old{0}, no_room{0}, held{0};    // held: stop sent instead, INAV has to disarm first
    uint32_t rc_sent{0}, rc_bad{0}, no_answer{0};    // rc_bad: the FPGA marks a channel; no_answer: a round without all answers
    uint32_t enabled{0};                             // times the motor outputs had to be switched on: 1, and once for each restart of the FPGA
    uint32_t worst_us{0};                            // IMU sample to motor command, since the last report
};

template <class Send, class ToLinux>
class MotorRcBridge {
public:
    MotorRcBridge(Send send, ToLinux to_linux) noexcept : send_(send), to_linux_(to_linux) {}

    // Everything INAV has sent since the last look. Only the newest motor command counts. get: bool(Tlp64&)
    template <class Get>
    void from_linux(Get&& get, uint64_t now_ns) noexcept {
        Tlp64 t{}, newest{};
        bool found = false;
        while (get(t)) {
            if (t.wire.type != static_cast<uint8_t>(abstractx::TlpType::DmaStream) || t.wire.tag != kTagMotors) { ++count_.bad; continue; }
            ++count_.commands;
            if (found) ++count_.replaced;
            newest = t;
            found = true;
        }
        if (found) command(newest, now_ns);
    }
    bool holds_motors() const noexcept { return held_; }

    // Call it often; it does something every kRoundUs.
    void poll(uint64_t now_us) noexcept {
        if (!started_) answered_us_ = now_us;
        now_us_ = now_us;
        if (now_us - answered_us_ >= kSilentUs) held_ = true;        // the link sends nothing without an answer: they have stopped
        if (started_ && now_us - round_at_ < kRoundUs) return;
        if (started_ && reading_ <= kRcChannels) ++count_.no_answer;
        started_ = true;
        round_at_ = now_us;
        if (held_) to_linux_(stream(kTagHeld));                      // INAV disarms: the hold must not depend on this program's memory
        rc_good_ = true;
        reading_ = 0;
        read();
    }

    // Every packet from the FPGA. One register is read at a time, so that a motor command always finds room in the queue.
    void from_fpga(const Tlp64& t) noexcept {
        if (t.wire.type != static_cast<uint8_t>(abstractx::TlpType::Completion) || reading_ > kRcChannels || t.wire.tag != kTagRead + reading_) return;
        const uint32_t v = t.payload_word(0);
        const bool answered = (t.wire.flags & 1u) == 0;              // 1: nobody has this address
        answered_us_ = now_us_;                                      // when it came, not when it was asked for
        answered_ = true;
        if (reading_ == 0) {
            if (answered && (v & kAllMotors) != kAllMotors && send_(Tlp64::make_mem_write(kDshotEnable, kAllMotors, kTagRead))) ++count_.enabled;
        } else {
            rc_good_ = rc_good_ && answered && (v >> 16) == 0;
            rc_[reading_ - 1] = static_cast<uint16_t>(v);
        }
        if (++reading_ <= kRcChannels) { read(); return; }
        if (!rc_good_) { ++count_.rc_bad; return; }                  // INAV's own failsafe notices that nothing comes
        Tlp64 rc = stream(kTagRc);
        for (uint32_t i = 0; i < kRcChannels; ++i) {
            rc.wire.payload[2 * i] = static_cast<uint8_t>(rc_[i]);
            rc.wire.payload[2 * i + 1] = static_cast<uint8_t>(rc_[i] >> 8);
        }
        to_linux_(rc);
        ++count_.rc_sent;
    }

    const BridgeCounters& counters() const noexcept { return count_; }
    void reported() noexcept { count_.worst_us = 0; }

private:
    void command(const Tlp64& t, uint64_t now_ns) noexcept {
        uint32_t throttle[kMotors];
        uint32_t any = 0;
        for (uint32_t i = 0; i < kMotors; ++i) {
            throttle[i] = static_cast<uint32_t>(t.wire.payload[2 * i] | t.wire.payload[2 * i + 1] << 8);
            if (throttle[i] != 0 && (throttle[i] < 48 || throttle[i] > 2047)) { ++count_.bad; return; }   // 1 to 47 are ESC commands
            any |= throttle[i];
        }
        const uint64_t sample = t.wire.timestamp_ns;
        if (any != 0) {                                              // a stop is always passed on
            if (sample == 0 || sample > now_ns || now_ns - sample > kOldestSampleNs) { ++count_.old; return; }
            const auto us = static_cast<uint32_t>(now_ns - sample) / 1000u;
            if (us > count_.worst_us) count_.worst_us = us;
        }
        if ((t.wire.payload[kArmedAt] & 1u) == 0) held_ = false;     // INAV has disarmed. Zeros alone do not say so (feature MOTOR_STOP)
        // Without an answer nobody knows how long the FPGA was gone: nothing runs until one comes, and poll() has judged the gap.
        if (any != 0 && (held_ || !answered_ || now_us_ - answered_us_ > kQuietUs)) {   // now_us_: the last look, 50 us ago
            ++count_.held;
            for (uint32_t& t0 : throttle) t0 = 0;
        }
        if (send_(Tlp64::make_mem_write_burst(kThrottle0, throttle, kMotors, kTagRead))) ++count_.passed; else ++count_.no_room;
    }
    Tlp64 stream(uint8_t tag) const noexcept {
        Tlp64 t{};
        t.wire.type = static_cast<uint8_t>(abstractx::TlpType::DmaStream);
        t.wire.channel = static_cast<uint8_t>(abstractx::Channel::Telemetry);
        t.wire.tag = tag;
        t.wire.timestamp_ns = round_at_ * 1000u;
        return t;
    }
    void read() noexcept {
        const uint32_t address = reading_ == 0 ? kDshotEnable : kRcChannel1 + 4 * (reading_ - 1);
        (void)send_(Tlp64::make_mem_read(address, static_cast<uint8_t>(kTagRead + reading_)));   // not sent: the next round starts again
    }

    Send send_;
    ToLinux to_linux_;
    BridgeCounters count_{};
    uint64_t round_at_{0}, answered_us_{0}, now_us_{0};              // answered: when the FPGA last answered
    uint32_t reading_{kRcChannels + 1};                              // 0: enable register, 1 to 6: RC channel, then: done
    uint16_t rc_[kRcChannels]{};
    bool started_{false}, rc_good_{false};
    bool answered_{false};                                           // the FPGA has answered since this program started
    bool held_{false};                                               // motors stay stopped until INAV has sent a stop
};
}  // namespace board
