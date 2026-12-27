// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-34] docs/SPECIFICATION.md
// The E902's bridge alone, with an FPGA that answers or not: when do motor commands pass after a gap? The wires are in test/board/bridge_fpga.cpp.
#include "../../board/cubie_e902/motor_rc_bridge.hpp"
#include <catch_amalgamated.hpp>
#include <vector>

namespace {
using abstractx::Tlp64;
struct Bench {
    static inline Bench* self = nullptr;
    uint64_t now = 1'000'000, off_from = 0, off_to = 0;       // us; no answer and nothing arrives in between, as with the real link
    bool armed = true;
    bool deaf = false;                                        // the FPGA takes writes and gives no answer
    int said_held = 0;
    int throttle = 500;
    std::vector<Tlp64> answers;
    uint64_t ran_first = 0, ran_last = 0;                     // a command above 0 arrived at the FPGA, after off_to
    board::MotorRcBridge<bool (*)(const Tlp64&), void (*)(const Tlp64&)> bridge{&to_fpga, &to_linux};

    Bench() { self = this; }
    static void to_linux(const Tlp64& t) { if (t.wire.tag == board::kTagHeld) ++self->said_held; }
    static bool to_fpga(const Tlp64& t) {
        Bench& b = *self;
        if (b.now >= b.off_from && b.now < b.off_to) return true;
        if (t.wire.type == static_cast<uint8_t>(abstractx::TlpType::MemRead)) {
            if (b.deaf) return true;
            Tlp64 c{};
            c.wire.type = static_cast<uint8_t>(abstractx::TlpType::Completion);
            c.wire.tag = t.wire.tag;
            c.set_payload_word(0, t.wire.target_address == board::kDshotEnable ? 0xFu : 1500u);
            b.answers.push_back(c);
        } else if (t.wire.target_address == board::kThrottle0 && t.payload_word(0) != 0 && b.now >= b.off_to) {
            if (b.ran_first == 0) b.ran_first = b.now;
            b.ran_last = b.now;
        }
        return true;
    }
    void run(uint64_t us) {                                   // the E902 looks every 50 us, INAV sends every 500 us
        for (const uint64_t end = now + us; now < end; now += 50) {
            const auto got = std::move(answers);
            answers.clear();
            for (const auto& a : got) bridge.from_fpga(a);
            bool one = now % 500 == 0;
            bridge.from_linux([&](Tlp64& t) {
                if (!one) return false;
                one = false;
                t = Tlp64{};
                t.wire.type = static_cast<uint8_t>(abstractx::TlpType::DmaStream);
                t.wire.tag = board::kTagMotors;
                t.wire.timestamp_ns = (now - 300) * 1000;
                for (int i = 0; i < 4; ++i) { t.wire.payload[2 * i] = static_cast<uint8_t>(throttle); t.wire.payload[2 * i + 1] = static_cast<uint8_t>(throttle >> 8); }
                t.wire.payload[board::kArmedAt] = armed;
                return true;
            }, now * 1000);
            bridge.poll(now);
        }
    }
    void gap(uint64_t ms) { run(19'900); off_from = now; off_to = now + ms * 1000; ran_first = ran_last = 0; run(ms * 1000 + 400'000); }
};
}  // namespace

TEST_CASE("the FPGA does not answer for a while: the motors either go on, or stay stopped") {
    for (const uint64_t ms : {10u, 30u, 59u, 80u, 150u, 161u, 170u, 181u, 190u, 199u, 201u, 220u, 300u, 3000u}) {
        DYNAMIC_SECTION(ms << " ms") {
            Bench b;
            b.gap(ms);
            INFO("ran again " << (b.ran_first ? (b.ran_first - b.off_to) / 1000.0 : -1) << " ms after it was back, until " << (b.ran_last - b.off_to) / 1000.0 << " ms");
            if (b.bridge.holds_motors()) {
                CHECK(ms >= 160);                             // seen once per round of 20 ms, counted from the last answer
                CHECK(b.said_held > 0);                       // INAV is told, and disarms
                CHECK(b.ran_first == 0);                      // never a short run before the stop
                CHECK(b.bridge.counters().held > 0);
            } else {
                CHECK(ms <= 200);
                CHECK(b.ran_first != 0);
                CHECK(b.ran_first - b.off_to <= 21'000);      // with the next round's answer
                CHECK(b.now - b.ran_last <= 500);             // and they are still running at the end
            }
        }
    }
}
TEST_CASE("held motors are released by a disarm only") {
    Bench b;
    b.gap(300);
    REQUIRE(b.bridge.holds_motors());
    b.throttle = 0; b.run(50'000);                            // feature MOTOR_STOP: zeros while armed
    CHECK(b.bridge.holds_motors());
    b.throttle = 500; b.run(50'000);
    CHECK(b.ran_first == 0);
    b.armed = false; b.throttle = 0; b.run(2'000);
    CHECK(!b.bridge.holds_motors());
    b.armed = true; b.throttle = 500; b.run(5'000);
    CHECK(b.ran_first != 0);
}
TEST_CASE("an FPGA that never answers after the E902's start: nothing passes") {
    Bench b;
    b.off_from = b.now; b.off_to = b.now + 500'000;
    b.run(500'000);
    CHECK(b.bridge.holds_motors());
    b.run(100'000);
    CHECK(b.ran_first == 0);
}
TEST_CASE("an FPGA that takes commands and never answers after the E902's start: no command above stop reaches it") {
    Bench b;
    b.deaf = true;
    b.run(300'000);
    CHECK(b.ran_first == 0);
    CHECK(b.bridge.holds_motors());
    CHECK(b.said_held >= 4);                                  // every 20 ms from 200 ms on
    b.deaf = false;
    b.run(100'000);
    CHECK(b.ran_first == 0);                                  // INAV has not disarmed
}
