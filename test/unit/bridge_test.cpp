// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-34] [SPEC-IR-39] docs/SPECIFICATION.md
// The E902's bridge alone, with an FPGA that answers or not: when do motor commands pass after a gap? The wires are in test/board/bridge_fpga.cpp.
#include "../../board/cubie_e902/motor_rc_bridge.hpp"
#include "link_counts.hpp"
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
    static void to_linux(const Tlp64& t) { if (pkt::is(t, pkt::kHeld)) ++self->said_held; }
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
                const uint16_t all[pkt::kMotorCount] = {uint16_t(throttle), uint16_t(throttle), uint16_t(throttle), uint16_t(throttle)};
                t = pkt::make_motors(all, armed, (now - 300) * 1000);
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

// ---- both ends of the links ([SPEC-IR-39]) ----
namespace {
std::vector<Tlp64> g_pages;
bool fpga_takes(const Tlp64&) { return true; }
void keep(const Tlp64& t) { g_pages.push_back(t); }
using Bridge = board::MotorRcBridge<bool (*)(const Tlp64&), void (*)(const Tlp64&)>;
void commands(Bridge& b, std::vector<uint32_t> numbers) {
    size_t i = 0;
    const uint16_t stop[pkt::kMotorCount]{};
    b.from_linux([&](Tlp64& t) { if (i == numbers.size()) return false; t = pkt::make_motors(stop, false, 0, numbers[i++]); return true; }, 1'000'000);
}
Tlp64 page_of(std::initializer_list<uint32_t> sent) {
    pkt::ByKind k{};
    size_t i = 0;
    for (const uint32_t n : sent) k.n[i++] = n;
    return pkt::make_counts(k, 0);
}
void arrive(links::Compare& c, pkt::Tag tag, int n) { for (int i = 0; i < n; ++i) c.arrived(pkt::make(tag)); }
}  // namespace

TEST_CASE("INAV numbers its motor commands: the E902 counts the numbers that never came") {
    Bridge b{&fpga_takes, &keep};
    commands(b, {7, 8});                                      // what was lost before the first one, nobody knows
    CHECK(b.counters().missing == 0);
    commands(b, {9, 11, 12});                                 // 10 never came
    commands(b, {16});                                        // 13 to 15 neither, between two looks
    CHECK(b.counters().missing == 4);
    CHECK(b.counters().commands == 6);
    CHECK(b.counters().last_number == 16);
    commands(b, {1, 2});                                      // INAV started again: no thousands of missing commands
    CHECK(b.counters().missing == 4);
    CHECK(b.counters().renumbered == 1);
    commands(b, {0, 0});                                      // an INAV that does not number them
    CHECK(b.counters().missing == 4);
    CHECK(b.counters().last_number == 2);
    b.from_linux([n = 0](Tlp64& t) mutable { t = pkt::make(pkt::kRc); return n++ == 0; }, 1'000'000);
    CHECK(b.counters().not_motors == 1);

    g_pages.clear();
    pkt::ByKind sent{};
    sent.n[pkt::kKindImu] = 4000; sent.n[pkt::kKindRc] = 50;
    b.send_counts(sent, pkt::Fpga{30, 1, 0, 2, 3, 20, 4, 5, 0}, 123);   // sent, not sent, -, SPI errors, refused, received, wrong checksum, no status, -
    REQUIRE(g_pages.size() == 3);
    pkt::ByKind k{}; pkt::FromLinux m{}; pkt::Fpga f{};
    REQUIRE(pkt::get_counts(g_pages[0], k));
    REQUIRE(pkt::get_counts(g_pages[1], m));
    REQUIRE(pkt::get_counts(g_pages[2], f));
    CHECK_FALSE(pkt::get_counts(g_pages[0], m));              // a page is never read as another one
    CHECK(k.n[pkt::kKindImu] == 4000); CHECK(k.n[pkt::kKindRc] == 50); CHECK(k.n[pkt::kKindGps] == 0);
    CHECK(m.taken == 10); CHECK(m.last_number == 2); CHECK(m.missing == 4); CHECK(m.renumbered == 1); CHECK(m.not_motors == 1); CHECK(m.refused == 0);
    CHECK(f.sent == 30); CHECK(f.not_sent == 1); CHECK(f.bus_errors == 2); CHECK(f.fpga_errors == 3); CHECK(f.received == 20); CHECK(f.bad_crc == 4); CHECK(f.no_status == 5);
    CHECK(g_pages[0].wire.timestamp_ns == 123);
}
TEST_CASE("the E902's count against INAV's own: lost, one too many, and an E902 that started again") {
    links::Compare c;
    arrive(c, pkt::kImu, 10); arrive(c, pkt::kGps, 2);
    REQUIRE(c.page(page_of({10, 2}), 0));                     // the first page: from here on both count
    CHECK(c.report().pages == 1);
    CHECK(c.report().sent.n[pkt::kKindImu] == 0);
    arrive(c, pkt::kImu, 5);
    REQUIRE(c.page(page_of({17, 2}), 0));                     // 7 sent, 5 arrived
    CHECK(c.report().lost.n[pkt::kKindImu] == 2);
    CHECK(c.report().sent.n[pkt::kKindImu] == 7);
    CHECK(c.report().arrived.n[pkt::kKindImu] == 5);
    CHECK(c.report().lost.n[pkt::kKindGps] == 0);
    arrive(c, pkt::kGps, 3);
    REQUIRE(c.page(page_of({17, 4}), 0));                     // 2 sent, 3 arrived
    CHECK(c.report().extra == 1);
    CHECK(c.report().lost.n[pkt::kKindGps] == 0);
    arrive(c, pkt::kImu, 3);
    REQUIRE(c.page(page_of({3, 0}), 0));                      // its counts began again: nothing is known about this second
    CHECK(c.report().e902_restarts == 1);
    CHECK(c.report().lost.n[pkt::kKindImu] == 2);
    arrive(c, pkt::kImu, 4);
    REQUIRE(c.page(page_of({8, 0}), 0));                      // 5 sent, 4 arrived
    CHECK(c.report().lost.n[pkt::kKindImu] == 3);
    CHECK(c.report().pages == 5);

    // The E902 ran before this program: what it counted then is not this flight's
    pkt::FromLinux motors{};
    motors.taken = 90; motors.last_number = 99; motors.missing = 9; motors.renumbered = 1; motors.worst_us = 300;
    REQUIRE(c.page(pkt::make_counts(motors, 0), 100));
    CHECK(c.report().e902.missing == 0);
    CHECK(c.report().e902.renumbered == 0);
    CHECK(c.report().e902.last_number == 99);
    CHECK(c.report().e902.worst_us == 300);
    CHECK(c.report().motors_given == 100);
    motors.taken = 100; motors.last_number = 111; motors.missing = 11; motors.worst_us = 120;
    REQUIRE(c.page(pkt::make_counts(motors, 0), 112));
    CHECK(c.report().e902.taken == 10);
    CHECK(c.report().e902.missing == 2);
    CHECK(c.report().e902.worst_us == 120);                   // of the newest second, not added up
    motors = {}; motors.taken = 3; motors.last_number = 115;
    REQUIRE(c.page(pkt::make_counts(motors, 0), 115));        // the E902 started again: its counts began at 0
    CHECK(c.report().e902.missing == 2);
    CHECK(c.report().e902.taken == 10);
    motors.taken = 8; motors.missing = 1; motors.last_number = 121;
    REQUIRE(c.page(pkt::make_counts(motors, 0), 121));
    CHECK(c.report().e902.missing == 3);
    CHECK(c.report().e902.taken == 15);
    motors.taken = 9; motors.last_number = 1; motors.renumbered = 1;
    REQUIRE(c.page(pkt::make_counts(motors, 0), 1));          // INAV's numbers began again: that is no restart of the E902
    CHECK(c.report().e902.taken == 16);
    CHECK(c.report().e902.renumbered == 1);
    CHECK(c.report().e902.last_number == 1);
    pkt::Fpga fpga{};
    fpga.sent = 1000; fpga.fpga_errors = 6;
    REQUIRE(c.page(pkt::make_counts(fpga, 0), 0));
    CHECK(c.report().fpga.fpga_errors == 0);
    fpga.sent = 1500; fpga.fpga_errors = 8; fpga.bad_crc = 1;
    REQUIRE(c.page(pkt::make_counts(fpga, 0), 0));
    CHECK(c.report().fpga.fpga_errors == 2);
    CHECK(c.report().fpga.bad_crc == 1);
    CHECK(c.report().fpga.sent == 500);
    Tlp64 unknown = pkt::make(pkt::kCounts);
    CHECK_FALSE(c.page(unknown, 0));                          // a page nobody knows changes nothing
    CHECK(c.report().pages == 5);
}
