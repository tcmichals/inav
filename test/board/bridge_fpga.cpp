// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-34] [SPEC-IR-39] docs/SPECIFICATION.md
// INAV's motor packets to the motor pins and RC pulses to RC packets: the E902's bridge and AbstractX's real SPI and link code against the real
// FPGA design (Verilator), wire by wire. The motor pins are read as an ESC reads them. The model of the SPI controller is AbstractX's own.
#define main abstractx_cosim_main
#include "test_e902_fpga_cosim.cpp"
#undef main
#include "../../board/cubie_e902/motor_rc_bridge.hpp"
#include "abstractx/shm_tlp_ring.hpp"
#include <cmath>
#include <string>

namespace {
constexpr double kClocksPerUs = 81.0;                 // CLK_FREQ_HZ of the design. The model's clock is another one: FPGA times are counted in clocks.
uint64_t g_clocks = 0;
double fpga_ms() { return g_clocks / kClocksPerUs / 1000; }
void (*g_real_clock)(void*) = nullptr;
int g_pins = 0, g_pwm = 0;
uint32_t g_width[6] = {1500, 1500, 1000, 1500, 1000, 1000};   // us; 0: this wire is dead
struct Esc { bool high = false; uint64_t edge = 0; uint32_t bits = 0; int n = 0; int value = -1; double at = 0; uint32_t frames = 0, broken = 0; } g_esc[4];

// Faults on the wires ([SPEC-IR-39]): in the next packets one byte arrives with its IO0 bits turned over.
int g_damage_to_fpga = 0, g_damage_from_fpga = 0;
bool g_turning_to = false, g_turning_from = false;
uint32_t (*g_real_get)(void*, int) = nullptr;
bool in_packet(bool to_fpga) { return g_spi.running && g_spi.dual() && g_spi.bytes >= 60 && g_spi.sending() == to_fpga && g_spi.at == 20; }
uint32_t watch_get(void* h, int signal) {
    const uint32_t v = g_real_get(h, signal);
    if (signal != g_fpga.o0 || g_damage_from_fpga == 0 || !in_packet(false)) return v;
    g_turning_from = true;
    return v ^ 1u;
}

void watch_clock(void* h) {
    if (g_damage_to_fpga > 0 && in_packet(true)) { g_fpga.set(h, g_fpga.io0, ~g_spi.out & 1u); g_turning_to = true; }   // after wires(), before the FPGA's clock
    else if (g_turning_to) { g_turning_to = false; --g_damage_to_fpga; }
    if (g_turning_from && !in_packet(false)) { g_turning_from = false; --g_damage_from_fpga; }
    const auto us = static_cast<uint32_t>(g_clocks / kClocksPerUs) % 5'000;
    uint32_t rc = 0;
    for (uint32_t i = 0; i < 6; ++i) rc |= (us < g_width[i] ? 1u : 0u) << i;
    g_fpga.set(h, g_pwm, rc);
    g_real_clock(h);
    ++g_clocks;
    const uint32_t pins = g_fpga.get(h, g_pins);
    for (int m = 0; m < 4; ++m) {
        Esc& e = g_esc[m];
        const bool high = (pins >> m & 1) != 0;
        if (high != e.high) {
            if (e.high) { e.bits = e.bits << 1 | (g_clocks - e.edge > 0.94 * kClocksPerUs ? 1u : 0u); ++e.n; }
            e.high = high;
            e.edge = g_clocks;
        } else if (!high && e.n != 0 && g_clocks - e.edge > 4 * kClocksPerUs) {
            const uint32_t v = e.bits >> 4, crc = (v ^ v >> 4 ^ v >> 8) & 0xF;
            if (e.n == 16 && crc == (e.bits & 0xF)) { e.value = static_cast<int>(v >> 1); ++e.frames; e.at = fpga_ms(); } else ++e.broken;
            e.bits = 0;
            e.n = 0;
        }
    }
}

int g_bad = 0;
void check(bool ok, const char* what, double value) { std::printf("  %s %-74s %9.2f\n", ok ? "ok  " : "FAIL", what, value); std::fflush(stdout); g_bad += !ok; }

std::vector<Tlp64> g_rc;
hal::FpgaLink* g_board_link = nullptr;
bool to_fpga(const Tlp64& t) { return g_board_link->send(t); }
void to_linux(const Tlp64& t) { g_rc.push_back(t); }
board::MotorRcBridge g_bridge{&to_fpga, &to_linux};
void bridge_tlp(const Tlp64& t) { g_bridge.from_fpga(t); }
hal::FpgaLink g_own_link{hal::FpgaLink::OnTlp::create<&bridge_tlp>()};

abstractx::shm::Window g_window{};
abstractx::shm::Writer<32> g_inav{g_window.to_remote};
abstractx::shm::Reader<32> g_from_inav{g_window.to_remote};
uint64_t now_us() { return g_ps / 1'000'000; }
void inav_sends(std::initializer_list<int> motors, uint64_t sample_us) {
    uint16_t dshot[pkt::kMotorCount]{};
    size_t i = 0;
    for (const int m : motors) dshot[i++] = static_cast<uint16_t>(m);
    g_inav.put(pkt::make_motors(dshot, dshot[0] != 0, sample_us * 1000));   // armed while it sends a throttle
}
// The E902 for some time: it looks every 50 us for motor packets. INAV sends every 500 us, 100 us after the sample.
struct Motors { int m[4]; };
void run(double ms, const Motors* send = nullptr) {
    static uint64_t look = 0, next = 0;
    const uint64_t end = g_ps + static_cast<uint64_t>(ms * 1e9);
    if (next < now_us()) next = now_us();
    while (g_ps < end) {
        turn(2'000'000);
        if (send != nullptr && now_us() >= next) { inav_sends({send->m[0], send->m[1], send->m[2], send->m[3]}, now_us() - 100); next += 500; }
        if (now_us() >= look) {
            look = now_us() + 50;
            g_bridge.from_linux([](Tlp64& t) { return g_from_inav.get(t); }, now_us() * 1000);
            g_bridge.poll(now_us());
        }
    }
}
bool pins_say(const Motors& want) { bool same = true; for (int i = 0; i < 4; ++i) same = same && g_esc[i].value == want.m[i]; return same; }
double wait_for(const Motors& want, double ms, const Motors* send = nullptr) {      // FPGA time until every ESC has read it; -1: never
    const double from = fpga_ms();
    while (fpga_ms() - from < ms) { if (pins_say(want)) return fpga_ms() - from; run(0.05, send); }
    return -1;
}
uint16_t rc_us(int i) { const auto* p = g_rc.back().wire.payload; return static_cast<uint16_t>(p[2 * i] | p[2 * i + 1] << 8); }
}  // namespace

int main(int argc, char** argv) {
    const char* lib = std::getenv("AXF_LIB");
    if (lib == nullptr || *lib == '\0') { std::puts("no FPGA simulation (AXF_LIB)"); return 4; }
    g_fpga.load(lib);
    g_pins = g_fpga.find("o_motor_pins");
    g_pwm = g_fpga.find("i_pwm_pins");
    g_real_clock = g_fpga.clock;
    g_fpga.clock = watch_clock;
    g_real_get = g_fpga.get;
    g_fpga.get = watch_get;
    g_board_link = g_active = &g_own_link;
    if (!g_own_link.init()) return 1;
    auto task = g_own_link.run();
    task.resume();
    const auto& c = g_bridge.counters();
    const Motors stopped{{0, 0, 0, 0}}, flying{{48, 700, 1300, 2047}}, other{{900, 901, 902, 903}};
    const std::string part = argc > 1 ? argv[1] : "";
    double t = 0;

    std::puts("start, INAV not there yet");
    run(6);
    check(c.enabled == 1, "the motor outputs are switched on, times", c.enabled);
    check(pins_say(stopped) && g_esc[0].frames > 2, "all four ESCs read stop, frames", g_esc[0].frames);

    if (part == "motors") {
    std::puts("motors");
    check(wait_for(flying, 5, &flying) >= 0, "each ESC reads its own command, after FPGA ms", fpga_ms());
    run(30, &flying);
    check(pins_say(flying), "and keeps it while INAV sends", g_esc[3].value);
    t = wait_for(stopped, 40);
    check(t > 15 && t <= 21.1, "INAV stops sending: all ESCs read stop after FPGA ms", t);
    const uint32_t passed = c.passed;
    run(60);
    check(pins_say(stopped) && c.passed == passed, "60 ms later: still stopped, the E902 repeats nothing", g_esc[0].value);
    check(wait_for(other, 5, &other) >= 0, "INAV sends again: running again", g_esc[0].value);

    std::puts("commands that must not reach the motors");
    run(2, &other);
    inav_sends({1000, 1000, 1000, 1000}, now_us() - 12'000); run(2);
    check(c.old == 1 && pins_say(other), "from an IMU sample 12 ms old: refused", c.old);
    inav_sends({1000, 1000, 1000, 1000}, now_us() + 5'000); run(2);
    check(c.old == 2 && pins_say(other), "from the future: refused", c.old);
    inav_sends({1000, 20, 1000, 1000}, now_us() - 100); run(2);
    inav_sends({1000, 1000, 1000, 2048}, now_us() - 100); run(2);
    check(c.bad == 2 && pins_say(other), "an ESC command (20) and 2048: refused, for all motors", c.bad);
    inav_sends({0, 0, 0, 0}, 0);
    t = wait_for(stopped, 3);
    check(t >= 0 && t < 2.2, "a stop is passed on whatever its age, after FPGA ms", t);
    for (int i = 0; i < 20; ++i) inav_sends({1000 + i, 1000, 1000, 1000}, now_us() - 100);
    check(wait_for({{1019, 1000, 1000, 1000}}, 4) >= 0 && c.replaced == 19, "20 at once: only the newest counts, replaced", c.replaced);

    } else if (part == "rc") {
    std::puts("RC");
    const uint32_t widths[6] = {1100, 1200, 1300, 1400, 1900, 2000};
    for (int i = 0; i < 6; ++i) g_width[i] = widths[i];
    run(75, &flying);
    double off = 0;
    for (int i = 0; i < 6; ++i) off = std::max(off, std::fabs(double(rc_us(i)) - widths[i]));
    check(off <= 1, "each channel arrives as its own, largest difference, us", off);
    const size_t before = g_rc.size();
    run(100, &flying);
    check(g_rc.size() - before >= 4 && c.no_answer == 0, "RC packets in 100 ms, while the motors run", double(g_rc.size() - before));
    check(c.no_room == 0 && pins_say(flying), "no motor command found the queue full", c.no_room);
    g_width[2] = 0;                                                         // the throttle wire breaks
    run(75, &flying);
    const size_t broken = g_rc.size();
    run(50, &flying);
    check(g_rc.size() == broken && c.rc_bad > 0, "one wire breaks: no RC packets any more", double(g_rc.size() - broken));
    check(pins_say(flying), "the motors are not concerned", g_esc[0].value);
    g_width[2] = 1300;
    run(75, &flying);
    check(g_rc.size() > broken && rc_us(2) >= 1299 && rc_us(2) <= 1301, "repaired: RC packets again", rc_us(2));

    } else if (part == "faults") {
    run(10, &flying);
    std::puts("the FPGA restarts in flight");
    g_fpga.reset();
    for (auto& e : g_esc) e = Esc{};
    t = wait_for(flying, 60, &flying);
    check(t >= 0 && t < 25 && c.enabled == 2, "switched on again, all ESCs read INAV's commands after FPGA ms", t);

    std::puts("the FPGA does not answer for 50 ms");
    g_unplugged = true;
    const size_t rc_before = g_rc.size();
    run(50, &flying);
    check(g_rc.size() - rc_before <= 1 && c.no_answer > 0, "no RC packets", double(g_rc.size() - rc_before));
    g_unplugged = false;
    t = wait_for(flying, 60, &flying);
    run(75, &flying);
    check(t >= 0 && pins_say(flying) && g_rc.size() > rc_before + 2, "back: motors and RC work again", t);

    std::puts("no answers for 250 ms");
    check(!g_bridge.holds_motors(), "until now nothing is held back", c.held);
    g_unplugged = true;
    run(250, &flying);
    check(pins_say(stopped), "the motors have stopped", g_esc[1].value);
    g_unplugged = false;
    int highest = 0;
    for (int i = 0; i < 160; ++i) { run(0.25, &flying); for (const auto& e : g_esc) highest = std::max(highest, e.value); }
    check(highest == 0 && g_bridge.holds_motors() && c.held > 0, "back for 40 ms: INAV sends, the motors never start, highest", highest);
    run(2, &stopped);
    t = wait_for(flying, 10, &flying);
    check(t >= 0 && !g_bridge.holds_motors(), "INAV has disarmed and armed: they run again after FPGA ms", t);

    } else if (part == "counts") {
    std::puts("what the link counts, with AbstractX's link code and the FPGA design");
    const auto& l = g_own_link.counters();
    const auto errors = [&] { return l.bad_crc + l.fpga_errors + l.bus_errors + l.not_sent + l.bad_status + c.no_answer + c.no_room; };
    run(100, &flying);
    check(errors() == 0 && l.sent > 200 && l.received > 20, "100 ms of flying: nothing but sent and received, packets sent", l.sent);
    g_damage_to_fpga = 3;
    run(40, &flying);
    check(g_damage_to_fpga == 0 && l.fpga_errors == 3, "three packets to the FPGA damaged on the wire: it refused each, and the E902 counted", l.fpga_errors);
    check(l.bad_crc == 0 && pins_say(flying), "  nothing else counted, the motors run on", l.bad_crc);
    const uint32_t rounds = c.no_answer;
    g_damage_from_fpga = 2;
    run(80, &flying);
    check(g_damage_from_fpga == 0 && l.bad_crc == 2, "two packets from the FPGA damaged: two wrong checksums at the E902", l.bad_crc);
    check(c.no_answer - rounds == 2 && l.fpga_errors == 3, "  and two rounds of questions without their answer", c.no_answer - rounds);
    g_unplugged = true;
    run(50, &flying);
    g_unplugged = false;
    check(l.not_sent > 0 && l.bad_status > 0, "the FPGA does not answer for 50 ms: packets that were not sent", l.not_sent);
    run(60, &flying);
    g_rc.clear();
    g_bridge.send_counts(pkt::ByKind{}, board::fpga_counts(l), now_us() * 1000);
    pkt::Fpga page{};
    const bool read = g_rc.size() == 3 && pkt::get_counts(g_rc[2], page);
    check(read && page.sent == l.sent && page.fpga_errors == 3 && page.bad_crc == 2 && page.not_sent == l.not_sent
          && page.no_status == l.bad_status && page.no_answer == c.no_answer && page.received == l.received, "the page for INAV says the same, sent", page.sent);
    std::printf("  link: sent %u, not sent %u, received %u, wrong checksum %u, refused by the FPGA %u, no status %u, SPI errors %u, rounds without answer %u\n",
                l.sent, l.not_sent, l.received, l.bad_crc, l.fpga_errors, l.bad_status, l.bus_errors, c.no_answer);

    } else check(false, "motors, rc, faults or counts", 0);
    uint32_t broken_frames = 0;
    for (const auto& e : g_esc) broken_frames += e.broken;
    check(broken_frames == 0, "broken DShot frames on the pins since the restart", broken_frames);
    check(g_clashes == 0, "both ends drove one wire, times", double(g_clashes));
    std::printf("  worst IMU sample to motor command at the E902: %u us\n%s\n", c.worst_us, g_bad ? "FAILED" : "passed");
    std::fflush(stdout);
    std::_Exit(g_bad != 0);
}
