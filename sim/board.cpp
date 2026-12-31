// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-34] [SPEC-IR-35] [SPEC-IR-39] docs/SPECIFICATION.md
#include "board.hpp"
#include "world.hpp"
#include "../board/cubie_e902/motor_rc_bridge.hpp"
#include <cstdlib>
#include <optional>
#include <sys/eventfd.h>

namespace sim::board {
namespace {
using pkt::Tlp64;
abstractx::shm::Window g_window{};
// The FPGA's registers. Its wires, and DShot itself, are in test/board/bridge_fpga.cpp.
struct Fpga {
    uint32_t enable = 0;
    uint16_t throttle[4]{};
    uint64_t written_us = 0, off_until = 0;
    bool timed_out(uint64_t now) const { return written_us == 0 || now - written_us > 20'000; }
} g_fpga;
uint64_t g_now = 0;
Tlp64 g_answer[16];
int g_answers = 0;
pkt::Fpga g_link{};                                                // what the E902's link to the FPGA counts; here a model of it
struct Faults { int lose[pkt::kKinds], damage[pkt::kKinds], lose_motors, damage_motors, to_fpga, from_fpga; } g_fault{};
bool due(int& n) { return n > 0 && n-- > 0; }
template <size_t N> void change_newest(abstractx::shm::Ring<N>& ring) {   // one bit of the packet written last
    namespace d = abstractx::shm::detail;
    uint32_t& word = ring.slots[d::load(ring.head) % N].data[5];
    d::store(word, d::load(word) ^ 0x100u);
}

bool to_fpga(const Tlp64& t) {
    if (g_now < g_fpga.off_until) { ++g_link.not_sent; return true; }   // as the real link: nothing is sent without an answer
    ++g_link.sent;
    const uint32_t a = t.wire.target_address;
    if (t.wire.type == static_cast<uint8_t>(abstractx::TlpType::MemRead)) {
        Tlp64 c{};
        c.wire.type = static_cast<uint8_t>(abstractx::TlpType::Completion);
        c.wire.tag = t.wire.tag;
        uint32_t v = a == ::board::kDshotEnable ? g_fpga.enable : 0xC0000000u;
        if (a >= ::board::kRcChannel1 && g_world.rc_on) v = g_world.rc[(a - ::board::kRcChannel1) / 4];
        pkt::put<uint32_t>(c, 0, v);
        if (due(g_fault.from_fpga)) { ++g_link.bad_crc; return true; }
        ++g_link.received;
        if (g_answers < 16) g_answer[g_answers++] = c;
    } else if (a == ::board::kDshotEnable) {
        g_fpga.enable = t.payload_word(0);
    } else if (a == ::board::kThrottle0) {
        if (due(g_fault.to_fpga)) { ++g_link.fpga_errors; return true; }
        for (size_t i = 0; i < 4; ++i) g_fpga.throttle[i] = static_cast<uint16_t>(t.payload_word(i));
        g_fpga.written_us = g_now;
    }
    return true;
}

struct E902 {
    abstractx::shm::Writer<64> out{g_window.to_host};
    abstractx::shm::Reader<32> in{g_window.to_remote};
    uint64_t start_us;                                             // its clock begins at 0
    uint64_t page_at = 1'000'000;                                  // the next pages of counts, its own time
    uint32_t seen = 0;                                             // the newest packet from Linux at the last look
    pkt::ByKind sent{};
    void to_memory(const Tlp64& t) {                               // counted by the E902, then the way to Linux
        sent.count(t);
        const int k = pkt::kind_of(t);
        if (k >= 0 && due(g_fault.lose[k])) return;
        out.put(t);
        if (k >= 0 && due(g_fault.damage[k])) change_newest(g_window.to_host);
    }
    void send(Tlp64 t) { if (t.wire.timestamp_ns != 0) t.wire.timestamp_ns -= start_us * 1000; to_memory(t); }
    static void to_linux(const Tlp64& t);
    ::board::MotorRcBridge<bool (*)(const Tlp64&), void (*)(const Tlp64&)> bridge{&to_fpga, &to_linux};
    explicit E902(uint64_t now) : start_us(now) {
        namespace d = abstractx::shm::detail;                      // as hal::FlightShm::init()
        d::store(g_window.generation, static_cast<uint32_t>(now) | 1u);
        d::store(g_window.magic, abstractx::shm::Window::kMagic);
    }
};
std::optional<E902> g_e902;
uint64_t g_e902_off_until = 0;
uint32_t g_enabled = 0, g_old = 0, g_worst = 0;
void E902::to_linux(const Tlp64& t) { g_e902->to_memory(t); }      // the bridge stamps with the E902's own clock
}  // namespace

bool on() { static const bool is = std::getenv("INAV_SIM_BOARD") != nullptr; return is; }
bool start() { return board_link::start(eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC), g_window, 100); }
void from_sensor(pkt::Tlp64 t) { if (g_e902) g_e902->send(t); }
void turn(uint64_t now) {
    g_now = now;
    if (!g_e902 && now >= g_e902_off_until) g_e902.emplace(now);
    if (g_e902) {
        auto& b = g_e902->bridge;
        const auto before = b.counters();
        const uint64_t own_us = now - g_e902->start_us;
        for (int i = 0; i < g_answers; ++i) { const Tlp64 t = g_answer[i]; b.from_fpga(t); }   // an answer may ask for the next one
        g_answers = 0;
        const uint32_t newest = abstractx::shm::detail::load(g_window.to_remote.head);
        if (newest != g_e902->seen && due(g_fault.damage_motors)) change_newest(g_window.to_remote);
        g_e902->seen = newest;
        b.from_linux([](Tlp64& t) {                                // as hal::FlightShm::receive()
            while (g_e902->in.get(t)) if (!pkt::is(t, pkt::kMotors) || !due(g_fault.lose_motors)) return true;
            g_e902->in.rejoin();
            return false;
        }, own_us * 1000);
        b.poll(own_us);
        for (int i = 0; i < g_answers; ++i) { const Tlp64 t = g_answer[i]; b.from_fpga(t); }
        g_answers = 0;
        g_enabled += b.counters().enabled - before.enabled;
        g_old += b.counters().old - before.old;
        g_worst = std::max(g_worst, b.counters().worst_us);
        if (own_us >= g_e902->page_at) {                           // as the E902's report task, once a second
            g_e902->page_at += 1'000'000;
            b.send_counts(g_e902->sent, g_link, own_us * 1000);
            b.reported();
        }
    }
    const bool live = g_fpga.enable == 0xF && !g_fpga.timed_out(now);
    for (size_t i = 0; i < 4; ++i) g_world.command[i] = live ? g_fpga.throttle[i] : uint16_t{0};
    if (live) g_world.last_command_us = g_fpga.written_us;
}
void restart_e902(uint64_t off_us) {
    g_e902.reset();
    g_answers = 0;
    g_link = {};                                                   // the link's counts are in the E902's memory
    auto* p = reinterpret_cast<uint32_t*>(&g_window);              // the loader clears the memory
    for (size_t i = 0; i < sizeof g_window / 4; ++i) abstractx::shm::detail::store(p[i], 0u);
    g_e902_off_until = g_now + off_us;
}
void restart_fpga(uint64_t off_us) { g_fpga = Fpga{}; g_fpga.off_until = g_now + off_us; }
void unplug_fpga(uint64_t off_us) { g_fpga.off_until = g_now + off_us; }
void lose_to_linux(pkt::Kind kind, int n) { g_fault.lose[kind] = n; }
void damage_to_linux(pkt::Kind kind, int n) { g_fault.damage[kind] = n; }
void lose_from_linux(int n) { g_fault.lose_motors = n; }
void damage_from_linux(int n) { g_fault.damage_motors = n; }
void damage_to_fpga(int n) { g_fault.to_fpga = n; }
void damage_from_fpga(int n) { g_fault.from_fpga = n; }
uint32_t enabled() { return g_enabled; }
uint32_t old_commands() { return g_old; }
uint32_t worst_us() { return g_worst; }
}  // namespace sim::board
