// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-34] [SPEC-IR-35] docs/SPECIFICATION.md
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

bool to_fpga(const Tlp64& t) {
    if (g_now < g_fpga.off_until) return true;                     // as the real link: nothing is sent without an answer
    const uint32_t a = t.wire.target_address;
    if (t.wire.type == static_cast<uint8_t>(abstractx::TlpType::MemRead)) {
        Tlp64 c{};
        c.wire.type = static_cast<uint8_t>(abstractx::TlpType::Completion);
        c.wire.tag = t.wire.tag;
        uint32_t v = a == ::board::kDshotEnable ? g_fpga.enable : 0xC0000000u;
        if (a >= ::board::kRcChannel1 && g_world.rc_on) v = g_world.rc[(a - ::board::kRcChannel1) / 4];
        pkt::put<uint32_t>(c, 0, v);
        if (g_answers < 16) g_answer[g_answers++] = c;
    } else if (a == ::board::kDshotEnable) {
        g_fpga.enable = t.payload_word(0);
    } else if (a == ::board::kThrottle0) {
        for (size_t i = 0; i < 4; ++i) g_fpga.throttle[i] = static_cast<uint16_t>(t.payload_word(i));
        g_fpga.written_us = g_now;
    }
    return true;
}

struct E902 {
    abstractx::shm::Writer<64> out{g_window.to_host};
    abstractx::shm::Reader<32> in{g_window.to_remote};
    uint64_t start_us;                                             // its clock begins at 0
    void send(Tlp64 t) { if (t.wire.timestamp_ns != 0) t.wire.timestamp_ns -= start_us * 1000; out.put(t); }
    static void to_linux(const Tlp64& t);
    ::board::MotorRcBridge<bool (*)(const Tlp64&), void (*)(const Tlp64&)> bridge{&to_fpga, &to_linux};
    explicit E902(uint64_t now) : start_us(now) {
        namespace d = abstractx::shm::detail;                      // as hal::FlightShm::init()
        d::store(g_window.generation, static_cast<uint32_t>(now) | 1u);
        d::store(g_window.magic, abstractx::shm::Window::kMagic);
    }
};
static_assert(pkt::kMotorsArmedAt == ::board::kArmedAt && pkt::kMotors == ::board::kTagMotors && pkt::kRc == ::board::kTagRc && pkt::kHeld == ::board::kTagHeld, "INAV and the E902 mean the same packet");
std::optional<E902> g_e902;
uint64_t g_e902_off_until = 0;
uint32_t g_enabled = 0, g_old = 0, g_worst = 0;
void E902::to_linux(const Tlp64& t) { g_e902->out.put(t); }        // the bridge stamps with the E902's own clock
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
        b.from_linux([](Tlp64& t) { return g_e902->in.get(t) || (g_e902->in.rejoin(), false); }, own_us * 1000);   // as hal::FlightShm::receive()
        b.poll(own_us);
        for (int i = 0; i < g_answers; ++i) { const Tlp64 t = g_answer[i]; b.from_fpga(t); }
        g_answers = 0;
        g_enabled += b.counters().enabled - before.enabled;
        g_old += b.counters().old - before.old;
        g_worst = std::max(g_worst, b.counters().worst_us);
    }
    const bool live = g_fpga.enable == 0xF && !g_fpga.timed_out(now);
    for (size_t i = 0; i < 4; ++i) g_world.command[i] = live ? g_fpga.throttle[i] : uint16_t{0};
    if (live) g_world.last_command_us = g_fpga.written_us;
}
void restart_e902(uint64_t off_us) {
    g_e902.reset();
    g_answers = 0;
    auto* p = reinterpret_cast<uint32_t*>(&g_window);              // the loader clears the memory
    for (size_t i = 0; i < sizeof g_window / 4; ++i) abstractx::shm::detail::store(p[i], 0u);
    g_e902_off_until = g_now + off_us;
}
void restart_fpga(uint64_t off_us) { g_fpga = Fpga{}; g_fpga.off_until = g_now + off_us; }
void unplug_fpga(uint64_t off_us) { g_fpga.off_until = g_now + off_us; }
uint32_t enabled() { return g_enabled; }
uint32_t old_commands() { return g_old; }
uint32_t worst_us() { return g_worst; }
}  // namespace sim::board
