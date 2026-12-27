// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-35] docs/SPECIFICATION.md
// The flight program's end of the shared memory with the E902: its packets go to INAV, INAV's motor commands go back.
#include "board_link.hpp"
#include "abx_scheduler.hpp"
#include "abstractx/host/posix_host.hpp"
#include "abstractx/reactor/async_shm_link.hpp"
#include "abstractx/reactor/post_ready.hpp"
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace board_link {
namespace {
using abstractx::Tlp64;
abstractx::reactor::EpollReactor g_reactor;
abstractx::reactor::AsyncShmLink g_link{g_reactor};
uint32_t g_taken = 0, g_not_sent = 0, g_look_us = 0;

abstractx::coro::Task<void> from_board() {
    uint32_t restarts = 0;
    for (;;) {
        Tlp64 t{};
        while (g_link.pop(t)) { ++g_taken; (void)co_await flight::g_rx.push(t); }
        if (g_link.restarts() != restarts) {
            restarts = g_link.restarts();
            std::fprintf(stderr, "the E902 started again (%u), packets lost so far %u\n", restarts, g_link.lost());
        }
        if (g_look_us != 0) { (void)co_await abstractx::hal::get_timer_driver().sleep_us_async(g_look_us); continue; }
        if (!co_await g_link.wait()) break;
    }
    std::fprintf(stderr, "the link to the E902 is broken\n");                // no more IMU packets: INAV is disarmed after 0.2 s
}
void to_board(const Tlp64& t) { if (!g_link.send(t)) ++g_not_sent; }
bool run() {
    flight::g_motor_sink = to_board;
    return abstractx::spawn(from_board(), "board_link");
}
}  // namespace

bool start(int event_fd, abstractx::shm::Window& window, uint32_t look_us) {
    g_look_us = look_us;
    g_link.attach(event_fd, window);
    return run();
}
void start_or_exit() {
    const char* link = std::getenv("INAV_LINK");
    if (link == nullptr) { std::fprintf(stderr, "INAV_LINK is not set: no sensors, no receiver, no motors\n"); return; }
    if (std::strcmp(link, "shm") != 0) { std::fprintf(stderr, "INAV_LINK: only shm is possible\n"); std::exit(1); }
    if (!g_link.open()) { std::fprintf(stderr, "INAV_LINK=shm: %s\n", errno == EBUSY ? "another program has the link to the E902" : "no device mbox-shmem, or no right to open it"); std::exit(1); }
    if (!abstractx::posix_host::watch(g_reactor.fd(), &abstractx::reactor::post_ready, &g_reactor) || !run()) {
        std::fprintf(stderr, "INAV_LINK=shm: could not start\n");
        std::exit(1);
    }
}
bool on() { return g_link.is_open(); }
Counters counters() { return {g_taken, g_link.lost(), g_link.restarts(), g_not_sent}; }
}  // namespace board_link
