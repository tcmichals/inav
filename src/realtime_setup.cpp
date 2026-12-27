// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-17] docs/SPECIFICATION.md
#include "realtime_setup.hpp"
#include "realtime.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sched.h>
#include <unistd.h>

namespace {
struct Wanted { bool set = false; int core = 0, priority = 0; };
Wanted wanted() {
    Wanted w;
    const char* text = std::getenv("INAV_REALTIME");
    if (text == nullptr) return w;
    char rest = 0;
    w.set = true;
    if (std::sscanf(text, "%d:%d%c", &w.core, &w.priority, &rest) != 2 || w.core < 0 || w.core > 63 || w.priority < 1 || w.priority > 99) {
        std::fprintf(stderr, "INAV_REALTIME must be <core>:<priority 1 to 99>, not \"%s\"\n", text);
        std::exit(1);
    }
    return w;
}
}  // namespace

uint64_t realtime::other_cores() {
    const Wanted w = wanted();
    const long n = sysconf(_SC_NPROCESSORS_CONF);
    if (!w.set || n < 2) return 0;
    const uint64_t all = n >= 64 ? ~uint64_t{0} : (uint64_t{1} << n) - 1;
    return all & ~(uint64_t{1} << w.core);
}

void realtime::stop() {
    if (!wanted().set) return;
    const sched_param ordinary{};
    (void)sched_setscheduler(0, SCHED_OTHER, &ordinary);
    cpu_set_t all;
    CPU_ZERO(&all);
    for (int i = 0; i < 64; ++i) CPU_SET(i, &all);
    (void)sched_setaffinity(0, sizeof all, &all);
}

void realtime::start_or_exit() {
    const Wanted w = wanted();
    if (!w.set) return;
    abstractx::target::linux_rt::RealtimeSetup s;
    s.core = w.core;
    s.priority = w.priority;
    s.lock_memory = true;
    const auto r = abstractx::target::linux_rt::make_realtime(s);
    const auto say = [](const char* what, int error) { std::fprintf(stderr, "real-time set-up: %s: %s\n", what, error ? std::strerror(error) : "ok"); };
    say("own core", r.core);
    say("priority", r.priority);
    say("locked memory", r.memory);
    if (!r.ok()) std::exit(1);      // asked for and not got: do not fly without it by accident
}
