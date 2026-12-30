// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-17] docs/SPECIFICATION.md
#include "realtime_setup.hpp"
#include "realtime.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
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
    return w.set ? abstractx::target::linux_rt::cores_without(w.core, sysconf(_SC_NPROCESSORS_CONF)) : 0;
}

void realtime::stop() {
    if (wanted().set) (void)abstractx::target::linux_rt::make_ordinary();
}

bool realtime::start_or_exit() {
    const Wanted w = wanted();
    if (!w.set) return false;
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
    return true;
}
