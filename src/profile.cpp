// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-05] docs/SPECIFICATION.md
#include "profile.hpp"
#include "abstractx/hal/platform.hpp"
#include "inav_port.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>

extern "C" int __real_clock_gettime(clockid_t, timespec*);   // the real clock, also in the simulator

namespace {
uint64_t real_ns() noexcept {
    timespec t{};
    __real_clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec) * 1'000'000'000u + uint64_t(t.tv_nsec);
}
abstractx::events::TimelineEvent g_spans[16384];
}  // namespace

// Room for bursts: AbstractX's default ring holds 128 spans, INAV makes about 20,000 a second.
void abstractx::hal::platform_event_buffers(EventBuffers& out) noexcept { out = EventBuffers{nullptr, 0, g_spans, 16384}; }

abstractx::Config profile::config() {
    abstractx::Config c;
    const char* to = std::getenv("INAV_TRACE");
    c.trace.timeline = to != nullptr;
    if (to == nullptr) { c.trace.status_period_ms = 0; return c; }
    const bool udp = std::strncmp(to, "udp:", 4) == 0;
    c.trace.sink_type = udp ? abstractx::TraceSinkType::Udp : abstractx::TraceSinkType::File;
    c.trace.sink_target = udp ? to + 4 : to;
    return c;
}
void profile::started() {
    if (!on()) return;
    abstractx::stats::set_cycle_clock(real_ns, 1'000'000'000u);   // the real clock, because the simulator replaces the one AbstractX uses
    const char* to = std::getenv("INAV_TRACE");
    if (std::strncmp(to, "udp:", 4) == 0) return;
    if (std::FILE* f = std::fopen((std::string(to) + ".names").c_str(), "w")) {   // task names for tools/read_trace.py
        for (int i = 0; i < port_task_count(); ++i) std::fprintf(f, "%d INAV %s\n", i, port_task_name(i));
        std::fclose(f);
    }
}
