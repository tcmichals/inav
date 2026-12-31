// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-05] [SPEC-IR-18] [SPEC-IR-23] [SPEC-IR-39] docs/SPECIFICATION.md
#include "profile.hpp"
#include "abx_scheduler.hpp"
#include "board_link.hpp"
#include "realtime_setup.hpp"
#include "abstractx/hal/platform.hpp"
#include "inav_port.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iterator>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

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

// The packet counters in the regular status report ([SPEC-IR-18]): events = packets taken, errors = packets lost or refused.
// Lost compass, GPS and RC packets are known only with the E902's pages of counts ([SPEC-IR-39]); the link report says whether they came.
void abstractx::hal::platform_runtime_stats(stats::PlatformStats& out) noexcept {
    const auto& c = flight::g_count;
    const auto link = board_link::counters();
    const uint32_t refused = c.imu_old + c.unknown + c.gps_false + c.battery_bad + link.lost;
    const auto& both = flight::g_links.report();
    const stats::DriverStats all[] = {{"IMU", 1, c.imu, 0, c.imu_missed}, {"COMPASS", 2, c.mag, 0, both.lost.n[pkt::kKindMag]},
                                      {"GPS", 3, c.gps, 0, both.lost.n[pkt::kKindGps]}, {"RC", 4, c.rc, 0, both.lost.n[pkt::kKindRc]},
                                      {"MOTORS", 5, c.motor_packets, 0, link.motors_not_sent + both.e902.missing}, {"REFUSED", 6, refused, 0, refused}};
    static_assert(std::size(all) <= stats::kMaxDrivers);
    for (const auto& d : all) out.drivers[out.n_drivers++] = d;
}

extern "C" bool abx_recording(void) { return profile::on(); }
extern "C" void abx_blackbox(uint16_t log, uint32_t offset, const uint8_t* data, int size) {
    const struct { uint16_t log, size; uint32_t offset; } head{log, static_cast<uint16_t>(size), offset};     // tools/get_blackbox.py
    static_assert(sizeof(head) == 8);
    (void)abstractx::trace::g_tracer.emit_stream_packet(profile::kBlackboxStream, sizeof(head) + head.size, [&](uint8_t* to) {
        std::memcpy(to, &head, sizeof(head));
        std::memcpy(to + sizeof(head), data, head.size);
    }, abstractx::hal::get_timer_driver().get_time_us());
}

void profile::link_report(const links::Report& r) {
    if (!on()) return;
    const uint32_t mark = links::Report::kMark;
    (void)abstractx::trace::g_tracer.emit_stream_packet(kLinkStream, sizeof mark + sizeof r, [&](uint8_t* to) {
        std::memcpy(to, &mark, sizeof mark);
        std::memcpy(to + sizeof mark, &r, sizeof r);
    }, abstractx::hal::get_timer_driver().get_time_us());
}

// The recording of the flight before stays, as <name>.1, <name>.2 and so on: a restart must not erase what happened ([SPEC-IR-23]).
static void keep_older(const std::string& name) {
    struct stat s{};
    if (stat(name.c_str(), &s) == 0 && S_ISREG(s.st_mode) && s.st_size > 0) {
        int n = 1;
        while (access((name + "." + std::to_string(n)).c_str(), F_OK) == 0) ++n;
        const std::string old = name + "." + std::to_string(n);
        if (std::rename(name.c_str(), old.c_str()) != 0) { std::perror("INAV_TRACE: the older recording can not be kept"); std::exit(1); }
        (void)std::rename((name + ".names").c_str(), (old + ".names").c_str());
        std::fprintf(stderr, "the older recording is now %s\n", old.c_str());
    }
    std::FILE* f = std::fopen(name.c_str(), "ab");
    if (f == nullptr) { std::perror("INAV_TRACE: no recording possible"); std::exit(1); }
    std::fclose(f);
}

abstractx::Config profile::config() {
    abstractx::Config c;
    const char* to = std::getenv("INAV_TRACE");
    c.trace.timeline = to != nullptr;
    if (to == nullptr) { c.trace.status_period_ms = 0; return c; }
    const bool udp = std::strncmp(to, "udp:", 4) == 0;
    if (!udp) keep_older(to);
    c.trace.sink_type = udp ? abstractx::TraceSinkType::Udp : abstractx::TraceSinkType::File;
    c.trace.sink_target = udp ? to + 4 : to;
    c.trace.writer_thread = true;                             // [SPEC-IR-16]
    c.trace.writer_cores = realtime::other_cores();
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
extern "C" void abx_before_restart(void) { (void)profile::finish(); realtime::stop(); }
bool profile::finish() { port_blackbox_finish(); return abstractx::trace_finish(2'000); }
