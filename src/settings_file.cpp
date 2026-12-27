// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-26] docs/SPECIFICATION.md
// The settings file. The flight thread hands over a copy and never waits for the storage; a second thread writes a new file next to the old one,
// waits until the storage has it, and then gives it the old one's name. At every moment one whole file has that name.
#include "inav_port.h"
#include "realtime_setup.hpp"
#include "abstractx/durable_file.hpp"
#include "realtime.hpp"
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <semaphore.h>
#include <string>
#include <thread>
#include <unistd.h>

namespace {
struct Copy { uint32_t number = 0; int size = 0; uint8_t data[ABX_SETTINGS_MAX]; };
// Three places: one belongs to the flight thread, one to the writer, one lies between them. Nobody waits; the newest copy wins.
Copy g_copy[3];
constexpr uint32_t kNew = 4;
std::atomic<uint32_t> g_between{1};
uint32_t g_flight = 0, g_writer = 2;
std::atomic<uint32_t> g_handed_over{0}, g_done{0};
std::atomic<bool> g_failed{false};
sem_t g_wake;
std::string g_path;                          // set before the thread starts, never changed after

bool write_file(const Copy& c) {
    const auto r = abstractx::target::linux_fs::replace_file(g_path.c_str(), c.data, static_cast<size_t>(c.size));
    if (!r.ok()) std::fprintf(stderr, "[SETTINGS] NOT SAVED: %s for %s: %s\n", r.step, g_path.c_str(), std::strerror(r.error));
    return r.ok();
}
void writer() {
    (void)abstractx::target::linux_rt::stay_on_cores(realtime::other_cores());
    for (;;) {
        while (sem_wait(&g_wake) != 0) {}
        if ((g_between.load(std::memory_order_acquire) & kNew) == 0) continue;
        g_writer = g_between.exchange(g_writer, std::memory_order_acq_rel) & 3;
        const Copy& c = g_copy[g_writer];
        const bool ok = write_file(c);
        if (ok) std::fprintf(stderr, "[SETTINGS] saved %s\n", g_path.c_str());
        g_failed.store(!ok, std::memory_order_relaxed);
        g_done.store(c.number, std::memory_order_release);
    }
}
}  // namespace

extern "C" int abx_settings_load(const char* path, uint8_t* data, int size) {
    g_path = path;
    sem_init(&g_wake, 0, 0);
    std::thread(writer).detach();                          // here, before the flight thread gets its core and priority
    std::atexit([] { (void)abx_settings_finish(); });
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return errno == ENOENT ? 0 : -1;
    int at = 0;
    uint8_t more = 0;
    for (;;) {
        const ssize_t n = at < size ? read(fd, data + at, static_cast<size_t>(size - at)) : read(fd, &more, 1);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 || (n > 0 && at == size)) at = -1;       // can not be read, or too long
        if (n <= 0 || at < 0) break;
        at += static_cast<int>(n);
    }
    close(fd);
    return at == 0 ? -1 : at;                              // an empty file is a damaged one
}
extern "C" void abx_settings_set_aside(void) {
    const std::string aside = g_path + ".unusable";
    if (rename(g_path.c_str(), aside.c_str()) == 0) std::fprintf(stderr, "[SETTINGS] %s can not be used. Kept as %s; starting with INAV's defaults\n", g_path.c_str(), aside.c_str());
    else std::fprintf(stderr, "[SETTINGS] NOT SAVED: rename %s: %s\n", g_path.c_str(), std::strerror(errno));
}
extern "C" void abx_settings_save(const uint8_t* data, int size) {
    Copy& c = g_copy[g_flight];
    c.number = g_handed_over.load(std::memory_order_relaxed) + 1;
    c.size = size;
    std::memcpy(c.data, data, static_cast<size_t>(size));
    g_handed_over.store(c.number, std::memory_order_relaxed);
    g_flight = g_between.exchange(g_flight | kNew, std::memory_order_acq_rel) & 3;
    sem_post(&g_wake);
}
extern "C" bool abx_settings_finish(void) {
    for (int ms = 0; g_done.load(std::memory_order_acquire) != g_handed_over.load(std::memory_order_relaxed); ++ms) {
        if (ms == 10'000) { std::fprintf(stderr, "[SETTINGS] NOT SAVED: the storage does not answer\n"); return false; }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return !g_failed.load(std::memory_order_relaxed);
}
