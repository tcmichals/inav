// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-26] docs/SPECIFICATION.md
// The settings file. The flight thread hands over a copy and never waits for the storage; a second thread writes a new file next to the old one,
// waits until the storage has it, and then gives it the old one's name. At every moment one whole file has that name.
#include "inav_port.h"
#include "realtime_setup.hpp"
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sched.h>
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

bool failed(const char* what, const std::string& path) {
    std::fprintf(stderr, "[SETTINGS] NOT SAVED: %s %s: %s\n", what, path.c_str(), std::strerror(errno));
    return false;
}
std::string folder() {
    const auto slash = g_path.rfind('/');
    return slash == std::string::npos ? "." : slash == 0 ? "/" : g_path.substr(0, slash);
}
bool write_file(const Copy& c) {
    const std::string fresh = g_path + ".new";
    const int fd = open(fresh.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return failed("open", fresh);
    for (int at = 0; at < c.size;) {
        const ssize_t n = write(fd, c.data + at, static_cast<size_t>(c.size - at));
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) { failed("write", fresh); close(fd); return false; }
        at += static_cast<int>(n);
    }
    if (fsync(fd) != 0) { failed("fsync", fresh); close(fd); return false; }
    if (close(fd) != 0) return failed("close", fresh);
    if (rename(fresh.c_str(), g_path.c_str()) != 0) return failed("rename", fresh);
    const int dir = open(folder().c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dir < 0) return failed("open", folder());
    const bool ok = fsync(dir) == 0;                       // the new name is on the storage too
    if (!ok) failed("fsync", folder());
    close(dir);
    return ok;
}
void writer() {
    if (const uint64_t cores = realtime::other_cores()) {
        cpu_set_t set;
        CPU_ZERO(&set);
        for (int i = 0; i < 64; ++i) if (cores >> i & 1) CPU_SET(i, &set);
        sched_setaffinity(0, sizeof set, &set);
    }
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
    else failed("rename", g_path);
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
