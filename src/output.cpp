// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-30] docs/SPECIFICATION.md
// What INAV and this program print goes through a pipe to a second process, which writes it to the terminal or file. A full pipe loses the
// message instead of holding up the flight. A process and not a thread: it also writes the last words of a program that crashes.
#include "output.hpp"
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {
constexpr const char* kHelper = "INAV_OUTPUT_PROCESS";   // its number; the program keeps it when it starts again
bool g_ready = false;

bool is_pipe(int fd) { struct stat s; return fstat(fd, &s) == 0 && S_ISFIFO(s.st_mode); }
bool same_place(int a, int b) {
    struct stat x, y;
    return fstat(a, &x) == 0 && fstat(b, &y) == 0 && x.st_dev == y.st_dev && x.st_ino == y.st_ino;
}
void pass_on(int to, const char* data, ssize_t size) {     // may wait; if the terminal is gone the text is lost
    while (size > 0) {
        const ssize_t n = write(to, data, static_cast<size_t>(size));
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && errno == EAGAIN) { pollfd p{to, POLLOUT, 0}; (void)poll(&p, 1, -1); continue; }
        if (n <= 0) return;
        data += n;
        size -= n;
    }
}
// Ends when the last holder of the pipe has ended. Only system calls: it is a copy of a program that may have had threads.
[[noreturn]] void helper(const int from[2]) {
    for (const int s : {SIGINT, SIGTERM, SIGQUIT, SIGHUP, SIGPIPE}) (void)std::signal(s, SIG_IGN);
    (void)prctl(PR_SET_NAME, "inav_output");
    pollfd p[2] = {{from[0], POLLIN, 0}, {from[1], POLLIN, 0}};
    char text[4096];
    while (p[0].fd >= 0 || p[1].fd >= 0) {
        if (poll(p, 2, -1) < 0) continue;
        for (int i = 0; i < 2; ++i) {
            if (p[i].fd < 0 || p[i].revents == 0) continue;
            const ssize_t n = read(p[i].fd, text, sizeof text);
            if (n > 0) pass_on(i + 1, text, n);
            else if (n == 0 || errno != EINTR) p[i].fd = -1;
        }
    }
    _exit(0);
}
void last_words() {
    const char* number = std::getenv(kHelper);
    if (number == nullptr) return;
    (void)std::fflush(nullptr);
    (void)close(1);
    (void)close(2);
    for (int ms = 0; ms < 1000 && waitpid(static_cast<pid_t>(std::atoi(number)), nullptr, WNOHANG) == 0; ++ms) (void)usleep(1000);
}
void divert() {
    (void)std::signal(SIGPIPE, SIG_IGN);
    (void)std::signal(SIGHUP, SIG_IGN);                    // an ssh connection that breaks must not end a flight
    (void)std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::atexit(last_words);
    if (std::getenv(kHelper) != nullptr && is_pipe(1) && is_pipe(2)) { g_ready = true; return; }   // started again
    int first[2], second[2] = {-1, -1};
    const bool one = same_place(1, 2);                     // then the order of the messages is kept
    if (pipe2(first, O_CLOEXEC | O_NONBLOCK) != 0) return;
    if (!one && pipe2(second, O_CLOEXEC | O_NONBLOCK) != 0) return;
    const pid_t child = fork();
    if (child < 0) return;
    if (child == 0) {
        (void)close(first[1]);
        if (!one) (void)close(second[1]);
        const int from[2] = {first[0], second[0]};
        helper(from);
    }
    if (dup2(first[1], 1) < 0 || dup2(one ? first[1] : second[1], 2) < 0) return;
    for (const int fd : {first[0], first[1], second[0], second[1]}) if (fd > 2) (void)close(fd);
    (void)setenv(kHelper, std::to_string(child).c_str(), 1);
    g_ready = true;
}
// Before main(): no other thread runs yet, and nothing was printed. Not for simulated flights: they print more than a pipe holds and may wait.
[[gnu::constructor]] void before_main() {
#ifdef WITH_SIMULATOR
    if (std::getenv("INAV_SIM") != nullptr) return;
#endif
    divert();
}
}  // namespace

bool output::never_waits() { return g_ready; }
