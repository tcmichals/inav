// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-30] docs/SPECIFICATION.md
// What INAV and this program print goes through a pipe to a second process, which writes it to the terminal or file. A full pipe loses the
// message instead of holding up the flight. The work is AbstractX's ([SPEC-LINUX-OUT-01]); here is only when it is done.
#include "output.hpp"
#include "abstractx/output_process.hpp"
#include <cstdlib>

namespace {
bool g_ready = false;
// Before main(): no other thread runs yet, and nothing was printed. Not for simulated flights: they print more than a pipe holds and may wait.
[[gnu::constructor]] void before_main() {
#ifdef WITH_SIMULATOR
    if (std::getenv("INAV_SIM") != nullptr) return;
#endif
    g_ready = abstractx::target::linux_out::divert_output("INAV_OUTPUT_PROCESS", "inav_output");   // the program keeps the helper when it starts again
}
}  // namespace

bool output::never_waits() { return g_ready; }
