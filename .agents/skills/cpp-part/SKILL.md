---
name: cpp-part
runs_on: host
description: Move one part of INAV to modern C++, or take a feature from Betaflight, with proof that it does the same
---
# Move a part to C++
The gyro filters are the example: `src/gyro_filters.hpp`, `test/unit/gyro_filters_test.cpp`, `docs/GYRO_FILTERS.md`.

1. **Read** the part in INAV and in Betaflight at the pinned commits. Look at every `#if` around it: what does INAV's Linux build leave out?
2. **Specify** first: a `[SPEC-IR-nn]` with what it must do, how close to the original, and how it is checked.
3. **Compile the original** in `test/unit`: whole C files where possible, single functions cut out by CMake where not. Never type its formulas again.
4. **Write the C++**: a class per job, no globals, no `#ifdef` for a feature or a board, no allocation after start, no waiting. Mark each origin with `// @from` (AGENTS.md).
5. **Compare** every sample: a made-up flight, extreme input, a recorded flight (`GYRO_RECORD`). Equal means bit for bit. If not, find the reason first; only then write down a limit with that reason.
6. **Measure whether it is right**, with a signal whose answer is known. Compare INAV, Betaflight and ours. If something does not help, leave it off and say so.
7. **Fly** all scenarios with the C and the C++ version, then `check` mode.
8. **Write down**: faults in `docs/INAV_ISSUES.md` with a test each, lessons in `engineering_log.md`, the choice and its reason in a document.

Not enough: a test that passes without having gone through the new code. Count that it was used, as `retunes` does.
