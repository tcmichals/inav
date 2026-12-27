# Plan

Changed 2026-12-26. The earlier plan (porting INAV and Betaflight to C++) is stopped; it is in git at `21886bc`.
The requirements are `[SPEC-FLIGHT-15]` to `[SPEC-FLIGHT-17]` in `tcmichals/flight`, `docs/SPECIFICATION.md`. Open work items are in [TODO.md](TODO.md).

## Direction

| Part | Job |
| :--- | :--- |
| INAV's own C code, version 9.1.1 (`940b9281`) | Everything that decides how the aircraft flies, plus settings, Configurator and blackbox |
| AbstractX | Replaces INAV's looping: its scheduler, polling and waits. Coroutines wait for data or time, then call INAV's own functions. Carries sensors, RC and motor commands |
| Betaflight | Source of extra features, one small patch each, off by default |
| Linux on the A7Z | Runs all flight code: INAV and the coroutines that run it, in one program |
| E902 | I/O processor only: reads sensors and RC, passes motor commands to the FPGA. No flight decisions |
| FPGA | Drives the motors, decodes RC, stops the motors when commands stop |
| This repository's `src/flight` | Kept for comparison only. No new features, no motors |

## Why

The C++ code in `src/flight` compiles no INAV source, and its "parity" tests compared it with formulas typed by hand. Each review found new differences. The original INAV builds and runs unmodified on Linux, so the original is used.

## Stages

A stage ends when everything in "Ends when" has been run and recorded. The next one that touches hardware does not start before that.

| # | Stage | Ends when |
| :--- | :--- | :--- |
| 1 | INAV's code run by AbstractX, flying in a simulator on the PC | It arms, hovers, turns, holds position, returns home and handles RC loss. Each sensor has a test for direction, scale and data loss. The same flight with INAV's own scheduler gives matching results. The build fails if an INAV file differs from the pinned version plus the patch list |
| 2 | The same program on the A7Z with live sensors, no motors | Attitude and heading follow the board when it is turned by hand. Unplugging each sensor does what the contract says. Loop timing is measured under load. Every `SITL_BUILD` shortcut in INAV is restored or accepted by the owner |
| 3 | RC and motors through the E902 and the FPGA, **props off** | Motor order and direction are right. Motors stop within the limit when Linux, the E902 or the link is stopped. RC loss reaches INAV's failsafe |
| 4 | 30 minutes on the bench with video running | No lost sensor data, loop timing and temperature inside limits set before the run |
| 5 | First flights on plain INAV | The checklist is done; hover, position hold and return home are flown and logged |
| 6 | Betaflight features | Each patch has its off switch and a before/after comparison. Work in the simulator can start after stage 1; nothing goes on the aircraft before stage 5 |

## State on 2026-12-26

- Done: the original INAV builds on x86-64 and AArch64. On the PC it answers the Configurator protocol and keeps a changed setting after a restart. The AArch64 build has not been run.
- Stage 1 has started: INAV's interfaces have been read, and no code is written.
- Missing for stage 3: the E902 sends no RC, and nothing carries motor commands from Linux to the FPGA.

## Owner to decide

1. Name and GitHub home of the new project that holds INAV's build, the patch list and the simulator.
2. The order of the Betaflight features. First so far: gyro filtering and control calculations (`[SPEC-FLIGHT-16]` lists what INAV already has).
3. When `src/flight` is removed.
4. How the IMU (ICM-42688-P) and the compass are mounted on the airframe. There is no barometer.
