# INAV run by AbstractX

INAV 9.1.1's own code flies; AbstractX runs it and brings the sensor packets. INAV's parts move to modern C++ one at a time, taking the better of INAV and Betaflight, each compared with the original.

**State (2026-12-27): flies in the simulator only. It has never run on the Cubie A7Z and must not be flown.**

| Part | Code | Checked by |
| :--- | :--- | :--- |
| Scheduler | C++, AbstractX | same flights with INAV's own scheduler |
| Sensor and motor connection | C and C++ | 55 simulated flights, among them lost RC, GPS, compass and IMU, a frozen IMU and a held-up Linux |
| Ground station | INAV's C; network ports ours | settings kept, a vanishing, a silent and a flooding client; in flight only questions are answered |
| Gyro filters | C++, INAV's method and Betaflight's | bit for bit against both originals, given their FFT and sine; ours are more exact (`docs/GYRO_FILTERS.md`) |
| Rate control, mixer, attitude, position, navigation, failsafe | INAV's C, unmodified | flights |
| The E902's program: sensors, motors, RC (`board/cubie_e902`) | C++, AbstractX | in the simulator, and against the FPGA's design wire by wire. **Never run on the board** |
| Link to the E902 through shared memory (`INAV_LINK=shm`) | C++ | flights through the real link code on the PC; never on the board |

What is proven and what is missing before a flight: `docs/FLIGHT_READY.md` in the `flight` repository. How we got here: `docs/LESSONS.md` there.

This is the `main` branch of the `inav` repository since 2026-12-27; the checkout is called `inav-real`. The stopped C++ rewrite is on branch `flight-abstractx-path` and checked out as `inav`; nothing of it is needed to build this program any more (the three chip drivers it lent are in `board/cubie_e902/drivers` since 2026-12-27).

## Start here
1. `docs/ARCHITECTURE.md`: the idea, and which processor does what. `docs/MOTOR_AND_RC_PATH.md`: every way the motors stop.
2. `docs/SPECIFICATION.md`: the requirements of this program. The system's are in the `flight` repo, [SPEC-FLIGHT-15] to [SPEC-FLIGHT-21].
3. `docs/GYRO_FILTERS.md`: the first C++ part, as an example for the next ones.
4. `docs/INAV_ISSUES.md`: faults found in INAV. `docs/BETAFLIGHT_VS_INAV.md`: which features are worth taking.
5. `engineering_log.md`: what went wrong and why. `AGENTS.md`: rules for AI assistants.

## Words
E902: the small core of the A7Z that reads the sensors. SITL: INAV's name for its Linux build. TLP: the 64-byte packet. CTF: the profiler's file format. SpecTrace: the script that checks that requirements, code and tests name each other.

## Build and test
Needs CMake, GCC, Python 3 and Ruby (for INAV's settings; a Ruby in `.tools/` is found too). The first run downloads Catch2.
The two tests with a screen need `xvfb-run` and Studio's GUI library; where Python has no `imgui_bundle`, they get it with `uv`, and without `uv` they are skipped.
```bash
# INAV and Betaflight at their pinned commits come with `repo sync` of the flight workspace, into external/
ABSTRACTX_PATH=<AbstractX checkout> ./build.sh
ctest --test-dir build -j3 --output-on-failure
sh test/run_scenario.sh build/inav/bin/SITL.elf hover 5800      # one simulated flight; more in the flight repo's docs/GUIDE.md
python3 checkout/run_checkout.py                                # the guided checkout against the simulator; --step "E902 to INAV" runs one step alone
python3 tools/link_report.py <recording>                        # both ends of every link, from a recording (INAV_TRACE=<file>)
```

## Watch it in Studio
```bash
python3 ../flight/tools/studio.py                          # a simulated flight on this PC
python3 ../flight/tools/studio.py --board root@<address>   # INAV that runs on the A7Z
```
