# INAV run by AbstractX: requirements

The system rules are [SPEC-FLIGHT-15] to [SPEC-FLIGHT-17] in the `flight` repo. This file only holds what this program adds.

### `[SPEC-IR-01]` INAV Is the Pinned Commit
* **Requirement**: `external/inav` is exactly `940b9281bbefb06b85d442ac5b456c81ae8672c9` plus the patches listed in `patches/README.md` (none today). A file left out of the build is listed there too.
* **Verified by**: `spec-change-review`; `test/check_inav_unchanged.sh`
* **Implementation Target**: `cmake/inav_hook.cmake`

### `[SPEC-IR-02]` INAV Calls Our Drivers
* **Requirement**: gyro, accelerometer, compass, GPS and motor output go through `src/inav_glue.c`. They are swapped in by the linker (`--wrap`), so link-time optimization stays off: with it on, the linker ignores `--wrap` and INAV runs on its own fake sensors without an error.
* **Verified by**: `spec-change-review`; `test/check_replacements.sh`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-03]` AbstractX Runs INAV's Tasks
* **Requirement**: an IMU packet runs the gyro task, then on every second packet the control task (exceptions: [SPEC-IR-11]). Other packets run their own task. All remaining INAV tasks run at INAV's periods. Everything runs on one thread. 200 ms without an IMU packet disarms.
* **Verified by**: `spec-change-review`; the flights in `sim/scenarios.cpp`
* **Implementation Target**: `src/abx_scheduler.cpp`

### `[SPEC-IR-04]` Same Flying as INAV's Own Scheduler
* **Requirement**: the same simulated flights with `-DINAV_OWN_SCHEDULER=ON` give the same results, within the noise of the simulated sensors.
* **Verified by**: `spec-change-review`; one comparison by hand in `engineering_log.md`, repeated 2026-12-27 with the C++ filters. No automatic test
* **Implementation Target**: `src/scheduler_own.c`

### `[SPEC-IR-05]` INAV in AbstractX's Profiler
* **Requirement**: with `INAV_TRACE=<file>` or `INAV_TRACE=udp:<ip:port>`, every INAV task run and the time from taking an IMU packet to the motor command go into AbstractX's CTF timeline ([SPEC-TRACE-08], [SPEC-TRACE-10] there). Without it nothing is recorded. `tools/read_trace.py` prints typical, 99 % and worst times. Lost records are reported.
* **Verified by**: `spec-change-review`; `test/check_trace.sh`
* **Implementation Target**: `src/profile.cpp`

### `[SPEC-IR-06]` Marks Are Checked
* **Requirement**: every `@from` mark names a function that exists at the pin, and each INAV file left out of the build has all its functions marked.
* **Verified by**: `spec-change-review`; `tools/upstream.py check`
* **Implementation Target**: `tools/upstream.py`

### `[SPEC-IR-07]` The Gyro Filters Are C++
* **Requirement**: the filters between the averaged gyro and the control loop run in C++. In INAV's method they compute what INAV's C code computes, bit for bit when both use the same FFT. `INAV_FILTERS=inav` flies INAV's C code; `check` runs both on every sample and fails on any difference.
* **Verified by**: `spec-change-review`; `unit_tests`, `filters_check`, `filters_check_all`, `replay_flight`
* **Implementation Target**: `src/gyro_filters.hpp`

### `[SPEC-IR-08]` A C++ Part Is Tested Against the Original C Files
* **Requirement**: the unit tests (Catch2) compile the original files of INAV and Betaflight at the pin and compare every sample. Functions that INAV's Linux build leaves out are compiled there too. Recorded flights go through the same comparison (`GYRO_RECORD`, `GYRO_RECORDING`).
* **Requirement**: being the same is not enough. Signals with a known answer show whether the result is right.
* **Requirement**: a fault found in INAV gets an entry in `docs/INAV_ISSUES.md` and a test that notices when INAV fixes it.
* **Verified by**: `spec-change-review`; `unit_tests`, `record_flight`, `replay_flight`
* **Implementation Target**: `test/unit/gyro_filters_test.cpp`

### `[SPEC-IR-09]` Vibration Notches Use Betaflight's Method
* **Requirement**: three notches per axis follow the vibration, with Betaflight's search, from 50 Hz, Q 2.0. In every test signal the filtered gyro is closer to the true turn than with INAV's notches. `INAV_NOTCH=inav` or `off` chooses otherwise.
* **Why**: `docs/GYRO_FILTERS.md`. Chosen on made-up signals; to be confirmed with a flight log.
* **Verified by**: `spec-change-review`; `unit_tests`
* **Implementation Target**: `src/steady_notch.hpp`

### `[SPEC-IR-10]` The Kalman Gyro Filter Exists in C++ and Stays Off
* **Requirement**: the C++ version computes what INAV's version for real boards computes, bit for bit. After a value that is not a number, or an exact zero, it starts again from the gyro.
* **Requirement**: it is off, unlike on INAV's real boards, and has no setting: the test signals show no gain (`docs/GYRO_FILTERS.md`). A flight log can change that.
* **Verified by**: `spec-change-review`; `unit_tests`
* **Implementation Target**: `src/gyro_filters.hpp`

### `[SPEC-IR-11]` Old Data and Lost Time Do Not Reach the Control Loop
* **Requirement**: an IMU packet with the number and time of the one before, or the 80th in a row with the same values (20 ms), is not a measurement. It runs nothing, so after 20 ms without new ones the FPGA stops the motors, and after 200 ms INAV disarms.
* **Requirement**: when the flight thread was held up, all waiting IMU packets go into the gyro average and one control step follows. No step comes sooner than three quarters of the control period after the last one.
* **Why**: the control loop divides by the time between two steps. In the simulator a pause of 2 ms was enough to tip the aircraft over (2026-12-27).
* **Limit**: the queue holds 64 packets, 16 ms. In a longer pause the newest are lost. After more than 20 ms the FPGA has stopped the motors; what happens when they start again in the air is open.
* **Verified by**: `spec-change-review`; `fly_imu_frozen`, `fly_imu_stuck`, `fly_stall`
* **Implementation Target**: `src/abx_scheduler.cpp`

### `[SPEC-IR-12]` The Ground Station Can Not Stop the Flight Program
* **Requirement**: a ground station that vanishes, or asks and never reads, neither ends nor delays the flight program. An answer that does not fit into the network buffer is lost.
* **Open**: INAV's port answers anybody in the network, without a password. It must not be reachable over the aircraft's Wi-Fi before that is decided.
* **Verified by**: `spec-change-review`; `ground_disconnect`, `ground_silent_client`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-13]` Settings
* **Requirement**: a changed and saved setting is there after a restart.
* **Requirement**: settings this program can not fly with are put right each time INAV loads them: `REVERSIBLE_MOTORS` off (its idle value would turn disarmed motors at 46 %), `looptime` a multiple of 250 us.
* **Verified by**: `spec-change-review`; `ground_settings`, `filters_bad_settings`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-14]` The Aircraft's Program Has No Simulator
* **Requirement**: with `-DSIMULATOR=OFF` neither the simulated aircraft nor its settings are in the program, and `INAV_SIM` does nothing. Only this build may get motors.
* **Verified by**: `spec-change-review`
* **Implementation Target**: `src/no_simulator.cpp`

### `[SPEC-IR-15]` Lost Packets Are Counted
* **Requirement**: an IMU sample that the E902 took and that never reached INAV is counted, from the gap between the time stamps. In a flight without injected faults the count is zero.
* **Why**: owner, 2026-12-27: no packets lost between E902 and INAV. Until then only repeated packets were noticed.
* **Limit**: compass, GPS and RC packets are not covered. The count is not visible outside the simulator yet. A sample the E902 itself missed looks the same as one lost on the way.
* **Verified by**: `spec-change-review`; `fly_imu_dropped`
* **Implementation Target**: `src/abx_scheduler.cpp`

## Before the first flight: settings the simulator has and the aircraft does not
The flights pass with the left column. A new aircraft starts with the right one. **Nothing refuses to arm because of it yet.**

| Setting | Simulator | INAV's default |
| :--- | :--- | :--- |
| `failsafe_procedure` | return home | **land where it is** |
| `failsafe_throttle` | 1370 | **1000: motors stop when GPS is lost too** |
| `nav_mc_hover_thr` | 1390 | 1300 |
| `align_mag` | 0 degrees | 270 degrees, flipped |

## Not implemented yet
Refusing to arm while the settings above are INAV's defaults. A settings file that survives a power cut while it is written (INAV overwrites it in place; a damaged one becomes the defaults). Thread priority, locked memory and a core of its own. What restarts the program after a crash, and in which order E902, FPGA and Linux start. Packets from the E902 over shared memory and motor packets back (stage 2 and 3), the RC and logging links, INAV's adaptive gyro filter (off by default) and the compass calibration check on Linux, settings for the notches (fixed values today), a distance sensor.
