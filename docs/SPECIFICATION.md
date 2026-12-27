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

### `[SPEC-IR-21]` The Arm Switch Stops the Motors in Flight
* **Requirement**: switched off in flight, whatever mode INAV is in, all motors get the stop command within 0.4 s and stay off, also at full throttle. INAV itself waits `switch_disarm_delay` (0.25 s) in case the switch only flickered. The stop is sent again with every control step.
* **Limit**: the setting can be raised to 1 s. The way from the receiver to INAV and from the command to the real motors is not in this test (row M8).
* **Verified by**: `spec-change-review`; `fly_switched_off`
* **Implementation Target**: `sim/scenarios.cpp`

### `[SPEC-IR-12]` The Ground Station Can Not Stop the Flight Program
* **Requirement**: a ground station that vanishes, or asks and never reads, neither ends nor delays the flight program. An answer that does not fit into the network buffer is lost.
* **Requirement**: INAV's `MSP_SIMULATOR` message is always refused, on every connection: INAV obeys it armed and in flight, and it stops the motor output or restarts the program. Passthrough of a serial port is refused while armed. INAV itself refuses a restart (`MSP_REBOOT`) while armed.
* **Why**: found by a second look, 2026-12-27: one message brought the simulated aircraft down.
* **Limit**: settings, modes and missions can still be changed in flight by anybody who reaches the port. Not looked at message by message.
* **Open**: INAV's port answers anybody in the network, without a password. It must not be reachable over the aircraft's Wi-Fi before that is decided.
* **Verified by**: `spec-change-review`; `ground_disconnect`, `ground_silent_client`, `ground_simulator_message`, `fly_bad_messages`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-13]` Settings
* **Requirement**: a changed and saved setting is there after a restart.
* **Requirement**: settings this program can not fly with are put right each time INAV loads them: `REVERSIBLE_MOTORS` off (its idle value would turn disarmed motors at 46 %), `looptime` a multiple of 250 us.
* **Verified by**: `spec-change-review`; `ground_settings`, `filters_bad_settings`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-22]` Refuses to Arm Before It Is Set Up
* **Requirement**: with a compass that was never calibrated the program does not arm. INAV's Linux build leaves this check out; the check of its other builds is put back.
* **Requirement**: with `failsafe_throttle` at or below the idle value (INAV's default is 1000) it does not arm, and names it as an invalid setting: with RC and height lost, INAV would stop the motors in the air.
* **Limit**: INAV's own ways around a refusal stay (emergency arming by the pilot, and a setting of the programming framework). A calibration that is there but wrong is not noticed. `failsafe_procedure`, `nav_mc_hover_thr` and `align_mag` are not checked. A wrong setting made while armed is refused at the next arming.
* **Verified by**: `spec-change-review`; `fly_no_arm`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-24]` One Dead Axis of the IMU: No Arming
* **Requirement**: when one of the six IMU values stands still for 400 samples (0.1 s) while disarmed, the program does not arm; INAV names it as a hardware failure.
* **Limit**: in flight nothing is done. A dead roll or pitch gyro turns the simulated aircraft over (measured 2026-12-27: down after 3.8 s with 15.6 m/s, motors still armed). A dead yaw gyro or accelerometer axis flies on. The motors stay on, as in INAV (owner, 2026-12-27): a false alarm would be a crash. Looked at again when the real chip has been measured.
* **Verified by**: `spec-change-review`; `fly_dead_axis`
* **Implementation Target**: `src/abx_scheduler.cpp`, `src/inav_glue.c`

### `[SPEC-IR-25]` What Wrong Data and Another Airframe Do Is Known
* **Requirement**: simulated flights keep their place, within the limits in the test, with: damaged GPS, compass, RC and IMU packets; Linux held up for 30, 60 and 150 ms (the motors stop after 20 ms and start again in the air); weight +40 % and -30 %, motors half as fast, inertia doubled and halved; vibration of 100 deg/s and 2 g at 180 Hz; gusts of 2.5 m/s rms in 5 m/s wind.
* **Requirement**: held up for 400 ms, it is disarmed in the air and the motors stay off ([SPEC-IR-11]).
* **GPS jumps**: see [SPEC-IR-29].
* **Limit**: the vibration reaches the sensor only as one sine; the airframe stays symmetrical. Real data can differ.
* **Verified by**: `spec-change-review`; `fly_damaged_packets`, `fly_gps_jump`, `fly_stall_long`, `fly_angle_mode`, `fly_vibration`, `fly_gusts`
* **Implementation Target**: `sim/scenarios.cpp`, `sim/world.cpp`

### `[SPEC-IR-26]` The Settings File Is Always Whole
* **Requirement**: the flight thread hands over a copy of the settings and never waits for the storage. A second thread writes them to `<file>.new`, waits until the storage has it (`fsync`), gives it the real name, and waits again. So after a power cut the file holds either the old or the new settings.
* **Requirement**: when the program ends or starts again by itself, it waits for a save that is under way, at most 10 s. A failed save is said and leaves the old file.
* **Requirement**: a file that can not be used is kept as `<file>.unusable`, not overwritten; the program starts with INAV's defaults, with which it does not arm ([SPEC-IR-22]).
* **Limit**: checked by the order of the system calls, by slow and failing storage, and by killing the program; no power was cut on a real board. It relies on the file system and the SD card keeping their word about `fsync`. The ground station is not told when a save fails. Ended by SIGTERM or SIGKILL, a save under way is lost, the old file stays.
* **Verified by**: `spec-change-review`; `settings_safe`
* **Implementation Target**: `src/settings_file.cpp`, `src/settings_file_inav.c`

### `[SPEC-IR-27]` What INAV's Linux Build Leaves Out Is Known
* **Requirement**: every place where INAV asks `SITL_BUILD`, and what its Linux target switches off, is listed in [LINUX_DIFFERENCES.md](LINUX_DIFFERENCES.md) with what takes its place. What is missing is marked `owner` until the owner accepts it.
* **Verified by**: `spec-change-review`; `linux_differences`
* **Implementation Target**: `docs/LINUX_DIFFERENCES.md`

### `[SPEC-IR-28]` Only This Computer Reaches the Ground Station Ports
* **Requirement**: INAV's network ports have no password, so the program listens on 127.0.0.1 only. A ground station on another computer comes in through ssh: `ssh -L 5760:127.0.0.1:5760 <board>`, then connect it to `127.0.0.1:5760`.
* **Requirement**: `INAV_LISTEN=<IPv4 address>` opens the ports on that one address instead, for a closed bench network. Anything else in it ends the program.
* **Limit**: every program and user on the board itself can still connect. With `INAV_LISTEN` there is no password.
* **Verified by**: `spec-change-review`; `ports_closed`
* **Implementation Target**: `src/ground_ports.c`

### `[SPEC-IR-29]` A GPS Position That Jumps Does Not Take the Aircraft Along
* **Why**: the aircraft has no barometer and must fly without one (owner, 2026-12-27). INAV has no check: in the simulator it flew 50 m after a jump of 50 m, and into the ground after 8.7 s when the height jumped up 300 m.
* **Requirement**: while armed, a position more than 2.5 m + 5 m/s^2 * t^2 away from where the GPS's own speed (Doppler) says it must be, is false; t is the time since the last fix. The step is taken out, sideways and height each for themselves, and the flight goes on from where it is. When the GPS is back within the limit, it is used unchanged again.
* **Requirement**: a speed that changes by more than 3 m/s + 10 m/s^2 * t is false; the last good one is used.
* **Requirement**: a good GPS is never called false in any simulated flight. False ones are counted under `REFUSED` in the recording.
* **Measured** (simulator, 2026-12-27): jumps of 50 m, 5 km, 300 m up and 300 m down: less than 0.1 m sideways and 0.5 m in height. Return home with a GPS that jumped 72 m sideways and 80 m up: landed 0.5 m from home.
* **Limit**: which of the two positions was the true one is not known; the one before the jump is believed. If that was the false one, home is wrong by the jump. A position that creeps is noticed late: at 5 m/s the aircraft followed 6 m of 75 m; below about 0.8 m/s it is followed. A jump of 3 m in height moved it 2.8 m. After a gap without a fix the limit grows (after 5 s: 127 m). A GPS whose position and speed are false together is believed. The simulator's GPS has no slow wandering; a real one must be recorded first.
* **Verified by**: `spec-change-review`; `fly_gps_jump`, `fly_gps_jump_rth`, `fly_damaged_packets`
* **Implementation Target**: `src/gps_check.hpp`

### `[SPEC-IR-30]` Printing Never Holds Up the Flight
* **Why**: INAV and this program print on the flight thread. Measured on 2026-12-27: a terminal that stopped reading stopped the program; a terminal that went away, as when an ssh connection breaks, ended it. In the air both stop the motors.
* **Requirement**: what is printed goes through a pipe that never waits to a second process, `inav_output`, which writes it to the terminal or file. When the pipe is full the text is lost and the flight goes on. The last words of a program that ends or crashes are still written.
* **Requirement**: the program goes on when its terminal is gone (SIGHUP, SIGPIPE). It is stopped with Ctrl-C or SIGTERM. Without the second process it does not start.
* **Limit**: lost text is not counted. A program started over ssh keeps running after the connection breaks, also on the ground: end it with `kill`. Simulated flights print directly.
* **Verified by**: `spec-change-review`; `output_never_waits`
* **Implementation Target**: `src/output.cpp`

### `[SPEC-IR-31]` Battery Voltage and Current
* **Hardware** (owner, 2026-12-27): Matek FCHUB-12S V2. It has no I2C. It gives two analog signals: 1/21 of the battery voltage, and 7.5 mV per ampere up to 440 A (its manual, Rev 1.0). An analog-to-digital converter on I2C has to measure them. **The first flight goes without it** (owner, 2026-12-27).
* **Requirement**: a battery packet carries the voltages at the converter's inputs. INAV's own scales (`vbat_scale` 2100, `current_meter_scale` 75, from the manual), filters, cell count and warnings do the rest, so the ground station can calibrate as on any board.
* **Requirement**: a value above 3300 mV is refused and counted. No packet for 0.5 s: INAV gets 0 and says "no battery". The flight goes on.
* **Requirement**: without a reading INAV's throttle compensation (`THR_VBAT_COMP`, off by default) does nothing. INAV divides by the voltage there: in the simulator a broken battery wire gave full throttle and a climb of 777 m. See fault 7 in [INAV_ISSUES.md](INAV_ISSUES.md).
* **Limit**: INAV only warns. It does not land, return home or refuse to arm because of the battery, and until telemetry exists the warning is seen at the ground station only. On the board nothing sends the packet yet. INAV's current ends at 327 A.
* **Verified by**: `spec-change-review`; `fly_battery`, `fly_no_battery`, `fly_battery_comp`
* **Implementation Target**: `src/inav_glue.c`, `src/packets.hpp`

### `[SPEC-IR-32]` The Receiver Must Stop Sending When the Transmitter Is Lost
* **Why**: a receiver that repeats the last stick positions looks like a pilot who holds still. In the simulator the aircraft flew 54 m in 20 s with INAV noticing nothing. When the packets stop, it returns home.
* **Requirement**: the receiver is set to send nothing, or its failsafe flag, when the transmitter is lost. Checked on the bench by switching the transmitter off, before the first flight.
* **Verified by**: `spec-change-review`; `fly_rc_repeated`
* **Implementation Target**: `sim/scenarios.cpp`

### `[SPEC-IR-33]` After a Calm Flight the Pilot Switches the Motors Off
* **Why**: INAV disarms after a landing only if it noticed the flight before: throttle above hover and a turn rate above 7 deg/s. In the simulator a calm hover never reached that; the aircraft landed and the motors stayed on; 20 s later the highest command was 1299 of 2047, more than in the hover. After one turn with the yaw stick it disarmed.
* **Requirement**: INAV's behaviour stays. After each landing the pilot uses the arm switch and does not wait for INAV; nobody goes near before the motors stand still.
* **Verified by**: `spec-change-review`; `fly_calm_landing`
* **Implementation Target**: `sim/scenarios.cpp`

### `[SPEC-IR-14]` The Aircraft's Program Has No Simulator
* **Requirement**: with `-DSIMULATOR=OFF` neither the simulated aircraft nor its settings are in the program, and `INAV_SIM` does nothing. Only this build may get motors.
* **Verified by**: `spec-change-review`; `aircraft_program`
* **Implementation Target**: `src/no_simulator.cpp`

### `[SPEC-IR-15]` Lost Packets Are Counted
* **Requirement**: an IMU sample that the E902 took and that never reached INAV is counted, from the gap between the time stamps. In a flight without injected faults the count is zero.
* **Why**: owner, 2026-12-27: no packets lost between E902 and INAV. Until then only repeated packets were noticed.
* **Limit**: compass, GPS and RC packets are not covered. A sample the E902 itself missed looks the same as one lost on the way.
* **Verified by**: `spec-change-review`; `fly_imu_dropped`
* **Implementation Target**: `src/abx_scheduler.cpp`

### `[SPEC-IR-16]` Recording Never Holds Up the Flight Thread
* **Requirement**: the recording of `INAV_TRACE` is written by a second thread ([SPEC-TRACE-11] in AbstractX). A storage that stops does not delay the flight thread; what does not fit into the ring is lost and counted.
* **Requirement**: with `INAV_REALTIME`, that thread stays off the flight thread's core.
* **Limit**: stopped with a signal, the program loses the last moments of the recording.
* **Rule**: the flight thread never calls `fflush(nullptr)`: it waits for every open file, the recording's too.
* **Verified by**: `spec-change-review`; `storage_stops`, `trace_is_complete`
* **Implementation Target**: `src/profile.cpp`

### `[SPEC-IR-23]` INAV's Blackbox Goes into the Recording
* **Requirement**: with `INAV_TRACE`, INAV's blackbox bytes are part of the recording ([SPEC-FLIGHT-26] in the `flight` repo). INAV's own code makes them and decides when to log; the flight thread only hands them over, at the latest after 0.1 s, and never writes a file for them. Without a recording INAV flies without a blackbox.
* **Requirement**: `tools/get_blackbox.py` takes them out, one file for each arming, byte for byte what INAV would have written. Each part knows its place in the log, so the script says how many bytes are missing and where.
* **Limit**: bytes lost before the last part that arrived are seen; a missing end is only seen from INAV's missing end mark. INAV's other blackbox devices are unchanged. A log of 45 s has about 2 frames that INAV's decoder can not read; INAV's own file has the same.
* **Verified by**: `spec-change-review`; `blackbox_same`, `storage_stops`
* **Implementation Target**: `src/blackbox_to_recording.c`, `src/profile.cpp`, `tools/get_blackbox.py`

### `[SPEC-IR-17]` The Flight Thread's Core, Priority and Memory
* **Requirement**: `INAV_REALTIME=<core>:<priority>` gives the flight thread that core and real-time priority (`SCHED_FIFO`), and locks the program's memory. If one of the three fails, the program says which and ends.
* **Requirement**: without it nothing is changed; in the simulator it is ignored.
* **Why**: owner, 2026-12-27: locked memory like ArduPilot. The program before this one ignored failures.
* **Limit**: other programs can still use that core; keeping them off is part of the board's set-up. A ground station connection opened later runs on the flight core with normal priority.
* **Verified by**: `spec-change-review`; `realtime_refused`
* **Implementation Target**: `src/realtime_setup.cpp`

### `[SPEC-IR-18]` Packet Counters in the Recording and the Stream
* **Requirement**: the regular status report ([SPEC-TRACE-08] in AbstractX) carries, as driver rows, the packets INAV took (`IMU`, `COMPASS`, `GPS`, `RC`), the motor commands sent (`MOTORS`) and the packets refused as old or unknown (`REFUSED`). `errors` of `IMU` is the number of missing packets ([SPEC-IR-15]).
* **Requirement**: the numbers are those the flight itself counted. `tools/read_trace.py` prints the last report.
* **Limit**: `errors` of `COMPASS`, `GPS`, `RC` and `MOTORS` is always 0, because nothing counts their losses yet: 0 there does not mean that none was lost. A program that is stopped from outside loses the counts after its last report, up to a second.
* **Verified by**: `spec-change-review`; `trace_has_counters`
* **Implementation Target**: `src/profile.cpp`

### `[SPEC-IR-19]` The First Checkout Steps
* **Requirement**: `checkout/run_checkout.py` does the start of [SPEC-FLIGHT-25] (`flight` repo) against the simulator on the PC. Five steps decide by themselves: the program has the pinned INAV, the profiler stream is complete, every INAV task that is switched on is called, IMU-to-motor times are recorded, no IMU packet is missing. Each run is saved with date, commit and values.
* **Requirement**: every result says where it ran. A result from the simulator never counts for the board. What can not be measured is "not possible yet", not passed.
* **Limit**: no board connection yet. "Called" is not "ran": a task's record is also made when INAV's own check says there is nothing to do. The simulator flies faster than real time, so a busy PC can lose parts of the stream; the step then fails. Loss on a real network is not noticed, because stream packets have no number.
* **Verified by**: `spec-change-review`; `checkout_steps`, `checkout_plugin`
* **Implementation Target**: `checkout/checkout_steps.py`, `checkout/checkout_engine.py`, `checkout/checkout_plugin.py`

### `[SPEC-IR-20]` The Script That Names the Problems in a Recording
* **Requirement**: `tools/find_problems.py` does the script part of [SPEC-FLIGHT-27] (`flight` repo). Its limits stand in one table with where each comes from; those nobody agreed to are marked as proposals. It says what the recording can not show.
* **Limit**: in a simulated flight, task times and lateness in us are not judged; late steps are found from the IMU packets that waited. Changed bytes inside a record are mostly not noticed: there is no checksum. No recording from the aircraft was read yet.
* **Verified by**: `spec-change-review`; `problems_are_named`
* **Implementation Target**: `tools/find_problems.py`

## Before the first flight: settings the simulator has and the aircraft does not
The flights pass with the left column. A new aircraft starts with the right one. **Only `failsafe_throttle` and a missing calibration are refused at arming ([SPEC-IR-22]).**

| Setting | Simulator | INAV's default |
| :--- | :--- | :--- |
| `failsafe_procedure` | return home | **land where it is** |
| `failsafe_throttle` | 1370 | **1000: motors stop when GPS is lost too** |
| `nav_mc_hover_thr` | 1390 | 1300 |
| `align_mag` | 0 degrees | 270 degrees, flipped |

## Not implemented yet
Refusing to arm while the settings above are INAV's defaults. Thread priority, locked memory and a core of its own. What restarts the program after a crash, and in which order E902, FPGA and Linux start. Packets from the E902 over shared memory and motor packets back (stage 2 and 3), the RC and logging links, INAV's adaptive gyro filter (off by default) and the compass calibration check on Linux, settings for the notches (fixed values today), a distance sensor.
