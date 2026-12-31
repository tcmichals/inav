# INAV run by AbstractX: requirements

The system rules are [SPEC-FLIGHT-15] to [SPEC-FLIGHT-17] in the `flight` repo. This file only holds what this program adds.

### `[SPEC-IR-01]` INAV Is the Pinned Commit
* **Requirement**: `external/inav` is exactly `940b9281bbefb06b85d442ac5b456c81ae8672c9` plus the patches listed in `patches/README.md` (none today). A file left out of the build is listed there too.
* **Verified by**: `spec-change-review`; `test/check_inav_unchanged.sh`
* **Implementation Target**: `cmake/inav_hook.cmake`

### `[SPEC-IR-02]` INAV Calls Our Drivers
* **Requirement**: gyro, accelerometer, compass, GPS and motor output go through `src/inav_glue.c`. They are swapped in by the linker (`--wrap`), so link-time optimization stays off: with it on, the linker ignores `--wrap` and INAV runs on its own fake sensors without an error.
* **Requirement**: INAV's `stopMotors()` sends a stop to the board. `--wrap` has no effect on a call inside one file, so INAV's version ended in its own empty `writeMotors()`; the FPGA's 20 ms rule stopped the motors (found 2026-12-30).
* **Requirement**: INAV is compiled with optimization. Its Linux build sets no build type of its own, and got none from ours until 2026-12-30. A configuration without one fails; `Debug` is for the simulator only.
* **Verified by**: `spec-change-review`; `test/check_replacements.sh`, `fly_stop_motors`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-03]` AbstractX Runs INAV's Tasks
* **Requirement**: an IMU packet runs the gyro task, then on every second packet the control task (exceptions: [SPEC-IR-11]). Other packets run their own task. All remaining INAV tasks run at INAV's periods. Everything runs on one thread. 200 ms without an IMU packet disarms.
* **Verified by**: `spec-change-review`; the flights in `sim/flights*.cpp`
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
* **Requirement**: three notches per axis follow the vibration, with Betaflight's search, 30 to 500 Hz, Q 2.6. In every test signal the filtered gyro is closer to the true turn than with INAV's notches. `INAV_NOTCH=inav` or `off` chooses otherwise.
* **Why**: `docs/GYRO_FILTERS.md`. Chosen on made-up signals; to be confirmed with a flight log.
* **Requirement**: vibration of 100 deg/s at 40, 60 and 180 Hz does not take the aircraft from its place. The first settings found nothing below 70 Hz: the aircraft climbed away.
* **Verified by**: `spec-change-review`; `unit_tests`, `fly_vibration`, `fly_vibration_40`, `fly_vibration_60`
* **Implementation Target**: `src/steady_notch.hpp`

### `[SPEC-IR-10]` The Kalman Gyro Filter Exists in C++ and Stays Off
* **Requirement**: the C++ version computes what INAV's version for real boards computes, bit for bit. After a value that is not a number, or an exact zero, it starts again from the gyro.
* **Requirement**: it is off, unlike on INAV's real boards, and has no setting: the test signals show no gain (`docs/GYRO_FILTERS.md`). A flight log can change that.
* **Verified by**: `spec-change-review`; `unit_tests`
* **Implementation Target**: `src/gyro_filters.hpp`

### `[SPEC-IR-11]` Old Data and Lost Time Do Not Reach the Control Loop
* **Requirement**: an IMU packet with the number and time of the one before, or the 80th in a row with the same values (20 ms), is not a measurement. It runs nothing, so after 20 ms without new ones the FPGA stops the motors, and after 200 ms INAV disarms.
* **Requirement**: when the flight thread was held up, all waiting IMU packets go into the gyro average and one control step follows. No step comes sooner than three quarters of the control period after the last one.
* **Requirement**: whether a control step is due is asked after every packet, not only after an IMU packet. Before, a packet of another kind that waited behind the IMU packet postponed the step by one IMU period: with the board link 1,015 of 84,599 steps in a hover, and a fault of the E902 that puts a packet behind every sample would have stopped all steps while INAV stayed armed (code review, 2026-12-27).
* **Requirement**: when more packets were taken in a row than the queue holds (64) and it was never empty, the packets are not a backlog: a step runs when it is due, also with packets waiting.
* **Requirement**: a gap of more than 200 ms is judged when the next IMU packet is taken, before it counts as new data, and every 5 ms. Before, a packet that was taken first after a pause hid the gap, and the motors would have started again by themselves (code review, 2026-12-27).
* **Requirement**: the number of IMU packets per control step is fixed at the start, with the filters. A `looptime` written by a ground station acts after a restart, as in INAV.
* **Requirement**: the IMU must send a sample every 250 us: every filter is computed for that. When fewer than half of 1,000 gaps between the E902's time stamps are within 20 % of it, INAV reports a hardware fault and does not arm ([SPEC-IR-24]).
* **Requirement**: a step that had to wait runs only while the newest IMU sample was taken less than 1 ms ago. Before, a step that the time rule had put off ran on the next packet of any kind, in the simulator on IMU data 150 ms old (second look, 2026-12-27).
* **Requirement**: the rate counts as wrong from the start until 1,000 gaps were good, and a window also ends after 0.5 s of the E902's time: an IMU at 50 Hz was armed before its first 1,000 gaps were full (second look).
* **Requirement**: no arming while `looptime` differs from the value at the start: INAV reads it live for the D-term and when a ground station writes filter settings.
* **Why**: the control loop divides by the time between two steps. In the simulator a pause of 2 ms was enough to tip the aircraft over (2026-12-27).
* **Limit**: the queue holds 64 packets, 16 ms. In a longer pause the newest are lost. After more than 20 ms the FPGA has stopped the motors; what happens when they start again in the air is open.
* **Verified by**: `spec-change-review`; `fly_imu_frozen`, `fly_imu_stuck`, `fly_stall`, `fly_stall_long`, `fly_packets_behind`, `fly_imu_rate`, `fly_stale_step`, `fly_looptime_changed`; no test makes the packet win against the 5 ms check
* **Implementation Target**: `src/abx_scheduler.cpp`

### `[SPEC-IR-21]` The Arm Switch Stops the Motors in Flight
* **Requirement**: switched off in flight, in angle mode, position hold or return home by switch, all motors get the stop command within 0.4 s and stay off, also at full throttle. INAV itself waits `switch_disarm_delay` (0.25 s) in case the switch only flickered. The stop is sent again with every control step.
* **In a failsafe it does not** (owner, 2026-12-27: INAV's behaviour stays): INAV does not trust a receiver that was just lost, and ignores the switch until RC is back **and** roll, pitch or yaw is moved by 50 us; the throttle does not count. **The pilot moves a stick, then switches off.** This also holds after a landing by failsafe that INAV did not notice: in the simulator the motors were still on 31 s later.
* **Limit**: the setting can be raised to 1 s. The way from the receiver to INAV and from the command to the real motors is not in this test (row M8).
* **Verified by**: `spec-change-review`; `fly_switched_off`, `fly_switch_in_failsafe`
* **Implementation Target**: `sim/flights_rc.cpp`

### `[SPEC-IR-12]` The Ground Station Can Not Stop the Flight Program
* **Requirement**: a ground station that vanishes, or asks and never reads, neither ends nor delays the flight program. An answer that does not fit into the network buffer is lost.
* **Requirement**: while armed, a ground station may only ask. Every message that changes something is refused, by a list of the questions that are allowed: settings, modes, missions, sticks, restarts, and messages that a later INAV adds.
* **Requirement**: a question whose handler in INAV also writes is not on the list: `MSP2_PID` runs EZ Tune, which sets the gains again (code review, 2026-12-27).
* **Requirement**: before the program starts again or ends on the flight thread, it sends one motor packet with stop and "not armed". From another thread (a signal) it sends nothing: the link has one writer, and the FPGA stops the motors after 20 ms.
* **Requirement**: `MSP_SIMULATOR` and passthrough of a serial port are always refused. A restart into the boot loader, from a message or the console, starts the program again instead of ending it.
* **Why**: second looks on 2026-12-27 brought the simulated aircraft down with one message, first with `MSP_SIMULATOR`, then by moving the arm switch's range (it fell from 9 m) and by changing the loop time. Passthrough held up the program for good.
* **Limit**: no tuning from the ground station in flight. While disarmed everybody who reaches the port can change every setting and run the motors for a test. INAV's console does not open while armed, also not when `#` came just before arming: INAV opens it 100 ms later without looking again. That ground station connection is then dead until a restart.
* **Verified by**: `spec-change-review`; `ground_disconnect`, `ground_silent_client`, `ground_simulator_message`, `ground_endings`, `fly_bad_messages`
* **Implementation Target**: `src/ground_messages.c`, `src/ground_ports.c`

### `[SPEC-IR-36]` The Network Shares Nothing with the Flight Thread
* **Requirement**: the flight thread takes no lock that a network thread takes to pass on bytes, and a client that sends as fast as it can does not hold it up. INAV's `drivers/serial_tcp.c` locks for every byte: with a client that flooded, the flight thread waited 14 to 25 ms in each second (measured 2026-12-27).
* **Requirement**: a full receive buffer makes the client wait; INAV's version overwrites it.
* **Requirement**: when a port is taken, the program ends. So a second flight program with the same ports does not start. A second one with other ports can not open the link to the E902 ([SPEC-IR-35]).
* **Limit**: at most 0.5 MB/s for each port. INAV's own prints still share a lock with other prints.
* **Verified by**: `spec-change-review`; `ground_flood`, `ground_twice`
* **Implementation Target**: `src/ground_ports.c`

### `[SPEC-IR-13]` Settings
* **Requirement**: a changed and saved setting is there after a restart.
* **Requirement**: settings this program can not fly with are put right each time INAV loads them: `REVERSIBLE_MOTORS` off (its idle value would turn disarmed motors at 46 %), `looptime` a multiple of 250 us.
* **Verified by**: `spec-change-review`; `ground_settings`, `filters_bad_settings`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-22]` Refuses to Arm Before It Is Set Up
* **Requirement**: with a compass that was never calibrated the program does not arm. INAV's Linux build leaves this check out; the check of its other builds is put back.
* **Requirement**: with `failsafe_throttle` at or below the idle value (INAV's default is 1000) it does not arm, and names it as an invalid setting: with RC and height lost, INAV would stop the motors in the air.
* **Requirement**: without a GPS fix it does not arm, also with the yaw stick held right. INAV's default lets that through (`nav_extra_arming_safety`); ours is ON.
* **Requirement**: when RC is lost the aircraft comes home (`failsafe_procedure` RTH), and nothing but a landing or the pilot stops the motors (`failsafe_off_delay` 0). With INAV's defaults it lands where it is, and the motors stop 20 s later, wherever it is then: from 97 m it was cut off at 11 m and hit the ground at 12.8 m/s, from 187 m at 26 m/s (second look, 2026-12-27). The price: after a landing that INAV does not notice the motors stay on until the pilot switches off ([SPEC-IR-33]).
* **Limit**: a `failsafe_throttle` a little above idle is accepted and nearly as deadly: with 1100 the simulated aircraft hit the ground at 25 m/s, with 1370 at 2.7. It arms with 23 degrees of tilt.
* **Limit**: INAV's own ways around a refusal stay (emergency arming by the pilot, and a setting of the programming framework). A calibration that is there but wrong is not noticed. `failsafe_procedure`, `nav_mc_hover_thr` and `align_mag` are not checked. A wrong setting made while armed is refused at the next arming.
* **Verified by**: `spec-change-review`; `fly_no_arm`, `fly_no_fix`, `fly_high_landing`
* **Implementation Target**: `src/inav_glue.c`

### `[SPEC-IR-24]` One Dead Axis of the IMU: No Arming
* **Requirement**: when one of the six IMU values stands still for 400 samples (0.1 s) while disarmed, the program does not arm; INAV names it as a hardware failure.
* **Limit**: in flight nothing is done. A dead roll or pitch gyro turns the simulated aircraft over (measured 2026-12-27: down after 3.8 s with 15.6 m/s, motors still armed). A dead yaw gyro flies on, tilted 10 degrees. A dead accelerometer x or y is harmless; **a dead z climbs away**: 252 m in 15 s in position hold with a value near 0, 44 m with the last real value (second look, 2026-12-27). The motors stay on, as in INAV (owner, 2026-12-27): a false alarm would be a crash. Looked at again when the real chip has been measured.
* **Verified by**: `spec-change-review`; `fly_dead_axis`
* **Implementation Target**: `src/abx_scheduler.cpp`, `src/inav_glue.c`

### `[SPEC-IR-25]` What Wrong Data and Another Airframe Do Is Known
* **Requirement**: simulated flights keep their place, within the limits in the test, with: damaged GPS, compass, RC and IMU packets; Linux held up for 30, 60 and 150 ms (the motors stop after 20 ms and start again in the air); weight +40 % and -30 %, motors half as fast, inertia doubled and halved; vibration of 100 deg/s and 2 g at 40, 60 and 180 Hz ([SPEC-IR-09]); gusts of 2.5 m/s rms in 5 m/s wind.
* **Limit**: shaking of 100 deg/s at 15 to 33 Hz makes it climb over 100 m in 40 s, 400 deg/s at 60 Hz 32 m. No filter can take out 15 to 33 Hz: the control needs these frequencies. A soft mount or a loose arm shakes there; the first recording is checked for it before the second flight.
* **Requirement**: held up for 400 ms, it is disarmed in the air and the motors stay off ([SPEC-IR-11]).
* **GPS jumps**: see [SPEC-IR-29].
* **Limit**: the vibration reaches the sensor only as one sine; the airframe stays symmetrical. Real data can differ.
* **Verified by**: `spec-change-review`; `fly_damaged_packets`, `fly_gps_jump`, `fly_stall_long`, `fly_angle_mode`, `fly_vibration`, `fly_gusts`
* **Implementation Target**: `sim/flights_sensors.cpp`, `sim/flights_link.cpp`, `sim/flights_normal.cpp`, `sim/world.cpp`

### `[SPEC-IR-26]` The Settings File Is Always Whole
* **Requirement**: the flight thread hands over a copy of the settings and never waits for the storage. A second thread writes them to `<file>.new`, waits until the storage has it (`fsync`), gives it the real name, and waits again. So after a power cut the file holds either the old or the new settings.
* **Requirement**: when the program ends or starts again by itself, it waits for a save that is under way, at most 10 s. A failed save is said and leaves the old file.
* **Requirement**: a file that can not be used is kept as `<file>.unusable`, not overwritten; the program starts with INAV's defaults, with which it does not arm ([SPEC-IR-22]).
* **Limit**: checked by the order of the system calls, by slow and failing storage, and by killing the program; no power was cut on a real board. It relies on the file system and the SD card keeping their word about `fsync`. The ground station is not told when a save fails. Ended by SIGTERM or SIGKILL, a save under way is lost, the old file stays.
* **Verified by**: `spec-change-review`; `settings_safe`
* **Shared**: writing, `fsync` and renaming are AbstractX's `replace_file()` ([SPEC-LINUX-FS-01]) since 2026-12-27; here is who calls it and when.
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
* **Requirement**: a GPS that sends the same solution for more than 1 s in flight measures nothing: it is not passed on, and INAV sees that the GPS is gone. Before, the simulated aircraft drifted 77 m in 30 s of wind.
* **Requirement**: a good GPS is never called false in any simulated flight. False ones are counted under `REFUSED` in the recording.
* **Measured** (simulator, 2026-12-27): jumps of 50 m, 5 km, 300 m up and 300 m down: less than 0.1 m sideways and 0.5 m in height. Return home with a GPS that jumped 72 m sideways and 80 m up: landed 0.5 m from home.
* **Limit**: which of the two positions was the true one is not known; the one before the jump is believed. If that was the false one, home is wrong by the jump. A position that creeps is noticed late: at 5 m/s the aircraft followed 6 m of 75 m; below about 0.8 m/s it is followed. A jump of 3 m in height moved it 2.8 m. After a gap without a fix the limit grows (after 5 s: 127 m). A GPS whose position and speed are false together is believed. The simulator's GPS has no slow wandering; a real one must be recorded first.
* **Verified by**: `spec-change-review`; `fly_gps_jump`, `fly_gps_jump_rth`, `fly_gps_repeats`, `fly_damaged_packets`
* **Implementation Target**: `src/gps_check.hpp`

### `[SPEC-IR-30]` Printing Never Holds Up the Flight
* **Why**: INAV and this program print on the flight thread. Measured on 2026-12-27: a terminal that stopped reading stopped the program; a terminal that went away, as when an ssh connection breaks, ended it. In the air both stop the motors.
* **Requirement**: what is printed goes through a pipe that never waits to a second process, `inav_output`, which writes it to the terminal or file. When the pipe is full the text is lost and the flight goes on. The last words of a program that ends or crashes are still written.
* **Requirement**: the program goes on when its terminal is gone (SIGHUP, SIGPIPE). It is stopped with Ctrl-C or SIGTERM. Without the second process it does not start.
* **Limit**: lost text is not counted. A program started over ssh keeps running after the connection breaks, also on the ground: end it with `kill`. Simulated flights print directly.
* **Verified by**: `spec-change-review`; `output_never_waits`
* **Shared**: the pipe and the second process are AbstractX's `divert_output()` ([SPEC-LINUX-OUT-01]) since 2026-12-27, with its own test; here is when it is called (before `main`, not for simulated flights).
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
* **Implementation Target**: `sim/flights_rc.cpp`

### `[SPEC-IR-33]` After a Calm Flight the Pilot Switches the Motors Off
* **Why**: INAV disarms after a landing only if it noticed the flight before: throttle above hover and a turn rate above 7 deg/s. In the simulator a calm hover never reached that; the aircraft landed and the motors stayed on; 20 s later the highest command was 1299 of 2047, more than in the hover. After one turn with the yaw stick it disarmed.
* **Requirement**: INAV's behaviour stays. After each landing the pilot uses the arm switch and does not wait for INAV; after a failsafe a stick is moved first ([SPEC-IR-21]); nobody goes near before the motors stand still.
* **Verified by**: `spec-change-review`; `fly_calm_landing`
* **Implementation Target**: `sim/flights_normal.cpp`

### `[SPEC-IR-34]` The E902's Program: Sensors, Motors, Receiver
* **Requirement**: one program on the E902 does the I/O: IMU, compass and GPS to INAV, INAV's motor packets to the FPGA, the FPGA's stick readings to INAV. It makes no flight decision.
* **Requirement**: only the newest motor packet counts, and none is ever sent twice. When INAV stops sending, the FPGA stops the motors after 20 ms.
* **Requirement**: refused for all four motors: a value of 1 to 47 (ESC commands) or above 2047, and a command whose IMU sample is older than 10 ms or from the future. A stop is always passed on.
* **Requirement**: the motor outputs are switched on by the E902, and again within 20 ms after the FPGA has restarted.
* **Requirement**: motors that the FPGA has stopped, because it did not answer for 0.2 s or longer (FPGA started again, or its cable was off), do not start again by themselves. INAV keeps sending, it does not see this. The E902 sends stop instead, until a motor packet says that INAV is disarmed (byte 8, bit 0: armed).
* **Requirement**: while the FPGA has not answered for 60 ms (three rounds), no command but stop is passed: nobody knows yet how long it will be. The time is counted between two answers, not between two questions. Before, a gap of 161 to 199 ms let the motors run for 19 ms and then stopped them for good (code review, 2026-12-27).
* **Requirement**: while it holds the motors the E902 says so to INAV (packet 9, every 20 ms), and INAV disarms. The hold must not live in the E902's memory alone: in the simulator the FPGA was off for 3 s, the aircraft lay on the ground with INAV armed, the E902 started again within 50 ms, and the motors went to full power (second look, 2026-12-27).
* **Requirement**: after its own start the E902 passes no command but stop before the FPGA has answered once.
* **Limit**: the silence is seen once in each round of 20 ms and counted from the last answer, so the motors are held after an outage of 0.16 to 0.2 s, depending on when it began.
* **Limit**: the link sends nothing to an FPGA that does not answer, so every broken wire between the two stops the motors after 20 ms, also one that only carries answers.
* **Why**: with the FPGA gone for 3 s the simulated aircraft fell from 22 m, lay on the ground, and then all four motors started at full power (second look, 2026-12-27).
* **Requirement**: six channels every 20 ms. If the FPGA marks one as bad, no RC packet is sent, so that INAV's failsafe acts.
* **Requirement**: the E902 has no floating point unit. The GPS packet carries speed north and east in whole numbers and starts with a mark; a packet without the mark is refused and counted.
* **Limit**: Linux can not wake the E902; it looks every 50 us. The program was never run on a board.
* **Requirement**: every packet's layout is written once, in `board/packet_layout.hpp`, for INAV's side, the E902, the simulator and the tests. The motor packet carries INAV's number of the command, and packet 10 the E902's counts ([SPEC-IR-39]).
* **Verified by**: `spec-change-review`; `bridge_motors`, `bridge_rc`, `bridge_faults`, `board_restarts`, `board_fpga_gone`, `unit_tests`
* **Implementation Target**: `board/cubie_e902/`

### `[SPEC-IR-37]` The Chip Drivers of the E902's Program
* **Requirement**: the E902 reads the ICM-42688-P at 4 kHz (same registers, order and values as INAV's driver), the HMC5883L compass at 10 Hz and a u-blox receiver. The drivers are in `board/cubie_e902/drivers`; they came from the stopped C++ rewrite on 2026-12-27, so that the program builds from this repository and AbstractX alone.
* **Requirement**: the u-blox driver finds the receiver at any baud rate up to 230400, sets it up as INAV does (airborne 2 g, NMEA off, NAV-PVT, or the four older messages on u-blox 6 and 7), and sets it up again after 1 s of silence. Its set-up is a list of steps; it sends the same bytes in the same order as the code before (sums recorded in the test for u-blox 6, 8 and 10).
* **Requirement**: when no IMU sample came for 0.3 to 0.4 s, the E902 switches the stream off, sets the chip up again and switches the stream on. That is later than the 0.2 s after which INAV disarms, so no motor starts by it. The report in `trace0` counts how often it happened. Before, a chip that had lost its settings stayed silent until the E902 was started again, and was reported as `on`.
* **Limit**: on the board these drivers ran in the E902 program before this one (rows B1 to B3 of the flight repository). The compass driver has no test here, and the IMU's registers and values neither: that test needs the old repository's model of the chip.
* **Verified by**: `spec-change-review`; `ublox_gps`, `imu_restart`
* **Implementation Target**: `board/cubie_e902/drivers/`

### `[SPEC-IR-35]` The Link to the E902
* **Requirement**: `INAV_LINK=shm` connects INAV to the shared memory with the E902. If the device is missing or another program has it, the program says so and ends. Without `INAV_LINK` it runs without sensors, receiver and motors, and says so.
* **Requirement**: when the E902 starts again in flight, its packets are followed and motor commands go to it again. Lost packets and motor commands that could not be sent are in the recording.
* **Limit**: the real device was not tested with this program.
* **Verified by**: `spec-change-review`; `board_hover`, `board_sticks`, `board_rth`, `board_rc_loss`, `board_restarts`, `aircraft_program`
* **Implementation Target**: `src/board_link.cpp`

### `[SPEC-IR-14]` The Aircraft's Program Has No Simulator
* **Requirement**: with `-DSIMULATOR=OFF` neither the simulated aircraft nor its settings are in the program, and `INAV_SIM` does nothing. Only this build may get motors.
* **Requirement**: INAV's clients for X-Plane and RealFlight are in neither build. `--sim` ends the program: they would feed INAV with a simulator's data.
* **Requirement**: the functions with which the simulated flights change INAV's settings or send it messages (`port_sim_*`) are in `sim/test_hooks.c`, not in the aircraft's program. The comparison build with INAV's own scheduler can not be configured for the aircraft.
* **Verified by**: `spec-change-review`; `aircraft_program`
* **Implementation Target**: `src/no_simulator.cpp`

### `[SPEC-IR-15]` Lost Packets Are Counted
* **Requirement**: an IMU sample that the E902 took and that never reached INAV is counted, from the gap between the time stamps and the period of 250 us. In a flight without injected faults the count is zero.
* **Why**: owner, 2026-12-27: no packets lost between E902 and INAV. Until then only repeated packets were noticed.
* **Limit**: this count is for the IMU only and comes from time stamps, so a sample the E902 itself missed looks the same as one lost on the way. All kinds are counted at both ends in [SPEC-IR-39], which tells the two apart.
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
* **Requirement**: a restart erases no recording: the older file gets a number. If the file can not be made, the program does not start; if the storage refuses data in flight, it says so once and flies on.
* **Limit**: bytes lost before the last part that arrived are seen; a missing end is only seen from INAV's missing end mark. INAV's other blackbox devices are unchanged. A log of 45 s has about 2 frames that INAV's decoder can not read; INAV's own file has the same.
* **Verified by**: `spec-change-review`; `blackbox_same`, `storage_stops`, `recording_kept`
* **Implementation Target**: `src/blackbox_to_recording.c`, `src/profile.cpp`, `tools/get_blackbox.py`

### `[SPEC-IR-17]` The Flight Thread's Core, Priority and Memory
* **Requirement**: `INAV_REALTIME=<core>:<priority>` gives the flight thread that core and real-time priority (`SCHED_FIFO`), and locks the program's memory. If one of the three fails, the program says which and ends.
* **Requirement**: without it nothing is changed, but the program says so and does not arm: an aircraft must not fly without its priority because a setting was forgotten. INAV names it as an invalid setting. In the simulator it is ignored.
* **Why**: owner, 2026-12-27: locked memory like ArduPilot. The program before this one ignored failures.
* **Limit**: other programs can still use that core; keeping them off is part of the board's set-up. A ground station connection opened later runs on the flight core with normal priority.
* **Verified by**: `spec-change-review`; `realtime_refused`, `fly_no_arm`
* **Shared**: the other threads' cores and the way back to an ordinary thread before the program starts itself again are AbstractX's ([SPEC-LINUX-RT-02]) since 2026-12-27.
* **Implementation Target**: `src/realtime_setup.cpp`

### `[SPEC-IR-18]` Packet Counters in the Recording and the Stream
* **Requirement**: the regular status report ([SPEC-TRACE-08] in AbstractX) carries, as driver rows, the packets INAV took (`IMU`, `COMPASS`, `GPS`, `RC`), the motor commands sent (`MOTORS`) and the packets refused as old or unknown (`REFUSED`). `errors` of `IMU` is the number of missing packets ([SPEC-IR-15]).
* **Requirement**: the numbers are those the flight itself counted. `tools/read_trace.py` prints the last report.
* **Requirement**: `errors` of `COMPASS`, `GPS` and `RC` is the number lost between the E902 and INAV, and `errors` of `MOTORS` the commands that could not be given to the link or went missing on the way to the E902 ([SPEC-IR-39]).
* **Limit**: these four are 0 too when no count from the E902 has arrived (no E902, or the simulator without the board): the link report says whether one has. A program that is stopped from outside loses the counts after its last report, up to a second.
* **Verified by**: `spec-change-review`; `trace_has_counters`
* **Implementation Target**: `src/profile.cpp`

### `[SPEC-IR-19]` The First Checkout Steps
* **Requirement**: `checkout/run_checkout.py` does the start of [SPEC-FLIGHT-25] (`flight` repo) against the simulator on the PC. Five steps decide by themselves: the program has the pinned INAV, the profiler stream is complete, every INAV task that is switched on is called, IMU-to-motor times are recorded, no IMU packet is missing. Six more are the links ([SPEC-IR-39]). Each run is saved with date, commit and values; `--step` runs one step alone.
* **Requirement**: every result says where it ran. A result from the simulator never counts for the board. What can not be measured is "not possible yet", not passed.
* **Limit**: no board connection yet. "Called" is not "ran": a task's record is also made when INAV's own check says there is nothing to do. The simulator flies faster than real time, so a busy PC can lose parts of the stream; the step then fails. Loss on a real network is not noticed, because stream packets have no number.
* **Verified by**: `spec-change-review`; `checkout_steps`, `checkout_plugin`
* **Implementation Target**: `checkout/checkout_steps.py`, `checkout/checkout_engine.py`, `checkout/checkout_plugin.py`

### `[SPEC-IR-20]` The Script That Names the Problems in a Recording
* **Requirement**: `tools/find_problems.py` does the script part of [SPEC-FLIGHT-27] (`flight` repo). Its limits stand in one table with where each comes from; those nobody agreed to are marked as proposals. It says what the recording can not show.
* **Limit**: in a simulated flight, task times and lateness in us are not judged; late steps are found from the IMU packets that waited. Changed bytes inside a record are mostly not noticed: there is no checksum. No recording from the aircraft was read yet.
* **Verified by**: `spec-change-review`; `problems_are_named`
* **Implementation Target**: `tools/find_problems.py`

### `[SPEC-IR-38]` Live View in Studio
* **Requirement**: `studio/live_plugin.py` shows the running flight program in AbstractX Studio: attitude, height, why it does not arm, modes, sticks, motors, GPS, battery, control step times and packet counts, and temperature, CPU load, CPU clock and the E902's report of the computer it runs on.
* **Requirement**: it only asks. Every message it can send is in one list of questions that change nothing in INAV, so it sends no sticks, no motor values and no settings. `MSP_SENSOR_STATUS` is not in the list: with it INAV counts a ground station as connected, which can stop the blackbox.
* **Requirement**: what was not received is shown as "-", what is older than 1 s as old. No value has a made-up start.
* **Requirement**: the screen says all the time what it shows: a simulated flight on this PC, or the board. Lost connections are made again by themselves.
* **Requirement**: the board is reached through one ssh connection ([SPEC-IR-28]); the profiler stream comes over UDP and only the board's own packets are taken.
* **Requirement**: `INAV_SIM_REALTIME=1` lets a simulated flight take as long as a real one, so that it can be watched. It is only in the simulator build ([SPEC-IR-14]).
* **Why**: owner, 2026-12-30: Studio first, and one place for speed, temperature and problems. The plugin of the stopped rewrite (`inav/tools/studio_plugin`) sends sticks 30 times a second as soon as it is connected and starts with invented values (16.2 V, 12 satellites): not for an aircraft.
* **Limit**: one UDP stream has no packet number, so loss on the network is not seen. In a simulated flight the times are those of the PC.
* **Verified by**: `spec-change-review`; `studio_live`, `studio_live_screen`
* **Implementation Target**: `studio/live_data.py`, `studio/live_plugin.py`, `sim/world.cpp`

### `[SPEC-IR-39]` Packets Are Counted at Both Ends of Every Link
* **Requirement**: the E902 counts what it sends to INAV by kind (IMU, GPS, compass, RC, battery, its word that it holds the motors) and sends the counts once a second, as a packet in the same queue. When INAV takes that packet, every packet counted in it has arrived or never will: INAV compares with its own count of what arrived, taken before a packet is judged, and adds up the difference as lost. Refused is not lost. More arrived than sent is counted too.
* **Requirement**: INAV numbers every motor packet it gives to the link, stops included. The E902 counts the numbers that never came. Numbers that begin again (INAV started again) are counted as that, not as thousands of missing commands.
* **Requirement**: the E902 passes on what its link to the FPGA counts: packets sent, not sent, SPI errors, packets the FPGA refused (wrong checksum or full queue), packets received, wrong checksums, statuses that did not come, rounds of questions without all answers.
* **Requirement**: all of it is in the recording and the stream as one report, each time a page of counts arrives ([SPEC-IR-05]); `tools/link_report.py <recording>` prints it and ends with 1 if anything was lost. Lost compass, GPS and RC packets and missing motor commands are also the `errors` of their rows in the status report ([SPEC-IR-18]).
* **Requirement**: the checkout has one step for each link (rows L2 to L5 of `FLIGHT_READY.md` in the `flight` repo), one that records the times measured today (L6) and one that flies with packets lost and damaged on purpose on every link and compares the counts with what was put in (L7). Without the E902's counts in the stream a step is "not possible yet".
* **Limit**: counted from the first page of counts on. What was lost before it, in the second around a restart of the E902, and of motor commands before the E902's first one, is not known; restarts are counted. The last second of a flight is not compared.
* **Limit**: the FPGA has no packet counts of its own. Its end is the error it reports in its status, and a question without an answer. A motor command that the FPGA took and did not act on is not seen by any count.
* **Limit**: IMU chip to E902 (L1) is not counted here: the E902's driver counts lost chip samples itself, and those numbers are not passed on yet.
* **Limit**: in the simulated flights the FPGA and the link to it are a model that counts the way AbstractX's link does. The link code itself and the FPGA design are tested together in `bridge_counts`, with bits turned over on the wires. Nothing here ran on a board.
* **Limit**: leg times: INAV alone (this PC's clock in the simulator) and IMU sample to motor command at the E902 (worst of each second, the E902's clock). The legs IMU chip to E902, E902 to INAV, INAV to E902 and E902 to FPGA are measured by nothing yet. No limit is agreed; the checkout shows a proposal and judges none.
* **Why**: owner, 2026-12-27: no packet lost on any link, counted at both ends and compared, and a fault put in on purpose has to show up. Until now only missing IMU packets were noticed, from their time stamps.
* **Verified by**: `spec-change-review`; `unit_tests`, `board_hover`, `board_link_faults`, `bridge_counts`, `link_report`, `checkout_steps`, `checkout_plugin`
* **Implementation Target**: `board/packet_layout.hpp`, `board/cubie_e902/motor_rc_bridge.hpp`, `board/cubie_e902/flight_e902.cpp`, `src/link_counts.hpp`, `src/abx_scheduler.cpp`, `src/profile.cpp`, `tools/link_report.py`, `checkout/checkout_steps.py`

## Before the first flight: settings the simulator has and the aircraft does not
The flights pass with the left column. A new aircraft starts with the right one. **Only `failsafe_throttle` and a missing calibration are refused at arming ([SPEC-IR-22]).**

| Setting | Simulator | INAV's default |
| :--- | :--- | :--- |
| `failsafe_procedure` | return home | **land where it is** |
| `failsafe_throttle` | 1370 | **1000: motors stop when GPS is lost too** |
| `nav_mc_hover_thr` | 1390 | 1300 |
| `align_mag` | 0 degrees | 270 degrees, flipped |

## Not implemented yet
What restarts the program after a crash, and in which order E902, FPGA and Linux start. INAV's adaptive gyro filter (off by default), settings for the notches (fixed values today), a distance sensor. The E902's program and the link were never run on the A7Z. The battery converter and telemetry come after the first flight.
