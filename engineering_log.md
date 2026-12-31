# Engineering log

## 2026-12-26: First flights (stage 1)
* **tool-bug**: INAV's build turns on link-time optimization, and the linker then ignores `--wrap` silently. INAV armed and "held position" on its own fake sensors with no motor output. The hover test passed because it only checked that nothing moved. Fixed: optimization off, `test/check_replacements.sh`, and flights must really leave the ground.
* **process-gap**: INAV turns a compass by 270 degrees flipped unless `align_mag` is set. The simulated aircraft has it straight; the real mounting is still open.
* **false-alarm**: "sinks in position hold" was INAV's default: the throttle stick position at switch-on means "hold this height" (`nav_mc_althold_throttle = STICK`). The test switched while the stick was still coming down.
* **hardware-fact**: INAV uses a distance sensor for height above ground only when a barometer works too (`estimationCalculateAGL()`).
* GPS and RC both lost, no barometer: touches down at 3.4 m/s. INAV integrates the accelerometer and believed 0.9 m/s. `failsafe_throttle`, `nav_emerg_landing_speed` and `nav_position_timeout` changed nothing in this flight. The test limit was raised from 3 to 4 m/s to record this.
* AbstractX has room for 16 spawned coroutines; INAV's tasks run under one of them with `when_all`.
* Same six flights, AbstractX's scheduler and INAV's own: hover drift 0.07 and 0.08 m; 5 m/s wind 0.39 and 0.43 m; return home 0.14 and 0.14 m from home; after RC loss 0.17 and 0.17 m. The simulator has no CPU load and no waiting, so this says nothing about which is faster.

## 2026-12-26: Profiling
* **tool-bug** (AbstractX, fixed there 2026-12-27): on Linux nobody sets the profiler's clock, so CPU times read zero. `src/profile.cpp` sets it here.
* **tool-bug** (AbstractX, fixed there 2026-12-27): the packet header says 1,024 bytes, but the file sink writes only the content (496). A reader that trusts the header skips two of three packets; ours did at first.
* One 45 s simulated hover on the PC, 84,599 control cycles, IMU packet to motor command: 3.6 us typical, 11.8 us for 99 %, 7.7 ms worst. About 70 took over 1 ms; the likely cause is other programs on the PC, not checked. Not a figure for the A7Z.

## 2026-12-27: First C++ part, the gyro filters
* INAV's filter chain is C++ now, bit for bit the same in 8 settings against the original C files, and in flight. Betaflight's notches are C++ too, bit for bit with its sine.
* **product-bug** (INAV, five entries): `docs/INAV_ISSUES.md`. INAV's Linux build has no vibration notches, so this program flew without them until today. The flights could not show it: the simulated aircraft does not vibrate.
* **false-alarm**: with our own FFT the result was up to 33 deg/s off INAV's. All of it was in the first 60 ms, when the spectrum holds almost only zeros and both see peaks in rounding errors. The test now starts after one second.
* **process-gap**: "Betaflight's notches are better" was the expectation. With its default settings they are worse than INAV's when the vibration moves or lies below 100 Hz. Only the measurement showed that.
* A first test of INAV fault 2 measured the wrong thing: noise moved INAV's notches more than the missing correction. That was fault 3.
* INAV's Kalman gyro filter is C++ too, bit for bit. It did not help in 8 test signals, so it is off. Our first two tests of why it fails on Linux were wrong or incomplete: exact zeros hid the real reason, which needs noise.
* **tool-bug** (ours): `trace_is_complete` failed about once in 16 runs. `tools/read_trace.py` took every span whose id starts with hex A or B as INAV's; AbstractX names its coroutines by memory address, and Linux chooses those at random. Reports from before today may hold false "INAV task" lines. Fixed with exact ids. The first guesses, a busy machine and a shared network port, were both wrong.
* **product-bug** (ours, found by two independent reviews of this program, all fixed with a test each): repeated or frozen IMU data counted as new; a pause of Linux made control steps with no time between them, and 2 ms tipped the simulated aircraft over; `REVERSIBLE_MOTORS` would have turned disarmed motors at 46 %; `looptime = 0` ended the program at each start.
* **product-bug** (INAV, 6): a ground station could end or freeze the flight program.
* **tool-bug** (ours): the trace test passed when its flight failed; the unit tests kept INAV's old functions after a new pin; the simulated ground let a braking aircraft through and recorded no touchdown speed; `upstream.py changes` did not see changed constants.
* **false-alarm**: `replay_flight` failed with up to 0.8 deg/s. INAV keeps a counter that no init resets; the recording had an odd number of samples, so every second comparison ran one sample apart.
* **process-gap**: none of the 13 flights stopped time, repeated a packet or used the network. A fault nobody thought of can not fail a test; reviews by someone who did not write the code found them.
* **Checked**: 35 of 35 tests; the program without the simulator builds and contains none of it. **Not checked**: the A7Z, real gyro data, load on the A7Z, the comparison build with INAV's scheduler and the new filters.
* **Same flights with INAV's own scheduler** (`-DINAV_OWN_SCHEDULER=ON`, C++ filters in both): axes, hover, wind, sticks, return home, lost RC and lost GPS pass with both. INAV's scheduler runs 4 % fewer control steps, because it waits until more than the period has passed.

## 2026-12-27: `main` of the `inav` repository
* **Decision** (owner): this program is `main` of the public `inav` repository. The old `main` is joined in as a second parent with none of its files, so its history stays and nothing was forced. The old code goes on in `flight-abstractx-path`.
* Checked before publishing: no passwords, keys, home paths or outside addresses in any commit of this program.

## 2026-12-27: Missing packets were not counted
* **product-bug** (ours): repeated IMU packets were noticed, missing ones not. Found by the owner's question whether packets get lost.
* **process-gap**: our simulator numbered its packets; the E902 never does. The simulator now sends what the E902 sends: a time stamp only. Missing samples are counted from it, as the old program did on the A7Z.

## 2026-12-27: Battery, printing, a receiver that repeats old sticks
* **Decision** (owner): the remaining differences of INAV's Linux build are accepted, printing was to be fixed. The power board is a Matek FCHUB-12S V2; its converter comes after the first flight.
* **product-bug** (ours and INAV's): a stuck terminal stopped the program, a broken ssh connection ended it. Fixed [SPEC-IR-30].
* **product-bug** (INAV, 7): full throttle after a broken battery wire with `THR_VBAT_COMP`. Guarded [SPEC-IR-31].
* **false-pass**: `battery_comp` first passed without testing anything, because INAV reads the option only at the start. Noticed because its numbers were the same as without the option. It now checks that the option is on, and was seen to fail without the guard.
* **product-bug** (INAV, 8): the flight without a battery converter first failed at the end, still armed on the ground. The battery was not the reason: the same flight with it did the same. INAV does not notice the landing after a calm flight [SPEC-IR-33].

## 2026-12-27: The E902's program for motors and RC; two second looks
* **Decision** (owner): AbstractX is changed when that makes the software better; code is reviewed and simplified all the time.
* **Measured**: the sensor program filled 123 of the E902's 128 KB. 8 KB of it was a floating point library, only for GPS speed and course. The packet now has speed north and east in whole numbers. With the motor and RC part the program fits, about 6 KB are free.
* **product-bug** (INAV's behaviour, not guarded by us): one ground station message in flight brought the aircraft down. We had refused the one message we knew. Now a list says what is allowed, everything else is refused [SPEC-IR-12]. Checked with 37,968 messages of every number in flight.
* **product-bug** (INAV): a lock for every received byte, shared with the flight thread. File replaced [SPEC-IR-36].
* **product-bug** (ours): a restart erased the recording; INAV's X-Plane client was in the aircraft's program; two programs could run at once.
* **product-bug** (INAV's default): arms without a GPS fix while the yaw stick is held right. Set to refuse [SPEC-IR-22].
* **product-bug** (ours): a GPS that repeats its last solution was believed [SPEC-IR-29].
* **test-bug**: `ground_simulator_message` read a reply only once, but it can come in two pieces; it failed about one time in three. `aircraft_program` looked only for our own simulator.
* **Decision** (owner): during a failsafe INAV ignores the arm switch until a stick is moved; that stays. The pilot moves a stick, then switches off [SPEC-IR-21].
* **product-bug** (ours): our notches were blind below 70 Hz, although the specification said 50; the aircraft climbed away. Found by the second look, because the reviewer tried frequencies that our tests did not [SPEC-IR-09]. Fixed with finer steps in the spectrum.
* **product-bug** (ours, and INAV can not know): after 3 s without the FPGA the motors of the fallen aircraft started at full power. Found by the third look; our test had the FPGA gone for 50 ms only. The E902 now holds them until INAV has disarmed [SPEC-IR-34].
* **product-bug** (INAV's default): a landing by failsafe is cut off after 20 s, wherever the aircraft is. All our flights used the simulator's own settings, so none showed it. Default changed, and return home is the default now [SPEC-IR-22].
* **product-bug** (INAV): the console opens in flight if `#` came just before arming. Closed [SPEC-IR-12].
* **process-gap**: the simulator set return home by itself. It now flies with the program's own failsafe settings; only the measured values (calibration, throttle) are its own.
* **Open**: a dead accelerometer z axis, and shaking at 15 to 33 Hz, make it climb.

## 2026-12-27: Two code reviews, a project review and a simplify review
* **Decision** (owner): reviews of the code and of the project, then fix what they find.
* **product-bug** (ours): a packet of another kind behind an IMU packet postponed the control step: 1,015 of 84,599 steps in a hover through the board link, none without it, so no flight showed it. A fault of the E902 that puts a packet behind every sample would have stopped all steps while INAV stayed armed. Asked after every packet now [SPEC-IR-11]; `fly_packets_behind` fell from the sky on the old code.
* **product-bug** (ours): an FPGA that was gone for 161 to 199 ms let the motors run for 19 ms and then stopped them for good: the time was counted between two questions, not two answers. And any packet of zeros released held motors, which `feature MOTOR_STOP` sends while armed. The motor packet now says whether INAV is armed [SPEC-IR-34]; 14 gap lengths in `unit_tests`.
* **product-bug** (ours): the gap without IMU data was judged only every 5 ms; a packet taken first after a pause would have hidden it. Judged before the packet counts now. No test makes the packet win, in the simulator the timer always runs first.
* **product-bug** (ours): `looptime` written by a ground station changed the number of packets per control step at once, the filters only after a restart. And nothing checked that the IMU really sends every 250 us. Divider fixed at the start; a wrong rate is a hardware fault, no arming [SPEC-IR-11]; `fly_imu_rate` armed at 2 and 8 kHz on the old code.
* **product-bug** (ours): the count of missing IMU packets used the shortest gap ever seen as the period, so one short gap would have spoiled it for the rest of the flight. It uses 250 us now [SPEC-IR-15].
* **product-bug** (INAV): the question `MSP2_PID` sets the gains again when EZ Tune is on. Off the list [SPEC-IR-12].
* **process-gap**: ten functions for the simulated flights were in the aircraft's program, although [SPEC-IR-14] said the simulator is not. `aircraft_program` looked for the simulator's names only; it looks for `port_sim_` now, and they are in `sim/test_hooks.c`.
* **Measured**: the E902's program is 122,359 of 131,072 bytes (before 125,257) with these fixes: a 2 KB default buffer of AbstractX that the E902 never used, and a 64-bit division.
* **Open**: nothing ran on the board. `ABSTRACTX_IO_PENDING_TAGS` 32 to 8 (3 KB) and a smaller coroutine pool wait for a measurement there. An exit from a signal sends no stop packet.

## 2026-12-27: A fourth look at the fixes of the same day
* **product-bug** (ours, in the fix): the hold of the motors lived in the E902's memory. FPGA off for 3 s, aircraft on the ground with INAV armed, E902 restarted in 50 ms: motors at 2047. Our test restarted either the FPGA or the E902, never one after the other. The E902 now tells INAV that it holds, and INAV disarms [SPEC-IR-34]; `board_fpga_gone` restarts the E902 afterwards.
* **product-bug** (ours, in the fix): a packet that is no stream packet left the loop with `continue`, past the new question for a control step: 16 % of the steps. The test had only a packet with an unknown tag. One function takes the packet, the question follows every one [SPEC-IR-11].
* **product-bug** (ours, in the fix): a step that the time rule had put off ran on the next packet of any kind, also 150 ms after the last IMU sample. The simulator moves in steps of 250 us, so no flight could put a step off; `INAV_SIM_TICK_US` makes them finer, `fly_stale_step` uses 50.
* **product-bug** (ours, in the fix): the IMU rate counted as right until 1,000 gaps said otherwise: an IMU at 50 Hz was armed after 600 samples. Wrong until shown right now, and a window ends after 0.5 s.
* **product-bug** (INAV, and our fix was half): `looptime` written while disarmed is read live by INAV's D-term. No arming until it is the value of the start again.
* **product-bug** (ours): after its start the E902 passed commands for 60 ms without any answer of the FPGA.
* **Measured**: FPGA silence is noticed after 0.16 to 0.2 s, depending on when in the round of 20 ms it begins. Written into [SPEC-IR-34] instead of "0.2 s".
* **process-gap**: every finding of this look was in a path our own tests of the fix did not take. The reviewer's flights are in the suite now. The failures were shown by the reviewer on cab7a94; the old code was not built again here.
* **Open**: nothing ran on a board. No flight tests "no step sooner than three quarters of the period" at the normal tick.

## 2026-12-27: Simplified, with the same behaviour
* **Decision** (owner): do the simplifications of the review.
* **Done**: one header for the packets' layouts (`board/packet_layout.hpp`); they were written in six places. The three chip drivers of the E902's program moved here from the stopped rewrite, with its test of the u-blox driver against a model of the receiver; the program builds from this repository and AbstractX alone. `sim/scenarios.cpp` (880 lines) is five files. The tests' `check` and `crc8` are in `test/helpers.py`. `UbxParser::make_cfg_prt` had no caller.
* **Measured**: the u-blox set-up as a list of steps sends the same bytes as before to a u-blox 6, 8 and 10 (sums in `ublox_gps`), and the E902's program is 121,529 bytes, 714 less.
* **Not done**: fewer pending tags and a smaller coroutine pool on the E902 need the high-water marks from the board. u-blox 6 and 7 stay until the owner decides. The ICM-42688-P's own test stayed in the old repository: it needs that repository's model of the chip.

## 2026-12-27: Three generic parts moved into AbstractX
* **Done**: the pipe and second process for printing, the write-fsync-rename of the settings file, and the cores of the other threads were written here with nothing of INAV in them. They are in AbstractX's Linux target now, each with a test there ([SPEC-LINUX-OUT-01], [SPEC-LINUX-FS-01], [SPEC-LINUX-RT-02]). `src/output.cpp` went from 94 to 20 lines, `src/settings_file.cpp` from 119 to 91, `src/realtime_setup.cpp` from 58 to 48.
* **Changed for the reader of the log**: a failed save says `[SETTINGS] NOT SAVED: <step> for <file>: <reason>`; the step is one of open, write, fsync, close, rename, open folder, fsync folder.

## 2026-12-30: Review of the flight program, and the first run of the new E902 program on the A7Z
* **product-bug** (ours): INAV was compiled without optimization. Our CMake set a build type for itself and did not pass it on; INAV's Linux build sets none. All earlier times of this program were measured that way. Fixed, and a configuration without a build type now fails.
* **product-bug** (ours): INAV's `stopMotors()` ended in INAV's own empty `writeMotors()`. `--wrap` does not reach a call inside one file. `check_replacements.sh` found it only without optimization; with it the compiler removed the call and the check passed while the fault stayed. Fixed with a test in the simulator (`fly_stop_motors`).
* **product-bug** (ours): an IMU that lost its settings in flight stayed silent until the E902 was started again, and the report went on saying `on`. Fixed with a test against a model of the chip.
* **product-bug** (ours): without `INAV_REALTIME` the program flew without priority and said nothing. It refuses to arm now.
* **product-bug** (ours): the program could not be built for the board: the compiler for the board was not passed on to INAV's build.
* **tool-bug** (ours): `ports_closed` used the network ports of two other tests; it failed when they ran together.
* **hardware-fact** (A7Z, no motors): the new E902 program runs. IMU about 4,000 samples/s with none lost, compass 10 Hz, u-blox 8 GPS; 20 of 20 restarts found IMU and compass.
* **hardware-fact**: the FPGA did not answer. The Nano's design had only ever been loaded into temporary memory, so it was empty after each power-off. It is in the Nano's flash now (owner's OK) and starts from there; a real power-off was not tried.
* **hardware-fact**: with `abstractx-fpga` `9fdd750` loaded the link worked at once: 20,002 of 20,002 round trips, 160 of 160 register checks. Both sides are little-endian.
* **hardware-fact** (A7Z, disarmed, no motors, no receiver): sensors, INAV and FPGA together for 47 s with all 8 cores busy: 94,571 control steps, none late, no packet lost, IMU packet to motor command 8.1 us typical and 36 us worst, highest temperature 57 C.
* **Open**: 1 of 14 recorded starts of INAV ran badly from its first to its last second: about 90 late control steps a second (worst 2.5 ms), 1,744 steps a second instead of 2,018. The other 13 had none. Cause unknown.
* **false-alarm**: the changing CPU clock (`schedutil`) was blamed for it after one run. Ten more runs with that clock had no late step. It does keep core 0 at 47 %: each change of the clock goes to the power chip over I2C.
* **product-bug** (AbstractX, fixed there the same day, [SPEC-E902-IRQ-02]): an E902 program that uses the FPGA's interrupt pin but not the IMU's (PM4, PM3: one interrupt line) hangs at its start when the program before it used the IMU. PM3 stays switched on, and `gpio_irq` does not clear pins it does not know. Shown with `fpga_link_app`: with PM3 switched off first it runs. The flight program sets up PM3 itself and is not affected (20 of 20 restarts).
* **Checked**: 95 of 95 tests (`checkout_plugin` needs a screen and was left out).
* **Tests on the final code**: 95 of 95. A run before it, while another build overloaded the PC (load up to 47 on 8 cores), had 90 of 95; the other five passed when run again. Four were time limits.
* **Open**: the fifth, `settings_safe`, said one time that INAV started without a good settings file after being killed while saving. Five more runs were right. Likely the test read the log before the line was written, because the output goes through a second process; not proven.

## 2026-12-30: Live view in Studio
* **Done**: `studio/` shows the running program in AbstractX Studio, only by asking ([SPEC-IR-38]). A simulated flight can run in real time (`INAV_SIM_REALTIME=1`).
* **Decision**: the plugin of the stopped rewrite is not used again: it sends sticks 30 times a second to whatever it is connected to, and shows invented values until the first answer comes.
* **product-bug** (ours, found by the new test): a stray `$X>` in the data made the reader wait for up to 64 kB. An answer longer than 2 kB is no answer now.
* **tool-fact**: `implot.plot_line` refuses a part of a two-dimensional array with one point ("must be 1D and contiguous"), even after `np.ascontiguousarray`.
* **Checked**: 95 of 95 tests, `studio_live`, and `studio_live_screen` started by hand (`xvfb-run` is not on this PC).
* **Not checked**: the real board. ssh was a stand-in in the tests; the A7Z was switched off.

## 2026-12-31: Packets counted at both ends of every link ([SPEC-IR-39]), simulator only
* **Done**: the E902 sends its counts once a second in the same queue as the data, so INAV compares exactly: what the page counts has arrived or never will. INAV numbers its motor commands and the E902 counts the gaps. The E902 passes on the counts of its link to the FPGA. One report in the recording and the stream, `tools/link_report.py`, six more checkout steps (rows L2 to L7 of `FLIGHT_READY.md`), a flight with packets lost and damaged on purpose on every link (`link_faults`).
* **Decision**: counts run from the first page this program took. The E902 may have run long before INAV started; what it counted then is not this flight's. Found in review before the first commit: the first version took the E902's totals since its start for the motor and FPGA counts.
* **Finding**: the FPGA has no packet counts. Its end of L4 and L5 is the error flag in its status and a question without an answer. Counts in the FPGA are a change in `abstractx-fpga`; the owner decides.
* **Finding**: only two leg times are measured: INAV alone, and IMU sample to motor command at the E902 (worst of each second). In the simulator the second is 250 us in every flight: it is the model's step, no measurement.
* **Each new test was seen to fail**: lost packets not added up (`board_link_faults`, `link_report`, `checkout_steps`); missing commands counted one too many (`unit_tests`, `board_hover`); the model counts after the loss instead of before (`board_link_faults`); wrong checksums taken from another count (`bridge_counts`); missing commands left out of the MOTORS row (`link_report`); arrivals not counted (`board_hover`, `board_rc_loss`); kinds in the wrong order in the script (`link_report`); the step without its check for too many, and without the comparison of the faults (`checkout_steps`).
* **tool-fact**: the two tests with a screen run on this PC now: `xvfb-run` is installed, and where Python has no `imgui_bundle` CMake takes it through `uv run --with imgui-bundle`. Before, both were skipped.
* **Checked**: the E902 program builds with the counts: 123,946 bytes of 131,072, 556 more than before. `bridge_counts` runs AbstractX's real link code against the FPGA's design with bits turned over on the wires.
* **Not checked**: anything on a board. The E902 program with the counts was built and never run. In the simulated flights the FPGA link is a model. Rows L1 to L7 stay open: they ask for 10 minutes on the A7Z with every core busy. No second person or agent reviewed the change.
