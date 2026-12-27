# Faults found in INAV 9.1.1

Pin `940b9281`. Each has: what should happen, what happens, proof, why nobody noticed, what we do, and the fix as a pull request to INAV would have it.
The tests named here pass **while INAV has the fault**. If one fails after a merge, INAV has fixed it.
Read in INAV's branch `maintenance-10.x` on 2026-12-27: 1, 2, 4 and 5 are still there (6 was not looked up). Whether INAV has open reports about them was not found out (GitHub refused the search).
**Nothing has been sent to INAV.**

## 1. The D-term filter type is ignored
* **Should**: `dterm_lpf_type` chooses `PT1`, `BIQUAD`, `PT2` (default), `PT3` or `LULU`.
* **Does**: `PT1`, `PT2` and `PT3` all run the biquad. `initFilter()` and `assignFilterApplyFn()` (`common/filter.c`) are written `if … if … if … else biquad`, so for every type but the last the final `else` runs too.
* **Proof**: test "INAV fault 1".
* **Effect**: small for the default: about 2.05 ms delay in place of 1.86 (calculated), and a steeper cut. `PT1` users get 2.05 ms in place of 1.45. The Configurator and the blackbox header show the type that does not run.
* **Why nobody noticed**: it filters, only not as asked. INAV has no test of these functions. In the source since April 2023 or earlier.
* **Here**: still INAV's code; goes away when the rate control moves to C++.
* **Betaflight**: does not have it; `flight/pid_init.c` uses a `switch`.
* **Fix for INAV**: `else if` for `PT2`, `PT3` and `LULU` in both functions. It changes the tuning of every multirotor on the default, so the release notes must say so.

## 2. The vibration frequency is never refined
* **Should**: a parabola through the peak and both neighbours gives the frequency between two FFT steps.
* **Does**: `computeParabolaMean()` (`flight/gyroanalyse.c`) reads the left neighbour for both (`y2 = fftData[peakBinIndex - 1]`). The correction is always 0, so the error is up to half a step, 7.8 Hz at 2 kHz.
* **Proof**: test "INAV fault 2". Betaflight has `+ 1` at this place.
* **Effect**: small: the notches are wide. In our comparison the corrected version was between 0.15 deg/s better and 0.07 worse.
* **Why nobody noticed**: no test, and the notch still sits near the vibration. In the source since November 2021 or earlier.
* **Here**: not used by default. `Settings::fine_peaks` turns the correction on in INAV's method.
* **Fix for INAV**: `y2 = state->fftData[peakBinIndex + 1];`

## 3. Noise pulls the notches away from a clear vibration
* **Should**: a notch stays on a strong vibration.
* **Does**: INAV takes the three highest peaks even if two are only noise, sorts them by frequency and smooths by position in that list. When a noise peak comes or goes, the real one changes position and its notch is mixed with noise. A 160 Hz vibration 50 times stronger than the noise: the closest notch is 20 Hz off on average; with Betaflight's method 3 Hz.
* **Proof**: test "INAV fault 3".
* **Effect**: the largest of the three, see the table in `GYRO_FILTERS.md`.
* **Why nobody noticed**: the notches are wide (Q 1.2) and still catch part of it; only a comparison shows it.
* **Here**: Betaflight's method is the default.
* **Fix for INAV**: ignore peaks below twice the noise, as Betaflight does. More than a one-line change; needs flight logs.

## 4. The Linux build leaves out filters that real boards have
* **Should**: the same filters on every platform.
* **Does**: `target/common_post.h` switches the dynamic notch off for Linux and unit tests, "arm_math.h … does not exist for x86". `target/SITL/target.h` switches off the Kalman gyro filter ("Strange behaviour under x86/x64 ?!?") and the adaptive filter. The settings disappear too.
* **Proof**: `gyroDataAnalyse` and `gyroKalmanUpdate` are not in the built program. ARM's library does compile on a PC with `ARM_MATH_CM0`; our unit tests do that.
* **Effect**: INAV on Linux would fly without its vibration notches. It also means INAV can not test them.
* **Here**: our C++ notches need no ARM library and run on Linux. The Kalman filter is written and tested but off. The adaptive filter is still missing; it is off by default in INAV.
* **Fix for INAV**: build the dynamic notch on Linux with `ARM_MATH_CM0` and a C version of `arm_bitreversal_32`.

## 5. The Kalman gyro filter can get stuck on "not a number"
* **Should**: `gyroKalmanUpdate()` (`flight/kalman.c`) gives a number for every input.
* **Does**, on Linux: the running variance is a sum that is added to and subtracted from, and rounding can bring it just below 0. INAV's code for ARM uses `arm_sqrt_f32()`, which gives 0 then; its code for Linux uses `sqrtf()`, which gives "not a number". Every later output is "not a number" too. This is very likely the "Strange behaviour under x86/x64 ?!?" for which INAV switched the filter off.
* **Does**, on real boards: after a time of exact zeros from the gyro, the first movement divides by almost 0, with the same result.
* **Proof**: test "INAV fault 5". Linux version: broken after 8 s of turns and pauses with 0.05 deg/s noise. Board version: never in 200 s with noise; at the first movement after exact zeros.
* **Effect**: none on INAV for Linux today, because the filter is off. On a real board a working gyro has noise, so it needs a stuck sensor.
* **Why nobody noticed**: a comment took the place of a search, and there is no test.
* **Here**: `RateKalman` limits the variance to 0 and starts again when the result is not a number.
* **Fix for INAV**: `sqrtf(MAX(axisVar, 0.0f))`, a check of the gain, and the filter back on for Linux.

## 6. A ground station can end or freeze INAV on Linux
* **Should**: a lost connection has no effect on the flight code.
* **Does**: `tcpWritBuf()` (`drivers/serial_tcp.c`) calls `send(…, 0)` on a socket that waits. If the other side vanished, Linux ends the program (SIGPIPE). If it is there and does not read, the only thread waits for it.
* **Proof**: `test/ground_link.py`. Without our change: ended at the 24th broken connection; after 15 s with a silent client the program used no processor time any more.
* **Effect**: none in a desktop simulator but a restart. On an aircraft: motors off.
* **Why nobody noticed**: INAV's Linux build is made for the simulator.
* **Here**: `send` never waits and never signals ([SPEC-IR-12]).
* **Fix for INAV**: `send(…, MSG_DONTWAIT | MSG_NOSIGNAL)`.

## 7. A broken battery wire gives full throttle
* **Should**: with `THR_VBAT_COMP` on, the throttle rises a little as the battery voltage falls.
* **Does**: `calculateThrottleCompensationFactor()` (`sensors/battery.c`) divides the full voltage by the measured one and has no limit. When the measurement fails in flight, the voltage goes to 0 and `flight/mixer.c` cuts the result only at full throttle.
* **Proof**: flight `battery_comp` with our guard taken out, 2026-12-27: motor command 2047 and 777 m of climb in position hold. With the guard: 0.15 m. The test passes with the guard, so it does **not** notice when INAV is corrected.
* **Effect**: a fly-away. Only with the option on (off by default) and a current sensor.
* **Why nobody noticed**: it takes a broken wire in flight. How long INAV has had it was not looked up, nor whether the branch `maintenance-10.x` still has it.
* **Here**: no compensation without a battery reading ([SPEC-IR-31]).
* **Fix for INAV**: return 1 while `batteryState == BATTERY_NOT_PRESENT` or the voltage is 0; and a limit.

## 8. After a calm flight INAV does not notice the landing
* **Should**: after a return home or an automatic landing the motors stop.
* **Does**: `updateLandingStatus()` looks for a landing only after `isMulticopterFlying()` was true once: throttle above hover and an average turn rate above 7 deg/s. A calm hover does not reach that. The aircraft stands on the ground with its motors on.
* **Proof**: flight `calm_landing`, first half. The second half turns once with the yaw stick and disarms.
* **Effect**: running propellers after a landing that the pilot believes finished. On purpose in part: it keeps INAV from disarming before take-off. Wind makes it rare outdoors.
* **Here**: INAV's code; the pilot switches off ([SPEC-IR-33]).
* **Fix for INAV**: also call it a flight when it was well above the take-off height for some seconds.

## Tests in INAV and Betaflight (counted 2026-12-27)
| | Test files built | Test cases | Switched off (`.cc.txt`) |
| :--- | ---: | ---: | ---: |
| INAV 9.1.1 | 13 | 47 | 21 files, 81 cases |
| Betaflight 2026.12.2 | 106 | 1,398 | not counted |

INAV's automatic checks do run the 47. None of them names a filter function; Betaflight has test files for its filters and its notches.
