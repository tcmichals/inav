# The gyro filters: how they work and why these

Code: `src/gyro_filters.hpp`, `src/steady_notch.hpp`. Requirements: [SPEC-IR-07] to [SPEC-IR-09]. Tests: `test/unit/gyro_filters_test.cpp`.

## What happens to a gyro sample
| Step | From | Default | Why |
| :--- | :--- | :--- | :--- |
| Average of the IMU packets since the last control step, low pass 250 Hz | INAV's C code | on | not converted yet |
| Lulu: takes out single spikes | INAV, C++ | off | as INAV |
| Main low pass 60 Hz, or following the throttle | INAV, C++ | on | as INAV |
| Three notches per axis that follow the vibration | **Betaflight's method, C++** | on, 30 to 500 Hz, Q 2.6 | see below |

How the notches find the vibration (Betaflight's method): the newest sample replaces the oldest in a 72-sample spectrum. The three strongest peaks
are taken. A peak below twice the noise is ignored. The exact frequency comes from a parabola through the peak and its neighbours. The notch moves
fast to a strong peak and slowly to a weak one. One axis is done in four steps, so no sample waits for the whole search.

`INAV_FILTERS=inav|cpp|check` and `INAV_NOTCH=off|inav|betaflight` choose at start.

## Why not INAV's notches
Test signal: a known turn plus known vibration and noise, 60 Hz low pass in front, 2 kHz. The number is the distance of the filtered gyro from the
turn alone (deg/s rms, smaller is better). The delay of the filters is part of it.

| Vibration | no notch | INAV | Betaflight's defaults | chosen |
| :--- | ---: | ---: | ---: | ---: |
| one at 160 Hz | 7.07 | 2.56 | 1.62 | 1.69 |
| one, weak | 1.67 | 2.08 | 1.44 | 1.79 |
| three | 7.63 | 2.28 | 1.84 | 1.66 |
| three, noisy | 7.67 | 2.50 | 1.97 | 1.82 |
| three, moving 40 Hz up and down | 7.93 | 2.28 | 5.21 | 1.73 |
| moving, noisy | 7.97 | 2.45 | 5.31 | 1.90 |
| slow propellers, 80 Hz | 10.86 | 3.00 | 9.95 | 2.01 |
| low, 45 Hz | 16.47 | 15.80 | 16.38 | 3.40 |
| low, 55 Hz | 15.07 | 12.38 | 14.92 | 1.88 |
| low, 65 Hz | 13.77 | 2.99 | 13.65 | 2.46 |
| only noise | 1.45 | 2.23 | 1.63 | 2.03 |
| no vibration | 1.18 | 1.82 | 1.40 | 1.75 |

* Neither project's own settings are best everywhere. Betaflight's start at 100 Hz and are narrow (Q 3), because it expects an RPM filter to do most of
  the work. The chosen settings are Betaflight's method, from 30 Hz, with a width between the two.
* Without vibration every notch only costs: "no notch" is best in the last two lines.
* The settings were chosen on these signals, so the table is not an independent proof. **No real flight data yet.** With a log from the aircraft the
  same test runs on it (`GYRO_RECORDING`), and the settings are checked again.

## Low vibration: the first settings were blind below 70 Hz
Until 2026-12-27 the search went from 50 to 600 Hz. The upper limit decides how fine the spectrum is: steps of 28 Hz. A peak needs a neighbour on both
sides, so nothing below about 70 Hz was found. A second look found it: with 100 deg/s at 55 Hz the simulated aircraft climbed 117 m in 20 s, because
the motors swing between full and nothing. With an upper limit of 500 Hz the steps are 14 Hz.

Position hold in the simulator, 13 frequencies from 35 to 250 Hz, 100 deg/s and 0.5 g:

| Notches | Holds | Climbs away |
| :--- | :--- | :--- |
| chosen | all, 35 to 250 Hz | none |
| the first settings | 70 Hz and more | 35 to 65 Hz |
| INAV's (six frequencies tried) | 55 Hz and more | 35 and 45 Hz |
| none (six tried) | none | all; holds with 50 deg/s |

Up to 50 deg/s every version holds, also without notches. A real airframe at 100 deg/s has something loose: the first log is checked for it.

## Why the Kalman filter is off
INAV has it on by default on real boards and leaves it out on Linux (`INAV_ISSUES.md` 5). Same kind of test: 160 and 320 Hz vibration, the aircraft
follows the stick 30 ms late, 20 s each. Distance from the true turn, deg/s rms:

| | chosen | with Kalman 100 | with Kalman 300 | INAV's notches, Kalman 100 |
| :--- | ---: | ---: | ---: | ---: |
| calm, clean | 0.07 | 0.07 | 0.07 | 0.07 |
| calm, vibration | 0.26 | 0.26 | 0.26 | 1.49 |
| turning, clean | 1.90 | 2.07 | 1.98 | 1.96 |
| turning, vibration | 1.61 | 1.78 | 1.69 | 2.46 |
| fast turning | 6.36 | 7.93 | 7.19 | 9.41 |
| gusts, no stick | 2.73 | 2.97 | 2.84 | 3.84 |
| gusts and turning | 3.16 | 3.99 | 3.60 | 4.88 |
| very noisy | 2.38 | 2.42 | 2.39 | 2.89 |

It adds delay in turns and takes out almost nothing that the low pass and the notches left. Betaflight has no such filter on the gyro.

## How we know the C++ is right
| Check | Result |
| :--- | :--- |
| INAV's method, ours against INAV's original C files, 10 settings, two with the Kalman filter, 20 s each | identical, bit for bit, with INAV's FFT; under 0.5 deg/s with ours after the first second |
| Our FFT against INAV's (ARM's library) | within 0.01 for signals of 100 |
| Betaflight's method, ours against its original C files, 6 settings, one of them the chosen one, 2 to 8 kHz | identical, bit for bit, with Betaflight's sine |
| The same with the exact sine we use | up to 11 deg/s apart, in at most 1.5 % of the samples: a weak peak is taken once and not the other time |
| In flight: INAV's C and our C++ on the same samples | identical (notches off, INAV's Linux build has none) |
| Extreme input: full scale back and forth, stuck, a step, then nothing | INAV's method identical; the chosen one stays finite and returns to zero |
| A recorded flight, replayed through both | identical |

Not checked: the A7Z, a real gyro, other compilers.
