# Betaflight 2026.12.2 against INAV 9.1.1

Read from the code on 2026-12-26: Betaflight `f2dcc029b93038e3bb7db1f6add578cea8463cbb`, INAV `940b9281bbefb06b85d442ac5b456c81ae8672c9`.
Nothing here has been flown. The vibration notches were measured on test signals (`GYRO_FILTERS.md`); the rest is read from the code. Delays are calculated from the default filters: 1 / (2 pi f) for each PT1 stage.

## The main difference: how old the gyro value is when the control loop uses it

| Default gyro low-pass | INAV | Betaflight |
| :--- | :--- | :--- |
| Filters | PT1 250 Hz, PT1 60 Hz | PT1 250 to 500 Hz (rises with throttle), PT1 500 Hz |
| Delay | 3.3 ms | 1.0 ms at low throttle, 0.6 ms at full |
| Motor noise removed by | the 60 Hz low-pass and the dynamic notch | the RPM filter (needs motor speed), the dynamic notch |

INAV has an RPM filter too, but it is off by default and gets motor speed from a separate ESC serial wire. Without motor speed, the 60 Hz
low-pass can not be raised safely. Our FPGA can already read motor speed from the motor wire (bidirectional DShot, tested in simulation only).

The D-term filters are about equal: INAV one biquad at 110 Hz, 2.1 ms (its setting says PT2, `INAV_ISSUES.md` 1); Betaflight PT1 75 to 150 Hz and PT1 150 Hz, 3.2 to 2.1 ms.

## Attitude (roll, pitch, heading from gyro, accelerometer, compass, GPS): keep INAV's

Both use the same method, a Mahony filter. Read from `imuMahonyAHRSupdate()` in both, not measured.

| | INAV | Betaflight |
| :--- | :--- | :--- |
| Turning the attitude by the gyro | sine and cosine, or a series for small angles | first-order step |
| Accelerometer trust | a weight | used or not used (within 20 % of 1 g) |
| Heading without a compass | GPS course, wind estimate, GPS acceleration | GPS course |
| After a crash or a move while disarmed | not compared | 100 times the normal gain for a short time, so it levels quickly |

## Feature by feature

| Feature | INAV | Betaflight | Take it? |
| :--- | :--- | :--- | :--- |
| Vibration notches | takes the three highest peaks, noise too | ignores noise, exact frequency | **done**: Betaflight's method, wider and from 50 Hz (`GYRO_FILTERS.md`) |
| Motor speed for the RPM filter | ESC serial wire, 1 harmonic | motor wire, 3 harmonics, fades out at low speed | **1st**: give our FPGA's motor speed to INAV's own filter |
| Lighter gyro low-pass | setting | default | **2nd**: a setting, after 1 works and a flight log shows low noise |
| Thrust linearization | none | about 10 lines in the mixer | **3rd**: small, and the simulator can show the gain |
| Feedforward | from the change of the wanted rate, one smoothing filter | from the stick, with boost, jitter reduction and a limit near full stick | 4th: matters for manual flying, little for navigation |
| Dynamic idle | none | keeps the slowest motor above a set speed; needs motor speed | later |
| Battery sag compensation | on the throttle | on the motor output | later |
| Anti-gravity | raises I | raises I and P | later |
| D-boost / D-max, I-term relax, throttle PID attenuation | yes | yes | no: INAV has them |
| Position hold, return home, waypoints, failsafe | long-standing | newer | no: INAV is the base |
