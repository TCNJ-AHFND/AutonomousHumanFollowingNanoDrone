# Distance test: simulator (webcam)

112 frames at 7 distances. Error = estimate - measured.

| measured (m) | frames | mean estimate (m) | std (m) | error (m) | error % | after calibration % (left-out) |
|---|---|---|---|---|---|---|
| 2 | 16 | 1.99 | 0.001 | -0.01 | -0.6 | +1.4 |
| 3 | 16 | 2.99 | 0.001 | -0.01 | -0.2 | +1.8 |
| 4 | 16 | 3.97 | 0.002 | -0.03 | -0.8 | +1.2 |
| 6 | 16 | 6.01 | 0.005 | +0.01 | +0.2 | +2.4 |
| 8 | 16 | 7.74 | 0.010 | -0.26 | -3.2 | -1.5 |
| 10 | 16 | 9.90 | 0.013 | -0.10 | -1.0 | +1.3 |
| 12 | 16 | 11.65 | 0.017 | -0.35 | -2.9 | -1.6 |

- Mean absolute error: **1.3 %** of the distance.
- After calibration (scale 1.020, tested on left-out distances): **1.6 %**.
- Calibrated field of view: **68.9 deg** (was 70.0); use `--hfov 68.9`. Equivalent: the person's effective height is 1.73 m.
