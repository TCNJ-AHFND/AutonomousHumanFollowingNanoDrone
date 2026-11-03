# Simulation results

Generated 2026-10-30 13:34 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing on; box noise 0.0, outliers 0.0.

## Camera: webcam-hd (1280x720, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| hallway | 99.7 | 0.0 | 0 | 0 | 1.76 | -0.12 | 0.09 | 100.0 | 100.0 | [1] | ACQUIRED 1 |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| hallway | 0.26 | 0.08 | 0.06 | 0.01 | 0 |

**hallway: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 0 | None | None | None |
| 2-4 | 56 | 96.4 | 7.57 | 9.21 |
| 4-6 | 26 | 100.0 | -2.11 | 2.11 |
| 6-8 | 26 | 100.0 | -2.25 | 2.25 |
| 8-10 | 25 | 100.0 | -1.69 | 1.69 |
| 10-12 | 51 | 100.0 | -1.27 | 1.45 |
| 12-14 | 51 | 100.0 | -0.9 | 1.14 |
| 14-16 | 49 | 100.0 | -0.8 | 1.28 |
| 16-18 | 51 | 100.0 | -0.65 | 1.41 |
| 18-20 | 50 | 100.0 | -0.51 | 0.96 |
| 20-22 | 51 | 100.0 | -0.53 | 0.56 |
| 22-24 | 49 | 100.0 | -0.41 | 0.61 |
| 24-26 | 49 | 100.0 | -0.54 | 0.58 |
| 26-28 | 48 | 100.0 | -0.62 | 0.86 |
| 28-30 | 49 | 100.0 | -0.25 | 1.15 |
