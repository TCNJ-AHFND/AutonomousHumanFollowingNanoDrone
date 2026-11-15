# Simulation results

Generated 2026-10-30 13:32 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing on; box noise 0.0, outliers 0.0.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| hallway | 35.7 | 6.1 | 0 | 0 | 2.58 | -2.26 | 0.08 | 100.0 | 100.0 | [1, 2] | ACQUIRED 2, LOST 1 |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| hallway | 0.33 | 0.02 | 0.01 | 0.02 | 0 |

**hallway: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 0 | None | None | None |
| 2-4 | 56 | 96.4 | -1.82 | 1.82 |
| 4-6 | 26 | 100.0 | -2.62 | 2.62 |
| 6-8 | 26 | 100.0 | -2.11 | 2.11 |
| 8-10 | 25 | 100.0 | -3.58 | 3.58 |
| 10-12 | 51 | 100.0 | -1.1 | 1.99 |
| 12-14 | 51 | 84.3 | -4.12 | 4.12 |
| 14-16 | 49 | 16.3 | 0.88 | 1.93 |
| 16-18 | 51 | 5.9 | 1.17 | 1.17 |
| 18-20 | 50 | 0.0 | None | None |
| 20-22 | 51 | 0.0 | None | None |
| 22-24 | 49 | 0.0 | None | None |
| 24-26 | 49 | 0.0 | None | None |
| 26-28 | 48 | 0.0 | None | None |
| 28-30 | 49 | 0.0 | None | None |
