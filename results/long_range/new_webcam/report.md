# Simulation results

Generated 2026-10-30 13:32 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing on; box noise 0.0, outliers 0.0.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| hallway | 48.1 | 2.6 | 0 | 0 | 1.82 | -1.47 | 0.08 | 100.0 | 100.0 | [1, 2] | ACQUIRED 2, LOST 1 |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| hallway | 0.25 | 0.02 | 0.01 | 0.01 | 0 |

**hallway: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 0 | None | None | None |
| 2-4 | 56 | 96.4 | -1.82 | 1.82 |
| 4-6 | 26 | 100.0 | -2.62 | 2.62 |
| 6-8 | 26 | 100.0 | -2.11 | 2.11 |
| 8-10 | 25 | 100.0 | -2.27 | 2.27 |
| 10-12 | 51 | 100.0 | -0.43 | 1.49 |
| 12-14 | 51 | 96.1 | -0.59 | 1.55 |
| 14-16 | 49 | 51.0 | -2.3 | 2.3 |
| 16-18 | 51 | 51.0 | -2.68 | 2.68 |
| 18-20 | 50 | 52.0 | -0.55 | 0.75 |
| 20-22 | 51 | 19.6 | 0.25 | 0.25 |
| 22-24 | 49 | 0.0 | None | None |
| 24-26 | 49 | 0.0 | None | None |
| 26-28 | 48 | 0.0 | None | None |
| 28-30 | 49 | 0.0 | None | None |
