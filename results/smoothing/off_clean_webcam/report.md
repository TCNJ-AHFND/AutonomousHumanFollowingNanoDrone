# Simulation results

Generated 2026-10-30 13:03 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing off; box noise 0.0, outliers 0.0.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk_follow | 99.3 | 0.0 | 0 | 0 | 0.58 | -0.58 | 0.07 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| cross | 97.4 | 1.3 | 0 | 0 | 0.95 | -0.92 | 0.04 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| turn | 97.9 | 0.7 | 0 | 0 | 0.53 | -0.53 | 0.04 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| leave_view | 88.8 | 6.5 | 0 | 0 | 0.73 | -0.71 | 0.34 | 100.0 | 100.0 | [1, 5] | ACQUIRED 2, LOST 4, REACQUIRED 4 |
| range | 67.8 | 5.2 | 0 | 0 | 1.56 | -1.53 | 0.38 | 100.0 | 100.0 | [1] | ACQUIRED 1, LOST 1 |
| two_people | 98.0 | 1.0 | 0 | 0 | 1.22 | -1.22 | 0.05 | None | 100.0 | [1] | ACQUIRED 1 |
| walls_only | None | None | 0 | 0 | None | None | None | None | None | [] |  |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| walk_follow | 0.26 | 0.08 | 2.0 | 0.04 | 0 |
| cross | 0.79 | 0.06 | 3.48 | 0.07 | 0 |
| turn | 0.23 | 0.06 | 0.54 | 0.06 | 0 |
| leave_view | 0.36 | 0.26 | 5.99 | 0.11 | 0 |
| range | 0.69 | 0.06 | 0.0 | 0.07 | 0 |
| two_people | 0.13 | 0.06 | 0.62 | 0.05 | 0 |
| walls_only | None | None | None | None | None |

**walk_follow:** mean |distance - 1.5 m| while tracking 0.59 m, closest 1.87 m.

**leave_view: target out of view / hidden**

| at (s) | gone (s) | tracked again after (s) | same id |
|---|---|---|---|
| 2.2 | 0.4 | 0.0 | True |
| 3.1 | 1.2 | 0.1 | True |
| 4.8 | 0.4 | 0.0 | True |
| 8.1 | 2.9 | 0.1 | True |
| 14.2 | 0.4 | 0.0 | True |
| 15.1 | 7.4 | 0.1 | False |
| 23.0 | 0.4 | 0.0 | True |
| 28.7 | 1.7 | 0.3 | True |
| 33.6 | 1.8 | 0.3 | True |

**cross: by angular speed of the person (deg/s)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 76 | 98.7 | -0.96 | 0.96 |
| 1-10 | 2 | 100.0 | -1.13 | 1.13 |
| 10-20 | 44 | 97.7 | -0.93 | 1.03 |
| 20-30 | 15 | 100.0 | -0.71 | 0.73 |
| 30-45 | 13 | 92.3 | -0.84 | 0.89 |
| 45-1000 | 0 | None | None | None |

**turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 20 | 90.0 | -0.27 | 0.27 |
| 1-2 | 60 | 100.0 | -0.44 | 0.44 |
| 2-3 | 20 | 95.0 | -0.44 | 0.44 |
| 3-4 | 41 | 100.0 | -0.8 | 0.8 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | -0.4 | 0.4 |
| 2-4 | 41 | 100.0 | -0.74 | 0.74 |
| 4-6 | 40 | 100.0 | -0.84 | 0.84 |
| 6-8 | 40 | 100.0 | -1.34 | 1.39 |
| 8-10 | 39 | 100.0 | -1.79 | 1.79 |
| 10-12 | 40 | 100.0 | -0.71 | 0.8 |
| 12-14 | 40 | 82.5 | -4.24 | 4.24 |
| 14-16 | 40 | 2.5 | -4.32 | 4.32 |
| 16-18 | 40 | 0.0 | None | None |
| 18-20 | 40 | 0.0 | None | None |
