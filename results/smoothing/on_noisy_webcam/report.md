# Simulation results

Generated 2026-10-30 13:05 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing on; box noise 0.03, outliers 0.05.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk_follow | 99.3 | 0.0 | 0 | 0 | 3.07 | 1.5 | 0.67 | 100.0 | 95.4 | [1] | ACQUIRED 1 |
| cross | 97.4 | 1.3 | 0 | 0 | 2.68 | 0.09 | 0.45 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| turn | 97.9 | 0.7 | 0 | 0 | 2.3 | 1.02 | 0.37 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| leave_view | 88.8 | 6.5 | 0 | 0 | 3.09 | 0.15 | 0.73 | 98.9 | 99.5 | [1, 5] | ACQUIRED 2, LOST 4, REACQUIRED 4 |
| range | 67.8 | 5.2 | 0 | 0 | 2.18 | -1.04 | 0.45 | 100.0 | 100.0 | [1] | ACQUIRED 1, LOST 1 |
| two_people | 98.0 | 1.0 | 0 | 1 | 2.37 | -0.71 | 0.34 | None | 99.5 | [1] | ACQUIRED 1 |
| walls_only | None | None | 0 | 0 | None | None | None | None | None | [] |  |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| walk_follow | 2.09 | 0.51 | 0.85 | 0.02 | 12 |
| cross | 1.82 | 0.36 | 2.38 | 0.02 | 8 |
| turn | 1.91 | 0.34 | 0.52 | 0.02 | 9 |
| leave_view | 2.27 | 1.11 | 2.84 | 0.03 | 17 |
| range | 1.12 | 0.25 | 0.26 | 0.02 | 5 |
| two_people | 2.08 | 0.29 | 0.4 | 0.02 | 10 |
| walls_only | None | None | None | None | None |

**walk_follow:** mean |distance - 1.5 m| while tracking 0.56 m, closest 1.42 m.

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
| 0-1 | 76 | 98.7 | 0.13 | 2.96 |
| 1-10 | 2 | 100.0 | 0.11 | 1.37 |
| 10-20 | 44 | 97.7 | -0.11 | 2.62 |
| 20-30 | 15 | 100.0 | -0.34 | 2.48 |
| 30-45 | 13 | 92.3 | 1.12 | 1.65 |
| 45-1000 | 0 | None | None | None |

**turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 20 | 90.0 | 2.2 | 3.19 |
| 1-2 | 60 | 100.0 | 1.88 | 2.17 |
| 2-3 | 20 | 95.0 | -1.57 | 1.82 |
| 3-4 | 41 | 100.0 | 0.43 | 2.32 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | 0.17 | 1.91 |
| 2-4 | 41 | 100.0 | -0.91 | 1.53 |
| 4-6 | 40 | 100.0 | -0.76 | 1.82 |
| 6-8 | 40 | 100.0 | -0.85 | 1.81 |
| 8-10 | 39 | 100.0 | -0.92 | 3.47 |
| 10-12 | 40 | 100.0 | 0.18 | 0.91 |
| 12-14 | 40 | 82.5 | -3.51 | 3.96 |
| 14-16 | 40 | 2.5 | -1.23 | 1.23 |
| 16-18 | 40 | 0.0 | None | None |
| 18-20 | 40 | 0.0 | None | None |
