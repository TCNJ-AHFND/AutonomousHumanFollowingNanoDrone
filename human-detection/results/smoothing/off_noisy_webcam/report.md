# Simulation results

Generated 2026-10-30 13:07 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing off; box noise 0.03, outliers 0.05.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk_follow | 99.3 | 0.0 | 0 | 0 | 5.82 | 2.75 | 0.83 | 100.0 | 92.9 | [1] | ACQUIRED 1 |
| cross | 97.4 | 1.3 | 0 | 0 | 5.93 | 1.81 | 0.38 | 100.0 | 94.6 | [1] | ACQUIRED 1 |
| turn | 97.9 | 0.7 | 0 | 0 | 6.05 | 2.94 | 0.52 | 100.0 | 92.8 | [1] | ACQUIRED 1 |
| leave_view | 88.8 | 6.5 | 0 | 0 | 6.36 | 2.93 | 0.66 | 99.4 | 92.1 | [1, 5] | ACQUIRED 2, LOST 4, REACQUIRED 4 |
| range | 67.8 | 5.2 | 0 | 0 | 5.72 | 1.31 | 0.56 | 100.0 | 94.9 | [1] | ACQUIRED 1, LOST 1 |
| two_people | 98.0 | 1.0 | 0 | 1 | 5.33 | 0.9 | 0.48 | None | 95.4 | [1] | ACQUIRED 1 |
| walls_only | None | None | 0 | 0 | None | None | None | None | None | [] |  |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| walk_follow | 13.47 | 1.28 | 3.02 | 0.11 | 0 |
| cross | 15.96 | 0.68 | 3.57 | 0.07 | 0 |
| turn | 18.11 | 0.92 | 0.86 | 0.06 | 0 |
| leave_view | 15.04 | 1.0 | 6.05 | 0.11 | 0 |
| range | 11.33 | 0.63 | 1.12 | 0.09 | 0 |
| two_people | 14.57 | 0.79 | 1.5 | 0.05 | 0 |
| walls_only | None | None | None | None | None |

**walk_follow:** mean |distance - 1.5 m| while tracking 0.59 m, closest 1.47 m.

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
| 0-1 | 76 | 98.7 | 0.96 | 5.76 |
| 1-10 | 2 | 100.0 | -0.32 | 2.36 |
| 10-20 | 44 | 97.7 | 3.48 | 7.46 |
| 20-30 | 15 | 100.0 | -0.98 | 2.58 |
| 30-45 | 13 | 92.3 | 4.93 | 6.23 |
| 45-1000 | 0 | None | None | None |

**turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 20 | 90.0 | 5.3 | 7.72 |
| 1-2 | 60 | 100.0 | 3.46 | 5.73 |
| 2-3 | 20 | 95.0 | 0.25 | 5.54 |
| 3-4 | 41 | 100.0 | 2.4 | 6.02 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | 28.95 | 28.95 |
| 2-4 | 41 | 100.0 | 0.23 | 3.31 |
| 4-6 | 40 | 100.0 | 1.66 | 4.93 |
| 6-8 | 40 | 100.0 | 0.11 | 4.69 |
| 8-10 | 39 | 100.0 | 0.91 | 5.52 |
| 10-12 | 40 | 100.0 | 0.5 | 3.89 |
| 12-14 | 40 | 82.5 | -1.53 | 7.88 |
| 14-16 | 40 | 2.5 | -0.23 | 0.23 |
| 16-18 | 40 | 0.0 | None | None |
| 18-20 | 40 | 0.0 | None | None |
