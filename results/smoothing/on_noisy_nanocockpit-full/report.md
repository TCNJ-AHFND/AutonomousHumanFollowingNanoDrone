# Simulation results

Generated 2026-10-30 13:10 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing on; box noise 0.03, outliers 0.05.

## Camera: nanocockpit-full (320x320, 87 deg, grayscale)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk_follow | 99.3 | 0.0 | 0 | 0 | 2.54 | 0.98 | 0.51 | 100.0 | 99.3 | [1] | ACQUIRED 1 |
| cross | 90.7 | 7.3 | 0 | 1 | 3.42 | 2.21 | 0.67 | 99.2 | 98.6 | [1] | ACQUIRED 1 |
| turn | 98.6 | 0.0 | 0 | 0 | 3.06 | 0.5 | 0.4 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| leave_view | 85.4 | 8.4 | 0 | 0 | 4.39 | 0.8 | 0.88 | 99.5 | 98.0 | [1, 11] | ACQUIRED 2, LOST 4, REACQUIRED 5 |
| range | 37.9 | 4.7 | 0 | 0 | 3.29 | -0.2 | 0.51 | 100.0 | 100.0 | [1] | ACQUIRED 1, LOST 1 |
| two_people | 98.0 | 1.0 | 0 | 0 | 2.63 | 1.97 | 0.24 | 100.0 | 98.5 | [1] | ACQUIRED 1 |
| walls_only | None | None | 0 | 0 | None | None | None | None | None | [] |  |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| walk_follow | 2.18 | 0.36 | 0.73 | 0.01 | 8 |
| cross | 1.77 | 0.35 | 2.39 | 0.03 | 4 |
| turn | 2.15 | 0.26 | 0.49 | 0.01 | 5 |
| leave_view | 2.39 | 0.44 | 3.38 | 0.03 | 1 |
| range | 1.52 | 0.28 | 0.09 | 0.02 | 0 |
| two_people | 1.57 | 0.19 | 0.33 | 0.02 | 4 |
| walls_only | None | None | None | None | None |

**walk_follow:** mean |distance - 1.5 m| while tracking 0.54 m, closest 1.55 m.

**leave_view: target out of view / hidden**

| at (s) | gone (s) | tracked again after (s) | same id |
|---|---|---|---|
| 2.2 | 0.4 | 0.2 | True |
| 3.5 | 0.4 | 0.0 | True |
| 4.8 | 0.4 | 0.1 | True |
| 8.5 | 2.1 | 0.2 | True |
| 14.2 | 0.4 | 0.2 | True |
| 15.5 | 6.6 | 0.2 | False |
| 23.0 | 0.4 | 0.1 | True |
| 28.7 | 1.7 | 0.3 | True |
| 33.6 | 1.8 | 0.6 | True |

**cross: by angular speed of the person (deg/s)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 76 | 98.7 | 2.23 | 3.42 |
| 1-10 | 2 | 100.0 | 5.44 | 5.44 |
| 10-20 | 44 | 88.6 | 2.38 | 3.7 |
| 20-30 | 15 | 80.0 | 2.33 | 2.9 |
| 30-45 | 13 | 69.2 | 0.35 | 2.44 |
| 45-1000 | 0 | None | None | None |

**turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 20 | 90.0 | 1.16 | 3.78 |
| 1-2 | 60 | 100.0 | 1.28 | 2.73 |
| 2-3 | 20 | 100.0 | -2.41 | 2.41 |
| 3-4 | 41 | 100.0 | 0.49 | 3.54 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | 0.5 | 4.19 |
| 2-4 | 41 | 100.0 | -1.11 | 2.38 |
| 4-6 | 40 | 100.0 | 0.82 | 3.51 |
| 6-8 | 40 | 82.5 | -0.82 | 3.48 |
| 8-10 | 39 | 0.0 | None | None |
| 10-12 | 40 | 0.0 | None | None |
| 12-14 | 40 | 0.0 | None | None |
| 14-16 | 40 | 0.0 | None | None |
| 16-18 | 40 | 0.0 | None | None |
| 18-20 | 40 | 0.0 | None | None |
