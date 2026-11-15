# Simulation results

Generated 2026-10-30 13:12 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing off; box noise 0.03, outliers 0.05.

## Camera: nanocockpit-full (320x320, 87 deg, grayscale)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk_follow | 99.3 | 0.0 | 0 | 0 | 5.03 | 1.58 | 0.81 | 100.0 | 95.3 | [1] | ACQUIRED 1 |
| cross | 91.4 | 7.3 | 0 | 0 | 5.82 | 2.98 | 0.37 | 100.0 | 94.9 | [1] | ACQUIRED 1 |
| turn | 98.6 | 0.0 | 0 | 0 | 6.24 | 1.36 | 0.56 | 100.0 | 92.8 | [1] | ACQUIRED 1 |
| leave_view | 85.4 | 8.4 | 0 | 0 | 5.22 | 1.16 | 0.66 | 100.0 | 94.9 | [1, 11] | ACQUIRED 2, LOST 4, REACQUIRED 5 |
| range | 37.9 | 4.7 | 0 | 0 | 4.92 | 1.64 | 0.75 | 100.0 | 95.7 | [1] | ACQUIRED 1, LOST 1 |
| two_people | 26.4 | 7.5 | 96 | 1 | 6.72 | 3.96 | 0.46 | 100.0 | 32.9 | [1] | ACQUIRED 2, LOST 1 |
| walls_only | None | None | 0 | 0 | None | None | None | None | None | [] |  |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| walk_follow | 13.99 | 1.46 | 3.09 | 0.08 | 0 |
| cross | 16.76 | 0.68 | 3.64 | 0.12 | 0 |
| turn | 17.68 | 0.98 | 1.07 | 0.03 | 0 |
| leave_view | 12.79 | 1.01 | 7.34 | 0.1 | 0 |
| range | 10.94 | 1.07 | 0.9 | 0.05 | 0 |
| two_people | 17.22 | 0.76 | 3.1 | 0.05 | 0 |
| walls_only | None | None | None | None | None |

**walk_follow:** mean |distance - 1.5 m| while tracking 0.55 m, closest 1.5 m.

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
| 0-1 | 76 | 98.7 | 2.37 | 5.68 |
| 1-10 | 2 | 100.0 | 0.32 | 0.32 |
| 10-20 | 44 | 88.6 | 5.08 | 8.05 |
| 20-30 | 15 | 80.0 | 2.42 | 2.98 |
| 30-45 | 13 | 76.9 | 0.59 | 2.74 |
| 45-1000 | 0 | None | None | None |

**turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 20 | 90.0 | 1.89 | 8.58 |
| 1-2 | 60 | 100.0 | 2.57 | 6.07 |
| 2-3 | 20 | 100.0 | -2.57 | 3.72 |
| 3-4 | 41 | 100.0 | 1.28 | 6.68 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | 3.68 | 5.35 |
| 2-4 | 41 | 100.0 | 1.67 | 4.38 |
| 4-6 | 40 | 100.0 | 1.29 | 5.18 |
| 6-8 | 40 | 82.5 | 0.28 | 4.92 |
| 8-10 | 39 | 0.0 | None | None |
| 10-12 | 40 | 0.0 | None | None |
| 12-14 | 40 | 0.0 | None | None |
| 14-16 | 40 | 0.0 | None | None |
| 16-18 | 40 | 0.0 | None | None |
| 18-20 | 40 | 0.0 | None | None |
