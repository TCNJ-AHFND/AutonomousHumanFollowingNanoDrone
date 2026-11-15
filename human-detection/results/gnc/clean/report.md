# Simulation results

Generated 2026-10-30 14:54 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing on; box noise 0.0, outliers 0.0.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk_follow | 99.3 | 0.0 | 0 | 0 | 0.51 | -0.46 | 0.07 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| cross | 98.7 | 0.0 | 0 | 0 | 1.11 | -0.94 | 0.08 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| turn | 97.9 | 0.7 | 0 | 0 | 0.53 | -0.53 | 0.04 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| leave_view | 90.2 | 5.1 | 0 | 2 | 1.11 | -1.0 | 0.4 | 100.0 | 100.0 | [1, 5] | ACQUIRED 2, LOST 4, REACQUIRED 4 |
| range | 99.5 | 0.0 | 0 | 0 | 0.75 | -0.7 | 0.28 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| two_people | 99.0 | 0.0 | 0 | 0 | 1.22 | -1.22 | 0.05 | None | 100.0 | [1] | ACQUIRED 1 |
| hallway | 47.7 | 2.3 | 0 | 0 | 0.82 | -0.63 | 0.06 | 100.0 | 100.0 | [1, 2] | ACQUIRED 2, LOST 1 |
| walls_only | None | None | 0 | 0 | None | None | None | None | None | [] |  |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| walk_follow | 0.16 | 0.05 | 0.6 | 0.02 | 0 |
| cross | 0.37 | 0.13 | 2.36 | 0.01 | 0 |
| turn | 0.09 | 0.05 | 0.45 | 0.02 | 0 |
| leave_view | 0.36 | 0.28 | 2.8 | 0.03 | 2 |
| range | 0.18 | 0.04 | 0.03 | 0.01 | 0 |
| two_people | 0.04 | 0.07 | 0.24 | 0.01 | 2 |
| hallway | 0.22 | 0.05 | 0.02 | 0.01 | 0 |
| walls_only | None | None | None | None | None |

**GNC target error vs ground truth** (body frame; ellipse columns: share of true positions inside the reported 68 % / 95 % uncertainty ellipses, ideal 68 / 95)

| scenario | position RMSE m | yaw error deg | relative velocity RMSE m/s | inside 68 % ellipse | inside 95 % ellipse |
|---|---|---|---|---|---|
| walk_follow | 0.01 | 0.07 | 0.06 | 100.0 | 100.0 |
| cross | 0.06 | 0.08 | 0.33 | 98.7 | 100.0 |
| turn | 0.02 | 0.04 | 0.04 | 100.0 | 100.0 |
| leave_view | 0.06 | 0.43 | 0.45 | 92.9 | 97.5 |
| range | 0.12 | 0.09 | 0.09 | 95.6 | 100.0 |
| two_people | 0.04 | 0.05 | 0.03 | 99.5 | 100.0 |
| hallway | 0.13 | 0.06 | 0.16 | 100.0 | 100.0 |
| walls_only | None | None | None | None | None |

**walk_follow:** mean |distance - 1.5 m| while tracking 0.59 m, closest 1.8 m.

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
| 0-1 | 76 | 98.7 | -0.82 | 0.83 |
| 1-10 | 2 | 100.0 | -0.87 | 0.87 |
| 10-20 | 44 | 100.0 | -1.04 | 1.21 |
| 20-30 | 15 | 100.0 | -1.09 | 1.44 |
| 30-45 | 13 | 100.0 | -1.08 | 1.98 |
| 45-1000 | 0 | None | None | None |

**turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 20 | 90.0 | -0.26 | 0.26 |
| 1-2 | 60 | 100.0 | -0.44 | 0.44 |
| 2-3 | 20 | 95.0 | -0.46 | 0.46 |
| 3-4 | 41 | 100.0 | -0.79 | 0.79 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | -0.4 | 0.4 |
| 2-4 | 41 | 100.0 | -0.8 | 0.8 |
| 4-6 | 40 | 100.0 | -0.83 | 0.83 |
| 6-8 | 40 | 100.0 | -1.28 | 1.28 |
| 8-10 | 39 | 100.0 | -0.98 | 1.34 |
| 10-12 | 40 | 100.0 | -0.16 | 0.17 |
| 12-14 | 40 | 100.0 | -0.34 | 0.36 |
| 14-16 | 40 | 100.0 | -0.29 | 0.33 |
| 16-18 | 40 | 100.0 | -0.49 | 0.49 |
| 18-20 | 40 | 100.0 | -1.16 | 1.16 |

**hallway: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 0 | None | None | None |
| 2-4 | 56 | 96.4 | -0.85 | 0.85 |
| 4-6 | 26 | 100.0 | -0.71 | 0.71 |
| 6-8 | 26 | 100.0 | -0.46 | 0.69 |
| 8-10 | 25 | 100.0 | -0.69 | 0.7 |
| 10-12 | 51 | 100.0 | -0.44 | 0.44 |
| 12-14 | 51 | 94.1 | -0.43 | 0.53 |
| 14-16 | 49 | 51.0 | -1.38 | 1.38 |
| 16-18 | 51 | 51.0 | -1.83 | 1.83 |
| 18-20 | 50 | 52.0 | 0.48 | 0.79 |
| 20-22 | 51 | 15.7 | 0.84 | 0.84 |
| 22-24 | 49 | 0.0 | None | None |
| 24-26 | 49 | 0.0 | None | None |
| 26-28 | 48 | 0.0 | None | None |
| 28-30 | 49 | 0.0 | None | None |
