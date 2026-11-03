# Simulation results

Generated 2026-10-30 14:56 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing on; box noise 0.03, outliers 0.05.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk_follow | 99.3 | 0.0 | 0 | 0 | 2.59 | 0.46 | 0.68 | 100.0 | 98.0 | [1] | ACQUIRED 1 |
| cross | 98.7 | 0.0 | 0 | 0 | 2.32 | -1.13 | 0.33 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| turn | 97.9 | 0.7 | 0 | 0 | 2.0 | -0.42 | 0.43 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| leave_view | 90.2 | 5.1 | 0 | 2 | 2.49 | -0.89 | 0.57 | 99.5 | 100.0 | [1, 5] | ACQUIRED 2, LOST 4, REACQUIRED 4 |
| range | 99.5 | 0.0 | 0 | 0 | 2.12 | 0.36 | 0.36 | 100.0 | 98.9 | [1] | ACQUIRED 1 |
| two_people | 99.0 | 0.0 | 0 | 0 | 2.37 | -1.81 | 0.35 | None | 100.0 | [1] | ACQUIRED 1 |
| hallway | 47.7 | 2.3 | 0 | 0 | 1.86 | -0.99 | 0.23 | 100.0 | 100.0 | [1, 2] | ACQUIRED 2, LOST 1 |
| walls_only | None | None | 0 | 0 | None | None | None | None | None | [] |  |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| walk_follow | 2.3 | 0.7 | 0.89 | 0.03 | 11 |
| cross | 1.84 | 0.45 | 2.4 | 0.01 | 8 |
| turn | 1.8 | 0.56 | 0.56 | 0.02 | 10 |
| leave_view | 2.17 | 0.65 | 2.81 | 0.03 | 17 |
| range | 1.1 | 0.36 | 0.28 | 0.01 | 16 |
| two_people | 1.95 | 0.53 | 0.5 | 0.01 | 8 |
| hallway | 1.32 | 0.33 | 0.11 | 0.01 | 14 |
| walls_only | None | None | None | None | None |

**GNC target error vs ground truth** (body frame; ellipse columns: share of true positions inside the reported 68 % / 95 % uncertainty ellipses, ideal 68 / 95)

| scenario | position RMSE m | yaw error deg | relative velocity RMSE m/s | inside 68 % ellipse | inside 95 % ellipse |
|---|---|---|---|---|---|
| walk_follow | 0.08 | 0.65 | 0.23 | 68.0 | 93.4 |
| cross | 0.12 | 0.33 | 0.43 | 67.1 | 92.6 |
| turn | 0.08 | 0.43 | 0.25 | 77.5 | 97.8 |
| leave_view | 0.11 | 0.58 | 0.52 | 55.3 | 89.3 |
| range | 0.2 | 0.23 | 0.33 | 87.3 | 96.0 |
| two_people | 0.11 | 0.35 | 0.26 | 68.8 | 92.5 |
| hallway | 0.25 | 0.23 | 0.36 | 82.8 | 98.4 |
| walls_only | None | None | None | None | None |

**walk_follow:** mean |distance - 1.5 m| while tracking 0.59 m, closest 1.49 m.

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
| 0-1 | 76 | 98.7 | -1.24 | 2.34 |
| 1-10 | 2 | 100.0 | -0.1 | 1.15 |
| 10-20 | 44 | 100.0 | -0.94 | 2.16 |
| 20-30 | 15 | 100.0 | -0.73 | 2.36 |
| 30-45 | 13 | 100.0 | -1.7 | 2.88 |
| 45-1000 | 0 | None | None | None |

**turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 20 | 90.0 | -0.08 | 2.87 |
| 1-2 | 60 | 100.0 | 0.26 | 1.71 |
| 2-3 | 20 | 95.0 | -2.26 | 2.26 |
| 3-4 | 41 | 100.0 | -0.72 | 1.91 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | 26.61 | 26.61 |
| 2-4 | 41 | 100.0 | -0.47 | 1.65 |
| 4-6 | 40 | 100.0 | -0.3 | 1.44 |
| 6-8 | 40 | 100.0 | -1.1 | 2.19 |
| 8-10 | 39 | 100.0 | -0.28 | 2.03 |
| 10-12 | 40 | 100.0 | 1.21 | 1.51 |
| 12-14 | 40 | 100.0 | -0.81 | 1.17 |
| 14-16 | 40 | 100.0 | -0.22 | 0.89 |
| 16-18 | 40 | 100.0 | -0.56 | 1.15 |
| 18-20 | 40 | 100.0 | -0.81 | 0.97 |

**hallway: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 0 | None | None | None |
| 2-4 | 56 | 96.4 | -0.45 | 2.1 |
| 4-6 | 26 | 100.0 | -1.29 | 2.55 |
| 6-8 | 26 | 100.0 | -0.42 | 1.27 |
| 8-10 | 25 | 100.0 | -0.9 | 1.57 |
| 10-12 | 51 | 100.0 | -1.63 | 1.65 |
| 12-14 | 51 | 94.1 | -1.05 | 2.78 |
| 14-16 | 49 | 51.0 | -1.21 | 1.3 |
| 16-18 | 51 | 51.0 | -1.74 | 1.74 |
| 18-20 | 50 | 52.0 | 0.19 | 0.99 |
| 20-22 | 51 | 15.7 | -1.66 | 1.66 |
| 22-24 | 49 | 0.0 | None | None |
| 24-26 | 49 | 0.0 | None | None |
| 26-28 | 48 | 0.0 | None | None |
| 28-30 | 49 | 0.0 | None | None |
