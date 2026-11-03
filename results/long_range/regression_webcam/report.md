# Simulation results

Generated 2026-10-30 13:36 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s; smoothing on; box noise 0.0, outliers 0.0.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk_follow | 99.3 | 0.0 | 0 | 0 | 0.7 | -0.39 | 0.16 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| cross | 98.7 | 0.0 | 0 | 0 | 1.19 | -0.94 | 0.35 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| turn | 97.9 | 0.7 | 0 | 0 | 0.54 | -0.54 | 0.1 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| leave_view | 90.2 | 5.1 | 0 | 2 | 1.26 | -1.08 | 0.53 | 99.5 | 100.0 | [1, 5] | ACQUIRED 2, LOST 4, REACQUIRED 4 |
| range | 99.5 | 0.0 | 0 | 0 | 1.66 | -1.66 | 0.27 | 100.0 | 100.0 | [1] | ACQUIRED 1 |
| two_people | 99.0 | 0.0 | 0 | 0 | 1.5 | -1.5 | 0.05 | None | 100.0 | [1] | ACQUIRED 1 |
| hallway | 47.7 | 2.3 | 0 | 0 | 1.83 | -1.49 | 0.08 | 100.0 | 100.0 | [1, 2] | ACQUIRED 2, LOST 1 |
| walls_only | None | None | 0 | 0 | None | None | None | None | None | [] |  |

**Smoothness** (frame-to-frame jitter of the error; command change per frame; measurements ignored as outliers)

| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | forward command step m/s | outliers ignored |
|---|---|---|---|---|---|
| walk_follow | 0.17 | 0.08 | 0.56 | 0.02 | 0 |
| cross | 0.36 | 0.19 | 2.35 | 0.01 | 0 |
| turn | 0.06 | 0.06 | 0.43 | 0.02 | 0 |
| leave_view | 0.38 | 0.28 | 2.78 | 0.03 | 2 |
| range | 0.12 | 0.02 | 0.02 | 0.01 | 0 |
| two_people | 0.69 | 0.05 | 0.24 | 0.01 | 1 |
| hallway | 0.24 | 0.02 | 0.01 | 0.01 | 0 |
| walls_only | None | None | None | None | None |

**walk_follow:** mean |distance - 1.5 m| while tracking 0.59 m, closest 1.75 m.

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
| 0-1 | 76 | 98.7 | -0.84 | 0.85 |
| 1-10 | 2 | 100.0 | -0.88 | 0.88 |
| 10-20 | 44 | 100.0 | -1.08 | 1.33 |
| 20-30 | 15 | 100.0 | -1.03 | 1.54 |
| 30-45 | 13 | 100.0 | -0.97 | 2.32 |
| 45-1000 | 0 | None | None | None |

**turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-1 | 20 | 90.0 | -0.26 | 0.26 |
| 1-2 | 60 | 100.0 | -0.44 | 0.44 |
| 2-3 | 20 | 95.0 | -0.47 | 0.47 |
| 3-4 | 41 | 100.0 | -0.83 | 0.83 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | None | None |
| 2-4 | 41 | 100.0 | -2.43 | 2.43 |
| 4-6 | 40 | 100.0 | -2.24 | 2.24 |
| 6-8 | 40 | 100.0 | -2.38 | 2.38 |
| 8-10 | 39 | 100.0 | -2.1 | 2.1 |
| 10-12 | 40 | 100.0 | -1.03 | 1.03 |
| 12-14 | 40 | 100.0 | -1.12 | 1.12 |
| 14-16 | 40 | 100.0 | -0.94 | 0.94 |
| 16-18 | 40 | 100.0 | -1.04 | 1.04 |
| 18-20 | 40 | 100.0 | -1.65 | 1.65 |

**hallway: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 0 | None | None | None |
| 2-4 | 56 | 96.4 | -1.82 | 1.82 |
| 4-6 | 26 | 100.0 | -2.64 | 2.64 |
| 6-8 | 26 | 100.0 | -2.14 | 2.14 |
| 8-10 | 25 | 100.0 | -2.21 | 2.21 |
| 10-12 | 51 | 100.0 | -0.42 | 1.48 |
| 12-14 | 51 | 94.1 | -0.6 | 1.5 |
| 14-16 | 49 | 51.0 | -2.4 | 2.4 |
| 16-18 | 51 | 51.0 | -2.69 | 2.69 |
| 18-20 | 50 | 52.0 | -0.49 | 0.74 |
| 20-22 | 51 | 15.7 | 0.15 | 0.17 |
| 22-24 | 49 | 0.0 | None | None |
| 24-26 | 49 | 0.0 | None | None |
| 26-28 | 48 | 0.0 | None | None |
| 28-30 | 49 | 0.0 | None | None |
