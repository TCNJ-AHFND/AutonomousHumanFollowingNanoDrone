# Simulation results

Generated 2026-10-20 13:07 with `python simulate.py --report`. Time step 0.1 s; person height assumed 1.7 m; tracker: confirm 3 frames, coast 1.5 s, remember 5.0 s.

## Camera: webcam (640x480, 70 deg)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| range | 85.0 | 13.0 | 0 | 0 | 2.14 | -1.98 | 0.32 | 100.0 | 100.0 | [1] | ACQUIRED 1, LOST 1, REACQUIRED 1 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | None | None |
| 2-4 | 41 | 100.0 | -1.91 | 1.91 |
| 4-6 | 40 | 100.0 | -1.54 | 1.54 |
| 6-8 | 40 | 100.0 | -1.77 | 1.77 |
| 8-10 | 39 | 100.0 | -2.16 | 2.16 |
| 10-12 | 40 | 100.0 | -0.99 | 1.0 |
| 12-14 | 40 | 100.0 | -4.26 | 4.26 |
| 14-16 | 40 | 85.0 | -2.42 | 2.42 |
| 16-18 | 40 | 60.0 | 0.35 | 1.59 |
| 18-20 | 40 | 12.5 | -4.17 | 4.17 |

## Camera: nanocockpit-full (320x320, 87 deg, grayscale)

| scenario | tracked % | coasting % | wrong target frames | false-person frames | distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | ids | events |
|---|---|---|---|---|---|---|---|---|---|---|---|
| range | 39.2 | 3.5 | 0 | 0 | 2.29 | -2.05 | 0.37 | 100.0 | 100.0 | [1] | ACQUIRED 1, LOST 1 |

**range: by true distance (m)**

| bin | frames | tracked % | distance error % | abs error % |
|---|---|---|---|---|
| 0-2 | 40 | 95.0 | -3.34 | 3.34 |
| 2-4 | 41 | 100.0 | -1.78 | 1.88 |
| 4-6 | 40 | 100.0 | -1.45 | 1.45 |
| 6-8 | 40 | 95.0 | -2.37 | 3.13 |
| 8-10 | 39 | 0.0 | None | None |
| 10-12 | 40 | 0.0 | None | None |
| 12-14 | 40 | 0.0 | None | None |
| 14-16 | 40 | 0.0 | None | None |
| 16-18 | 40 | 0.0 | None | None |
| 18-20 | 40 | 0.0 | None | None |
