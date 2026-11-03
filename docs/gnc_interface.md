# GNC target error interface

The tracker turns the followed person into a target-error state that a guidance/control loop can
use directly. One `TargetError` is produced per camera frame (`result.gnc` from
`HumanFollowPipeline.process()`, code in `humanfollow/gnc.py`).

## Frame and sign conventions

| | Convention |
|---|---|
| Frame | Crazyflie body frame, right-handed **FLU**: x forward, y left, z up (ROS REP-103) |
| Units | metres, seconds, **radians** |
| Angles | **+ = counter-clockwise = target to the LEFT** |
| Time | `t_capture_s` = camera capture time on the tracker's clock |

The older UI and telemetry fields `bearing_deg` and `cmd_yaw_rate_dps`, and the 22-byte
`tracking_packet_t`, use + = RIGHT. Everything GNC-related (`gnc_*` fields, `TargetError`,
`gnc_target_packet_t`) uses + = LEFT.

## Fields

| Field | Unit | Meaning |
|---|---|---|
| `valid` | | a target is selected (detected or predicted) |
| `measured` | | detected in this frame; false = predicted while the person is briefly not detected |
| `reliable` | | the tracker's verdict; see `unreliable_reasons` in the full message |
| `age_s` | s | time since the last real measurement |
| `x_m`, `y_m` | m | target position relative to the drone |
| `vx_mps`, `vy_mps` | m/s | target velocity relative to the drone, as observed in the body frame |
| `range_m`, `range_rate_mps` | m, m/s | horizontal range and its rate (+ = moving away) |
| `yaw_rad`, `yaw_rate_rps` | rad, rad/s | direction of the target and its rate |
| `elevation_rad` | rad | box centre above the camera axis |
| `range_upper_bound` | | person cut off by the image: the real range is smaller. Never close in. |
| `range_error_m` | m | range − desired follow distance; + = too far |
| `yaw_error_rad` | rad | = `yaw_rad`; + = yaw left to centre the target |
| `lateral_error_m` | m | = `y_m` |
| `setpoint_dx_m`, `setpoint_dy_m` | m | body-frame move to the follow point: the desired range, facing the target |
| `sigma_range_m`, `sigma_yaw_rad` | m, rad | 1-sigma from the Kalman filters (None with `--no-smoothing`) |
| `sigma_x_m`, `sigma_y_m`, `cov_xy_m2` | m, m² | 2×2 position covariance, propagated from range/bearing |
| `sigma_range_rate_mps`, `sigma_yaw_rate_rps` | | 1-sigma of the rates |

`vx_mps`/`vy_mps` are relative velocities. To get the person's ground velocity, add the drone's own
velocity and the rotation term from its state estimate. `to_world(err, drone_x, drone_y,
drone_yaw, drone_vx, drone_vy)` turns the error into world-frame target and follow-point
positions.

## How to use it in a controller

```python
err = result.gnc
if err.valid and err.reliable:
    yaw_rate_cmd = Kp_yaw * err.yaw_error_rad + Kd_yaw * err.yaw_rate_rps      # + = CCW
    vx_cmd = Kp_x * err.range_error_m + Kd_x * err.range_rate_mps
    if err.range_upper_bound:
        vx_cmd = min(vx_cmd, 0.0)          # too close / cut off: never move toward the person
elif err.valid and not err.measured and err.age_s < 1.0:
    pass                                   # predicted: hold, or turn gently toward yaw_error_rad
else:
    hover()
```

The covariance can weight these errors in an estimator (e.g. as the measurement noise R of a
target-tracking EKF on the drone) or gate behaviour. For example, don't move forward while
`sigma_x_m` > 0.5 m.

## Where it comes out

| Output | How |
|---|---|
| Python | `result.gnc` (a `TargetError`); `.as_dict()`, `.covariance_xy` |
| JSON Lines / CSV / UDP | `gnc_*` fields in every tracking message (`docs/tracking_message.schema.json`); `humanfollow.gnc.from_message(msg)` rebuilds the `TargetError` |
| Crazyflie | 28-byte `gnc_target_packet_t` (`firmware/tracking_packet.h`), packed by `humanfollow.gnc.pack_gnc()`; send with `cf.appchannel.send_packet()` |
| Live view | `python tools/tracking_listener.py --gnc` while the app runs with `--udp 127.0.0.1:9870` |

Packet encoding:
- **Positions, velocities, range error:** cm and cm/s, int16, so ±327 m.
- **Angles:** mrad, int16.
- **Sigmas:** uint8, cm (position) and 0.1° (yaw); 255 = unknown.
- **Age:** uint8, 10 ms units; 255 = 2.55 s or more.

## Accuracy

These figures come from the simulator, where the truth is known (`simulate.py --report` writes the
"GNC target error vs ground truth" table). They are not yet confirmed with real recordings. The
ellipse columns show whether the uncertainty is honest. Ideally 68% of true positions fall inside
the reported 68% ellipse, and 95% inside the 95% ellipse.

With noisy boxes (3% jitter, 5% badly sized boxes; webcam 640×480; `results/gnc/noisy/report.md`):

| Scenario | Position RMSE (m) | Yaw error (°) | Rel. velocity RMSE (m/s) | Inside 68% ellipse | Inside 95% ellipse |
|---|---|---|---|---|---|
| walk_follow (drone following) | 0.08 | 0.65 | 0.23 | 68.0% | 93.4% |
| cross (0.8–2.5 m/s across the view) | 0.12 | 0.33 | 0.43 | 67.1% | 92.6% |
| turn | 0.08 | 0.43 | 0.25 | 77.5% | 97.8% |
| leave_view | 0.11 | 0.58 | 0.52 | 55.3% | 89.3% |
| range (1–20 m) | 0.20 | 0.23 | 0.33 | 87.3% | 96.0% |
| two_people | 0.11 | 0.35 | 0.26 | 68.8% | 92.5% |
| hallway (to 30 m) | 0.25 | 0.23 | 0.36 | 82.8% | 98.4% |

With clean boxes (`results/gnc/clean/report.md`), position RMSE is 1–13 cm, and the ellipses are
conservative: 93–100% of true positions fall inside the 68% ellipse.

What this means for the controller:
- **Position and yaw:** good to about 10–25 cm and under 1°, and the covariance is honest. Use it
  to weight or gate.
- **Relative velocity:** noisy (0.2–0.5 m/s RMSE). Use it for damping or feed-forward with modest
  gains, not as a hard reference.
- **Overconfidence:** the uncertainty is a little overconfident when people leave or enter the
  view at the image edge (55% inside the 68% ellipse); there the body is only partly visible.
- **Not included in the sigmas:** the person-height assumption. A 1.85 m person reads about 8%
  closer than they are, a constant scale error on range and x/y. Set `--person-height` or
  calibrate.

How it works: the Kalman filters get the raw detector box each frame, not the One Euro-smoothed
display box. Filtering twice would make the noise correlated, so the filters would claim more
certainty than they have. Their noise model scales with the box size (`SmoothingConfig`: bearing
3 px + 2% of the box height; height 1.5 px + 4%).
