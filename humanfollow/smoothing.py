"""Smoothing and filtering of the tracker's outputs, in three layers:

1. `OneEuroFilter` on the target box (used by the tracker). Removes pixel jitter while the person
   stands still and adapts its cut-off to speed, so it adds almost no lag while they move.
   Time-based, so it behaves the same at 7 frames/s (CPU) and 30 frames/s (GPU).
2. `TargetFilter`: constant-velocity Kalman filters for bearing and distance. Each new measurement
   is weighed against the prediction using a noise model (distance noise grows with distance),
   outliers are rejected by an innovation gate (a crouch, a half-hidden body, a mis-sized box), the
   rates come out for free (approach speed, bearing rate), and the estimate is predicted forward
   while the person is briefly not detected.
3. `CommandSmoother`: a low-pass filter plus acceleration limits on the follow commands, so the
   drone never gets a step change in speed or turn rate.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class SmoothingConfig:
    enabled: bool = True
    # 1. box (One Euro): cut-off at rest, and how fast it opens up with speed (per px/s)
    box_min_cutoff_hz: float = 0.7
    box_beta: float = 0.02
    # 2. Kalman filters
    bearing_px_sigma: float = 3.0          # box-centre jitter, pixels ...
    bearing_rel_sigma: float = 0.02        # ... plus this fraction of the box height (big boxes wobble more)
    bearing_accel_dps2: float = 60.0       # how quickly the bearing can change its rate
    height_rel_sigma: float = 0.04         # box-height jitter, fraction of the height
    height_px_sigma: float = 1.5           # plus a fixed part, pixels
    distance_accel_mps2: float = 1.5       # person + drone acceleration
    gate_sigma: float = 3.5                # measurements further than this many sigmas are outliers
    max_rejects: int = 3                   # this many outliers in a row = a real jump: start over
    max_gap_s: float = 1.0                 # longer without a measurement: start over
    # 3. commands
    command_tau_s: float = 0.25            # low-pass time constant
    forward_accel_mps2: float = 0.6        # speeding up
    forward_decel_mps2: float = 1.5        # slowing down (stopping is allowed to be quicker)
    yaw_accel_dps2: float = 180.0


def _alpha(dt: float, cutoff_hz: float) -> float:
    return 1.0 / (1.0 + 1.0 / (2 * math.pi * cutoff_hz * dt))


class OneEuroFilter:
    """Casiez et al., "1 Euro Filter" (CHI 2012). Works on a number or a numpy array."""

    def __init__(self, min_cutoff_hz: float = 1.5, beta: float = 0.02, d_cutoff_hz: float = 1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff_hz, beta, d_cutoff_hz
        self.reset()

    def reset(self) -> None:
        self.x = self.dx = self.t = None

    def __call__(self, x, t: float):
        x = np.asarray(x, dtype=float)
        if self.x is None:
            self.x, self.dx, self.t = x.copy(), np.zeros_like(x), t
            return self.x.copy()
        dt = t - self.t
        if dt <= 1e-6:
            return self.x.copy()
        a_d = _alpha(dt, self.d_cutoff)
        self.dx = a_d * (x - self.x) / dt + (1 - a_d) * self.dx
        cutoff = self.min_cutoff + self.beta * np.abs(self.dx)
        a = 1.0 / (1.0 + 1.0 / (2 * np.pi * cutoff * dt))
        self.x = a * x + (1 - a) * self.x
        self.t = t
        return self.x.copy()


class KalmanCV:
    """1-D constant-velocity Kalman filter: state = (value, rate), any time step, with an outlier
    gate. `update()` returns False when a measurement was rejected as an outlier."""

    def __init__(self, accel_sigma: float, gate_sigma: float = 3.5, max_rejects: int = 3,
                 max_gap_s: float = 1.0, initial_rate_sigma: float = 1.0):
        self.q = accel_sigma ** 2
        self.gate2 = gate_sigma ** 2
        self.max_rejects = max_rejects
        self.max_gap = max_gap_s
        self.v0 = initial_rate_sigma ** 2
        self.reset()

    def reset(self) -> None:
        self.x = None              # np.array([value, rate])
        self.P = None
        self.t = self.t_meas = None
        self.rejects = 0

    @property
    def ready(self) -> bool:
        return self.x is not None

    def _init(self, z: float, sigma: float, t: float) -> None:
        self.x = np.array([z, 0.0])
        self.P = np.diag([sigma ** 2, self.v0])
        self.t = self.t_meas = t
        self.rejects = 0

    def predict(self, t: float) -> None:
        if self.x is None or t <= self.t:
            return
        dt = t - self.t
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.t = t

    def update(self, z: float, sigma: float, t: float) -> bool:
        if self.x is None or t - self.t_meas > self.max_gap:
            self._init(z, sigma, t)
            return True
        self.predict(t)
        S = self.P[0, 0] + sigma ** 2
        y = z - self.x[0]
        if y * y > self.gate2 * S:
            self.rejects += 1
            if self.rejects < self.max_rejects:
                return False
            self._init(z, sigma, t)      # several in a row: the value really jumped
            return True
        self.rejects = 0
        K = self.P[:, 0] / S
        self.x = self.x + K * y
        self.P = self.P - np.outer(K, self.P[0, :])
        self.t_meas = t
        return True

    @property
    def value(self) -> float:
        return float(self.x[0])

    @property
    def sigma(self) -> float:
        return float(np.sqrt(max(self.P[0, 0], 0.0)))

    @property
    def rate_sigma(self) -> float:
        return float(np.sqrt(max(self.P[1, 1], 0.0)))

    @property
    def rate(self) -> float:
        return float(self.x[1])


@dataclass
class FilteredTarget:
    bearing_deg: float
    bearing_rate_dps: float
    distance_m: float | None
    distance_rate_mps: float      # + = the person is moving away from the camera
    rejected: bool                # this frame's measurement was thrown out as an outlier
    # 1-sigma uncertainties from the filters' covariances (they grow while only predicting)
    bearing_sigma_deg: float = 0.0
    bearing_rate_sigma_dps: float = 0.0
    distance_sigma_m: float | None = None
    distance_rate_sigma_mps: float | None = None
    measured_at: float | None = None   # time of the last accepted bearing measurement


class TargetFilter:
    """Kalman filters for the followed person's bearing and distance."""

    def __init__(self, cfg: SmoothingConfig | None = None):
        self.cfg = cfg or SmoothingConfig()
        c = self.cfg
        self.bearing = KalmanCV(c.bearing_accel_dps2, c.gate_sigma, c.max_rejects, c.max_gap_s, 20.0)
        self.distance = KalmanCV(c.distance_accel_mps2, c.gate_sigma, c.max_rejects, c.max_gap_s, 1.0)

    def reset(self) -> None:
        self.bearing.reset()
        self.distance.reset()

    def update(self, t: float, bearing_deg: float | None, distance_m: float | None,
               distance_is_upper_bound: bool, focal_px: float,
               box_height_px: float) -> FilteredTarget | None:
        """Pass `bearing_deg=None` when the person is not detected in this frame (prediction only)."""
        c = self.cfg
        rejected = False
        if bearing_deg is None:
            self.bearing.predict(t)
            self.distance.predict(t)
        else:
            sigma_px = math.hypot(c.bearing_px_sigma, c.bearing_rel_sigma * box_height_px)
            sigma_b = math.degrees(sigma_px / focal_px)
            rejected |= not self.bearing.update(bearing_deg, sigma_b, t)
            if distance_m is not None and not distance_is_upper_bound:
                sigma_h = math.hypot(c.height_rel_sigma * box_height_px, c.height_px_sigma)
                sigma_d = distance_m * sigma_h / max(box_height_px, 1.0)
                rejected |= not self.distance.update(distance_m, sigma_d, t)
            else:
                self.distance.predict(t)
                # Cut off by the image: the real distance is smaller than the measured one.
                if distance_m is not None and self.distance.ready and self.distance.value > distance_m:
                    self.distance.x = np.array([distance_m, min(self.distance.rate, 0.0)])
        if not self.bearing.ready:
            return None
        d = self.distance
        return FilteredTarget(self.bearing.value, self.bearing.rate,
                              d.value if d.ready else None, d.rate if d.ready else 0.0, rejected,
                              self.bearing.sigma, self.bearing.rate_sigma,
                              d.sigma if d.ready else None, d.rate_sigma if d.ready else None,
                              self.bearing.t_meas)


class CommandSmoother:
    """Low-pass + acceleration limits for (forward m/s, yaw deg/s) commands."""

    def __init__(self, cfg: SmoothingConfig | None = None):
        self.cfg = cfg or SmoothingConfig()
        self.reset()

    def reset(self) -> None:
        self.forward = self.yaw = 0.0
        self.t = None

    def update(self, forward_cmd: float, yaw_cmd: float, t: float) -> tuple[float, float]:
        c = self.cfg
        if self.t is None:
            self.t = t
            return self.forward, self.yaw
        dt = min(max(t - self.t, 0.0), 0.5)
        self.t = t
        if dt == 0.0:
            return self.forward, self.yaw
        a = 1.0 - math.exp(-dt / c.command_tau_s)

        def step(current, target, up, down):
            wanted = current + a * (target - current)
            speeding_up = abs(wanted) > abs(current) and wanted * current >= 0
            limit = (up if speeding_up else down) * dt
            return current + max(-limit, min(limit, wanted - current))

        self.forward = step(self.forward, forward_cmd, c.forward_accel_mps2, c.forward_decel_mps2)
        self.yaw = step(self.yaw, yaw_cmd, c.yaw_accel_dps2, c.yaw_accel_dps2)
        return self.forward, self.yaw
