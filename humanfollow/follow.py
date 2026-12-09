"""Turns the tracked person's box into a distance/bearing estimate and follow commands.

Uses a pinhole camera model: a person of real height H that appears h pixels tall is at
distance  d = f * H / h,  where f is the focal length in pixels, f = (image_width / 2) / tan(HFOV / 2).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from .tracker import Track

# Horizontal field of view in degrees. Measure yours with --calibrate for real accuracy.
CAMERA_HFOV = {
    "webcam": 70.0,   # typical laptop webcam (60-78 deg)
    "aideck": 87.0,   # HM01B0 with the stock AI-deck lens (approximate)
}


@dataclass
class FollowConfig:
    person_height_m: float = 1.7
    target_distance_m: float = 1.5     # how far behind the person the drone should stay
    distance_deadband_m: float = 0.2
    k_forward: float = 0.6             # m/s per metre of distance error
    max_forward_mps: float = 0.4
    max_backward_mps: float = 0.2
    k_yaw: float = 1.5                 # deg/s per degree of bearing error
    max_yaw_dps: float = 60.0
    yaw_deadband_deg: float = 3.0
    kd_yaw: float = 0.2                # deg/s per deg/s of bearing rate (damping, less lag)
    turn_first_deg: float = 25.0       # don't move forward while the person is this far off-centre


class Zone(str, Enum):
    LEFT = "LEFT"
    CENTER = "CENTER"
    RIGHT = "RIGHT"


class ZoneClassifier:
    """Is the person left of, right of, or in the centre of the image?

    `x_offset` is the box centre relative to the image centre: -1 = left edge, +1 = right edge.
    The centre zone is |x_offset| < `center_band`. Hysteresis stops the answer flickering when the
    person stands right at a boundary: leaving a zone needs `hysteresis` beyond the boundary.
    """

    def __init__(self, center_band: float = 0.15, hysteresis: float = 0.04):
        self.center_band = center_band
        self.hysteresis = hysteresis
        self.zone: Zone | None = None

    def update(self, x_offset: float | None) -> Zone | None:
        if x_offset is None:
            self.zone = None
            return None
        raw = classify_zone(x_offset, self.center_band)
        if self.zone is None or raw == self.zone:
            self.zone = raw
        elif self.zone == Zone.CENTER:
            if abs(x_offset) > self.center_band + self.hysteresis:
                self.zone = raw
        elif abs(x_offset) < self.center_band - self.hysteresis or (
                raw != Zone.CENTER and raw != self.zone):
            self.zone = raw
        return self.zone


def classify_zone(x_offset: float, center_band: float = 0.15) -> Zone:
    if x_offset < -center_band:
        return Zone.LEFT
    if x_offset > center_band:
        return Zone.RIGHT
    return Zone.CENTER


@dataclass
class FollowState:
    has_target: bool
    distance_m: float | None = None         # filtered (= raw when smoothing is off)
    distance_is_upper_bound: bool = False   # box clipped by the frame -> person is closer
    bearing_deg: float = 0.0                # + = person is right of centre; filtered
    x_offset: float = 0.0                   # -1 left edge .. 0 centre .. +1 right edge; filtered
    zone: Zone | None = None
    forward_mps: float = 0.0                # + = fly toward the person
    yaw_rate_dps: float = 0.0               # + = turn right (clockwise seen from above)
    distance_raw_m: float | None = None     # this frame's measurement, before filtering
    bearing_raw_deg: float | None = None
    distance_rate_mps: float = 0.0          # + = the person is moving away
    bearing_rate_dps: float = 0.0           # + = the person is moving right in the image
    rejected: bool = False                  # this frame's measurement was an outlier, ignored
    # For GNC (see humanfollow/gnc.py): 1-sigma uncertainties (None without the filters),
    # the box centre's angle above the camera axis, and when the person was last measured.
    distance_sigma_m: float | None = None
    bearing_sigma_deg: float | None = None
    distance_rate_sigma_mps: float | None = None
    bearing_rate_sigma_dps: float | None = None
    elevation_deg: float | None = None
    measured_at: float | None = None


@dataclass
class Measurement:
    """What one frame's box says about the person, before any filtering."""
    bearing_deg: float
    x_offset: float
    distance_m: float
    clipped_top: bool
    clipped_bottom: bool
    box_height_px: float
    focal_px: float
    elevation_deg: float = 0.0             # box centre above (+) or below the camera axis

    @property
    def upper_bound(self) -> bool:
        return self.clipped_top or self.clipped_bottom


def focal_px(frame_w: int, hfov_deg: float) -> float:
    return (frame_w / 2) / math.tan(math.radians(hfov_deg) / 2)


def measure(target: Track, frame_w: int, frame_h: int, hfov_deg: float, cfg: FollowConfig,
            edge_margin_px: float = 3.0, coasting: bool = False,
            t: float | None = None, raw: bool = False) -> Measurement:
    """`raw=True` measures the last detection itself rather than the smoothed box: that is what
    the Kalman filters want (white noise, no lag from a second filter)."""
    if coasting and t is not None:
        box = target.predicted_box(t)
    elif raw and target.raw_box is not None:
        box = target.raw_box
    else:
        box = target.box
    f = focal_px(frame_w, hfov_deg)
    cx = float(box[0] + box[2]) / 2
    x_offset = max(-1.0, min(1.0, (cx - frame_w / 2) / (frame_w / 2)))
    bearing = math.degrees(math.atan((cx - frame_w / 2) / f))
    x1, y1, x2, y2 = box
    height = max(float(y2 - y1), 1.0)
    # Image height gives the depth along the camera axis; divide by cos(bearing) for the
    # straight-line (horizontal) distance, which is what a tape measure gives.
    distance = f * cfg.person_height_m / height / math.cos(math.radians(bearing))
    elevation = math.degrees(math.atan((frame_h / 2 - float(y1 + y2) / 2) / f))
    return Measurement(bearing, x_offset, distance, y1 <= edge_margin_px,
                       y2 >= frame_h - edge_margin_px, height, f, elevation)


def follow_commands(bearing_deg: float, distance_m: float | None, clipped_top: bool,
                    clipped_bottom: bool, coasting: bool, cfg: FollowConfig,
                    bearing_rate_dps: float = 0.0) -> tuple[float, float]:
    """(forward m/s, yaw rate deg/s) from where the person is."""
    yaw = 0.0 if abs(bearing_deg) < cfg.yaw_deadband_deg else cfg.k_yaw * bearing_deg
    yaw += cfg.kd_yaw * bearing_rate_dps
    yaw = max(-cfg.max_yaw_dps, min(cfg.max_yaw_dps, yaw))

    forward = 0.0
    if distance_m is not None:
        error = distance_m - cfg.target_distance_m
        forward = 0.0 if abs(error) < cfg.distance_deadband_m else cfg.k_forward * error
        forward = max(-cfg.max_backward_mps, min(cfg.max_forward_mps, forward))
    if clipped_top or clipped_bottom:
        forward = min(forward, 0.0)   # true distance is unknown but smaller; never close in
    if clipped_top and clipped_bottom:
        forward = -cfg.max_backward_mps  # person fills the frame: back off
    if abs(bearing_deg) > cfg.turn_first_deg:
        forward = min(forward, 0.0)
    if coasting:
        forward, yaw = 0.0, 0.5 * yaw
    return forward, yaw


def compute_follow(target: Track | None, frame_w: int, frame_h: int, hfov_deg: float,
                   cfg: FollowConfig, edge_margin_px: float = 3.0, coasting: bool = False,
                   t: float | None = None) -> FollowState:
    """Unfiltered: position and commands from this frame alone (the pipeline filters them).
    With no target the commands are zero, i.e. hover in place. While the target is coasting
    (briefly not detected) the drone only turns toward its predicted position, at half rate."""
    if target is None:
        return FollowState(has_target=False)
    m = measure(target, frame_w, frame_h, hfov_deg, cfg, edge_margin_px, coasting, t)
    forward, yaw = follow_commands(m.bearing_deg, m.distance_m, m.clipped_top, m.clipped_bottom,
                                   coasting, cfg)
    return FollowState(True, m.distance_m, m.upper_bound, m.bearing_deg, m.x_offset, None,
                       forward, yaw, m.distance_m, m.bearing_deg, elevation_deg=m.elevation_deg,
                       measured_at=None if coasting else t)


def implied_hfov(frame_w: int, box_height_px: float, known_distance_m: float,
                 person_height_m: float) -> float:
    """Calibration: the HFOV that makes the measured box height match a known distance."""
    f = known_distance_m * box_height_px / person_height_m
    return math.degrees(2 * math.atan((frame_w / 2) / f))
