"""Detector -> wall/false-positive filter -> tracker -> smoothing/filtering -> position, distance,
commands; plus drawing."""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

from .detector import Detection
from .filters import FilterConfig, filter_detections
from .follow import (FollowConfig, FollowState, Zone, ZoneClassifier, compute_follow,
                     follow_commands, measure)
from .gnc import GNCConfig, TargetError, target_error
from .smoothing import CommandSmoother, SmoothingConfig, TargetFilter
from .tracker import PersonTracker, Track, TrackState

RESET_EVENTS = ("ACQUIRED", "SELECTED", "REACQUIRED", "SWITCHED", "RESET")


@dataclass
class ReliabilityConfig:
    min_confidence: float = 0.5
    min_height_px: float = 24.0       # target shorter than this (pixels) = too far to trust
    overlap_frac: float = 0.3         # another person covers this much of the target box


@dataclass
class FrameResult:
    detections: list[Detection]
    tracks: list[Track]
    target: Track | None
    follow: FollowState
    frame_size: tuple[int, int] = (0, 0)          # width, height
    timestamp: float = 0.0                        # capture time, seconds (source clock)
    frame_id: int = 0
    state: TrackState = TrackState.SEARCHING
    events: list[str] = field(default_factory=list)
    confidence: float = 0.0                       # 0..1, see PersonTracker.track_confidence
    reliable: bool = False
    reasons: list[str] = field(default_factory=list)   # why the output is not reliable
    processing_ms: float = 0.0
    gnc: TargetError | None = None                # target error for guidance/control (gnc.py)
    shadow: dict | None = None                    # second estimate to compare (detect_human --shadow)


class HumanFollowPipeline:
    """Use this from your own script:

        pipe = HumanFollowPipeline(YoloPersonDetector(), hfov_deg=87)
        result = pipe.process(frame, timestamp)
        result.follow.zone, result.follow.distance_m, result.confidence, ...
    """

    def __init__(self, detector, hfov_deg: float, filter_cfg: FilterConfig | None = None,
                 tracker: PersonTracker | None = None, follow_cfg: FollowConfig | None = None,
                 zones: ZoneClassifier | None = None,
                 reliability_cfg: ReliabilityConfig | None = None,
                 smoothing_cfg: SmoothingConfig | None = None, gnc_cfg: GNCConfig | None = None):
        self.detector = detector
        self.hfov_deg = hfov_deg
        self.filter_cfg = filter_cfg or FilterConfig()
        self.tracker = tracker or PersonTracker()
        self.follow_cfg = follow_cfg or FollowConfig()
        self.zones = zones or ZoneClassifier()
        self.reliability_cfg = reliability_cfg or ReliabilityConfig()
        self.smoothing_cfg = smoothing_cfg or SmoothingConfig()
        self.gnc_cfg = gnc_cfg or GNCConfig(desired_range_m=self.follow_cfg.target_distance_m)
        self.target_filter = TargetFilter(self.smoothing_cfg)
        self.command_smoother = CommandSmoother(self.smoothing_cfg)
        self._filtered_id: int | None = None
        # Zoom in on the followed person when they are smaller than this share of the image height.
        self.focus = True
        self.focus_below_frac = 0.25
        self.frame_id = 0
        self.last_event: tuple[str, float] | None = None

    def process(self, frame: np.ndarray, timestamp: float | None = None) -> FrameResult:
        t0 = time.perf_counter()
        t = time.monotonic() if timestamp is None else timestamp
        self.frame_id += 1
        h, w = frame.shape[:2]
        focus = self._focus_boxes(t, h)
        raw = self.detector.detect(frame, focus) if focus else self.detector.detect(frame)
        dets = filter_detections(raw, frame, self.filter_cfg)
        target = self.tracker.update(dets, frame, t)
        events = list(self.tracker.events)
        state = self.tracker.state
        coasting = state == TrackState.COASTING
        if self.smoothing_cfg.enabled:
            follow = self._filtered_follow(target, events, coasting, w, h, t)
        else:
            follow = compute_follow(target, w, h, self.hfov_deg, self.follow_cfg,
                                    self.filter_cfg.edge_margin_px, coasting=coasting, t=t)
        follow.zone = self.zones.update(follow.x_offset if follow.has_target else None)
        confidence = self.tracker.track_confidence(target, t)
        reasons = assess_reliability(target, state, confidence, follow, self.tracker.tracks,
                                     (w, h), self.filter_cfg.edge_margin_px, self.reliability_cfg)
        if events:
            self.last_event = (events[-1], t)
        return FrameResult(dets, list(self.tracker.tracks), target, follow, (w, h), t,
                           self.frame_id, state, events, confidence, not reasons, reasons,
                           (time.perf_counter() - t0) * 1000,
                           target_error(follow, t, not reasons, coasting, self.gnc_cfg))


    def _focus_boxes(self, t: float, frame_h: int) -> list[np.ndarray]:
        """Where to zoom in: the followed person's predicted box, when they are small in the
        image or were just missed (the detector decides whether a crop is worth it)."""
        target = self.tracker.target
        if not self.focus or target is None:
            return []
        if target.misses == 0 and target.height > self.focus_below_frac * frame_h:
            return []
        return [target.predicted_box(t)]

    def reset(self) -> None:
        """Forget all people and filter state (e.g. between test runs)."""
        self.tracker.reset()
        self.zones.zone = None
        self.target_filter.reset()
        self.command_smoother.reset()
        self._filtered_id, self.frame_id, self.last_event = None, 0, None

    def _filtered_follow(self, target: Track | None, events: list[str], coasting: bool,
                         w: int, h: int, t: float) -> FollowState:
        """Kalman-filtered bearing and distance, commands from those, then command smoothing."""
        if target is None:
            self.target_filter.reset()
            self._filtered_id = None
            forward, yaw = self.command_smoother.update(0.0, 0.0, t)   # ease to a hover
            return FollowState(False, forward_mps=forward, yaw_rate_dps=yaw)
        if target.id != self._filtered_id or any(e in events for e in RESET_EVENTS):
            self.target_filter.reset()          # a different person, or back after a gap
            self._filtered_id = target.id
        m = measure(target, w, h, self.hfov_deg, self.follow_cfg, self.filter_cfg.edge_margin_px,
                    coasting, t, raw=True)
        est = self.target_filter.update(t, None if coasting else m.bearing_deg,
                                        None if coasting else m.distance_m, m.upper_bound,
                                        m.focal_px, m.box_height_px)
        bearing = est.bearing_deg if est else m.bearing_deg
        distance = est.distance_m if est and est.distance_m is not None else m.distance_m
        x_offset = max(-1.0, min(1.0, m.focal_px * math.tan(math.radians(bearing)) / (w / 2)))
        forward, yaw = follow_commands(bearing, distance, m.clipped_top, m.clipped_bottom,
                                       coasting, self.follow_cfg,
                                       est.bearing_rate_dps if est else 0.0)
        forward, yaw = self.command_smoother.update(forward, yaw, t)
        return FollowState(True, distance, m.upper_bound, bearing, x_offset, None, forward, yaw,
                           None if coasting else m.distance_m, None if coasting else m.bearing_deg,
                           est.distance_rate_mps if est else 0.0,
                           est.bearing_rate_dps if est else 0.0, bool(est and est.rejected),
                           est.distance_sigma_m if est else None,
                           est.bearing_sigma_deg if est else None,
                           est.distance_rate_sigma_mps if est else None,
                           est.bearing_rate_sigma_dps if est else None,
                           m.elevation_deg, est.measured_at if est else None)


def assess_reliability(target: Track | None, state: TrackState, confidence: float,
                       follow: FollowState, tracks: list[Track], size: tuple[int, int],
                       edge_margin: float, cfg: ReliabilityConfig) -> list[str]:
    """Reasons the current output should not be trusted (empty list = reliable)."""
    if target is None:
        return ["no_target"]
    w, h = size
    reasons = []
    if state == TrackState.COASTING:
        reasons.append("target_not_detected")
    if confidence < cfg.min_confidence:
        reasons.append("low_confidence")
    if target.height < cfg.min_height_px:
        reasons.append("target_too_small")
    if target.box[0] <= edge_margin or target.box[2] >= w - edge_margin:
        reasons.append("at_image_edge")
    if follow.distance_is_upper_bound:
        reasons.append("too_close")
    area = max((target.box[2] - target.box[0]) * (target.box[3] - target.box[1]), 1.0)
    for other in tracks:
        if other is target or other.misses or not other.confirmed:
            continue
        iw = min(target.box[2], other.box[2]) - max(target.box[0], other.box[0])
        ih = min(target.box[3], other.box[3]) - max(target.box[1], other.box[1])
        if max(iw, 0) * max(ih, 0) / area > cfg.overlap_frac:
            reasons.append("overlapping_person")
            break
    return reasons


# -- drawing --------------------------------------------------------------------------------

GREEN, YELLOW, GRAY, RED, WHITE = (60, 220, 60), (0, 210, 255), (150, 150, 150), (60, 60, 230), (255, 255, 255)
ORANGE, DARK, MID, CYAN = (0, 140, 255), (32, 32, 32), (70, 70, 70), (230, 200, 0)
MAGENTA = (220, 80, 220)
STATE_COLORS = {TrackState.TRACKING: GREEN, TrackState.COASTING: ORANGE, TrackState.SEARCHING: GRAY}
PANEL_W = 300          # status panel width per 480 px of window height
BASE_H = 480           # the layout below is designed for this height; it is scaled from there
FONT = cv2.FONT_HERSHEY_SIMPLEX


class _Pen:
    """Draws on `img` with every coordinate, size and font scaled by `k`, so a big window gets
    sharp, big text instead of a stretched small picture."""

    def __init__(self, img: np.ndarray, k: float):
        self.img, self.k = img, k

    def _p(self, pt):
        return int(round(pt[0] * self.k)), int(round(pt[1] * self.k))

    def _t(self, thick):
        return thick if thick < 0 else max(1, int(round(thick * self.k)))

    def text(self, s, org, scale, color, thick=1):
        cv2.putText(self.img, s, self._p(org), FONT, scale * self.k, color, self._t(thick), cv2.LINE_AA)

    def rect(self, p1, p2, color, thick=1):
        cv2.rectangle(self.img, self._p(p1), self._p(p2), color, self._t(thick))

    def line(self, p1, p2, color, thick=1):
        cv2.line(self.img, self._p(p1), self._p(p2), color, self._t(thick))

    def circle(self, c, r, color, thick=-1):
        cv2.circle(self.img, self._p(c), max(1, int(round(r * self.k))), color, self._t(thick))


def draw(frame: np.ndarray, res: FrameResult, fps: float, title: str,
         show_rejected: bool = True, center_band: float = 0.15, panel: bool = True,
         last_event: tuple[str, float] | None = None, detector=None,
         display_height: int | None = None) -> np.ndarray:
    """Camera view with boxes, plus a status panel on the right. `display_height` sizes the
    whole picture (see humanfollow.display.fit_height); default: about 480 px high.

    Boxes: green = person being followed, orange = followed person's predicted position while
    not detected, yellow = other confirmed person, gray = not yet confirmed or a weak detection,
    red = rejected by the wall/false-positive filter (with the reason), cyan = zoom crop."""
    s = view_scale(frame.shape[1], frame.shape[0], display_height)
    img = cv2.resize(frame, None, fx=s, fy=s,
                     interpolation=cv2.INTER_LINEAR if s > 1 else cv2.INTER_AREA) if s != 1 else frame.copy()
    H, W = img.shape[:2]
    k = max(1.0, H / BASE_H)                       # size of text and lines

    # Centre zone boundaries.
    for sign in (-1, 1):
        x = int(W / 2 + sign * center_band * W / 2)
        for y in range(0, H, int(16 * k)):
            cv2.line(img, (x, y), (x, min(y + int(8 * k), H)), (200, 200, 200), max(1, int(k)))

    def rect(box, color, text, thick=2):
        x1, y1, x2, y2 = (np.asarray(box) * s).astype(int)
        cv2.rectangle(img, (x1, y1), (x2, y2), color, max(1, int(round(thick * k))))
        if text:
            _label(img, text, (x1, max(y1 - int(6 * k), int(14 * k))), color, k)

    if show_rejected:
        for d in res.detections:
            if d.weak:
                rect(d.box, GRAY, d.reason, 1)
            elif not d.accepted:
                rect(d.box, RED, f"not person: {d.reason}", 1)
        for x0, y0, x1, y1 in getattr(detector, "focus_crops", []) or []:
            cv2.rectangle(img, (int(x0 * s), int(y0 * s)), (int(x1 * s), int(y1 * s)), CYAN,
                          max(1, int(k)))
            _label(img, "zoom", (int(x0 * s) + 2, int(y1 * s) - int(4 * k)), CYAN, k)
    f = res.follow
    for t in res.tracks:
        is_target = res.target is not None and t.id == res.target.id
        if is_target and t.misses:
            rect(t.predicted_box(res.timestamp), ORANGE, f"TARGET #{t.id} (predicted)", 2)
        elif t.misses:
            continue
        elif is_target:
            dist = f"{'<' if f.distance_is_upper_bound else ''}{f.distance_m:.1f}m"
            rect(t.box, GREEN, f"TARGET #{t.id} {dist}", 3)
        elif t.confirmed:
            rect(t.box, YELLOW, f"person #{t.id}")
        else:
            rect(t.box, GRAY, "checking...", 1)
    sh = getattr(res, "shadow", None)
    if sh and sh.get("box") is not None:
        rect(sh["box"], MAGENTA, f"{sh['source'].upper()} {math.hypot(sh['x_m'], sh['y_m']):.1f}m", 1)
    if f.has_target:
        tx = int(W / 2 + f.x_offset * W / 2)
        y_bar = H - int(12 * k)
        cv2.line(img, (W // 2, y_bar), (tx, y_bar), STATE_COLORS[res.state], max(1, int(3 * k)))
        cv2.line(img, (W // 2, H - int(20 * k)), (W // 2, H - int(4 * k)), WHITE, max(1, int(k)))

    if not panel:
        _label(img, f"{title} | {fps:4.1f} FPS | {res.state.value}", (8, int(20 * k)), WHITE, k)
        return img
    height = max(H, int(BASE_H * k))
    return np.hstack([_pad_to(img, height), status_panel(res, fps, title, height, last_event, k)])


def status_panel(res: FrameResult, fps: float, title: str, height: int,
                 last_event: tuple[str, float] | None = None, k: float = 1.0) -> np.ndarray:
    """The status panel, `PANEL_W * k` wide. Laid out in base units (480 high), drawn at k."""
    p = np.full((height, int(round(PANEL_W * k)), 3), DARK, np.uint8)
    pen = _Pen(p, k)
    base_h = height / k
    f = res.follow
    y = 24
    pen.text(title[:34], (12, y), 0.45, (200, 200, 200))
    y += 20
    pen.text(f"{fps:4.1f} FPS   frame {res.frame_id}   {res.processing_ms:4.0f} ms", (12, y), 0.45,
             (200, 200, 200))

    # State badge
    y += 18
    color = STATE_COLORS[res.state]
    pen.rect((12, y), (PANEL_W - 12, y + 34), color, -1)
    label = res.state.value + (f"  #{res.target.id}" if res.target is not None else "")
    pen.text(label, (22, y + 24), 0.7, (0, 0, 0), 2)

    # Zone indicator
    y += 52
    pen.text("POSITION", (12, y), 0.45, (180, 180, 180))
    y += 8
    bw = (PANEL_W - 24 - 8) // 3
    for i, zone in enumerate((Zone.LEFT, Zone.CENTER, Zone.RIGHT)):
        x0 = 12 + i * (bw + 4)
        active = f.zone == zone
        pen.rect((x0, y), (x0 + bw, y + 34), color if active else MID, -1)
        pen.text(zone.value, (x0 + 8, y + 23), 0.5, (0, 0, 0) if active else (200, 200, 200), 1)
    y += 44
    pen.line((12, y), (PANEL_W - 12, y), MID, 2)
    if f.has_target:
        mx = 12 + (f.x_offset + 1) / 2 * (PANEL_W - 24)
        pen.circle((mx, y), 6, color)
        pen.text(f"x {f.x_offset:+.2f}   bearing {f.bearing_deg:+5.1f} deg", (12, y + 22), 0.45, WHITE)

    # Distance
    y += 50
    pen.text("DISTANCE", (12, y), 0.45, (180, 180, 180))
    dist = "--" if f.distance_m is None else (
        f"{'< ' if f.distance_is_upper_bound else ''}{f.distance_m:.2f} m")
    pen.text(dist, (12, y + 34), 1.0, WHITE, 2)
    if f.has_target:
        # Filter details: this frame's raw measurement and the filtered approach speed.
        raw = "--" if f.distance_raw_m is None else f"{f.distance_raw_m:.2f}"
        move = ("approaching" if f.distance_rate_mps < -0.05 else
                "moving away" if f.distance_rate_mps > 0.05 else "steady")
        pen.text(f"raw {raw} m  |  {f.distance_rate_mps:+.2f} m/s {move}", (12, y + 54), 0.4,
                 (180, 180, 180))
        if f.rejected:
            pen.text("OUTLIER IGNORED", (170, y + 34), 0.45, ORANGE, 1)

    # Confidence + reliability
    y += 72
    pen.text(f"CONFIDENCE  {res.confidence:.2f}", (12, y), 0.45, (180, 180, 180))
    y += 8
    pen.rect((12, y), (PANEL_W - 12, y + 12), MID, -1)
    pen.rect((12, y), (12 + res.confidence * (PANEL_W - 24), y + 12),
             GREEN if res.confidence >= 0.5 else ORANGE, -1)
    y += 32
    pen.text("RELIABLE" if res.reliable else "NOT RELIABLE", (12, y), 0.55,
             GREEN if res.reliable else ORANGE, 2)
    for r in res.reasons[:3]:
        y += 18
        pen.text("- " + r.replace("_", " "), (16, y), 0.42, (200, 200, 200))

    # GNC target error (body frame: x forward, y left; yaw + = left) and commands
    y = max(y + 26, base_h - 112)
    g = res.gnc
    if g is not None and g.valid:
        sig = f" (+-{max(g.sigma_x_m, g.sigma_y_m):.2f})" if g.sigma_x_m is not None else ""
        pen.text(f"GNC  x {g.x_m:+.2f}  y {g.y_m:+.2f} m{sig}", (12, y), 0.42, CYAN)
        pen.text(f"err  range {g.range_error_m:+.2f} m   yaw {math.degrees(g.yaw_error_rad):+5.1f} deg",
                 (12, y + 18), 0.42, CYAN)
    y += 40
    sh = getattr(res, "shadow", None)
    if sh:
        diff = "" if sh.get("delta_m") is None else f"  diff {sh['delta_m']:.2f} m"
        pen.text(f"{sh['source'].upper()}  x {sh['x_m']:+.2f}  y {sh['y_m']:+.2f} m{diff}", (12, y - 4),
                 0.42, MAGENTA)
        y += 18
    pen.text(f"CMD  fwd {f.forward_mps:+.2f} m/s   yaw {f.yaw_rate_dps:+5.1f} deg/s",
             (12, y), 0.42, WHITE)
    if last_event and res.timestamp - last_event[1] < 2.0:
        pen.text(f"EVENT: {last_event[0]}", (12, y + 22), 0.5, YELLOW, 1)
    pen.text("q quit  r reset  click select  d debug", (12, base_h - 14), 0.4, (150, 150, 150))
    return p


def view_scale(frame_w: int, frame_h: int, display_height: int | None = None) -> float:
    """How much the camera image is enlarged in the window (use it to map mouse clicks back)."""
    if display_height:
        return display_height / frame_h
    return display_scale(frame_w)


def display_scale(frame_w: int) -> float:
    """Default size: tiny AI-deck frames are shown 2x; HD frames at most 960 px wide."""
    if frame_w < 480:
        return 2.0
    return min(1.0, 960.0 / frame_w)


def _pad_to(img: np.ndarray, height: int) -> np.ndarray:
    if img.shape[0] >= height:
        return img
    pad = np.full((height - img.shape[0], img.shape[1], 3), DARK, np.uint8)
    return np.vstack([img, pad])


def _text(img, text, org, scale, color, thick=1):
    cv2.putText(img, text, org, FONT, scale, color, thick, cv2.LINE_AA)


def _label(img, text, org, color, k: float = 1.0):
    scale, thick = 0.5 * k, max(1, int(round(k)))
    (tw, th), base = cv2.getTextSize(text, FONT, scale, thick)
    x, y = org
    pad = int(round(2 * k))
    cv2.rectangle(img, (x - pad, y - th - 3 * pad // 2), (x + tw + 3 * pad, y + base), (0, 0, 0), -1)
    cv2.putText(img, text, org, FONT, scale, color, thick, cv2.LINE_AA)
