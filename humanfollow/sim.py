"""A small simulator with ground truth, for testing tracking and distance estimation and for the
demo when no camera or person is available.

A virtual camera (on a virtual drone) looks at a room. People are photo cut-outs ("sprites") taken
from the sample images that ship with Ultralytics, placed in the world and drawn with the same
pinhole model as a real camera. Every frame therefore comes with the true distance, bearing,
box and visibility of every person, which real recordings don't have.

What it models: perspective size/position, camera rotation, walking paths, people turning (the
cut-out is narrowed and mirrored), leaving the field of view, being hidden behind a pillar,
distractor people, textured walls, sensor noise, and the AI-deck's grayscale low-res images.
What it does not: real 3D bodies, motion blur, lighting changes, lens distortion. Results are a
sanity check and a way to find limits; confirm them with real recordings (tools/evaluate_tracking.py).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from .follow import classify_zone, focal_px

ASSET_DIR = Path(__file__).resolve().parents[1] / "sim_assets"

CAMERA_MODES = {
    # name: (width, height, hfov_deg, grayscale)
    "webcam": (640, 480, 70.0, False),
    "webcam-hd": (1280, 720, 70.0, False),       # same webcam at 1280x720 (--long-range)
    "aideck": (324, 244, 87.0, True),            # classic wifi-img-streamer
    "nanocockpit": (160, 160, 87.0, True),       # NanoCockpit default (HALF)
    "nanocockpit-full": (320, 320, 87.0, True),  # NanoCockpit FULL
}


# -- sprites ---------------------------------------------------------------------------------

@dataclass
class Sprite:
    bgr: np.ndarray
    alpha: np.ndarray       # uint8 mask, 255 = person

    @property
    def aspect(self) -> float:
        return self.bgr.shape[1] / self.bgr.shape[0]


def load_sprites(detector=None) -> list[Sprite]:
    """Cut-outs of full-body people. Made once with GrabCut from Ultralytics' sample images and
    cached in sim_assets/."""
    files = sorted(ASSET_DIR.glob("person_*.png"))
    if not files:
        if detector is None:
            from .detector import YoloPersonDetector
            detector = YoloPersonDetector()
        _extract_sprites(detector)
        files = sorted(ASSET_DIR.glob("person_*.png"))
    sprites = []
    for f in files:
        rgba = cv2.imread(str(f), cv2.IMREAD_UNCHANGED)
        sprites.append(Sprite(np.ascontiguousarray(rgba[:, :, :3]), np.ascontiguousarray(rgba[:, :, 3])))
    if not sprites:
        raise RuntimeError("Could not make person sprites from the Ultralytics sample images")
    return sprites


def _extract_sprites(detector=None) -> None:
    """Cuts the full-body people out of Ultralytics' bus.jpg with the YOLO segmentation model
    (yolo11n-seg.pt, downloaded once)."""
    import ultralytics
    from ultralytics import YOLO
    ASSET_DIR.mkdir(exist_ok=True)
    img = cv2.imread(str(Path(ultralytics.__file__).parent / "assets" / "bus.jpg"))
    h, w = img.shape[:2]
    r = YOLO("yolo11n-seg.pt").predict(img, classes=[0], retina_masks=True, verbose=False)[0]
    n = 0
    for box, score, mask in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy(),
                                r.masks.data.cpu().numpy()):
        x1, y1, x2, y2 = box.astype(int)
        # Only whole people: not cut off by the image border, standing, reasonably large.
        if (score < 0.5 or x1 < 5 or y1 < 5 or x2 > w - 5 or y2 > h - 5 or y2 - y1 < 300
                or (y2 - y1) < 1.8 * (x2 - x1)):
            continue
        alpha = (mask > 0.5).astype(np.uint8) * 255
        count, labels, stats, _ = cv2.connectedComponentsWithStats(alpha)
        if count < 2:
            continue
        biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        alpha = np.where(labels == biggest, 255, 0).astype(np.uint8)
        ys, xs = np.nonzero(alpha)
        sl = (slice(ys.min(), ys.max() + 1), slice(xs.min(), xs.max() + 1))
        rgba = np.dstack([img[sl], cv2.GaussianBlur(alpha[sl], (3, 3), 0)])
        scale = 400 / rgba.shape[0]
        rgba = cv2.resize(rgba, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(ASSET_DIR / f"person_{n}.png"), rgba)
        n += 1


# -- world -----------------------------------------------------------------------------------

@dataclass
class Actor:
    """A person walking through waypoints [(t, x, y), ...]; facing follows the walking direction
    unless `facing` [(t, angle_rad), ...] is given."""
    waypoints: list[tuple[float, float, float]]
    sprite: int = 0
    height_m: float = 1.70          # same as the tracker assumes; see the height note in the docs
    facing: list[tuple[float, float]] | None = None
    name: str = "person"

    def pose(self, t: float) -> tuple[float, float, float | None]:
        x, y = _interp(self.waypoints, t)
        if self.facing is not None:
            return x, y, float(np.interp(t, [p[0] for p in self.facing], [p[1] for p in self.facing]))
        x2, y2 = _interp(self.waypoints, t + 0.2)
        if math.hypot(x2 - x, y2 - y) < 1e-3:
            return x, y, None          # standing: faces the camera
        return x, y, math.atan2(y2 - y, x2 - x)


@dataclass
class Pillar:
    x: float
    y: float
    width: float = 0.6
    height: float = 2.5


@dataclass
class Scenario:
    name: str
    description: str
    duration: float
    actors: list[Actor]
    pillars: list[Pillar] = field(default_factory=list)
    drone_start: tuple[float, float, float] = (0.0, 0.0, 0.0)   # x, y, yaw (rad, CCW; +x = ahead)
    closed_loop: bool = False         # the drone flies with the follow commands
    yaw_script: list[tuple[float, float]] | None = None   # (t, yaw rate deg/s, + = right)
    target: int | None = 0            # which actor the tracker is expected to follow


def _interp(points, t):
    ts = [p[0] for p in points]
    return float(np.interp(t, ts, [p[1] for p in points])), float(np.interp(t, ts, [p[2] for p in points]))


def scenarios() -> dict[str, Scenario]:
    """The test scenarios. World: drone starts at (0, 0) looking along +x; +y is to its left."""
    face_cam = math.pi        # facing back toward the drone (-x direction)
    s = [
        Scenario("walk_follow", "Closed loop: the drone follows a person who strolls away "
                 "(~0.4 m/s), weaving left and right, then stops.", 30.0,
                 [Actor([(0, 2.5, 0.0), (3, 2.5, 0.0), (11, 5.5, -1.0), (19, 8.5, 0.8),
                         (25, 10.5, 0.0), (30, 10.5, 0.0)])],
                 closed_loop=True),
        Scenario("cross", "Static camera: a person crosses the view at 4 m, faster each time "
                 "(0.8, 1.5, 2.5 m/s).", 15.0,
                 [Actor([(0, 4.0, 1.6), (2, 4.0, 1.6), (6, 4.0, -1.6), (6.5, 4.0, -1.6),
                         (8.6, 4.0, 1.6), (9.1, 4.0, 1.6), (10.4, 4.0, -1.6), (15, 4.0, -1.6)])]),
        Scenario("turn", "Static camera: a person at 3 m turns around slowly (6 s), then fast "
                 "(2 s), then side-steps.", 14.0,
                 [Actor([(0, 3.0, 0.0), (10, 3.0, 0.0), (12, 3.0, -0.8), (14, 3.0, -0.8)],
                        facing=[(0, face_cam), (2, face_cam), (8, face_cam + 2 * math.pi),
                                (10, face_cam + 4 * math.pi), (14, face_cam + 4 * math.pi)])]),
        Scenario("leave_view", "Static camera: a person leaves the view for about 1.5 s, 4 s and "
                 "8 s, then walks behind a pillar.", 38.0,
                 [Actor([(0, 3.0, 0.0), (2, 3.0, 0.0), (3.5, 3.0, -3.0), (3.8, 3.0, -3.0),
                         (5.3, 3.0, 0.0), (7, 3.0, 0.0), (8.5, 3.0, 3.0), (10.5, 3.0, 3.0),
                         (12, 3.0, 0.0), (14, 3.0, 0.0), (15.5, 3.0, -3.0), (22, 3.0, -3.0),
                         (23.5, 3.0, 0.0), (26, 3.0, 0.0), (27, 3.4, 0.6), (31, 3.4, -1.6),
                         (33, 3.4, -1.6), (36, 3.4, 0.0), (38, 3.4, 0.0)])],
                 pillars=[Pillar(2.3, -0.55, 0.7, 2.5)]),
        Scenario("range", "Static camera: a person walks straight away from 1 m to 20 m, facing "
                 "the camera.", 40.0,
                 [Actor([(0, 1.0, 0.0), (2, 1.0, 0.0), (40, 20.0, 0.0)],
                        facing=[(0, face_cam), (40, face_cam)])]),
        Scenario("two_people", "Static camera: a second person walks between the camera and the "
                 "target, then stands next to it.", 20.0,
                 [Actor([(0, 3.5, 0.3), (20, 3.5, 0.3)], sprite=0, name="target"),
                  Actor([(0, 2.4, -3.0), (3, 2.4, -3.0), (7, 2.4, 2.0), (9, 2.4, 2.0),
                         (12, 3.5, 1.0), (20, 3.5, 1.0)], sprite=1, name="distractor")]),
        Scenario("hallway", "Static camera: a person walks down a hallway to 30 m (0.8 m/s, weaving "
                 "slightly), waits, and walks back to 10 m.", 66.0,
                 [Actor([(0, 2.0, 0.0), (3, 2.0, 0.0), (12, 9.0, 0.4), (21, 16.0, -0.4),
                         (30, 23.0, 0.3), (38.5, 30.0, 0.0), (41.5, 30.0, 0.0),
                         (66, 10.0, 0.0)])]),
        Scenario("walls_only", "No people: the camera turns a full circle in the room. Every "
                 "'person' found is a false positive.", 20.0, [],
                 yaw_script=[(0, 18.0), (20, 18.0)], target=None),
    ]
    return {sc.name: sc for sc in s}


# -- rendering -------------------------------------------------------------------------------

@dataclass
class ActorTruth:
    visible_frac: float          # share of the person's pixels that are in view and not hidden
    box: np.ndarray | None       # tight box of the visible pixels
    full_box: np.ndarray | None  # box of the whole person, even outside the image
    distance_m: float            # horizontal distance camera -> person
    bearing_deg: float           # + = right of the optical axis
    x_offset: float              # -1..1 of the person's centre, like the tracker's
    in_front: bool


class Renderer:
    def __init__(self, mode: str = "webcam", camera_height_m: float = 1.0, seed: int = 0,
                 sprites: list[Sprite] | None = None, sensor_look: bool | None = None):
        self.width, self.height, self.hfov_deg, self.gray = CAMERA_MODES[mode]
        # The AI-deck's HM01B0 images are dark, soft and strongly vignetted (see a real frame in
        # NanoCockpit's pulp-frontnet inputs.hex); clean renders are not. Off by default, so
        # results stay comparable with earlier runs (simulate.py --sensor-look turns it on).
        self.sensor_look = bool(sensor_look)
        self.f = focal_px(self.width, self.hfov_deg)
        self.cx, self.cy = self.width / 2, self.height / 2
        self.cam_h = camera_height_m
        self.sprites = sprites or load_sprites()
        self.rng = np.random.default_rng(seed)
        self.pano = _panorama(int(round(2 * math.pi * self.f)), self.height,
                              int(self.cy + self.f * self.cam_h / 7.0), seed)
        cols = np.arange(self.width)
        self._col_angles = -np.arctan((cols - self.cx) / self.f)   # + = left of axis
        # Sensor noise: a few precomputed frames, cycled (generating it each frame is slow).
        self._noise = [self.rng.normal(0, 3.0, (self.height, self.width, 3)).astype(np.int16)
                       for _ in range(7)]
        self._frame_no = 0

    def render(self, drone: tuple[float, float, float], actors: list[Actor], pillars: list[Pillar],
               t: float) -> tuple[np.ndarray, list[ActorTruth]]:
        dx0, dy0, yaw = drone
        P = self.pano.shape[1]
        idx = (np.mod(yaw + self._col_angles, 2 * math.pi) / (2 * math.pi) * P).astype(int) % P
        img = self.pano[:, idx].copy()
        ids = np.full((self.height, self.width), -1, np.int16)

        objects = []   # (depth, kind, index, data)
        for i, a in enumerate(actors):
            x, y, facing = a.pose(t)
            objects.append((self._cam(x, y, drone), "actor", i, (x, y, facing)))
        for j, p in enumerate(pillars):
            objects.append((self._cam(p.x, p.y, drone), "pillar", j, p))
        totals = {}
        for (fwd, left), kind, i, data in sorted(objects, key=lambda o: -o[0][0]):
            if fwd < 0.25:
                continue
            u = self.cx - self.f * left / fwd
            if kind == "pillar":
                self._draw_pillar(img, ids, data, fwd, u)
                continue
            a = actors[i]
            x, y, facing = data
            to_cam = math.atan2(dy0 - y, dx0 - x)
            rel = 0.0 if facing is None else _wrap(facing - to_cam)
            sprite = self.sprites[a.sprite % len(self.sprites)]
            h_px = self.f * a.height_m / fwd
            w_px = h_px * sprite.aspect * (0.45 + 0.55 * abs(math.cos(rel)))
            feet = self.cy + self.f * self.cam_h / fwd
            totals[i] = self._draw_sprite(img, ids, sprite, i, u, feet - h_px, w_px, h_px,
                                          back=abs(rel) > math.pi / 2)

        truths = []
        for i, a in enumerate(actors):
            x, y, _ = a.pose(t)
            fwd, left = self._cam(x, y, drone)
            dist = math.hypot(x - dx0, y - dy0)
            bearing = math.degrees(math.atan2(-left, fwd))
            u = self.cx - self.f * left / fwd if fwd > 0.25 else (1e9 if left < 0 else -1e9)
            total, full_box = totals.get(i, (0, None))
            mask = ids == i
            vis = int(mask.sum())
            box = None
            if vis:
                ys, xs = np.nonzero(mask)
                box = np.array([xs.min(), ys.min(), xs.max() + 1, ys.max() + 1], np.float32)
            truths.append(ActorTruth(vis / total if total else 0.0, box, full_box, dist, bearing,
                                     float(np.clip((u - self.cx) / self.cx, -5, 5)), fwd > 0.25))

        img = cv2.GaussianBlur(img, (3, 3), 0.6)
        if self.sensor_look:
            img = self._aideck_look(img)
        self._frame_no += 1
        img = np.clip(img.astype(np.int16) + self._noise[self._frame_no % len(self._noise)]
                      * (2 if self.sensor_look else 1), 0, 255).astype(np.uint8)
        if self.gray:
            img = cv2.cvtColor(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
        return img, truths

    def _aideck_look(self, img: np.ndarray) -> np.ndarray:
        """Darker exposure with a gamma curve, a soft lens, and cos^4-like vignetting."""
        if not hasattr(self, "_vignette"):
            yy, xx = np.mgrid[0:self.height, 0:self.width].astype(np.float32)
            r = np.hypot((xx - self.cx) / self.f, (yy - self.cy) / self.f)   # tan(angle off axis)
            self._vignette = (1.0 / (1.0 + r ** 2) ** 2.2)[:, :, None]
        out = cv2.GaussianBlur(img, (0, 0), 0.9).astype(np.float32) / 255.0
        out = 0.75 * np.power(out, 1.35) * self._vignette
        return np.clip(out * 255.0, 0, 255).astype(np.uint8)

    def _cam(self, x, y, drone):
        dx, dy = x - drone[0], y - drone[1]
        c, s = math.cos(drone[2]), math.sin(drone[2])
        return dx * c + dy * s, -dx * s + dy * c       # forward, left

    def _draw_sprite(self, img, ids, sprite, idx, u, top, w_px, h_px, back):
        h_i, w_i = int(round(h_px)), max(int(round(w_px)), 1)
        if h_i < 2 or h_i > 6 * self.height:
            return 0, None
        src_bgr, src_alpha = sprite.bgr, sprite.alpha
        if back:   # seen from behind: mirrored and a little darker, so it is not identical
            src_bgr = (src_bgr[:, ::-1] * 0.8).astype(np.uint8)
            src_alpha = src_alpha[:, ::-1]
        x0, y0 = int(round(u - w_i / 2)), int(round(top))
        full_box = np.array([x0, y0, x0 + w_i, y0 + h_i], np.float32)
        X0, Y0 = max(x0, 0), max(y0, 0)
        X1, Y1 = min(x0 + w_i, self.width), min(y0 + h_i, self.height)
        # Scale only the part that is on screen (a person 0.3 m away would be huge).
        sx, sy = sprite.bgr.shape[1] / w_i, sprite.bgr.shape[0] / h_i
        alpha_full = cv2.resize(sprite.alpha, (w_i, h_i), interpolation=cv2.INTER_AREA) \
            if h_i <= 2 * self.height else None
        total = int((alpha_full > 127).sum()) if alpha_full is not None else int(
            (sprite.alpha > 127).sum() / (sx * sy))
        if X1 <= X0 or Y1 <= Y0:
            return total, full_box
        src = (slice(int((Y0 - y0) * sy), max(int((Y1 - y0) * sy), int((Y0 - y0) * sy) + 1)),
               slice(int((X0 - x0) * sx), max(int((X1 - x0) * sx), int((X0 - x0) * sx) + 1)))
        bgr = cv2.resize(np.ascontiguousarray(src_bgr[src]), (X1 - X0, Y1 - Y0),
                         interpolation=cv2.INTER_AREA)
        alpha = cv2.resize(np.ascontiguousarray(src_alpha[src]), (X1 - X0, Y1 - Y0),
                           interpolation=cv2.INTER_AREA)
        a = (alpha.astype(np.float32) / 255.0)[:, :, None]
        region = img[Y0:Y1, X0:X1]
        img[Y0:Y1, X0:X1] = (bgr * a + region * (1 - a)).astype(np.uint8)
        ids[Y0:Y1, X0:X1][alpha > 127] = idx
        return total, full_box

    def _draw_pillar(self, img, ids, p: Pillar, fwd, u):
        w = self.f * p.width / fwd
        top = self.cy - self.f * (p.height - self.cam_h) / fwd
        bottom = self.cy + self.f * self.cam_h / fwd
        x0, x1 = int(max(u - w / 2, 0)), int(min(u + w / 2, self.width))
        y0, y1 = int(max(top, 0)), int(min(bottom, self.height))
        if x1 <= x0 or y1 <= y0:
            return
        shade = np.linspace(70, 150, x1 - x0)[None, :, None]
        img[y0:y1, x0:x1] = np.clip(shade * np.array([0.55, 0.75, 1.0]), 0, 255).astype(np.uint8)
        ids[y0:y1, x0:x1] = -2


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _panorama(width: int, height: int, floor_row: int, seed: int) -> np.ndarray:
    """A 360-degree strip of room: walls with bricks, paint, doors, windows, posters, shelves;
    a floor below. Purposely 'busy', to test that walls are not taken for people."""
    rng = np.random.default_rng(seed)
    pano = np.zeros((height, width, 3), np.uint8)
    x = 0
    kinds = ["brick", "paint", "door", "window", "poster", "shelf", "paint", "brick"]
    while x < width:
        w = int(rng.integers(height // 2, height * 3 // 2))
        seg = pano[:floor_row, x:x + w]
        kind = kinds[int(rng.integers(len(kinds)))]
        base = rng.integers(120, 220, 3)
        seg[:] = base
        sh, sw = seg.shape[:2]
        if kind == "brick":
            seg[:] = (70, 90, 150)
            for yy in range(0, sh, 14):
                cv2.line(seg, (0, yy), (sw, yy), (190, 190, 190), 2)
                for xx in range(0 if (yy // 14) % 2 else 20, sw, 40):
                    cv2.line(seg, (xx, yy), (xx, yy + 14), (190, 190, 190), 2)
        elif kind == "door":
            dw = sw // 2
            cv2.rectangle(seg, (sw // 4, sh // 5), (sw // 4 + dw, sh), (40, 60, 90), -1)
            cv2.rectangle(seg, (sw // 4, sh // 5), (sw // 4 + dw, sh), (20, 20, 20), 3)
            cv2.circle(seg, (sw // 4 + dw - 10, sh * 3 // 5), 4, (200, 200, 200), -1)
        elif kind == "window":
            cv2.rectangle(seg, (sw // 6, sh // 6), (sw * 5 // 6, sh // 2), (235, 225, 200), -1)
            for k in range(1, 3):
                xx = sw // 6 + k * (sw * 2 // 3) // 3
                cv2.line(seg, (xx, sh // 6), (xx, sh // 2), (90, 90, 90), 3)
            cv2.line(seg, (sw // 6, sh // 3), (sw * 5 // 6, sh // 3), (90, 90, 90), 3)
        elif kind == "poster":
            px0, py0 = sw // 5, sh // 5
            cv2.rectangle(seg, (px0, py0), (sw - px0, sh // 2 + py0), tuple(int(c) for c in rng.integers(0, 255, 3)), -1)
            for _ in range(5):
                c = tuple(int(v) for v in rng.integers(0, 255, 3))
                cv2.circle(seg, (int(rng.integers(px0, sw - px0)), int(rng.integers(py0, sh // 2 + py0))),
                           int(rng.integers(5, 25)), c, -1)
        elif kind == "shelf":
            for yy in range(sh // 4, sh, sh // 5):
                cv2.rectangle(seg, (5, yy), (sw - 5, yy + 6), (60, 50, 40), -1)
                xx = 10
                while xx < sw - 15:
                    bw = int(rng.integers(6, 16))
                    c = tuple(int(v) for v in rng.integers(30, 220, 3))
                    cv2.rectangle(seg, (xx, yy - int(rng.integers(20, 40))), (xx + bw, yy), c, -1)
                    xx += bw + 2
        cv2.line(seg, (0, 0), (0, sh), (60, 60, 60), 2)
        x += w
    floor = np.linspace(110, 60, height - floor_row)[:, None, None] * np.array([0.9, 1.0, 1.1])
    pano[floor_row:] = np.clip(floor, 0, 255).astype(np.uint8)
    cv2.line(pano, (0, floor_row), (width, floor_row), (40, 40, 40), 2)
    noise = rng.normal(0, 4, pano.shape)
    return np.clip(pano.astype(np.float32) + noise, 0, 255).astype(np.uint8)


# -- simulation loop -------------------------------------------------------------------------

class Drone:
    """Forward speed and yaw rate follow the commands with a first-order lag."""

    def __init__(self, x, y, yaw, tau: float = 0.3):
        self.x, self.y, self.yaw = x, y, yaw
        self.v = self.w = 0.0
        self.tau = tau
        self.trail: list[tuple[float, float]] = [(x, y)]

    def step(self, forward_mps: float, yaw_rate_dps: float, dt: float) -> None:
        k = min(dt / self.tau, 1.0)
        self.v += (forward_mps - self.v) * k
        self.w += (-math.radians(yaw_rate_dps) - self.w) * k     # + command = clockwise
        self.yaw += self.w * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.trail.append((self.x, self.y))

    @property
    def pose(self):
        return self.x, self.y, self.yaw


def gt_zone(truth: ActorTruth, center_band: float) -> str | None:
    if truth.visible_frac <= 0:
        return None
    return classify_zone(truth.x_offset, center_band).value


def draw_minimap(scenario: Scenario, drone: Drone, t: float, hfov_deg: float,
                 estimate: tuple[float, float] | None, trails: list[list[tuple[float, float]]],
                 size: tuple[int, int] = (300, 480)) -> np.ndarray:
    """Top-down view: drone (blue) with its field of view, people (target green), the tracker's
    estimate of the target position (red cross), and walls/pillars."""
    W, H = size
    k = max(1.0, H / 480)          # text and marker size for a bigger window
    img = np.full((H, W, 3), (32, 32, 32), np.uint8)
    pts = [(p[1], p[2]) for a in scenario.actors for p in a.waypoints] + drone.trail + \
          [(scenario.drone_start[0], scenario.drone_start[1])]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    x0, x1 = min(xs) - 1.5, max(xs) + 1.5
    y0, y1 = min(ys) - 1.5, max(ys) + 1.5
    map_h = W
    scale = min(W / (y1 - y0), map_h / (x1 - x0))

    def px(x, y):   # world (x ahead, y left) -> image (up, left)
        return int(W / 2 - (y - (y0 + y1) / 2) * scale), int(map_h / 2 - (x - (x0 + x1) / 2) * scale)

    for gx in range(int(math.floor(x0)), int(math.ceil(x1)) + 1):
        cv2.line(img, px(gx, y0), px(gx, y1), (45, 45, 45), 1)
    for gy in range(int(math.floor(y0)), int(math.ceil(y1)) + 1):
        cv2.line(img, px(x0, gy), px(x1, gy), (45, 45, 45), 1)
    for p in scenario.pillars:
        c = px(p.x, p.y)
        r = max(int(p.width / 2 * scale), 2)
        cv2.rectangle(img, (c[0] - r, c[1] - r), (c[0] + r, c[1] + r), (110, 140, 180), -1)
    for trail in trails + [drone.trail]:
        for a, b in zip(trail[:-1], trail[1:]):
            cv2.line(img, px(*a), px(*b), (90, 90, 90), 1)
    # Field of view
    fov = math.radians(hfov_deg) / 2
    reach = 6.0
    for s in (-1, 1):
        a = drone.yaw + s * fov
        cv2.line(img, px(drone.x, drone.y), px(drone.x + reach * math.cos(a), drone.y + reach * math.sin(a)),
                 (200, 140, 60), 1)
    for i, a in enumerate(scenario.actors):
        x, y, _ = a.pose(t)
        color = (60, 220, 60) if i == scenario.target else (0, 210, 255)
        cv2.circle(img, px(x, y), int(6 * k), color, -1)
    tri = [(0.35, 0), (-0.2, 0.18), (-0.2, -0.18)]
    c, s = math.cos(drone.yaw), math.sin(drone.yaw)
    poly = np.array([px(drone.x + dx * c - dy * s, drone.y + dx * s + dy * c) for dx, dy in tri])
    cv2.fillPoly(img, [poly], (255, 160, 60))
    if estimate is not None:
        ex, ey = px(*estimate)
        c = int(6 * k)
        cv2.line(img, (ex - c, ey - c), (ex + c, ey + c), (60, 60, 230), max(2, int(2 * k)))
        cv2.line(img, (ex - c, ey + c), (ex + c, ey - c), (60, 60, 230), max(2, int(2 * k)))
    y = map_h + int(22 * k)
    for line in [f"SIM {scenario.name}   t = {t:5.1f} s",
                 "blue: drone + field of view", "green: target   yellow: other person",
                 "red x: tracker's estimate", "grid: 1 m"]:
        cv2.putText(img, line, (int(10 * k), y), cv2.FONT_HERSHEY_SIMPLEX, 0.42 * k, (200, 200, 200),
                    max(1, int(round(k))), cv2.LINE_AA)
        y += int(20 * k)
    return img
