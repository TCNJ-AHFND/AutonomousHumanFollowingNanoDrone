"""PULP-Frontnet: the CNN that runs onboard the AI-deck's GAP8 in NanoCockpit's follow-me demo,
plus the glue that lets it stand in for the laptop's YOLO detector.

PULP-Frontnet (Palossi et al., IEEE IoT Journal 2021; Apache-2.0, github.com/idsia-robotics/
pulp-frontnet) maps one 160x96 grayscale AI-deck image to the person's pose relative to the drone:
  x, y, z  metres, drone body frame (x forward, y left, z up; ROS "base_link")
  phi      radians, the person's heading relative to the drone (0 = facing the drone)

The original network always outputs a pose: it has no "nobody here" answer. `FrontnetDetector`
therefore drops implausible poses. A model fine-tuned with tools/train_frontnet.py (YOLO as the
teacher, on frames from your own camera and rooms) has a fifth output, the probability that a
person is in view, and is used the same way: --frontnet-model models/<name>.pt.

Brains (detect_human.py --brain):
  yolo      YOLO on the laptop (default)
  frontnet  the onboard network, run on the laptop: preview it with the webcam or simulator
  onboard   the GAP8's own output, read from the NanoCockpit stream (no network on the laptop)
All three end in the same tracker, smoothing, GNC target error and telemetry.
"""
from __future__ import annotations

import math
import urllib.request
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from .detector import Detection

MODEL_DIR = Path(__file__).resolve().parents[1] / "models"
MODEL_URL = "https://raw.githubusercontent.com/idsia-robotics/pulp-frontnet/main/PyTorch/Models/{name}.pt"
INPUT_W, INPUT_H = 160, 96
AIDECK_HALF = 160          # NanoCockpit HALF format: 160x160, the network reads its first 96 rows
AIDECK_HFOV_DEG = 87.0


@dataclass
class Pose:
    x: float        # forward, m
    y: float        # left, m
    z: float        # up, m (relative to the camera)
    phi: float      # person's heading relative to the drone, rad (0 = facing it)
    stm32_timestamp: int = 0   # onboard poses: the Crazyflie's clock at capture (ms)
    presence: float | None = None   # P(person in view), fine-tuned models only

    @property
    def range_m(self) -> float:
        return math.hypot(self.x, self.y)

    @property
    def bearing_deg(self) -> float:
        """Tracker convention: + = right."""
        return -math.degrees(math.atan2(self.y, self.x))


def _build_model(c: int = 32, fc_nodes: int = 1920, outputs: int = 4):
    """PULP-Frontnet architecture (PyTorch/Frontnet/Frontnet.py, same layer names)."""
    import torch.nn as nn

    class ConvBlock(nn.Module):
        def __init__(self, cin, cout, stride):
            super().__init__()
            self.conv1 = nn.Conv2d(cin, cout, 3, stride, 1, bias=False)
            self.bn1 = nn.BatchNorm2d(cout)
            self.relu1 = nn.ReLU()
            self.conv2 = nn.Conv2d(cout, cout, 3, 1, 1, bias=False)
            self.bn2 = nn.BatchNorm2d(cout)
            self.relu2 = nn.ReLU()

        def forward(self, x):
            return self.relu2(self.bn2(self.conv2(self.relu1(self.bn1(self.conv1(x))))))

    class Frontnet(nn.Module):
        def __init__(self):
            super().__init__()
            self.conv = nn.Conv2d(1, c, 5, 2, 2, bias=False)
            self.bn = nn.BatchNorm2d(c)
            self.relu1 = nn.ReLU()
            self.maxpool = nn.MaxPool2d(2, 2)
            self.layer1 = ConvBlock(c, c, 2)
            self.layer2 = ConvBlock(c, 2 * c, 2)
            self.layer3 = ConvBlock(2 * c, 4 * c, 2)
            self.fc = nn.Linear(fc_nodes, outputs)   # x, y, z, phi (+ presence logit)

        def forward(self, x):
            x = self.maxpool(self.relu1(self.bn(self.conv(x))))
            x = self.layer3(self.layer2(self.layer1(x)))
            return self.fc(x.flatten(1))

    return Frontnet()


VARIANTS = {"Frontnet160x32": dict(c=32, fc_nodes=1920), "Frontnet160x16": dict(c=16, fc_nodes=960)}


def model_path(name: str) -> Path:
    """A released variant's name (downloaded on first use) or a .pt file."""
    if name in VARIANTS:
        path = MODEL_DIR / f"{name}.pt"
        if not path.exists():
            MODEL_DIR.mkdir(exist_ok=True)
            print(f"Downloading {name}.pt (PULP-Frontnet, Apache-2.0) ...")
            urllib.request.urlretrieve(MODEL_URL.format(name=name), path)
        return path
    path = Path(name)
    if not path.exists() and (MODEL_DIR / name).exists():
        path = MODEL_DIR / name
    if not path.exists():
        raise FileNotFoundError(f"{name}: not a released variant ({', '.join(VARIANTS)}) or a .pt file")
    return path


def load_network(name: str = "Frontnet160x32"):
    """(torch module, checkpoint dict). Fine-tuned checkpoints keep the original format (weights
    under "model") and add "variant" and "outputs"."""
    import torch
    state = torch.load(model_path(name), map_location="cpu", weights_only=True)
    variant = state.get("variant", name if name in VARIANTS else "Frontnet160x32")
    net = _build_model(**VARIANTS[variant], outputs=int(state.get("outputs", 4)))
    net.load_state_dict(state["model"])
    return net, state


class FrontnetModel:
    """Runs PULP-Frontnet (full precision) on the laptop's GPU or CPU."""

    def __init__(self, name: str = "Frontnet160x32", device: str | None = None):
        import torch
        self.torch = torch
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.net, _ = load_network(name)
        self.net.eval().to(self.device)
        self.has_presence = self.net.fc.out_features == 5
        self.name = Path(name).stem

    def __call__(self, image_96x160: np.ndarray) -> Pose:
        """`image_96x160`: uint8 grayscale, 96 rows x 160 columns, AI-deck optics."""
        t = self.torch.from_numpy(image_96x160.astype(np.float32))[None, None].to(self.device)
        with self.torch.no_grad():
            out = self.net(t)[0].tolist()
        presence = 1 / (1 + math.exp(-out[4])) if self.has_presence else None
        return Pose(*out[:4], presence=presence)


def network_input(frame: np.ndarray, hfov_deg: float) -> np.ndarray:
    """The 160x96 grayscale image the onboard network would see.

    From the AI-deck (160x160, 87 deg): its first 96 rows, as NanoCockpit's pulp-frontnet does.
    From another camera: the image is scaled so one degree spans as many pixels as on the
    AI-deck (a 70 deg webcam becomes ~118 px wide inside the 160 px canvas, the rest padded),
    then the same rows are taken. The angular scale must match, or distances come out wrong.
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    h, w = gray.shape
    if (w, h) == (AIDECK_HALF, AIDECK_HALF) and abs(hfov_deg - AIDECK_HFOV_DEG) < 1:
        return np.ascontiguousarray(gray[:INPUT_H])
    f_deck = (AIDECK_HALF / 2) / math.tan(math.radians(AIDECK_HFOV_DEG) / 2)
    f_cam = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    scale = f_deck / f_cam
    small = cv2.resize(gray, (max(1, round(w * scale)), max(1, round(h * scale))),
                       interpolation=cv2.INTER_AREA)
    canvas = np.full((AIDECK_HALF, AIDECK_HALF), int(gray.mean()), np.uint8)
    sh, sw = small.shape
    # Centre the camera's optical axis on the canvas centre, cropping what doesn't fit.
    y0, x0 = AIDECK_HALF // 2 - sh // 2, AIDECK_HALF // 2 - sw // 2
    src_y0, src_x0 = max(0, -y0), max(0, -x0)
    dst_y0, dst_x0 = max(0, y0), max(0, x0)
    hh = min(sh - src_y0, AIDECK_HALF - dst_y0)
    ww = min(sw - src_x0, AIDECK_HALF - dst_x0)
    canvas[dst_y0:dst_y0 + hh, dst_x0:dst_x0 + ww] = small[src_y0:src_y0 + hh, src_x0:src_x0 + ww]
    return canvas[:INPUT_H]


def pose_box(pose: Pose, frame_w: int, frame_h: int, hfov_deg: float,
             person_height_m: float = 1.7) -> np.ndarray | None:
    """The image box a person at `pose` would have in a frame with this field of view, so the
    tracker, smoothing and GNC code can use a pose exactly like a detection. Its height is chosen
    so that the tracker's distance-from-height formula gives back the pose's range."""
    if pose.x < 0.3:
        return None
    f = (frame_w / 2) / math.tan(math.radians(hfov_deg) / 2)
    u = frame_w / 2 - f * pose.y / pose.x
    v_head = frame_h / 2 - f * pose.z / pose.x
    h = f * person_height_m / pose.x
    w = 0.35 * h
    top = v_head - 0.08 * h
    return np.array([u - w / 2, top, u + w / 2, top + h], dtype=np.float32)


def head_z(box, frame_w: int, frame_h: int, hfov_deg: float, x_m: float) -> float:
    """Height of the head above the camera axis (m), from a person box: the inverse of pose_box()."""
    f = (frame_w / 2) / math.tan(math.radians(hfov_deg) / 2)
    v_head = box[1] + 0.08 * (box[3] - box[1])
    return x_m * (frame_h / 2 - v_head) / f


def pose_from_target_error(err, z_m: float | None = None) -> Pose | None:
    """A Frontnet-style pose from the laptop's GNC target error, to send to the drone as
    "offboard inference". phi is set so NanoCockpit's controller holds the drone on the current
    line of sight at its follow distance (behind someone walking away, in front of someone
    walking toward it): phi = direction of the target (see docs/gap8_transition.md)."""
    if err is None or not err.valid or err.x_m is None:
        return None
    if z_m is None:
        z_m = err.range_m * math.tan(err.elevation_rad) if err.elevation_rad is not None else 0.0
    return Pose(err.x_m, err.y_m, z_m, err.yaw_rad)


class PoseDetector:
    """Turns a pose source into detections for HumanFollowPipeline."""
    plausible_range_m = (0.3, 8.0)    # Frontnet was trained on people roughly 1-4 m away
    # Fine-tuned models' presence output, with hysteresis so it does not flicker at the threshold:
    # a person appears above `presence_on` and disappears below `presence_off`.
    presence_on, presence_off = 0.6, 0.4

    def __init__(self, hfov_deg: float, person_height_m: float = 1.7, name: str = "pose"):
        self.hfov_deg = hfov_deg
        self.person_height_m = person_height_m
        self.name = name
        self.last_pose: Pose | None = None
        self.focus_crops: list = []
        self.device_name = "-"
        self.present = False

    def pose(self, frame: np.ndarray) -> Pose | None:
        raise NotImplementedError

    def detect(self, frame: np.ndarray, focus=None) -> list[Detection]:
        p = self.last_pose = self.pose(frame)
        if p is None or not (self.plausible_range_m[0] <= p.x <= self.plausible_range_m[1]):
            return []
        if p.presence is not None:
            self.present = p.presence >= (self.presence_off if self.present else self.presence_on)
            if not self.present:
                return []
        box = pose_box(p, frame.shape[1], frame.shape[0], self.hfov_deg, self.person_height_m)
        return [] if box is None else [Detection(box, 0.9 if p.presence is None else p.presence)]


class FrontnetDetector(PoseDetector):
    """--brain frontnet: the onboard network, run on the laptop."""

    def __init__(self, hfov_deg: float, person_height_m: float = 1.7, model: str = "Frontnet160x32",
                 device: str | None = None):
        self.model = FrontnetModel(model, device)
        super().__init__(hfov_deg, person_height_m, f"PULP-Frontnet ({self.model.name}) on laptop")
        self.device_name = "GPU" if self.model.device == "cuda" else "CPU"

    def pose(self, frame):
        return self.model(network_input(frame, self.hfov_deg))


class OnboardDetector(PoseDetector):
    """--brain onboard: the pose the GAP8 computed for this frame, from the NanoCockpit stream."""

    def __init__(self, source, hfov_deg: float = AIDECK_HFOV_DEG, person_height_m: float = 1.7):
        super().__init__(hfov_deg, person_height_m, "PULP-Frontnet on the GAP8")
        self.source = source
        self.device_name = "GAP8"

    def pose(self, frame):
        return onboard_pose(self.source)


def onboard_pose(source) -> Pose | None:
    """The GAP8's inference attached to the frame `source` returned last (NanoCockpit only)."""
    meta = getattr(source, "metadata", None)
    inf = meta.get("inference") if meta else None
    if not inf or inf["stm32_timestamp"] == 0:
        return None
    return Pose(inf["x"], inf["y"], inf["z"], inf["phi"], inf["stm32_timestamp"])
