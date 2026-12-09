"""Person detection with a COCO-trained YOLO model, with zoomed focus crops around the followed
person and optional tiling, for far-away people."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

PERSON_CLASS = 0  # COCO class id for "person"


@dataclass
class Detection:
    box: np.ndarray          # x1, y1, x2, y2 in pixels
    score: float
    accepted: bool = True
    reason: str = ""         # why the wall/false-positive filter rejected it
    weak: bool = False       # low score: may continue a tracked person, never start one

    @property
    def width(self) -> float:
        return float(self.box[2] - self.box[0])

    @property
    def height(self) -> float:
        return float(self.box[3] - self.box[1])

    @property
    def center(self) -> tuple[float, float]:
        return float(self.box[0] + self.box[2]) / 2, float(self.box[1] + self.box[3]) / 2


class YoloPersonDetector:
    """Wraps an Ultralytics YOLO model and keeps only the "person" class.

    Far-away people are only a few pixels tall, so `tiles=N` also runs the model on an NxN grid
    of overlapping crops. Each crop is upscaled to `imgsz`, which makes distant people several
    times larger to the network. Tiling costs N*N extra inferences, so by default it only runs when
    the full-frame pass found nobody scoring >= `tile_trigger` (search mode: the person is far away
    or not yet found). `always_tile=True` tiles every frame.
    """

    def __init__(self, weights: str = "yolo11n.pt", conf: float = 0.25, imgsz: int = 640,
                 tiles: int = 0, tile_overlap: float = 0.25, tile_trigger: float = 0.4,
                 always_tile: bool = False, device: str | None = None):
        try:
            from ultralytics import YOLO
        except ImportError as e:
            raise ImportError("Person detection needs Ultralytics: pip install ultralytics") from e
        self.model = YOLO(weights)   # downloads the weights the first time
        self.conf = conf
        self.imgsz = imgsz
        self.tiles = tiles
        self.tile_overlap = tile_overlap
        self.tile_trigger = tile_trigger
        self.always_tile = always_tile
        self.tiled_last_frame = False
        self.focus_crops: list[tuple[int, int, int, int]] = []   # zoomed crops of the last frame
        # Use the NVIDIA GPU when PyTorch can see one (unless told otherwise), at half precision.
        import torch
        on_gpu = torch.cuda.is_available() and (device is None or str(device) not in ("cpu", "mps"))
        self.device = (device if device is not None else 0) if on_gpu else (device or "cpu")
        self.half = on_gpu
        index = str(self.device).split(":")[-1]
        self.device_name = (torch.cuda.get_device_name(int(index) if index.isdigit() else 0)
                            if on_gpu else "CPU")
        if not on_gpu and device is None:
            _warn_if_gpu_unused(torch)
        self.name = f"YOLO {weights}" + (f" + {tiles}x{tiles} tiles" if tiles > 1 else "")

    def _predict(self, images: list[np.ndarray]):
        results = self.model.predict(images, imgsz=self.imgsz, conf=self.conf,
                                     quantize=16 if self.half else None,
                                     classes=[PERSON_CLASS], device=self.device, verbose=False)
        for r in results:
            yield r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy()

    def detect(self, frame: np.ndarray, focus: list[np.ndarray] | None = None) -> list[Detection]:
        """`focus`: boxes to also look at zoomed in, typically where the followed person is
        expected. A far-away person is only a few pixels tall in the full frame, which the network
        shrinks further to `imgsz`; a crop around them is enlarged instead (FOCUS_FACTOR x their
        height, at least FOCUS_MIN_PX), so they reach the network several times bigger. The crops
        run in the same batch as the full frame."""
        h, w = frame.shape[:2]
        self.focus_crops = [c for c in (focus_crop(b, w, h) for b in (focus or [])) if c is not None]
        crops = [(0, 0, w, h)] + self.focus_crops
        all_boxes, all_scores = self._run_crops(frame, crops)
        self.tiled_last_frame = self.tiles > 1 and (
            self.always_tile or not any(s >= self.tile_trigger for s in all_scores))
        if self.tiled_last_frame:
            boxes, scores = self._run_crops(frame, tile_grid(w, h, self.tiles, self.tile_overlap))
            all_boxes += boxes
            all_scores += scores
        if not all_boxes:
            return []
        if len(crops) == 1 and not self.tiled_last_frame:
            return [Detection(b, s) for b, s in zip(all_boxes, all_scores)]
        keep = merge_boxes(np.array(all_boxes), np.array(all_scores))
        return [Detection(all_boxes[i], all_scores[i]) for i in keep]

    def _run_crops(self, frame, crops):
        h, w = frame.shape[:2]
        boxes_out, scores_out = [], []
        for (x0, y0, x1, y1), (boxes, scores) in zip(
                crops, self._predict([frame[y0:y1, x0:x1] for x0, y0, x1, y1 in crops])):
            full = (x0, y0, x1, y1) == (0, 0, w, h)
            for box, score in zip(boxes, scores):
                # A box touching a crop's inner edge is probably a person cut in half; the full
                # frame pass (or an overlapping crop) sees them whole.
                if not full and _touches_inner_edge(box, (x0, y0, x1, y1), w, h):
                    continue
                boxes_out.append(box + np.array([x0, y0, x0, y0], dtype=np.float32))
                scores_out.append(float(score))
        return boxes_out, scores_out


def _warn_if_gpu_unused(torch) -> None:
    """The computer has an NVIDIA GPU, but this Python's PyTorch can't use it: say how to fix it."""
    import shutil
    import sys
    if shutil.which("nvidia-smi") is None:
        return
    from importlib.metadata import PackageNotFoundError, version
    try:
        vision = "torchvision==" + version("torchvision").split("+")[0]
    except PackageNotFoundError:
        vision = "torchvision"
    reason = ("this PyTorch is the CPU-only build" if torch.version.cuda is None
              else f"PyTorch has CUDA {torch.version.cuda} but cannot reach the GPU (driver too old?)")
    print(f"WARNING: running on the CPU although an NVIDIA GPU is installed: {reason}.\n"
          f"  Python: {sys.executable}\n"
          f"  Fix:    \"{sys.executable}\" -m pip install --force-reinstall --no-deps "
          f"torch=={torch.__version__.split('+')[0]} {vision} "
          f"--index-url https://download.pytorch.org/whl/cu130")


FOCUS_FACTOR = 3.0      # focus crop side = this x the person's box height ...
FOCUS_MIN_PX = 160      # ... but at least this many pixels
FOCUS_MAX_FRAC = 0.6    # no crop when it would cover more than this share of the image side


def focus_crop(box: np.ndarray, w: int, h: int) -> tuple[int, int, int, int] | None:
    """A square crop centred on `box`, or None when it would be nearly the whole image (the
    person is already big enough in the full frame)."""
    bw, bh = float(box[2] - box[0]), float(box[3] - box[1])
    side = int(max(FOCUS_FACTOR * bh, 1.5 * bw, FOCUS_MIN_PX))
    if side > FOCUS_MAX_FRAC * min(w, h):
        return None
    cx, cy = float(box[0] + box[2]) / 2, float(box[1] + box[3]) / 2
    x0 = int(min(max(cx - side / 2, 0), w - side))
    y0 = int(min(max(cy - side / 2, 0), h - side))
    return x0, y0, x0 + side, y0 + side


def tile_grid(w: int, h: int, n: int, overlap: float) -> list[tuple[int, int, int, int]]:
    """n x n crops covering the frame, each overlapping its neighbours by `overlap`."""
    tw, th = int(w / (n - (n - 1) * overlap)), int(h / (n - (n - 1) * overlap))
    xs = np.linspace(0, w - tw, n).astype(int)
    ys = np.linspace(0, h - th, n).astype(int)
    return [(x, y, x + tw, y + th) for y in ys for x in xs]


def _touches_inner_edge(box, crop, frame_w, frame_h, margin: float = 2.0) -> bool:
    x0, y0, x1, y1 = crop
    bw, bh = x1 - x0, y1 - y0
    return ((x0 > 0 and box[0] <= margin) or (y0 > 0 and box[1] <= margin)
            or (x1 < frame_w and box[2] >= bw - margin) or (y1 < frame_h and box[3] >= bh - margin))


def merge_boxes(boxes: np.ndarray, scores: np.ndarray, iou_thr: float = 0.5,
                contain_thr: float = 0.8) -> list[int]:
    """Greedy NMS that also drops a box mostly contained in a higher-scoring one (the same person
    seen by the full frame and by a tile)."""
    areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    keep: list[int] = []
    for i in np.argsort(-scores):
        for j in keep:
            iw = min(boxes[i, 2], boxes[j, 2]) - max(boxes[i, 0], boxes[j, 0])
            ih = min(boxes[i, 3], boxes[j, 3]) - max(boxes[i, 1], boxes[j, 1])
            inter = max(iw, 0) * max(ih, 0)
            if (inter / (areas[i] + areas[j] - inter + 1e-9) > iou_thr
                    or inter / (min(areas[i], areas[j]) + 1e-9) > contain_thr):
                break
        else:
            keep.append(int(i))
    return keep
