"""Sanity checks that reject detections which are probably walls or other non-people.

The YOLO model is the main wall/person discriminator: it was trained on COCO, where walls are
always background, so a bare wall gives no "person" box at all. These checks catch the rare false
positives that remain (shadows, door frames, blank surfaces in low light). The tracker then
requires several consecutive hits before a detection counts as a person (temporal check).
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .detector import Detection


@dataclass
class FilterConfig:
    min_score: float = 0.40          # detector confidence needed to count as a person
    # Below min_score but at least this: "weak". A weak detection may continue a person the tracker
    # already follows (far-away people score low), but never starts a new one. 0 = off.
    weak_min_score: float = 0.15
    min_height_px: float = 12.0      # smaller than this is too few pixels to trust
    max_aspect: float = 1.6          # width/height; standing/walking people are taller than wide
    min_texture_std: float = 8.0     # gray-level std inside the box; a plain wall is nearly flat
    edge_margin_px: float = 3.0      # a box this close to the frame edge counts as clipped


def is_clipped(det: Detection, frame_w: int, frame_h: int, margin: float) -> tuple[bool, bool]:
    """(clipped horizontally, clipped vertically): the person continues outside the image."""
    x1, y1, x2, y2 = det.box
    return (x1 <= margin or x2 >= frame_w - margin), (y1 <= margin or y2 >= frame_h - margin)


def filter_detections(dets: list[Detection], frame: np.ndarray,
                      cfg: FilterConfig) -> list[Detection]:
    """Marks each detection accepted or rejected (with a reason). Returns the same list."""
    h, w = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    for d in dets:
        clipped_x, clipped_y = is_clipped(d, w, h, cfg.edge_margin_px)
        weak = cfg.weak_min_score > 0 and cfg.weak_min_score <= d.score < cfg.min_score
        if d.score < cfg.min_score and not weak:
            d.accepted, d.reason = False, f"low conf {d.score:.2f}"
        elif d.height < cfg.min_height_px:
            d.accepted, d.reason = False, "too small"
        elif not clipped_y and d.width / max(d.height, 1.0) > cfg.max_aspect:
            # Only judged when the full height is visible; a close-up torso can be wide.
            d.accepted, d.reason = False, "wrong shape"
        elif _texture_std(gray, d.box) < cfg.min_texture_std:
            d.accepted, d.reason = False, "flat surface"
        elif weak:
            # Passed the shape/texture checks, but too unsure to stand on its own.
            d.accepted, d.weak, d.reason = False, True, f"weak {d.score:.2f}"
    return dets


def _texture_std(gray: np.ndarray, box: np.ndarray) -> float:
    x1, y1, x2, y2 = np.round(box).astype(int)
    patch = gray[max(y1, 0):max(y2, 0), max(x1, 0):max(x2, 0)]
    return float(patch.std()) if patch.size else 0.0
