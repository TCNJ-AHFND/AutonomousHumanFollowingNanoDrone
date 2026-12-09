"""Tracking data output: one message per processed frame, in a fixed, versioned format.

The same message goes to any combination of sinks:
  * JSON Lines file (one JSON object per line)  - full detail, easy to load in Python/pandas
  * CSV file (fixed column order)               - spreadsheets, MATLAB, Excel
  * UDP (one JSON object per datagram)          - live consumers on the same or another computer
  * packed binary (pack_crtp)                   - 22-byte packet for the Crazyflie app channel

The format is described field by field in docs/tracking_message.schema.json. Bump
SCHEMA_VERSION when a field changes meaning or is removed; adding fields keeps the version.
"""
from __future__ import annotations

import csv
import json
import socket
import struct
import time
from pathlib import Path
from typing import Any

from .pipeline import FrameResult

SCHEMA_VERSION = 1

CSV_COLUMNS = [
    "schema_version", "frame_id", "timestamp_unix", "t_capture_s", "latency_ms", "source",
    "frame_width", "frame_height", "state", "target_id", "events", "zone", "x_offset",
    "bearing_deg", "bbox_x1", "bbox_y1", "bbox_x2", "bbox_y2", "distance_m",
    "distance_is_upper_bound", "confidence", "detection_score", "reliable", "unreliable_reasons",
    "people_visible", "cmd_forward_mps", "cmd_yaw_rate_dps", "fps",
    "distance_raw_m", "bearing_raw_deg", "distance_rate_mps", "bearing_rate_dps",
    "measurement_rejected",
]

# Target error for GNC (humanfollow/gnc.py): body frame x forward, y left, angles + = LEFT.
# (message field, TargetError attribute, decimals)
GNC_FIELDS = [
    ("gnc_valid", "valid", None),
    ("gnc_measured", "measured", None),
    ("gnc_age_s", "age_s", 3),
    ("gnc_x_m", "x_m", 3),
    ("gnc_y_m", "y_m", 3),
    ("gnc_vx_mps", "vx_mps", 3),
    ("gnc_vy_mps", "vy_mps", 3),
    ("gnc_range_m", "range_m", 3),
    ("gnc_range_rate_mps", "range_rate_mps", 3),
    ("gnc_yaw_rad", "yaw_rad", 4),
    ("gnc_yaw_rate_rps", "yaw_rate_rps", 4),
    ("gnc_elevation_rad", "elevation_rad", 4),
    ("gnc_range_error_m", "range_error_m", 3),
    ("gnc_yaw_error_rad", "yaw_error_rad", 4),
    ("gnc_lateral_error_m", "lateral_error_m", 3),
    ("gnc_setpoint_dx_m", "setpoint_dx_m", 3),
    ("gnc_setpoint_dy_m", "setpoint_dy_m", 3),
    ("gnc_sigma_range_m", "sigma_range_m", 3),
    ("gnc_sigma_yaw_rad", "sigma_yaw_rad", 4),
    ("gnc_sigma_x_m", "sigma_x_m", 3),
    ("gnc_sigma_y_m", "sigma_y_m", 3),
    ("gnc_cov_xy_m2", "cov_xy_m2", 5),
]
CSV_COLUMNS += [name for name, _, _ in GNC_FIELDS]
# Second estimate shown next to the main one (detect_human.py --shadow), body frame like gnc_*.
SHADOW_FIELDS = ["shadow_source", "shadow_x_m", "shadow_y_m", "shadow_z_m", "shadow_phi_rad",
                 "shadow_delta_m"]
CSV_COLUMNS += SHADOW_FIELDS


def make_message(res: FrameResult, source: str, fps: float = 0.0,
                 timestamp_unix: float | None = None, latency_ms: float | None = None) -> dict[str, Any]:
    """Builds the tracking message for one frame. Fields without a value are null (None)."""
    f = res.follow
    w, h = res.frame_size
    t = res.target
    has = t is not None
    box = t.predicted_box(res.timestamp) if has and t.misses else (t.box if has else None)
    return {
        "schema_version": SCHEMA_VERSION,
        "frame_id": res.frame_id,
        "timestamp_unix": round(time.time() if timestamp_unix is None else timestamp_unix, 4),
        "t_capture_s": round(res.timestamp, 4),
        "latency_ms": None if latency_ms is None else round(latency_ms, 1),
        "source": source,
        "frame_width": w,
        "frame_height": h,
        "state": res.state.value,
        "target_id": t.id if has else None,
        "events": list(res.events),
        "zone": f.zone.value if f.zone else None,
        "x_offset": round(f.x_offset, 4) if has else None,
        "bearing_deg": round(f.bearing_deg, 2) if has else None,
        # Normalized 0..1 so consumers don't need the resolution; multiply by width/height for px.
        "bbox": [round(float(box[0]) / w, 4), round(float(box[1]) / h, 4),
                 round(float(box[2]) / w, 4), round(float(box[3]) / h, 4)] if has else None,
        "distance_m": round(f.distance_m, 3) if has and f.distance_m is not None else None,
        "distance_is_upper_bound": bool(f.distance_is_upper_bound) if has else None,
        "confidence": round(res.confidence, 3),
        "detection_score": round(float(t.score), 3) if has and not t.misses else None,
        "reliable": res.reliable,
        "unreliable_reasons": list(res.reasons),
        "people_visible": sum(1 for tr in res.tracks if tr.confirmed and tr.misses == 0),
        "cmd_forward_mps": round(f.forward_mps, 3),
        "cmd_yaw_rate_dps": round(f.yaw_rate_dps, 2),
        "fps": round(fps, 2),
        # Before filtering (null while the target is not detected), and the filters' rates.
        "distance_raw_m": round(f.distance_raw_m, 3) if has and f.distance_raw_m is not None else None,
        "bearing_raw_deg": round(f.bearing_raw_deg, 2) if has and f.bearing_raw_deg is not None else None,
        "distance_rate_mps": round(f.distance_rate_mps, 3) if has else None,
        "bearing_rate_dps": round(f.bearing_rate_dps, 2) if has else None,
        "measurement_rejected": bool(f.rejected) if has else False,
        **_gnc_fields(res),
        **_shadow_fields(res),
    }


def _gnc_fields(res: FrameResult) -> dict[str, Any]:
    g = res.gnc
    out = {}
    for name, attr, digits in GNC_FIELDS:
        v = getattr(g, attr) if g is not None else None
        if attr == "valid" and v is None:
            v = False
        out[name] = round(v, digits) if isinstance(v, float) and digits is not None else v
    return out


def _shadow_fields(res: FrameResult) -> dict[str, Any]:
    sh = getattr(res, "shadow", None) or {}
    out = {"shadow_source": sh.get("source")}
    for key in ("x_m", "y_m", "z_m", "phi_rad", "delta_m"):
        v = sh.get(key)
        out[f"shadow_{key}"] = round(v, 3) if isinstance(v, float) else v
    return out


def to_csv_row(msg: dict[str, Any]) -> list[Any]:
    row = []
    for col in CSV_COLUMNS:
        if col.startswith("bbox_"):
            i = ["bbox_x1", "bbox_y1", "bbox_x2", "bbox_y2"].index(col)
            row.append("" if msg["bbox"] is None else msg["bbox"][i])
        elif col in ("events", "unreliable_reasons"):
            row.append(";".join(msg[col]))
        else:
            v = msg[col]
            row.append("" if v is None else v)
    return row


# Crazyflie app-channel packet (little endian, 22 bytes; app channel payloads are <= 30 bytes).
# Mirrors firmware/tracking_packet.h - keep both in sync.
CRTP_FORMAT = "<BBBbhhHBBIHhh"
CRTP_SIZE = struct.calcsize(CRTP_FORMAT)
CRTP_VERSION = 1
FLAG_TARGET_VALID, FLAG_DETECTED, FLAG_RELIABLE, FLAG_DISTANCE_UPPER_BOUND = 1, 2, 4, 8
ZONE_CODES = {"LEFT": -1, "CENTER": 0, "RIGHT": 1, None: 0}


def pack_crtp(msg: dict[str, Any], seq: int) -> bytes:
    """Compact binary version of a message for the Crazyflie (see firmware/tracking_packet.h)."""
    valid = msg["target_id"] is not None
    flags = ((FLAG_TARGET_VALID if valid else 0)
             | (FLAG_DETECTED if msg["state"] == "TRACKING" else 0)
             | (FLAG_RELIABLE if msg["reliable"] else 0)
             | (FLAG_DISTANCE_UPPER_BOUND if msg["distance_is_upper_bound"] else 0))

    def clamp(v, lo, hi):
        return max(lo, min(hi, int(round(v))))

    return struct.pack(
        CRTP_FORMAT,
        CRTP_VERSION,
        flags,
        (msg["target_id"] or 0) & 0xFF,
        ZONE_CODES[msg["zone"]],
        clamp((msg["x_offset"] or 0.0) * 10000, -10000, 10000),
        clamp((msg["bearing_deg"] or 0.0) * 100, -18000, 18000),
        clamp((msg["distance_m"] or 0.0) * 1000, 0, 65535),
        clamp(msg["confidence"] * 255, 0, 255),
        0,
        int(msg["t_capture_s"] * 1000) & 0xFFFFFFFF,
        seq & 0xFFFF,
        clamp(msg["cmd_forward_mps"] * 1000, -32768, 32767),
        clamp(msg["cmd_yaw_rate_dps"] * 100, -32768, 32767),
    )


def unpack_crtp(data: bytes) -> dict[str, Any]:
    (version, flags, target_id, zone, x_offset, bearing, dist_mm, conf, _res, ts_ms, seq,
     fwd, yaw) = struct.unpack(CRTP_FORMAT, data[:CRTP_SIZE])
    return {
        "version": version, "target_valid": bool(flags & FLAG_TARGET_VALID),
        "detected": bool(flags & FLAG_DETECTED), "reliable": bool(flags & FLAG_RELIABLE),
        "distance_is_upper_bound": bool(flags & FLAG_DISTANCE_UPPER_BOUND),
        "target_id": target_id, "zone": {-1: "LEFT", 0: "CENTER", 1: "RIGHT"}[zone],
        "x_offset": x_offset / 10000, "bearing_deg": bearing / 100, "distance_m": dist_mm / 1000,
        "confidence": conf / 255, "timestamp_ms": ts_ms, "seq": seq,
        "cmd_forward_mps": fwd / 1000, "cmd_yaw_rate_dps": yaw / 100,
    }


class TelemetryWriter:
    """Sends every message to the configured sinks. Use as a context manager."""

    def __init__(self, jsonl: str | None = None, csv_path: str | None = None,
                 udp: str | None = None):
        for path in (jsonl, csv_path):
            if path:
                Path(path).parent.mkdir(parents=True, exist_ok=True)
        self._jsonl = open(jsonl, "w", encoding="utf-8") if jsonl else None
        self._csv_file = open(csv_path, "w", newline="", encoding="utf-8") if csv_path else None
        self._csv = csv.writer(self._csv_file) if self._csv_file else None
        if self._csv:
            self._csv.writerow(CSV_COLUMNS)
        self._udp = None
        if udp:
            host, _, port = udp.rpartition(":")
            self._udp_addr = (host or "127.0.0.1", int(port))
            self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def write(self, msg: dict[str, Any]) -> None:
        line = json.dumps(msg, separators=(",", ":"))
        if self._jsonl:
            self._jsonl.write(line + "\n")
        if self._csv:
            self._csv.writerow(to_csv_row(msg))
        if self._udp:
            try:
                self._udp.sendto(line.encode(), self._udp_addr)
            except OSError:
                pass   # nobody listening is fine

    def close(self) -> None:
        for fobj in (self._jsonl, self._csv_file):
            if fobj:
                fobj.close()
        if self._udp:
            self._udp.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def read_jsonl(path: str) -> list[dict[str, Any]]:
    with open(path, encoding="utf-8") as fobj:
        return [json.loads(line) for line in fobj if line.strip()]
