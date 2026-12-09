"""Target error data for guidance, navigation and control (GNC).

Turns the tracked person into a relative-state and error vector a controller can use directly.

Frame and units (the Crazyflie's body frame, right-handed, like ROS REP-103 "FLU"):
  x = forward, y = left, z = up, metres; angles in radians, + = counter-clockwise (to the LEFT)
  seen from above. Note: the older UI/telemetry fields `bearing_deg` and `cmd_yaw_rate_dps`
  use + = RIGHT. Everything in this module uses + = LEFT.

What is measured: the direction to the person (bearing) and the range (from their box height).
What is derived: their position and velocity relative to the drone, the errors against the follow
setpoint (stay `desired_range_m` away, pointed at them), and 1-sigma uncertainties propagated from
the Kalman filters (None when smoothing is off). The velocity is relative to the drone and
expressed in the body frame as observed, so it includes the effect of the drone's own motion and
rotation; add the drone's velocity (from its state estimate) for the person's ground velocity.

    err = pipe.process(frame, t).gnc
    if err.valid and err.reliable:
        yaw_rate_cmd = Kp_yaw * err.yaw_error_rad + Kd_yaw * err.yaw_rate_rps
        vx_cmd       = Kp_x   * err.range_error_m + Kd_x   * err.range_rate_mps
"""
from __future__ import annotations

import math
import struct
from dataclasses import asdict, dataclass

import numpy as np


@dataclass
class GNCConfig:
    desired_range_m: float = 1.5                 # follow distance (the setpoint)
    camera_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0)   # camera in the body frame
    camera_yaw_deg: float = 0.0                  # camera axis vs body x, + = left


@dataclass
class TargetError:
    valid: bool                       # a target is selected (detected or predicted)
    measured: bool = False            # detected in this frame; False = predicted ("coasting")
    reliable: bool = False            # the tracker's reliability verdict (see unreliable_reasons)
    t_capture_s: float = 0.0          # frame capture time (source clock)
    age_s: float | None = None        # time since the last real measurement
    # Relative state, body frame (FLU)
    x_m: float | None = None          # target position, forward
    y_m: float | None = None          # target position, left
    vx_mps: float | None = None       # target velocity relative to the drone
    vy_mps: float | None = None
    range_m: float | None = None      # horizontal distance to the target
    range_rate_mps: float | None = None   # + = moving away
    yaw_rad: float | None = None      # direction of the target, + = left
    yaw_rate_rps: float | None = None
    elevation_rad: float | None = None    # box centre above (+) the camera axis
    range_upper_bound: bool = False   # person cut off by the image: the real range is smaller
    # Errors against the follow setpoint (desired range, target straight ahead)
    range_error_m: float | None = None    # range - desired; + = too far, move forward
    yaw_error_rad: float | None = None    # = yaw_rad; + = turn left (CCW)
    lateral_error_m: float | None = None  # = y_m
    setpoint_dx_m: float | None = None    # move by this (body frame) to reach the follow point
    setpoint_dy_m: float | None = None
    # 1-sigma uncertainties (None when smoothing/filtering is off)
    sigma_range_m: float | None = None
    sigma_yaw_rad: float | None = None
    sigma_range_rate_mps: float | None = None
    sigma_yaw_rate_rps: float | None = None
    sigma_x_m: float | None = None
    sigma_y_m: float | None = None
    cov_xy_m2: float | None = None    # off-diagonal of the 2x2 position covariance

    def as_dict(self) -> dict:
        return asdict(self)

    @property
    def covariance_xy(self) -> np.ndarray | None:
        if self.sigma_x_m is None or self.sigma_y_m is None or self.cov_xy_m2 is None:
            return None
        return np.array([[self.sigma_x_m ** 2, self.cov_xy_m2], [self.cov_xy_m2, self.sigma_y_m ** 2]])


def target_error(follow, t_capture_s: float, reliable: bool, coasting: bool,
                 cfg: GNCConfig | None = None) -> TargetError:
    """`follow` is the pipeline's FollowState for the frame."""
    cfg = cfg or GNCConfig()
    if not follow.has_target or follow.distance_m is None:
        return TargetError(valid=False, t_capture_s=t_capture_s)

    # Camera frame (camera x along its axis): the tracker's bearing is + right, so negate.
    r = float(follow.distance_m)
    psi = -math.radians(follow.bearing_deg)
    r_dot = float(follow.distance_rate_mps)
    psi_dot = -math.radians(follow.bearing_rate_dps)

    # Camera -> body: rotate by the camera's yaw, then add its offset.
    cy, sy = math.cos(math.radians(cfg.camera_yaw_deg)), math.sin(math.radians(cfg.camera_yaw_deg))
    xc, yc = r * math.cos(psi), r * math.sin(psi)
    vxc = r_dot * math.cos(psi) - r * psi_dot * math.sin(psi)
    vyc = r_dot * math.sin(psi) + r * psi_dot * math.cos(psi)
    ox, oy, _ = cfg.camera_offset_m
    x, y = cy * xc - sy * yc + ox, sy * xc + cy * yc + oy
    vx, vy = cy * vxc - sy * vyc, sy * vxc + cy * vyc
    rng = math.hypot(x, y)
    yaw = math.atan2(y, x)
    rng_rate = (x * vx + y * vy) / rng if rng > 1e-6 else 0.0
    yaw_rate = (x * vy - y * vx) / rng ** 2 if rng > 1e-6 else 0.0

    err = TargetError(
        valid=True, measured=not coasting, reliable=reliable, t_capture_s=t_capture_s,
        age_s=(t_capture_s - follow.measured_at) if follow.measured_at is not None else None,
        x_m=x, y_m=y, vx_mps=vx, vy_mps=vy, range_m=rng, range_rate_mps=rng_rate,
        yaw_rad=yaw, yaw_rate_rps=yaw_rate,
        elevation_rad=math.radians(follow.elevation_deg) if follow.elevation_deg is not None else None,
        range_upper_bound=bool(follow.distance_is_upper_bound),
        range_error_m=rng - cfg.desired_range_m, yaw_error_rad=yaw, lateral_error_m=y,
        setpoint_dx_m=(rng - cfg.desired_range_m) * math.cos(yaw),
        setpoint_dy_m=(rng - cfg.desired_range_m) * math.sin(yaw))

    # Uncertainty: propagate the filters' (range, bearing) sigmas through x = r cos psi,
    # y = r sin psi (first order). The camera rotation turns the ellipse with it.
    if follow.distance_sigma_m is not None and follow.bearing_sigma_deg is not None:
        sr, sp = float(follow.distance_sigma_m), math.radians(follow.bearing_sigma_deg)
        J = np.array([[math.cos(psi), -r * math.sin(psi)], [math.sin(psi), r * math.cos(psi)]])
        Rot = np.array([[cy, -sy], [sy, cy]])
        cov = Rot @ J @ np.diag([sr ** 2, sp ** 2]) @ J.T @ Rot.T
        err.sigma_range_m, err.sigma_yaw_rad = sr, sp
        err.sigma_x_m, err.sigma_y_m = float(math.sqrt(cov[0, 0])), float(math.sqrt(cov[1, 1]))
        err.cov_xy_m2 = float(cov[0, 1])
        if follow.distance_rate_sigma_mps is not None:
            err.sigma_range_rate_mps = float(follow.distance_rate_sigma_mps)
        if follow.bearing_rate_sigma_dps is not None:
            err.sigma_yaw_rate_rps = math.radians(follow.bearing_rate_sigma_dps)
    return err


def to_world(err: TargetError, drone_x: float, drone_y: float, drone_yaw_rad: float,
             drone_vx: float = 0.0, drone_vy: float = 0.0) -> dict | None:
    """Target position/velocity and follow point in the world frame, from the drone's pose
    (x, y, yaw CCW from world x) and, optionally, its world velocity."""
    if not err.valid:
        return None
    c, s = math.cos(drone_yaw_rad), math.sin(drone_yaw_rad)
    tx, ty = drone_x + c * err.x_m - s * err.y_m, drone_y + s * err.x_m + c * err.y_m
    fx = drone_x + c * err.setpoint_dx_m - s * err.setpoint_dy_m
    fy = drone_y + s * err.setpoint_dx_m + c * err.setpoint_dy_m
    out = {"target_x_m": tx, "target_y_m": ty, "setpoint_x_m": fx, "setpoint_y_m": fy,
           "setpoint_yaw_rad": drone_yaw_rad + err.yaw_rad}
    if err.vx_mps is not None:
        out["target_vx_mps"] = drone_vx + c * err.vx_mps - s * err.vy_mps
        out["target_vy_mps"] = drone_vy + s * err.vx_mps + c * err.vy_mps
    return out


def from_message(msg: dict) -> TargetError:
    """The TargetError carried by a tracking message's gnc_* fields (JSON/UDP/CSV consumers)."""
    fields = {f: msg.get(f"gnc_{f}") for f in TargetError.__dataclass_fields__
              if f not in ("t_capture_s", "reliable", "range_upper_bound")}
    fields["valid"] = bool(fields.get("valid"))
    fields["measured"] = bool(fields.get("measured"))
    return TargetError(t_capture_s=msg.get("t_capture_s", 0.0), reliable=bool(msg.get("reliable")),
                       range_upper_bound=bool(msg.get("distance_is_upper_bound")),
                       **{k: v for k, v in fields.items() if k in TargetError.__dataclass_fields__})


# -- compact packet for the Crazyflie app channel (mirrors firmware/tracking_packet.h) ---------
GNC_FORMAT = "<BBBBIHhhhhhhhBBBB"
GNC_SIZE = struct.calcsize(GNC_FORMAT)      # 28 bytes (app-channel payloads are <= 30)
GNC_VERSION = 1
GNC_VALID, GNC_MEASURED, GNC_RELIABLE, GNC_RANGE_UPPER_BOUND = 1, 2, 4, 8


def pack_gnc(err: TargetError, seq: int, target_id: int | None = None) -> bytes:
    def i16(v, scale):
        return max(-32768, min(32767, int(round((v or 0.0) * scale))))

    def u8(v, scale):
        return 255 if v is None else max(0, min(255, int(round(v * scale))))

    flags = ((GNC_VALID if err.valid else 0) | (GNC_MEASURED if err.measured else 0)
             | (GNC_RELIABLE if err.reliable else 0)
             | (GNC_RANGE_UPPER_BOUND if err.range_upper_bound else 0))
    return struct.pack(
        GNC_FORMAT, GNC_VERSION, flags, (target_id or 0) & 0xFF, 0,
        int(err.t_capture_s * 1000) & 0xFFFFFFFF, seq & 0xFFFF,
        i16(err.x_m, 100), i16(err.y_m, 100), i16(err.vx_mps, 100), i16(err.vy_mps, 100),
        i16(err.range_error_m, 100), i16(err.yaw_error_rad, 1000), i16(err.yaw_rate_rps, 1000),
        u8(err.sigma_x_m, 100), u8(err.sigma_y_m, 100),
        u8(None if err.sigma_yaw_rad is None else math.degrees(err.sigma_yaw_rad), 10),
        u8(err.age_s, 100))


def unpack_gnc(data: bytes) -> dict:
    (version, flags, target_id, _res, t_ms, seq, x, y, vx, vy, rerr, yerr, yrate, sx, sy, syaw,
     age) = struct.unpack(GNC_FORMAT, data[:GNC_SIZE])
    unk = lambda v, scale: None if v == 255 else v / scale  # noqa: E731
    return {"version": version, "valid": bool(flags & GNC_VALID), "measured": bool(flags & GNC_MEASURED),
            "reliable": bool(flags & GNC_RELIABLE), "range_upper_bound": bool(flags & GNC_RANGE_UPPER_BOUND),
            "target_id": target_id, "t_capture_ms": t_ms, "seq": seq,
            "x_m": x / 100, "y_m": y / 100, "vx_mps": vx / 100, "vy_mps": vy / 100,
            "range_error_m": rerr / 100, "yaw_error_rad": yerr / 1000, "yaw_rate_rps": yrate / 1000,
            "sigma_x_m": unk(sx, 100), "sigma_y_m": unk(sy, 100),
            "sigma_yaw_deg": unk(syaw, 10), "age_s": unk(age, 100)}
