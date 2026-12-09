"""Human-tracking simulation: the real detector and tracker run on rendered camera images whose
ground truth is known (see humanfollow/sim.py).

  python simulate.py                              # demo window, closed-loop following
  python simulate.py --scenario leave_view        # one scenario in the window
  python simulate.py --list                       # what the scenarios are
  python simulate.py --report                     # all scenarios, headless; writes results/sim/
  python simulate.py --report --sim-camera webcam aideck nanocockpit nanocockpit-full

Keys in the window: q quit, space pause, n next scenario, r forget the target, click to select.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from detect_human import add_pipeline_args, build_pipeline
from humanfollow import TelemetryWriter, draw, make_message
from humanfollow.display import fit_height, screen_work_area
from humanfollow.pipeline import PANEL_W
from humanfollow.sim import CAMERA_MODES, Drone, Renderer, draw_minimap, gt_zone, load_sprites, scenarios

VISIBLE_FRAC = 0.35      # a person counts as "visible" when this share of them is in view
MATCH_IOU = 0.3


def iou(a, b) -> float:
    if a is None or b is None:
        return 0.0
    iw = min(a[2], b[2]) - max(a[0], b[0])
    ih = min(a[3], b[3]) - max(a[1], b[1])
    inter = max(iw, 0) * max(ih, 0)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return float(inter / union) if union > 0 else 0.0


def _visible(truth) -> bool:
    return bool(truth.box is not None and truth.visible_frac >= VISIBLE_FRAC
                and truth.box[3] - truth.box[1] >= 6)


def closest_target(truths, est_box, t: float, state: dict, margin: float, grace_s: float):
    """Who the tracker should follow under the closest person policy: the nearest visible person.
    As in the tracker, anyone within `margin` of the nearest distance also counts (two people side
    by side), and so does a person who stopped being the closest less than `grace_s` ago (the
    tracker waits before switching). Returns the index of the person to score against."""
    seen = [i for i, tr in enumerate(truths) if _visible(tr)]
    if seen:
        nearest = min(seen, key=lambda i: truths[i].distance_m)
        for i in seen:
            if truths[i].distance_m <= truths[nearest].distance_m * (1.0 + margin):
                state["ok_until"][i] = t + grace_s
        state["last"] = nearest
    for i, until in state["ok_until"].items():
        if until >= t and truths[i].box is not None and iou(est_box, truths[i].box) >= MATCH_IOU:
            return i
    return state["last"]


def run_scenario(sc, pipe, renderer, dt: float, show: bool, writer=None, telemetry=None,
                 window: str = "Human tracking simulation", display_height: int | None = None):
    """Runs one scenario. Returns the per-frame records (None if the user quit, 'next' to skip)."""
    pipe.reset()
    drone = Drone(*sc.drone_start)
    band = pipe.zones.center_band
    tracker = pipe.tracker
    closest = {"ok_until": {}, "last": sc.target}   # scoring state for the closest person policy
    records = []
    trails = [[] for _ in sc.actors]
    fps, last = 0.0, time.perf_counter()
    t, paused = 0.0, False
    while t <= sc.duration + 1e-9:
        if show and paused:
            key = cv2.waitKey(50) & 0xFF
            if key == ord(" "):
                paused = False
            elif key in (ord("q"), 27):
                return None
            continue
        frame, truths = renderer.render(drone.pose, sc.actors, sc.pillars, t)
        res = pipe.process(frame, t)
        now = time.perf_counter()
        fps = 0.9 * fps + 0.1 / max(now - last, 1e-6) if records else 0.0
        last = now
        msg = make_message(res, f"sim:{sc.name}", fps, latency_ms=res.processing_ms)
        if telemetry:
            telemetry.write(msg)
        for i, a in enumerate(sc.actors):
            x, y, _ = a.pose(t)
            trails[i].append((x, y))

        # Compare with ground truth.
        est_box = None
        if res.target is not None:
            est_box = res.target.predicted_box(t) if res.target.misses else res.target.box
        # The person the tracker should follow: the scenario's target, or with the closest person
        # policy and several people in the scene, whoever is closest.
        target_idx = sc.target
        if sc.target is not None and len(truths) > 1 and tracker.follow_closest and not tracker._pinned:
            target_idx = closest_target(truths, est_box, t, closest, tracker.closer_margin,
                                        tracker.switch_after_s + 0.5)
        gt = truths[target_idx] if target_idx is not None and truths else None
        gt_visible = bool(gt and _visible(gt))
        others = [tr for i, tr in enumerate(truths) if i != target_idx]
        match_target = gt is not None and iou(est_box, gt.box) >= MATCH_IOU
        match_other = any(iou(est_box, o.box) >= MATCH_IOU for o in others)
        visible_boxes = [tr.box for tr in truths if tr.box is not None and tr.visible_frac > 0.1]
        false_people = sum(1 for tr in res.tracks if tr.confirmed and tr.misses == 0
                           and not any(iou(tr.box, b) >= MATCH_IOU for b in visible_boxes))
        f = res.follow
        records.append({
            "t": round(t, 3), "state": res.state.value, "target_id": msg["target_id"],
            "events": ";".join(res.events), "confidence": res.confidence, "reliable": res.reliable,
            "reasons": ";".join(res.reasons),
            "est_distance": f.distance_m if f.has_target else None,
            "est_upper_bound": f.distance_is_upper_bound if f.has_target else None,
            "est_bearing": f.bearing_deg if f.has_target else None,
            "est_x_offset": f.x_offset if f.has_target else None,
            "est_zone": f.zone.value if f.zone else None,
            "gt_visible": gt_visible, "gt_visible_frac": None if gt is None else round(gt.visible_frac, 3),
            "gt_distance": None if gt is None else gt.distance_m,
            "gt_bearing": None if gt is None else gt.bearing_deg,
            "gt_x_offset": None if gt is None else gt.x_offset,
            "gt_zone": None if gt is None else gt_zone(gt, band),
            "gt_box_h": None if gt is None or gt.box is None else float(gt.box[3] - gt.box[1]),
            "match_target": match_target, "match_other": match_other and not match_target,
            "false_people": false_people,
            "drone_x": drone.x, "drone_y": drone.y, "drone_yaw": drone.yaw,
            "raw_distance": f.distance_raw_m if f.has_target else None,
            "raw_bearing": f.bearing_raw_deg if f.has_target else None,
            "rejected": bool(f.rejected), "cmd_fwd": f.forward_mps, "cmd_yaw": f.yaw_rate_dps,
            # GNC target error vs ground truth (body frame FLU: x forward, y left)
            "gnc_valid": bool(res.gnc and res.gnc.valid),
            "gnc_x": res.gnc.x_m if res.gnc and res.gnc.valid else None,
            "gnc_y": res.gnc.y_m if res.gnc and res.gnc.valid else None,
            "gnc_vx": res.gnc.vx_mps if res.gnc and res.gnc.valid else None,
            "gnc_vy": res.gnc.vy_mps if res.gnc and res.gnc.valid else None,
            "gnc_yaw": res.gnc.yaw_rad if res.gnc and res.gnc.valid else None,
            "gnc_cov": (res.gnc.covariance_xy.tolist() if res.gnc and res.gnc.valid
                        and res.gnc.covariance_xy is not None else None),
            "gt_x": None if gt is None else gt.distance_m * math.cos(math.radians(-gt.bearing_deg)),
            "gt_y": None if gt is None else gt.distance_m * math.sin(math.radians(-gt.bearing_deg)),
        })

        if show or writer is not None:
            vis = draw(frame, res, fps, f"SIM {sc.name} | {renderer.width}x{renderer.height}",
                       center_band=band, last_event=pipe.last_event, detector=pipe.detector,
                       display_height=display_height)
            estimate = None
            if f.has_target and f.distance_m:
                a = drone.yaw - math.radians(f.bearing_deg)
                estimate = (drone.x + f.distance_m * math.cos(a), drone.y + f.distance_m * math.sin(a))
            mm = draw_minimap(sc, drone, t, renderer.hfov_deg, estimate, trails,
                              (int(round(PANEL_W * vis.shape[0] / 480)), vis.shape[0]))
            vis = np.hstack([vis, mm])
            if writer is not None:
                writer.write(vis)
            if show:
                cv2.imshow(window, vis)
                if records and len(records) == 1:
                    cv2.moveWindow(window, 0, 0)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    return None
                if key == ord("n"):
                    return "next"
                if key == ord(" "):
                    paused = True
                if key == ord("r"):
                    pipe.tracker.reset_target()

        if sc.closed_loop:
            drone.step(f.forward_mps, f.yaw_rate_dps, dt)
        elif sc.yaw_script:
            rate = float(np.interp(t, [p[0] for p in sc.yaw_script], [p[1] for p in sc.yaw_script]))
            drone.step(0.0, rate, dt)
        t += dt
    return records


# -- metrics ---------------------------------------------------------------------------------

def summarize(name: str, rec: list[dict], band: float, target_distance: float, dt: float) -> dict:
    vis = [r for r in rec if r["gt_visible"]]
    tracked = [r for r in vis if r["state"] == "TRACKING" and r["match_target"]]
    dist_ok = [r for r in tracked if r["est_distance"] and not r["est_upper_bound"]]
    errs = [(r["est_distance"] - r["gt_distance"]) / r["gt_distance"] for r in dist_ok]
    zone_rows = [r for r in tracked if r["gt_zone"] and abs(abs(r["gt_x_offset"]) - band) > 0.05]
    out = {
        "scenario": name,
        "frames": len(rec),
        "target_visible_frames": len(vis),
        "tracked_pct": _pct(len(tracked), len(vis)),
        "coasting_while_visible_pct": _pct(sum(r["state"] == "COASTING" for r in vis), len(vis)),
        "searching_while_visible_pct": _pct(sum(r["state"] == "SEARCHING" for r in vis), len(vis)),
        "wrong_target_frames": sum(r["match_other"] for r in rec),
        "false_person_frames": sum(r["false_people"] > 0 for r in rec),
        "events": {e: sum(e in r["events"].split(";") for r in rec)
                   for e in ("ACQUIRED", "LOST", "REACQUIRED", "SWITCHED")},
        "target_ids": sorted({r["target_id"] for r in tracked if r["target_id"] is not None}),
        "distance_mae_pct": _r(100 * float(np.mean(np.abs(errs)))) if errs else None,
        "distance_bias_pct": _r(100 * float(np.mean(errs))) if errs else None,
        "distance_samples": len(errs),
        "bearing_mae_deg": _r(float(np.mean([abs(r["est_bearing"] - r["gt_bearing"]) for r in tracked])))
        if tracked else None,
        "zone_accuracy_pct": _pct(sum(r["est_zone"] == r["gt_zone"] for r in zone_rows), len(zone_rows)),
    }
    # How trustworthy is the "reliable" flag? A frame is "good" when the target box is right
    # and the distance is within 15 %.
    def good(r):
        return (r["state"] == "TRACKING" and r["match_target"] and r["est_distance"]
                and (r["est_upper_bound"] or abs(r["est_distance"] - r["gt_distance"]) <= 0.15 * r["gt_distance"]))
    flagged = [r for r in rec if r["reliable"]]
    out["reliable_flag_precision_pct"] = _pct(sum(bool(good(r)) for r in flagged), len(flagged))
    bad = [r for r in vis if not good(r)]
    out["unreliable_flag_recall_pct"] = _pct(sum(not r["reliable"] for r in bad), len(bad))
    out["gaps"] = _gaps(rec, dt)
    out.update(smoothness(rec))
    out.update(gnc_accuracy(rec, dt))
    if any(r["drone_x"] for r in rec):
        after = [r for r in rec if r["state"] == "TRACKING"]
        if after:
            d = [r["gt_distance"] for r in after if r["gt_distance"] is not None]
            out["follow_mean_abs_error_m"] = _r(float(np.mean([abs(x - target_distance) for x in d])))
            out["follow_min_distance_m"] = _r(min(d))
    return out


def smoothness(rec) -> dict:
    """Frame-to-frame jitter of the estimate's error (lower = steadier), how much the commands
    jump between frames, and how many measurements were thrown out as outliers."""
    def ok(r):
        return r["state"] == "TRACKING" and r["match_target"] and r["est_distance"] and not r["est_upper_bound"]
    d_steps, b_steps = [], []
    for a, b in zip(rec[:-1], rec[1:]):
        if ok(a) and ok(b):
            d_steps.append(100 * ((b["est_distance"] - b["gt_distance"]) / b["gt_distance"]
                                  - (a["est_distance"] - a["gt_distance"]) / a["gt_distance"]))
            b_steps.append((b["est_bearing"] - b["gt_bearing"]) - (a["est_bearing"] - a["gt_bearing"]))
    yaw_steps = np.diff([r["cmd_yaw"] for r in rec])
    fwd_steps = np.diff([r["cmd_fwd"] for r in rec])
    rms = lambda v: _r(float(np.sqrt(np.mean(np.square(v))))) if len(v) else None  # noqa: E731
    return {"distance_jitter_pct": rms(d_steps), "bearing_jitter_deg": rms(b_steps),
            "yaw_cmd_step_dps": rms(yaw_steps), "forward_cmd_step_mps": rms(fwd_steps),
            "outliers_ignored": sum(r["rejected"] for r in rec)}


def gnc_accuracy(rec, dt) -> dict:
    """How good the GNC target error is against ground truth: position and velocity error, yaw
    error, and whether the reported uncertainty is honest (share of true positions inside the
    68 % and 95 % covariance ellipses; ideal 68 / 95)."""
    # True relative velocity in the body frame, by central differences of the true position.
    for i, r in enumerate(rec):
        a, b = rec[max(i - 1, 0)], rec[min(i + 1, len(rec) - 1)]
        ok = all(v is not None for v in (a["gt_x"], b["gt_x"])) and b["t"] > a["t"]
        r["gt_vx"] = (b["gt_x"] - a["gt_x"]) / (b["t"] - a["t"]) if ok else None
        r["gt_vy"] = (b["gt_y"] - a["gt_y"]) / (b["t"] - a["t"]) if ok else None
    rows = [r for r in rec if r["gnc_valid"] and r["state"] == "TRACKING" and r["match_target"]
            and r["gt_x"] is not None and not r["est_upper_bound"]]
    if not rows:
        return {}
    ex = np.array([[r["gnc_x"] - r["gt_x"], r["gnc_y"] - r["gt_y"]] for r in rows])
    yaw_err = [abs(math.degrees(r["gnc_yaw"] - math.atan2(r["gt_y"], r["gt_x"]))) for r in rows]
    vrows = [r for r in rows if r["gt_vx"] is not None and r["gnc_vx"] is not None]
    ev = np.array([[r["gnc_vx"] - r["gt_vx"], r["gnc_vy"] - r["gt_vy"]] for r in vrows]) if vrows else None
    inside68 = inside95 = n_cov = 0
    for r, e in zip(rows, ex):
        if r["gnc_cov"] is None:
            continue
        cov = np.array(r["gnc_cov"]) + np.eye(2) * 1e-9
        d2 = float(e @ np.linalg.solve(cov, e))
        n_cov += 1
        inside68 += d2 <= 2.279      # chi-square, 2 dof
        inside95 += d2 <= 5.991
    return {
        "gnc_position_rmse_m": _r(float(np.sqrt(np.mean(np.sum(ex ** 2, axis=1))))),
        "gnc_yaw_mae_deg": _r(float(np.mean(yaw_err))),
        "gnc_velocity_rmse_mps": _r(float(np.sqrt(np.mean(np.sum(ev ** 2, axis=1))))) if ev is not None and len(ev) else None,
        "gnc_inside_68pct_ellipse": _pct(inside68, n_cov),
        "gnc_inside_95pct_ellipse": _pct(inside95, n_cov),
    }


def _gaps(rec, dt):
    """Each time the target was out of view (or hidden) and came back: how long it was gone,
    how long until it was tracked again, and whether it kept its id."""
    gaps, i, last_id = [], 0, None
    while i < len(rec):
        if rec[i]["gt_visible"]:
            if rec[i]["state"] == "TRACKING" and rec[i]["match_target"]:
                last_id = rec[i]["target_id"]
            i += 1
            continue
        j = i
        while j < len(rec) and not rec[j]["gt_visible"]:
            j += 1
        gone = (j - i) * dt
        if j >= len(rec) or i == 0 or gone < 0.3:
            i = j
            continue
        k = j
        while k < len(rec) and not (rec[k]["state"] == "TRACKING" and rec[k]["match_target"]):
            k += 1
        back = rec[k] if k < len(rec) else None
        gaps.append({"at_s": rec[i]["t"], "gone_s": _r(gone),
                     "retrack_s": _r((k - j) * dt) if back else None,
                     "same_id": bool(back and last_id is not None and back["target_id"] == last_id)})
        i = j
    return gaps


def binned(rec, key, edges, value=None):
    """tracked-% (or mean of `value`) of target-visible frames, binned by `key`."""
    rows = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        sel = [r for r in rec if r["gt_visible"] and r[key] is not None and lo <= r[key] < hi]
        tracked = [r for r in sel if r["state"] == "TRACKING" and r["match_target"]]
        errs = [100 * (r["est_distance"] - r["gt_distance"]) / r["gt_distance"] for r in tracked
                if r["est_distance"] and not r["est_upper_bound"]]
        rows.append({"bin": f"{lo:g}-{hi:g}", "frames": len(sel), "tracked_pct": _pct(len(tracked), len(sel)),
                     "distance_err_pct": _r(float(np.mean(errs))) if errs else None,
                     "distance_abs_err_pct": _r(float(np.mean(np.abs(errs)))) if errs else None})
    return rows


def angular_speed(rec, dt):
    for a, b in zip(rec[:-1], rec[1:]):
        b["gt_ang_speed"] = None if a["gt_bearing"] is None or b["gt_bearing"] is None else abs(
            b["gt_bearing"] - a["gt_bearing"]) / dt
    rec[0]["gt_ang_speed"] = None


def _pct(a, b):
    return round(100.0 * a / b, 1) if b else None


def _r(x):
    return None if x is None else round(x, 2)


def plot_scenario(name, rec, path, target_distance=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = [r["t"] for r in rec]
    fig, ax = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    ax[0].plot(t, [r["gt_bearing"] if r["gt_visible"] else None for r in rec], "k-", lw=2, label="true")
    ax[0].plot(t, [r["est_bearing"] for r in rec], "-", color="tab:green", label="estimated")
    ax[0].set_ylabel("bearing (deg)\n+ = right")
    ax[0].legend(loc="upper right", fontsize=8)
    ax[1].plot(t, [r["gt_distance"] if r["gt_visible"] else None for r in rec], "k-", lw=2, label="true")
    ax[1].plot(t, [r["est_distance"] for r in rec], "-", color="tab:green", label="estimated")
    if target_distance:
        ax[1].axhline(target_distance, color="gray", ls=":", label="follow distance")
    ax[1].set_ylabel("distance (m)")
    ax[1].legend(loc="upper left", fontsize=8)
    colors = {"TRACKING": "tab:green", "COASTING": "tab:orange", "SEARCHING": "lightgray"}
    for r in rec:
        ax[2].axvspan(r["t"], r["t"] + 0.1, ymin=0.55, ymax=1.0, color=colors[r["state"]], lw=0)
        if r["gt_visible"]:
            ax[2].axvspan(r["t"], r["t"] + 0.1, ymin=0.05, ymax=0.45, color="black", lw=0)
    ax[2].plot(t, [r["confidence"] for r in rec], color="tab:blue", lw=1)
    ax[2].set_yticks([0.25, 0.75])
    ax[2].set_yticklabels(["truly visible", "tracker state"])
    ax[2].set_xlabel("time (s)   [state: green tracking, orange coasting, gray searching; blue: confidence]")
    fig.suptitle(f"Simulation: {name}")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_range(rows_by_cam, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for cam, rec in rows_by_cam.items():
        pts = [(r["gt_distance"], r["est_distance"]) for r in rec
               if r["state"] == "TRACKING" and r["match_target"] and r["est_distance"] and not r["est_upper_bound"]]
        if pts:
            ax[0].plot(*zip(*pts), ".", ms=3, label=cam)
        rows = binned(rec, "gt_distance", list(range(0, 22, 2)))
        ax[1].plot([int(r["bin"].split("-")[0]) + 1 for r in rows], [r["tracked_pct"] for r in rows], "o-", label=cam)
    ax[0].plot([0, 20], [0, 20], "k:", lw=1)
    ax[0].set_xlabel("true distance (m)")
    ax[0].set_ylabel("estimated distance (m)")
    ax[0].legend(fontsize=8)
    ax[1].set_xlabel("true distance (m)")
    ax[1].set_ylabel("frames tracked (%)")
    ax[1].set_ylim(0, 105)
    ax[1].legend(fontsize=8)
    fig.suptitle("Range test: distance estimate and detection vs distance")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def write_report(out_dir: Path, results: dict, args) -> None:
    lines = ["# Simulation results", "",
             f"Generated {time.strftime('%Y-%m-%d %H:%M')} with `python simulate.py --report`. "
             f"Time step {args.dt} s; person height assumed {args.person_height} m; "
             f"tracker: confirm {args.confirm_hits} frames, coast {args.max_lost} s, remember {args.reacquire} s; "
             f"smoothing {'off' if args.no_smoothing else 'on'}; box noise {args.box_noise}, outliers {args.outliers}.", "",
             ("Target policy: the first person locked onto (`--lock-target`); with several people, the "
              "right target is the scenario's target." if args.lock_target else
              f"Target policy: the closest person; a switch needs someone {100 * args.closer_margin:.0f} % "
              f"closer for {args.switch_delay} s. With several people, the right target is the closest "
              f"visible one; anyone within {100 * args.closer_margin:.0f} % of that distance also counts, "
              f"and the previous closest person still counts for {args.switch_delay + 0.5} s after a change."), ""]
    for cam, res in results.items():
        w, h, hfov, gray = CAMERA_MODES[cam]
        lines += [f"## Camera: {cam} ({w}x{h}, {hfov:.0f} deg{', grayscale' if gray else ''})", "",
                  "| scenario | tracked % | coasting % | wrong target frames | false-person frames | "
                  "distance MAE % | bias % | bearing MAE deg | zone acc % | reliable-flag precision % | "
                  "ids | events |",
                  "|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for name, s in res["summaries"].items():
            ev = ", ".join(f"{k} {v}" for k, v in s["events"].items() if v)
            lines.append(f"| {name} | {s['tracked_pct']} | {s['coasting_while_visible_pct']} | "
                         f"{s['wrong_target_frames']} | {s['false_person_frames']} | {s['distance_mae_pct']} | "
                         f"{s['distance_bias_pct']} | {s['bearing_mae_deg']} | {s['zone_accuracy_pct']} | "
                         f"{s['reliable_flag_precision_pct']} | {s['target_ids']} | {ev} |")
        lines.append("")
        lines += ["**Smoothness** (frame-to-frame jitter of the error; command change per frame; "
                  "measurements ignored as outliers)", "",
                  "| scenario | distance jitter % | bearing jitter deg | yaw command step deg/s | "
                  "forward command step m/s | outliers ignored |", "|---|---|---|---|---|---|"]
        for name, s in res["summaries"].items():
            lines.append(f"| {name} | {s.get('distance_jitter_pct')} | {s.get('bearing_jitter_deg')} | "
                         f"{s.get('yaw_cmd_step_dps')} | {s.get('forward_cmd_step_mps')} | "
                         f"{s.get('outliers_ignored')} |")
        lines.append("")
        lines += ["**GNC target error vs ground truth** (body frame; ellipse columns: share of true "
                  "positions inside the reported 68 % / 95 % uncertainty ellipses, ideal 68 / 95)", "",
                  "| scenario | position RMSE m | yaw error deg | relative velocity RMSE m/s | "
                  "inside 68 % ellipse | inside 95 % ellipse |", "|---|---|---|---|---|---|"]
        for name, s in res["summaries"].items():
            lines.append(f"| {name} | {s.get('gnc_position_rmse_m')} | {s.get('gnc_yaw_mae_deg')} | "
                         f"{s.get('gnc_velocity_rmse_mps')} | {s.get('gnc_inside_68pct_ellipse')} | "
                         f"{s.get('gnc_inside_95pct_ellipse')} |")
        lines.append("")
        for name, s in res["summaries"].items():
            if s["gaps"]:
                lines += [f"**{name}: target out of view / hidden**", "",
                          "| at (s) | gone (s) | tracked again after (s) | same id |", "|---|---|---|---|"]
                lines += [f"| {g['at_s']} | {g['gone_s']} | {g['retrack_s']} | {g['same_id']} |"
                          for g in s["gaps"]]
                lines.append("")
            if "follow_mean_abs_error_m" in s:
                lines += [f"**{name}:** mean |distance - {args.target_distance} m| while tracking "
                          f"{s['follow_mean_abs_error_m']} m, closest {s['follow_min_distance_m']} m.", ""]
        for title, rows in res["extra"].items():
            lines += [f"**{title}**", "", "| bin | frames | tracked % | distance error % | abs error % |",
                      "|---|---|---|---|---|"]
            lines += [f"| {r['bin']} | {r['frames']} | {r['tracked_pct']} | {r['distance_err_pct']} | "
                      f"{r['distance_abs_err_pct']} |" for r in rows]
            lines.append("")
    (out_dir / "report.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scenario", default=None, help="scenario name, or 'all' (default: walk_follow, or all with --report)")
    p.add_argument("--list", action="store_true", help="list the scenarios")
    p.add_argument("--sim-camera", nargs="+", default=["webcam"], choices=sorted(CAMERA_MODES),
                   help="simulated camera(s): webcam, or the AI-deck image formats")
    p.add_argument("--dt", type=float, default=0.1, help="simulated seconds per frame")
    p.add_argument("--report", action="store_true", help="run headless and write results/sim/")
    p.add_argument("--out", default="results/sim")
    p.add_argument("--save", help="save the demo window to this .mp4")
    p.add_argument("--window-height", type=int, default=0,
                   help="window height in pixels (default: fill the screen)")
    p.add_argument("--log-jsonl", help="write the tracking messages, like detect_human.py")
    p.add_argument("--udp", metavar="HOST:PORT", help="send the tracking messages over UDP")
    p.add_argument("--box-noise", type=float, default=0.0,
                   help="add jitter to every detected box edge, as a fraction of the box height "
                        "(e.g. 0.02), to mimic a noisier real camera")
    p.add_argument("--outliers", type=float, default=0.0,
                   help="share of frames where the box is badly sized (top edge 30%% too low, like "
                        "a crouch or a half-hidden body), e.g. 0.05")
    add_pipeline_args(p)
    args = p.parse_args()

    all_sc = scenarios()
    if args.list:
        for sc in all_sc.values():
            print(f"{sc.name:12s} {sc.duration:4.0f} s  {sc.description}")
        return
    names = list(all_sc) if (args.scenario == "all" or (args.report and not args.scenario)) else \
        [args.scenario or "walk_follow"]
    sprites = load_sprites()
    out_dir = Path(args.out)
    results = {}
    with TelemetryWriter(args.log_jsonl, None, args.udp) as telemetry:
        for cam in args.sim_camera:
            w, h, hfov, gray = CAMERA_MODES[cam]
            args.hfov = hfov
            pipe = build_pipeline(args, aideck_like=cam != "webcam")
            if args.box_noise or args.outliers:
                add_detector_noise(pipe.detector, args.box_noise, args.outliers)
            renderer = Renderer(cam, sprites=sprites)
            summaries, extra, records = {}, {}, {}
            sink = _VideoSink(args.save) if args.save else None
            for name in names:
                sc = all_sc[name]
                print(f"[{cam}] {name}: {sc.description}")
                display_height = None
                if not args.report:     # camera view + status panel + map, filling the screen
                    area = screen_work_area()
                    display_height = args.window_height or fit_height(renderer.width, renderer.height, 2, area)
                rec = run_scenario(sc, pipe, renderer, args.dt, not args.report, sink, telemetry,
                                   display_height=display_height)
                if rec is None:
                    if sink:
                        sink.close()
                    return
                if rec == "next":
                    continue
                records[name] = rec
                if sc.target is None:
                    s = {"scenario": name, "frames": len(rec), "target_visible_frames": 0,
                         "false_person_frames": sum(r["false_people"] > 0 for r in rec),
                         "tracked_pct": None, "coasting_while_visible_pct": None,
                         "wrong_target_frames": 0, "distance_mae_pct": None, "distance_bias_pct": None,
                         "bearing_mae_deg": None, "zone_accuracy_pct": None,
                         "reliable_flag_precision_pct": None, "target_ids": [], "gaps": [],
                         "events": {e: sum(e in r["events"].split(";") for r in rec)
                                    for e in ("ACQUIRED", "LOST", "REACQUIRED", "SWITCHED")}}
                else:
                    s = summarize(name, rec, args.center_band, args.target_distance, args.dt)
                summaries[name] = s
                print("   ", json.dumps({k: v for k, v in s.items() if k != "gaps"}))
                if name == "range":
                    extra["range: by true distance (m)"] = binned(rec, "gt_distance", list(range(0, 22, 2)))
                if name == "hallway":
                    extra["hallway: by true distance (m)"] = binned(rec, "gt_distance", list(range(0, 32, 2)))
                if name == "cross":
                    angular_speed(rec, args.dt)
                    extra["cross: by angular speed of the person (deg/s)"] = binned(
                        rec, "gt_ang_speed", [0, 1, 10, 20, 30, 45, 1000])
                if name == "turn":
                    for r in rec:
                        r["phase"] = 0 if r["t"] < 2 else 1 if r["t"] < 8 else 2 if r["t"] < 10 else 3
                    extra["turn: 0 standing, 1 slow turn (60 deg/s), 2 fast turn (180 deg/s), 3 side-step"] = \
                        binned(rec, "phase", [0, 1, 2, 3, 4])
            if sink:
                sink.close()
            results[cam] = {"summaries": summaries, "extra": extra}
            if args.report:
                cam_dir = out_dir / cam
                cam_dir.mkdir(parents=True, exist_ok=True)
                for name, rec in records.items():
                    import csv
                    with open(cam_dir / f"{name}.csv", "w", newline="") as fobj:
                        wr = csv.DictWriter(fobj, fieldnames=list(rec[0].keys()))
                        wr.writeheader()
                        wr.writerows(rec)
                    plot_scenario(f"{name} ({cam})", rec, cam_dir / f"{name}.png",
                                  args.target_distance if all_sc[name].closed_loop else None)
                results[cam]["range_records"] = records.get("range")
    if args.report:
        out_dir.mkdir(parents=True, exist_ok=True)
        ranges = {cam: r.pop("range_records") for cam, r in results.items() if r.get("range_records")}
        if ranges:
            plot_range(ranges, out_dir / "range.png")
        (out_dir / "summary.json").write_text(json.dumps(results, indent=1), encoding="utf-8")
        write_report(out_dir, results, args)
        print(f"Wrote {out_dir / 'report.md'}")
    cv2.destroyAllWindows()


def add_detector_noise(detector, rel_sigma: float, outlier_rate: float, seed: int = 0) -> None:
    """Wraps the detector so its boxes are noisier than the clean simulator renders give."""
    rng = np.random.default_rng(seed)
    detect = detector.detect

    def noisy(frame, focus=None):
        dets = detect(frame, focus) if focus else detect(frame)
        for d in dets:
            h = float(d.box[3] - d.box[1])
            d.box = d.box + rng.normal(0, rel_sigma * h, 4).astype(np.float32)
            if rng.random() < outlier_rate:
                d.box[1] += 0.3 * h
        return dets
    detector.detect = noisy


class _VideoSink:
    def __init__(self, path):
        self.path, self.w = path, None

    def write(self, img):
        if self.w is None:
            self.w = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"), 10,
                                     (img.shape[1], img.shape[0]))
        self.w.write(img)

    def close(self):
        if self.w is not None:
            self.w.release()


if __name__ == "__main__":
    main()
