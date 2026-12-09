"""Distance test: compares the tracker's distance estimate with tape-measured distances.

Live, with a helper: mark the distances on the floor, stand on each mark, the operator presses
SPACE to record. Then the script prints and saves a comparison table, a plot, and a calibration.

  python tools/distance_test.py --distances 1 2 3 4 5 6 8          # webcam
  python tools/distance_test.py --source aideck --distances 1 2 3 4 5
  python tools/distance_test.py --images photos/                   # files named like 2.5m_01.jpg
                                                                   # or in folders named 2.5m/
  python tools/distance_test.py --sim --distances 1 2 3 4 6 8 10   # simulator (example output)
  python tools/distance_test.py --analyze results/distance/measurements.csv

Writes results/distance/: measurements.csv (every frame), summary.md, distance.png.
Measure from the camera lens to the person's heels (or the point under the camera, consistently),
and give the person's real height with --person-height for the best result.
"""
from __future__ import annotations

import argparse
import csv
import math
import re
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from detect_human import add_pipeline_args, build_pipeline  # noqa: E402
from humanfollow import draw, open_source, simulate_aideck  # noqa: E402
from humanfollow.follow import focal_px  # noqa: E402
from humanfollow.sources import AIDECK_MODES, IMAGE_EXTS  # noqa: E402

FIELDS = ["true_m", "est_m", "frame_w", "hfov_deg", "box_h_px", "x_offset", "confidence",
          "reliable", "reasons"]


def sample(res, true_m, hfov):
    """One measurement row, or None when the frame can't give a distance."""
    f = res.follow
    if res.target is None or res.state.value != "TRACKING" or f.distance_is_upper_bound:
        return None
    return {"true_m": true_m, "est_m": round(f.distance_m, 4), "frame_w": res.frame_size[0],
            "hfov_deg": hfov, "box_h_px": round(res.target.height, 1), "x_offset": round(f.x_offset, 3),
            "confidence": round(res.confidence, 3), "reliable": res.reliable,
            "reasons": ";".join(res.reasons)}


def run_live(args, pipe) -> list[dict]:
    rows = []
    window = "Distance test"
    with open_source(args.source, args.aideck_ip, 5000) as source:
        for true_m in args.distances:
            recording, got = False, 0
            while True:
                frame = source.read()
                if frame is None:
                    return rows
                if args.simulate_aideck:
                    frame = simulate_aideck(frame, args.simulate_aideck)
                res = pipe.process(frame, source.timestamp)
                if recording:
                    row = sample(res, true_m, pipe.hfov_deg)
                    if row:
                        rows.append(row)
                        got += 1
                    if got >= args.frames:
                        print(f"  {true_m} m: recorded {got} frames")
                        break
                vis = draw(frame, res, 0.0, "distance test", panel=True)
                msg = (f"RECORDING {got}/{args.frames} at {true_m} m" if recording else
                       f"Stand at {true_m} m, fully visible. SPACE record, S skip, Q finish")
                cv2.rectangle(vis, (0, 0), (vis.shape[1], 30), (0, 0, 0), -1)
                cv2.putText(vis, msg, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 0, 255) if recording else (255, 255, 255), 1, cv2.LINE_AA)
                cv2.imshow(window, vis)
                key = cv2.waitKey(1) & 0xFF
                if key == ord(" "):
                    recording = True
                elif key == ord("s"):
                    break
                elif key in (ord("q"), 27):
                    cv2.destroyAllWindows()
                    return rows
    cv2.destroyAllWindows()
    return rows


def run_images(args, pipe) -> list[dict]:
    rows = []
    files = sorted(f for f in Path(args.images).rglob("*") if f.suffix.lower() in IMAGE_EXTS)
    for f in files:
        m = re.search(r"(\d+(?:\.\d+)?)\s*m", f.stem) or re.search(r"(\d+(?:\.\d+)?)\s*m", f.parent.name)
        if not m:
            print(f"  skipped {f.name}: no distance like '2.5m' in the file or folder name")
            continue
        img = cv2.imread(str(f))
        if args.simulate_aideck:
            img = simulate_aideck(img, args.simulate_aideck)
        pipe.reset()
        # A still image: feed it a few times so the track gets confirmed.
        for k in range(pipe.tracker.confirm_hits):
            res = pipe.process(img, k * 0.1)
        row = sample(res, float(m.group(1)), pipe.hfov_deg)
        if row:
            rows.append(row)
        else:
            print(f"  {f.name}: no usable person")
    return rows


def run_sim(args, pipe) -> list[dict]:
    from humanfollow.sim import CAMERA_MODES, Actor, Renderer
    mode = args.sim_camera
    renderer = Renderer(mode)
    pipe.hfov_deg = CAMERA_MODES[mode][2]
    rows = []
    for true_m in args.distances:
        pipe.reset()
        actor = Actor([(0, true_m, 0.0), (1e6, true_m, 0.0)], facing=[(0, math.pi), (1e6, math.pi)])
        got = 0
        for k in range(args.frames + pipe.tracker.confirm_hits):
            frame, _ = renderer.render((0, 0, 0), [actor], [], k * 0.1)
            row = sample(pipe.process(frame, k * 0.1), true_m, pipe.hfov_deg)
            if row:
                rows.append(row)
                got += 1
        print(f"  {true_m} m: {got} frames")
    return rows


def analyze(rows: list[dict], out_dir: Path, title: str, person_height: float = 1.7) -> str:
    out_dir.mkdir(parents=True, exist_ok=True)
    by_d: dict[float, list[float]] = {}
    for r in rows:
        by_d.setdefault(float(r["true_m"]), []).append(float(r["est_m"]))
    if not by_d:
        return "No measurements."
    true = np.array([float(r["true_m"]) for r in rows])
    est = np.array([float(r["est_m"]) for r in rows])
    # Calibration: one scale factor k so that k * estimate ~= true (least squares). The estimate
    # is proportional to the focal length (and the assumed height), so k corrects both.
    k = float((est * true).sum() / (est * est).sum())
    frame_w, hfov = float(rows[0]["frame_w"]), float(rows[0]["hfov_deg"])
    f_cal = focal_px(frame_w, hfov) * k
    hfov_cal = math.degrees(2 * math.atan(frame_w / 2 / f_cal))
    # Honest check of the calibration: fit k without each distance, test on that distance.
    loo = {}
    for d in by_d:
        mask = true != d
        if mask.sum() and (~mask).sum():
            k_d = (est[mask] * true[mask]).sum() / (est[mask] ** 2).sum()
            loo[d] = float(np.mean(k_d * est[~mask]))

    lines = [f"# Distance test: {title}", "",
             f"{len(rows)} frames at {len(by_d)} distances. Error = estimate - measured.", "",
             "| measured (m) | frames | mean estimate (m) | std (m) | error (m) | error % | "
             "after calibration % (left-out) |", "|---|---|---|---|---|---|---|"]
    abs_pct = []
    for d in sorted(by_d):
        e = np.array(by_d[d])
        err = e.mean() - d
        abs_pct.append(abs(err) / d * 100)
        cal = f"{(loo[d] - d) / d * 100:+.1f}" if d in loo else ""
        lines.append(f"| {d:g} | {len(e)} | {e.mean():.2f} | {e.std():.3f} | {err:+.2f} | "
                     f"{err / d * 100:+.1f} | {cal} |")
    loo_abs = [abs(loo[d] - d) / d * 100 for d in loo]
    lines += ["", f"- Mean absolute error: **{np.mean(abs_pct):.1f} %** of the distance.",
              f"- After calibration (scale {k:.3f}, tested on left-out distances): "
              f"**{np.mean(loo_abs):.1f} %**." if loo_abs else "",
              f"- Calibrated field of view: **{hfov_cal:.1f} deg** (was {hfov:.1f}); "
              f"use `--hfov {hfov_cal:.1f}`. Equivalent: the person's effective height is "
              f"{k * person_height:.2f} m.", ""]
    report = "\n".join(lines)
    (out_dir / "summary.md").write_text(report, encoding="utf-8")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ds = sorted(by_d)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ax[0].errorbar(ds, [np.mean(by_d[d]) for d in ds], yerr=[np.std(by_d[d]) for d in ds], fmt="o-",
                   capsize=4, label="estimate")
    ax[0].plot(ds, [k * np.mean(by_d[d]) for d in ds], "s--", label=f"calibrated (x{k:.3f})")
    ax[0].plot([0, max(ds) * 1.05], [0, max(ds) * 1.05], "k:", lw=1, label="perfect")
    ax[0].set_xlabel("measured distance (m)")
    ax[0].set_ylabel("estimated distance (m)")
    ax[0].legend(fontsize=8)
    ax[1].bar([str(d) for d in ds], [(np.mean(by_d[d]) - d) / d * 100 for d in ds])
    ax[1].axhline(0, color="k", lw=1)
    ax[1].set_xlabel("measured distance (m)")
    ax[1].set_ylabel("error (%)")
    fig.suptitle(f"Distance estimate vs measured: {title}")
    fig.tight_layout()
    fig.savefig(out_dir / "distance.png", dpi=110)
    plt.close(fig)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--distances", type=float, nargs="+", default=[1, 2, 3, 4, 5, 6])
    p.add_argument("--frames", type=int, default=30, help="frames to record per distance")
    p.add_argument("--source", default="0")
    p.add_argument("--aideck-ip", default=None)
    p.add_argument("--simulate-aideck", nargs="?", const="classic", choices=sorted(AIDECK_MODES))
    p.add_argument("--images", help="folder of photos taken at known distances")
    p.add_argument("--sim", action="store_true", help="use the simulator instead of a camera")
    p.add_argument("--sim-camera", default="webcam", help="simulated camera for --sim")
    p.add_argument("--analyze", help="re-analyze a measurements.csv")
    p.add_argument("--out", default="results/distance")
    p.add_argument("--title", default=None)
    add_pipeline_args(p)
    args = p.parse_args()
    out = Path(args.out)

    if args.analyze:
        with open(args.analyze, newline="") as fobj:
            rows = list(csv.DictReader(fobj))
        print(analyze(rows, out, args.title or Path(args.analyze).stem, args.person_height))
        return
    aideck_like = args.source == "aideck" or bool(args.simulate_aideck)
    pipe = build_pipeline(args, aideck_like)
    if args.sim:
        rows, title = run_sim(args, pipe), f"simulator ({args.sim_camera})"
    elif args.images:
        rows, title = run_images(args, pipe), f"photos in {args.images}"
    else:
        rows, title = run_live(args, pipe), f"live {args.source}" + (
            f" ({args.simulate_aideck} sim)" if args.simulate_aideck else "")
    title = args.title or title
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "measurements.csv", "w", newline="") as fobj:
        wr = csv.DictWriter(fobj, fieldnames=FIELDS)
        wr.writeheader()
        wr.writerows(rows)
    print(analyze(rows, out, title, args.person_height))
    print(f"\nSaved {out / 'measurements.csv'}, {out / 'summary.md'}, {out / 'distance.png'}  "
          f"({time.strftime('%H:%M')})")


if __name__ == "__main__":
    main()
