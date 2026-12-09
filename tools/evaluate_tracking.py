"""Evaluates tracking on a recorded test video (no ground truth needed) and reports when it
became unreliable.

Record test clips with the real camera, e.g. a person turning around, walking across the view,
stepping out of view and back:
  python detect_human.py --record tests_turning.mp4
Then:
  python tools/evaluate_tracking.py tests_turning.mp4 --label turning
  python tools/evaluate_tracking.py clips/*.mp4                  # several clips, one table
  python tools/evaluate_tracking.py --from-log run.jsonl         # a log from detect_human.py

Writes results/eval/<clip>.jsonl (tracking messages), <clip>.png (timeline) and report.md with,
per clip: time tracked / coasting / searching, target losses and re-acquisitions, id changes, and
the time intervals in which the output was unreliable, with the main reason.
"""
from __future__ import annotations

import argparse
import sys
import time
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from detect_human import add_pipeline_args, build_pipeline  # noqa: E402
from humanfollow import TelemetryWriter, make_message, open_source, simulate_aideck  # noqa: E402
from humanfollow.sources import AIDECK_MODES  # noqa: E402
from humanfollow.telemetry import read_jsonl  # noqa: E402


def process_clip(path: str, args, pipe) -> list[dict]:
    msgs = []
    pipe.reset()
    out = Path(args.out) / f"{Path(path).stem}.jsonl"
    t0 = time.perf_counter()
    with open_source(path) as source, TelemetryWriter(str(out)) as tw:
        while True:
            frame = source.read()
            if frame is None:
                break
            if args.simulate_aideck:
                frame = simulate_aideck(frame, args.simulate_aideck)
            res = pipe.process(frame, source.timestamp)
            msg = make_message(res, path, len(msgs) / max(time.perf_counter() - t0, 1e-6))
            tw.write(msg)
            msgs.append(msg)
    return msgs


def intervals(msgs, predicate, min_s=0.3):
    """[(start, end, rows)] of consecutive messages where predicate() holds, at least min_s long."""
    out, cur = [], []
    for m in msgs + [None]:
        if m is not None and predicate(m):
            cur.append(m)
            continue
        if cur and cur[-1]["t_capture_s"] - cur[0]["t_capture_s"] >= min_s:
            out.append((cur[0]["t_capture_s"], cur[-1]["t_capture_s"], cur))
        cur = []
    return out


def summarize(name: str, msgs: list[dict]) -> dict:
    n = len(msgs)
    dur = msgs[-1]["t_capture_s"] - msgs[0]["t_capture_s"] if n > 1 else 0.0
    states = Counter(m["state"] for m in msgs)
    events = Counter(e for m in msgs for e in m["events"])
    ids = [m["target_id"] for m in msgs if m["target_id"] is not None]
    id_changes = sum(1 for a, b in zip(ids[:-1], ids[1:]) if a != b)
    # Unreliable stretches, ignoring the very start before anyone was acquired.
    first = next((i for i, m in enumerate(msgs) if m["target_id"] is not None), n)
    bad = []
    for start, end, rows in intervals(msgs[first:], lambda m: not m["reliable"]):
        reasons = Counter(r for m in rows for r in m["unreliable_reasons"])
        bad.append({"from_s": round(start, 2), "to_s": round(end, 2), "duration_s": round(end - start, 2),
                    "main_reason": reasons.most_common(1)[0][0], "reasons": dict(reasons)})
    searching = intervals(msgs[first:], lambda m: m["state"] == "SEARCHING", 0.0)
    coasting = intervals(msgs[first:], lambda m: m["state"] == "COASTING", 0.0)
    return {
        "clip": name, "frames": n, "duration_s": round(dur, 2),
        "processing_fps": msgs[-1]["fps"] if msgs else None,
        "tracking_pct": round(100 * states["TRACKING"] / n, 1) if n else None,
        "coasting_pct": round(100 * states["COASTING"] / n, 1) if n else None,
        "searching_pct": round(100 * states["SEARCHING"] / n, 1) if n else None,
        "reliable_pct": round(100 * sum(m["reliable"] for m in msgs) / n, 1) if n else None,
        "events": dict(events), "target_ids": sorted(set(ids)), "id_changes": id_changes,
        "longest_coasting_s": round(max((e - s for s, e, _ in coasting), default=0.0), 2),
        "longest_searching_s": round(max((e - s for s, e, _ in searching), default=0.0), 2),
        "unreliable_intervals": bad,
        "reasons_total": dict(Counter(r for m in msgs[first:] for r in m["unreliable_reasons"])),
        **shadow_agreement(msgs),
    }


def shadow_agreement(msgs: list[dict]) -> dict:
    """With --shadow: how far the second estimate (e.g. the GAP8's) is from the main one, over
    the frames where the main one was reliable. This is the hand-over test in
    docs/gap8_transition.md (phase 3)."""
    import numpy as np
    d = [m["shadow_delta_m"] for m in msgs if m.get("shadow_delta_m") is not None and m["reliable"]]
    if not d:
        return {}
    return {"shadow_source": next(m["shadow_source"] for m in msgs if m.get("shadow_source")),
            "shadow_frames": len(d), "shadow_median_diff_m": round(float(np.median(d)), 3),
            "shadow_p95_diff_m": round(float(np.percentile(d, 95)), 3)}


def plot(name, msgs, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = [m["t_capture_s"] for m in msgs]
    fig, ax = plt.subplots(3, 1, figsize=(9, 6.5), sharex=True)
    ax[0].plot(t, [m["x_offset"] for m in msgs], color="tab:green")
    ax[0].axhspan(-0.15, 0.15, color="lightgray", alpha=0.5)
    ax[0].set_ylabel("x offset\n(-1 left, +1 right)")
    ax[0].set_ylim(-1.05, 1.05)
    ax[1].plot(t, [m["distance_m"] for m in msgs], color="tab:green")
    ax[1].set_ylabel("distance (m)")
    colors = {"TRACKING": "tab:green", "COASTING": "tab:orange", "SEARCHING": "lightgray"}
    for a, b in zip(msgs[:-1], msgs[1:]):
        ax[2].axvspan(a["t_capture_s"], b["t_capture_s"], ymin=0.55, ymax=1, color=colors[a["state"]], lw=0)
        if not a["reliable"]:
            ax[2].axvspan(a["t_capture_s"], b["t_capture_s"], ymin=0.05, ymax=0.45, color="tab:red", lw=0)
    ax[2].plot(t, [m["confidence"] for m in msgs], color="tab:blue", lw=1)
    ax[2].set_yticks([0.25, 0.75])
    ax[2].set_yticklabels(["unreliable", "state"])
    ax[2].set_xlabel("time (s)   [green tracking, orange coasting, gray searching, red unreliable; blue confidence]")
    for m in msgs:
        for e in m["events"]:
            for a_ in ax:
                a_.axvline(m["t_capture_s"], color="k", lw=0.6, ls=":")
            ax[0].text(m["t_capture_s"], 0.95, e, fontsize=7, rotation=90, va="top")
    fig.suptitle(f"Tracking evaluation: {name}")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("clips", nargs="*", help="video files (or image folders)")
    p.add_argument("--from-log", nargs="*", default=[], help="tracking logs (.jsonl) to evaluate instead")
    p.add_argument("--label", help="name for a single clip in the report")
    p.add_argument("--simulate-aideck", nargs="?", const="classic", choices=sorted(AIDECK_MODES))
    p.add_argument("--out", default="results/eval")
    add_pipeline_args(p)
    args = p.parse_args()
    if not args.clips and not args.from_log:
        p.error("give video files or --from-log logs")
    Path(args.out).mkdir(parents=True, exist_ok=True)

    summaries = []
    pipe = build_pipeline(args, bool(args.simulate_aideck)) if args.clips else None
    for clip in args.clips:
        print(f"Processing {clip} ...")
        msgs = process_clip(clip, args, pipe)
        name = args.label if args.label and len(args.clips) == 1 else Path(clip).stem
        if msgs:
            summaries.append(summarize(name, msgs))
            plot(name, msgs, Path(args.out) / f"{Path(clip).stem}.png")
    for log in args.from_log:
        msgs = read_jsonl(log)
        if msgs:
            summaries.append(summarize(Path(log).stem, msgs))
            plot(Path(log).stem, msgs, Path(args.out) / f"{Path(log).stem}.png")

    lines = ["# Tracking evaluation", "",
             "| clip | duration (s) | tracking % | coasting % | searching % | reliable % | "
             "losses | re-acquired | id changes | longest searching (s) |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for s in summaries:
        lines.append(f"| {s['clip']} | {s['duration_s']} | {s['tracking_pct']} | {s['coasting_pct']} | "
                     f"{s['searching_pct']} | {s['reliable_pct']} | {s['events'].get('LOST', 0)} | "
                     f"{s['events'].get('REACQUIRED', 0)} | {s['id_changes']} | {s['longest_searching_s']} |")
    for s in summaries:
        if "shadow_frames" in s:
            lines += ["", f"**{s['clip']}: {s['shadow_source']} vs main estimate** over {s['shadow_frames']} "
                      f"reliable frames: median difference {s['shadow_median_diff_m']} m, 95th percentile "
                      f"{s['shadow_p95_diff_m']} m."]
    for s in summaries:
        lines += ["", f"## {s['clip']}: when the output was unreliable", ""]
        if not s["unreliable_intervals"]:
            lines.append("Reliable throughout (after the first acquisition).")
            continue
        lines += ["| from (s) | to (s) | duration (s) | main reason | all reasons (frames) |", "|---|---|---|---|---|"]
        for b in s["unreliable_intervals"]:
            lines.append(f"| {b['from_s']} | {b['to_s']} | {b['duration_s']} | {b['main_reason']} | "
                         + ", ".join(f"{k} {v}" for k, v in b["reasons"].items()) + " |")
    report = "\n".join(lines)
    (Path(args.out) / "report.md").write_text(report, encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()
