"""Fine-tunes PULP-Frontnet with YOLO as the teacher, so the onboard network works in YOUR rooms,
with YOUR camera, and says when nobody is in view.

PULP-Frontnet was trained on one lab's AI-deck footage. Elsewhere its estimates are rough. YOLO
(with this project's tracker, smoothing and GNC maths) is accurate on the same frames, so it labels
them automatically:
  person tracked reliably   -> pose label: x, y from the GNC target error, z (head) from the box
  nobody in view            -> "nobody here" label (the new presence output): no target, no
                               track seen this frame, and no detection scored as a person (weak
                               hits on chairs, bags and posters are fine: they are what the
                               network must learn to ignore)
  anything in between       -> skipped (coasting, unreliable, far away, cut off)
Heading (phi) cannot be measured from a box, so the network is asked to keep its original heading
estimate (distillation from the released model).

The architecture is unchanged apart from one extra output (presence), so the model still fits the
GAP8 (same layers, 304 k weights). --no-presence keeps exactly 4 outputs, a drop-in replacement
for NanoCockpit's network.

1. Record clips with the camera you will fly with, a person walking around at 1-6 m, turning, and
   stepping out of view (empty-room frames teach "nobody here"):
     python detect_human.py --record recordings/room1.mp4                        # webcam
     python detect_human.py --source aideck --record recordings/deck_room1.mp4   # AI-deck
2. Train (every 5th 5-second block of every clip is held out for the report):
     python tools/train_frontnet.py recordings/room1.mp4 recordings/room2.mp4 --name webcam
     python tools/train_frontnet.py recordings/deck_*.mp4 --camera aideck --name deck
3. Use it:
     python detect_human.py --brain frontnet --frontnet-model models/Frontnet160x32_webcam.pt
     python detect_human.py --shadow frontnet --frontnet-model models/Frontnet160x32_webcam.pt

Writes models/Frontnet160x32_<name>.pt and results/frontnet_finetune/<name>.md (pretrained vs
fine-tuned against YOLO on the held-out frames). YOLO labels are cached in datasets/.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detect_human import add_pipeline_args, build_pipeline  # noqa: E402
from humanfollow import open_source  # noqa: E402
from humanfollow.frontnet import MODEL_DIR, head_z, load_network, network_input  # noqa: E402
from humanfollow.tracker import TrackState  # noqa: E402

LABEL_RANGE_M = (0.5, 8.0)     # PULP-Frontnet's plausible range (FrontnetDetector)
LABELS_VERSION = 2             # bump when the labelling rules change (invalidates datasets/ caches)


# -- 1. labels from YOLO ---------------------------------------------------------------------

def label_clip(path: str, args) -> dict:
    """Runs the YOLO pipeline over a clip; returns network inputs and labels (cached)."""
    cache = ROOT / "datasets" / f"{Path(path).stem}_{args.camera or 'webcam'}_v{LABELS_VERSION}.npz"
    if cache.exists() and cache.stat().st_mtime > Path(path).stat().st_mtime and not args.relabel:
        return dict(np.load(cache))
    pipe = build_pipeline(args, aideck_like=args.camera == "aideck")
    images, pose, present, t = [], [], [], []
    with open_source(path) as source:
        while (frame := source.read()) is not None:
            res = pipe.process(frame, source.timestamp)
            g, target = res.gnc, res.target
            if (res.reliable and res.state == TrackState.TRACKING and g.measured and target is not None
                    and not g.range_upper_bound and LABEL_RANGE_M[0] <= g.x_m <= LABEL_RANGE_M[1]):
                w, h = res.frame_size
                pose.append((g.x_m, g.y_m, head_z(target.box, w, h, pipe.hfov_deg, g.x_m)))
                present.append(1)
            elif (res.state == TrackState.SEARCHING
                  and not any(d.score >= args.min_score for d in res.detections)
                  and not any(tr.misses == 0 for tr in res.tracks)):
                pose.append((0.0, 0.0, 0.0))
                present.append(0)
            else:
                continue
            images.append(network_input(frame, pipe.hfov_deg))
            t.append(source.timestamp)
    data = dict(images=np.array(images, np.uint8).reshape(-1, 96, 160),
                pose=np.array(pose, np.float32).reshape(-1, 3),
                present=np.array(present, np.float32), t=np.array(t, np.float64))
    cache.parent.mkdir(exist_ok=True)
    np.savez_compressed(cache, **data)
    return data


# -- 2. training -------------------------------------------------------------------------------

def augment(torch, x, pose, phi):
    """Lighting, noise, blur, vignetting (AI-deck look) and left/right mirroring, on the GPU."""
    n, dev = x.shape[0], x.device
    r = lambda lo, hi: torch.empty(n, 1, 1, 1, device=dev).uniform_(lo, hi)  # noqa: E731
    x = x / 255.0
    x = x.clamp(1e-4, 1) ** r(0.7, 1.4)
    x = x * r(0.6, 1.4) + r(-0.12, 0.12)
    yy, xx = torch.meshgrid(torch.linspace(-1, 1, 96, device=dev), torch.linspace(-1, 1, 160, device=dev),
                            indexing="ij")
    x = x * (1 - r(0, 0.5) * (xx ** 2 + yy ** 2)[None, None] / 2)
    blur = torch.rand(n, device=dev) < 0.3
    if blur.any():
        x[blur] = torch.nn.functional.avg_pool2d(x[blur], 3, 1, 1, count_include_pad=False)
    x = x + torch.randn_like(x) * r(0, 0.03)
    flip = torch.rand(n, device=dev) < 0.5
    x[flip] = x[flip].flip(-1)
    pose, phi = pose.clone(), phi.clone()
    pose[flip, 1] *= -1
    phi[flip] *= -1
    return (x.clamp(0, 1) * 255.0), pose, phi


def train(data: dict, args, torch):
    dev = "cuda" if torch.cuda.is_available() and args.device != "cpu" else "cpu"
    teacher, ckpt = load_network(args.base)
    teacher.eval().to(dev)
    student, _ = load_network(args.base)
    outputs = 4 if args.no_presence else 5
    if outputs == 5:   # one more output row: x, y, z, phi keep their trained weights
        old = student.fc
        student.fc = torch.nn.Linear(old.in_features, 5)
        with torch.no_grad():
            student.fc.weight.zero_()
            student.fc.bias.zero_()
            student.fc.weight[:4] = old.weight
            student.fc.bias[:4] = old.bias
    student.to(dev)

    x_all = torch.from_numpy(data["images"]).float()[:, None]
    with torch.no_grad():
        phi_all = torch.cat([teacher(x_all[i:i + 256].to(dev))[:, 3].cpu() for i in range(0, len(x_all), 256)])
    pose_all = torch.from_numpy(data["pose"])
    pres_all = torch.from_numpy(data["present"])
    idx = np.nonzero(data["train"])[0]
    pos_frac = float(pres_all[idx].mean()) if len(idx) else 0.5

    opt = torch.optim.AdamW(student.parameters(), lr=args.lr, weight_decay=1e-4)
    steps = args.epochs * math.ceil(len(idx) / args.batch)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, args.lr, total_steps=max(steps, 1), pct_start=0.15)
    bce = torch.nn.BCEWithLogitsLoss(pos_weight=torch.tensor((1 - pos_frac) / max(pos_frac, 1e-3), device=dev))
    rng = np.random.default_rng(0)
    torch.manual_seed(0)
    student.train()
    t0 = time.perf_counter()
    for epoch in range(args.epochs):
        rng.shuffle(idx)
        tot = 0.0
        for i in range(0, len(idx), args.batch):
            b = idx[i:i + args.batch]
            x, pose, phi = augment(torch, x_all[b].to(dev), pose_all[b].to(dev), phi_all[b].to(dev))
            pres = pres_all[b].to(dev)
            out = student(x)
            m = pres > 0.5
            loss = out.new_zeros(())
            if m.any():
                loss = loss + torch.nn.functional.smooth_l1_loss(out[m, :3], pose[m], beta=0.1)
                loss = loss + args.phi_weight * torch.nn.functional.smooth_l1_loss(out[m, 3], phi[m], beta=0.1)
            if outputs == 5:
                loss = loss + args.presence_weight * bce(out[:, 4], pres)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            tot += float(loss.detach()) * len(b)
        if epoch % 5 == 4 or epoch == args.epochs - 1:
            print(f"  epoch {epoch + 1:3d}/{args.epochs}  loss {tot / len(idx):.4f}")
    print(f"  trained in {time.perf_counter() - t0:.0f} s on {dev.upper()}")
    student.eval()
    variant = ckpt.get("variant", args.base if not args.base.endswith(".pt") else "Frontnet160x32")
    return student, teacher, variant, outputs


# -- 3. evaluation -----------------------------------------------------------------------------

def predict(torch, net, images):
    dev = next(net.parameters()).device
    x = torch.from_numpy(images).float()[:, None]
    with torch.no_grad():
        return torch.cat([net(x[i:i + 256].to(dev)).cpu() for i in range(0, len(x), 256)]).numpy()


def scores(out: np.ndarray, data: dict, mask: np.ndarray) -> dict:
    """Agreement with YOLO on the frames in `mask`."""
    pos = mask & (data["present"] > 0.5)
    neg = mask & (data["present"] < 0.5)
    rng = LABEL_RANGE_M[0] * 0.6, 8.0     # FrontnetDetector's plausibility gate
    plausible = (out[:, 0] >= rng[0]) & (out[:, 0] <= rng[1])
    said_present = plausible & (1 / (1 + np.exp(-out[:, 4])) >= 0.5 if out.shape[1] == 5 else True)
    err = np.hypot(out[:, 0] - data["pose"][:, 0], out[:, 1] - data["pose"][:, 1])
    rel = np.abs(out[:, 0] - data["pose"][:, 0]) / data["pose"][:, 0].clip(0.1)
    bearing = np.degrees(np.abs(np.arctan2(out[:, 1], out[:, 0].clip(0.1))
                                - np.arctan2(data["pose"][:, 1], data["pose"][:, 0])))
    s = {"pos": int(pos.sum()), "neg": int(neg.sum())}
    if pos.any():
        s.update(med=np.median(err[pos]), p95=np.percentile(err[pos], 95), rel=np.median(rel[pos]),
                 bearing=np.median(bearing[pos]), z=np.median(np.abs(out[pos, 2] - data["pose"][pos, 2])),
                 found=said_present[pos].mean())
    if neg.any():
        s["false"] = said_present[neg].mean()
    return s


def report(args, clips, data, before, after, constant, path: Path):
    def row(name, s):
        f = lambda k, fmt: (fmt.format(s[k]) if k in s else "-")  # noqa: E731
        return (f"| {name} | {f('med', '{:.2f} m')} | {f('p95', '{:.2f} m')} | {f('rel', '{:.0%}')} | "
                f"{f('bearing', '{:.1f} deg')} | {f('z', '{:.2f} m')} | {f('found', '{:.0%}')} | "
                f"{f('false', '{:.0%}')} |")
    va = ~data["train"]
    lines = [f"# PULP-Frontnet fine-tuned with YOLO labels: `{args.name}`", "",
             f"Clips: {', '.join(f'`{c}`' for c in clips)} (camera: {args.camera or 'webcam'}).",
             f"Labelled frames: {int((data['present'] > 0.5).sum())} with a person (YOLO, tracked "
             f"reliably, {LABEL_RANGE_M[0]}-{LABEL_RANGE_M[1]} m), {int((data['present'] < 0.5).sum())} "
             f"with nobody. Training on 4 of every 5 five-second blocks, {args.epochs} epochs; scores on "
             f"the held-out blocks ({before['pos']} person frames, {before['neg']} empty frames).", "",
             "Agreement with YOLO (YOLO = reference):", "",
             "| Model | Position error, median | 95th pct | Distance error, median | Bearing error | "
             "Head height error | Person frames found | Empty frames with a phantom person |",
             "|---|---|---|---|---|---|---|---|",
             row(f"{args.base} (released)", before), row(f"{path.stem} (fine-tuned)", after),
             row("always the training average (sanity check)", constant), "",
             "The fine-tuned model must clearly beat the last row; if not, it has only learned the "
             "average and the clips need more variety (distances 1-6 m, left/right, sitting/standing).", "",
             "Proposed hand-over criterion (docs/gap8_transition.md, phase 3): median < 0.3 m, "
             "95th percentile < 0.6 m.", "",
             "The released model has no presence output: it counts as \"found\" whenever its distance "
             "is plausible (0.3-8 m), so it finds a phantom person in most empty frames.", "",
             "Held-out frames come from the same clips, so these scores are "
             "optimistic for a new room. Check a new room with a clip that was not used for training:", "",
             "```", f"python detect_human.py --source NEW_CLIP.mp4 --shadow frontnet "
             f"--frontnet-model models/{path.name} --log-jsonl shadow.jsonl",
             "python tools/evaluate_tracking.py --from-log shadow.jsonl", "```", "",
             "Deploying on the GAP8 needs the int8 network regenerated from these weights "
             "(see docs/gap8_transition.md, phase 5). With the presence output, the GAP8 app must "
             "also read the 5th value and not send a pose when it is below 0 (logit; 0.5 probability).", ""]
    out = ROOT / "results" / "frontnet_finetune" / f"{args.name}.md"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(lines), encoding="utf-8")
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("clips", nargs="+", help="recorded videos (detect_human.py --record)")
    p.add_argument("--name", default="finetuned", help="saved as models/<base>_<name>.pt")
    p.add_argument("--base", default="Frontnet160x32", help="model to start from")
    p.add_argument("--epochs", type=int, default=40)
    p.add_argument("--batch", type=int, default=64)
    p.add_argument("--lr", type=float, default=1e-3)
    p.add_argument("--phi-weight", type=float, default=0.3, help="weight for keeping the original heading")
    p.add_argument("--presence-weight", type=float, default=0.5)
    p.add_argument("--no-presence", action="store_true",
                   help="keep 4 outputs (exact drop-in for NanoCockpit's network; no 'nobody here')")
    p.add_argument("--relabel", action="store_true", help="ignore cached YOLO labels")
    add_pipeline_args(p)
    args = p.parse_args()
    if args.brain != "yolo":
        p.error("the teacher must be YOLO (--brain yolo)")
    import torch

    parts = []
    for clip in args.clips:
        print(f"Labelling {clip} with YOLO ...")
        d = label_clip(clip, args)
        n = len(d["present"])
        order = np.argsort(d["t"], kind="stable")
        d = {k: v[order] for k, v in d.items()}
        # Hold out every 5th block of 5 s, so held-out frames come from the whole clip but are
        # not neighbours of training frames.
        d["train"] = (np.floor((d["t"] - d["t"][0]) / 5.0).astype(int) % 5) != 4 if n else d["t"] > 0
        print(f"  {int((d['present'] > 0.5).sum())} person frames, {int((d['present'] < 0.5).sum())} empty frames")
        parts.append(d)
    data = {k: np.concatenate([d[k] for d in parts]) for k in parts[0]}
    if (data["present"][data["train"]] > 0.5).sum() < 100:
        sys.exit("Fewer than 100 labelled person frames for training: record longer clips with a person "
                 "walking around 1-6 m from the camera.")

    print("Fine-tuning ...")
    student, teacher, variant, outputs = train(data, args, torch)
    va = ~data["train"]
    before = scores(predict(torch, teacher, data["images"]), data, va)
    after = scores(predict(torch, student, data["images"]), data, va)
    tr_pos = data["train"] & (data["present"] > 0.5)
    mean = np.r_[data["pose"][tr_pos].mean(0), 0.0]
    constant = scores(np.tile(mean, (len(va), 1)), data, va)

    base_stem = variant
    path = MODEL_DIR / f"{base_stem}_{args.name}.pt"
    torch.save({"model": {k: v.cpu() for k, v in student.state_dict().items()}, "variant": variant,
                "outputs": outputs, "base": args.base, "camera": args.camera or "webcam",
                "clips": [Path(c).name for c in args.clips], "epochs": args.epochs}, path)
    out = report(args, [Path(c).name for c in args.clips], data, before, after, constant, path)
    print(f"\nSaved {path.relative_to(ROOT)}  (report: {out.relative_to(ROOT)})")
    for name, s in (("released  ", before), ("fine-tuned", after), ("average   ", constant)):
        print(f"  {name}: position error median {s.get('med', float('nan')):.2f} m, "
              f"p95 {s.get('p95', float('nan')):.2f} m, found {s.get('found', float('nan')):.0%} of person frames, "
              f"phantom person in {s.get('false', float('nan')):.0%} of empty frames")


if __name__ == "__main__":
    main()
