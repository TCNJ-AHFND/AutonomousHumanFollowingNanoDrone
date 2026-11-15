# PULP-Frontnet fine-tuned with YOLO labels: `webcam`

Clips: `room1.mp4`, `2026-10-30_demo_raw.mp4` (camera: webcam).
Labelled frames: 2195 with a person (YOLO, tracked reliably, 0.5-8.0 m), 1098 with nobody. Training on 4 of every 5 five-second blocks, 40 epochs; scores on the held-out blocks (427 person frames, 303 empty frames).

Agreement with YOLO (YOLO = reference):

| Model | Position error, median | 95th pct | Distance error, median | Bearing error | Head height error | Person frames found | Empty frames with a phantom person |
|---|---|---|---|---|---|---|---|
| Frontnet160x32 (released) | 2.63 m | 5.51 m | 67% | 5.7 deg | 0.30 m | 100% | 100% |
| Frontnet160x32_webcam (fine-tuned) | 0.20 m | 0.56 m | 5% | 0.7 deg | 0.05 m | 100% | 0% |
| always the training average (sanity check) | 0.93 m | 2.48 m | 20% | 7.6 deg | 0.25 m | 100% | 100% |

The fine-tuned model must clearly beat the last row; if not, it has only learned the average and the clips need more variety (distances 1-6 m, left/right, sitting/standing).

Proposed hand-over criterion (docs/gap8_transition.md, phase 3): median < 0.3 m, 95th percentile < 0.6 m.

The released model has no presence output: it counts as "found" whenever its distance is plausible (0.3-8 m), so it finds a phantom person in most empty frames.

Held-out frames come from the same clips, so these scores are optimistic for a new room. Check a new room with a clip that was not used for training:

```
python detect_human.py --source NEW_CLIP.mp4 --shadow frontnet --frontnet-model models/Frontnet160x32_webcam.pt --log-jsonl shadow.jsonl
python tools/evaluate_tracking.py --from-log shadow.jsonl
```

Deploying on the GAP8 needs the int8 network regenerated from these weights (see docs/gap8_transition.md, phase 5). With the presence output, the GAP8 app must also read the 5th value and not send a pose when it is below 0 (logit; 0.5 probability).
