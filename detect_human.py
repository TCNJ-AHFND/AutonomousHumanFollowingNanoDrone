"""Live human detection and tracking for a webcam or the Bitcraze AI-deck (Fall demo app).

  python detect_human.py                         # laptop webcam
  python detect_human.py --simulate-aideck       # webcam degraded to AI-deck quality (324x244 gray)
  python detect_human.py --source aideck         # the AI-deck over WiFi (classic or NanoCockpit streamer)
  python detect_human.py --source clip.mp4       # a video, an image, or a folder of images
  python detect_human.py --log-jsonl run.jsonl --udp 127.0.0.1:9870   # tracking data out
  python detect_human.py --record test_turning.mp4                    # save raw frames to re-test

Keys: q / Esc quit, r forget the target, click a person to follow them, d show/hide rejected
detections, space pause, s save a snapshot.
"""
from __future__ import annotations

import argparse
import signal
import statistics
import time

import cv2

from humanfollow import (CAMERA_HFOV, FilterConfig, FollowConfig, HumanFollowPipeline,
                         PersonTracker, TelemetryWriter, YoloPersonDetector, ZoneClassifier, draw,
                         make_message, open_source, simulate_aideck)
from humanfollow.follow import implied_hfov
from humanfollow.display import fit_height, screen_work_area
from humanfollow.pipeline import view_scale as display_view_scale
from humanfollow.frontnet import pose_from_target_error
from humanfollow.smoothing import SmoothingConfig
from humanfollow.sources import AIDECK_MODES


def add_pipeline_args(p: argparse.ArgumentParser) -> None:
    """Detection/tracking/following options shared by the tools."""
    det = p.add_argument_group("detection")
    det.add_argument("--brain", choices=["yolo", "frontnet", "onboard"], default="yolo",
                     help="what finds the person: yolo = YOLO on the laptop; frontnet = the AI-deck's "
                          "onboard network (PULP-Frontnet) run on the laptop, to preview it; onboard = "
                          "the GAP8's own estimate from the NanoCockpit stream (see docs/gap8_transition.md)")
    det.add_argument("--frontnet-model", default="Frontnet160x32",
                     help="PULP-Frontnet for --brain frontnet / --shadow frontnet: Frontnet160x32, "
                          "Frontnet160x16, or a fine-tuned .pt from tools/train_frontnet.py")
    det.add_argument("--weights", default="yolo11n.pt",
                     help="any Ultralytics detection model, e.g. yolo11s.pt for more accuracy")
    det.add_argument("--imgsz", type=int, default=640, help="network input size")
    det.add_argument("--tiles", type=int, default=0,
                     help="when nobody is found, also search an NxN grid of upscaled crops (far people)")
    det.add_argument("--always-tile", action="store_true", help="run the tile search on every frame")
    det.add_argument("--min-score", type=float, default=0.40, help="confidence needed to count as a person")
    det.add_argument("--weak-score", type=float, default=0.15,
                     help="lower confidence that may still continue the followed person (far away); "
                          "0 turns this off")
    det.add_argument("--no-focus", action="store_true",
                     help="don't zoom in on the followed person when they are small in the image")
    det.add_argument("--long-range", action="store_true",
                     help="for hallways and long distances: highest webcam resolution (up to 1920x1080) "
                          "and a 2x2 tile search when nobody is found (unless set otherwise)")
    det.add_argument("--device", default=None,
                     help="default: the NVIDIA GPU when PyTorch has CUDA, else the CPU; 'cpu' forces the CPU")

    trk = p.add_argument_group("tracking")
    trk.add_argument("--confirm-hits", type=int, default=3, help="frames a person must be seen before trusted")
    trk.add_argument("--max-lost", type=float, default=1.5,
                     help="seconds the target is predicted ('coasting') after it stops being detected")
    trk.add_argument("--reacquire", type=float, default=5.0,
                     help="seconds a lost target is remembered, to give it the same id when it returns")
    trk.add_argument("--lock-target", action="store_true",
                     help="keep following the first person locked onto, even when someone else is "
                          "closer (default: always follow the closest person)")
    trk.add_argument("--closer-margin", type=float, default=0.15,
                     help="switch to another person only when their box is this much taller "
                          "(closer) than the target's, e.g. 0.15 = 15%%")
    trk.add_argument("--switch-delay", type=float, default=0.5,
                     help="seconds another person must stay clearly closer before the target switches")
    trk.add_argument("--center-band", type=float, default=0.15,
                     help="half-width of the CENTER zone as a fraction of the half image width")

    fol = p.add_argument_group("following")
    fol.add_argument("--camera", choices=sorted(CAMERA_HFOV),
                     help="FOV preset (default: aideck for AI-deck/simulated input, else webcam)")
    fol.add_argument("--hfov", type=float, help="horizontal field of view in degrees (overrides --camera)")
    fol.add_argument("--person-height", type=float, default=1.7, help="metres")
    fol.add_argument("--target-distance", type=float, default=1.5, help="follow distance in metres")
    fol.add_argument("--max-forward", type=float, default=0.4, help="forward speed limit, m/s")

    smo = p.add_argument_group("smoothing and filtering")
    smo.add_argument("--no-smoothing", action="store_true",
                     help="raw per-frame values: no box smoothing, Kalman filters or command smoothing")
    smo.add_argument("--box-cutoff", type=float, default=0.7,
                     help="box smoothing at rest, Hz: lower = steadier but slower (One Euro min cut-off)")
    smo.add_argument("--gate", type=float, default=3.5,
                     help="reject a distance/bearing measurement further than this many sigmas "
                          "from the prediction as an outlier")


def build_pipeline(args, aideck_like: bool) -> HumanFollowPipeline:
    hfov = args.hfov or CAMERA_HFOV[args.camera or ("aideck" if aideck_like else "webcam")]
    if getattr(args, "long_range", False) and not args.tiles:
        args.tiles = 2
    floor = args.weak_score if args.weak_score > 0 else args.min_score
    brain = getattr(args, "brain", "yolo")
    if brain == "frontnet":
        from humanfollow.frontnet import FrontnetDetector
        detector = FrontnetDetector(hfov, args.person_height, args.frontnet_model, args.device)
    elif brain == "onboard":
        from humanfollow.frontnet import OnboardDetector
        detector = OnboardDetector(None, hfov, args.person_height)   # source attached later
    else:
        detector = YoloPersonDetector(args.weights, conf=min(0.25, args.min_score, floor),
                                      imgsz=args.imgsz, tiles=args.tiles,
                                      always_tile=args.always_tile, device=args.device)
    pipe = HumanFollowPipeline(
        detector, hfov,
        filter_cfg=FilterConfig(min_score=args.min_score, weak_min_score=args.weak_score),
        tracker=PersonTracker(confirm_hits=args.confirm_hits, max_lost_s=args.max_lost,
                              reacquire_s=args.reacquire,
                              box_min_cutoff_hz=None if args.no_smoothing else args.box_cutoff,
                              follow_closest=not args.lock_target,
                              closer_margin=args.closer_margin, switch_after_s=args.switch_delay),
        follow_cfg=FollowConfig(person_height_m=args.person_height,
                                target_distance_m=args.target_distance,
                                max_forward_mps=args.max_forward),
        zones=ZoneClassifier(center_band=args.center_band),
        smoothing_cfg=SmoothingConfig(enabled=not args.no_smoothing, gate_sigma=args.gate))
    pipe.focus = not args.no_focus
    return pipe


def make_shadow(args, source, hfov_deg: float):
    """--shadow: a function frame, result -> second estimate (dict) for display and the logs."""
    if not args.shadow:
        return None
    import math

    from humanfollow.frontnet import FrontnetModel, network_input, onboard_pose, pose_box
    model = FrontnetModel(args.frontnet_model, args.device) if args.shadow == "frontnet" else None

    def estimate(frame, res):
        pose = model(network_input(frame, hfov_deg)) if model else onboard_pose(source)
        if pose is None or (pose.presence is not None and pose.presence < 0.5):
            return None
        g = res.gnc
        delta = math.hypot(pose.x - g.x_m, pose.y - g.y_m) if g is not None and g.valid else None
        box = pose_box(pose, frame.shape[1], frame.shape[0], hfov_deg, args.person_height)
        return {"source": args.shadow, "x_m": pose.x, "y_m": pose.y, "z_m": pose.z,
                "phi_rad": pose.phi, "delta_m": delta, "box": box}
    return estimate


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = p.add_argument_group("input")
    src.add_argument("--source", default="0", help="webcam index, 'aideck', or a video/image/folder path")
    src.add_argument("--simulate-aideck", nargs="?", const="classic", choices=sorted(AIDECK_MODES),
                     help="degrade frames to AI-deck quality: classic = 324x244 (wifi-img-streamer), "
                          "nanocockpit = 160x160, nanocockpit-full = 320x320")
    src.add_argument("--aideck-ip", default=None,
                     help="AI-deck address (default: try 192.168.4.1, then aideck.local)")
    src.add_argument("--aideck-port", type=int, default=5000)
    src.add_argument("--aideck-color", action="store_true", help="AI-deck has the color camera (raw Bayer)")
    src.add_argument("--width", type=int, help="requested webcam width")
    src.add_argument("--height", type=int, help="requested webcam height")
    add_pipeline_args(p)
    gap = p.add_argument_group("AI-deck GAP8 transition (docs/gap8_transition.md)")
    gap.add_argument("--shadow", choices=["frontnet", "onboard"],
                     help="also show and log a second estimate next to the main brain, to compare: "
                          "frontnet = PULP-Frontnet on the laptop, onboard = the GAP8's own output")
    gap.add_argument("--offboard-control", action="store_true",
                     help="send the laptop's estimate to the AI-deck as NanoCockpit offboard inference, "
                          "for the Crazyflie's follow-me controller (needs the pulp-frontnet GAP8 app "
                          "built for offboard inference); only reliable estimates are sent")
    p.add_argument("--calibrate", type=float, metavar="METRES",
                   help="stand fully visible at this distance; prints the camera's real HFOV")

    out = p.add_argument_group("output")
    out.add_argument("--headless", action="store_true", help="no window; print one line per frame")
    out.add_argument("--window-height", type=int, default=0,
                     help="window height in pixels (default: fill the screen; e.g. 480 for a small window)")
    out.add_argument("--log-jsonl", help="write the tracking data, one JSON message per frame")
    out.add_argument("--log-csv", help="write the tracking data as CSV")
    out.add_argument("--udp", metavar="HOST:PORT", help="send each tracking message as a UDP datagram")
    out.add_argument("--record", help="save the raw input frames to this .mp4 (to re-run tests later)")
    out.add_argument("--save", help="save the annotated view to this .mp4")
    out.add_argument("--hide-rejected", action="store_true", help="don't draw rejected detections")
    out.add_argument("--max-frames", type=int, default=0, help="stop after this many frames")
    return p.parse_args()


def main():
    args = parse_args()
    aideck_like = args.source.lower() == "aideck" or bool(args.simulate_aideck)
    pipe = build_pipeline(args, aideck_like)
    title = pipe.detector.name + (f" | sim {args.simulate_aideck}" if args.simulate_aideck else "")
    print(f"Detector: {pipe.detector.name} on {pipe.detector.device_name}   HFOV: {pipe.hfov_deg:.0f} deg   "
          f"source: {args.source}")

    show_rejected = not args.hide_rejected
    work_area = None
    view_scale = [1]
    window = "Human tracking"
    if not args.headless:
        work_area = screen_work_area()      # also makes the window sharp on high-DPI screens
        cv2.namedWindow(window)

        def on_mouse(event, x, y, *_):
            if event == cv2.EVENT_LBUTTONDOWN:
                s = view_scale[0]
                if not pipe.tracker.select_at(x / s, y / s):
                    print("No confirmed person under the cursor")
        cv2.setMouseCallback(window, on_mouse)

    raw_writer = view_writer = None
    display_height: int | None = None
    window_placed = False
    calib: list[float] = []
    fps, n, paused = 0.0, 0, False
    last = time.perf_counter()
    live = args.source.lower() == "aideck" or args.source.isdigit()
    # Ctrl-C ends the loop normally, so recordings are finished and stay playable.
    stop_requested: list[bool] = []
    signal.signal(signal.SIGINT, lambda *_: stop_requested.append(True))
    if args.long_range and args.source.isdigit() and not (args.width or args.height):
        args.width, args.height = 1920, 1080      # the camera picks its nearest supported size
    with open_source(args.source, args.aideck_ip, args.aideck_port, args.aideck_color,
                     args.width, args.height) as source, \
         TelemetryWriter(args.log_jsonl, args.log_csv, args.udp) as telemetry:
        if args.brain == "onboard":
            pipe.detector.source = source
        shadow = make_shadow(args, source, pipe.hfov_deg)
        if (args.brain == "onboard" or args.shadow == "onboard" or args.offboard_control) \
                and args.source.lower() != "aideck":
            print("Note: --brain onboard / --shadow onboard / --offboard-control need --source aideck "
                  "with the NanoCockpit streamer")
        sent = 0
        while not stop_requested:
            if paused:
                key = cv2.waitKey(50) & 0xFF
                if key == ord(" "):
                    paused = False
                elif key in (ord("q"), 27):
                    break
                continue
            frame = source.read()
            if frame is None:
                break
            if args.record:
                if raw_writer is None:
                    raw_writer = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*"mp4v"), 15,
                                                 (frame.shape[1], frame.shape[0]))
                raw_writer.write(frame)
            if args.simulate_aideck:
                frame = simulate_aideck(frame, args.simulate_aideck)
            res = pipe.process(frame, source.timestamp)
            if shadow is not None:
                res.shadow = shadow(frame, res)
            if args.offboard_control and args.brain != "onboard" and res.reliable and res.gnc.valid:
                pose = pose_from_target_error(res.gnc)
                if pose and source.send_inference(pose.x, pose.y, pose.z, pose.phi, source.metadata):
                    sent += 1
            n += 1
            now = time.perf_counter()
            fps = 0.9 * fps + 0.1 / max(now - last, 1e-6) if n > 1 else 1 / max(now - last, 1e-6)
            last = now

            if live:
                age = time.monotonic() - source.timestamp
                msg = make_message(res, args.source, fps, time.time() - age, age * 1000)
            else:
                msg = make_message(res, args.source, fps)
            telemetry.write(msg)

            f = res.follow
            if args.calibrate and res.target is not None and res.reliable:
                calib.append(implied_hfov(res.frame_size[0], res.target.height, args.calibrate,
                                          args.person_height))
                if len(calib) % 30 == 0:
                    print(f"calibration: HFOV ~ {statistics.median(calib):.1f} deg ({len(calib)} samples)")

            if args.headless:
                if f.has_target:
                    status = (f"#{msg['target_id']} {msg['zone']:6s} x {f.x_offset:+.2f} "
                              f"dist {'<' if f.distance_is_upper_bound else ''}{f.distance_m:.2f} m "
                              f"conf {res.confidence:.2f}")
                else:
                    status = "no target"
                sh = res.shadow
                print(f"frame {n:5d} {fps:5.1f} FPS {res.state.value:9s} {status}"
                      + (f"  {sh['source']} x {sh['x_m']:+.2f} y {sh['y_m']:+.2f}"
                         + (f" (diff {sh['delta_m']:.2f} m)" if sh['delta_m'] is not None else "")
                         if sh else "")
                      + (f"  events {res.events}" if res.events else "")
                      + ("" if res.reliable else f"  unreliable: {','.join(res.reasons)}"))

            if not args.headless or args.save:
                if display_height is None:      # first frame: size the window to the screen
                    display_height = args.window_height or (
                        fit_height(frame.shape[1], frame.shape[0], 1, work_area) if work_area else 480)
                vis = draw(frame, res, fps, title, show_rejected=show_rejected,
                           center_band=args.center_band, last_event=pipe.last_event,
                           detector=pipe.detector, display_height=display_height)
                view_scale[0] = display_view_scale(frame.shape[1], frame.shape[0], display_height)
                if args.save:
                    if view_writer is None:
                        view_writer = cv2.VideoWriter(args.save, cv2.VideoWriter_fourcc(*"mp4v"), 15,
                                                      (vis.shape[1], vis.shape[0]))
                    view_writer.write(vis)
                if not args.headless:
                    cv2.imshow(window, vis)
                    if not window_placed:
                        cv2.moveWindow(window, work_area[0], work_area[1])
                        window_placed = True
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("q"), 27):
                        break
                    if key == ord("r"):
                        pipe.tracker.reset_target()
                    if key == ord("d"):
                        show_rejected = not show_rejected
                    if key == ord(" "):
                        paused = True
                    if key == ord("s"):
                        name = f"snapshot_{int(time.time())}.png"
                        cv2.imwrite(name, vis)
                        print("saved", name)
            if args.max_frames and n >= args.max_frames:
                break
        if args.offboard_control:
            print(f"Sent {sent} offboard inferences to the AI-deck")
        if source.dropped:
            print(f"{source.dropped} frames were skipped because processing was slower than the camera")

    for w in (raw_writer, view_writer):
        if w is not None:
            w.release()
    if not args.headless:
        cv2.destroyAllWindows()
    if calib:
        print(f"Calibrated HFOV: {statistics.median(calib):.1f} deg -> rerun with --hfov "
              f"{statistics.median(calib):.1f}")


if __name__ == "__main__":
    main()
