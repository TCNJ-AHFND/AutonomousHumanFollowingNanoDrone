# Human detection and tracking for human-following (webcam + Bitcraze AI-deck)

A person detector and tracker that reports where the selected person is (LEFT / CENTER / RIGHT,
bearing, distance, confidence) and outputs follow commands. It runs on a laptop webcam today, on the
AI-deck's camera stream without code changes, and in a simulator with ground truth.

```
frame source ──► YOLO person ──► wall / false-  ──► tracker ──────────► position, distance, ──► tracking data
(webcam, AI-deck,  detector       positive filter    (confirm, predict,   confidence,             (JSON / CSV / UDP,
 video, simulator)                                    re-acquire, select)  reliability, commands    Crazyflie packet)
```

## Fall deliverables: where each one is

| Deliverable | Where |
|---|---|
| Detection + tracking prototype with the laptop webcam | `python detect_human.py` |
| Left / right / centered | the POSITION indicator; `zone` and `x_offset` in the tracking data (`humanfollow/follow.py`, `ZoneClassifier`) |
| AI-deck firmware research | the team doc; summary in "AI-deck setup" below |
| Distance estimate vs measured | `tools/distance_test.py`; the simulator's `range` scenario |
| Turning, crossing, leaving view: when tracking becomes unreliable | `simulate.py --report` (ground truth); `tools/evaluate_tracking.py` on your own recordings; the `reliable` / `unreliable_reasons` fields |
| Firmware compatibility (no flashing) | `tools/verify_firmware_compat.py` (add `--build` to compile the GAP8 firmware) |
| Firmware integration plan (with Mason) | the team doc; `firmware/tracking_packet.h` |
| Consistent tracking data (with Jose) | `docs/tracking_message.schema.json`; `--log-jsonl`, `--log-csv`, `--udp`; `tools/tracking_listener.py` |
| Simulation / live demo for the Fall presentation | `python simulate.py` and `python detect_human.py` (see "Demo") |

## Setup

```bash
pip install -r requirements.txt
```

The first run downloads the `yolo11n.pt` weights (~6 MB). The simulator's person cut-outs are already
in `sim_assets/`. They come from Ultralytics' sample image `bus.jpg`, cut out with `yolo11n-seg.pt`.

## Speed (use the NVIDIA GPU)

Detection runs on the NVIDIA GPU automatically, at half precision, whenever PyTorch has CUDA. The
startup line says which device is used (`--device cpu` forces the CPU). The default
`pip install ultralytics` gives a CPU-only PyTorch. To swap in the CUDA build, run:
```bash
pip install --force-reinstall --no-deps torch==2.14.1 torchvision==0.29.1 --index-url https://download.pytorch.org/whl/cu130
```
Then check:
```bash
python tools/benchmark.py
```

A laptop GPU in a power-saving mode stays at its lowest clock and is barely faster than the CPU.
To avoid that:
- **Plug in the charger.**
- **Set the Windows power mode:** Settings → System → Power & battery → Power mode →
  **Best performance**.
- **On HP laptops:** also choose the **Performance** mode in HP Command Center.
- **Optional:** in NVIDIA Control Panel → Manage 3D settings → Program settings, add the project's
  `python.exe` and set Power management mode to **Prefer maximum performance**.

`tools/benchmark.py` prints the GPU clock under load and warns when it is stuck low. The first GPU run
after starting takes about 10 s while CUDA prepares its kernels.

## Demo

**Live (webcam):**
```bash
python detect_human.py
```
**Live (AI-deck):**
```bash
python detect_human.py --source aideck
```
**Simulation:** the drone follows a person, with a top-down map:
```bash
python simulate.py
```
**One test scenario:** see `--list` for the names.
```bash
python simulate.py --scenario leave_view
```

The window shows the camera with boxes and a status panel:
- **State:** TRACKING (detected), COASTING (briefly missed, position predicted) or SEARCHING.
- **Position:** LEFT / CENTER / RIGHT. The dashed lines on the image mark the CENTER zone.
- **Measurements:** distance and confidence.
- **Reliability:** RELIABLE or NOT RELIABLE, with the reasons.
- **Output:** the follow commands and the latest event (ACQUIRED, LOST, REACQUIRED, SELECTED).

Box colours:
- **Green:** the target.
- **Orange:** the target's predicted position while it is not detected.
- **Yellow:** other people.
- **Gray:** not yet confirmed.
- **Red:** rejected as "not a person", with the reason. Toggle these with **d**.

Keys: **click** a person to follow them, **r** forget the target, **space** pause, **s** snapshot,
**q** quit. In the simulator, **n** skips to the next scenario.

Useful options:
- `--record clip.mp4` saves the raw camera frames, so the same test can be re-run with
  `tools/evaluate_tracking.py`.
- `--save view.mp4` records the annotated view for slides.
- `--simulate-aideck` degrades the webcam to the AI-deck's image quality.

## Tracking data (for consumers such as Jose's code)

Every processed frame produces one message with a fixed set of fields:
- **Identity and time:** `frame_id`, `timestamp_unix`, `t_capture_s`, `latency_ms`.
- **State:** `state` and `target_id`.
- **Position:** `zone`, `x_offset`, `bearing_deg` and `bbox`.
- **Distance:** `distance_m` and `distance_is_upper_bound`.
- **Quality:** `confidence`, `reliable` and `unreliable_reasons`.
- **Commands:** `cmd_forward_mps` and `cmd_yaw_rate_dps`.
- **Other:** events, counts and fps.

Every field is described in [docs/tracking_message.schema.json](docs/tracking_message.schema.json)
(`schema_version` 1).

**Live UDP stream (JSON), with an example receiver:**
```bash
python detect_human.py --udp 127.0.0.1:9870
```
```bash
python tools/tracking_listener.py
```
**Files: JSON Lines and CSV.**
```bash
python detect_human.py --log-jsonl run.jsonl --log-csv run.csv
```
**From your own Python code:**
```python
from humanfollow import make_message
msg = make_message(pipe.process(frame, t), "webcam")
```

The same data packs into a 22-byte Crazyflie app-channel packet with `humanfollow.telemetry.pack_crtp`.
The C side is in [firmware/tracking_packet.h](firmware/tracking_packet.h).

## Target error for GNC

Each frame's result carries `result.gnc`, a target-error state for guidance and control:
- **Frame and units:** Crazyflie body frame, x forward, y left, metres, radians, angles + = LEFT.
- **Relative state:** the target's position and relative velocity, range and its rate, yaw and its
  rate.
- **Errors:** the range and yaw errors against the follow setpoint, and the body-frame move to the
  follow point.
- **Uncertainty:** 1-sigma values and the 2×2 position covariance from the Kalman filters.
- **Status:** `valid`, `measured`, `reliable` and `age_s`.

```python
err = pipe.process(frame, t).gnc
if err.valid and err.reliable:
    yaw_rate_cmd = Kp_yaw * err.yaw_error_rad + Kd_yaw * err.yaw_rate_rps   # + = CCW
    vx_cmd = Kp_x * err.range_error_m + Kd_x * err.range_rate_mps
```

The same values are in every tracking message as `gnc_*` fields (JSON/CSV/UDP). For the drone they
pack into a 28-byte `gnc_target_packet_t` (`firmware/tracking_packet.h`, `humanfollow.gnc.pack_gnc`).
To watch it live, run `python tools/tracking_listener.py --gnc` next to `detect_human.py --udp
127.0.0.1:9870`. Conventions, fields, controller example and simulator accuracy:
[docs/gnc_interface.md](docs/gnc_interface.md).

## Testing: distance, tracking robustness, firmware

**Distance vs tape measure.** Mark 1–8 m on the floor, then run:
```bash
python tools/distance_test.py --distances 1 2 3 4 5 6 8
```
Stand on each mark and press SPACE. It writes `results/distance/`: a table, a plot, and a calibrated
`--hfov`. `--sim` runs the same test in the simulator; `--images DIR` uses photos named like `3m_01.jpg`.

**Simulator with ground truth:**
```bash
python simulate.py --report --sim-camera webcam aideck nanocockpit nanocockpit-full
```
It runs 7 scenarios: following, crossing at increasing speeds, turning, leaving the view for 1.5, 4
and 8 s, walking behind a pillar, range 1–20 m, a second person passing in front, and walls only. It
writes `results/sim/report.md`, per-frame CSVs and plots.

**Your own recordings:** record with `python detect_human.py --record turning.mp4`, then run:
```bash
python tools/evaluate_tracking.py turning.mp4
```
It reports when and why the output was unreliable.

**Firmware compatibility:**
```bash
python tools/verify_firmware_compat.py
```
Our receiver and Bitcraze's/NanoCockpit's official clients decode the same emulated streams, and the
release versions are checked. Add `--build` to also compile the GAP8 streamer in Docker; it is not
flashed.

**Unit tests:**
```bash
python -m unittest discover tests
```

## How it tells a wall from a person

1. **A trained classifier, not motion or edges.** YOLO was trained on COCO's ~250k labelled people,
   where walls, doors and furniture are always background. A wall produces no "person" output at all,
   which is the main protection.
2. **Confidence threshold** (`--min-score`, default 0.40).
3. **Shape check.** A fully visible standing person is taller than wide. A box wider than 1.6:1 is
   rejected unless the person is cut off by the frame edge (for example a close-up torso).
4. **Texture check.** The gray-level spread inside the box must exceed a threshold. A detection on a
   blank, evenly lit surface ("flat surface") is rejected.
5. **Temporal confirmation.** A person must be detected in 3 consecutive frames (`--confirm-hits`)
   before the follower trusts them. A one-frame glitch disappears after 2 missed frames.

What it **cannot** reject: a poster, photo, screen or mirror reflection showing a person. The camera
is monocular and has no depth. If that matters, use the Flow deck's height and range data or check
that the "person" moves relative to the background.

## Smoothing and filtering

Raw per-frame values jitter, because detector boxes wobble by a few pixels. And now and then a box
is badly sized: the person crouches, is half hidden, or the detector misjudges. Three layers, all in
`humanfollow/smoothing.py`, turn that into steady values the drone can act on:

| Layer | What it does | Default |
|---|---|---|
| **Box smoothing** (One Euro filter, in the tracker) | steadies the box while the person stands still; opens up with speed, so almost no lag while they move; time-based, so it behaves the same at 7 and 30 frames/s | 0.7 Hz at rest (`--box-cutoff`) |
| **Kalman filters** for bearing and distance | weigh each measurement against a prediction, with a noise model in which distance noise grows with distance; give the approach speed and bearing rate; predict while the person is briefly missed | on |
| **Outlier gate** (part of the Kalman filters) | a measurement more than 3.5 sigma from the prediction is ignored; 3 in a row count as a real jump and are accepted | `--gate 3.5` |
| **Command smoothing** | low-pass (0.25 s) plus acceleration limits: forward 0.6 m/s² up, 1.5 m/s² down, yaw 180 °/s²; eases to a hover when the target is lost | on |

The yaw command also uses the filtered bearing rate (`kd_yaw` = 0.2) to damp overshoot.

**Switching:** `--no-smoothing` turns all of it off, to compare against raw values. In the window, the
DISTANCE panel shows the filtered value, the raw value, the approach speed and "OUTLIER IGNORED".
The tracking data carries both: `distance_m` and `bearing_deg` are filtered; `distance_raw_m`,
`bearing_raw_deg`, `distance_rate_mps`, `bearing_rate_dps` and `measurement_rejected` were added
alongside them.

**Measuring the effect:** `simulate.py --report --box-noise 0.03 --outliers 0.05`, with and without
`--no-smoothing`. The report's "Smoothness" table gives the jitter and the command steps.

## Detecting from a distance

Distance is estimated with a pinhole model: `distance = f · person_height / box_height_px`.
Here `f = (image_width/2) / tan(HFOV/2)`. Expected person heights in pixels:

| distance | laptop webcam 640 px wide, 70° | AI-deck classic 324 px / NanoCockpit full 320 px, ~87° | NanoCockpit default 160 px |
|---|---|---|---|
| 2 m  | 390 px | 145 px | 72 px |
| 5 m  | 155 px | 58 px  | 29 px |
| 10 m | 78 px  | 29 px  | 14 px |
| 15 m | 52 px  | 19 px  | 10 px |

**On by default, for following someone down a hallway:**
- **Zoom crop on the target.** When the followed person is smaller than a quarter of the image
  height, or was just missed, the detector also looks at a square crop around where they should
  be. The crop is 3× their height, at least 160 px, and is enlarged to the network's input, so
  they reach it several times bigger. It runs in the same batch as the full frame; press **d** to
  see the cyan "zoom" box.
- **Weak detections continue the target.** Far away, the detector's score for a person drops. A
  detection scoring 0.15–0.40 still passes the wall/shape checks and may continue the person
  already followed, if it is where they should be. It never starts a new person, so it adds no
  false people.
- Turn these off with `--no-focus` and `--weak-score 0`.

**For hallways, add `--long-range`:** it asks the webcam for its highest resolution (up to
1920×1080; the camera picks the nearest size it supports and the startup line says which). It also
searches a 2×2 grid of crops when nobody is found. At 1280×720 a person is twice as tall in pixels
as at 640×480, so the range roughly doubles.

```bash
python detect_human.py --long-range
```

More approaches, cheapest first:
- `--imgsz 960`: bigger network input. Helps most on high-resolution webcams.
- `--tiles 2` or `--tiles 3`: when the normal pass finds nobody, the model also searches overlapping
  crops. Each crop is upscaled, so distant people look 2–3× bigger to the network. Those frames
  cost 5× or 10× the inference time, but frames where someone is already visible cost nothing extra.
  Add `--always-tile` to search every frame. That helps when a far target competes with a nearby
  bystander.
- `--weights yolo11s.pt`: a larger model that is more accurate on small objects and about 3× slower.

The AI-deck's low resolution sets the real range limit. Test with `--simulate-aideck` before trusting
any range numbers you measured on the webcam.

**Calibrate the distance estimate:** stand fully visible at a measured distance (for example 3 m) and run
`python detect_human.py --calibrate 3`. It prints your camera's real field of view, which you then pass
as `--hfov`. Do this once for the webcam and once for the AI-deck.

## AI-deck setup

The AI-deck streams its camera over WiFi to your PC. The PC runs the detector and sends commands back
to the Crazyflie with `cflib` over the Crazyradio. The deck needs a **streamer program** on its GAP8
chip; the Python code needs no changes.

`--source aideck` works with **both** streamers Bitcraze ships. It detects which one is running, and
tries the deck's usual addresses (`192.168.4.1`, then `aideck.local`). When it connects it prints, for
example, `AI-deck: nanocockpit streamer at 192.168.4.1, 160x160 px`.

| | Option A: NanoCockpit streamer | Option B: classic `wifi-img-streamer` |
|---|---|---|
| Bitcraze's status | current recommendation | older example, still supported |
| Flashing the GAP8 | **needs a JTAG programmer** (Olimex ARM-USB-TINY-H) | over the air with the Crazyradio |
| ESP32 firmware | NanoCockpit (included in newer Crazyflie releases) | original `aideck_esp.bin` |
| WiFi network | `aideck-nanocockpit` (open) | `WiFi streaming example` |
| Image | 160×160 gray (320×320 if rebuilt), high frame rate | 324×244 gray |

**No JTAG programmer? Use option B.** It is done entirely over the radio.

`cfloader` comes with Bitcraze's client: `pip install cfclient`. Use your own Crazyflie's URI instead of
`radio://0/80/2M`; cfclient shows it when you scan. Bitcraze's guides target Ubuntu. Flashing the
ready-made `.bin` files below with `cfloader` does not need Linux. Building GAP8 code yourself does
(Docker).

### Option B: classic streamer (over the air)

1. **If you updated the Crazyflie firmware recently,** the ESP32 probably has NanoCockpit firmware.
   Put the original back. Download `aideck_esp.bin` from the
   [aideck-esp-firmware releases](https://github.com/bitcraze/aideck-esp-firmware/releases), then run:
   ```bash
   cfloader flash aideck_esp.bin deck-bcAI:esp-fw -w radio://0/80/2M
   ```
   This needs the GAP8 bootloader, which is on the deck unless someone flashed NanoCockpit over JTAG.
2. Download `aideck_gap8_wifi_img_streamer_with_ap.bin` from the
   [aideck-gap8-examples releases](https://github.com/bitcraze/aideck-gap8-examples/releases) and flash it:
   ```bash
   cfloader flash aideck_gap8_wifi_img_streamer_with_ap.bin deck-bcAI:gap8-fw -w radio://0/80/2M
   ```
3. Power-cycle the drone and connect your PC to the WiFi network **`WiFi streaming example`**.
4. Start the detector:
   ```bash
   python detect_human.py --source aideck
   ```

### Option A: NanoCockpit streamer with an Olimex ARM-USB-TINY-H (Windows)

Bitcraze's GAP8 flashing runs OpenOCD inside Docker, and Docker can only reach USB devices on Linux.
On Windows this works through WSL (Ubuntu) plus `usbipd-win`, which forwards the programmer's USB
connection into WSL. Two helper scripts in `tools/` wrap Bitcraze's exact commands.

**1. One-time PC setup**
- Administrator PowerShell: `winget install --exact dorssel.usbipd-win`
- Ubuntu (WSL): `curl -fsSL https://get.docker.com | sudo sh`, then `sudo usermod -aG docker $USER`.
  Then run `wsl --shutdown` in PowerShell and reopen Ubuntu.
- Windows: `pip install cfclient` (for the Crazyflie firmware update).

**2. Update the Crazyflie, which installs the NanoCockpit ESP32 firmware.** With the AI-deck
mounted, a battery in and the Crazyradio plugged in, run `cfclient`. Choose **Connect → Bootloader**,
select the latest release (2026.10 includes `aideck_esp_nanocockpit.bin`), and click **Program**.
After a power cycle, the WiFi network `aideck-nanocockpit` should appear.

**3. Connect the programmer.**
- Cabling: Olimex → ARM-JTAG-20-10 adapter → 10-pin cable into the AI-deck's **GAP8** connector.
  Viewed from the top with the camera at the front, that's the left of the two edge connectors.
- Pin 1: pin 1 is on the left. It is marked "1" on the bottom of the board, and is usually the red
  wire of the ribbon cable.
- Power: power the Crazyflie by battery or USB, since the programmer doesn't power the deck. Remove
  the propellers for bench work.
- USB: plug the Olimex into the PC with a USB-B cable.

**4. Flash.**
- Administrator PowerShell:
  `powershell -ExecutionPolicy Bypass -File F:\aideck-human-detection\tools\attach_jtag.ps1`
- Ubuntu: run `cd /mnt/f/aideck-human-detection`, then one of:
  - `bash tools/flash_nanocockpit.sh`: Bitcraze's released image, 160×160 at 60 fps.
  - `bash tools/flash_nanocockpit.sh --full`: builds it at 320×320 and 30 fps, which doubles the
    detection range.

  Start with the released image to prove the chain works, then flash `--full`.
- Unplug the programmer and power-cycle the Crazyflie.

**5. Test.** Connect the PC to the open WiFi network **`aideck-nanocockpit`** and run
`python detect_human.py --source aideck`. It should print
`AI-deck: nanocockpit streamer at …, 160x160 px` (or `320x320 px`).

**If something goes wrong:**
- **`attach_jtag.ps1` can't find the programmer** (USB ID `15ba:002a`): check the USB-B cable and look
  at `usbipd list`.
- **OpenOCD says "JTAG scan chain interrogation failed", "all ones" or "all zeroes"**: the Crazyflie is
  unpowered, the cable is on the ESP32 connector instead of the GAP8, or pin 1 is reversed.
- **The script says the programmer isn't visible after a replug or a WSL restart**: run
  `attach_jtag.ps1` again.
- **Images are too bright outdoors:** the streamer uses a fixed indoor exposure. Lower
  `HIMAX_INTEGRATION_MS` in `~/aideck/aideck-gap8-examples/nanocockpit/examples/streamer/config.h` and
  re-run `--full`.

**Switching back to the classic examples later** means restoring the GAP8 bootloader over JTAG (the
[aideck-gap8-bootloader](https://github.com/bitcraze/aideck-gap8-bootloader) repository) and the
original ESP32 firmware. See Bitcraze's
[switching firmware](https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/master/development/switching-firmware/) guide.

If you turned on "Use UDP for transmission" in the ESP32 firmware, the detector handles that too.

### Tips

- **Download the model first.** While your PC is on the deck's WiFi it has no internet, so run
  `python detect_human.py` once beforehand. The `yolo11n.pt` file in this folder is already the model.
- **Deck on your own WiFi (station mode):** classic → pass `--aideck-ip <IP shown in cfclient's console
  tab>`; NanoCockpit is found automatically as `aideck.local`.
- **Color AI-deck:** add `--aideck-color`.
- **Tune for the deck before flying:** `--simulate-aideck` (classic, 324×244),
  `--simulate-aideck nanocockpit` (160×160) or `--simulate-aideck nanocockpit-full` (320×320).
- **Error "Could not reach the AI-deck":** check that the PC is on the deck's WiFi, the drone is powered,
  and a streamer is flashed. In Bitcraze's own viewer (`opencv-viewer.py` for classic, `plt_viewer` for
  NanoCockpit), the image should show too.
- Frames are read on a background thread and only the newest is kept, so slow detection never makes
  the drone chase stale images.

**No drone handy?** `tools/fake_aideck.py` streams your webcam (or a video) using the deck's exact
protocol. Add `--protocol nanocockpit` (and `--full`) to imitate NanoCockpit:

```bash
python tools/fake_aideck.py
```
```bash
python detect_human.py --source aideck --aideck-ip 127.0.0.1
```

## Moving to the AI-deck's GAP8

YOLO is too big for the GAP8. Onboard, the person is found by **PULP-Frontnet**, the network
NanoCockpit runs on the AI-deck. The tracker, smoothing, GNC data and logs stay the same.
`--brain` picks what finds the person:

```bash
python detect_human.py --brain frontnet                       # the onboard network, run on the laptop (preview)
python detect_human.py --source aideck --brain onboard        # the GAP8's own estimate (laptop just watches)
python detect_human.py --source aideck --shadow onboard       # YOLO in charge, GAP8 estimate beside it (compare)
python detect_human.py --source aideck --offboard-control     # laptop estimate -> GAP8 -> Crazyflie follow-me controller
```

The transition goes in five phases, each with its own command and pass/fail check: laptop only,
AI-deck as camera, laptop brain with the onboard controller, onboard brain in shadow, onboard brain
flying. The firmware for each phase, the open STM32 question, and the limits are in
[docs/gap8_transition.md](docs/gap8_transition.md). `tools/flash_nanocockpit.sh --frontnet
[--offboard]` builds and flashes the GAP8 side.

### Making PULP-Frontnet track like YOLO in your rooms

The released PULP-Frontnet was trained in one lab, so in other rooms its estimates are rough and
it always "sees" someone. `tools/train_frontnet.py` fine-tunes it with **YOLO as the teacher**:
YOLO and the tracker label recorded frames automatically (person position, or "nobody here"), and
PULP-Frontnet learns to match them. It also gets a fifth output, the probability that a person is in
view. The layers and size stay the same, so it still fits the GAP8.

```bash
python detect_human.py --record recordings/room1.mp4          # 2-3 min: walk around 1-6 m away, turn, leave the view
python tools/train_frontnet.py recordings/room1.mp4 --name webcam
python detect_human.py --brain frontnet --frontnet-model models/Frontnet160x32_webcam.pt
```

Trained on `room1.mp4` (3.5 min, 1.6-8 m) plus the 10-30 clip (`results/frontnet_finetune/webcam.md`),
compared with YOLO on held-out frames:

| | Released | Fine-tuned | Constant guess |
|---|---|---|---|
| Position error, median | 2.6 m | 0.19 m | 0.94 m |
| Position error, 95th percentile | 5.5 m | 0.72 m | 2.5 m |
| Bearing error, median | 5.7° | 0.7° | 7.5° |
| Distance error, median | 67 % | 5 % | 20 % |

Through the whole tracker on `room1.mp4` (mostly training frames): 0.09 m median difference from
YOLO, 0.43 m 95th percentile, the same jitter as YOLO. It still tracks a phantom person in 191 of
the 299 frames where YOLO sees nobody: the clips had only 14 frames of a truly empty room, so the
"nobody here" output needs more of them. Record 30-60 s of the empty room (and the room with you
only partly in view) and train on all clips together. For the drone, record with the AI-deck
itself (`--source aideck --record ...`, then `--camera aideck` when training).

## Wiring the commands to the Crazyflie (sketch, untested)

`result.follow` gives `forward_mps` and `yaw_rate_dps` (+ = turn right). You need a Flow deck for
velocity control. **Test with the propellers removed first and confirm the yaw direction.**

```python
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander
from humanfollow import HumanFollowPipeline, YoloPersonDetector, open_source

URI = "radio://0/80/2M/E7E7E7E7E7"
YAW_SIGN = 1          # flip to -1 if the drone turns away from the person

cflib.crtp.init_drivers()
pipe = HumanFollowPipeline(YoloPersonDetector(), hfov_deg=87)
with open_source("aideck") as cam, \
     SyncCrazyflie(URI, cf=Crazyflie(rw_cache="./cache")) as scf, \
     MotionCommander(scf, default_height=1.0) as mc:      # takes off; lands when the block exits
    while True:
        frame = cam.read()                                 # raises after 5 s without frames -> lands
        if frame is None:
            break
        f = pipe.process(frame).follow                     # no person -> zeros -> hover
        mc.start_linear_motion(f.forward_mps, 0.0, 0.0, rate_yaw=YAW_SIGN * f.yaw_rate_dps)
```

Tune the gains and limits in `FollowConfig` (`humanfollow/follow.py`). Defaults are conservative:
0.4 m/s forward, 60°/s yaw, 1.5 m follow distance. The drone backs off when the person fills the frame.

## Files

| file | purpose |
|---|---|
| `detect_human.py` | live demo app (window / headless / recording / tracking data / calibration) |
| `humanfollow/sources.py` | webcam, file and AI-deck sources, latest-frame threading, AI-deck simulation |
| `humanfollow/detector.py` | YOLO person detector and tiling for far-away people |
| `humanfollow/filters.py` | wall and false-positive rejection |
| `humanfollow/tracker.py` | confirmation, motion prediction, target lock, re-acquisition, click selection |
| `humanfollow/follow.py` | LEFT/CENTER/RIGHT zones, distance and bearing, follow commands |
| `humanfollow/gnc.py`, `docs/gnc_interface.md` | target error for guidance/control: body-frame position, velocity, errors, covariance, 28-byte packet |
| `humanfollow/frontnet.py`, `docs/gap8_transition.md` | PULP-Frontnet (the GAP8's network) on the laptop, onboard/shadow brains, offboard inference |
| `humanfollow/smoothing.py` | box smoothing (One Euro), Kalman filters with outlier gate, command smoothing |
| `humanfollow/pipeline.py` | ties it together (`HumanFollowPipeline`), reliability, dashboard |
| `tools/train_frontnet.py` | fine-tunes PULP-Frontnet with YOLO labels from your own clips (adds "nobody here") |
| `tools/fake_aideck.py` | AI-deck stream emulator for testing without hardware |
| `tools/attach_jtag.ps1` | shares the Olimex JTAG programmer with WSL (run as administrator) |
| `tools/flash_nanocockpit.sh` | flashes NanoCockpit GAP8 apps: the streamer (released, or `--full` 320×320) or PULP-Frontnet (`--frontnet [--offboard]`); `--build-only` compiles without flashing |
| `simulate.py`, `humanfollow/sim.py` | simulator with ground truth, demo and test scenarios |
| `humanfollow/telemetry.py` | tracking message, JSON/CSV/UDP writers, Crazyflie packet |
| `tools/distance_test.py` | distance estimate vs measured, with calibration |
| `tools/evaluate_tracking.py` | tracking report for recorded clips (when it became unreliable) |
| `tools/tracking_listener.py` | example UDP consumer of the tracking data |
| `tools/benchmark.py` | detection speed on this computer, and whether the GPU is held back |
| `tools/verify_firmware_compat.py` | firmware/protocol compatibility checks |
| `firmware/tracking_packet.h` | C struct of the Crazyflie tracking packet |
| `docs/tracking_message.schema.json` | the tracking message, field by field |
| `tests/` | `python -m unittest discover tests` |

Note: Ultralytics is AGPL-3.0 licensed. That is fine for a school project, but check the license
before using it in a commercial product.
