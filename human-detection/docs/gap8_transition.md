# From the laptop to the AI-deck's GAP8

The goal: move person detection from the laptop onto the AI-deck in small steps, each testable on
its own, without rewriting the rest of the system.

## The idea: one estimate, three possible "brains"

Everything after "find the person" stays the same in every phase:
- **Shared code:** tracker, smoothing, GNC target error (`docs/gnc_interface.md`), dashboard and
  logs.
- **Shared drone controller:** NanoCockpit's follow-me controller on the STM32. It takes a pose
  estimate `(x, y, z, phi)` in the drone's body frame (x forward, y left, z up). Each estimate
  carries the Crazyflie's clock at capture, so the controller compensates for latency.

Only the source of that estimate changes:

| `--brain` | Where the network runs | Network |
|---|---|---|
| `yolo` (default) | laptop | YOLO11n, 2.6 M weights, 203 M MAC per frame even at 160×160 |
| `frontnet` | laptop, running the GAP8's network | PULP-Frontnet 160×32, 304 k weights, 14 M MAC per frame |
| `onboard` | GAP8 (NanoCockpit `pulp-frontnet` app) | the same PULP-Frontnet, int8, generated with DORY |

YOLO cannot run on the GAP8: it needs 14× the compute and its weights do not fit in the GAP8's
512 kB of fast memory. PULP-Frontnet was designed for it.

`--shadow frontnet|onboard` runs a second brain next to the main one. It is drawn in magenta and
logged as `shadow_*` fields, so the two can be compared before handing over.

NanoCockpit's GAP8 app has a compile-time switch, `NETWORK_ONBOARD_INFERENCE`. On, the GAP8 runs
PULP-Frontnet itself. Off (`--offboard`), it takes the estimate from the laptop over WiFi instead
and forwards it to the STM32 in the same way. So the laptop can fly the drone through exactly the
path the onboard network uses later.

```
 phase 2:  camera ─► GAP8 ──WiFi──► laptop YOLO ─► pose ──WiFi──► GAP8 ──UART1──► STM32 follow-me
 phase 4:  camera ─► GAP8 PULP-Frontnet ─► pose ───────────────────────────────► STM32 follow-me
                       └──WiFi──► laptop (monitoring only: --brain onboard)
```

## Phases

Each phase has a command and a check to pass before moving on.

| Phase | What runs where | How | Move on when |
|---|---|---|---|
| **0. Laptop only** (now) | webcam + YOLO on the laptop | `python detect_human.py`, `python simulate.py` | distance test and real test clips are OK (`tools/distance_test.py`, `tools/evaluate_tracking.py`) |
| **0b. Preview the onboard network** (now) | webcam + PULP-Frontnet on the laptop | `python detect_human.py --shadow frontnet`, or `--brain frontnet`; fine-tune it: `tools/train_frontnet.py` (below) | you know how it behaves; the released model is not trustworthy on webcam images (see Limits) |
| **1. AI-deck as a camera** | AI-deck streams; YOLO on the laptop | flash `bash tools/flash_nanocockpit.sh` (160×160, the network's format); run `python detect_human.py --source aideck`. Record clips with `--record`, then `python tools/train_frontnet.py clips... --camera aideck --name deck` | tracking works on the AI-deck's images; the fine-tuned network beats the released one on held-out clips |
| **2. Laptop brain, drone controller** | YOLO on the laptop; STM32 follow-me controller flies | flash `bash tools/flash_nanocockpit.sh --frontnet --offboard`; STM32: see Firmware; run `python detect_human.py --source aideck --offboard-control` | stable following with the laptop brain, props-off bench test first |
| **3. Onboard brain in shadow** | PULP-Frontnet on the GAP8, control off; YOLO on the laptop for comparison | flash `bash tools/flash_nanocockpit.sh --frontnet`; keep the controller disabled; run `python detect_human.py --source aideck --shadow onboard --log-jsonl shadow.jsonl`, then `python tools/evaluate_tracking.py --from-log shadow.jsonl` | proposed: median difference < 0.3 m and 95th percentile < 0.6 m in **your** environment |
| **4. Onboard brain flies** | everything on the drone | enable the controller; optionally watch with `python detect_human.py --source aideck --brain onboard` | the drone follows without the laptop |
| **5. Optional: your own onboard network** | a detector you train, on the GAP8 | see below | |

In phase 2, the laptop only sends estimates marked `reliable`. When it stops sending (person lost,
laptop closed), NanoCockpit's controller disables control after 750 ms of silence
(`FRONTNET_INFERENCE_TIMEOUT`).

## How the laptop's estimate becomes a pose

`humanfollow.frontnet.pose_from_target_error()` maps the GNC target error to the controller's
inputs:
- **Position:** `x`, `y` = the target's position in the body frame (`gnc_x_m`, `gnc_y_m`).
- **Height:** `z` = range × tan(elevation of the box centre).
- **Heading:** `phi` = the target's direction (`gnc_yaw_rad`).

NanoCockpit's controller places the drone `horizontalDistance` (1.5 m) from the person along
their heading, and points it at them. With `phi` = the line of sight, the drone holds its position
on the current line of sight at the follow distance. That means behind someone walking away, and
in front of someone walking towards it. PULP-Frontnet estimates the person's real heading instead,
so in phase 4 the drone moves in front of the person's face. The two behaviours differ;
decide which one the project wants.

## Firmware

| Part | Phases 1 | Phases 2–4 |
|---|---|---|
| ESP32 | NanoCockpit WiFi firmware (`aideck_esp_nanocockpit.bin`, installed by Crazyflie release 2026.10) | same |
| GAP8 | NanoCockpit streamer | NanoCockpit `pulp-frontnet` (Bitcraze aideck-gap8-examples 2026.10.2), JTAG only, no released binary: `tools/flash_nanocockpit.sh --frontnet [--offboard]` |
| STM32 | any | a follow-me controller that reads the estimate from UART1 (see below) |

STM32 is the open item for Mason. Bitcraze's current Crazyflie firmware receives the GAP8's
estimate over UART1, but does not use it. The follow-me controller exists only in
[upstream NanoCockpit](https://github.com/idsia-robotics/nanocockpit) (`src/stm32/app`). It is
built on Crazyflie firmware 2021.06, and its README says to flash 2021.06 to the NRF51 too.
Options:

1. **Use NanoCockpit's STM32 app as is:** proven in their experiments, but old firmware.
2. **Port its receive code and controller to an app on current firmware.** Current firmware
   already has `app_state_stream_aideck`, which sends the drone's state to the GAP8.
3. **Phases 0–1 only:** fly from the laptop with the 28-byte GNC packet over the Crazyradio app
   channel (`gnc_target_packet_t`), and Mason's own controller.

Offboard mode (`--offboard`) enables two-way SPI (`CPX_SPI_BIDIRECTIONAL`). That lowers the SPI
clock from 30 to 7.2 MHz, so the image frame rate drops; the estimate itself is tiny.

## What was verified without hardware

`python tools/verify_firmware_compat.py` checks:
- **Our reply:** the offboard-inference reply is byte-identical to NanoCockpit's own client
  (`StreamerClient.send_reply`, 41 bytes).
- **Frame metadata:** the Crazyflie state and onboard inference are read correctly from frames
  built with NanoCockpit's own `StreamerMetadata` structure.

`tools/fake_aideck.py --protocol nanocockpit --inference X Y Z PHI` acts as a GAP8 running
PULP-Frontnet. It prints the estimates it receives in offboard mode. The full loop was tested with
it: laptop YOLO → 18 estimates received, each with its frame's Crazyflie timestamp.

PULP-Frontnet on the laptop gives a plausible pose on NanoCockpit's real AI-deck test image
(`inputs.hex`): a person standing left of centre, about 2.4 m away.

## Fine-tuning PULP-Frontnet with YOLO as the teacher

`tools/train_frontnet.py` fixes the main limit below, the room and camera the network was trained
on. On recorded clips, YOLO and the tracker give the labels:
- **Person tracked reliably** (measured this frame, 0.5-8 m, not cut off): `x`, `y` from the GNC
  target error, `z` (head height) from the box.
- **Nobody detected, nothing tracked:** a "nobody here" frame.
- **Everything else** (coasting, unreliable, far away): skipped.

The heading `phi` cannot be measured from a box, so the network is trained to keep the released
model's heading estimate. Training augments lighting, noise, blur, vignetting and left/right
mirroring. It holds out every 5th five-second block of every clip, and writes a report comparing
the released model, the fine-tuned one and a constant guess against YOLO.

The fine-tuned model has a fifth output, a presence logit, so `--brain frontnet` stops tracking
when nobody is there. `--no-presence` keeps exactly the four outputs NanoCockpit's app expects.

Train on the camera you will fly with. Webcam clips fix the webcam preview. For the drone, record
AI-deck clips in phase 1 (160×160, `--camera aideck`), then check the result in phase 3's shadow
test. Phase 3 needs the fine-tuned weights on the GAP8 (phase 5's tool chain).

## Limits

- **The released PULP-Frontnet was trained in one lab**, and Bitcraze warns that it works less
  well in rooms that differ from its training data. On this project's simulator images it fails:
  its distance estimate stays near 1 m whatever the true distance. So the simulator cannot judge
  it; real recordings in your environment can. Fine-tune it on them (above).
- **The released model always outputs a pose.** It cannot say "nobody is here". `--brain
  frontnet`/`onboard` drop poses outside 0.3–8 m. A fine-tuned model with the presence output
  can say it.
- **Range:** it was trained on people roughly 1–4 m away, not for a 30 m hallway. Long-range
  following stays a laptop (YOLO) feature unless phase 5 is done.
- **Webcam preview:** `--brain frontnet` on the webcam matches the AI-deck's angular scale (the
  webcam image is shrunk inside the 160 px canvas), but not its image look, so treat it as a
  preview.
- **Recorded AI-deck clips:** add `--camera aideck` when running tools on them, so the 87° field of
  view is used.

## Phase 5 (optional): your own onboard network

Replace PULP-Frontnet with a network trained for your task, for example a small person detector
for the hallway. Keep the same output, a pose `(x, y, z, phi)`, so phases 2–4 stay unchanged:
- **Converting a detection to a pose:** the box-to-pose maths is in `humanfollow/follow.py`
  `measure()` and `humanfollow/gnc.py`. It is a few lines of C on the GAP8.
- **Budget:** PULP-Frontnet's 14 M MAC and about 300 kB of int8 weights fit the GAP8. A YOLO-style
  detector needs about 200 M MAC at 160×160, and its 2.6 MB of weights would stream from the 8 MB
  external RAM. Expect a much lower frame rate; measure before committing to it.
- **Fine-tuned PULP-Frontnet:** the easiest phase 5. `tools/train_frontnet.py` saves weights in
  the released checkpoint format (under `"model"`), so pulp-frontnet's own quantisation and DORY
  export can take them. With the presence output, the GAP8 app must also read the 5th value and
  send no pose when it is below 0.
- **Tools:** GreenWaves' GAP SDK (NNTool, ONNX/TFLite import, int8 quantisation) or DORY, which
  generated NanoCockpit's network code. Both run in the `bitcraze/aideck` Docker image. NanoCockpit
  can run a network on the GVSOC simulator and check every layer against Python
  (`NETWORK_TEST_INPUT`, `make all run platform=gvsoc`).
