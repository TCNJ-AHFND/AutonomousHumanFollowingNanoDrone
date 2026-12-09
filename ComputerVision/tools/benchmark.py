"""How fast does detection run on this computer, and is the GPU actually being used?

  python tools/benchmark.py              # GPU if PyTorch has CUDA, else CPU
  python tools/benchmark.py --device cpu

Prints frames per second for the detector, and on an NVIDIA GPU the clock it ran at. A laptop
GPU stuck near its lowest clock (a few hundred MHz) is held back by a power-saving mode: set
Windows' power mode to "Best performance" while plugged in (see README > Speed).
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from humanfollow import YoloPersonDetector  # noqa: E402


def gpu_clock() -> str | None:
    try:
        out = subprocess.run(["nvidia-smi", "-q", "-d", "CLOCK"], capture_output=True, text=True,
                             timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    # SM clock in the "Clocks" section (current) and the "Max Clocks" section.
    section, sm = None, {}
    for line in out.splitlines():
        text = line.strip()
        if text and ":" not in text:
            section = text
        elif text.startswith("SM") and ":" in text and section in ("Clocks", "Max Clocks"):
            sm.setdefault(section, text.split(":", 1)[1].strip())
    return f"{sm['Clocks']} of {sm['Max Clocks']} max" if len(sm) == 2 else None


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--device", default=None)
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--seconds", type=float, default=10.0)
    args = p.parse_args()

    try:
        import ultralytics
        img = cv2.imread(str(Path(ultralytics.__file__).parent / "assets" / "bus.jpg"))
        img = cv2.resize(img, (640, 480))
    except Exception:  # noqa: BLE001
        img = np.random.default_rng(0).integers(0, 255, (480, 640, 3), dtype=np.uint8)
    det = YoloPersonDetector(device=args.device, imgsz=args.imgsz)
    print(f"Device: {det.device_name}" + (" (half precision)" if det.half else ""))
    print("Warming up (the first GPU run compiles kernels and can take ~10 s)...")
    for _ in range(15):
        det.detect(img)

    clock = {}
    if det.half:
        threading.Thread(target=lambda: (time.sleep(args.seconds / 2), clock.update(c=gpu_clock())),
                         daemon=True).start()
    t, n = time.perf_counter(), 0
    while time.perf_counter() - t < args.seconds:
        det.detect(img)
        n += 1
    dt = (time.perf_counter() - t) / n
    print(f"Detection: {1 / dt:.1f} frames/s ({dt * 1000:.0f} ms per frame, imgsz {args.imgsz})")
    if clock.get("c"):
        print(f"GPU clock under load: {clock['c']}")
        mhz = int(clock["c"].split()[0])
        if mhz < 800:
            print("The GPU is running at a power-saving clock. Plug in the charger and set "
                  "Settings > System > Power & battery > Power mode to 'Best performance'.")


if __name__ == "__main__":
    main()
