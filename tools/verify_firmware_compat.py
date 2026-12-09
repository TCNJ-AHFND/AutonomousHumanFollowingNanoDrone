"""Checks that this code is compatible with the AI-deck firmware, without flashing a drone.

  python tools/verify_firmware_compat.py            # protocol + release checks (needs internet)
  python tools/verify_firmware_compat.py --build    # also build the NanoCockpit streamer firmware
                                                    # in Docker (WSL), without flashing it

What it checks:
 1. Our AI-deck receiver decodes both streamer protocols correctly (emulated streams: classic raw
    and JPEG, NanoCockpit 160x160 and 320x320; NanoCockpit over UDP is in the unit tests).
 2. The emulated streams are what the *official* clients expect: Bitcraze's opencv-viewer.py
    (classic) and NanoCockpit's aideck_cpx_streamer client, downloaded from the
    aideck-gap8-examples release the firmware images come from, decode them to the same pixels.
    Together, 1 and 2 show our receiver reads what the real firmware sends, as far as the
    official clients define it.
 3. The release packages we depend on exist, and whether newer releases came out since this was
    verified (then re-run this script and the tests).
 4. The Crazyflie tracking packet (firmware/tracking_packet.h) matches the Python encoder.
 5. With --build: the NanoCockpit streamer (default and 320x320) compiles with Bitcraze's
    Docker toolchain, i.e. a test version of the GAP8 firmware is built but not flashed.

Writes results/firmware_compat.md.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import re
import runpy
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
from fake_aideck import encode_frame, encode_nanocockpit_frame  # noqa: E402
from humanfollow.sources import AIDeckSource, NANOCOCKPIT_METADATA_VERSION, simulate_aideck  # noqa: E402
from humanfollow.telemetry import CRTP_FORMAT, CRTP_SIZE  # noqa: E402

GAP8_EXAMPLES_TAG = "2026.10.2"   # release of aideck-gap8-examples these checks were written for
CRAZYFLIE_RELEASE = "2026.10"
ESP_FW_V2_RELEASE = "2026.10"
RAW = f"https://raw.githubusercontent.com/bitcraze/aideck-gap8-examples/{GAP8_EXAMPLES_TAG}/"
NC_PKG = "nanocockpit/client/aideck_cpx_streamer/aideck_cpx_streamer/"
NC_FILES = ["__init__.py", "cpx/__init__.py", "cpx/cpx.py", "cpx/streamer.py",
            "cpx/transport/__init__.py", "cpx/transport/tcp.py", "cpx/transport/udp.py",
            "cpx/transport/multi.py"]
CLASSIC_VIEWER = "examples/other/wifi-img-streamer/opencv-viewer.py"


def test_frame(seed=7):
    return np.random.default_rng(seed).integers(0, 255, (480, 640, 3), dtype=np.uint8)


def expected_gray(frame, mode):
    return simulate_aideck(frame, mode)[:, :, 0]


class StreamServer:
    """Streams one encoded frame over and over to the first client until stopped."""

    def __init__(self, payload: bytes):
        self.server = socket.create_server(("127.0.0.1", 0))
        self.port = self.server.getsockname()[1]
        self.payload = payload
        self.stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        self.server.settimeout(10)
        try:
            conn, _ = self.server.accept()
        except OSError:
            return
        with conn:
            while not self.stop.is_set():
                try:
                    conn.sendall(self.payload)
                except OSError:
                    break
                time.sleep(0.02)
        self.server.close()

    def close(self):
        self.stop.set()


# -- 1. our receiver --------------------------------------------------------------------------

def check_receiver():
    frame = test_frame()
    results = []
    cases = [("classic raw 324x244", encode_frame(frame), "classic", True),
             ("classic JPEG 324x244", encode_frame(frame, jpeg=True), "classic", False),
             ("NanoCockpit 160x160", encode_nanocockpit_frame(frame), "nanocockpit", True),
             ("NanoCockpit 320x320", encode_nanocockpit_frame(frame, full=True), "nanocockpit-full", True)]
    for name, payload, mode, exact in cases:
        srv = StreamServer(payload)
        try:
            with AIDeckSource("127.0.0.1", srv.port, timeout=5) as src:
                with contextlib.redirect_stdout(io.StringIO()):
                    got = src.read()[:, :, 0]
            exp = expected_gray(frame, mode)
            ok = got.shape == exp.shape and (np.array_equal(got, exp) if exact else
                                             np.abs(got.astype(int) - exp).mean() < 12)
            results.append((name, ok, f"{got.shape[1]}x{got.shape[0]}, protocol '{src.protocol}'"
                            + ("" if exact else ", JPEG within tolerance")))
        except Exception as e:  # noqa: BLE001
            results.append((name, False, repr(e)))
        finally:
            srv.close()
    return results


# -- 2. official clients ----------------------------------------------------------------------

def download_reference(dest: Path) -> None:
    for rel in [CLASSIC_VIEWER] + [NC_PKG + f for f in NC_FILES]:
        target = dest / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(RAW + rel, timeout=20) as r:
            target.write_bytes(r.read())


def check_classic_reference(ref: Path):
    """Runs Bitcraze's opencv-viewer.py against the emulated classic stream and captures the
    images it would show."""
    import cv2
    frame = test_frame(11)
    exp = expected_gray(frame, "classic")
    srv = StreamServer(encode_frame(frame))
    shown = []

    class Done(Exception):
        pass

    def imshow(name, img):
        if name == "Raw":
            shown.append(np.array(img))
            if len(shown) >= 3:
                raise Done

    old = (cv2.imshow, cv2.waitKey, sys.argv)
    cv2.imshow, cv2.waitKey = imshow, lambda *a: -1
    sys.argv = ["opencv-viewer.py", "-n", "127.0.0.1", "-p", str(srv.port)]
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            runpy.run_path(str(ref / CLASSIC_VIEWER), run_name="__main__")
    except Done:
        pass
    except Exception as e:  # noqa: BLE001
        return [("Bitcraze opencv-viewer.py (classic)", False, repr(e))]
    finally:
        cv2.imshow, cv2.waitKey, sys.argv = old
        srv.close()
    ok = len(shown) == 3 and all(np.array_equal(s, exp) for s in shown)
    return [("Bitcraze opencv-viewer.py (classic)", ok,
             f"decoded {len(shown)} frames, {'identical' if ok else 'DIFFERENT'} pixels")]


def check_nanocockpit_reference(ref: Path):
    """Runs NanoCockpit's own StreamerClient against the emulated NanoCockpit streams."""
    results = []
    pkg_root = ref / NC_PKG.rsplit("aideck_cpx_streamer/", 1)[0]
    sys.path.insert(0, str(pkg_root))
    if not hasattr(socket, "SOL_TCP"):
        socket.SOL_TCP = socket.IPPROTO_TCP     # Linux name used by the client; same value on Windows
    try:
        from aideck_cpx_streamer.cpx import StreamerClient, StreamerMetadata
    except Exception as e:  # noqa: BLE001
        return [("NanoCockpit aideck_cpx_streamer", False, f"import failed: {e!r}")]
    results.append(("NanoCockpit metadata version", StreamerMetadata.METADATA_VERSION == NANOCOCKPIT_METADATA_VERSION,
                    f"client {StreamerMetadata.METADATA_VERSION}, ours {NANOCOCKPIT_METADATA_VERSION}"))
    results += check_offboard_and_metadata()
    for full, mode in [(False, "nanocockpit"), (True, "nanocockpit-full")]:
        frame = test_frame(13)
        exp = expected_gray(frame, mode)
        srv = StreamServer(encode_nanocockpit_frame(frame, full))
        client = None
        name = f"NanoCockpit StreamerClient ({exp.shape[1]}x{exp.shape[0]})"
        try:
            client = StreamerClient(host="127.0.0.1", port=srv.port, udp_send=False,
                                    log_fn=lambda *a, **k: None)
            frames, start = [], time.monotonic()
            for item in client.receive():
                if item is not None:
                    frames.append(item[0])
                if len(frames) >= 3 or time.monotonic() - start > 15:
                    break
            ok = len(frames) == 3 and all(np.array_equal(f, exp) for f in frames)
            results.append((name, ok, f"decoded {len(frames)} frames, "
                            f"{'identical' if ok else 'DIFFERENT'} pixels"))
        except Exception as e:  # noqa: BLE001
            results.append((name, False, repr(e)))
        finally:
            if client is not None:
                client.shutdown()
            srv.close()
    return results


def check_offboard_and_metadata():
    """Our GAP8 transition code against NanoCockpit's own client classes (already imported):
    the offboard-inference reply we send must be the same bytes their StreamerClient sends, and
    our parser must read their StreamerMetadata (Crazyflie state + onboard inference)."""
    import binascii
    import ctypes
    from aideck_cpx_streamer.cpx.cpx import CPXFunction, CPXHeader, CPXTarget
    from aideck_cpx_streamer.cpx.streamer import (OffboardBuffer, StreamerBegin, StreamerCommand,
                                                  StreamerHeader, StreamerMetadata, StreamerType)
    from aideck_cpx_streamer.cpx.transport.tcp import TCPHeader
    from humanfollow.sources import _parse_metadata, offboard_inference_packet
    results = []

    # Offboard inference, as StreamerClient.send_reply -> send_buffer -> TCP transport builds it.
    reply = OffboardBuffer()
    reply.stats.reply_frame_timestamp, reply.stats.reply_frame_id = 123456, 42
    reply.inference_stamped.stm32_timestamp = 98765
    reply.inference_stamped.x, reply.inference_stamped.y = 2.5, -0.75
    reply.inference_stamped.z, reply.inference_stamped.phi = 0.25, 0.5
    buf = bytes(reply)
    payload = (bytes(StreamerHeader(command=StreamerCommand.BUFFER_BEGIN))
               + bytes(StreamerBegin(type=StreamerType.INFERENCE, size=len(buf), checksum=binascii.crc32(buf)))
               + buf)
    theirs = bytes(TCPHeader(length=len(payload),
                             cpx=CPXHeader(destination=CPXTarget.GAP, function=CPXFunction.STREAMER))) + payload
    ours = offboard_inference_packet(2.5, -0.75, 0.25, 0.5, 98765, 123456, 42)
    results.append(("offboard inference reply vs StreamerClient.send_reply", ours == theirs,
                    f"{len(ours)} bytes, {'identical' if ours == theirs else 'DIFFERENT'}"))

    # Metadata with state + onboard inference, built with their StreamerMetadata struct.
    m = StreamerMetadata()
    m.metadata_version, m.frame_width, m.frame_height, m.frame_bpp, m.frame_id = 10, 160, 160, 1, 7
    m.frame_timestamp, m.state.timestamp = 5555, 4321
    m.state.x, m.state.y, m.state.z, m.state.vx = 1234, -567, 890, 250
    m.inference.stm32_timestamp, m.inference.x, m.inference.y = 4321, 1.75, 0.5
    m.inference.z, m.inference.phi = -0.125, 0.25
    meta = _parse_metadata(bytes(m))
    ok = (ctypes.sizeof(StreamerMetadata) == 148 and meta is not None and meta["frame_id"] == 7
          and meta["state"]["timestamp"] == 4321 and abs(meta["state"]["x"] - 1.234) < 1e-9
          and abs(meta["state"]["y"] + 0.567) < 1e-9 and abs(meta["state"]["vx"] - 0.25) < 1e-9
          and meta["inference"] == {"stm32_timestamp": 4321, "x": 1.75, "y": 0.5, "z": -0.125, "phi": 0.25})
    results.append(("StreamerMetadata v10 (state + onboard inference) parsing", ok,
                    f"{ctypes.sizeof(StreamerMetadata)} bytes, state/inference fields "
                    f"{'match' if ok else 'DO NOT match'}"))
    return results


# -- 3. releases -------------------------------------------------------------------------------

def _get_json(url):
    req = urllib.request.Request(url, headers={"Accept": "application/vnd.github+json"})
    with urllib.request.urlopen(req, timeout=20) as r:
        return json.load(r)


def check_releases():
    results = []
    for repo, verified, assets in [
            ("bitcraze/aideck-gap8-examples", GAP8_EXAMPLES_TAG,
             ["aideck_gap8_nanocockpit_streamer.bin", "aideck_gap8_wifi_img_streamer_with_ap.bin"]),
            ("bitcraze/aideck-esp-firmware-v2", ESP_FW_V2_RELEASE, ["aideck_esp_nanocockpit.bin"]),
            ("bitcraze/crazyflie-release", CRAZYFLIE_RELEASE, [])]:
        try:
            latest = _get_json(f"https://api.github.com/repos/{repo}/releases/latest")
            tag = latest["tag_name"]
            names = {a["name"] for a in latest.get("assets", [])}
            missing = [a for a in assets if a not in names]
            newer = tag != verified
            results.append((f"{repo} release", not missing,
                            f"latest {tag} (verified with {verified})"
                            + ("; NEWER than verified - re-run the tests" if newer else "")
                            + (f"; missing assets {missing}" if missing else "")))
        except Exception as e:  # noqa: BLE001
            results.append((f"{repo} release", False, f"could not check: {e!r}"))
    # The Crazyflie release package installs the NanoCockpit ESP32 firmware.
    try:
        import zipfile
        url = (f"https://github.com/bitcraze/crazyflie-release/releases/download/{CRAZYFLIE_RELEASE}/"
               f"firmware-cf2-{CRAZYFLIE_RELEASE}.zip")
        with urllib.request.urlopen(url, timeout=30) as r:
            z = zipfile.ZipFile(io.BytesIO(r.read()))
        manifest = json.loads(z.read("manifest.json"))
        esp = [n for n, f in manifest["files"].items() if f.get("target") == "bcAI:esp"]
        results.append((f"crazyflie-release {CRAZYFLIE_RELEASE} AI-deck ESP32 firmware", bool(esp),
                        f"installs {esp[0]} (NanoCockpit, needs a NanoCockpit GAP8 app)" if esp
                        else "no AI-deck ESP32 firmware in the package"))
    except Exception as e:  # noqa: BLE001
        results.append(("crazyflie-release manifest", False, f"could not check: {e!r}"))
    return results


# -- 4. packet ---------------------------------------------------------------------------------

def struct_format(header: str, name: str) -> str:
    """The Python struct format of a packed C struct in the header."""
    bodies = re.findall(r"typedef struct[^{]*\{(.*?)\}\s*(\w+);", header, re.S)
    body = next(b for b, n in bodies if n == name)
    ctypes_ = re.findall(r"^\s*(u?int(?:8|16|32))_t\s+\w+;", body, re.M)
    codes = {"uint8": "B", "int8": "b", "uint16": "H", "int16": "h", "uint32": "I", "int32": "i"}
    return "<" + "".join(codes[t] for t in ctypes_)


def check_packet():
    from humanfollow.gnc import GNC_FORMAT, GNC_SIZE
    header = (ROOT / "firmware" / "tracking_packet.h").read_text()
    out = []
    for name, fmt, size in [("tracking_packet_t", CRTP_FORMAT, CRTP_SIZE),
                            ("gnc_target_packet_t", GNC_FORMAT, GNC_SIZE)]:
        from_header = struct_format(header, name)
        ok = from_header == fmt and struct.calcsize(from_header) == size <= 30
        out.append((f"{name} vs Python", ok,
                    f"header {from_header} ({struct.calcsize(from_header)} B), python {fmt} ({size} B)"))
    return out


# -- 5. firmware build ------------------------------------------------------------------------

def check_build():
    wsl_root = "/mnt/" + str(ROOT).replace(":", "").replace("\\", "/").lower() if sys.platform == "win32" else str(ROOT)
    results = []
    for extra, name in [([], "NanoCockpit streamer build (default 160x160)"),
                        (["--full"], "NanoCockpit streamer build (320x320)")]:
        cmd = ["bash", "tools/flash_nanocockpit.sh", "--build-only"] + extra
        if sys.platform == "win32":
            cmd = ["wsl.exe", "-d", "Ubuntu", "--cd", wsl_root, "--"] + cmd
        try:
            p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=3600)
            tail = (p.stdout + p.stderr).strip().splitlines()[-3:]
            results.append((name, p.returncode == 0, " / ".join(tail)))
        except Exception as e:  # noqa: BLE001
            results.append((name, False, repr(e)))
    return results


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--build", action="store_true", help="also build the GAP8 firmware in Docker (slow)")
    p.add_argument("--offline", action="store_true", help="skip the checks that need the internet")
    p.add_argument("--out", default="results/firmware_compat.md")
    args = p.parse_args()

    sections = [("Our AI-deck receiver on emulated streams", check_receiver())]
    if not args.offline:
        with tempfile.TemporaryDirectory() as tmp:
            ref = Path(tmp)
            try:
                download_reference(ref)
                sections.append((f"Official clients from aideck-gap8-examples {GAP8_EXAMPLES_TAG}",
                                 check_classic_reference(ref) + check_nanocockpit_reference(ref)))
            except Exception as e:  # noqa: BLE001
                sections.append(("Official clients", [("download", False, repr(e))]))
            sections.append(("Release packages", check_releases()))
    sections.append(("Crazyflie tracking packet", check_packet()))
    if args.build:
        sections.append(("GAP8 firmware build (not flashed)", check_build()))

    lines = ["# AI-deck firmware compatibility", "",
             f"Run {time.strftime('%Y-%m-%d %H:%M')} with `python tools/verify_firmware_compat.py"
             f"{' --build' if args.build else ''}`.", ""]
    all_ok = True
    for title, results in sections:
        lines += [f"## {title}", "", "| check | result | details |", "|---|---|---|"]
        for name, ok, detail in results:
            all_ok &= ok
            lines.append(f"| {name} | {'PASS' if ok else 'FAIL'} | {detail} |")
            print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}")
        lines.append("")
    if not args.build:
        lines.append("Firmware build not run (add `--build`; needs Docker in WSL/Linux).")
    out = ROOT / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"\n{'All checks passed' if all_ok else 'Some checks FAILED'} - wrote {out}")
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
