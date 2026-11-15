"""Pretends to be an AI-deck, so the AI-deck path can be tested without the drone.

Streams your webcam (or a video) as AI-deck-quality grayscale over the same TCP protocol as
either firmware:
  classic      Bitcraze wifi-img-streamer example, 324x244 (raw or --jpeg)
  nanocockpit  NanoCockpit streamer, 160x160 (or --full for 320x320)

  python tools/fake_aideck.py                           # terminal 1
  python detect_human.py --source aideck --aideck-ip 127.0.0.1    # terminal 2
"""
from __future__ import annotations

import argparse
import binascii
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from humanfollow.sources import (CPX_IMG_MAGIC, NANOCOCKPIT_STREAMER_FUNCTION,  # noqa: E402
                                 simulate_aideck)

CLASSIC_CHUNK = 1000       # bytes of image data per CPX packet, similar to the real ESP32 link
NANOCOCKPIT_CHUNK = 4000   # NanoCockpit packets are up to ~4 kB
NANOCOCKPIT_METADATA_SIZE = 148   # sizeof(StreamerMetadata) v10 in NanoCockpit's client
# CPX routing byte: destination WIFI_HOST (3), source GAP (4), last-packet flag
CPX_ROUTE_GAP_TO_HOST = 3 | (4 << 3) | (1 << 6)
CPX_FUNCTION_APP = 0x05


def cpx_packet(payload: bytes, function: int = CPX_FUNCTION_APP) -> bytes:
    """Classic framing: the length field counts the 2-byte CPX header too."""
    return struct.pack("<HBB", len(payload) + 2, CPX_ROUTE_GAP_TO_HOST, function) + payload


def nanocockpit_packet(payload: bytes) -> bytes:
    """NanoCockpit framing: the length field counts only the payload."""
    return struct.pack("<HBB", len(payload), CPX_ROUTE_GAP_TO_HOST,
                       NANOCOCKPIT_STREAMER_FUNCTION) + payload


def encode_frame(frame, jpeg: bool = False) -> bytes:
    """One image as the classic wifi-img-streamer sends it: header packet + data packets."""
    gray = cv2.cvtColor(simulate_aideck(frame, "classic"), cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    if jpeg:
        data = cv2.imencode(".jpg", gray, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
    else:
        data = gray.tobytes()
    header = struct.pack("<BHHBBI", CPX_IMG_MAGIC, w, h, 1, 1 if jpeg else 0, len(data))
    return cpx_packet(header) + b"".join(cpx_packet(data[i:i + CLASSIC_CHUNK])
                                         for i in range(0, len(data), CLASSIC_CHUNK))


def encode_nanocockpit_frame(frame, full: bool = False, frame_id: int = 0,
                             stm32_timestamp: int = 0, inference=None) -> bytes:
    """One image as the NanoCockpit streamer sends it: metadata + pixels split into a
    BUFFER_BEGIN packet and BUFFER_DATA packets. `stm32_timestamp` fills the Crazyflie state's
    timestamp; `inference` = (x, y, z, phi) fills the GAP8's onboard inference."""
    gray = cv2.cvtColor(simulate_aideck(frame, "nanocockpit-full" if full else "nanocockpit"),
                        cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    metadata = bytearray(NANOCOCKPIT_METADATA_SIZE)
    struct.pack_into("<BHHBBBII", metadata, 0, 10, w, h, 1, 0, frame_id & 0xFF,
                     (frame_id * 33000) & 0xFFFFFFFF, 0)
    struct.pack_into("<I", metadata, 16, stm32_timestamp & 0xFFFFFFFF)
    if inference is not None:
        struct.pack_into("<I4f", metadata, 128, stm32_timestamp & 0xFFFFFFFF, *inference)
    buffer = bytes(metadata) + gray.tobytes()
    begin = struct.pack("<BBII2x", 0x10, 0x01, len(buffer), binascii.crc32(buffer))
    out = [nanocockpit_packet(begin + buffer[:NANOCOCKPIT_CHUNK])]
    for i in range(NANOCOCKPIT_CHUNK, len(buffer), NANOCOCKPIT_CHUNK):
        out.append(nanocockpit_packet(b"\x11\x00\x00\x00" + buffer[i:i + NANOCOCKPIT_CHUNK]))
    return b"".join(out)


def decode_offboard_inference(payload: bytes) -> dict | None:
    """What the GAP8 receives from the laptop: a BUFFER_BEGIN with an INFERENCE buffer."""
    if len(payload) < 12 + 25 or payload[0] != 0x10 or payload[1] != 0xF0:
        return None
    frame_ts, frame_id = struct.unpack_from("<IB", payload, 12)
    ts, x, y, z, phi = struct.unpack_from("<I4f", payload, 17)
    return {"stm32_timestamp": ts, "x": x, "y": y, "z": z, "phi": phi, "reply_frame_id": frame_id}


def print_replies(udp: socket.socket) -> None:
    while True:
        try:
            data = udp.recv(4096)
        except OSError:
            return
        msg = decode_offboard_inference(data[4:])
        if msg:
            print(f"GAP8 got offboard inference: x {msg['x']:+.2f} y {msg['y']:+.2f} z {msg['z']:+.2f} "
                  f"phi {msg['phi']:+.2f} (stm32 t {msg['stm32_timestamp']} ms)"
                  + ("  [timestamp 0: not forwarded to the controller]" if msg["stm32_timestamp"] == 0 else ""),
                  flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--source", default="0", help="webcam index or video file")
    p.add_argument("--protocol", choices=["classic", "nanocockpit"], default="classic")
    p.add_argument("--port", type=int, default=5000)
    p.add_argument("--fps", type=float, default=15.0)
    p.add_argument("--jpeg", action="store_true", help="classic: send JPEG instead of raw pixels")
    p.add_argument("--full", action="store_true", help="nanocockpit: 320x320 instead of 160x160")
    p.add_argument("--inference", type=float, nargs=4, metavar=("X", "Y", "Z", "PHI"),
                   help="nanocockpit: pretend the GAP8 runs PULP-Frontnet and outputs this pose")
    args = p.parse_args()

    cap = cv2.VideoCapture(int(args.source) if args.source.isdigit() else args.source)
    if not cap.isOpened():
        sys.exit(f"Could not open {args.source}")
    server = socket.create_server(("127.0.0.1", args.port))
    print(f"Fake AI-deck ({args.protocol}) streaming {args.source} on 127.0.0.1:{args.port}")
    frame_id = 0
    if args.protocol == "nanocockpit":     # offboard inference replies arrive by UDP (or TCP)
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.bind(("127.0.0.1", args.port))
        threading.Thread(target=print_replies, args=(udp,), daemon=True).start()
    while True:
        conn, addr = server.accept()
        print("client connected", addr)
        try:
            while True:
                ok, frame = cap.read()
                if not ok:  # loop video files
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    ok, frame = cap.read()
                    if not ok:
                        break
                if args.protocol == "nanocockpit":
                    conn.sendall(encode_nanocockpit_frame(frame, args.full, frame_id,
                                                          stm32_timestamp=1000 + frame_id * 33,
                                                          inference=args.inference))
                else:
                    conn.sendall(encode_frame(frame, args.jpeg))
                frame_id += 1
                time.sleep(1 / args.fps)
        except (ConnectionError, OSError):
            print("client disconnected")
        finally:
            conn.close()


if __name__ == "__main__":
    main()
