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


def encode_nanocockpit_frame(frame, full: bool = False, frame_id: int = 0) -> bytes:
    """One image as the NanoCockpit streamer sends it: metadata + pixels split into a
    BUFFER_BEGIN packet and BUFFER_DATA packets."""
    gray = cv2.cvtColor(simulate_aideck(frame, "nanocockpit-full" if full else "nanocockpit"),
                        cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    metadata = bytearray(NANOCOCKPIT_METADATA_SIZE)
    struct.pack_into("<BHHBBB", metadata, 0, 10, w, h, 1, 0, frame_id & 0xFF)
    buffer = bytes(metadata) + gray.tobytes()
    begin = struct.pack("<BBII2x", 0x10, 0x01, len(buffer), binascii.crc32(buffer))
    out = [nanocockpit_packet(begin + buffer[:NANOCOCKPIT_CHUNK])]
    for i in range(NANOCOCKPIT_CHUNK, len(buffer), NANOCOCKPIT_CHUNK):
        out.append(nanocockpit_packet(b"\x11\x00\x00\x00" + buffer[i:i + NANOCOCKPIT_CHUNK]))
    return b"".join(out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--source", default="0", help="webcam index or video file")
    p.add_argument("--protocol", choices=["classic", "nanocockpit"], default="classic")
    p.add_argument("--port", type=int, default=5000)
    p.add_argument("--fps", type=float, default=15.0)
    p.add_argument("--jpeg", action="store_true", help="classic: send JPEG instead of raw pixels")
    p.add_argument("--full", action="store_true", help="nanocockpit: 320x320 instead of 160x160")
    args = p.parse_args()

    cap = cv2.VideoCapture(int(args.source) if args.source.isdigit() else args.source)
    if not cap.isOpened():
        sys.exit(f"Could not open {args.source}")
    server = socket.create_server(("127.0.0.1", args.port))
    print(f"Fake AI-deck ({args.protocol}) streaming {args.source} on 127.0.0.1:{args.port}")
    frame_id = 0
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
                    conn.sendall(encode_nanocockpit_frame(frame, args.full, frame_id))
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
