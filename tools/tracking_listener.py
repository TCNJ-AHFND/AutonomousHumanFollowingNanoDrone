"""Example consumer of the tracking data: receives the UDP messages from detect_human.py or
simulate.py and prints them, with the message rate and, optionally, the 22-byte Crazyflie packet
each one would become.

  python tools/tracking_listener.py                    # terminal 1, listens on 127.0.0.1:9870
  python detect_human.py --udp 127.0.0.1:9870          # terminal 2 (or simulate.py --udp ...)
  python tools/tracking_listener.py --crtp             # also show the packed app-channel packet
"""
from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from humanfollow.gnc import from_message, pack_gnc  # noqa: E402
from humanfollow.telemetry import SCHEMA_VERSION, pack_crtp, unpack_crtp  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--listen", default="127.0.0.1:9870", help="HOST:PORT to listen on")
    p.add_argument("--crtp", action="store_true", help="show the Crazyflie app-channel packet too")
    p.add_argument("--gnc", action="store_true",
                   help="show the GNC target error (body frame, + = left) and its 28-byte packet")
    args = p.parse_args()
    host, _, port = args.listen.rpartition(":")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host or "0.0.0.0", int(port)))
    print(f"Listening for tracking messages on {args.listen} (Ctrl-C to stop)")
    count, t0, seq = 0, time.monotonic(), 0
    try:
        while True:
            data, _ = sock.recvfrom(65535)
            msg = json.loads(data)
            if msg.get("schema_version") != SCHEMA_VERSION:
                print(f"warning: schema version {msg.get('schema_version')}, expected {SCHEMA_VERSION}")
            count += 1
            rate = count / max(time.monotonic() - t0, 1e-6)
            if msg["target_id"] is None:
                line = f"{msg['state']:9s} no target"
            else:
                dist = "--" if msg["distance_m"] is None else (
                    f"{'<' if msg['distance_is_upper_bound'] else ''}{msg['distance_m']:.2f} m")
                line = (f"{msg['state']:9s} #{msg['target_id']} {msg['zone']:6s} x {msg['x_offset']:+.2f} "
                        f"dist {dist:8s} conf {msg['confidence']:.2f} "
                        f"{'reliable' if msg['reliable'] else 'NOT reliable: ' + ','.join(msg['unreliable_reasons'])}")
            print(f"[{rate:4.1f} msg/s] frame {msg['frame_id']:5d} t {msg['t_capture_s']:8.2f}  {line}"
                  + (f"  events {msg['events']}" if msg["events"] else ""))
            if args.gnc and msg.get("gnc_valid"):
                err = from_message(msg)
                sig = "" if err.sigma_x_m is None else f" +-({err.sigma_x_m:.2f}, {err.sigma_y_m:.2f})"
                print(f"    GNC target x {err.x_m:+.2f} y {err.y_m:+.2f} m{sig}  "
                      f"v ({err.vx_mps:+.2f}, {err.vy_mps:+.2f}) m/s  range err {err.range_error_m:+.2f} m  "
                      f"yaw err {err.yaw_error_rad:+.3f} rad  age {err.age_s} s")
                packet = pack_gnc(err, seq, msg["target_id"])
                print(f"    gnc packet {len(packet)} B: {packet.hex()}")
            if args.crtp:
                packet = pack_crtp(msg, seq)
                seq += 1
                print(f"    crtp {len(packet)} B: {packet.hex()}  -> {unpack_crtp(packet)}")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
