"""python -m unittest discover tests"""
import json
import math
import re
import socket
import struct
import sys
import threading
import time
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from fake_aideck import (cpx_packet, encode_frame, encode_nanocockpit_frame,  # noqa: E402
                         nanocockpit_packet)
from humanfollow.detector import Detection, merge_boxes, tile_grid  # noqa: E402
from humanfollow.filters import FilterConfig, filter_detections  # noqa: E402
from humanfollow.follow import (FollowConfig, Zone, ZoneClassifier, compute_follow,  # noqa: E402
                                 focal_px)
from humanfollow.pipeline import FrameResult, ReliabilityConfig, assess_reliability  # noqa: E402
from humanfollow.telemetry import (CRTP_FORMAT, CRTP_SIZE, CSV_COLUMNS, make_message,  # noqa: E402
                                   pack_crtp, to_csv_row, unpack_crtp)
from humanfollow.tracker import TrackState  # noqa: E402
from humanfollow.smoothing import (CommandSmoother, KalmanCV, OneEuroFilter,  # noqa: E402
                                   SmoothingConfig, TargetFilter)
from humanfollow.sources import AIDeckSource, FrameSource, LatestFrame, simulate_aideck  # noqa: E402
from humanfollow.tracker import PersonTracker, Track  # noqa: E402


def iou_boxes(a, b):
    iw = min(a[2], b[2]) - max(a[0], b[0])
    ih = min(a[3], b[3]) - max(a[1], b[1])
    inter = max(iw, 0) * max(ih, 0)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def det(x1, y1, x2, y2, score=0.9):
    return Detection(np.array([x1, y1, x2, y2], dtype=np.float32), score)


def serve_once(payload: bytes) -> int:
    server = socket.create_server(("127.0.0.1", 0))
    port = server.getsockname()[1]

    def run():
        conn, _ = server.accept()
        conn.sendall(payload)
        time.sleep(0.5)
        conn.close()
        server.close()
    threading.Thread(target=run, daemon=True).start()
    return port


class AIDeckProtocolTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(0)
        self.frame = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)
        self.expected = simulate_aideck(self.frame)

    def test_raw_frame_roundtrip_with_garbage_before_it(self):
        junk = cpx_packet(b"\x01not an image header")
        port = serve_once(junk + encode_frame(self.frame, jpeg=False))
        with AIDeckSource("127.0.0.1", port) as src:
            got = src.read()
        self.assertEqual(got.shape, (244, 324, 3))
        np.testing.assert_array_equal(got, self.expected)

    def test_jpeg_frame(self):
        port = serve_once(encode_frame(self.frame, jpeg=True) * 2)
        with AIDeckSource("127.0.0.1", port) as src:
            a, b = src.read(), src.read()
        self.assertEqual(a.shape, (244, 324, 3))
        self.assertEqual(b.shape, (244, 324, 3))

    def test_unreachable_deck_gives_clear_error(self):
        with self.assertRaises(ConnectionError):
            AIDeckSource("127.0.0.1", 1, timeout=0.5)

    def test_classic_protocol_detected(self):
        port = serve_once(encode_frame(self.frame))
        with AIDeckSource("127.0.0.1", port) as src:
            src.read()
            self.assertEqual(src.protocol, "classic")


class NanoCockpitProtocolTest(unittest.TestCase):
    def setUp(self):
        self.frame = np.random.default_rng(4).integers(0, 255, (480, 640, 3), dtype=np.uint8)

    def test_half_and_full_resolution(self):
        for full, size in [(False, 160), (True, 320)]:
            with self.subTest(full=full):
                port = serve_once(encode_nanocockpit_frame(self.frame, full) * 2)
                with AIDeckSource("127.0.0.1", port) as src:
                    a, b = src.read(), src.read()
                    self.assertEqual(src.protocol, "nanocockpit")
                expected = simulate_aideck(self.frame, "nanocockpit-full" if full else "nanocockpit")
                np.testing.assert_array_equal(a, expected)
                np.testing.assert_array_equal(b, expected)

    def test_skips_corrupted_and_non_image_buffers(self):
        good = encode_nanocockpit_frame(self.frame)
        corrupted = bytearray(good)
        corrupted[500] ^= 0xFF                                   # flips a pixel -> CRC mismatch
        inference = struct.pack("<BBII2x", 0x10, 0xF0, 20, 0) + bytes(20)
        port = serve_once(nanocockpit_packet(inference) + bytes(corrupted) + good)
        with AIDeckSource("127.0.0.1", port) as src:
            got = src.read()
        np.testing.assert_array_equal(got, simulate_aideck(self.frame, "nanocockpit"))

    def test_udp_stream(self):
        """With 'Use UDP for transmission', NanoCockpit sends datagrams to the TCP local port."""
        tcp = socket.create_server(("127.0.0.1", 0))
        port = tcp.getsockname()[1]
        payload = encode_nanocockpit_frame(self.frame)

        def run():
            conn, client_addr = tcp.accept()
            udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            udp.bind(("127.0.0.1", port))
            time.sleep(0.2)
            i, seq = 0, 0
            while i < len(payload):              # re-frame each TCP packet as a UDP datagram
                length = struct.unpack_from("<H", payload, i)[0]
                udp.sendto(struct.pack("<H", seq) + payload[i + 2:i + 4 + length], client_addr)
                i, seq = i + 4 + length, seq + 1
            time.sleep(0.5)
            udp.close()
            conn.close()
            tcp.close()
        threading.Thread(target=run, daemon=True).start()
        with AIDeckSource("127.0.0.1", port) as src:
            got = src.read()
            self.assertEqual(src.protocol, "nanocockpit")
        np.testing.assert_array_equal(got, simulate_aideck(self.frame, "nanocockpit"))


class LatestFrameTest(unittest.TestCase):
    def test_skips_stale_frames_and_ends(self):
        class Counter(FrameSource):
            i = 0

            def read(self):
                self.i += 1
                time.sleep(0.005)
                return None if self.i > 40 else np.full((2, 2), self.i, np.uint8)

        src = LatestFrame(Counter())
        first = src.read()
        time.sleep(0.1)               # "slow detection"
        second = src.read()
        self.assertGreater(int(second[0, 0]) - int(first[0, 0]), 1)  # frames in between dropped
        while src.read() is not None:
            pass
        src.close()


class FilterTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(1)
        self.frame = np.full((480, 640, 3), 128, np.uint8)
        self.frame += rng.integers(0, 3, self.frame.shape, dtype=np.uint8)   # plain wall + noise
        self.frame[100:400, 300:400] = rng.integers(0, 255, (300, 100, 3), dtype=np.uint8)

    def test_wall_vs_textured(self):
        wall, person = det(20, 100, 120, 400), det(300, 100, 400, 400)
        filter_detections([wall, person], self.frame, FilterConfig())
        self.assertFalse(wall.accepted)
        self.assertEqual(wall.reason, "flat surface")
        self.assertTrue(person.accepted)

    def test_shape_only_judged_when_fully_visible(self):
        wide = det(200, 200, 450, 300)          # 2.5:1, fully visible -> not a standing person
        torso = det(200, 200, 450, 480)         # clipped by bottom edge -> allowed
        self.frame[:] = np.random.default_rng(2).integers(0, 255, self.frame.shape, dtype=np.uint8)
        filter_detections([wide, torso], self.frame, FilterConfig())
        self.assertFalse(wide.accepted)
        self.assertTrue(torso.accepted)

    def test_low_confidence(self):
        d = det(300, 100, 400, 400, score=0.2)
        filter_detections([d], self.frame, FilterConfig())
        self.assertFalse(d.accepted)


class TrackerTest(unittest.TestCase):
    def test_needs_confirmation_and_drops_one_off(self):
        tr = PersonTracker(confirm_hits=3)
        self.assertIsNone(tr.update([det(10, 10, 50, 130)]))   # one-off false positive
        self.assertIsNone(tr.update([]))
        self.assertIsNone(tr.update([]))
        self.assertEqual(tr.tracks, [])
        for i in range(2):
            self.assertIsNone(tr.update([det(100 + i, 10, 140 + i, 130)]))
        self.assertIsNotNone(tr.update([det(102, 10, 142, 130)]))

    def test_target_stays_locked_when_bigger_person_appears(self):
        tr = PersonTracker(confirm_hits=2, follow_closest=False)
        for _ in range(3):
            tgt = tr.update([det(100, 100, 140, 200)])
        for i in range(20):
            tgt2 = tr.update([det(102 + i, 100, 142 + i, 200), det(300, 0, 500, 480)])
        self.assertEqual(tgt.id, tgt2.id)

    def test_switches_to_a_clearly_closer_person_after_the_delay(self):
        tr = PersonTracker(confirm_hits=2, switch_after_s=0.5)
        for k in range(3):
            far = tr.update([det(100, 100, 140, 200)], None, 0.1 * k)
        events = []
        for k in range(3, 9):          # someone twice as tall (closer) appears: not yet 0.5 s
            tgt = tr.update([det(100, 100, 140, 200), det(300, 0, 400, 200)], None, 0.1 * k)
            events += tr.events
        self.assertEqual(tgt.id, far.id)
        for k in range(9, 12):
            tgt = tr.update([det(100, 100, 140, 200), det(300, 0, 400, 200)], None, 0.1 * k)
            events += tr.events
        self.assertNotEqual(tgt.id, far.id)
        self.assertAlmostEqual(tgt.box[3] - tgt.box[1], 200, delta=2)
        self.assertIn("SWITCHED", events)

    def test_no_switch_between_people_at_about_the_same_distance(self):
        tr = PersonTracker(confirm_hits=2, closer_margin=0.15)
        for k in range(3):
            first = tr.update([det(100, 100, 140, 200)], None, 0.1 * k)
        for k in range(3, 40):          # 10 % taller: within the margin, never switches
            tgt = tr.update([det(100, 100, 140, 200), det(300, 90, 344, 200)], None, 0.1 * k)
            self.assertEqual(tgt.id, first.id)

    def test_closer_person_who_goes_away_again_does_not_take_over(self):
        """A closer person seen for less than the switch delay (e.g. walking past) is ignored."""
        tr = PersonTracker(confirm_hits=2, switch_after_s=0.5)
        for k in range(3):
            first = tr.update([det(100, 100, 140, 200)], None, 0.1 * k)
        for k in range(3, 7):
            tr.update([det(100, 100, 140, 200), det(300, 0, 400, 200)], None, 0.1 * k)
        for k in range(7, 20):
            tgt = tr.update([det(100, 100, 140, 200)], None, 0.1 * k)
            self.assertEqual(tgt.id, first.id)

    def test_survives_short_dropout_and_follows_motion(self):
        tr = PersonTracker(confirm_hits=2, max_lost_s=0.5)
        for i in range(3):
            target = tr.update([det(100 + 10 * i, 50, 130 + 10 * i, 140)])
        tid = target.id
        for _ in range(4):
            self.assertEqual(tr.update([]).id, tid)
        self.assertEqual(tr.update([det(160, 50, 190, 140)]).id, tid)


class TargetLockTest(unittest.TestCase):
    """Re-acquiring the same person after they leave the view, and not switching to others."""

    def setUp(self):
        self.frame = np.full((480, 640, 3), 128, np.uint8)
        # Two "people" with very different gray levels (top/bottom halves), for the appearance check.
        col_a = np.r_[np.full(60, 40), np.full(60, 200)][:, None]
        col_b = np.r_[np.full(60, 220), np.full(60, 90)][:, None]
        self.person_a = np.dstack([np.tile(col_a, (1, 40))] * 3).astype(np.uint8)
        self.person_b = np.dstack([np.tile(col_b, (1, 40))] * 3).astype(np.uint8)

    def scene(self, *people):
        img = self.frame.copy()
        for patch, x in people:
            img[100:220, x:x + 40] = patch
        return img

    def run_frames(self, tr, frames, t0):
        out = None
        for k, (img, dets) in enumerate(frames):
            out = tr.update(dets, img, t0 + 0.1 * k)
        return out

    def test_same_id_after_leaving_view(self):
        tr = PersonTracker(confirm_hits=2, max_lost_s=0.5, reacquire_s=5.0)
        a = self.scene((self.person_a, 300))
        tid = self.run_frames(tr, [(a, [det(300, 100, 340, 220)])] * 3, 0.0).id
        self.run_frames(tr, [(self.scene(), [])] * 15, 0.3)        # 1.5 s out of view -> LOST
        self.assertIsNone(tr.target)
        self.assertEqual(tr.state, TrackState.SEARCHING)
        back = self.scene((self.person_a, 100))                    # comes back elsewhere
        target = self.run_frames(tr, [(back, [det(100, 100, 140, 220)])] * 3, 1.8)
        self.assertIsNotNone(target)
        self.assertEqual(target.id, tid)

    def test_different_person_is_not_taken_as_target(self):
        """--lock-target: a stranger is not followed while the lost target is remembered."""
        tr = PersonTracker(confirm_hits=2, max_lost_s=0.5, reacquire_s=5.0, follow_closest=False)
        a = self.scene((self.person_a, 300))
        self.run_frames(tr, [(a, [det(300, 100, 340, 220)])] * 3, 0.0)
        self.run_frames(tr, [(self.scene(), [])] * 10, 0.3)
        b = self.scene((self.person_b, 100))
        self.assertIsNone(self.run_frames(tr, [(b, [det(100, 100, 140, 220)])] * 5, 1.3))
        # ... until the memory expires, then the new person is picked.
        self.assertIsNotNone(self.run_frames(tr, [(b, [det(100, 100, 140, 220)])] * 3, 7.0))

    def test_closest_policy_follows_whoever_is_in_view_after_a_loss(self):
        tr = PersonTracker(confirm_hits=2, max_lost_s=0.5, reacquire_s=5.0)
        a = self.scene((self.person_a, 300))
        tid = self.run_frames(tr, [(a, [det(300, 100, 340, 220)])] * 3, 0.0).id
        self.run_frames(tr, [(self.scene(), [])] * 10, 0.3)
        b = self.scene((self.person_b, 100))
        target = self.run_frames(tr, [(b, [det(100, 100, 140, 220)])] * 3, 1.3)
        self.assertIsNotNone(target)
        self.assertNotEqual(target.id, tid)

    def test_click_holds_against_a_closer_person_until_reset(self):
        tr = PersonTracker(confirm_hits=1)
        img = self.scene((self.person_a, 100), (self.person_b, 400))

        def dets():
            return [det(100, 100, 140, 220), det(400, 50, 470, 300)]   # B is twice as tall
        self.assertAlmostEqual(tr.update(dets(), img, 0.0).box[0], 400, places=3)
        self.assertTrue(tr.select_at(120, 150))                         # pick the farther A
        for k in range(1, 30):
            self.assertAlmostEqual(tr.update(dets(), img, 0.1 * k).box[0], 100, places=3)
        tr.reset_target()                                               # back to the closest
        self.assertAlmostEqual(tr.update(dets(), img, 3.0).box[0], 400, places=3)

    def test_track_split_just_before_loss_recovers_the_target(self):
        """The target's own detection spawns a second track in the frame it was last matched (e.g. a
        duplicate box), then only that track continues, with someone else also in view: it is the
        target coming back, not a stranger, so it gets the target id without waiting."""
        tr = PersonTracker(confirm_hits=2, max_lost_s=0.5, reacquire_s=5.0)
        a = self.scene((self.person_a, 300), (self.person_b, 550))
        both = [det(300, 100, 340, 220), det(550, 100, 590, 220)]
        tid = self.run_frames(tr, [(a, both)] * 3, 0.0).id
        jumped = self.scene((self.person_a, 100), (self.person_b, 550))
        tr.update(both + [det(100, 100, 140, 220)], self.scene((self.person_a, 300), (self.person_a, 100),
                                                               (self.person_b, 550)), 0.3)
        after = [det(100, 100, 140, 220), det(550, 100, 590, 220)]
        self.run_frames(tr, [(jumped, after)] * 10, 0.4)
        self.assertIsNotNone(tr.target)
        self.assertEqual(tr.target.id, tid)
        self.assertAlmostEqual(tr.target.box[0], 100, delta=5)
        self.assertIn(tr.state, (TrackState.TRACKING,))

    def test_lone_stranger_is_still_not_taken_while_target_remembered(self):
        tr = PersonTracker(confirm_hits=2, max_lost_s=0.5, reacquire_s=5.0, follow_closest=False)
        self.run_frames(tr, [(self.scene((self.person_a, 300)), [det(300, 100, 340, 220)])] * 3, 0.0)
        self.run_frames(tr, [(self.scene(), [])] * 10, 0.3)
        b = self.scene((self.person_b, 300))                       # someone else, alone, same place
        self.assertIsNone(self.run_frames(tr, [(b, [det(300, 100, 340, 220)])] * 5, 1.3))

    def test_passer_by_does_not_steal_the_target(self):
        """Someone who looks different walks over the target's position: the target coasts
        instead of being handed to them, and is matched again when visible."""
        tr = PersonTracker(confirm_hits=2, max_lost_s=1.0)
        a = self.scene((self.person_a, 300))
        tid = self.run_frames(tr, [(a, [det(300, 100, 340, 220)])] * 4, 0.0).id
        b_over_a = self.scene((self.person_b, 302))                 # B in front of A
        tr.update([det(302, 100, 342, 220)], b_over_a, 0.4)
        self.assertEqual(tr.state, TrackState.COASTING)
        self.assertEqual(tr.target.id, tid)
        target = tr.update([det(300, 100, 340, 220)], a, 0.5)       # A visible again
        self.assertEqual(target.id, tid)
        self.assertEqual(tr.state, TrackState.TRACKING)

    def test_coasting_then_lost(self):
        tr = PersonTracker(confirm_hits=2, max_lost_s=0.5)
        a = self.scene((self.person_a, 300))
        self.run_frames(tr, [(a, [det(300, 100, 340, 220)])] * 3, 0.0)
        tr.update([], a, 0.4)
        self.assertEqual(tr.state, TrackState.COASTING)
        tr.update([], a, 1.0)
        self.assertEqual(tr.state, TrackState.SEARCHING)
        self.assertIn("LOST", tr.events)

    def test_click_selects_person(self):
        tr = PersonTracker(confirm_hits=1)
        img = self.scene((self.person_a, 100), (self.person_b, 400))

        def dets():
            return [det(100, 100, 140, 220), det(400, 50, 470, 300)]
        first = tr.update(dets(), img, 0.0)
        self.assertAlmostEqual(first.box[0], 400, places=3)                      # auto-select: the taller one
        self.assertTrue(tr.select_at(120, 150))
        self.assertAlmostEqual(tr.update(dets(), img, 0.1).box[0], 100, places=3)
        self.assertIn("SELECTED", tr.events)

    def test_prediction_follows_fast_crossing(self):
        tr = PersonTracker(confirm_hits=2)
        target = None
        for k in range(10):                                        # 30 px per frame
            x = 50 + 30 * k
            target = tr.update([det(x, 100, x + 30, 200)], None, 0.1 * k)
        self.assertEqual(target.id, 1)
        self.assertGreater(target.velocity[0], 200)                # px/s


class ZoneTest(unittest.TestCase):
    def test_zones_with_hysteresis(self):
        z = ZoneClassifier(center_band=0.15, hysteresis=0.04)
        self.assertEqual(z.update(0.0), Zone.CENTER)
        self.assertEqual(z.update(0.17), Zone.CENTER)              # inside the hysteresis
        self.assertEqual(z.update(0.20), Zone.RIGHT)
        self.assertEqual(z.update(0.13), Zone.RIGHT)               # still in hysteresis
        self.assertEqual(z.update(0.10), Zone.CENTER)
        self.assertEqual(z.update(-0.5), Zone.LEFT)
        self.assertEqual(z.update(0.8), Zone.RIGHT)
        self.assertIsNone(z.update(None))


class TelemetryTest(unittest.TestCase):
    def result(self, target=True):
        tr = Track(7, np.array([400, 100, 440, 300]), 0.9, hits=5, confirmed=True, score_ema=0.9)
        f = compute_follow(tr if target else None, 640, 480, 70.0, FollowConfig())
        f.zone = Zone.RIGHT if target else None
        return FrameResult([], [tr] if target else [], tr if target else None, f, (640, 480), 12.5, 42,
                           TrackState.TRACKING if target else TrackState.SEARCHING,
                           ["ACQUIRED"] if target else [], 0.8 if target else 0.0, target,
                           [] if target else ["no_target"])

    def test_message_matches_schema(self):
        schema = json.loads((ROOT / "docs" / "tracking_message.schema.json").read_text())
        for target in (True, False):
            msg = make_message(self.result(target), "test", 9.5)
            self.assertEqual(set(msg), set(schema["properties"]))
            for key in schema["required"]:
                self.assertIsNotNone(msg[key])
            json.dumps(msg)
            self.assertEqual(len(to_csv_row(msg)), len(CSV_COLUMNS))
        msg = make_message(self.result(), "test")
        self.assertEqual((msg["zone"], msg["target_id"], msg["state"]), ("RIGHT", 7, "TRACKING"))
        self.assertTrue(all(0 <= v <= 1 for v in msg["bbox"]))

    def test_crtp_roundtrip(self):
        msg = make_message(self.result(), "test")
        packet = pack_crtp(msg, 300)
        self.assertEqual(len(packet), 22)
        back = unpack_crtp(packet)
        self.assertEqual((back["zone"], back["target_id"], back["seq"]), ("RIGHT", 7, 300))
        self.assertTrue(back["target_valid"] and back["detected"] and back["reliable"])
        self.assertAlmostEqual(back["distance_m"], msg["distance_m"], places=2)
        self.assertAlmostEqual(back["x_offset"], msg["x_offset"], places=3)
        empty = unpack_crtp(pack_crtp(make_message(self.result(False), "test"), 1))
        self.assertFalse(empty["target_valid"])

    def test_c_header_matches_python_format(self):
        header = (ROOT / "firmware" / "tracking_packet.h").read_text()
        body = re.search(r"typedef struct[^{]*\{(.*?)\}\s*tracking_packet_t;", header, re.S).group(1)
        types = re.findall(r"^\s*(u?int(?:8|16|32))_t\s+\w+;", body, re.M)
        codes = {"uint8": "B", "int8": "b", "uint16": "H", "int16": "h", "uint32": "I"}
        self.assertEqual("<" + "".join(codes[t] for t in types), CRTP_FORMAT)
        self.assertIn(f"== {CRTP_SIZE}", header)


class ReliabilityTest(unittest.TestCase):
    def test_reasons(self):
        cfg = ReliabilityConfig()
        small = Track(1, np.array([300, 200, 305, 215]), 0.9, hits=5, confirmed=True)
        f = compute_follow(small, 640, 480, 70.0, FollowConfig())
        self.assertIn("target_too_small", assess_reliability(
            small, TrackState.TRACKING, 0.9, f, [small], (640, 480), 3, cfg))
        edge = Track(2, np.array([0, 100, 60, 300]), 0.9, hits=5, confirmed=True)
        other = Track(3, np.array([10, 120, 70, 320]), 0.9, hits=5, confirmed=True)
        f = compute_follow(edge, 640, 480, 70.0, FollowConfig())
        reasons = assess_reliability(edge, TrackState.COASTING, 0.3, f, [edge, other], (640, 480), 3, cfg)
        for r in ("at_image_edge", "target_not_detected", "low_confidence", "overlapping_person"):
            self.assertIn(r, reasons)
        self.assertEqual(assess_reliability(None, TrackState.SEARCHING, 0, f, [], (640, 480), 3, cfg),
                         ["no_target"])


class SimulatorTest(unittest.TestCase):
    """The simulator's ground truth must be right, or its results mean nothing."""

    @classmethod
    def setUpClass(cls):
        from humanfollow.sim import ASSET_DIR
        if not list(ASSET_DIR.glob("person_*.png")):
            raise unittest.SkipTest("sim_assets/ not generated yet (run simulate.py once)")

    def test_truth_geometry_and_occlusion(self):
        from humanfollow.sim import Actor, Pillar, Renderer
        r = Renderer("webcam")
        a = Actor([(0, 4.0, -1.0), (10, 4.0, -1.0)])                # 4 m ahead, 1 m to the right
        _, (truth,) = r.render((0, 0, 0), [a], [], 0.0)
        self.assertAlmostEqual(truth.distance_m, math.hypot(4, 1), places=3)
        self.assertAlmostEqual(truth.bearing_deg, math.degrees(math.atan2(1, 4)), places=3)
        self.assertGreater(truth.visible_frac, 0.95)
        h = truth.box[3] - truth.box[1]
        self.assertAlmostEqual(h, focal_px(640, 70) * 1.7 / 4.0, delta=3)
        _, (hidden,) = r.render((0, 0, 0), [a], [Pillar(2.0, -0.5, 1.0, 2.5)], 0.0)
        self.assertLess(hidden.visible_frac, 0.05)
        _, (behind,) = r.render((0, 0, math.pi), [a], [], 0.0)     # camera turned away
        self.assertEqual(behind.visible_frac, 0.0)


class SmoothingTest(unittest.TestCase):
    """The filters on their own: less noise, little lag, outliers ignored, real jumps accepted."""

    def test_one_euro_steadies_jitter_but_follows_motion(self):
        rng = np.random.default_rng(0)
        f = OneEuroFilter(0.7, 0.02)
        still = [float(f(100 + rng.normal(0, 3), 0.1 * k)) for k in range(100)]
        self.assertLess(np.std(still[20:]), 1.6)                   # input jitter: 3 px
        f.reset()
        moving = [float(f(100 + 30 * k, 0.1 * k)) for k in range(30)]   # 300 px/s
        self.assertLess(abs(moving[-1] - (100 + 30 * 29)), 15)      # small lag

    def test_one_euro_is_frame_rate_independent(self):
        out = {}
        for fps in (7, 30):
            f = OneEuroFilter(0.7, 0.02)
            ts = np.arange(0, 2, 1 / fps)
            out[fps] = [float(f(0.0 if t < 1 else 50.0, t)) for t in ts][-1]
        self.assertLess(abs(out[7] - out[30]), 2.0)

    def test_kalman_reduces_noise_and_estimates_speed(self):
        rng = np.random.default_rng(1)
        k = KalmanCV(accel_sigma=1.5)
        est = []
        for i in range(80):                                         # walking away at 0.5 m/s
            t = 0.1 * i
            k.update(3.0 + 0.5 * t + rng.normal(0, 0.2), 0.2, t)
            est.append(k.value - (3.0 + 0.5 * t))
        self.assertLess(np.std(est[20:]), 0.12)                     # measurement noise: 0.2 m
        self.assertAlmostEqual(k.rate, 0.5, delta=0.2)

    def test_kalman_ignores_an_outlier_and_accepts_a_real_jump(self):
        k = KalmanCV(accel_sigma=1.5, gate_sigma=3.5, max_rejects=3)
        for i in range(20):
            k.update(4.0, 0.1, 0.1 * i)
        self.assertFalse(k.update(8.0, 0.1, 2.0))                   # one bad box: ignored
        self.assertAlmostEqual(k.value, 4.0, delta=0.05)
        self.assertTrue(k.update(4.0, 0.1, 2.1))
        results = [k.update(6.0, 0.1, 2.2 + 0.1 * i) for i in range(3)]
        self.assertEqual(results, [False, False, True])             # third in a row: accepted
        self.assertAlmostEqual(k.value, 6.0, delta=0.01)

    def test_kalman_restarts_after_a_long_gap(self):
        k = KalmanCV(accel_sigma=1.5, max_gap_s=1.0)
        k.update(4.0, 0.1, 0.0)
        self.assertTrue(k.update(9.0, 0.1, 3.0))
        self.assertAlmostEqual(k.value, 9.0)

    def test_target_filter_respects_upper_bound(self):
        tf = TargetFilter()
        for i in range(10):
            tf.update(0.1 * i, 0.0, 3.0, False, 457.0, 260.0)
        est = tf.update(1.0, 0.0, 2.0, True, 457.0, 380.0)          # cut off: real distance < 2.0
        self.assertLessEqual(est.distance_m, 2.0)

    def test_command_smoother_limits_acceleration(self):
        cs = CommandSmoother(SmoothingConfig(forward_accel_mps2=0.6, forward_decel_mps2=1.5))
        cs.update(0.0, 0.0, 0.0)
        fwd, _ = cs.update(0.4, 0.0, 0.1)
        self.assertLessEqual(fwd, 0.06 + 1e-9)                      # 0.6 m/s^2 x 0.1 s
        for i in range(2, 40):
            fwd, _ = cs.update(0.4, 0.0, 0.1 * i)
        self.assertAlmostEqual(fwd, 0.4, delta=0.01)
        fwd, _ = cs.update(0.0, 0.0, 4.0)                            # stop: decel limit
        self.assertGreaterEqual(fwd, 0.4 - 1.5 * 0.1 - 1e-9)


class FakeDetector:
    """Returns a scripted box per call, for testing the pipeline without YOLO."""
    name = "fake"

    def __init__(self, boxes):
        self.boxes = list(boxes)

    def detect(self, frame, focus=None):
        box = self.boxes.pop(0)
        return [] if box is None else [Detection(np.array(box, dtype=np.float32), 0.9)]


class PipelineSmoothingTest(unittest.TestCase):
    def run_pipeline(self, boxes, smoothing):
        from humanfollow import HumanFollowPipeline, SmoothingConfig
        frame = np.random.default_rng(3).integers(0, 255, (480, 640, 3), dtype=np.uint8)
        pipe = HumanFollowPipeline(
            FakeDetector(boxes), 70.0,
            tracker=PersonTracker(confirm_hits=2, box_min_cutoff_hz=0.7 if smoothing else None),
            smoothing_cfg=SmoothingConfig(enabled=smoothing))
        return [pipe.process(frame, 0.1 * k) for k in range(len(boxes))]

    def test_filtered_distance_is_steadier_and_ignores_a_crouch(self):
        rng = np.random.default_rng(4)
        boxes = []
        for k in range(60):                    # person standing ~3.6 m away, YOLO box jitter
            jitter = rng.normal(0, 4, 4)
            boxes.append([300 + jitter[0], 90 + jitter[1], 360 + jitter[2], 306 + jitter[3]])
        boxes[40] = [300, 170, 360, 306]       # one frame: box much shorter (crouch / mis-size)
        raw = self.run_pipeline(boxes, smoothing=False)
        smooth = self.run_pipeline(boxes, smoothing=True)
        d_raw = np.array([r.follow.distance_m for r in raw[10:]])
        d_smooth = np.array([r.follow.distance_m for r in smooth[10:]])
        self.assertLess(np.std(d_smooth), 0.6 * np.std(d_raw))
        self.assertGreater(raw[40].follow.distance_m, 5.0)          # raw: jumps to ~5.7 m
        self.assertLess(abs(smooth[40].follow.distance_m - 3.6), 0.3)
        self.assertTrue(smooth[40].follow.rejected)
        self.assertGreater(smooth[40].follow.distance_raw_m, 5.0)   # raw value still reported

    def test_commands_ease_to_hover_when_target_lost(self):
        boxes = [[200, 90, 260, 306]] * 20 + [None] * 30
        res = self.run_pipeline(boxes, smoothing=True)
        yaws = [abs(r.follow.yaw_rate_dps) for r in res]
        self.assertGreater(max(yaws[:20]), 5)                       # person left of centre
        changes = np.abs(np.diff([r.follow.yaw_rate_dps for r in res]))
        self.assertLessEqual(changes.max(), 180 * 0.1 + 1e-6)       # yaw accel limit
        self.assertAlmostEqual(res[-1].follow.yaw_rate_dps, 0.0, delta=0.5)


class LongRangeTest(unittest.TestCase):
    """Zoom crops around a small target, and weak detections that may only continue a target."""

    def test_focus_crop_geometry(self):
        from humanfollow.detector import focus_crop
        crop = focus_crop(np.array([600, 300, 612, 330]), 1280, 720)     # 30 px tall person
        x0, y0, x1, y1 = crop
        self.assertEqual(x1 - x0, y1 - y0)                              # square
        self.assertEqual(x1 - x0, 160)                                  # minimum size
        self.assertTrue(x0 <= 600 and x1 >= 612 and y0 <= 300 and y1 >= 330)
        edge = focus_crop(np.array([0, 0, 10, 30]), 1280, 720)          # clamped inside the image
        self.assertEqual(edge[:2], (0, 0))
        self.assertIsNone(focus_crop(np.array([300, 50, 400, 400]), 640, 480))  # already big

    def test_weak_detection_is_flagged_not_accepted(self):
        frame = np.random.default_rng(6).integers(0, 255, (480, 640, 3), dtype=np.uint8)
        d = det(300, 100, 330, 180, score=0.25)
        filter_detections([d], frame, FilterConfig(min_score=0.4, weak_min_score=0.15))
        self.assertFalse(d.accepted)
        self.assertTrue(d.weak)
        off = det(300, 100, 330, 180, score=0.25)
        filter_detections([off], frame, FilterConfig(min_score=0.4, weak_min_score=0))
        self.assertFalse(off.weak)

    def test_weak_detection_continues_target_but_starts_nothing(self):
        def weak(*box):
            d = det(*box, score=0.2)
            d.accepted, d.weak = False, True
            return d
        tr = PersonTracker(confirm_hits=2, max_lost_s=0.3)
        self.assertIsNone(tr.update([weak(100, 100, 120, 150)] * 1, None, 0.0))
        self.assertEqual(tr.tracks, [])                                 # nothing started
        for k in range(3):
            target = tr.update([det(300, 100, 320, 150)], None, 0.1 * k)
        for k in range(3, 15):                                          # far away: only weak boxes
            target = tr.update([weak(300 + k, 100, 320 + k, 150)], None, 0.1 * k)
        self.assertIsNotNone(target)
        self.assertEqual(tr.state, TrackState.TRACKING)


class GNCTest(unittest.TestCase):
    """Target error for GNC: frame/sign conventions, rates, uncertainty, packet, world frame."""

    def follow(self, bearing_deg=0.0, distance=4.0, d_rate=0.0, b_rate=0.0, sd=None, sb=None):
        from humanfollow.follow import FollowState
        return FollowState(True, distance, False, bearing_deg, 0.0, None, 0.0, 0.0, distance,
                           bearing_deg, d_rate, b_rate, False, sd, sb, None, None, 0.0, 9.9)

    def test_person_on_the_right_is_negative_y_and_yaw(self):
        from humanfollow.gnc import GNCConfig, target_error
        err = target_error(self.follow(bearing_deg=10.0), 10.0, True, False, GNCConfig(desired_range_m=1.5))
        self.assertAlmostEqual(err.yaw_rad, -math.radians(10), places=6)     # + = left (FLU)
        self.assertAlmostEqual(err.x_m, 4 * math.cos(math.radians(10)), places=6)
        self.assertAlmostEqual(err.y_m, -4 * math.sin(math.radians(10)), places=6)
        self.assertAlmostEqual(err.range_error_m, 2.5, places=6)
        self.assertAlmostEqual(err.setpoint_dx_m, 2.5 * math.cos(math.radians(10)), places=6)
        self.assertAlmostEqual(err.setpoint_dy_m, -2.5 * math.sin(math.radians(10)), places=6)
        self.assertAlmostEqual(err.age_s, 0.1, places=6)                       # measured at 9.9

    def test_rates_become_body_velocity(self):
        from humanfollow.gnc import target_error
        away = target_error(self.follow(d_rate=0.5), 0.0, True, False)
        self.assertAlmostEqual(away.vx_mps, 0.5, places=6)
        self.assertAlmostEqual(away.vy_mps, 0.0, places=6)
        right = target_error(self.follow(b_rate=10.0), 0.0, True, False)        # moving right
        self.assertAlmostEqual(right.vy_mps, -4 * math.radians(10), places=6)
        self.assertAlmostEqual(right.yaw_rate_rps, -math.radians(10), places=6)

    def test_uncertainty_propagation(self):
        from humanfollow.gnc import target_error
        err = target_error(self.follow(sd=0.2, sb=2.0), 0.0, True, False)
        self.assertAlmostEqual(err.sigma_x_m, 0.2, places=6)                   # along the range
        self.assertAlmostEqual(err.sigma_y_m, 4 * math.radians(2.0), places=6)  # across: r * sigma_angle
        self.assertAlmostEqual(err.cov_xy_m2, 0.0, places=9)
        self.assertIsNone(target_error(self.follow(), 0.0, True, False).sigma_x_m)

    def test_camera_mount_and_world_frame(self):
        from humanfollow.gnc import GNCConfig, target_error, to_world
        err = target_error(self.follow(), 0.0, True, False,
                           GNCConfig(camera_offset_m=(0.05, 0.0, 0.0), camera_yaw_deg=90.0))
        self.assertAlmostEqual(err.x_m, 0.05, places=6)                       # camera looks left
        self.assertAlmostEqual(err.y_m, 4.0, places=6)
        w = to_world(target_error(self.follow(), 0.0, True, False), 1.0, 2.0, math.pi / 2)
        self.assertAlmostEqual(w["target_x_m"], 1.0, places=6)                 # drone faces +y
        self.assertAlmostEqual(w["target_y_m"], 6.0, places=6)
        self.assertAlmostEqual(w["setpoint_y_m"], 2.0 + 2.5, places=6)

    def test_packet_roundtrip_and_c_header(self):
        from humanfollow.gnc import GNC_FORMAT, GNC_SIZE, pack_gnc, target_error, unpack_gnc
        err = target_error(self.follow(bearing_deg=-5.0, d_rate=0.3, sd=0.15, sb=1.0), 12.345, True, False)
        packet = pack_gnc(err, 7, target_id=3)
        self.assertEqual(len(packet), GNC_SIZE)
        self.assertLessEqual(GNC_SIZE, 30)                                     # app-channel limit
        back = unpack_gnc(packet)
        self.assertTrue(back["valid"] and back["measured"] and back["reliable"])
        self.assertEqual((back["target_id"], back["seq"], back["t_capture_ms"]), (3, 7, 12345))
        self.assertAlmostEqual(back["x_m"], err.x_m, places=2)
        self.assertAlmostEqual(back["yaw_error_rad"], err.yaw_error_rad, places=3)
        self.assertAlmostEqual(back["sigma_yaw_deg"], 1.0, places=1)
        self.assertIsNone(unpack_gnc(pack_gnc(target_error(self.follow(), 0, True, False), 0))["sigma_x_m"])
        header = (ROOT / "firmware" / "tracking_packet.h").read_text()
        body = re.search(r"typedef struct[^{]*\{((?:(?!typedef).)*?)\}\s*gnc_target_packet_t;", header, re.S).group(1)
        types = re.findall(r"^\s*(u?int(?:8|16|32))_t\s+\w+;", body, re.M)
        codes = {"uint8": "B", "int8": "b", "uint16": "H", "int16": "h", "uint32": "I"}
        self.assertEqual("<" + "".join(codes[t] for t in types), GNC_FORMAT)

    def test_message_fields_and_rebuild(self):
        from humanfollow.gnc import from_message
        from humanfollow import HumanFollowPipeline, SmoothingConfig
        frame = np.random.default_rng(3).integers(0, 255, (480, 640, 3), dtype=np.uint8)
        pipe = HumanFollowPipeline(FakeDetector([[200, 90, 260, 306]] * 6), 70.0,
                                   tracker=PersonTracker(confirm_hits=2),
                                   smoothing_cfg=SmoothingConfig())
        res = [pipe.process(frame, 0.1 * k) for k in range(6)][-1]
        self.assertTrue(res.gnc.valid and res.gnc.measured)
        self.assertGreater(res.gnc.yaw_rad, 0)                                 # person left of centre
        self.assertIsNotNone(res.gnc.sigma_x_m)
        msg = make_message(res, "test")
        again = from_message(json.loads(json.dumps(msg)))
        self.assertAlmostEqual(again.x_m, res.gnc.x_m, places=2)
        self.assertEqual(again.valid, True)


class GAP8TransitionTest(unittest.TestCase):
    """PULP-Frontnet input/output glue, NanoCockpit metadata and offboard inference."""

    def test_network_input_matches_aideck_optics(self):
        from humanfollow.frontnet import network_input
        deck = np.random.default_rng(8).integers(0, 255, (160, 160, 3), dtype=np.uint8)
        np.testing.assert_array_equal(network_input(deck, 87.0), cv2.cvtColor(deck, cv2.COLOR_BGR2GRAY)[:96])
        webcam = np.full((480, 640, 3), 200, np.uint8)
        webcam[:, :24] = webcam[:, -24:] = 0                      # dark bands at the webcam edges
        img = network_input(webcam, 70.0)
        self.assertEqual(img.shape, (96, 160))
        dark = np.nonzero(img[50] < 100)[0]
        width = dark.max() - dark.min()
        self.assertAlmostEqual(width, 2 * 80 / math.tan(math.radians(43.5)) * math.tan(math.radians(35)), delta=3)

    def test_pose_box_round_trip_through_the_tracker_geometry(self):
        from humanfollow.frontnet import Pose, pose_box
        pose = Pose(3.0, 0.8, 0.2, 0.0)
        box = pose_box(pose, 640, 480, 70.0, 1.7)
        t = Track(1, box, 0.9)
        f = compute_follow(t, 640, 480, 70.0, FollowConfig(person_height_m=1.7))
        self.assertAlmostEqual(f.distance_m, pose.range_m, delta=0.01)
        self.assertAlmostEqual(f.bearing_deg, pose.bearing_deg, delta=0.05)
        self.assertLess(f.bearing_deg, 0)                         # y left -> image left

    def test_pose_from_target_error_holds_line_of_sight(self):
        from humanfollow.frontnet import pose_from_target_error
        from humanfollow.gnc import target_error
        from humanfollow.follow import FollowState
        follow = FollowState(True, 4.0, False, -10.0, 0.0, None, 0, 0, 4.0, -10.0, elevation_deg=0.0)
        pose = pose_from_target_error(target_error(follow, 0.0, True, False))
        self.assertAlmostEqual(pose.y, 4 * math.sin(math.radians(10)), places=6)   # 10 deg left
        self.assertAlmostEqual(pose.phi, math.radians(10), places=6)
        self.assertIsNone(pose_from_target_error(target_error(FollowState(False), 0.0, False, False)))

    def test_metadata_inference_and_offboard_reply(self):
        from fake_aideck import decode_offboard_inference
        from humanfollow.frontnet import OnboardDetector
        from humanfollow.sources import offboard_inference_packet
        frame = np.random.default_rng(9).integers(0, 255, (480, 640, 3), dtype=np.uint8)
        port = serve_once(encode_nanocockpit_frame(frame, stm32_timestamp=777, inference=(2.0, -0.5, 0.2, 0.1)))
        with AIDeckSource("127.0.0.1", port) as src:
            img = src.read()
            meta = src.metadata
            self.assertEqual(meta["state"]["timestamp"], 777)
            self.assertAlmostEqual(meta["inference"]["x"], 2.0, places=5)
            dets = OnboardDetector(src).detect(img)
        self.assertEqual(len(dets), 1)
        self.assertGreater(dets[0].center[0], 80)                 # y = -0.5 (right) -> right of centre
        packet = offboard_inference_packet(1.5, 0.25, 0.1, 0.2, 777, 5, 3)
        self.assertEqual(struct.unpack_from("<H", packet)[0], len(packet) - 4)
        back = decode_offboard_inference(packet[4:])
        self.assertEqual(back["stm32_timestamp"], 777)
        self.assertAlmostEqual(back["y"], 0.25, places=6)

    def test_frontnet_model_runs(self):
        from humanfollow.frontnet import MODEL_DIR, FrontnetModel
        if not (MODEL_DIR / "Frontnet160x32.pt").exists():
            self.skipTest("models/Frontnet160x32.pt not downloaded")
        pose = FrontnetModel(device="cpu")(np.full((96, 160), 60, np.uint8))
        self.assertTrue(all(math.isfinite(v) for v in (pose.x, pose.y, pose.z, pose.phi)))

    def test_head_z_inverts_pose_box(self):
        from humanfollow.frontnet import Pose, head_z, pose_box
        pose = Pose(4.0, -0.6, 0.35, 0.0)
        box = pose_box(pose, 640, 480, 70.0)
        self.assertAlmostEqual(head_z(box, 640, 480, 70.0, pose.x), pose.z, places=4)

    def test_presence_output_gates_detections(self):
        from humanfollow.frontnet import Pose, PoseDetector

        class Fixed(PoseDetector):
            presence = None

            def pose(self, frame):
                return Pose(3.0, 0.0, 0.2, 0.0, presence=self.presence)

        det = Fixed(70.0)
        frame = np.zeros((480, 640, 3), np.uint8)
        self.assertEqual(len(det.detect(frame)), 1)               # released model: no presence output
        det.presence = 0.2
        self.assertEqual(det.detect(frame), [])                   # "nobody here"
        det.presence = 0.8
        self.assertAlmostEqual(det.detect(frame)[0].score, 0.8)

    def test_finetuned_checkpoint_with_presence_loads(self):
        try:
            import torch
        except ImportError:
            self.skipTest("torch not installed")
        import tempfile
        from humanfollow.frontnet import VARIANTS, FrontnetModel, _build_model
        net = _build_model(**VARIANTS["Frontnet160x16"], outputs=5)
        with torch.no_grad():
            net.fc.bias[4] = -3.0                                  # presence logit -> ~5 %
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "Frontnet160x16_test.pt"
            torch.save({"model": net.state_dict(), "variant": "Frontnet160x16", "outputs": 5}, path)
            model = FrontnetModel(str(path), device="cpu")
        self.assertTrue(model.has_presence)
        pose = model(np.zeros((96, 160), np.uint8))
        self.assertLess(pose.presence, 0.5)


class FollowTest(unittest.TestCase):
    def test_distance_and_bearing(self):
        w, h, hfov = 640, 480, 70.0
        f = focal_px(w, hfov)
        cfg = FollowConfig(person_height_m=1.7, target_distance_m=1.5)
        px = f * 1.7 / 4.0                       # person 4 m away, right of centre
        t = Track(1, np.array([400, 100, 440, 100 + px]), 0.9)
        s = compute_follow(t, w, h, hfov, cfg)
        # Box height gives the depth (4 m); the reported distance is the straight-line distance.
        self.assertAlmostEqual(s.distance_m * math.cos(math.radians(s.bearing_deg)), 4.0, places=3)
        self.assertGreater(s.bearing_deg, 0)
        self.assertGreater(s.yaw_rate_dps, 0)
        self.assertGreater(s.forward_mps, 0)
        self.assertLessEqual(s.forward_mps, cfg.max_forward_mps)

    def test_close_person_never_approached(self):
        t = Track(1, np.array([200, 0, 440, 480]), 0.9)   # fills the frame top to bottom
        s = compute_follow(t, 640, 480, 70.0, FollowConfig())
        self.assertTrue(s.distance_is_upper_bound)
        self.assertLess(s.forward_mps, 0)

    def test_no_target_means_hover(self):
        s = compute_follow(None, 640, 480, 70.0, FollowConfig())
        self.assertEqual((s.forward_mps, s.yaw_rate_dps), (0.0, 0.0))


class GeometryTest(unittest.TestCase):
    def test_tiles_cover_frame(self):
        tiles = tile_grid(640, 480, 2, 0.25)
        self.assertEqual(len(tiles), 4)
        self.assertEqual(min(t[0] for t in tiles), 0)
        self.assertEqual(max(t[2] for t in tiles), 640)
        self.assertEqual(max(t[3] for t in tiles), 480)

    def test_merge_drops_duplicate_and_contained(self):
        boxes = np.array([[0, 0, 100, 200], [5, 5, 100, 200], [10, 10, 90, 100], [300, 0, 400, 200]],
                         dtype=np.float32)
        keep = merge_boxes(boxes, np.array([0.9, 0.8, 0.7, 0.6]))
        self.assertEqual(sorted(keep), [0, 3])


try:
    import ultralytics
    HAVE_YOLO = True
except ImportError:
    HAVE_YOLO = False


@unittest.skipUnless(HAVE_YOLO, "ultralytics not installed")
class YoloIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from humanfollow import YoloPersonDetector
        cls.yolo = YoloPersonDetector(conf=0.25)
        cls.people = cv2.imread(str(Path(ultralytics.__file__).parent / "assets" / "bus.jpg"))

    def accepted(self, frame, detector=None):
        dets = filter_detections((detector or self.yolo).detect(frame), frame, FilterConfig())
        return [d for d in dets if d.accepted]

    def test_finds_people(self):
        self.assertGreaterEqual(len(self.accepted(self.people)), 3)

    def test_finds_people_in_aideck_quality_image(self):
        self.assertGreaterEqual(len(self.accepted(simulate_aideck(self.people))), 1)

    def test_walls_are_not_people(self):
        rng = np.random.default_rng(3)
        plain = np.clip(rng.normal(150, 3, (480, 640, 3)), 0, 255).astype(np.uint8)
        brick = np.full((480, 640, 3), (60, 80, 160), np.uint8)
        for y in range(0, 480, 30):
            cv2.line(brick, (0, y), (640, y), (200, 200, 200), 3)
            for x in range(0 if (y // 30) % 2 else 40, 640, 80):
                cv2.line(brick, (x, y), (x, y + 30), (200, 200, 200), 3)
        brick = cv2.add(brick, rng.integers(0, 20, brick.shape, dtype=np.uint8))
        gradient = np.tile(np.linspace(40, 220, 640, dtype=np.uint8)[None, :, None], (480, 1, 3))
        for name, wall in [("plain", plain), ("brick", brick), ("gradient", gradient)]:
            with self.subTest(wall=name):
                self.assertEqual(self.accepted(wall), [])
                self.assertEqual(self.accepted(simulate_aideck(wall)), [])

    def test_focus_crop_finds_far_person(self):
        from humanfollow.sim import ASSET_DIR, Actor, Renderer
        if not list(ASSET_DIR.glob("person_*.png")):
            self.skipTest("sim_assets/ not generated yet")
        r = Renderer("webcam")
        actor = Actor([(0, 25.0, 0.5), (9, 25.0, 0.5)], facing=[(0, math.pi), (9, math.pi)])
        frame, (truth,) = r.render((0, 0, 0), [actor], [], 0.0)
        accepted = lambda dets: [d for d in filter_detections(dets, frame, FilterConfig())  # noqa: E731
                                 if d.accepted or d.weak]
        found = accepted(self.yolo.detect(frame, [truth.box]))
        self.assertTrue(any(iou_boxes(d.box, truth.box) > 0.3 for d in found))

    def test_tiling_finds_small_far_person(self):
        from humanfollow import YoloPersonDetector
        # Shrink the bus scene so people are ~25-40 px tall inside a big empty frame.
        small = cv2.resize(self.people, None, fx=0.12, fy=0.12, interpolation=cv2.INTER_AREA)
        canvas = np.full((720, 1280, 3), 120, np.uint8)
        canvas[400:400 + small.shape[0], 900:900 + small.shape[1]] = small
        tiled = YoloPersonDetector(conf=0.25, tiles=3, always_tile=True)
        self.assertGreaterEqual(len(self.accepted(canvas, tiled)), len(self.accepted(canvas)))
        self.assertGreaterEqual(len(self.accepted(canvas, tiled)), 1)


if __name__ == "__main__":
    unittest.main()
