"""Frame sources: laptop webcam, video/image files, and the Bitcraze AI-deck WiFi stream.

Every source returns BGR uint8 frames from read(), or None when it has no more frames.
"""
from __future__ import annotations

import binascii
import os
import select
import socket
import struct
import threading
import time
from pathlib import Path

import cv2
import numpy as np

AIDECK_WIDTH, AIDECK_HEIGHT = 324, 244     # Himax HM01B0 output used by the AI-deck examples
CPX_IMG_MAGIC = 0xBC                       # first byte of an image header in wifi-img-streamer
NANOCOCKPIT_STREAMER_FUNCTION = 0x06       # CPX function used by the NanoCockpit streamer
NANOCOCKPIT_METADATA_VERSION = 10          # StreamerMetadata version in aideck-gap8-examples 2026.10.2
IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


class FrameSource:
    live = False   # live sources get wrapped in LatestFrame so slow processing never lags behind
    # Capture time of the frame last returned by read(), in seconds: time.monotonic() for live
    # sources, the position in the video for files (so re-running a recording is repeatable).
    timestamp: float = 0.0
    dropped: int = 0   # frames skipped because processing was slower than the source
    # NanoCockpit only: what the AI-deck sent with the frame last returned by read() (see
    # AIDeckSource._parse_metadata): frame id/time, the Crazyflie's state, the GAP8's inference.
    metadata: dict | None = None

    def read(self) -> np.ndarray | None:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class WebcamSource(FrameSource):
    live = True

    def __init__(self, index: int = 0, width: int | None = None, height: int | None = None):
        # DirectShow opens much faster than the default MSMF backend on Windows.
        backends = [cv2.CAP_DSHOW, cv2.CAP_ANY] if os.name == "nt" else [cv2.CAP_ANY]
        self.cap = None
        for backend in backends:
            cap = cv2.VideoCapture(index, backend)
            if cap.isOpened():
                self.cap = cap
                break
            cap.release()
        if self.cap is None:
            raise RuntimeError(f"Could not open webcam {index}")
        if (width or 0) >= 1280:
            # Most USB/laptop webcams only reach HD at full frame rate in MJPG mode.
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        if width:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        if height:
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if width or height:
            # Cameras switch to their nearest supported size; say what we really got.
            got = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            print(f"Webcam: {got[0]}x{got[1]} (asked for {width or '-'}x{height or '-'})")

    def read(self):
        ok, frame = self.cap.read()
        self.timestamp = time.monotonic()
        return frame if ok else None

    def close(self):
        self.cap.release()


class FileSource(FrameSource):
    """A video file, a single image, or a folder of images (processed in name order)."""

    def __init__(self, path: str):
        p = Path(path)
        if not p.exists():
            raise FileNotFoundError(path)
        self.cap = None
        self.images: list[Path] = []
        if p.is_dir():
            self.images = sorted(f for f in p.iterdir() if f.suffix.lower() in IMAGE_EXTS)
        elif p.suffix.lower() in IMAGE_EXTS:
            self.images = [p]
        else:
            self.cap = cv2.VideoCapture(str(p))
            if not self.cap.isOpened():
                raise RuntimeError(f"Could not open video {path}")

    image_period = 0.1   # seconds between images when reading a folder of images

    def read(self):
        if self.cap is not None:
            ok, frame = self.cap.read()
            if ok:
                self.timestamp = self.cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
            return frame if ok else None
        while self.images:
            frame = cv2.imread(str(self.images.pop(0)), cv2.IMREAD_COLOR)
            if frame is not None:
                self._index = getattr(self, "_index", -1) + 1
                self.timestamp = self._index * self.image_period
                return frame
        return None

    def close(self):
        if self.cap is not None:
            self.cap.release()


class AIDeckSource(FrameSource):
    """Receives camera frames from a Bitcraze AI-deck over WiFi.

    Works with both streaming firmwares Bitcraze ships and detects which one is running:

    * "classic": the `wifi-img-streamer` GAP8 example with the original ESP32 firmware
      (aideck-gap8-examples, flashable over the air). Same protocol as Bitcraze's opencv-viewer.py:
        TCP packet    = <uint16 length><CPX header, 2 bytes> + (length - 2) payload bytes
        image header  = payload '<BHHBBI': magic 0xBC, width, height, depth, format, size,
                        then data packets until `size` bytes; format 0 = raw 8-bit, else JPEG.
    * "nanocockpit": the NanoCockpit streamer with aideck-esp-firmware-v2, which newer Crazyflie
      releases install on the ESP32. Same protocol as NanoCockpit's aideck_cpx_streamer client:
        TCP packet    = <uint16 payload length><CPX header, 2 bytes> + payload
        UDP datagram  = <uint16 sequence><CPX header, 2 bytes> + payload   (if UDP is enabled)
        CPX function 0x06 (streamer); payload[0] = 0x10 BUFFER_BEGIN (+ type u8, size u32,
        crc32 u32, 2 pad) or 0x11 BUFFER_DATA (+ 3 pad), followed by a slice of the buffer.
        An image buffer (type 0x01) is StreamerMetadata (version, width u16, height u16,
        bytes-per-pixel u8, ...) followed by width*height*bpp raw pixels.

    Both listen on port 5000. In access-point mode the deck is at 192.168.4.1; NanoCockpit also
    announces itself as aideck.local (useful in station mode, where a router assigns the IP).
    """
    live = True
    DEFAULT_HOSTS = ("192.168.4.1", "aideck.local")

    def __init__(self, host: str | None = None, port: int = 5000, color: bool = False,
                 timeout: float = 5.0, protocol: str = "auto"):
        self.color = color
        self.protocol = protocol            # "auto" is resolved from the first packet
        self.timeout = timeout
        self.udp = None
        self._pending = None
        self._announced = False
        hosts = [host] if host and host != "auto" else list(self.DEFAULT_HOSTS)
        errors = []
        for h in hosts:
            try:
                self.sock = socket.create_connection((h, port), timeout=timeout if len(hosts) == 1 else 3.0)
                self.host = h
                break
            except OSError as e:
                errors.append(f"{h}:{port} ({e})")
        else:
            raise ConnectionError(
                "Could not reach the AI-deck at " + ", ".join(errors) + ". Is your PC connected to "
                "the AI-deck's WiFi ('WiFi streaming example' or 'aideck-nanocockpit') and is a "
                "streamer flashed on the GAP8? See the AI-deck setup section of the README.")
        self.sock.settimeout(timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        # NanoCockpit with "Use UDP for transmission" sends to the TCP socket's local port.
        try:
            self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp.bind(("0.0.0.0", self.sock.getsockname()[1]))
            self.udp.connect(self.sock.getpeername()[:2])
        except OSError:
            self.udp = None

    # -- transport ---------------------------------------------------------------------------

    def _recv_exact(self, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("AI-deck closed the connection")
            buf.extend(chunk)
        return bytes(buf)

    def _recv_packet(self) -> tuple[int, bytes]:
        """Next CPX packet as (function, payload), from TCP or (NanoCockpit only) UDP."""
        if self._pending is not None:
            packet, self._pending = self._pending, None
            return packet
        use_udp = self.udp is not None and self.protocol != "classic"
        ready, _, _ = select.select([self.sock] + ([self.udp] if use_udp else []), [], [], self.timeout)
        if not ready:
            raise TimeoutError(f"No data from the AI-deck for {self.timeout:.0f} s")
        if use_udp and self.udp in ready:
            dgram = self.udp.recv(65535)
            self.protocol = "nanocockpit"   # only NanoCockpit streams over UDP
            if len(dgram) >= 4:
                return dgram[3] & 0x3F, dgram[4:]
            return 0, b""
        length, _route, func = struct.unpack("<HBB", self._recv_exact(4))
        function = func & 0x3F
        if self.protocol == "auto":
            # Only the NanoCockpit streamer uses CPX function 0x06; the classic example uses APP.
            self.protocol = "nanocockpit" if function == NANOCOCKPIT_STREAMER_FUNCTION else "classic"
        return function, self._recv_exact(length if self.protocol == "nanocockpit" else length - 2)

    # -- frames ------------------------------------------------------------------------------

    def read(self):
        while True:
            if self.protocol == "auto":
                self._pending = self._recv_packet()   # the first packet decides the protocol
            frame = self._read_nanocockpit() if self.protocol == "nanocockpit" else self._read_classic()
            if frame is not None:
                self.timestamp = time.monotonic()
                if not self._announced:
                    print(f"AI-deck: {self.protocol} streamer at {self.host}, "
                          f"{frame.shape[1]}x{frame.shape[0]} px")
                    self._announced = True
                return frame

    def _read_classic(self):
        _function, header = self._recv_packet()
        if len(header) < 11 or header[0] != CPX_IMG_MAGIC:
            return None  # not the start of an image; keep scanning
        _magic, width, height, depth, fmt, size = struct.unpack("<BHHBBI", header[:11])
        data = bytearray()
        while len(data) < size:
            data.extend(self._recv_packet()[1])
        data = bytes(data[:size])
        if fmt == 0:
            return self._raw_to_bgr(data, width, height, max(depth, 1), cv2.COLOR_BayerBG2BGR)
        return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)

    def _read_nanocockpit(self):
        function, payload = self._recv_packet()
        if function != NANOCOCKPIT_STREAMER_FUNCTION or len(payload) < 12 or payload[0] != 0x10:
            return None  # wait for the start of a buffer
        buf_type, size, checksum = struct.unpack("<BII", payload[1:10])
        data = bytearray(payload[12:12 + size])
        while len(data) < size:
            function, payload = self._recv_packet()
            if function != NANOCOCKPIT_STREAMER_FUNCTION:
                continue
            if len(payload) < 4 or payload[0] != 0x11:
                return None  # a packet was lost (UDP) or the stream restarted; drop this buffer
            data.extend(payload[4:4 + size - len(data)])
        data = bytes(data)
        if checksum and binascii.crc32(data) != checksum:
            return None  # corrupted in transit
        if buf_type != 0x01 or len(data) < 8:
            return None  # not an image (e.g. an onboard inference result)
        version, width, height, bpp = struct.unpack("<BHHB", data[:6])
        if version != NANOCOCKPIT_METADATA_VERSION and not getattr(self, "_warned", False):
            print(f"Warning: NanoCockpit metadata version {version}; this code was verified "
                  f"with version {NANOCOCKPIT_METADATA_VERSION}. Images should still decode.")
            self._warned = True
        n = width * height * max(bpp, 1)
        if n == 0 or len(data) < n:
            return None
        self.metadata = _parse_metadata(data[:-n]) if version == NANOCOCKPIT_METADATA_VERSION else None
        # The pixels are the last width*height*bpp bytes, after the (version-dependent) metadata.
        return self._raw_to_bgr(data[-n:], width, height, max(bpp, 1), cv2.COLOR_BayerRG2BGR)

    def send_inference(self, x: float, y: float, z: float, phi: float,
                       metadata: dict | None = None, udp: bool = True) -> bool:
        """Sends a pose estimate to the GAP8 as NanoCockpit "offboard inference" (what
        aideck_cpx_streamer's StreamerClient.send_reply does). With the pulp-frontnet GAP8 app
        built for offboard inference, the GAP8 forwards it to the Crazyflie's follow-me controller.
        `metadata` = the frame's metadata: its STM32 timestamp lets the controller look up where
        the drone was when the frame was taken. A zero timestamp (no metadata) = "no estimate":
        the GAP8 does not forward it, and the controller times out into hover."""
        if self.protocol != "nanocockpit":
            return False
        meta = metadata or {}
        stm32_ts = meta.get("state", {}).get("timestamp", 0) if meta else 0
        packet = offboard_inference_packet(x, y, z, phi, stm32_ts, meta.get("frame_timestamp", 0),
                                           meta.get("frame_id", 0))
        try:
            if udp and self.udp is not None:
                self._udp_seq = (getattr(self, "_udp_seq", -1) + 1) % 65536
                self.udp.send(struct.pack("<H", self._udp_seq) + packet[2:])
            else:
                self.sock.sendall(packet)
            return True
        except OSError:
            return False

    def _raw_to_bgr(self, data: bytes, width: int, height: int, bpp: int, bayer_code: int):
        if len(data) < width * height * bpp:
            return None
        if bpp == 2:  # 10-bit samples in 16-bit words
            img = (np.frombuffer(data, "<u2", width * height) >> 2).astype(np.uint8)
        else:
            img = np.frombuffer(data, np.uint8, width * height)
        img = img.reshape(height, width)
        return cv2.cvtColor(img, bayer_code if self.color else cv2.COLOR_GRAY2BGR)

    def close(self):
        for s in (self.sock, self.udp):
            try:
                if s is not None:
                    s.close()
            except OSError:
                pass


def _parse_metadata(meta: bytes) -> dict | None:
    """NanoCockpit StreamerMetadata, version 10 (aideck_cpx_streamer/cpx/streamer.py), 148 bytes:
    frame id and GAP8 timestamps, the Crazyflie state forwarded over UART, the GAP8's inference."""
    if len(meta) < 148:
        return None
    version, w, h, bpp, fmt, frame_id, frame_ts, state_ts = struct.unpack_from("<BHHBBBII", meta, 0)
    st = struct.unpack_from("<I9hi3h", meta, 16)
    inf_ts, ix, iy, iz, iphi = struct.unpack_from("<I4f", meta, 128)
    return {
        "version": version, "frame_id": frame_id, "frame_timestamp": frame_ts,
        "state_timestamp": state_ts,
        "state": {"timestamp": st[0],                      # STM32 clock, ms
                  "x": st[1] / 1000, "y": st[2] / 1000, "z": st[3] / 1000,       # m
                  "vx": st[4] / 1000, "vy": st[5] / 1000, "vz": st[6] / 1000,    # m/s
                  "quat_compressed": st[10],
                  "rate_roll": st[11] / 1000, "rate_pitch": st[12] / 1000, "rate_yaw": st[13] / 1000},
        "inference": {"stm32_timestamp": inf_ts, "x": ix, "y": iy, "z": iz, "phi": iphi},
    }


def offboard_inference_packet(x: float, y: float, z: float, phi: float, stm32_timestamp: int,
                              frame_timestamp: int = 0, frame_id: int = 0) -> bytes:
    """One CPX/TCP packet carrying a NanoCockpit OffboardBuffer (stats + inference_stamped) to the
    GAP8, byte for byte as aideck_cpx_streamer's StreamerClient.send_buffer builds it:
      TCP header   <uint16 payload length><CPX header: dest GAP, src WIFI_HOST, last; fn STREAMER>
      payload      0x10 BUFFER_BEGIN, type 0xF0 INFERENCE, size u32, crc32 u32, 2 pad, buffer
      buffer       StreamerStats <IB> + InferenceStamped <I4f> = 25 bytes
    For UDP the first two bytes are a sequence number instead of the length."""
    buffer = struct.pack("<IB", frame_timestamp & 0xFFFFFFFF, frame_id & 0xFF) + \
        struct.pack("<I4f", stm32_timestamp & 0xFFFFFFFF, x, y, z, phi)
    payload = struct.pack("<BBII2x", 0x10, 0xF0, len(buffer), binascii.crc32(buffer)) + buffer
    route = 4 | (3 << 3) | (1 << 6)            # destination GAP, source WIFI_HOST, last packet
    return struct.pack("<HBB", len(payload), route, NANOCOCKPIT_STREAMER_FUNCTION) + payload


class LatestFrame(FrameSource):
    """Reads a live source on a background thread and keeps only the newest frame.

    Without this, frames queue up (in the TCP buffer or the camera driver) whenever detection is
    slower than the stream, and the follower would steer toward where the person *used* to be.
    """

    def __init__(self, source: FrameSource, timeout: float = 5.0):
        self.source = source
        self.timeout = timeout
        self._cond = threading.Condition()
        self._frame = None
        self._frame_time = 0.0
        self._frame_meta = None
        self._seq = self._last_seq = 0
        self._done = False
        self._error: Exception | None = None
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        try:
            while not self._stop:
                frame = self.source.read()
                with self._cond:
                    if frame is None:
                        break
                    self._frame, self._seq = frame, self._seq + 1
                    self._frame_time = self.source.timestamp
                    self._frame_meta = self.source.metadata
                    self._cond.notify_all()
        except Exception as e:  # surfaced to the caller on the next read()
            self._error = e
        with self._cond:
            self._done = True
            self._cond.notify_all()

    def read(self):
        with self._cond:
            if not self._cond.wait_for(lambda: self._seq != self._last_seq or self._done,
                                       self.timeout):
                raise TimeoutError(f"No frame received for {self.timeout:.0f} s")
            if self._seq == self._last_seq:  # stream ended
                if self._error and not self._stop:
                    raise self._error
                return None
            self.dropped += self._seq - self._last_seq - 1
            self._last_seq = self._seq
            self.timestamp = self._frame_time
            self.metadata = self._frame_meta
            return self._frame

    def send_inference(self, *args, **kwargs) -> bool:
        send = getattr(self.source, "send_inference", None)
        return bool(send and send(*args, **kwargs))
    def close(self):
        self._stop = True
        self._thread.join(timeout=1.0)        # webcam reads return quickly; let them finish first
        self.source.close()                   # unblocks a socket recv if still waiting
        self._thread.join(timeout=1.0)


# Image sizes each AI-deck streamer produces by default.
AIDECK_MODES = {
    "classic": (AIDECK_WIDTH, AIDECK_HEIGHT),   # wifi-img-streamer
    "nanocockpit": (160, 160),                  # NanoCockpit HALF format (default)
    "nanocockpit-full": (320, 320),             # NanoCockpit FULL format
}


def simulate_aideck(frame: np.ndarray, mode: str = "classic") -> np.ndarray:
    """Make a webcam frame look like an AI-deck image (grayscale, low resolution, same aspect
    ratio), so models and thresholds tuned on the laptop transfer to the drone."""
    w, h = AIDECK_MODES[mode]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    fh, fw = gray.shape
    if fw * h > fh * w:          # crop the frame's centre to the deck's aspect ratio
        cw = fh * w // h
        gray = gray[:, (fw - cw) // 2:(fw + cw) // 2]
    elif fw * h < fh * w:
        ch = fw * h // w
        gray = gray[(fh - ch) // 2:(fh + ch) // 2]
    gray = cv2.resize(gray, (w, h), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)


def open_source(spec: str, aideck_ip: str | None = None, aideck_port: int = 5000,
                aideck_color: bool = False, width: int | None = None,
                height: int | None = None) -> FrameSource:
    """'aideck' -> AI-deck stream, an integer -> webcam index, anything else -> file/folder path.
    With no `aideck_ip` the deck's usual addresses are tried (192.168.4.1, then aideck.local)."""
    if spec.lower() == "aideck":
        src: FrameSource = AIDeckSource(aideck_ip, aideck_port, color=aideck_color)
    elif spec.isdigit():
        src = WebcamSource(int(spec), width, height)
    else:
        src = FileSource(spec)
    return LatestFrame(src) if src.live else src
