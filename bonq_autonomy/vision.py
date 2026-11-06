"""Detections from the vision process (bonq-vision), received as one UDP JSON datagram per frame.

Wire format, version 1 (bonq-vision `run --publish 127.0.0.1:14600`):

    {"v": 1, "t_mono": 1234.567,      # time.monotonic() when the frame was captured (same clock here)
     "seq": 812, "w": 1280, "h": 720,
     "f_px": 518.3,                   # focal length in px (null if the camera HFOV is unknown)
     "infer_ms": 14.0,
     "detections": [{"label": "red_circle", "class_id": 0, "score": 0.93, "box": [x1, y1, x2, y2],
                     "diameter_px": 31.5, "bearing_deg": [4.1, 17.9], "range_m": 16.5}, ...]}

A datagram is sent for every processed frame, detections or not, so silence means vision is down.
Detections without `bearing_deg` (no HFOV configured) can't be located and are dropped - and a feed
with `f_px: null` fails PREFLIGHT, so that can't go unnoticed. Anything malformed (not an object,
non-finite numbers, a capture time from the future) is counted and ignored; the receiver never dies.
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from dataclasses import dataclass

CONFIRMED_LABELS = {"red_circle"}
CANDIDATE_LABELS = {"red_candidate"}


@dataclass(frozen=True)
class Sighting:
    label: str
    confirmed: bool              # shape verified (red_circle) vs "small red blob" (red_candidate)
    score: float
    bearing: tuple[float, float]  # degrees right / down of the image centre
    diameter_px: float


@dataclass(frozen=True)
class VisionFrame:
    t: float                     # capture time, time.monotonic()
    seq: int
    width: int
    height: int
    f_px: float | None
    sightings: tuple[Sighting, ...]


def _finite(x) -> float:
    v = float(x)
    if not math.isfinite(v):
        raise ValueError(f"non-finite number {x!r}")
    return v


def parse(data: bytes) -> VisionFrame:
    """Decode one datagram. Raises ValueError on anything malformed."""
    try:
        d = json.loads(data)
        if not isinstance(d, dict):
            raise ValueError(f"not a JSON object: {type(d).__name__}")
        if d.get("v") != 1:
            raise ValueError(f"unsupported version {d.get('v')!r}")
        dets = d.get("detections") or []
        if not isinstance(dets, list):
            raise ValueError("detections is not a list")
        sightings = []
        for det in dets:
            if not isinstance(det, dict):
                raise ValueError("a detection is not an object")
            label = str(det.get("label", ""))
            b = det.get("bearing_deg")
            if label not in CONFIRMED_LABELS | CANDIDATE_LABELS or not b:
                continue
            if not isinstance(b, (list, tuple)) or len(b) != 2:
                raise ValueError(f"bearing_deg must be [right, down], got {b!r}")
            bx, by = _finite(b[0]), _finite(b[1])
            if not (-90 < bx < 90 and -90 < by < 90):
                raise ValueError(f"bearing_deg out of range: {b!r}")
            diameter = _finite(det.get("diameter_px", 0.0))
            sightings.append(Sighting(label, label in CONFIRMED_LABELS, _finite(det.get("score", 0.0)),
                                      (bx, by), max(diameter, 0.0)))
        sightings.sort(key=lambda s: (not s.confirmed, -s.score))
        f_px = d.get("f_px")
        f_px = _finite(f_px) if f_px is not None else None
        if f_px is not None and f_px <= 0:
            raise ValueError(f"f_px must be positive, got {f_px}")
        w, h = int(d["w"]), int(d["h"])
        if w <= 0 or h <= 0:
            raise ValueError(f"bad frame size {w}x{h}")
        return VisionFrame(_finite(d["t_mono"]), int(d["seq"]), w, h, f_px, tuple(sightings))
    except ValueError as e:
        raise ValueError(f"bad vision packet: {e}") from None
    except (KeyError, TypeError, IndexError, AttributeError, OverflowError, RecursionError) as e:
        raise ValueError(f"bad vision packet: {e!r}") from None


class VisionSource:
    def latest(self) -> VisionFrame | None:
        raise NotImplementedError

    def close(self) -> None:
        pass


class UdpVision(VisionSource):
    def __init__(self, host: str = "127.0.0.1", port: int = 14600):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.bad_packets = 0
        self.clock_errors = 0        # capture times in the future: sender on another clock
        self.socket_errors = 0
        self.frames = 0
        self._latest: VisionFrame | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="vision-rx")
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                data, _ = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:  # e.g. WSAECONNRESET on Windows: transient for UDP, keep listening
                if self._stop.is_set():
                    break
                self.socket_errors += 1
                time.sleep(0.05)
                continue
            try:
                frame = parse(data)
            except Exception:  # noqa: BLE001 - one bad datagram must never stop the receiver
                self.bad_packets += 1
                continue
            if frame.t > time.monotonic() + 1.0:
                # t_mono is the sender's monotonic clock: only meaningful on the same machine. A
                # frame "from the future" would never look stale, so it is refused.
                self.clock_errors += 1
                continue
            if self._latest is None or frame.seq != self._latest.seq:
                self._latest = frame
                self.frames += 1

    def latest(self) -> VisionFrame | None:
        return self._latest

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        self.sock.close()


def vision_age(src: VisionSource, now: float | None = None) -> float:
    f = src.latest()
    return (now if now is not None else time.monotonic()) - f.t if f else float("inf")
