"""The UDP detection format is the only coupling between bonq-vision and bonq-autonomy. This runs
bonq-vision's real publisher + red-circle detector on a synthetic scene and parses the datagram
with our parser. Skipped unless bonq-vision is importable (installed, or checked out next to this
repo as C:/BONQ/bonq-vision)."""

import math
import socket
import sys
from pathlib import Path

import pytest

sibling = Path(__file__).resolve().parents[2] / "bonq-vision"
if sibling.is_dir():
    sys.path.insert(0, str(sibling))
cli = pytest.importorskip("bonq_vision.cli")
redcircle = pytest.importorskip("bonq_vision.redcircle")
synth = pytest.importorskip("bonq_vision.synth")

from bonq_autonomy.vision import parse  # noqa: E402


def test_bonq_vision_datagram_parses():
    img, (tx, ty) = synth.scene(target_px=40, seed=1)
    det = redcircle.RedCircleDetector(hfov_deg=102)
    dets = det(img)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx:
        rx.bind(("127.0.0.1", 0))
        rx.settimeout(2)
        pub = cli._Publisher(f"127.0.0.1:{rx.getsockname()[1]}", hfov=102)
        pub.send(123.25, 9, img, dets, det.last_ms)
        frame = parse(rx.recvfrom(65535)[0])
    assert (frame.t, frame.seq, frame.width, frame.height) == (123.25, 9, 1280, 720)
    assert frame.f_px == pytest.approx(640 / 1.2348971565350515, rel=1e-3)   # (w/2) / tan(51 deg)
    s = frame.sightings[0]
    assert s.confirmed and s.label == "red_circle"
    # bearing points at the target's pixel
    assert frame.f_px * math.tan(math.radians(s.bearing[0])) == pytest.approx(tx - 640, abs=2)
