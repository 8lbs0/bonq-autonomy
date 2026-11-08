"""The UDP detection format is the only coupling between bonq-vision and bonq-autonomy. These run
bonq-vision's real publisher (and its detectors / camera wrapper where it matters) and parse the
result with our parser or our real UDP receiver.

bonq-vision is found installed, or checked out next to this repo (C:/BONQ/bonq-vision). If the
checkout is there but won't import (e.g. OpenCV missing), the tests fail instead of skipping: a
silent skip is how the contract would drift unnoticed."""

import math
import socket
import sys
import time
from pathlib import Path

import pytest

sibling = Path(__file__).resolve().parents[2] / "bonq-vision"
if sibling.is_dir():
    sys.path.insert(0, str(sibling))
    from bonq_vision import camera, cli, redcircle, synth          # noqa: E402  (must import: see above)
    from bonq_vision.detector import Detection                     # noqa: E402
else:
    cli = pytest.importorskip("bonq_vision.cli")
    camera = pytest.importorskip("bonq_vision.camera")
    redcircle = pytest.importorskip("bonq_vision.redcircle")
    synth = pytest.importorskip("bonq_vision.synth")
    Detection = pytest.importorskip("bonq_vision.detector").Detection

import numpy as np  # noqa: E402

from bonq_autonomy.vision import CANDIDATE_LABELS, CONFIRMED_LABELS, UdpVision, parse  # noqa: E402

HFOV = 102


def _roundtrip(hfov, dets, img=None, t=123.25, seq=9):
    img = img if img is not None else np.zeros((720, 1280, 3), np.uint8)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx:
        rx.bind(("127.0.0.1", 0))
        rx.settimeout(2)
        pub = cli._Publisher(f"127.0.0.1:{rx.getsockname()[1]}", hfov=hfov)
        pub.send(t, seq, img, dets, 5.0)
        return parse(rx.recvfrom(65535)[0])


def test_bonq_vision_datagram_parses():
    img, (tx, ty) = synth.scene(target_px=40, seed=1)
    det = redcircle.RedCircleDetector(hfov_deg=HFOV)
    frame = _roundtrip(HFOV, det(img), img)
    assert (frame.t, frame.seq, frame.width, frame.height) == (123.25, 9, 1280, 720)
    assert frame.f_px == pytest.approx(640 / 1.2348971565350515, rel=1e-3)   # (w/2) / tan(51 deg)
    s = frame.sightings[0]
    assert s.confirmed and s.label == "red_circle"
    # bearing points at the target's pixel
    assert frame.f_px * math.tan(math.radians(s.bearing[0])) == pytest.approx(tx - 640, abs=2)


def test_red_circle_labels_are_the_ones_autonomy_acts_on():
    names = redcircle.RedCircleDetector.names
    assert names[redcircle.CONFIRMED] in CONFIRMED_LABELS
    assert names[redcircle.CANDIDATE] in CANDIDATE_LABELS


def test_trained_model_class_name_is_accepted(tmp_path):
    """A YOLO model trained on bonq-vision's synthetic set reports its class name as the label;
    autonomy drops any label it doesn't know, so the dataset's name must be one it accepts."""
    data = synth.make_dataset(tmp_path / "ds", n=2)
    names = (data / "data.yaml").read_text().split("names:", 1)[1]
    assert "red_circle" in names and "red_circle" in CONFIRMED_LABELS


def test_yolo_detection_gets_a_bearing_from_the_publisher():
    """YOLO detections carry only a box: the publisher adds bearing_deg / diameter_px."""
    d = Detection(700.0, 400.0, 740.0, 440.0, 0.9, 0, "red_circle")      # centre (720, 420)
    frame = _roundtrip(HFOV, [d])
    s = frame.sightings[0]
    assert s.confirmed and s.diameter_px == pytest.approx(40)
    assert frame.f_px * math.tan(math.radians(s.bearing[0])) == pytest.approx(720 - 640, abs=0.5)
    assert frame.f_px * math.tan(math.radians(s.bearing[1])) == pytest.approx(420 - 360, abs=0.5)


def test_unknown_yolo_labels_are_ignored():
    """A stock COCO model's labels (desk tests) never become sightings."""
    frame = _roundtrip(HFOV, [Detection(0, 0, 50, 50, 0.9, 0, "person")])
    assert frame.sightings == ()


def test_no_hfov_means_no_bearings():
    """Without --hfov: f_px null and nothing locatable (autonomy's PREFLIGHT refuses such a feed)."""
    img, _ = synth.scene(target_px=40, seed=1)
    frame = _roundtrip(None, redcircle.RedCircleDetector(hfov_deg=None)(img), img)
    assert frame.f_px is None and frame.sightings == ()


def test_empty_frame_still_arrives():
    """A frame with no detections is still sent: silence would mean vision is down."""
    frame = _roundtrip(HFOV, [])
    assert frame.sightings == () and frame.seq == 9 and frame.f_px is not None


def test_rotate_180_flips_bearings(tmp_path):
    """--rotate 180 turns the image before detection, so a target right / below centre in the
    raw (upside-down) image comes out left / above it."""
    img, (tx, ty) = synth.scene(target_px=50, seed=2)
    path = tmp_path / "scene.png"
    assert synth.cv2.imwrite(str(path), img)
    det = redcircle.RedCircleDetector(hfov_deg=HFOV)
    straight, flipped = camera.open_camera(str(path)), camera.open_camera(str(path), rotate=180)
    try:
        a = _roundtrip(HFOV, det(straight.read()), img).sightings[0].bearing
        b = _roundtrip(HFOV, det(flipped.read()), img).sightings[0].bearing
    finally:
        straight.close()
        flipped.close()
    assert b[0] == pytest.approx(-a[0], abs=0.3) and b[1] == pytest.approx(-a[1], abs=0.3)


def test_real_udp_path():
    """Publisher -> socket -> autonomy's UdpVision receiver thread, on the shared monotonic clock."""
    rx = UdpVision(port=0)
    try:
        img, _ = synth.scene(target_px=40, seed=1)
        det = redcircle.RedCircleDetector(hfov_deg=HFOV)
        pub = cli._Publisher(f"127.0.0.1:{rx.port}", hfov=HFOV)
        t_cap = time.monotonic()
        pub.send(t_cap, 1, img, det(img), det.last_ms)
        deadline = time.monotonic() + 2
        while rx.latest() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        f = rx.latest()
        assert f is not None and f.t == pytest.approx(t_cap, abs=1e-3) and f.sightings[0].confirmed
        assert rx.bad_packets == 0 and rx.clock_errors == 0
    finally:
        rx.close()
