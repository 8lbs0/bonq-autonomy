"""Aerial imagery for the operator page: framing, download (fake service), choosing a map, serving it."""

import io
import json
import math
import urllib.error
import urllib.request

import pytest

from bonq_autonomy import basemap, mission

JPEG = b"\xff\xd8\xff\xe0" + b"\x00" * 64 + b"\xff\xd9"


def test_bbox_around_adds_the_margin_in_metres():
    s, w, n, e = basemap.bbox_around([(32.78, -117.07), (32.781, -117.069)], margin_m=100)
    assert (32.78 - s) * basemap.M_PER_DEG_LAT == pytest.approx(100)
    assert (w + 117.07) * basemap.M_PER_DEG_LON * math.cos(math.radians(32.7805)) == pytest.approx(-100, rel=1e-3)
    assert n > 32.781 and e > -117.069
    with pytest.raises(ValueError):
        basemap.bbox_around([])


def test_image_size_keeps_the_degree_aspect_and_the_cap():
    b = (32.776, -117.074, 32.784, -117.066)                     # 0.008 x 0.008 deg
    w, h = basemap.image_size(b, m_per_px=0.3)
    assert w == h                                                # same aspect in degrees -> the service won't widen it
    assert w * 0.3 == pytest.approx(0.008 * basemap.M_PER_DEG_LON * math.cos(math.radians(32.78)), rel=0.01)
    w, h = basemap.image_size((32.70, -117.10, 32.72, -117.00), m_per_px=0.3)
    assert max(w, h) == basemap.MAX_PX and w / h == pytest.approx(5, rel=0.01)


class FakeService:
    """Stands in for urlopen: exportImage answers with an extent wider than asked, then the JPEG."""

    def __init__(self, extent, jpeg=JPEG):
        self.extent, self.jpeg, self.urls = extent, jpeg, []

    def __call__(self, req, timeout=None):
        url = req.full_url if hasattr(req, "full_url") else req
        self.urls.append(url)
        if "exportImage" in url:
            body = json.dumps({"href": "https://example.invalid/out.jpg", "width": 800, "height": 800,
                               "extent": {**self.extent, "spatialReference": {"wkid": 4326}}}).encode()
        else:
            body = self.jpeg
        return io.BytesIO(body)


def test_fetch_saves_the_bounds_the_service_reports(tmp_path, monkeypatch):
    fake = FakeService({"xmin": -117.0745, "ymin": 32.7760, "xmax": -117.0655, "ymax": 32.7840})
    monkeypatch.setattr(urllib.request, "urlopen", fake)
    info = basemap.fetch((32.777, -117.074, 32.783, -117.066), tmp_path / "field")
    assert (tmp_path / "field.jpg").read_bytes() == JPEG
    saved = json.loads((tmp_path / "field.json").read_text())
    assert saved["bounds"] == {"south": 32.776, "west": -117.0745, "north": 32.784, "east": -117.0655} == info["bounds"]
    assert "bboxSR=4326" in fake.urls[0] and "imageSR=4326" in fake.urls[0] and "f=json" in fake.urls[0]
    assert saved["credit"] == basemap.CREDIT


def test_fetch_refuses_bad_input_and_bad_answers(tmp_path, monkeypatch):
    with pytest.raises(ValueError, match="bad bounds"):
        basemap.fetch((32.78, -117.07, 32.77, -117.06), tmp_path / "x")          # south > north
    with pytest.raises(ValueError, match="too large"):
        basemap.fetch((32.0, -118.0, 33.0, -117.0), tmp_path / "x")
    monkeypatch.setattr(urllib.request, "urlopen", FakeService({"xmin": 0, "ymin": 0, "xmax": 1, "ymax": 1}, b"<html>"))
    with pytest.raises(RuntimeError, match="JPEG"):
        basemap.fetch((32.777, -117.074, 32.783, -117.066), tmp_path / "x")


def _map(d, name, bounds, fetched="2026-11-08T10:00:00"):
    (d / f"{name}.jpg").write_bytes(JPEG)
    (d / f"{name}.json").write_text(json.dumps({"image": f"{name}.jpg", "fetched": fetched, "credit": "c",
                                                "bounds": dict(zip(("south", "west", "north", "east"), bounds))}))


def test_find_picks_the_newest_map_containing_the_point(tmp_path):
    _map(tmp_path, "old", (32.77, -117.08, 32.79, -117.06), "2026-11-01T10:00:00")
    _map(tmp_path, "new", (32.77, -117.08, 32.79, -117.06), "2026-11-08T10:00:00")
    _map(tmp_path, "elsewhere", (40.0, -105.0, 40.1, -104.9))
    (tmp_path / "broken.json").write_text("{not json")
    _map(tmp_path, "noimage", (32.77, -117.08, 32.79, -117.06), "2026-11-09T10:00:00")
    (tmp_path / "noimage.jpg").unlink()
    assert basemap.find(tmp_path, (32.78, -117.07))["name"] == "new"
    assert basemap.find(tmp_path, (40.05, -104.95))["name"] == "elsewhere"
    assert basemap.find(tmp_path, (0.0, 0.0)) is None
    assert basemap.find(tmp_path / "missing", (32.78, -117.07)) is None


def test_mission_point_is_the_fence_centre(tmp_path):
    from pathlib import Path
    m = mission.load(Path(__file__).parent.parent / "missions" / "sim_payload.yaml")
    lat, lon = basemap.mission_point(m)
    assert 32.777 < lat < 32.783 and -117.074 < lon < -117.066


def test_operator_page_serves_only_known_maps(tmp_path):
    from bonq_autonomy.control import serve

    class Auto:          # just enough of Autonomy for the map routes
        mission = mission.from_dict({"fence": {"polygon": [[32.775, -117.075], [32.785, -117.075], [32.785, -117.065]]}})

    _map(tmp_path, "field", (32.77, -117.08, 32.79, -117.06))
    (tmp_path / "secret.txt").write_text("no")
    srv = serve(Auto(), host="127.0.0.1", port=0, maps_dir=str(tmp_path))
    base = f"http://127.0.0.1:{srv.server_address[1]}"

    def get(path):
        try:
            with urllib.request.urlopen(base + path) as r:
                return r.status, r.read(), r.headers
        except urllib.error.HTTPError as e:
            return e.code, b"", e.headers

    try:
        code, body, _ = get("/basemap")
        m = json.loads(body)["map"]
        assert code == 200 and m["url"].startswith("/basemap/field.jpg?v=") and m["bounds"]["south"] == 32.77
        assert json.loads(get("/basemap?lat=40&lon=-105")[1])["map"] is None
        code, body, headers = get("/basemap/field.jpg")
        assert code == 200 and body == JPEG and headers["Content-Type"] == "image/jpeg"
        for bad in ("/basemap/secret.jpg", "/basemap/..%2Fsecret.jpg", "/basemap/../field.jpg", "/basemap/nope.jpg"):
            assert get(bad)[0] == 404, bad
    finally:
        srv.shutdown()
