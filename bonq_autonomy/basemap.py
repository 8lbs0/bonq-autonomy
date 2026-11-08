"""Aerial imagery under the operator page's map, downloaded before the trip (the field may have no
internet). One image per field, in plain latitude / longitude (EPSG:4326), with its true bounds:

    bonq-auto basemap --mission missions/field.yaml        ->  data/maps/field.jpg + field.json
    scp data/maps/field.* lb@bonq.local:~/bonq-autonomy/data/maps/

Source: USGS NAIP Plus (The National Map): NAIP aerial photography plus higher-resolution
orthoimagery where available, about 0.3-1 m per pixel, contiguous US only. Public domain; credit
"USGS, USDA, The National Map". Alignment is typically within a few metres: good for checking that
the fence sits on the field, not for placing a target.

On a field of a few hundred metres a north-up lat/lon image drawn between its corners matches the
page's local-metres map to well under a metre, so no projection work is needed.
"""

from __future__ import annotations

import json
import math
import re
import urllib.parse
import urllib.request
from datetime import datetime
from pathlib import Path

SERVICE = "https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPPlus/ImageServer"
SOURCE = "USGS NAIP Plus (The National Map)"
CREDIT = "Imagery: USGS, USDA, The National Map"
MAX_PX = 4000                   # the service's exportImage limit
TARGET_M_PER_PX = 0.3
NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,80}$")
M_PER_DEG_LAT = 110_540.0
M_PER_DEG_LON = 111_320.0       # times cos(latitude)


def bbox_around(points, margin_m: float = 100.0) -> tuple[float, float, float, float]:
    """(south, west, north, east) around the points, grown by margin_m on every side."""
    if not points:
        raise ValueError("no points to frame")
    lats = [p[0] for p in points]
    lons = [p[1] for p in points]
    lat0 = (min(lats) + max(lats)) / 2
    dlat = margin_m / M_PER_DEG_LAT
    dlon = margin_m / (M_PER_DEG_LON * math.cos(math.radians(lat0)))
    return min(lats) - dlat, min(lons) - dlon, max(lats) + dlat, max(lons) + dlon


def image_size(bounds, m_per_px: float = TARGET_M_PER_PX, max_px: int = MAX_PX) -> tuple[int, int]:
    """Pixel size whose aspect equals the bbox's aspect *in degrees* (so the service doesn't widen
    the extent), at about m_per_px on the ground across the image, capped at max_px."""
    s, w, n, e = bounds
    width_m = (e - w) * M_PER_DEG_LON * math.cos(math.radians((s + n) / 2))
    px_w = max(1.0, width_m / m_per_px)
    px_h = px_w * (n - s) / (e - w)
    scale = min(1.0, max_px / max(px_w, px_h))
    return max(1, round(px_w * scale)), max(1, round(px_h * scale))


def _get_json(url: str, timeout: float) -> dict:
    req = urllib.request.Request(url, headers={"User-Agent": "bonq-autonomy basemap"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def fetch(bounds, out: str | Path, m_per_px: float = TARGET_M_PER_PX, timeout: float = 90.0) -> dict:
    """Download imagery for bounds (south, west, north, east) to <out>.jpg + <out>.json. The bounds
    saved are the ones the service reports for the image, not the ones asked for."""
    s, w, n, e = bounds
    if not (-90 <= s < n <= 90 and -180 <= w < e <= 180):
        raise ValueError(f"bad bounds {bounds}")
    if (n - s) > 0.2 or (e - w) > 0.2:
        raise ValueError("area too large (over ~20 km): pick the field, not the region")
    width, height = image_size(bounds, m_per_px)
    q = urllib.parse.urlencode({"bbox": f"{w},{s},{e},{n}", "bboxSR": 4326, "imageSR": 4326,
                                "size": f"{width},{height}", "format": "jpg", "f": "json"})
    meta = _get_json(f"{SERVICE}/exportImage?{q}", timeout)
    if "error" in meta or "href" not in meta:
        raise RuntimeError(f"imagery service: {meta.get('error', meta)}")
    ext = meta["extent"]
    req = urllib.request.Request(meta["href"], headers={"User-Agent": "bonq-autonomy basemap"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        jpg = r.read()
    if jpg[:2] != b"\xff\xd8":
        raise RuntimeError("the imagery service did not return a JPEG")
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.with_suffix(".jpg").write_bytes(jpg)
    info = {"image": out.with_suffix(".jpg").name,
            "bounds": {"south": ext["ymin"], "west": ext["xmin"], "north": ext["ymax"], "east": ext["xmax"]},
            "width": meta.get("width", width), "height": meta.get("height", height),
            "source": SOURCE, "credit": CREDIT, "service": SERVICE,
            "fetched": datetime.now().isoformat(timespec="seconds")}
    out.with_suffix(".json").write_text(json.dumps(info, indent=1))
    return info


def load(json_path: str | Path) -> dict | None:
    """A map's metadata, or None if it is incomplete (missing image, bad bounds, bad name)."""
    p = Path(json_path)
    try:
        info = json.loads(p.read_text())
        b = info["bounds"]
        s, w, n, e = (float(b[k]) for k in ("south", "west", "north", "east"))
        img = p.parent / info["image"]
        if not (NAME_RE.match(info["image"]) and img.is_file() and s < n and w < e):
            return None
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return {**info, "name": p.stem, "path": img, "mtime": int(img.stat().st_mtime),
            "bounds": {"south": s, "west": w, "north": n, "east": e}}


def find(maps_dir: str | Path, point) -> dict | None:
    """The map in maps_dir that contains point (lat, lon); the newest one if several do."""
    d = Path(maps_dir)
    if point is None or not d.is_dir():
        return None
    best = None
    for jp in sorted(d.glob("*.json")):
        info = load(jp)
        if not info:
            continue
        b = info["bounds"]
        if b["south"] <= point[0] <= b["north"] and b["west"] <= point[1] <= b["east"]:
            if best is None or info.get("fetched", "") > best.get("fetched", ""):
                best = info
    return best


def mission_point(m) -> tuple[float, float] | None:
    """Where a mission is: its fence's centre, else its first route point, else the sim home."""
    if m.fence.polygon:
        poly = m.fence.polygon
        return sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly)
    route = m.route()
    if route:
        return route[0]
    return m.sim.home
