"""Mission editing from the operator page: coordinates typed or pasted as text, the competition-day
fields as a form, the rest of the mission file kept as it is.

    editable(m)            -> the form's current values (strings), from a loaded mission
    build(m, fields)       -> (new mission or None, {field: error}) - the form merged onto m
    parse_point(text)      -> (lat, lon) from decimal degrees, deg-min-sec or deg-decimal-min
    write_tmp / commit     -> save next to the old file, keeping the old one in .mission-backups/

Coordinates (one point per line, `#` starts a comment):
    32.781349, -117.068395            32.781349 -117.068395
    32°46'52.9"N 117°04'06.2"W        32 46 52.9 N, 117 4 6.2 W
    N32 46.881 W117 04.104            32°46.881'N 117°04.104'W
Without N/S/E/W letters the order is latitude, longitude and the signs give the hemisphere.
"""

from __future__ import annotations

import math
import os
import re
import shutil
from datetime import datetime
from pathlib import Path

import yaml

from . import mission as mission_mod

_HEMI = {"N": 1, "S": -1, "E": 1, "W": -1}
_TOKEN = re.compile(r"[NSEW]|[-+]?\d+(?:\.\d+)?")
_MARKS = re.compile(r"[°º˚′’'″”\"]")

# form field -> (path in the mission dict, kind)
FIELDS = {
    "kind": (("kind",), "choice"),
    "name": (("name",), "text"),
    "fence": (("fence", "polygon"), "points"),
    "fence_max_alt_m": (("fence", "max_alt_m"), "number"),
    "fence_action": (("fence", "action"), "choice"),
    "waypoints": (("waypoints",), "points"),
    "search_center": (("search", "center"), "point"),
    "takeoff_alt_m": (("takeoff_alt_m",), "number"),
    "cruise_alt_m": (("cruise_alt_m",), "number"),
    "cruise_speed_ms": (("cruise_speed_ms",), "number"),
    "search_alt_m": (("search", "alt_m"), "number"),
    "camera_pitch_deg": (("camera_pitch_deg",), "optional_number"),
    "drop_alt_m": (("payload", "drop_alt_m"), "number"),
    "strike_approach_alt_m": (("strike", "approach_alt_m"), "number"),
    "end": (("end",), "choice"),
}
CHOICES = {"kind": mission_mod.KINDS, "fence_action": ("RTL", "LAND"), "end": ("RTL", "LAND")}
MAX_POINTS = 200


# ---- coordinates -------------------------------------------------------------------------------

def _angle(nums: list[str], hemi: str | None, what: str) -> float:
    """[deg] / [deg, min] / [deg, min, sec] (strings, as typed) -> signed decimal degrees."""
    if not 1 <= len(nums) <= 3:
        raise ValueError(f"{what}: expected degrees, degrees minutes, or degrees minutes seconds")
    if any(n.startswith(("-", "+")) for n in nums[1:]):
        raise ValueError(f"{what}: only the degrees can carry a sign")
    negative = nums[0].startswith("-")
    if negative and hemi:
        raise ValueError(f"{what}: give either a minus sign or N/S/E/W, not both")
    vals = [abs(float(n)) for n in nums]
    if len(vals) > 1 and not vals[0].is_integer():
        raise ValueError(f"{what}: degrees must be whole when minutes follow")
    if len(vals) > 2 and not vals[1].is_integer():
        raise ValueError(f"{what}: minutes must be whole when seconds follow")
    for v, name in zip(vals[1:], ("minutes", "seconds")):
        if v >= 60:
            raise ValueError(f"{what}: {name} must be under 60")
    value = vals[0] + (vals[1] / 60 if len(vals) > 1 else 0) + (vals[2] / 3600 if len(vals) > 2 else 0)
    return -value if negative or (hemi and _HEMI[hemi] < 0) else value


def parse_point(text: str) -> tuple[float, float]:
    raw = text.strip()
    s = _MARKS.sub(" ", raw.upper()).replace(",", " ").replace(";", " ")
    if _TOKEN.sub("", s).strip():
        raise ValueError(f"can't read {raw!r} as a coordinate")
    tokens = _TOKEN.findall(s)
    if not tokens:
        raise ValueError("empty")
    letters = [t for t in tokens if t in _HEMI]
    if letters:
        if len(letters) != 2 or {letters[0] in "NS", letters[1] in "NS"} != {True, False}:
            raise ValueError("needs one of N/S and one of E/W")
        groups: list[list] = []
        if tokens[0] in _HEMI:                    # prefix style: N32 46.881 W117 04.104
            for t in tokens:
                if t in _HEMI:
                    groups.append([t, []])
                else:
                    groups[-1][1].append(t)
        else:                                     # suffix style: 32 46 52.9 N 117 4 6.2 W
            if tokens[-1] not in _HEMI:
                raise ValueError("put N/S/E/W after each number, or before each")
            cur: list[str] = []
            for t in tokens:
                if t in _HEMI:
                    groups.append([t, cur])
                    cur = []
                else:
                    cur.append(t)
        if any(not nums for _, nums in groups):
            raise ValueError("a N/S/E/W letter has no number with it")
        by = {("lat" if h in "NS" else "lon"): (h, nums) for h, nums in groups}
        lat = _angle(by["lat"][1], by["lat"][0], "latitude")
        lon = _angle(by["lon"][1], by["lon"][0], "longitude")
    else:
        if len(tokens) not in (2, 4, 6):
            raise ValueError("expected latitude and longitude, each as degrees, deg min, or deg min sec")
        half = len(tokens) // 2
        lat = _angle(tokens[:half], None, "latitude")
        lon = _angle(tokens[half:], None, "longitude")
        if abs(lat) > 90 >= abs(lon):
            raise ValueError("latitude over 90: put latitude first, then longitude")
    if abs(lat) > 90:
        raise ValueError(f"latitude {lat:.6f} is outside -90..90")
    if abs(lon) > 180:
        raise ValueError(f"longitude {lon:.6f} is outside -180..180")
    return round(lat, 8), round(lon, 8)


def parse_points(text: str) -> tuple[list[tuple[float, float]], list[str]]:
    """One point per line; blank lines and `#` comments are skipped. Returns (points, errors)."""
    points, errors = [], []
    for i, line in enumerate((text or "").splitlines(), 1):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        try:
            points.append(parse_point(line))
        except ValueError as e:
            errors.append(f"line {i}: {e}")
    if len(points) > MAX_POINTS:
        errors.append(f"at most {MAX_POINTS} points")
    return points, errors


def format_point(p) -> str:
    def f(v):
        return f"{v:.7f}".rstrip("0").rstrip(".")
    return f"{f(p[0])}, {f(p[1])}"


# ---- form <-> mission ----------------------------------------------------------------------------

def _get(d: dict, path):
    for k in path:
        d = d[k]
    return d


def _set(d: dict, path, value):
    for k in path[:-1]:
        d = d[k]
    d[path[-1]] = value


def editable(m) -> dict:
    """The form's values for mission m, as strings (numbers without trailing zeros)."""
    d = m.as_dict()
    out = {}
    for name, (path, kind) in FIELDS.items():
        v = _get(d, path)
        if kind == "points":
            out[name] = "\n".join(format_point(p) for p in v)
        elif kind == "point":
            out[name] = format_point(v) if v else ""
        elif kind in ("number", "optional_number"):
            out[name] = "" if v is None else (f"{v:g}" if isinstance(v, float) else str(v))
        else:
            out[name] = "" if v is None else str(v)
    return out


def _plain(x):
    if isinstance(x, dict):
        return {k: _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    return x


def to_dict(m) -> dict:
    """The mission as the dict a mission file holds. Servo-only payload keys are left out unless the
    method is servo: mission.from_dict refuses them otherwise."""
    d = _plain(m.as_dict())
    if d["payload"]["method"] != "servo":
        for k in mission_mod.SERVO_ONLY_KEYS:
            d["payload"].pop(k, None)
    return d


def build(m, fields: dict):
    """Merge the form onto mission m. Returns (new mission, {}) or (None, {field: error})."""
    d = to_dict(m)
    errors: dict[str, str] = {}
    for name, (path, kind) in FIELDS.items():
        if name not in fields:
            continue
        raw = fields[name]
        raw = "" if raw is None else str(raw)
        try:
            if kind == "points":
                pts, errs = parse_points(raw)
                if errs:
                    raise ValueError("; ".join(errs))
                value = [list(p) for p in pts]
            elif kind == "point":
                pts, errs = parse_points(raw)
                if errs:
                    raise ValueError("; ".join(errs))
                if len(pts) > 1:
                    raise ValueError("one point only")
                value = list(pts[0]) if pts else None
            elif kind in ("number", "optional_number"):
                if not raw.strip():
                    if kind == "optional_number":
                        value = None
                    else:
                        raise ValueError("required")
                else:
                    value = float(raw)
                    if not math.isfinite(value):
                        raise ValueError("must be a number")
            elif kind == "choice":
                value = raw.strip().lower() if name == "kind" else raw.strip().upper()
                if value not in CHOICES[name]:
                    raise ValueError(f"one of {', '.join(CHOICES[name])}")
            else:
                value = raw.strip()[:80]
        except ValueError as e:
            msg = str(e)
            errors[name] = "must be a number" if msg.startswith("could not convert") else msg
            continue
        _set(d, path, value)
    if errors:
        return None, errors
    try:
        return mission_mod.from_dict(d), {}
    except ValueError as e:
        return None, {"_mission": str(e)}


def preview(m) -> dict:
    """What the map draws for a draft mission."""
    return {"fence": m.fence.polygon, "route": m.route(),
            "search": m.search_points() if m.needs_target and m.search.center else [],
            "search_center": m.search.center if m.needs_target else None}


# ---- saving ------------------------------------------------------------------------------------

def to_yaml(m, when: datetime | None = None) -> str:
    when = when or datetime.now()
    head = (f"# Saved by the operator page mission editor, {when:%Y-%m-%d %H:%M:%S}.\n"
            "# Comments from the previous version are in .mission-backups/ next to this file.\n")
    return head + yaml.safe_dump(to_dict(m), sort_keys=False, default_flow_style=None, width=100)


def write_tmp(path: str | Path, m) -> Path:
    p = Path(path)
    tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(to_yaml(m), encoding="utf-8")
    if mission_mod.load(tmp) != m:          # never put a file in place that doesn't load back the same
        tmp.unlink()
        raise ValueError("the saved file would not load back as the same mission")
    return tmp


def commit(path: str | Path, tmp: Path, when: datetime | None = None) -> Path | None:
    """Keep the current file in .mission-backups/, then move the new one into place."""
    p = Path(path)
    backup = None
    if p.exists():
        bdir = p.parent / ".mission-backups"
        bdir.mkdir(exist_ok=True)
        backup = bdir / f"{p.stem}-{(when or datetime.now()):%Y%m%d-%H%M%S}{p.suffix}"
        shutil.copy2(p, backup)
    os.replace(tmp, p)
    return backup
