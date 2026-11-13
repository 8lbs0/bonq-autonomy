"""Mission description (YAML) and the checks that must pass before it is allowed to fly.

    kind: waypoints | payload | strike
      waypoints  fly the course, then come home
      payload    fly to the search area, find the target, drop the payload over it, come home
      strike     fly to the search area, find the target, descend onto it

See missions/*.yaml for complete examples. Every field has a default except the coordinates and,
for payload / strike missions, camera_pitch_deg (the measured camera mount angle). Values are
type-checked on load: a quoted number or a misspelt key is an error, not a surprise in flight.
"""

from __future__ import annotations

import math
import typing
from dataclasses import MISSING, asdict, dataclass, field, fields, is_dataclass
from pathlib import Path

import yaml

from . import geo

KINDS = ("waypoints", "payload", "strike")
RELEASE_METHODS = ("gripper", "servo")
SERVO_ONLY_KEYS = ("servo", "release_pwm", "hold_pwm")
# Below this the approach stand-off (approach_alt / tan(pitch)) gets long - 2.7x the altitude at 20 deg,
# 11x at 5 deg - and at 0 (a forward camera) there is no ground point to aim at at all.
MIN_CAMERA_PITCH_DEG = 20.0
LatLon = tuple[float, float]


@dataclass
class Search:
    center: LatLon | None = None      # approximate target location given before the flight
    alt_m: float = 30.0
    spin_rate_dps: float = 20.0       # yaw rate while scanning a full circle from a search point
    relocate_m: float = 25.0          # nothing after a full turn -> try points on a ring this far out
    max_relocations: int = 4
    max_target_dist_m: float = 120.0  # ignore "targets" projected further than this from `center`
    candidate_hits: int = 3           # small-blob sightings that must agree before closing in on them
    timeout_s: float = 300.0          # total time searching before giving up and coming home


@dataclass
class Target:
    diameter_m: float = 1.0
    confirm_hits: int = 5             # confirmed sightings needed within window_s ...
    window_s: float = 3.0
    max_spread_m: float = 4.0         # ... whose ground positions agree to within this radius
    approach_alt_m: float = 20.0      # altitude for closing in on a sighting
    size_tolerance: float = 1.8       # measured / expected apparent size must be within 1/x .. x
    lost_timeout_s: float = 8.0       # no sighting for this long while identifying -> back to search
    track_radius_m: float = 15.0      # while identifying, candidates further than this from the estimate are ignored
    rule_out_radius_m: float = 10.0   # a spot inspected up close without a confirmation: ignore candidates within this
    inspect_s: float = 15.0           # up close this long with no confirmed sighting -> rule the spot out
    max_vision_age_s: float = 0.5     # ignore frames older than this


@dataclass
class Payload:
    drop_alt_m: float = 10.0
    # gripper: MAV_CMD_DO_GRIPPER - the FC output has SERVOn_FUNCTION = 28 and GRIP_ENABLE = 1, the
    #          release / hold PWMs are the FC's GRIP_RELEASE / GRIP_GRAB (params/bonq_fc.param).
    # servo:   MAV_CMD_DO_SET_SERVO on `servo` with release_pwm / hold_pwm - needs SERVOn_FUNCTION = 0;
    #          ArduPilot refuses it on an output assigned to the gripper.
    method: str = "gripper"
    servo: int = 9                    # FC output channel, servo method only
    release_pwm: int = 1900           # servo method only
    hold_pwm: int = 1100              # servo method only
    arrive_tol_m: float = 1.5
    settle_s: float = 2.0             # hold steady over the target this long before releasing
    release_attempts: int = 3         # release command re-sent this many times before giving up


@dataclass
class Strike:
    approach_alt_m: float = 10.0      # line up over the target here, then LAND descends onto it
    arrive_tol_m: float = 1.0


@dataclass
class Failsafe:
    link_timeout_s: float = 3.0       # no FC heartbeat this long -> failsafe
    vision_timeout_s: float = 5.0     # no vision frames this long during search / ID -> come home
    # Battery. battery_pct is only right if BATT_CAPACITY matches the pack, and ArduPilot reports 100%
    # at boot whatever the charge - so voltage is checked too (per cell, needs BATT_MONITOR).
    min_battery_pct: float = 30.0     # in flight; RTL at 25% would land below the DR-02 25% reserve
    cells: int = 6
    min_cell_v: float = 3.4           # in flight, sustained for low_voltage_s (sag on a climb doesn't count)
    low_voltage_s: float = 3.0
    preflight_min_cell_v: float = 3.95  # resting voltage before takeoff: refuses a half-charged pack
    min_sats: int = 8
    max_gps_jump_m: float = 10.0      # raw GNSS moved this much more between fixes than its velocity explains = bad data
    gnss_bad_s: float = 1.5           # no 3D fix / too few satellites / EKF glitch flag held this long -> gps_action
    action: str = "RTL"               # RTL or LAND
    gps_action: str = "LAND"          # GNSS untrustworthy: RTL needs GNSS, so land in place


@dataclass
class Fence:
    polygon: list[LatLon] = field(default_factory=list)  # inclusion polygon, >= 3 vertices
    max_alt_m: float = 100.0
    action: str = "RTL"               # what the FC's own fence does on breach: RTL or LAND
    upload: bool = True               # also program it into ArduPilot (FENCE_*), not just check it here


@dataclass
class Sim:
    """Only used by `bonq-auto sim`: where the simulated aircraft starts and what is on the field."""
    home: LatLon | None = None
    target: LatLon | None = None      # default: search.center
    decoys: list[LatLon] = field(default_factory=list)


@dataclass
class Mission:
    kind: str = "waypoints"
    name: str = ""
    takeoff_alt_m: float = 15.0
    cruise_alt_m: float = 30.0
    cruise_speed_ms: float = 8.0
    hover_s: float = 3.0              # settle after takeoff before setting off
    preflight_timeout_s: float = 60.0 # checks still failing after this long -> back to IDLE
    waypoints: list[LatLon] = field(default_factory=list)
    # Camera mount, degrees below the nose (90 = straight down). No default: a wrong value moves every
    # target fix (45 configured on a nadir camera = 30 m off at 30 m AGL), so measure it on the airframe.
    camera_pitch_deg: float | None = None
    end: str = "RTL"                  # after waypoints / payload: RTL or LAND
    search: Search = field(default_factory=Search)
    target: Target = field(default_factory=Target)
    payload: Payload = field(default_factory=Payload)
    strike: Strike = field(default_factory=Strike)
    failsafe: Failsafe = field(default_factory=Failsafe)
    fence: Fence = field(default_factory=Fence)
    sim: Sim = field(default_factory=Sim)

    @property
    def needs_target(self) -> bool:
        return self.kind in ("payload", "strike")

    def route(self) -> list[LatLon]:
        """Points flown in AUTO: the course, then (target missions) the search centre."""
        pts = list(self.waypoints)
        if self.needs_target and self.search.center:
            pts.append(self.search.center)
        return pts

    def search_points(self) -> list[LatLon]:
        """Search centre, then evenly spaced points on a ring around it."""
        c = self.search.center
        n = self.search.max_relocations
        ring = [geo.offset(c[0], c[1], self.search.relocate_m * math.cos(2 * math.pi * i / n),
                           self.search.relocate_m * math.sin(2 * math.pi * i / n)) for i in range(n)]
        return [c] + ring

    def problems(self) -> list[str]:
        """Everything wrong with this mission. Empty list = OK to fly."""
        p = []
        if self.kind not in KINDS:
            p.append(f"kind must be one of {KINDS}, got {self.kind!r}")
        if self.kind == "waypoints" and not self.waypoints:
            p.append("a waypoints mission needs at least one waypoint")
        if self.needs_target and not self.search.center:
            p.append(f"a {self.kind} mission needs search.center")
        for name, v in (("end", self.end), ("failsafe.action", self.failsafe.action),
                        ("failsafe.gps_action", self.failsafe.gps_action), ("fence.action", self.fence.action)):
            if v not in ("RTL", "LAND"):
                p.append(f"{name} must be RTL or LAND, got {v!r}")
        for name, pt in [(f"waypoint {i}", w) for i, w in enumerate(self.waypoints)] + \
                        ([("search.center", self.search.center)] if self.search.center else []):
            if not (-90 <= pt[0] <= 90 and -180 <= pt[1] <= 180) or (pt[0] == 0 and pt[1] == 0):
                p.append(f"{name} {pt} is not a valid lat/lon")
        alts = {"takeoff_alt_m": self.takeoff_alt_m, "cruise_alt_m": self.cruise_alt_m}
        if self.needs_target:
            alts |= {"search.alt_m": self.search.alt_m, "target.approach_alt_m": self.target.approach_alt_m}
        if self.kind == "payload":
            alts["payload.drop_alt_m"] = self.payload.drop_alt_m
        if self.kind == "strike":
            alts["strike.approach_alt_m"] = self.strike.approach_alt_m
        for name, a in alts.items():
            if not 2 <= a <= self.fence.max_alt_m:
                p.append(f"{name} = {a} m must be between 2 m and fence.max_alt_m ({self.fence.max_alt_m} m)")
        if self.camera_pitch_deg is None:
            if self.needs_target:
                p.append("camera_pitch_deg is not set: measure the camera mount on the airframe "
                         "(degrees below the nose, 90 = straight down)")
        elif not 0 <= self.camera_pitch_deg <= 90:
            p.append("camera_pitch_deg must be 0 (forward) .. 90 (straight down)")
        elif self.needs_target and self.camera_pitch_deg < MIN_CAMERA_PITCH_DEG:
            p.append(f"camera_pitch_deg = {self.camera_pitch_deg} is too shallow to approach a target "
                     f"(at least {MIN_CAMERA_PITCH_DEG:.0f} deg below the nose; the stand-off is "
                     "approach_alt_m / tan(pitch))")
        if self.payload.method not in RELEASE_METHODS:
            p.append(f"payload.method must be one of {RELEASE_METHODS}, got {self.payload.method!r}")
        positive = {"cruise_speed_ms": self.cruise_speed_ms, "search.spin_rate_dps": self.search.spin_rate_dps,
                    "search.timeout_s": self.search.timeout_s, "search.relocate_m": self.search.relocate_m,
                    "target.diameter_m": self.target.diameter_m, "target.window_s": self.target.window_s,
                    "target.max_spread_m": self.target.max_spread_m, "failsafe.link_timeout_s": self.failsafe.link_timeout_s,
                    "failsafe.vision_timeout_s": self.failsafe.vision_timeout_s,
                    "failsafe.min_cell_v": self.failsafe.min_cell_v, "preflight_timeout_s": self.preflight_timeout_s}
        p += [f"{name} must be > 0, got {v}" for name, v in positive.items() if not v > 0]
        at_least_one = {"target.confirm_hits": self.target.confirm_hits, "search.candidate_hits": self.search.candidate_hits,
                        "payload.release_attempts": self.payload.release_attempts, "failsafe.cells": self.failsafe.cells}
        p += [f"{name} must be >= 1, got {v}" for name, v in at_least_one.items() if v < 1]
        if self.search.max_relocations < 0:
            p.append("search.max_relocations must be >= 0")
        if self.target.size_tolerance <= 1:
            p.append("target.size_tolerance must be > 1 (it is a ratio: 1/x .. x)")
        if not 0 <= self.failsafe.gnss_bad_s <= 5:
            p.append(f"failsafe.gnss_bad_s must be 0 .. 5 s, got {self.failsafe.gnss_bad_s}")
        if not 0 <= self.failsafe.min_battery_pct < 90:
            p.append("failsafe.min_battery_pct must be 0 .. 90")
        if self.payload.method == "servo":
            if not 1 <= self.payload.servo <= 16:
                p.append("payload.servo must be an FC output 1 .. 16")
            for name in ("release_pwm", "hold_pwm"):
                if not 800 <= getattr(self.payload, name) <= 2200:
                    p.append(f"payload.{name} must be 800 .. 2200 us")
        if self.fence.polygon:
            if len(self.fence.polygon) < 3:
                p.append("fence.polygon needs at least 3 vertices")
            else:
                check = [(f"waypoint {i}", w) for i, w in enumerate(self.waypoints)]
                if self.needs_target and self.search.center:
                    check += [(f"search point {i}", s) for i, s in enumerate(self.search_points())]
                for name, pt in check:
                    if not geo.point_in_polygon(pt[0], pt[1], self.fence.polygon):
                        p.append(f"{name} {tuple(round(x, 6) for x in pt)} is outside the fence")
        else:
            p.append("fence.polygon is empty: every flight needs a geofence")
        return p

    def summary(self) -> dict:
        r = self.route()
        legs = sum(geo.distance_m(*a, *b) for a, b in zip(r, r[1:]))
        return {"kind": self.kind, "name": self.name, "route_points": len(r), "route_m": round(legs),
                "route_time_s": round(legs / self.cruise_speed_ms) if self.cruise_speed_ms else None,
                "fence_vertices": len(self.fence.polygon)}

    def as_dict(self) -> dict:
        return asdict(self)


def _point(v, name: str) -> LatLon:
    if not isinstance(v, (list, tuple)) or len(v) != 2:
        raise ValueError(f"{name} must be [lat, lon], got {v!r}")
    return _number(v[0], float, name), _number(v[1], float, name)


def _number(v, kind, name: str):
    """YAML numbers only: a quoted "15" or a bool is a mistake in the file, not a value to guess at."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise ValueError(f"{name} must be a number, got {v!r}")
    if kind is int:
        if v != int(v):
            raise ValueError(f"{name} must be a whole number, got {v!r}")
        return int(v)
    if not math.isfinite(v):
        raise ValueError(f"{name} must be finite, got {v!r}")
    return float(v)


def _build(cls, data: dict, where: str):
    if not isinstance(data, dict):
        raise ValueError(f"{where.rstrip('.') or 'mission'} must be a mapping, got {data!r}")
    known = {f.name: f for f in fields(cls)}
    hints = typing.get_type_hints(cls)
    unknown = set(data) - set(known)
    if unknown:
        raise ValueError(f"unknown key(s) in {where or 'mission'}: {sorted(unknown)}")
    kw = {}
    for k, v in data.items():
        name = f"{where}{k}"
        factory = known[k].default_factory
        sub = factory() if factory is not MISSING else None
        hint = hints[k]
        if is_dataclass(sub):
            kw[k] = _build(type(sub), v or {}, f"{name}.")
        elif k in ("waypoints", "polygon", "decoys"):
            kw[k] = [_point(pt, f"{name}[{i}]") for i, pt in enumerate(v or [])]
        elif k in ("center", "home", "target"):
            kw[k] = _point(v, name) if v else None
        elif k in ("end", "action", "gps_action"):
            kw[k] = str(v).upper()
        elif v is None and type(None) in typing.get_args(hint):
            kw[k] = None
        elif hint is bool:
            if not isinstance(v, bool):
                raise ValueError(f"{name} must be true or false, got {v!r}")
            kw[k] = v
        elif hint is int:
            kw[k] = _number(v, int, name)
        elif hint is float or float in typing.get_args(hint):
            kw[k] = _number(v, float, name)
        elif hint is str:
            kw[k] = str(v)
        else:
            kw[k] = v
    return cls(**kw)


def from_dict(data: dict) -> Mission:
    m = _build(Mission, data or {}, "")
    # Missions from the old template set servo / release_pwm / hold_pwm with no method: they were
    # DO_SET_SERVO missions. Silently flying them as gripper missions would move a different output
    # (or be refused by an FC without a gripper), so say so instead.
    payload = (data or {}).get("payload") or {}
    stale = [k for k in SERVO_ONLY_KEYS if k in payload]
    if stale and m.payload.method != "servo":
        how = f"payload.method is {m.payload.method!r}" if "method" in payload else "payload.method is not set (default: gripper)"
        raise ValueError(f"payload.{', payload.'.join(stale)} only apply to method: servo, but {how}. "
                         "For the FC gripper (params/bonq_fc.param) remove them; to keep DO_SET_SERVO "
                         "add method: servo")
    return m


def load(path: str | Path) -> Mission:
    return from_dict(yaml.safe_load(Path(path).read_text()))
