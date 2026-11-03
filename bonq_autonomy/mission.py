"""Mission description (YAML) and the checks that must pass before it is allowed to fly.

    kind: waypoints | payload | strike
      waypoints  fly the course, then come home
      payload    fly to the search area, find the target, drop the payload over it, come home
      strike     fly to the search area, find the target, descend onto it

See missions/*.yaml for complete examples. Every field has a default except the coordinates.
"""

from __future__ import annotations

import math
from dataclasses import MISSING, asdict, dataclass, field, fields, is_dataclass
from pathlib import Path

import yaml

from . import geo

KINDS = ("waypoints", "payload", "strike")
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
    servo: int = 9                    # FC output channel (SERVOn_FUNCTION = 0 on the FC)
    release_pwm: int = 1900
    hold_pwm: int = 1100
    arrive_tol_m: float = 1.5
    settle_s: float = 2.0             # hold steady over the target this long before releasing


@dataclass
class Strike:
    approach_alt_m: float = 10.0      # line up over the target here, then LAND descends onto it
    arrive_tol_m: float = 1.0


@dataclass
class Failsafe:
    link_timeout_s: float = 3.0       # no FC heartbeat this long -> failsafe
    vision_timeout_s: float = 5.0     # no vision frames this long during search / ID -> come home
    min_battery_pct: float = 25.0
    min_sats: int = 8
    max_gps_jump_m: float = 10.0      # raw GNSS moved this much more between fixes than its velocity explains = bad data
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
    camera_pitch_deg: float = 45.0    # camera mount, degrees below the nose (90 = straight down)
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
        alts = {"takeoff_alt_m": self.takeoff_alt_m, "cruise_alt_m": self.cruise_alt_m,
                "search.alt_m": self.search.alt_m, "target.approach_alt_m": self.target.approach_alt_m,
                "payload.drop_alt_m": self.payload.drop_alt_m, "strike.approach_alt_m": self.strike.approach_alt_m}
        for name, a in alts.items():
            if not 2 <= a <= self.fence.max_alt_m:
                p.append(f"{name} = {a} m must be between 2 m and fence.max_alt_m ({self.fence.max_alt_m} m)")
        if not 0 <= self.camera_pitch_deg <= 90:
            p.append("camera_pitch_deg must be 0 (forward) .. 90 (straight down)")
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


def _build(cls, data: dict, where: str):
    known = {f.name: f for f in fields(cls)}
    unknown = set(data) - set(known)
    if unknown:
        raise ValueError(f"unknown key(s) in {where or 'mission'}: {sorted(unknown)}")
    kw = {}
    for k, v in data.items():
        factory = known[k].default_factory
        sub = factory() if factory is not MISSING else None
        if is_dataclass(sub):
            kw[k] = _build(type(sub), v or {}, f"{where}{k}.")
        elif k in ("waypoints", "polygon", "decoys"):
            kw[k] = [tuple(float(x) for x in pt) for pt in (v or [])]
        elif k in ("center", "home", "target"):
            kw[k] = tuple(float(x) for x in v) if v else None
        elif k in ("end", "action", "gps_action"):
            kw[k] = str(v).upper()
        else:
            kw[k] = v
    return cls(**kw)


def from_dict(data: dict) -> Mission:
    return _build(Mission, data or {}, "")


def load(path: str | Path) -> Mission:
    return from_dict(yaml.safe_load(Path(path).read_text()))
