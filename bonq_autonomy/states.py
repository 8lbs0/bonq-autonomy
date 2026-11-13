"""The BONQ mission states.

    IDLE -> PREFLIGHT -> TAKEOFF -> HOVER -> NAV_WAYPOINTS -+-> RETURN_HOME -> DONE        (waypoints)
                                                            +-> TARGET_SEARCH <-> TARGET_ID
                                                                    -> PAYLOAD_DROP -> RETURN_HOME (payload)
                                                                    -> STRIKE -> DONE              (strike)
    any flying state --guard--> FAILSAFE (RTL / LAND) | PILOT_OVERRIDE | LAND (operator) -> DONE

The Pi only steers through ArduPilot modes: AUTO flies the uploaded route, GUIDED takes position
targets for search / approach / drop, RTL and LAND bring it down. ArduPilot's own failsafes (RC
loss, its geofence, EKF) stay armed underneath; if the FC changes mode on its own, or the pilot does
from the transmitter, we notice and stop commanding (PILOT_OVERRIDE).

If autonomy starts (or restarts, e.g. after a crash) while the aircraft is already flying, IDLE does
not sit there. If the run marker says the flight is ours (an earlier instance started it) and the
aircraft is in GUIDED / AUTO, nobody is steering it: FAILSAFE. Otherwise - another mode, or a flight
a ground station is running - the pilot, the GCS or the FC has it, and we watch (PILOT_OVERRIDE)
until it lands.
"""

from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import dataclass

from . import geo
from .fsm import Context, State, Transition
from .vehicle import IN_AIR, LANDED_UNKNOWN, ON_GROUND, TAKING_OFF
from .vision import vision_age

# ---- helpers ---------------------------------------------------------------------------------


def horiz_dist(ctx: Context, lat: float, lon: float) -> float:
    t = ctx.vehicle.tel
    return geo.distance_m(t.lat, t.lon, lat, lon) if t.lat is not None else float("inf")


def arrived(ctx: Context, lat: float, lon: float, alt: float, tol_h: float, tol_v: float = 1.0) -> bool:
    t = ctx.vehicle.tel
    return t.alt_rel is not None and horiz_dist(ctx, lat, lon) <= tol_h and abs(t.alt_rel - alt) <= tol_v


def ensure_mode(ctx: Context, mode: str) -> bool:
    """Put the FC in `mode` unless it is already there. If someone else has just changed the mode
    (pilot, FC failsafe), send nothing: the override guard hands over on the next tick, and a mode
    command now would silently undo the pilot's switch."""
    v = ctx.vehicle
    if v.commanded_mode == mode and v.tel.mode == mode:
        return True
    if v.mode_is_foreign():
        return True
    return v.set_mode(mode)


def mode_failed(ctx: Context, mode: str) -> str:
    """Why a mode command failed, for the transition reason: an explicit refusal and no answer at all
    (link down, ACK lost) point at different problems."""
    return f"FC refused {mode}" if ctx.vehicle.last_mode_denied else f"no reply from the FC to {mode} (link?)"


def payload_command(ctx: Context, release: bool) -> bool:
    """Open (release) or close (hold) the payload release, by the mission's method."""
    p, v = ctx.mission.payload, ctx.vehicle
    if p.method == "servo":
        return v.set_servo(p.servo, p.release_pwm if release else p.hold_pwm)
    return v.gripper(release)


def flying_unattended(ctx: Context) -> Transition | None:
    """For the ground states: the aircraft is in the air although we think we are not flying it
    (autonomy restarted mid-flight, a pilot took off by hand, or a ground station is flying it).
    Only a flight autonomy itself started (the run marker) is taken back: GUIDED / AUTO from a GCS
    is somebody's mission too."""
    t = ctx.vehicle.tel
    if not t.flying():
        if not t.armed and t.t_heartbeat > 0:   # down and disarmed: whatever we flew is over
            ctx.marker.clear()
        return None
    if t.mode in ("GUIDED", "AUTO") and ctx.marker:
        return Transition("FAILSAFE", f"aircraft flying in {t.mode} with nothing steering it (autonomy restarted?)")
    return Transition("PILOT_OVERRIDE", f"aircraft flying in {t.mode or '?'} under pilot / GCS / FC control",
                      {"mode": t.mode})


class Every:
    """Rate limiter for re-sending position targets."""

    def __init__(self, period: float):
        self.period, self.t = period, -1e9

    def due(self, now: float) -> bool:
        if now - self.t >= self.period:
            self.t = now
            return True
        return False


@dataclass(frozen=True)
class Fix:
    """A sighting placed on the ground."""
    t: float
    lat: float
    lon: float
    slant_m: float
    confirmed: bool
    size_ratio: float | None  # apparent size / size a target_diameter circle would have at slant_m


def locate(ctx: Context, frame, s) -> Fix | None:
    """Project one sighting onto flat ground, using the pose at the moment the frame was captured."""
    v, m = ctx.vehicle, ctx.mission
    pose = v.poses.at(frame.t)
    if pose is None:
        return None
    agl = v.tel.agl(ctx.now())
    if agl is None:
        return None
    if v.tel.alt_rel is not None:  # the rangefinder reads now; correct to the height at capture time
        agl += pose.alt_rel - v.tel.alt_rel
    g = geo.ground_point(s.bearing[0], s.bearing[1], agl, pose.roll, pose.pitch, pose.yaw, m.camera_pitch_deg)
    if g is None:
        return None
    n, e, slant = g
    lat, lon = geo.offset(pose.lat, pose.lon, n, e)
    ratio = s.diameter_px / (frame.f_px * m.target.diameter_m / slant) if frame.f_px and s.diameter_px else None
    return Fix(frame.t, lat, lon, slant, s.confirmed, ratio)


def plausible(ctx: Context, f: Fix) -> bool:
    """Reject sightings that cannot be the target: outside the fence, far from where we were told
    to look, or the wrong apparent size for a target_diameter circle at that range."""
    m = ctx.mission
    if m.fence.polygon and not geo.point_in_polygon(f.lat, f.lon, m.fence.polygon):
        return False
    c = m.search.center
    if c and geo.distance_m(c[0], c[1], f.lat, f.lon) > m.search.max_target_dist_m:
        return False
    if f.size_ratio is not None:
        tol = m.target.size_tolerance if f.confirmed else m.target.size_tolerance ** 1.5
        if not 1 / tol <= f.size_ratio <= tol:
            return False
    return True


def ruled_out(ctx: Context, f: Fix) -> bool:
    """A candidate at a spot we already inspected up close (and which never passed the shape test:
    a red tarp, a car) is ignored. Confirmed circles are always accepted."""
    if f.confirmed:
        return False
    r = ctx.mission.target.rule_out_radius_m
    return any(geo.distance_m(f.lat, f.lon, lat, lon) <= r for lat, lon in ctx.data.get("ruled_out", ()))


def new_fixes(ctx: Context, state) -> list[Fix]:
    """Plausible ground fixes from the newest vision frame, if it is new and fresh."""
    frame = ctx.vision.latest() if ctx.vision else None
    if frame is None or frame.seq == state.last_seq or ctx.now() - frame.t > ctx.mission.target.max_vision_age_s:
        return []
    state.last_seq = frame.seq
    out = []
    for s in frame.sightings:
        f = locate(ctx, frame, s)
        if f and plausible(ctx, f) and not ruled_out(ctx, f):
            out.append(f)
    ctx.data.setdefault("fix_log", deque(maxlen=300)).extend(out)   # for the operator map
    return out


def best_cluster(fixes: list[Fix], radius: float, confirmed_only: bool = True):
    """(lat, lon, members) of the densest group of fixes (median centre, so outliers and a second
    red object don't drag the estimate), or None."""
    conf = [f for f in fixes if f.confirmed or not confirmed_only]
    if not conf:
        return None
    best = max(conf, key=lambda a: sum(geo.distance_m(a.lat, a.lon, b.lat, b.lon) <= radius for b in conf))
    members = [b for b in conf if geo.distance_m(best.lat, best.lon, b.lat, b.lon) <= radius]
    lats, lons = sorted(f.lat for f in members), sorted(f.lon for f in members)
    return lats[len(lats) // 2], lons[len(lons) // 2], members


# ---- ground states ---------------------------------------------------------------------------


class Idle(State):
    name, airborne = "IDLE", False

    def tick(self, ctx):
        tr = flying_unattended(ctx)
        if tr:
            return tr
        if ctx.take_request("start"):
            problems = ctx.mission.problems()
            if problems:
                ctx.log("rejected", problems=problems)
                ctx.data["last_error"] = problems
                return None
            return Transition("PREFLIGHT", "operator start")
        return None


class Preflight(State):
    """Program the FC (geofence, route), then wait until every check passes."""
    name, airborne = "PREFLIGHT", False

    def enter(self, ctx, **_):
        m, v = ctx.mission, ctx.vehicle
        self.checks = {}
        ctx.marker.set()   # from here on the flight is ours (cleared on the ground, disarmed, in IDLE / DONE)
        keep = {k: ctx.data[k] for k in ("last_error",) if k in ctx.data}
        ctx.data.clear()
        ctx.data.update(keep)
        self.set_timeout(ctx, m.preflight_timeout_s)
        self.static = {}
        self.home_retry = Every(2.0)
        self.hold_retry = Every(2.0)
        # Re-read the flight-mode switch mapping (it may have changed on the FC since we connected),
        # off the tick thread: an FC that doesn't answer must not hold up the checks (audit P1 / P4).
        self.switch_read = {"ok": None}
        threading.Thread(target=lambda: self.switch_read.update(ok=v.read_mode_switch()),
                         daemon=True, name="preflight-fltmode").start()
        if m.kind == "payload":  # the release must be closed before the motors start
            self.static["payload_secured"] = payload_command(ctx, release=False)
        if m.fence.polygon and m.fence.upload:
            ok = v.upload_fence(m.fence.polygon)
            for name, value in (("FENCE_TYPE", 5),  # max altitude + polygon
                                ("FENCE_ALT_MAX", m.fence.max_alt_m),
                                ("FENCE_ACTION", 1 if m.fence.action == "RTL" else 2),
                                ("FENCE_ENABLE", 1)):
                ok = ok and v.set_param(name, value)
            self.static["fence_programmed"] = ok
        route = m.route()
        if route:
            last = v.upload_route(route, m.cruise_alt_m, m.cruise_speed_ms)
            ctx.data["route_last_seq"] = last
            self.static["route_uploaded"] = last >= 0
        return None

    def tick(self, ctx):
        v, m, t, now = ctx.vehicle, ctx.mission, ctx.vehicle.tel, ctx.now()
        f = m.failsafe
        if t.home is None and self.home_retry.due(now):
            v.request_home()
        if self.static.get("payload_secured") is False and self.hold_retry.due(now):
            self.static["payload_secured"] = payload_command(ctx, release=False)
        c = dict(self.static)
        c["fc_link"] = now - t.t_heartbeat < m.failsafe.link_timeout_s
        c["telemetry_fresh"] = now - t.t_position < 1.5
        c["disarmed"] = not t.armed
        c["gps"] = t.gps_fix >= 3 and t.sats >= m.failsafe.min_sats
        # The telemetry the flight depends on must actually be arriving (audit P4): no ATTITUDE = no
        # ground fixes and a search spin that never completes; no EKF report = the EKF is never
        # checked; no RC / switch mapping = the pilot's switch is never seen; landed state unknown =
        # "flying" falls back to altitude.
        c["attitude"] = now - t.t_attitude < 1.0
        c["ekf"] = t.ekf_ok is True and now - t.t_ekf < 2.5
        c["landed_state"] = t.landed_state != LANDED_UNKNOWN
        c["mode_switch"] = bool(self.switch_read["ok"]) and v.switch_mode() is not None and now - t.t_rc < 1.5
        c["home"] = t.home is not None
        cell = t.cell_voltage(f.cells)
        c["battery_voltage"] = cell is not None and cell >= f.preflight_min_cell_v
        c["battery"] = t.battery_pct is None or t.battery_pct >= f.min_battery_pct + 10
        c["inside_fence"] = t.lat is not None and (not m.fence.polygon or geo.point_in_polygon(t.lat, t.lon, m.fence.polygon))
        if m.needs_target:
            frame = ctx.vision.latest() if ctx.vision else None
            c["vision"] = frame is not None and vision_age(ctx.vision, now) < f.vision_timeout_s
            # no f_px = bonq-vision runs without --hfov: no bearings, every detection would be dropped
            c["vision_bearings"] = frame is not None and frame.f_px is not None
        self.checks = c
        if all(c.values()):
            return Transition("TAKEOFF", "preflight checks passed")
        return None

    def on_timeout(self, ctx):
        failed = [k for k, ok in self.checks.items() if not ok]
        ctx.data["last_error"] = failed
        return Transition("IDLE", f"preflight failed: {', '.join(failed)}")

    def status(self, ctx):
        return {"checks": self.checks}


# ---- flight states ---------------------------------------------------------------------------


class Takeoff(State):
    name = "TAKEOFF"

    CONFIRM_S = 3.0

    def enter(self, ctx, **_):
        v, alt = ctx.vehicle, ctx.mission.takeoff_alt_m
        if not v.set_mode("GUIDED"):
            return Transition("IDLE", mode_failed(ctx, "GUIDED"))
        if not v.arm():
            # Not acknowledged is not necessarily refused: if only the ACKs were lost the FC is armed in
            # GUIDED with nobody flying it. We are certainly still on the ground: disarm (audit P7).
            v.disarm()
            return Transition("IDLE", "FC refused to arm, or did not answer (see FC messages)")
        # A lost ACK is not a refusal: whether we are climbing is decided from telemetry in tick().
        self.confirmed = v.takeoff(alt)
        self.t_cmd = ctx.now()
        self.set_timeout(ctx, 30 + alt / 1.0)
        return None

    def tick(self, ctx):
        v, t = ctx.vehicle, ctx.vehicle.tel
        if not self.confirmed:
            if t.landed_state in (TAKING_OFF, IN_AIR) or (t.alt_rel is not None and t.alt_rel > 0.5):
                self.confirmed = True
                ctx.log("takeoff", note="takeoff not acknowledged, but the aircraft is climbing")
            elif ctx.now() - self.t_cmd > self.CONFIRM_S:
                on_ground = t.landed_state == ON_GROUND or (t.landed_state == LANDED_UNKNOWN
                                                            and t.alt_rel is not None and t.alt_rel < 0.3)
                if on_ground:  # never disarm anything that might be off the ground
                    v.disarm()
                    return Transition("IDLE", "FC refused takeoff (still on the ground)")
                return Transition("FAILSAFE", "takeoff not confirmed", {"action": "LAND"})
            return None
        if t.alt_rel is not None and t.alt_rel >= 0.9 * ctx.mission.takeoff_alt_m:
            return Transition("HOVER", "takeoff altitude reached",
                              {"then": "NAV_WAYPOINTS", "seconds": ctx.mission.hover_s,
                               "alt": ctx.mission.takeoff_alt_m})
        return None

    def on_timeout(self, ctx):
        return Transition("FAILSAFE", "takeoff did not reach altitude", {"action": "LAND"})


class Hover(State):
    """Hold position for a while, then continue to `then`."""
    name = "HOVER"

    def enter(self, ctx, then="NAV_WAYPOINTS", seconds=3.0, alt=None, **_):
        t = ctx.vehicle.tel
        self.then, self.seconds = then, seconds
        # after TAKEOFF (handed over at 90 % of the climb) hold the takeoff altitude, not where we are
        self.hold = (t.lat, t.lon, alt if alt is not None else t.alt_rel)
        self.resend = Every(1.0)
        if not ensure_mode(ctx, "GUIDED"):
            return Transition("FAILSAFE", mode_failed(ctx, "GUIDED"))
        return None

    def tick(self, ctx):
        if self.resend.due(ctx.now()):
            ctx.vehicle.goto(*self.hold)
        if self.elapsed(ctx) >= self.seconds:
            return Transition(self.then, "hover complete")
        return None


class NavWaypoints(State):
    """Fly the uploaded route in AUTO; ArduPilot does the navigation (PAR: system description)."""
    name = "NAV_WAYPOINTS"

    def enter(self, ctx, **_):
        m, t = ctx.mission, ctx.vehicle.tel
        self.last_seq = ctx.data.get("route_last_seq", -1)
        if self.last_seq < 0:
            return Transition("FAILSAFE", "no route on the FC")
        route = m.route()
        dist = horiz_dist(ctx, *route[0]) + sum(geo.distance_m(*a, *b) for a, b in zip(route, route[1:]))
        self.set_timeout(ctx, 60 + 2 * dist / max(m.cruise_speed_ms, 1.0))
        self.last_point = route[-1]
        if not ensure_mode(ctx, "AUTO"):
            return Transition("FAILSAFE", mode_failed(ctx, "AUTO"))
        return None

    def tick(self, ctx):
        t, m = ctx.vehicle.tel, ctx.mission
        # MISSION_ITEM_REACHED is sent once, not streamed: if that one message is lost, being at the
        # last waypoint while the FC says it is the current item means the same thing.
        at_last = (t.mission_current == self.last_seq
                   and arrived(ctx, *self.last_point, m.cruise_alt_m, tol_h=3.0, tol_v=2.0))
        if t.mission_reached >= self.last_seq or at_last:
            if ctx.mission.needs_target:
                return Transition("TARGET_SEARCH", "reached the search area")
            return Transition("RETURN_HOME", "course complete")
        return None

    def status(self, ctx):
        t = ctx.vehicle.tel
        return {"mission_current": t.mission_current, "last_seq": self.last_seq}


class TargetSearch(State):
    """At each search point: go there, then turn a full circle scanning with the camera. Any
    plausible sighting hands over to TARGET_ID. After the last point, start the ring again until
    the search timeout runs out."""
    name, needs_vision = "TARGET_SEARCH", True

    def enter(self, ctx, resume=False, **_):
        m = ctx.mission
        if not resume or "search_t0" not in ctx.data:
            ctx.data["search_t0"], ctx.data["search_idx"] = ctx.now(), 0
        self.deadline = ctx.data["search_t0"] + m.search.timeout_s
        self.points = m.search_points()
        self.phase, self.turned, self.last_yaw, self.last_seq = "goto", 0.0, None, None
        self.recent: list[Fix] = []
        self.resend = Every(1.0)
        if not ensure_mode(ctx, "GUIDED"):
            return Transition("FAILSAFE", mode_failed(ctx, "GUIDED"))
        return None

    def tick(self, ctx):
        m, v, now = ctx.mission, ctx.vehicle, ctx.now()
        # A confirmed circle is worth a look at once; small red blobs are common (clutter, flowers,
        # vehicles), so they must recur at one ground position first.
        self.recent = [f for f in self.recent if now - f.t <= 3.0] + new_fixes(ctx, self)
        if any(f.confirmed for f in self.recent):
            return Transition("TARGET_ID", "confirmed sighting", {"seed": self.recent})
        cl = best_cluster(self.recent, max(2 * m.target.max_spread_m, 8.0), confirmed_only=False)
        if cl and len(cl[2]) >= m.search.candidate_hits:
            ctx.log("sighting", lat=cl[0], lon=cl[1], candidates=len(cl[2]))
            return Transition("TARGET_ID", f"{len(cl[2])} candidate sightings agree", {"seed": cl[2]})
        lat, lon = self.points[ctx.data["search_idx"] % len(self.points)]
        alt = m.search.alt_m
        if self.phase == "goto":
            if self.resend.due(now):
                v.goto(lat, lon, alt)
            if arrived(ctx, lat, lon, alt, tol_h=3.0, tol_v=2.0):
                self.phase, self.turned, self.last_yaw = "spin", 0.0, v.tel.yaw
        else:
            v.goto(lat, lon, alt, yaw_rate_dps=m.search.spin_rate_dps)
            self.turned += abs(geo.wrap180(math.degrees(v.tel.yaw - self.last_yaw)))
            self.last_yaw = v.tel.yaw
            if self.turned >= 360:
                ctx.data["search_idx"] += 1
                self.phase = "goto"
        return None

    def on_timeout(self, ctx):
        return Transition("RETURN_HOME", "search timed out: target not found")

    def status(self, ctx):
        return {"point": ctx.data.get("search_idx", 0) % len(self.points), "points": len(self.points),
                "phase": self.phase, "turned_deg": round(self.turned)}


class TargetId(State):
    """Close in on a sighting until enough confirmed fixes agree on one ground position.

    Approach: stand off from the estimate so it sits mid-frame (the camera looks camera_pitch_deg
    below the nose), facing it, at target.approach_alt_m - near enough that the 14 px confirm size
    is reached and the shape test can run."""
    name, needs_vision = "TARGET_ID", True

    def enter(self, ctx, seed=(), **_):
        self.fixes = list(seed)
        self.last_seen = ctx.now()
        self.last_seq = None
        self.resend = Every(0.5)
        cl = best_cluster(self.fixes, max(2 * ctx.mission.target.max_spread_m, 8.0), confirmed_only=False)
        self.estimate = cl[:2] if cl else None
        self.standoff, self.t_close = None, None
        self.set_timeout(ctx, 120)
        if not ensure_mode(ctx, "GUIDED"):
            return Transition("FAILSAFE", mode_failed(ctx, "GUIDED"))
        return None

    def tick(self, ctx):
        m, v, now = ctx.mission, ctx.vehicle, ctx.now()
        if now > ctx.data.get("search_t0", now) + m.search.timeout_s:
            return Transition("RETURN_HOME", "search timed out while identifying")
        r = m.target.track_radius_m
        fresh = [f for f in new_fixes(ctx, self) if f.confirmed or self.estimate is None
                 or geo.distance_m(f.lat, f.lon, *self.estimate) <= r]
        if fresh:
            self.last_seen = now
            self.fixes += fresh
        self.fixes = [f for f in self.fixes if now - f.t <= max(m.target.window_s, 10.0)]
        recent = [f for f in self.fixes if now - f.t <= m.target.window_s]
        cl = best_cluster(recent, m.target.max_spread_m)
        if cl and len(cl[2]) >= m.target.confirm_hits:
            lat, lon, members = cl
            ctx.data["target"] = {"lat": lat, "lon": lon, "fixes": len(members)}
            nxt = "PAYLOAD_DROP" if m.kind == "payload" else "STRIKE"
            return Transition(nxt, f"target confirmed ({len(members)} fixes)", {"target": (lat, lon)})
        if self.t_close is None and self.standoff and arrived(ctx, *self.standoff, tol_h=5.0, tol_v=3.0):
            self.t_close = now
        lost = now - self.last_seen > m.target.lost_timeout_s
        stale = self.t_close is not None and now - self.t_close > m.target.inspect_s
        if lost or stale:
            if self.t_close is not None and self.estimate and not any(f.confirmed for f in self.fixes):
                # We were close enough for a real target to pass the shape test, and nothing did.
                ctx.data.setdefault("ruled_out", []).append(tuple(self.estimate))
                ctx.log("ruled_out", lat=self.estimate[0], lon=self.estimate[1])
                return Transition("TARGET_SEARCH", "inspected up close: not the target", {"resume": True})
            if lost:
                return Transition("TARGET_SEARCH", "lost the sighting", {"resume": True})
        if cl:
            self.estimate = cl[:2]
        elif fresh:
            near = best_cluster(self.fixes, r, confirmed_only=False)
            self.estimate = near[:2] if near else self.estimate
        if self.estimate and self.resend.due(now):
            self._approach(ctx, *self.estimate)
        return None

    def _approach(self, ctx, lat, lon):
        m, t = ctx.mission, ctx.vehicle.tel
        alt = m.target.approach_alt_m
        standoff = 0.0 if m.camera_pitch_deg >= 89 else alt / math.tan(math.radians(m.camera_pitch_deg))
        back = geo.bearing_deg(lat, lon, t.lat, t.lon) if horiz_dist(ctx, lat, lon) > 1 else (math.degrees(t.yaw) + 180)
        n, e = standoff * math.cos(math.radians(back)), standoff * math.sin(math.radians(back))
        slat, slon = geo.offset(lat, lon, n, e)
        self.standoff = (slat, slon, alt)
        ctx.vehicle.goto(slat, slon, alt, yaw_deg=(back + 180) % 360)

    def on_timeout(self, ctx):
        return Transition("TARGET_SEARCH", "could not confirm the sighting", {"resume": True})

    def status(self, ctx):
        now = ctx.now()
        recent = [f for f in self.fixes if now - f.t <= ctx.mission.target.window_s]
        return {"fixes": len(self.fixes), "confirmed_recent": sum(f.confirmed for f in recent),
                "estimate": self.estimate}


class PayloadDrop(State):
    """Hover steady over the target at drop altitude, open the release, close it again. The release
    command is re-sent until the FC accepts it; if it never does, we come home and say so."""
    name = "PAYLOAD_DROP"

    def enter(self, ctx, target=None, **_):
        self.lat, self.lon = target
        self.t_steady = self.t_release = None
        self.attempts = 0
        self.resend = Every(1.0)
        self.set_timeout(ctx, 90)
        if not ensure_mode(ctx, "GUIDED"):
            return Transition("FAILSAFE", mode_failed(ctx, "GUIDED"))
        return None

    def tick(self, ctx):
        p, v, now = ctx.mission.payload, ctx.vehicle, ctx.now()
        if self.resend.due(now):
            v.goto(self.lat, self.lon, p.drop_alt_m)
        if self.t_release is None:
            steady = arrived(ctx, self.lat, self.lon, p.drop_alt_m, p.arrive_tol_m) and v.tel.ground_speed < 0.5
            self.t_steady = (self.t_steady or now) if steady else None
            if self.t_steady and now - self.t_steady >= p.settle_s:
                ok = payload_command(ctx, release=True)
                self.attempts += 1
                miss = round(horiz_dist(ctx, self.lat, self.lon), 2)
                if ok:
                    self.t_release = now
                    ctx.data["payload"] = {"released": True, "miss_m": miss, "attempts": self.attempts}
                    ctx.log("payload", **ctx.data["payload"])
                elif self.attempts >= p.release_attempts:
                    ctx.data["payload"] = {"released": False, "attempts": self.attempts}
                    ctx.log("payload", **ctx.data["payload"])
                    return Transition("RETURN_HOME", f"FC refused the payload release {self.attempts} times: "
                                                     "payload NOT dropped (check GRIP_* / SERVOn_FUNCTION)")
        elif now - self.t_release >= 2.0:
            payload_command(ctx, release=False)
            return Transition("RETURN_HOME", "payload released")
        return None

    def on_timeout(self, ctx):
        return Transition("RETURN_HOME", "could not hold steady over the target: payload not released")


class Strike(State):
    """Line up over the target, then let LAND descend onto it."""
    name = "STRIKE"

    def enter(self, ctx, target=None, **_):
        self.lat, self.lon = target
        self.phase, self.t_steady = "align", None
        self.resend = Every(1.0)
        self.set_timeout(ctx, 120)
        if not ensure_mode(ctx, "GUIDED"):
            return Transition("FAILSAFE", mode_failed(ctx, "GUIDED"))
        return None

    def tick(self, ctx):
        s, v, now = ctx.mission.strike, ctx.vehicle, ctx.now()
        if self.phase == "align":
            if self.resend.due(now):
                v.goto(self.lat, self.lon, s.approach_alt_m)
            steady = arrived(ctx, self.lat, self.lon, s.approach_alt_m, s.arrive_tol_m) and v.tel.ground_speed < 0.5
            self.t_steady = (self.t_steady or now) if steady else None
            if self.t_steady and now - self.t_steady >= 1.0:
                if v.mode_is_foreign():
                    return None  # pilot / FC just took over: the override guard hands over
                if not v.set_mode("LAND"):
                    return Transition("FAILSAFE", mode_failed(ctx, "LAND"))
                self.phase = "descend"
                # its own deadline: a long align in wind must not time out the descent near the ground
                self.set_timeout(ctx, 30 + s.approach_alt_m / 0.5)
        elif not v.tel.armed:
            ctx.data["strike"] = {"miss_m": round(horiz_dist(ctx, self.lat, self.lon), 2)}
            return Transition("DONE", f"strike complete, {ctx.data['strike']['miss_m']} m from target")
        return None

    def on_timeout(self, ctx):
        if self.phase == "descend":
            return Transition("FAILSAFE", "strike descent took too long", {"action": "LAND"})
        return Transition("FAILSAFE", "could not line up over the target")

    def status(self, ctx):
        return {"phase": self.phase}


class ReturnHome(State):
    name = "RETURN_HOME"

    def enter(self, ctx, **_):
        self.set_timeout(ctx, 900)
        end = ctx.mission.end
        if not ensure_mode(ctx, end):
            # LAND only on an explicit refusal (or when landing was the plan anyway). No reply is a
            # link problem: FAILSAFE keeps trying failsafe.action, and falls back to LAND itself if the
            # FC then refuses it. A 4.5 s link hiccup must not end in a landing in place (audit P6).
            land = end == "LAND" or ctx.vehicle.last_mode_denied
            return Transition("FAILSAFE", mode_failed(ctx, end), {"action": "LAND"} if land else {})
        return None

    def tick(self, ctx):
        if not ctx.vehicle.tel.armed:
            return Transition("DONE", "landed")
        return None

    def on_timeout(self, ctx):
        return Transition("FAILSAFE", "return home took too long", {"action": "LAND"})


class Land(State):
    name = "LAND"

    def enter(self, ctx, **_):
        if not ctx.vehicle.set_mode("LAND"):
            return Transition("FAILSAFE", mode_failed(ctx, "LAND"), {"action": "LAND"})
        return None

    def tick(self, ctx):
        if not ctx.vehicle.tel.armed:
            return Transition("DONE", "landed")
        return None


# ---- exception states ------------------------------------------------------------------------


class Failsafe(State):
    """Hand the aircraft to an ArduPilot recovery mode (RTL or LAND) and stop steering.

    The mode is commanded until the FC acknowledges it, then never again. If the pilot or the FC
    picks something else - before or after that ACK (e.g. the pilot flips the switch while the link
    is down, or the FC's own battery failsafe chooses LAND) - the override guard hands over to
    PILOT_OVERRIDE, so a retry never overwrites the pilot.

    One short attempt per tick, not set_mode's usual 3 x 1.5 s: during a link outage that call would
    hold the tick loop for 4.5 s at a time, the override guard could not run, and when the link came
    back the pending retry usually landed RTL on top of the pilot's switch before the guard saw it
    (leaving PILOT_OVERRIDE's give-back as the only remedy). Now the guard runs between attempts.
    If the FC explicitly refuses RTL (no home, no position), LAND is tried instead - an unanswered
    command (link down) is just retried.

    An ACK alone is not proof: COMMAND_ACK carries only the command id, so a late ACK to an earlier
    DO_SET_MODE (e.g. the one whose timeout caused this failsafe) could pass for ours. "Accepted"
    needs a heartbeat after the ACK showing the mode; without one, the command is sent again (audit P5)."""
    name, airborne = "FAILSAFE", False
    MAX_REFUSALS = 2
    ATTEMPT_S = 1.0         # wait this long for each attempt's ACK (the Pi-FC UART answers in ms)
    CONFIRM_S = 2.5         # after an ACK, wait this long for a heartbeat to show the mode (1 Hz)

    def enter(self, ctx, action=None, **_):
        self.action = action or ctx.mission.failsafe.action
        self.accepted = False
        self.t_ack = None
        self.refusals = 0
        self.retry = Every(1.0)
        return None

    def tick(self, ctx):
        v, now = ctx.vehicle, ctx.now()
        if not v.tel.armed:
            return Transition("DONE", f"failsafe {self.action}: on the ground")
        if self.accepted:
            return None
        if self.t_ack is not None:
            if v.tel.mode == self.action and v.tel.t_heartbeat > self.t_ack:
                self.accepted = True
                return None
            if now - self.t_ack < self.CONFIRM_S:
                return None
            ctx.log("failsafe", unconfirmed=self.action, note="ACK not borne out by the heartbeat, re-sending")
            self.t_ack = None
        if self.retry.due(now):
            if v.set_mode(self.action, timeout=self.ATTEMPT_S, retries=0):
                self.t_ack = ctx.now()
            elif v.last_mode_denied:
                self.refusals += 1
                if self.refusals >= self.MAX_REFUSALS and self.action != "LAND":
                    ctx.log("failsafe", refused=self.action, fallback="LAND")
                    ctx.data["last_error"] = [f"FC refused {self.action}: landing in place"]
                    self.action, self.refusals = "LAND", 0
        return None

    def status(self, ctx):
        return {"action": self.action, "accepted": self.accepted, "refusals": self.refusals}


class PilotOverride(State):
    """Someone else changed the flight mode (pilot on the transmitter, or an FC failsafe).
    Autonomy sends nothing until the aircraft is on the ground - except to give the pilot's (or the
    FC's) mode back when one of our own mode commands landed on top of it. That can show up a moment
    after the hand-over (a FAILSAFE retry acknowledged just after the switch flip), so it is watched
    for RESTORE_WINDOW_S, and done at most once.

    "Landed on top of it" is only believed from a heartbeat received after the hand-over (plus
    HB_MARGIN_S for the FC's own switch debounce). The heartbeat is 1 Hz and the switch event comes
    0.2-0.3 s after the flip, so at the hand-over tel.mode nearly always still shows our mode: acting
    on it sent a mode command after every plain flip, and with a switch mapping that had gone stale
    (FLTMODEn changed after it was read) that command overwrote the pilot's real mode (audit P1)."""
    name, airborne = "PILOT_OVERRIDE", False
    RESTORE_WINDOW_S = 6.0
    HB_MARGIN_S = 0.3

    def enter(self, ctx, mode="", restore=False, ours=None, **_):
        self.mode = mode
        self.switch0 = ctx.vehicle.switch_mode()
        self.ours = ours or ctx.vehicle.commanded_mode
        self.restore = bool(restore and mode and self.ours and self.ours != mode)
        self.t_handover = ctx.now()
        return None

    def _try_restore(self, ctx):
        v = ctx.vehicle
        if not self.restore or v.tel.t_heartbeat < self.t_handover + self.HB_MARGIN_S:
            return   # no heartbeat since the hand-over yet: what tel.mode shows predates it
        if v.tel.mode != self.ours:
            return
        if v.switch_mode() not in (self.switch0, self.mode):
            # The pilot has moved the switch again, somewhere else: whatever it says now wins. (Reaching
            # self.mode is not a new move - it is the debounced reading catching up with the flip that
            # caused this hand-over, when the FC's heartbeat reported it first.)
            self.restore = False
            return
        self.restore = False
        # One attempt: a retry could land after the pilot has moved the switch again.
        ok = v.set_mode(self.mode, retries=0)
        ctx.log("override", restored=self.mode, over=self.ours, ok=ok)

    def status(self, ctx):
        return {"mode": self.mode}

    def tick(self, ctx):
        if not ctx.vehicle.tel.armed:
            return Transition("DONE", "landed under pilot / FC control")
        if self.restore and self.elapsed(ctx) <= self.RESTORE_WINDOW_S:
            self._try_restore(ctx)
        return None


class Done(State):
    name, airborne = "DONE", False

    def tick(self, ctx):
        tr = flying_unattended(ctx)
        if tr:
            return tr
        if ctx.take_request("reset"):
            return Transition("IDLE", "operator reset")
        return None


def all_states() -> list[State]:
    return [Idle(), Preflight(), Takeoff(), Hover(), NavWaypoints(), TargetSearch(), TargetId(),
            PayloadDrop(), Strike(), ReturnHome(), Land(), Failsafe(), PilotOverride(), Done()]
