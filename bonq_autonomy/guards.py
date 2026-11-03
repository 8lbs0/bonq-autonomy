"""Safety checks run before every state tick, in priority order. The first to fire wins.

Each guard covers the states where it matters: the flight guards apply to states with
`airborne = True`, and leave RETURN_HOME / LAND alone where noted (they are already the remedy).
ArduPilot's own failsafes stay configured underneath; these catch problems the FC can't see (a
bad mission, vision gone) and react before the FC's limits are reached.
"""

from __future__ import annotations

from . import geo
from .fsm import Context, State, Transition
from .vision import vision_age

RECOVERING = {"RETURN_HOME", "LAND"}
EXPECT_DISARM = {"RETURN_HOME", "LAND", "STRIKE"}
MODE_GRACE_S = 3.0


def operator(ctx: Context, st: State) -> Transition | None:
    """abort -> RTL failsafe, land -> LAND where we are. On the ground, abort cancels preflight."""
    if st.name in ("IDLE", "DONE", "PILOT_OVERRIDE"):
        return None
    r = ctx.take_request("abort", "land")
    if r is None:
        return None
    if st.name == "PREFLIGHT":
        return Transition("IDLE", f"operator {r}")
    if r == "land":
        return None if st.name == "LAND" else Transition("LAND", "operator land")
    if st.name in ("FAILSAFE", "RETURN_HOME"):
        return None
    return Transition("FAILSAFE", "operator abort", {"action": "RTL"})


def fc_link(ctx: Context, st: State) -> Transition | None:
    t, f, now = ctx.vehicle.tel, ctx.mission.failsafe, ctx.now()
    if not st.airborne:
        return None
    if now - t.t_heartbeat > f.link_timeout_s:
        # FAILSAFE keeps re-sending its mode until the link returns; meanwhile the FC's own
        # failsafes (RC / GCS loss) are what protect the aircraft.
        return Transition("FAILSAFE", "lost the FC link", {"action": f.action})
    if now - t.t_position > f.link_timeout_s:
        return Transition("FAILSAFE", "FC position telemetry stopped", {"action": f.action})
    return None


def override(ctx: Context, st: State) -> Transition | None:
    """Mode changed by someone else (pilot or FC failsafe), or disarmed mid-air (kill switch)."""
    if not st.airborne:
        return None
    v, t, now = ctx.vehicle, ctx.vehicle.tel, ctx.now()
    if not t.armed and st.name not in EXPECT_DISARM and now - st.t_enter > MODE_GRACE_S:
        return Transition("DONE", "disarmed in flight (kill switch, crash or FC)")
    if (v.commanded_mode and t.mode and t.mode != v.commanded_mode
            and now - v.t_mode_commanded > MODE_GRACE_S):
        return Transition("PILOT_OVERRIDE", f"mode changed to {t.mode} outside autonomy", {"mode": t.mode})
    return None


def gnss(ctx: Context, st: State) -> Transition | None:
    """Untrustworthy position (risk R-18): no 3D fix, too few satellites, an impossible jump between
    fixes, or the EKF flagging a GPS glitch. RTL needs GNSS, so the default reaction is LAND."""
    if not st.airborne or st.name == "LAND":
        return None
    t, f = ctx.vehicle.tel, ctx.mission.failsafe
    why = None
    if t.gps_fix < 3:
        why = f"GNSS fix lost (fix type {t.gps_fix})"
    elif t.sats < max(4, f.min_sats - 3):
        why = f"only {t.sats} satellites"
    elif t.gps_jump_m > f.max_gps_jump_m:
        why = f"GNSS position jumped {t.gps_jump_m:.0f} m between fixes"
    elif t.ekf_ok is False:
        why = "EKF reports a bad position solution"
    return Transition("FAILSAFE", why, {"action": f.gps_action}) if why else None


def geofence(ctx: Context, st: State) -> Transition | None:
    """Our own fence check (risk R-19), independent of the copy programmed into ArduPilot."""
    m = ctx.mission
    if not st.airborne or st.name in RECOVERING or not m.fence.polygon:
        return None
    t = ctx.vehicle.tel
    if t.lat is None:
        return None
    if not geo.point_in_polygon(t.lat, t.lon, m.fence.polygon):
        return Transition("FAILSAFE", "outside the geofence", {"action": m.fence.action})
    if t.alt_rel is not None and t.alt_rel > m.fence.max_alt_m:
        return Transition("FAILSAFE", f"above the fence ceiling ({t.alt_rel:.0f} m)", {"action": m.fence.action})
    return None


def battery(ctx: Context, st: State) -> Transition | None:
    t, f = ctx.vehicle.tel, ctx.mission.failsafe
    if st.airborne and st.name not in RECOVERING and t.battery_pct is not None and t.battery_pct < f.min_battery_pct:
        return Transition("FAILSAFE", f"battery {t.battery_pct:.0f}%", {"action": f.action})
    return None


def vision(ctx: Context, st: State) -> Transition | None:
    """Camera / detector stopped while we depend on it: the mission can't succeed, come home."""
    if st.needs_vision and (ctx.vision is None or
                            vision_age(ctx.vision, ctx.now()) > ctx.mission.failsafe.vision_timeout_s):
        return Transition("RETURN_HOME", "vision stopped")
    return None


ALL = [operator, fc_link, override, gnss, geofence, battery, vision]
