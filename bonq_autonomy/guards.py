"""Safety checks run before every state tick, in priority order. The first to fire wins.

Each guard covers the states where it matters: the flight guards apply to states with
`airborne = True`, and leave RETURN_HOME / LAND alone where noted (they are already the remedy).
While the aircraft is descending to the ground on purpose (LAND, the STRIKE descent, RETURN_HOME
with end: LAND) nothing turns that into a climb: link loss lands, battery and fence are left to it.
ArduPilot's own failsafes stay configured underneath; these catch problems the FC can't see (a
bad mission, vision gone) and react before the FC's limits are reached.
"""

from __future__ import annotations

from . import geo
from .fsm import Context, State, Transition
from .vision import vision_age

RECOVERING = {"RETURN_HOME", "LAND"}
EXPECT_DISARM = {"RETURN_HOME", "LAND"}
MODE_GRACE_S = 3.0


def descending(ctx: Context, st: State) -> bool:
    """Deliberately on the way down to the ground (an RTL climb would be the wrong reaction)."""
    return (st.name == "LAND" or (st.name == "STRIKE" and getattr(st, "phase", "") == "descend")
            or (st.name == "RETURN_HOME" and ctx.mission.end == "LAND"))


def expects_disarm(st: State) -> bool:
    """States that end with the FC disarming on the ground. STRIKE only once LAND is descending: a
    disarm while still lining up is a kill switch or a crash (audit P9)."""
    return st.name in EXPECT_DISARM or (st.name == "STRIKE" and getattr(st, "phase", "") == "descend")


def operator(ctx: Context, st: State) -> Transition | None:
    """abort -> RTL failsafe, land -> LAND where we are. On the ground, abort cancels preflight.
    Also honoured in PILOT_OVERRIDE: an explicit operator request is a human decision too."""
    if st.name in ("IDLE", "DONE"):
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
    # FAILSAFE keeps re-sending its mode until the link returns; meanwhile the FC's own failsafes
    # (RC / GCS loss) are what protect the aircraft. Mid-descent, the mode to re-send is LAND.
    action = "LAND" if descending(ctx, st) else f.action
    if now - t.t_heartbeat > f.link_timeout_s:
        return Transition("FAILSAFE", "lost the FC link", {"action": action})
    if now - t.t_position > f.link_timeout_s:
        return Transition("FAILSAFE", "FC position telemetry stopped", {"action": action})
    return None


def override(ctx: Context, st: State) -> Transition | None:
    """Mode changed by someone else (pilot or FC failsafe), or disarmed mid-air (kill switch).

    Mode events latched by the vehicle (a heartbeat showing a mode we did not command, the pilot's
    flight-mode switch moving) fire at once, even inside the grace window after one of our own mode
    commands - that is exactly when a pilot's switch flip can get overwritten. They are consumed on
    every tick, so a switch moved on the ground doesn't fire later in flight.

    FAILSAFE is not `airborne` (the flight guards are done with it) but it keeps sending its RTL /
    LAND until the FC acknowledges one - so a mode change by the pilot or the FC in that window
    hands over too, and a retry that landed on top of the pilot's switch is given back."""
    v, t, now = ctx.vehicle, ctx.vehicle.tel, ctx.now()
    events = v.take_mode_events()
    if not st.airborne and st.name != "FAILSAFE":
        return None
    if events:
        src, mode = events[-1]
        who = "pilot moved the flight-mode switch" if src == "switch" else "FC changed mode"
        where = "during failsafe" if st.name == "FAILSAFE" else "outside autonomy"
        # FAILSAFE's un-ACKed RTL / LAND may still reach the FC after the switch flip: that's ours too.
        ours = st.action if st.name == "FAILSAFE" else v.commanded_mode
        return Transition("PILOT_OVERRIDE", f"{who} ({mode or '?'}) {where}",
                          {"mode": mode, "restore": True, "ours": ours})
    if not st.airborne:
        return None
    # The grace counts from the end of enter() (t_ready): TAKEOFF's arm / takeoff can block for
    # seconds, and the 1 Hz heartbeat may still say "disarmed" right after it (audit P8).
    if not t.armed and not expects_disarm(st) and now - max(st.t_enter, st.t_ready) > MODE_GRACE_S:
        return Transition("DONE", "disarmed in flight (kill switch, crash or FC)")
    if (v.commanded_mode and t.mode and t.mode != v.commanded_mode
            and now - v.t_mode_commanded > MODE_GRACE_S):
        return Transition("PILOT_OVERRIDE", f"mode changed to {t.mode} outside autonomy", {"mode": t.mode})
    return None


def gnss(ctx: Context, st: State) -> Transition | None:
    """Untrustworthy position (risk R-18): no 3D fix, too few satellites, an impossible jump between
    fixes, or the EKF flagging a GPS glitch. RTL needs GNSS, so the default reaction is LAND - which
    can't be undone, so the conditions that are states (fix, satellites, EKF flag) must hold for
    failsafe.gnss_bad_s first, as ArduPilot's own EKF failsafe waits ~1 s (audit P2). One 5 Hz sample
    or one 2 Hz EKF report is not enough. A jump is an event (a position step shows in one fix
    only), so it acts at once."""
    t, f, now = ctx.vehicle.tel, ctx.mission.failsafe, ctx.now()
    if not st.airborne or st.name == "LAND":
        ctx.data.pop("t_gnss_bad", None)
        return None
    if t.gps_jump_m > f.max_gps_jump_m:
        return Transition("FAILSAFE", f"GNSS position jumped {t.gps_jump_m:.0f} m between fixes",
                          {"action": f.gps_action})
    why = None
    if t.gps_fix < 3:
        why = f"GNSS fix lost (fix type {t.gps_fix})"
    elif t.sats < max(4, f.min_sats - 3):
        why = f"only {t.sats} satellites"
    elif t.ekf_ok is False:
        why = "EKF reports a bad position solution"
    if why is None:
        ctx.data.pop("t_gnss_bad", None)
        return None
    t0 = ctx.data.setdefault("t_gnss_bad", now)
    if now - t0 >= f.gnss_bad_s:
        return Transition("FAILSAFE", f"{why} for {now - t0:.1f} s", {"action": f.gps_action})
    return None


def geofence(ctx: Context, st: State) -> Transition | None:
    """Our own fence check (risk R-19), independent of the copy programmed into ArduPilot."""
    m = ctx.mission
    if not st.airborne or st.name in RECOVERING or descending(ctx, st) or not m.fence.polygon:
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
    """Remaining % (only as good as BATT_CAPACITY) or per-cell voltage held low for low_voltage_s
    (a short sag on a climb doesn't count)."""
    t, f, now = ctx.vehicle.tel, ctx.mission.failsafe, ctx.now()
    if not st.airborne or st.name in RECOVERING or descending(ctx, st):
        ctx.data.pop("t_low_voltage", None)
        return None
    if t.battery_pct is not None and t.battery_pct < f.min_battery_pct:
        return Transition("FAILSAFE", f"battery {t.battery_pct:.0f}%", {"action": f.action})
    cell = t.cell_voltage(f.cells)
    if cell is None or cell >= f.min_cell_v:
        ctx.data.pop("t_low_voltage", None)
        return None
    t0 = ctx.data.setdefault("t_low_voltage", now)
    if now - t0 >= f.low_voltage_s:
        return Transition("FAILSAFE", f"battery {cell:.2f} V/cell", {"action": f.action})
    return None


def vision(ctx: Context, st: State) -> Transition | None:
    """Camera / detector stopped while we depend on it: the mission can't succeed, come home."""
    if st.needs_vision and (ctx.vision is None or
                            vision_age(ctx.vision, ctx.now()) > ctx.mission.failsafe.vision_timeout_s):
        return Transition("RETURN_HOME", "vision stopped")
    return None


ALL = [operator, fc_link, override, gnss, geofence, battery, vision]
