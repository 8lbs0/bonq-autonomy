import json
import math
import random
import socket
import time
from pathlib import Path

import pytest

from bonq_autonomy import geo, mission
from bonq_autonomy.fsm import Context, State, StateMachine, Transition
from bonq_autonomy.vehicle import PoseHistory
from bonq_autonomy.vision import UdpVision, parse

HOME = (32.78, -117.07)
MISSIONS = Path(__file__).parent.parent / "missions"


# ---- geo ---------------------------------------------------------------------------------------

def test_offset_roundtrip():
    lat, lon = geo.offset(*HOME, 120.0, -75.0)
    n, e = geo.ne_offset(*HOME, lat, lon)
    assert n == pytest.approx(120.0, abs=0.01) and e == pytest.approx(-75.0, abs=0.01)
    assert geo.bearing_deg(*HOME, *geo.offset(*HOME, 0, 50)) == pytest.approx(90, abs=0.01)


def test_camera_straight_down_centre_is_below():
    n, e, slant = geo.ground_point(0, 0, 30.0, 0, 0, 0.7, cam_pitch_deg=90)
    assert (n, e, slant) == pytest.approx((0, 0, 30), abs=1e-6)


def test_camera_45_level_centre_hits_ahead():
    n, e, _ = geo.ground_point(0, 0, 30.0, 0, 0, math.radians(90), cam_pitch_deg=45)  # facing east
    assert n == pytest.approx(0, abs=1e-6) and e == pytest.approx(30, abs=1e-6)
    # image bottom = closer to the aircraft, image right = south when facing east
    _, e_low, _ = geo.ground_point(0, 20, 30.0, 0, 0, math.radians(90), 45)
    n_right, _, _ = geo.ground_point(20, 0, 30.0, 0, 0, math.radians(90), 45)
    assert e_low < 30 and n_right < 0


def test_ray_above_horizon_is_none():
    assert geo.ground_point(0, -50, 30.0, 0, 0, 0, cam_pitch_deg=30) is None
    assert geo.ground_point(0, 0, 30.0, 0, 0, 0, cam_pitch_deg=0) is None


@pytest.mark.parametrize("seed", range(20))
def test_projection_roundtrip(seed):
    r = random.Random(seed)
    roll, pitch, yaw = r.uniform(-0.3, 0.3), r.uniform(-0.3, 0.3), r.uniform(-math.pi, math.pi)
    cam, agl = r.uniform(30, 90), r.uniform(5, 60)
    n, e = r.uniform(-40, 40), r.uniform(-40, 40)
    p = geo.project_to_camera(n, e, agl, roll, pitch, yaw, cam)
    if p is None:
        return
    g = geo.ground_point(p[0], p[1], agl, roll, pitch, yaw, cam)
    assert g is not None
    assert g[0] == pytest.approx(n, abs=1e-6) and g[1] == pytest.approx(e, abs=1e-6)
    assert g[2] == pytest.approx(p[2], abs=1e-6)


def test_point_in_polygon():
    sq = [geo.offset(*HOME, n, e) for n, e in ((-100, -100), (100, -100), (100, 100), (-100, 100))]
    assert geo.point_in_polygon(*HOME, sq)
    assert not geo.point_in_polygon(*geo.offset(*HOME, 150, 0), sq)


# ---- mission -----------------------------------------------------------------------------------

@pytest.mark.parametrize("path", sorted(MISSIONS.glob("*.yaml")), ids=lambda p: p.name)
def test_example_missions_are_valid(path):
    assert mission.load(path).problems() == []


def _base(**kw):
    d = {"kind": "waypoints", "waypoints": [list(geo.offset(*HOME, 50, 0))],
         "fence": {"polygon": [list(geo.offset(*HOME, n, e)) for n, e in ((-200, -200), (200, -200), (200, 200), (-200, 200))]}}
    d.update(kw)
    return d


def test_mission_problems():
    assert mission.from_dict(_base()).problems() == []
    assert any("outside the fence" in p for p in mission.from_dict(_base(waypoints=[list(geo.offset(*HOME, 500, 0))])).problems())
    assert any("geofence" in p for p in mission.from_dict(_base(fence={})).problems())
    assert any("search.center" in p for p in mission.from_dict(_base(kind="payload")).problems())
    assert any("cruise_alt_m" in p for p in mission.from_dict(_base(cruise_alt_m=150)).problems())
    with pytest.raises(ValueError, match="unknown key"):
        mission.from_dict(_base(cruise_alt=30))
    with pytest.raises(ValueError, match="unknown key"):
        mission.from_dict(_base(target={"diamter_m": 1}))


def test_search_points_ring():
    m = mission.from_dict(_base(kind="payload", search={"center": list(geo.offset(*HOME, 50, 50)), "relocate_m": 25,
                                                        "max_relocations": 4}))
    pts = m.search_points()
    assert len(pts) == 5
    assert all(geo.distance_m(*pts[0], *p) == pytest.approx(25, abs=0.1) for p in pts[1:])


# ---- vision wire format ------------------------------------------------------------------------

PACKET = {"v": 1, "t_mono": 12.5, "seq": 7, "w": 1280, "h": 720, "f_px": 518.3, "infer_ms": 14.0,
          "detections": [{"label": "red_candidate", "score": 0.4, "diameter_px": 8, "bearing_deg": [1, 2]},
                         {"label": "red_circle", "score": 0.9, "diameter_px": 30, "bearing_deg": [3, 4]},
                         {"label": "red_circle", "score": 0.9, "diameter_px": 30},           # no bearing
                         {"label": "person", "score": 0.9, "bearing_deg": [0, 0]}]}          # not ours


def test_parse_packet():
    f = parse(json.dumps(PACKET).encode())
    assert (f.t, f.seq, f.f_px) == (12.5, 7, 518.3)
    assert [s.label for s in f.sightings] == ["red_circle", "red_candidate"]  # confirmed first, unusable dropped
    assert f.sightings[0].confirmed and f.sightings[0].bearing == (3.0, 4.0)


@pytest.mark.parametrize("bad", [b"not json", b"{}", json.dumps({**PACKET, "v": 2}).encode(),
                                 json.dumps({**PACKET, "detections": [{"label": "red_circle", "bearing_deg": [1]}]}).encode()])
def test_parse_rejects_malformed(bad):
    with pytest.raises(ValueError):
        parse(bad)


def test_udp_vision_receives_and_survives_garbage():
    v = UdpVision(port=0)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(b"garbage", ("127.0.0.1", v.port))
            s.sendto(json.dumps(PACKET).encode(), ("127.0.0.1", v.port))
            deadline = time.monotonic() + 2
            while v.latest() is None and time.monotonic() < deadline:
                time.sleep(0.01)
        assert v.latest().seq == 7 and v.bad_packets == 1
    finally:
        v.close()


# ---- pose history ------------------------------------------------------------------------------

def test_pose_interpolation_wraps_yaw():
    h = PoseHistory()
    h.add_position(0.0, 32.0, -117.0, 10.0)
    h.add_position(1.0, 32.001, -117.0, 20.0)
    h.add_attitude(0.0, 0.0, 0.0, math.radians(170))
    h.add_attitude(1.0, 0.0, 0.0, math.radians(-170))
    p = h.at(0.5)
    assert p.alt_rel == pytest.approx(15.0) and p.lat == pytest.approx(32.0005)
    assert abs(geo.wrap180(math.degrees(p.yaw) - 180)) < 1e-6  # through 180, not through 0
    assert h.at(5.0) is None


# ---- state machine core ------------------------------------------------------------------------

class _A(State):
    name = "A"

    def tick(self, ctx):
        return Transition("B", "go") if ctx.data.get("go") else None


class _B(State):
    name = "B"

    def enter(self, ctx, bounce=False, **_):
        self.set_timeout(ctx, 5)
        return Transition("C", "bounced") if bounce else None


class _C(State):
    name = "C"


def test_fsm_paths():
    now = [0.0]
    ctx = Context(None, None, None, clock=lambda: now[0])
    sm = StateMachine([_A(), _B(), _C()], "A", ctx,
                      guards=[lambda c, s: Transition("C", "guard") if c.data.get("trip") and s.name == "A" else None])
    sm.start()
    ctx.data["trip"] = True
    ctx.data["go"] = True
    sm.tick()
    assert sm.name == "C" and sm.reason == "guard"            # guards beat the state's own tick
    sm.go(Transition("B", "x", {"bounce": True}))
    assert sm.name == "C" and sm.reason == "bounced"          # entry can chain on
    assert [h["to"] for h in sm.history] == ["A", "C", "B", "C"]


def test_fsm_timeout_to_unknown_state_raises():
    now = [0.0]
    ctx = Context(None, None, None, clock=lambda: now[0])
    sm = StateMachine([_A(), _B(), _C()], "B", ctx)
    sm.start()
    now[0] = 6.0
    with pytest.raises(KeyError):
        sm.tick()


def test_agl_ignores_rangefinder_beyond_its_range():
    from bonq_autonomy.vehicle import Telemetry
    t = Telemetry(alt_rel=30.0, rangefinder_m=7.6, rangefinder_max_m=8.0, t_rangefinder=10.0)
    assert t.agl(10.1) == 30.0                       # EKF says 30 m: the 8 m LiDAR can't be right
    t.alt_rel = 6.0
    assert t.agl(10.1) == pytest.approx(7.6)         # within range: LiDAR wins
    assert t.agl(11.0) == 6.0                        # stale: fall back


# ---- audit fixes (2026-11-06) ------------------------------------------------------------------

@pytest.mark.parametrize("bad", [b"[1]", b"null", b"5", b'"x"',
                                 json.dumps({**PACKET, "detections": ["red_circle"]}).encode(),
                                 json.dumps({**PACKET, "detections": {"a": 1}}).encode(),
                                 json.dumps({**PACKET, "t_mono": float("nan")}).encode(),
                                 json.dumps({**PACKET, "f_px": float("inf")}).encode(),
                                 json.dumps({**PACKET, "w": 0}).encode(),
                                 json.dumps({**PACKET, "detections": [{"label": "red_circle", "bearing_deg": [1, float("nan")]}]}).encode(),
                                 json.dumps({**PACKET, "detections": [{"label": "red_circle", "bearing_deg": [100, 0]}]}).encode()])
def test_parse_rejects_non_objects_and_non_finite(bad):
    with pytest.raises(ValueError):
        parse(bad)


def test_udp_vision_survives_anything_and_refuses_future_frames():
    v = UdpVision(port=0)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            for junk in (b"[]", b"null", b"\xff\xfe", json.dumps({**PACKET, "detections": [5]}).encode()):
                s.sendto(junk, ("127.0.0.1", v.port))
            s.sendto(json.dumps({**PACKET, "seq": 8, "t_mono": time.monotonic() + 60}).encode(), ("127.0.0.1", v.port))
            s.sendto(json.dumps({**PACKET, "t_mono": time.monotonic()}).encode(), ("127.0.0.1", v.port))
            deadline = time.monotonic() + 2
            while v.latest() is None and time.monotonic() < deadline:
                time.sleep(0.01)
        assert v.latest().seq == 7                      # the thread is still alive and took the good one
        assert v.bad_packets == 4 and v.clock_errors == 1
    finally:
        v.close()


def test_mission_values_are_type_checked():
    with pytest.raises(ValueError, match="takeoff_alt_m must be a number"):
        mission.from_dict(_base(takeoff_alt_m="15"))
    with pytest.raises(ValueError, match="confirm_hits must be a whole number"):
        mission.from_dict(_base(target={"confirm_hits": 2.5}))
    with pytest.raises(ValueError, match="upload must be true or false"):
        mission.from_dict(_base(fence={"polygon": _base()["fence"]["polygon"], "upload": "yes"}))
    with pytest.raises(ValueError, match=r"waypoints\[0\] must be \[lat, lon\]"):
        mission.from_dict(_base(waypoints=[[32.7]]))
    m = mission.from_dict(_base(takeoff_alt_m=12, failsafe={"min_battery_pct": 35}))
    assert isinstance(m.takeoff_alt_m, float) and m.failsafe.min_battery_pct == 35.0


def test_mission_range_checks():
    probs = mission.from_dict(_base(cruise_speed_ms=0, target={"confirm_hits": 0}, payload={"method": "magnet"})).problems()
    assert any("cruise_speed_ms" in p for p in probs)
    assert any("confirm_hits" in p for p in probs)
    assert any("payload.method" in p for p in probs)


def test_target_missions_need_a_measured_camera_pitch():
    d = _base(kind="payload", search={"center": list(geo.offset(*HOME, 50, 50))})
    assert any("camera_pitch_deg is not set" in p for p in mission.from_dict(d).problems())
    assert mission.from_dict({**d, "camera_pitch_deg": 90}).problems() == []
    assert mission.from_dict(_base()).problems() == []      # waypoints: not needed
    # 0 = forward camera: the approach divided by tan(0); a few degrees put the stand-off 100s of m out
    for pitch in (0, 5, 19.9):
        assert any("too shallow" in p for p in mission.from_dict({**d, "camera_pitch_deg": pitch}).problems())
    assert mission.from_dict({**d, "camera_pitch_deg": 20}).problems() == []


def test_servo_keys_without_servo_method_are_refused():
    """An old-template mission (servo / release_pwm / hold_pwm, no method) must not silently become a
    DO_GRIPPER mission."""
    d = _base(kind="payload", camera_pitch_deg=45, search={"center": list(geo.offset(*HOME, 50, 50))})
    with pytest.raises(ValueError, match="only apply to method: servo.*not set"):
        mission.from_dict({**d, "payload": {"servo": 9, "release_pwm": 1900, "hold_pwm": 1100}})
    with pytest.raises(ValueError, match="method is 'gripper'"):
        mission.from_dict({**d, "payload": {"method": "gripper", "servo": 10}})
    assert mission.from_dict({**d, "payload": {"method": "servo", "servo": 10}}).payload.servo == 10
    assert mission.from_dict({**d, "payload": {"method": "gripper"}}).problems() == []


def test_waypoints_mission_ignores_unused_target_altitudes():
    """A low fence used to reject a waypoints mission because of the default search.alt_m of 30."""
    fence = {**_base()["fence"], "max_alt_m": 25}
    assert mission.from_dict(_base(cruise_alt_m=20, fence=fence)).problems() == []


def test_status_json_is_strict():
    from bonq_autonomy.control import to_json
    out = to_json({"vision_age_s": float("inf"), "x": [float("nan"), 1.5], "t": (1, 2)})
    assert json.loads(out) == {"vision_age_s": None, "x": [None, 1.5], "t": [1, 2]}


def test_mode_switch_bands_match_ardupilot():
    from bonq_autonomy.mavlink import mode_switch_position
    assert [mode_switch_position(p) for p in (1000, 1230, 1231, 1360, 1361, 1490, 1491, 1620, 1621, 1749, 1750, 2000)] \
        == [0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5]


class _Veh:
    def __init__(self, **tel):
        from bonq_autonomy.vehicle import Telemetry
        self.tel = Telemetry(**tel)
        self.commanded_mode, self.t_mode_commanded = None, 0.0

    def take_mode_events(self):
        return []


def _guard_ctx(now, **tel):
    m = mission.from_dict(_base())
    t = {"t_heartbeat": now[0], "t_position": now[0], "armed": True, "lat": HOME[0], "lon": HOME[1],
         "alt_rel": 20.0, "gps_fix": 3, "sats": 12, **tel}
    return Context(_Veh(**t), None, m, clock=lambda: now[0])


def test_battery_guard_uses_sustained_cell_voltage():
    from bonq_autonomy import guards
    from bonq_autonomy.states import NavWaypoints
    now = [100.0]
    ctx = _guard_ctx(now, voltage=6 * 3.3, battery_pct=None)      # % unknown: voltage still protects
    st = NavWaypoints()
    assert guards.battery(ctx, st) is None                         # a sag, not yet sustained
    now[0] += 3.5
    tr = guards.battery(ctx, st)
    assert tr and tr.to == "FAILSAFE" and "V/cell" in tr.reason
    ctx.vehicle.tel.voltage = 6 * 3.9
    now[0] += 1
    assert guards.battery(ctx, st) is None and "t_low_voltage" not in ctx.data


def test_descents_are_never_turned_into_rtl():
    from bonq_autonomy import guards
    from bonq_autonomy.states import Land, NavWaypoints, Strike
    now = [100.0]
    ctx = _guard_ctx(now, t_heartbeat=90.0)                        # link lost 10 s ago
    strike = Strike()
    strike.phase = "descend"
    assert guards.fc_link(ctx, strike).args["action"] == "LAND"
    assert guards.fc_link(ctx, Land()).args["action"] == "LAND"
    assert guards.fc_link(ctx, NavWaypoints()).args["action"] == "RTL"
    ctx.vehicle.tel.battery_pct = 5
    assert guards.battery(ctx, strike) is None                     # finish the descent


def test_telemetry_flying():
    from bonq_autonomy.vehicle import IN_AIR, ON_GROUND, Telemetry
    assert Telemetry(armed=True, landed_state=IN_AIR).flying()
    assert not Telemetry(armed=True, landed_state=ON_GROUND, alt_rel=10).flying()
    assert not Telemetry(armed=False, landed_state=IN_AIR).flying()
    assert Telemetry(armed=True, alt_rel=10).flying()              # landed state unknown: altitude decides
