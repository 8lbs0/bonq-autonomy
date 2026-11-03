"""End-to-end flights: real MavVehicle <-TCP MAVLink-> SimVehicle, SimVision, the full state machine.

Small field and short timers so each flight takes a few seconds of wall time."""

import socket
import threading
import time

import pytest

from bonq_autonomy import geo, mission
from bonq_autonomy.autonomy import Autonomy
from bonq_autonomy.mavlink import MavVehicle
from bonq_autonomy.sim import SimVehicle, SimVision

HOME = (32.78, -117.07)
SPEEDUP = 6.0
SEARCH = geo.offset(*HOME, 60, 60)
TARGET = geo.offset(*SEARCH, 6, -5)
DECOY = geo.offset(*SEARCH, -12, 22)


def _mission(kind="payload", **over):
    d = {"kind": kind, "takeoff_alt_m": 10, "cruise_alt_m": 25, "cruise_speed_ms": 8, "hover_s": 1,
         "preflight_timeout_s": 10, "camera_pitch_deg": 45,
         "waypoints": [list(geo.offset(*HOME, 80, 0)), list(geo.offset(*HOME, 80, 80))] if kind == "waypoints" else [],
         "search": {"center": list(SEARCH), "alt_m": 25, "timeout_s": 60, "relocate_m": 20},
         "target": {"approach_alt_m": 18, "lost_timeout_s": 4, "inspect_s": 8},
         "payload": {"drop_alt_m": 8, "settle_s": 1},
         "strike": {"approach_alt_m": 8},
         "fence": {"polygon": [list(geo.offset(*HOME, n, e)) for n, e in ((-150, -150), (200, -150), (200, 200), (-150, 200))],
                   "max_alt_m": 50}}
    for k, v in over.items():
        if isinstance(v, dict):
            d.setdefault(k, {}).update(v)
        else:
            d[k] = v
    return mission.from_dict(d)


class Flight:
    def __init__(self, m, target=TARGET, decoys=(), seed=0):
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            port = s.getsockname()[1]
        self.sim = SimVehicle(HOME, f"tcpin:127.0.0.1:{port}", speedup=SPEEDUP).start()
        self.v = MavVehicle(f"tcp:127.0.0.1:{port}")
        assert self.v.wait_connected(10)
        self.vision = SimVision(self.sim, target, cam_pitch_deg=m.camera_pitch_deg, decoys=list(decoys), seed=seed)
        self.auto = Autonomy(self.v, self.vision, m)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.auto.run, args=(self.stop,), daemon=True)
        self.thread.start()

    def states(self):
        return [h["to"] for h in self.auto.sm.history]

    def wait(self, pred, timeout=60.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if pred(self):
                return True
            time.sleep(0.05)
        return False

    def wait_state(self, name, timeout=60.0):
        assert self.wait(lambda f: f.auto.sm.name == name, timeout), (name, self.auto.sm.name, self.auto.sm.reason,
                                                                       self.states())

    def start(self):
        time.sleep(0.2)
        self.auto.request("start")

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
        self.vision.close()
        self.v.close()
        self.sim.close()


@pytest.fixture
def flight():
    made = []

    def make(*a, **k):
        f = Flight(*a, **k)
        made.append(f)
        return f

    yield make
    for f in made:
        f.close()


def _on_ground_at(f, lat, lon, tol):
    t = f.sim.truth()
    return not t["armed"] and geo.distance_m(t["lat"], t["lon"], lat, lon) <= tol


def test_waypoint_course(flight):
    f = flight(_mission("waypoints"))
    f.start()
    f.wait_state("DONE", 90)
    assert f.auto.sm.reason == "landed"
    assert f.states() == ["IDLE", "PREFLIGHT", "TAKEOFF", "HOVER", "NAV_WAYPOINTS", "RETURN_HOME", "DONE"]
    assert f.sim.fence and f.sim.params["FENCE_ENABLE"] == 1 and f.sim.params["FENCE_ALT_MAX"] == 50
    assert _on_ground_at(f, *HOME, tol=2.0)


def test_payload_drop_with_decoy(flight):
    f = flight(_mission("payload"), decoys=[DECOY])
    f.start()
    f.wait_state("DONE", 120)
    est = f.auto.ctx.data["target"]
    assert geo.distance_m(*TARGET, est["lat"], est["lon"]) < 1.0
    release = [s for s in f.sim.servo_log if s[2] == 1900]
    assert len(release) == 1
    assert geo.distance_m(*TARGET, release[0][3], release[0][4]) < 1.5   # where the aircraft really was
    assert "PAYLOAD_DROP" in f.states() and f.states()[-2:] == ["RETURN_HOME", "DONE"]
    # the decoy must never have been taken for the target
    assert geo.distance_m(*DECOY, est["lat"], est["lon"]) > 10


def test_strike_lands_on_target(flight):
    f = flight(_mission("strike"), decoys=[DECOY], seed=3)
    f.start()
    f.wait_state("DONE", 120)
    assert f.auto.sm.reason.startswith("strike complete")
    assert _on_ground_at(f, *TARGET, tol=1.5)


def test_no_target_search_times_out_and_comes_home(flight):
    f = flight(_mission("payload", search={"timeout_s": 15}), target=None)
    f.start()
    f.wait_state("DONE", 90)
    assert "search timed out" in " ".join(h["reason"] for h in f.auto.sm.history)
    assert not [s for s in f.sim.servo_log if s[2] == 1900]               # nothing dropped
    assert _on_ground_at(f, *HOME, tol=2.0)


def test_operator_abort_returns_home(flight):
    f = flight(_mission("waypoints"))
    f.start()
    f.wait_state("NAV_WAYPOINTS", 30)
    f.auto.request("abort")
    f.wait_state("FAILSAFE", 5)
    assert f.wait(lambda x: x.sim.truth()["mode"] == "RTL", 5)
    f.wait_state("DONE", 90)
    assert _on_ground_at(f, *HOME, tol=2.0)


def test_pilot_override_stops_autonomy(flight):
    f = flight(_mission("waypoints"))
    f.start()
    f.wait_state("NAV_WAYPOINTS", 30)
    f.sim.pilot_set_mode("LOITER")
    f.wait_state("PILOT_OVERRIDE", 8)
    time.sleep(2.0)
    assert f.sim.truth()["mode"] == "LOITER"   # we did not fight the pilot
    f.sim.pilot_set_mode("LAND")
    f.wait_state("DONE", 60)


def test_gps_glitch_lands(flight):
    f = flight(_mission("waypoints"))
    f.start()
    f.wait_state("NAV_WAYPOINTS", 30)
    f.sim.gps_glitch(60.0)
    f.wait_state("FAILSAFE", 5)
    assert "GNSS position jumped" in f.auto.sm.reason
    assert f.wait(lambda x: x.sim.truth()["mode"] == "LAND", 5)
    f.wait_state("DONE", 60)


def test_low_battery_returns_home(flight):
    f = flight(_mission("waypoints"))
    f.start()
    f.wait_state("NAV_WAYPOINTS", 30)
    f.sim.set_battery(20)
    f.wait_state("FAILSAFE", 5)
    assert "battery" in f.auto.sm.reason
    assert f.wait(lambda x: x.sim.truth()["mode"] == "RTL", 5)


def test_fc_link_loss_then_recovery(flight):
    f = flight(_mission("waypoints"))
    f.start()
    f.wait_state("NAV_WAYPOINTS", 30)
    f.sim.drop_link(5.0)
    f.wait_state("FAILSAFE", 8)
    assert "link" in f.auto.sm.reason
    assert f.wait(lambda x: x.sim.truth()["mode"] == "RTL", 10)   # sent once the link is back


def test_vision_loss_comes_home(flight):
    f = flight(_mission("payload"), target=None)
    f.start()
    f.wait_state("TARGET_SEARCH", 40)
    f.vision.enabled = False
    f.wait_state("RETURN_HOME", 10)
    assert f.auto.sm.reason == "vision stopped"


def test_preflight_fails_without_gps(flight):
    f = flight(_mission("waypoints"))
    f.sim.gps_fix = 1
    f.start()
    f.wait_state("PREFLIGHT", 5)
    f.wait_state("IDLE", 20)
    assert "gps" in f.auto.sm.reason
    assert not f.sim.truth()["armed"]


def test_bad_mission_is_refused(flight):
    m = _mission("waypoints", waypoints=[list(geo.offset(*HOME, 400, 0))])   # outside the fence
    f = flight(m)
    f.start()
    time.sleep(1.0)
    assert f.auto.sm.name == "IDLE" and not f.sim.truth()["armed"]
    assert any("outside the fence" in p for p in f.auto.ctx.data["last_error"])


def test_operator_page_and_map(flight):
    import json
    import urllib.request

    from bonq_autonomy.control import serve

    f = flight(_mission("payload"), decoys=[DECOY])
    hits = []
    srv = serve(f.auto, host="127.0.0.1", port=0, actions={"probe": ("Probe", lambda: hits.append(1))})
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    f.auto.extra_status = lambda: {"truth": f.sim.truth(), "target": TARGET, "decoys": [DECOY], "speedup": SPEEDUP}
    try:
        assert b"BONQ autonomy" in urllib.request.urlopen(base + "/").read()
        post = lambda path: urllib.request.urlopen(urllib.request.Request(base + path, method="POST")).read()
        assert post("/sim/probe") == b"injected" and hits == [1]
        assert post("/cmd/start") == b"queued"
        f.wait_state("TARGET_SEARCH", 40)
        assert f.wait(lambda x: json.loads(urllib.request.urlopen(base + "/status").read())["map"]["footprint"], 5)
        st = json.loads(urllib.request.urlopen(base + "/status").read())
        assert len(st["geometry"]["fence"]) == 4 and len(st["geometry"]["search"]) == 5
        assert st["map"]["trail"] and st["map"]["aircraft"]["armed"]
        assert st["sim"]["actions"] == [["probe", "Probe"]]
    finally:
        srv.shutdown()


def test_fc_reboot_telemetry_recovers(flight):
    """Seen with ArduPilot SITL: after an FC restart heartbeats return but telemetry streams don't
    until they are requested again."""
    f = flight(_mission("waypoints"))
    assert f.wait(lambda x: time.monotonic() - x.v.tel.t_position < 0.5, 5)
    f.sim.reboot()
    assert f.wait(lambda x: time.monotonic() - x.v.tel.t_position > 2.0, 5)      # frozen...
    assert f.wait(lambda x: time.monotonic() - x.v.tel.t_position < 0.5, 10)     # ...then recovered


def test_stale_telemetry_in_flight_is_a_failsafe(flight):
    f = flight(_mission("waypoints"))
    f.start()
    f.wait_state("NAV_WAYPOINTS", 30)
    f.sim.reboot()
    f.v._t_streams = time.monotonic() + 60          # suppress the automatic re-request for this test
    f.wait_state("FAILSAFE", 8)
    assert f.auto.sm.reason == "FC position telemetry stopped"
