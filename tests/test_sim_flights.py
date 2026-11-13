"""End-to-end flights: real MavVehicle <-TCP MAVLink-> SimVehicle, SimVision, the full state machine.

Small field and short timers so each flight takes a few seconds of wall time."""

import socket
import threading
import time

import pytest

from bonq_autonomy import geo, mission
from bonq_autonomy import sim as sim_mod
from bonq_autonomy.autonomy import Autonomy
from bonq_autonomy.mavlink import MavVehicle, ml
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
    def __init__(self, m, target=TARGET, decoys=(), seed=0, run_marker=None):
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            port = s.getsockname()[1]
        self.sim = SimVehicle(HOME, f"tcpin:127.0.0.1:{port}", speedup=SPEEDUP).start()
        self.v = MavVehicle(f"tcp:127.0.0.1:{port}")
        assert self.v.wait_connected(10)
        self.vision = SimVision(self.sim, target, cam_pitch_deg=m.camera_pitch_deg, decoys=list(decoys), seed=seed)
        self.auto = Autonomy(self.v, self.vision, m, run_marker=run_marker)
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


def _releases(f):
    return [g for g in f.sim.gripper_log if g[1] == "release"]


def _reasons(f):
    return " | ".join(h["reason"] for h in f.auto.sm.history)


def _wait_auto_confirmed(f):
    """NAV_WAYPOINTS entered and the FC confirmed AUTO (so a pilot flip can't race our command)."""
    f.wait_state("NAV_WAYPOINTS", 30)
    assert f.wait(lambda x: x.v.tel.mode == "AUTO", 5)


def test_failed_log_writes_do_not_stop_the_flight(flight):
    """Audit R2: the SD card filling up mid-flight used to kill the tick loop and the MAVLink reader."""
    class Broken:
        def write(self, s):
            raise OSError(28, "No space left on device")

    f = flight(_mission("waypoints"))
    f.start()
    f.wait_state("NAV_WAYPOINTS", 30)
    f.auto._log = Broken()
    f.wait_state("DONE", 90)
    assert f.auto.sm.reason == "landed"
    assert f.auto.log_errors > 0
    assert f.thread.is_alive() and all(t.is_alive() for t in f.v._threads)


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
    assert f.sim.gripper_log[0][1] == "grab"                              # closed in PREFLIGHT, before arming
    release = _releases(f)
    assert len(release) == 1
    assert geo.distance_m(*TARGET, release[0][2], release[0][3]) < 1.5   # where the aircraft really was
    assert f.auto.ctx.data["payload"]["released"] is True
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
    assert not _releases(f)                                               # nothing dropped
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
    _wait_auto_confirmed(f)
    f.sim.pilot_set_mode("LOITER")
    f.wait_state("PILOT_OVERRIDE", 8)
    time.sleep(2.0)
    assert f.sim.truth()["mode"] == "LOITER"   # we did not fight the pilot
    f.sim.pilot_set_mode("LAND")
    f.wait_state("DONE", 60)


def test_pilot_switch_overwritten_by_our_command_is_given_back(flight):
    """The pilot flips the switch and one of our mode commands lands right after it, so no heartbeat
    ever shows the pilot's mode. The switch itself moved: autonomy yields and restores the mode."""
    f = flight(_mission("waypoints"))
    assert f.wait(lambda x: x.v.fltmode_ch == 6, 5)
    f.start()
    _wait_auto_confirmed(f)
    f.sim.pilot_set_mode("ALT_HOLD")
    f.sim.force_mode("AUTO")
    f.wait_state("PILOT_OVERRIDE", 5)
    assert "flight-mode switch" in f.auto.sm.reason
    assert f.wait(lambda x: x.sim.truth()["mode"] == "ALT_HOLD", 5)


def test_plain_switch_flip_sends_no_mode_command(flight):
    """Audit P1: on a plain flip (nothing of ours overwrote it) PILOT_OVERRIDE sends nothing. The
    restore used to fire on the pre-hand-over heartbeat every time."""
    f = flight(_mission("waypoints"))
    assert f.wait(lambda x: x.v.fltmode_ch == 6, 5)
    f.start()
    _wait_auto_confirmed(f)
    f.sim.pilot_set_mode("ALT_HOLD")
    f.wait_state("PILOT_OVERRIDE", 5)
    time.sleep(2.5)
    assert f.sim.truth()["mode"] == "ALT_HOLD"
    assert not [e for e in f.auto.events if e["kind"] == "override"]


def test_stale_switch_mapping_never_overrides_the_pilot(flight):
    """Audit P1: FLTMODE3 changed on the FC after autonomy read the mapping (a bench session with the
    Pi running). The pilot's switch now selects STABILIZE where autonomy thinks ALT_HOLD: autonomy must
    hand over and leave STABILIZE alone, not command ALT_HOLD on top of it."""
    f = flight(_mission("waypoints"))
    f.start()
    _wait_auto_confirmed(f)
    assert f.v.fltmodes[2] == "ALT_HOLD"
    f.sim.params["FLTMODE3"] = float(sim_mod.MODES["STABILIZE"])
    f.sim.rc_mode_pwm = sim_mod.SWITCH_PWM[2]       # the pilot flips to position 3...
    f.sim.force_mode("STABILIZE")                   # ...which the FC now maps to STABILIZE
    f.wait_state("PILOT_OVERRIDE", 5)
    time.sleep(2.5)
    assert f.sim.truth()["mode"] == "STABILIZE"
    assert not [e for e in f.auto.events if e["kind"] == "override"]


def test_preflight_rereads_the_switch_mapping(flight):
    f = flight(_mission("waypoints"))
    assert f.wait(lambda x: x.v.fltmodes.get(0) == "LOITER", 5)
    f.sim.params["FLTMODE1"] = float(sim_mod.MODES["POSHOLD"])
    f.start()
    f.wait_state("TAKEOFF", 15)
    assert f.v.fltmodes[0] == "POSHOLD"


@pytest.mark.parametrize("muted, check", [("att", "attitude"), ("ekf", "ekf"), ("rc", "mode_switch"),
                                          ("ext", "landed_state")])
def test_preflight_needs_the_telemetry_it_depends_on(flight, muted, check):
    """Audit P4: a stream that never arrives fails PREFLIGHT by name instead of flying without it."""
    f = flight(_mission("waypoints", preflight_timeout_s=4))
    f.sim.mute = {muted}
    time.sleep(3.0)                         # what arrived while connecting has gone stale
    f.v.tel.landed_state = 0                # ...and the landed state was never learned
    f.start()
    f.wait_state("PREFLIGHT", 5)
    f.wait_state("IDLE", 15)
    assert check in f.auto.sm.reason.split("preflight failed: ")[1].split(", ")
    assert not f.sim.truth()["armed"]


def test_unacknowledged_stream_requests_are_retried(flight):
    f = flight(_mission("waypoints"))
    f.sim.drop_acks[ml.MAV_CMD_SET_MESSAGE_INTERVAL] = 2       # both attempts for one stream
    f.v.request_streams(["ATTITUDE"])
    assert f.v.streams_unacked == ["ATTITUDE"]
    assert f.wait(lambda x: x.v.streams_unacked == [], 10)     # the heartbeat loop asked again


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
    _wait_auto_confirmed(f)          # not mid-way through NAV_WAYPOINTS' own AUTO command
    f.sim.drop_link(5.0)
    f.wait_state("FAILSAFE", 8)
    # heartbeat and position stop together: whichever check times out first names it
    assert f.auto.sm.reason in ("lost the FC link", "FC position telemetry stopped")
    assert f.wait(lambda x: x.sim.truth()["mode"] == "RTL", 10)   # sent once the link is back


def test_pilot_switch_during_unacknowledged_failsafe_wins(flight):
    """Link down -> FAILSAFE keeps re-sending RTL. The pilot flips to ALT_HOLD meanwhile: once the link
    is back autonomy must hand over, not land an RTL on top of the pilot's switch."""
    f = flight(_mission("waypoints"))
    f.start()
    _wait_auto_confirmed(f)
    f.sim.drop_link(5.0)
    f.wait_state("FAILSAFE", 8)
    assert not f.auto.sm.state.accepted
    f.sim.pilot_set_mode("ALT_HOLD")
    f.wait_state("PILOT_OVERRIDE", 10)
    assert "during failsafe" in f.auto.sm.reason
    time.sleep(2.0)
    assert f.sim.truth()["mode"] == "ALT_HOLD"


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

    import urllib.error

    f = flight(_mission("payload"), decoys=[DECOY])
    hits = []
    srv = serve(f.auto, host="127.0.0.1", port=0, token="s3cret", actions={"probe": ("Probe", lambda: hits.append(1))})
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    f.auto.extra_status = lambda: {"truth": f.sim.truth(), "target": TARGET, "decoys": [DECOY], "speedup": SPEEDUP}

    def strict(raw):  # what a browser's JSON.parse accepts: no Infinity / NaN
        return json.loads(raw, parse_constant=lambda c: pytest.fail(f"non-standard JSON constant {c}"))

    def post(path, **headers):
        req = urllib.request.Request(base + path, method="POST", headers=headers)
        try:
            return urllib.request.urlopen(req).read()
        except urllib.error.HTTPError as e:
            return e.code

    try:
        assert b"BONQ autonomy" in urllib.request.urlopen(base + "/").read()
        st = strict(urllib.request.urlopen(base + "/status").read())     # before any vision frame
        assert st["vision_used"] and (st["vision_age_s"] is None or st["vision_age_s"] >= 0)
        assert st["token_ok"] is False                                       # the page shows "controls locked"
        req = urllib.request.Request(base + "/status", headers={"X-Token": "s3cret"})
        assert strict(urllib.request.urlopen(req).read())["token_ok"] is True
        req = urllib.request.Request(base + "/status", headers={"X-Token": "s3cr\u00e9t"})
        assert strict(urllib.request.urlopen(req).read())["token_ok"] is False   # non-ASCII: no crash
        assert post("/cmd/start") == 403                                     # no token
        assert post("/cmd/start", **{"X-Token": "s3cret", "Origin": "http://evil.example"}) == 403
        assert post("/sim/probe", **{"X-Token": "s3cret"}) == b"injected" and hits == [1]
        assert post("/cmd/start", **{"X-Token": "s3cret"}) == b"queued"
        f.wait_state("TARGET_SEARCH", 40)
        assert f.wait(lambda x: strict(urllib.request.urlopen(base + "/status").read())["map"]["footprint"], 5)
        st = strict(urllib.request.urlopen(base + "/status").read())
        assert len(st["geometry"]["fence"]) == 4 and len(st["geometry"]["search"]) == 5
        assert st["map"]["trail"] and st["map"]["aircraft"]["armed"]
        assert st["sim"]["actions"] == [["probe", "Probe"]]
    finally:
        srv.shutdown()


def test_mission_editor_on_the_operator_page(flight, tmp_path):
    """Edit the route on the page: bad input and failing checks are refused, a good mission is loaded
    and saved (previous file kept), it is what then flies, and nothing can be saved in flight."""
    import json
    import urllib.error
    import urllib.request

    from bonq_autonomy import mission_edit
    from bonq_autonomy.control import serve

    m = _mission("waypoints")
    path = tmp_path / "field.yaml"
    path.write_text(mission_edit.to_yaml(m))
    f = flight(m)
    srv = serve(f.auto, host="127.0.0.1", port=0, token="s3cret", mission_path=str(path))
    base = f"http://127.0.0.1:{srv.server_address[1]}"

    def post(route, fields, token="s3cret"):
        req = urllib.request.Request(base + route, method="POST", data=json.dumps({"fields": fields}).encode(),
                                     headers={"X-Token": token, "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            body = e.read()
            return e.code, (json.loads(body) if body.startswith(b"{") else body)

    try:
        fields = json.loads(urllib.request.urlopen(base + "/mission").read())["fields"]
        assert len(fields["waypoints"].splitlines()) == 2
        # as the form carries them: 7 decimals (~1 cm)
        new_wps = [mission_edit.parse_point(mission_edit.format_point(geo.offset(*HOME, n, e)))
                   for n, e in ((50, -50), (100, 30))]
        good = {**fields, "waypoints": "\n".join(mission_edit.format_point(p) for p in new_wps)}

        assert post("/mission/check", good, token="wrong")[0] == 403
        code, res = post("/mission/check", {**fields, "waypoints": "32.78, -117.07\nhere"})
        assert code == 200 and not res["ok"] and res["errors"]["waypoints"].startswith("line 2:")
        code, res = post("/mission/check", good)
        assert code == 200 and res["ok"] and res["preview"]["route"] == [list(p) for p in new_wps]

        before = path.read_text()
        outside = {**fields, "waypoints": mission_edit.format_point(geo.offset(*HOME, 900, 0))}
        code, res = post("/mission/save", outside)
        assert code == 400 and any("outside the fence" in p for p in res["problems"])
        assert path.read_text() == before and f.auto.mission == m          # nothing changed

        code, res = post("/mission/save", good)
        assert code == 200 and res["ok"], res
        assert f.wait(lambda x: x.auto.mission.waypoints == new_wps, 2)
        assert mission.load(path) == f.auto.mission
        backups = list((tmp_path / ".mission-backups").iterdir())
        assert len(backups) == 1 and backups[0].read_text() == before

        f.start()
        _wait_auto_confirmed(f)                                            # it flies the edited route
        flown = [(it.x / 1e7, it.y / 1e7) for it in f.sim.mission[1:]          # [0] = home placeholder
                 if it.command == ml.MAV_CMD_NAV_WAYPOINT]
        assert [tuple(round(v, 6) for v in p) for p in flown] == [tuple(round(v, 6) for v in p) for p in new_wps]

        code, res = post("/mission/save", {**good, "name": "changed in flight"})
        assert code == 409 and "only on the ground" in res["message"]
        assert f.auto.mission.name == m.name and mission.load(path).name == m.name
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


# ---- audit fixes (2026-11-06) ------------------------------------------------------------------

def test_takeoff_ack_lost_still_flies(flight):
    """A lost TAKEOFF ACK used to look like a refusal: the retry was rejected mid-climb and the code
    disarmed. Now the climb itself confirms the takeoff."""
    f = flight(_mission("waypoints"))
    f.sim.drop_acks[ml.MAV_CMD_NAV_TAKEOFF] = 1
    f.start()
    f.wait_state("NAV_WAYPOINTS", 30)
    assert "refused takeoff" not in _reasons(f)
    assert f.sim.truth()["armed"]


def test_takeoff_refused_on_the_ground_disarms(flight):
    f = flight(_mission("waypoints"))
    orig = f.sim._command

    def refuse_takeoff(m, now):
        if m.command == ml.MAV_CMD_NAV_TAKEOFF:
            return f.sim._ack(m.command, ml.MAV_RESULT_FAILED)
        return orig(m, now)

    f.sim._command = refuse_takeoff
    f.start()
    f.wait_state("TAKEOFF", 10)
    f.wait_state("IDLE", 10)
    assert "refused takeoff" in f.auto.sm.reason
    assert f.wait(lambda x: not x.sim.truth()["armed"], 5)


@pytest.mark.parametrize("ours, pilot_mode, expect", [(True, None, "FAILSAFE"),
                                                     (True, "ALT_HOLD", "PILOT_OVERRIDE"),
                                                     (False, None, "PILOT_OVERRIDE")])
def test_autonomy_restarted_in_flight(flight, tmp_path, ours, pilot_mode, expect):
    """The autonomy process dies mid-flight and systemd restarts it: the new instance must not sit
    in IDLE while the aircraft holds a GUIDED / AUTO target with nobody steering it. But only a flight
    the run marker says autonomy started is taken back - an aircraft a ground station is flying in
    AUTO (no marker) is watched and left alone."""
    m = _mission("waypoints")
    marker = tmp_path / "autonomy_flying"
    f = flight(m, run_marker=marker)
    f.start()
    _wait_auto_confirmed(f)
    assert marker.exists()
    f.stop.set()                                   # "crash": the old tick loop stops dead
    f.thread.join(timeout=2)
    if not ours:
        marker.unlink()                            # as if a GCS had put it in AUTO, not autonomy
    if pilot_mode:
        f.sim.pilot_set_mode(pilot_mode)
        # a new process starts from a fresh heartbeat (it waits for one before anything else)
        assert f.wait(lambda x: x.v.tel.mode == pilot_mode, 3)
    f.v.commanded_mode, f.v._expected_modes = None, set()     # a new process knows nothing
    f.auto = Autonomy(f.v, f.vision, m, run_marker=marker)
    f.stop = threading.Event()
    f.thread = threading.Thread(target=f.auto.run, args=(f.stop,), daemon=True)
    f.thread.start()
    f.wait_state(expect, 5)
    if expect == "FAILSAFE":
        assert f.wait(lambda x: x.sim.truth()["mode"] == "RTL", 5)
        f.wait_state("DONE", 90)
        assert _on_ground_at(f, *HOME, tol=2.0)
        assert f.wait(lambda x: not marker.exists(), 2)     # landed and disarmed: no longer "ours"
    else:
        kept = pilot_mode or "AUTO"
        time.sleep(1.0)
        assert f.sim.truth()["mode"] == kept                # the pilot / GCS keeps it
        f.auto.request("land")                              # the operator can still act
        f.wait_state("LAND", 5)


def test_rtl_refused_falls_back_to_land(flight):
    f = flight(_mission("waypoints"))
    f.start()
    _wait_auto_confirmed(f)
    f.sim.deny_modes = {"RTL"}
    f.auto.request("abort")
    f.wait_state("FAILSAFE", 5)
    assert f.wait(lambda x: x.sim.truth()["mode"] == "LAND", 10)
    f.wait_state("DONE", 60)
    assert f.auto.sm.reason.startswith("failsafe LAND")


def test_link_loss_during_strike_descent_keeps_landing(flight):
    f = flight(_mission("strike"), seed=3)
    f.start()
    f.wait_state("STRIKE", 120)
    assert f.wait(lambda x: getattr(x.auto.sm.state, "phase", "") == "descend", 30)
    f.sim.drop_link(4.0)
    f.wait_state("FAILSAFE", 8)
    assert f.auto.sm.state.action == "LAND"
    modes = set()
    f.wait(lambda x: modes.add(x.sim.truth()["mode"]) or not x.sim.truth()["armed"], 60)
    assert "RTL" not in modes                       # never climbed away from the target
    assert _on_ground_at(f, *TARGET, tol=1.5)


def test_payload_servo_method_on_a_gripper_output_is_refused(flight):
    """payload.method servo while the FC output is a gripper (SERVO9_FUNCTION 28): ArduPilot refuses
    DO_SET_SERVO. That must be loud, never 'payload released'."""
    f = flight(_mission("payload", payload={"method": "servo"}))
    f.start()
    f.wait_state("PREFLIGHT", 5)
    f.wait_state("IDLE", 20)                                   # hold could not be commanded
    assert "payload_secured" in f.auto.sm.reason
    f.sim.params["SERVO9_FUNCTION"] = 0.0                      # fix the FC: now it flies...
    f.auto.request("start")
    f.wait_state("PAYLOAD_DROP", 120)
    f.sim.params["SERVO9_FUNCTION"] = 28.0                     # ...and breaks again before the drop
    f.wait_state("RETURN_HOME", 30)
    assert "payload NOT dropped" in f.auto.sm.reason
    assert f.auto.ctx.data["payload"]["released"] is False


def test_payload_with_nadir_camera(flight):
    f = flight(_mission("payload", camera_pitch_deg=90))
    f.start()
    f.wait_state("DONE", 150)
    est = f.auto.ctx.data["target"]
    assert geo.distance_m(*TARGET, est["lat"], est["lon"]) < 1.5
    assert len(_releases(f)) == 1
