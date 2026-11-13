"""Failure paths around the state machine: the flight log, the vision receiver's wiring, the bench tools."""

import argparse
from collections import deque

from bonq_autonomy import cli, geo, mission
from bonq_autonomy.autonomy import Autonomy
from bonq_autonomy.vehicle import Telemetry
from bonq_autonomy.vision import UdpVision

HOME = (32.78, -117.07)


def _m(kind="waypoints"):
    d = {"kind": kind, "waypoints": [list(geo.offset(*HOME, 50, 0))] if kind == "waypoints" else [],
         "camera_pitch_deg": 45, "search": {"center": list(geo.offset(*HOME, 60, 0))},
         "fence": {"polygon": [list(geo.offset(*HOME, n, e)) for n, e in ((-200, -200), (200, -200), (200, 200), (-200, 200))]}}
    return mission.from_dict(d)


class _Veh:
    def __init__(self):
        self.tel = Telemetry()
        self.commanded_mode, self.t_mode_commanded = None, 0.0

    def take_mode_events(self):
        return []


class _BrokenFile:
    def write(self, s):
        raise OSError(28, "No space left on device")


# ---- R1: the vision receiver exists whatever the start-up mission is ---------------------------

def test_run_listens_for_vision_even_for_a_waypoints_mission():
    args = argparse.Namespace(sim_vision=False, vision_port=0)
    v = cli._vision_for_run(_m("waypoints"), args, None)
    try:
        assert isinstance(v, UdpVision)
    finally:
        v.close()


def test_vision_used_follows_the_current_mission():
    vision = UdpVision(port=0)
    try:
        a = Autonomy(_Veh(), vision, _m("waypoints"))
        a.sm.start()                                # IDLE: the mission may be swapped
        assert a.status()["vision_used"] is False
        ok, msg = a.replace_mission(_m("payload"))
        assert ok, msg
        assert a.status()["vision_used"] is True
    finally:
        vision.close()


# ---- R2: a failing flight log never raises ---------------------------------------------------

def test_failed_log_writes_are_counted_not_raised():
    a = Autonomy(_Veh(), None, _m())
    a._log = _BrokenFile()
    a.event("transition", reason="x")          # must not raise
    a.event("telemetry", alt=1)
    assert a.log_errors == 2
    errors = [e for e in a.events if e["kind"] == "error"]
    assert len(errors) == 1 and "flight log write failed" in errors[0]["error"]
    assert a.status()["log_errors"] == 2


def test_log_that_cannot_be_opened_does_not_stop_autonomy(tmp_path):
    blocker = tmp_path / "flights"
    blocker.write_text("a file where the log folder should be")
    a = Autonomy(_Veh(), None, _m(), log_path=blocker / "flight.jsonl")
    assert a._log is None
    assert any(e["kind"] == "error" and "can't be opened" in e["error"] for e in a.events)


def test_echo_failure_does_not_raise():
    def echo(rec):
        raise BrokenPipeError

    a = Autonomy(_Veh(), None, _m(), echo=echo)
    a.event("transition", reason="x")


# ---- R6: bonq-auto mav keeps printing once the STATUSTEXT deque is full ----------------------

def test_new_since_survives_a_full_deque():
    d = deque(maxlen=3)
    printed, last = [], None
    for i in range(10):
        d.append((0.0, 6, f"msg {i}"))
        new = cli._new_since(list(d), last)
        printed += [x[2] for x in new]
        last = new[-1] if new else last
    assert printed == [f"msg {i}" for i in range(10)]
    # several arrivals between polls, and a burst bigger than the deque
    for i in range(10, 12):
        d.append((0.0, 6, f"msg {i}"))
    new = cli._new_since(list(d), last)
    assert [x[2] for x in new] == ["msg 10", "msg 11"]
    last = new[-1]
    for i in range(12, 20):
        d.append((0.0, 6, f"msg {i}"))
    assert [x[2] for x in cli._new_since(list(d), last)] == ["msg 17", "msg 18", "msg 19"]
