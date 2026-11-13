"""Runs the mission state machine: tick loop, operator requests, flight log, status snapshot."""

from __future__ import annotations

import json
import threading
import time
from collections import deque
from pathlib import Path

from . import guards, mapview
from .fsm import Context, RunMarker, StateMachine, Transition
from .states import all_states
from .vision import vision_age

REQUESTS = ("start", "abort", "land", "reset")
GROUND_STATES = ("IDLE", "DONE")       # where the mission may be swapped (mission editor)
STATUS_PERIOD_S = 0.2


class Autonomy:
    def __init__(self, vehicle, vision, mission, log_path: str | Path | None = None, tick_hz: float = 10.0,
                 echo=None, run_marker: str | Path | None = None):
        self.vehicle, self.vision, self.mission = vehicle, vision, mission
        self.tick_hz = tick_hz
        self.echo = echo
        self.events: deque = deque(maxlen=100)
        self._log = None
        self.log_errors = 0                        # failed flight-log writes (SD card full / read-only)
        self._lock = threading.Lock()
        log_problem = None
        if log_path:
            try:
                Path(log_path).parent.mkdir(parents=True, exist_ok=True)
                self._log = open(log_path, "a", buffering=1)
            except OSError as e:   # fly without a log rather than not at all (audit R2)
                log_problem = f"flight log {log_path} can't be opened, running without it: {e!r}"
        self._pending: deque = deque()
        self.ctx = Context(vehicle, vision, mission, log=self.event, marker=RunMarker(run_marker, log=self.event))
        self.sm = StateMachine(all_states(), "IDLE", self.ctx, guards.ALL, on_transition=self._on_transition)
        self._next_telemetry = 0.0
        self.trail: deque = deque(maxlen=900)      # [lat, lon] at 2 Hz, for the map
        self._next_trail = 0.0
        self.extra_status = None                   # optional callable -> dict (the simulator's ground truth)
        # The operator page reads a snapshot built on the tick thread between ticks, so it never sees
        # a state halfway through enter() or a deque the tick is appending to.
        self._snapshot: dict | None = None
        self._snapshot_error = ""
        self._next_snapshot = 0.0
        self._running = False
        self._mission_swap = None                  # (mission, done Event, result dict) from the editor
        if log_problem:
            self.event("error", error=log_problem)

    # ---- logging -----------------------------------------------------------------------------

    def event(self, kind: str, **fields):
        """Record an event. Never raises: it is called from the tick loop's and the MAVLink reader's
        own error handlers, so a failing write here would stop both (audit R2)."""
        rec = {"t": round(time.time(), 3), "kind": kind, "state": self.sm.name if hasattr(self, "sm") else "", **fields}
        self.events.append(rec)
        if self._log:
            try:
                self._log.write(json.dumps(rec, default=str) + "\n")
            except (OSError, ValueError) as e:
                # Keep trying on later events (space may be freed), but only report the first failure.
                self.log_errors += 1
                if self.log_errors == 1:
                    err = {"t": rec["t"], "kind": "error", "state": rec["state"],
                           "error": f"flight log write failed, continuing without it: {e!r}"}
                    self.events.append(err)
                    self._echo(err)
        if kind != "telemetry":
            self._echo(rec)

    def _echo(self, rec: dict):
        if self.echo:
            try:
                self.echo(rec)
            except Exception:  # noqa: BLE001 - stdout gone (closed pipe): the flight goes on
                pass

    def _on_transition(self, prev: str, tr: Transition):
        self.event("transition", **{"from": prev, "to": tr.to, "reason": tr.reason})

    # ---- control -----------------------------------------------------------------------------

    def request(self, name: str) -> bool:
        if name not in REQUESTS:
            return False
        with self._lock:
            self._pending.append(name)
        self.event("request", request=name)
        return True

    def replace_mission(self, m, timeout: float = 3.0) -> tuple[bool, str]:
        """Load an edited mission. Applied on the tick thread between ticks, and only on the ground
        (IDLE / DONE and disarmed), so no state ever sees the mission change under it."""
        item = (m, threading.Event(), {})
        with self._lock:
            if self._mission_swap is not None:
                return False, "another mission change is in progress"
            self._mission_swap = item
        if not self._running:
            self._apply_mission_swap()
        if not item[1].wait(timeout):
            with self._lock:
                if self._mission_swap is item:     # never picked up: withdraw it
                    self._mission_swap = None
                    return False, "the mission software did not respond"
            item[1].wait(1.0)                      # picked up just now: let it finish
        return item[2].get("ok", False), item[2].get("msg", "the mission software did not respond")

    def _apply_mission_swap(self):
        with self._lock:
            item, self._mission_swap = self._mission_swap, None
        if item is None:
            return
        m, done, result = item
        if self.sm.name not in GROUND_STATES or self.vehicle.tel.armed:
            result.update(ok=False, msg=f"only on the ground (IDLE or DONE, disarmed); now {self.sm.name or '?'}")
        else:
            self.mission = self.ctx.mission = m
            self._next_snapshot = 0.0              # rebuild the status snapshot at the end of this tick
            self.event("mission_loaded", name=m.name, mission_kind=m.kind, route_points=len(m.route()))
            result.update(ok=True, msg="loaded")
        done.set()

    def step(self):
        """One tick: apply an edited mission (on the ground), hand over at most one operator request,
        run guards + state, log telemetry."""
        self._apply_mission_swap()
        with self._lock:
            self.ctx.request = self._pending.popleft() if self._pending else None
        self.sm.tick()
        if self.ctx.request:
            self.event("ignored", request=self.ctx.request)
            self.ctx.request = None
        now = time.monotonic()
        t = self.vehicle.tel
        if now >= self._next_trail and t.lat is not None and t.armed:
            self._next_trail = now + 0.5
            self.trail.append([round(t.lat, 7), round(t.lon, 7)])
        if self._log and now >= self._next_telemetry:
            self._next_telemetry = now + 0.5
            t = self.vehicle.tel
            self.event("telemetry", mode=t.mode, armed=t.armed, lat=t.lat, lon=t.lon, alt=t.alt_rel,
                       yaw=round(t.yaw, 3), gs=round(t.ground_speed, 2), batt=t.battery_pct, volt=t.voltage,
                       fix=t.gps_fix, sats=t.sats, agl=t.agl(now))
        if now >= self._next_snapshot:
            self._next_snapshot = now + STATUS_PERIOD_S
            try:
                self._snapshot = self._build_status()
                self._snapshot_error = ""
            except Exception as e:  # the status page must never take the flight down with it
                if repr(e) != self._snapshot_error:   # once per distinct error, not 5x a second
                    self._snapshot_error = repr(e)
                    self.event("error", error=f"status: {e!r}")

    def run(self, stop: threading.Event, until=None):
        """Tick at tick_hz until `stop` is set (or until(self) is true)."""
        self.sm.start()
        self._running = True
        period = 1.0 / self.tick_hz
        nxt = time.monotonic()
        while not stop.is_set():
            try:
                self.step()
            except Exception as e:  # never let a bug in one state stop the loop silently
                self.event("error", error=repr(e))
                st = self.sm.state
                if st.airborne:
                    # Mid-descent the failsafe is LAND: a bug must not turn a descent into a climb (audit P10).
                    args = {"action": "LAND"} if guards.descending(self.ctx, st) else {}
                    try:
                        self.sm.go(Transition("FAILSAFE", f"autonomy error: {e!r}", args))
                    except Exception as e2:  # noqa: BLE001 - FAILSAFE's own entry failing: try again next tick
                        self.event("error", error=f"entering FAILSAFE: {e2!r}")
            if until and until(self):
                break
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
            nxt = max(nxt, time.monotonic() - period)
        self._running = False

    # ---- status ------------------------------------------------------------------------------

    def status(self) -> dict:
        """Latest snapshot while the tick loop runs; built on the spot when it doesn't."""
        if self._running and self._snapshot is not None:
            return self._snapshot
        return self._build_status()

    def _build_status(self) -> dict:
        st, t, now = self.sm.state, self.vehicle.tel, time.monotonic()
        return {
            "state": st.name if st else "",
            "since_s": round(now - st.t_enter, 1) if st else 0,
            "reason": self.sm.reason,
            "detail": st.status(self.ctx) if st else {},
            "mission": self.mission.summary(),
            "target": self.ctx.data.get("target"),
            "result": {k: self.ctx.data[k] for k in ("payload", "strike", "last_error") if k in self.ctx.data},
            "vision_used": self.vision is not None and self.mission.needs_target,
            "log_errors": self.log_errors,
            "vision_age_s": round(vision_age(self.vision, now), 2) if self.vision else None,
            "telemetry": {k: v for k, v in t.as_dict().items() if not k.startswith("t_")}
                         | {"link_age_s": round(now - t.t_heartbeat, 1), "agl": t.agl(now)},
            "history": list(self.sm.history)[-15:],
            "geometry": mapview.geometry(self),
            "map": mapview.live(self),
            "sim": self.extra_status() if self.extra_status else None,
        }
