"""Small deterministic state machine: one state active at a time, ticked at a fixed rate.

Each tick, in order:
  1. guards   - safety checks that apply to whole groups of states (link lost, low battery, pilot
                took over, ...). The first guard that returns a Transition wins.
  2. timeout  - the state's own deadline, if it set one.
  3. tick()   - the state's logic.
A Transition names the next state, why, and keyword args for its enter(). Every transition is
recorded, so a flight log explains itself.
"""

from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable


@dataclass
class Transition:
    to: str
    reason: str = ""
    args: dict = field(default_factory=dict)


class RunMarker:
    """"Autonomy started the flight that may be in the air now." Set when a mission leaves IDLE, cleared
    once the aircraft is back on the ground and disarmed. With a path it lives in a file, so an
    instance restarted mid-flight (crash, systemd) knows the aircraft is its own and takes it back
    to a failsafe - while a flight somebody else is running from a ground station (a Mission
    Planner AUTO mission, "Fly To Here" in GUIDED) is left alone. Without a path: this process only.
    Only this process writes it, so the file is read once, at start."""

    def __init__(self, path: str | Path | None = None, log: Callable[..., None] = lambda *a, **k: None):
        self.path = Path(path) if path else None
        self.log = log
        self._on = bool(self.path and self.path.exists())

    def __bool__(self) -> bool:
        return self._on

    def set(self):
        self._on = True
        if self.path:
            try:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                self.path.write_text(f"{time.time():.0f}\n")
            except OSError as e:   # never stop a mission over this; a restart just won't take over
                self.log("error", error=f"run marker {self.path}: {e!r}")

    def clear(self):
        if not self._on:
            return
        self._on = False
        if self.path:
            try:
                self.path.unlink(missing_ok=True)
            except OSError as e:
                self.log("error", error=f"run marker {self.path}: {e!r}")


@dataclass
class Context:
    """Everything a state may touch. `data` carries results between states (the locked target,
    which search point we got to, ...); `request` is this tick's operator command, if any (the
    runner hands over one per tick and logs it as ignored if nothing consumed it)."""
    vehicle: Any
    vision: Any
    mission: Any
    clock: Callable[[], float] = time.monotonic
    log: Callable[..., None] = lambda *a, **k: None
    data: dict = field(default_factory=dict)
    request: str | None = None
    marker: RunMarker = field(default_factory=RunMarker)

    def now(self) -> float:
        return self.clock()

    def take_request(self, *names: str) -> str | None:
        """Consume this tick's operator request if it is one of `names`."""
        if self.request in names:
            r, self.request = self.request, None
            return r
        return None


class State:
    name = "STATE"
    airborne = True        # flight guards (link, battery, fence, GNSS, override) apply
    needs_vision = False   # vision-timeout guard applies

    def __init__(self):
        self.t_enter = 0.0
        self.t_ready = 0.0     # when enter() returned
        self.deadline: float | None = None

    def enter(self, ctx: Context, **args) -> Transition | None:
        """Called on entry; may return a Transition to leave immediately (e.g. a command was refused)."""
        return None

    def tick(self, ctx: Context) -> Transition | None:
        return None

    def exit(self, ctx: Context) -> None:
        pass

    def on_timeout(self, ctx: Context) -> Transition:
        return Transition("FAILSAFE", f"{self.name} timed out")

    def set_timeout(self, ctx: Context, seconds: float | None):
        self.deadline = ctx.now() + seconds if seconds else None

    def elapsed(self, ctx: Context) -> float:
        return ctx.now() - self.t_enter

    def status(self, ctx: Context) -> dict:
        """Extra state-specific detail for the operator status page."""
        return {}


Guard = Callable[[Context, State], "Transition | None"]


class StateMachine:
    def __init__(self, states: list[State], initial: str, ctx: Context, guards: list[Guard] = (),
                 on_transition: Callable[[str, Transition], None] | None = None, history: int = 200):
        self.states = {s.name: s for s in states}
        if initial not in self.states:
            raise ValueError(f"unknown initial state {initial}")
        self.ctx = ctx
        self.guards = list(guards)
        self.on_transition = on_transition
        self.history: deque = deque(maxlen=history)
        self.state: State | None = None
        self.reason = ""
        self._initial = initial

    def start(self):
        self._enter(Transition(self._initial, "start"), prev="")

    @property
    def name(self) -> str:
        return self.state.name if self.state else ""

    def tick(self):
        st, ctx = self.state, self.ctx
        tr = None
        for g in self.guards:
            tr = g(ctx, st)
            if tr:
                break
        if tr is None and st.deadline is not None and ctx.now() > st.deadline:
            tr = st.on_timeout(ctx)
        if tr is None:
            tr = st.tick(ctx)
        if tr:
            self.go(tr)

    def go(self, tr: Transition):
        """Leave the current state for tr.to. Entry may chain further transitions (bounded)."""
        for _ in range(10):
            if tr.to not in self.states:
                raise KeyError(f"{self.name} -> unknown state {tr.to!r}")
            prev = self.name
            self.state.exit(self.ctx)
            tr = self._enter(tr, prev)
            if tr is None:
                return
        raise RuntimeError("transition loop: states keep bouncing on entry")

    def _enter(self, tr: Transition, prev: str) -> Transition | None:
        self.state = self.states[tr.to]
        self.state.t_enter = self.ctx.now()
        self.state.deadline = None
        self.reason = tr.reason
        self.history.append({"t": round(time.time(), 2), "from": prev, "to": tr.to, "reason": tr.reason})
        if self.on_transition:
            self.on_transition(prev, tr)
        nxt = self.state.enter(self.ctx, **tr.args)
        # enter() may block on commands (arm, takeoff: seconds over a lossy link); grace periods that
        # wait for telemetry to catch up start here, not at t_enter (audit P8).
        self.state.t_ready = self.ctx.now()
        return nxt
