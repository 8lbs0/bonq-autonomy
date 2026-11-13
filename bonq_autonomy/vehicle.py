"""What the state machine knows about, and can ask of, the flight controller.

`Vehicle` is the interface; `mavlink.MavVehicle` implements it over MAVLink (serial to the FC, or TCP
to ArduPilot SITL / the built-in simulator). Times are time.monotonic() seconds on this machine.
"""

from __future__ import annotations

import bisect
import math
import threading
from collections import deque
from dataclasses import dataclass, field, fields


# MAV_LANDED_STATE
LANDED_UNKNOWN, ON_GROUND, IN_AIR, TAKING_OFF, LANDING = 0, 1, 2, 3, 4


@dataclass
class Telemetry:
    t_heartbeat: float = 0.0
    mode: str = ""
    armed: bool = False
    t_position: float = 0.0
    lat: float | None = None
    lon: float | None = None
    alt_rel: float | None = None          # m above home (EKF)
    alt_amsl: float | None = None
    vn: float = 0.0                       # m/s NED
    ve: float = 0.0
    vd: float = 0.0
    roll: float = 0.0                     # rad
    pitch: float = 0.0
    yaw: float = 0.0
    gps_fix: int = 0                      # GPS_FIX_TYPE: 3 = 3D
    sats: int = 0
    hdop: float | None = None
    gps_jump_m: float = 0.0               # last raw-fix step not explained by the reported velocity (R-18)
    gps_bad_packets: int = 0              # raw fixes rejected as malformed
    rangefinder_m: float | None = None    # downward rangefinder (LiDAR), raw distance
    rangefinder_max_m: float | None = None
    t_rangefinder: float = 0.0
    battery_pct: float | None = None
    voltage: float | None = None
    home: tuple[float, float, float] | None = None
    landed_state: int = 0                 # MAV_LANDED_STATE: 0 unknown, 1 on ground, 2 in air, 3 takeoff, 4 landing
    ekf_ok: bool | None = None
    # When each of these last arrived (0 = never): PREFLIGHT checks the telemetry it depends on (audit P4)
    t_attitude: float = 0.0
    t_ekf: float = 0.0
    t_rc: float = 0.0                     # RC_CHANNELS with a valid reading on the flight-mode channel
    mission_current: int = -1
    mission_reached: int = -1
    statustext: deque = field(default_factory=lambda: deque(maxlen=20))

    @property
    def ground_speed(self) -> float:
        return math.hypot(self.vn, self.ve)

    def agl(self, now: float, max_age: float = 0.5) -> float | None:
        """Height above ground: rangefinder (tilt-corrected) when fresh and plausible, else altitude
        above home. A reading is not trusted while the EKF puts us well above the sensor's range
        (the TF-Luna reaches ~8 m), so a stuck or saturated LiDAR can't shrink the world."""
        fresh = self.rangefinder_m is not None and now - self.t_rangefinder < max_age
        above_range = (self.alt_rel is not None and self.rangefinder_max_m is not None
                       and self.alt_rel > 1.2 * self.rangefinder_max_m)
        if fresh and not above_range:
            return self.rangefinder_m * math.cos(self.roll) * math.cos(self.pitch)
        return self.alt_rel

    def cell_voltage(self, cells: int) -> float | None:
        return self.voltage / cells if self.voltage is not None and cells > 0 else None

    def flying(self) -> bool:
        """Armed and off the ground, as far as the FC's telemetry says."""
        if not self.armed:
            return False
        if self.landed_state in (IN_AIR, TAKING_OFF, LANDING):
            return True
        return self.landed_state == LANDED_UNKNOWN and self.alt_rel is not None and self.alt_rel > 2.0

    def as_dict(self) -> dict:
        # Field by field (not dataclasses.asdict, which deep-copies): the MAVLink reader thread keeps
        # writing to this object, and list() of a deque is atomic where a Python-level copy is not.
        d = {f.name: getattr(self, f.name) for f in fields(self)}
        d["statustext"] = list(self.statustext)[-5:]
        return d


@dataclass(frozen=True)
class Pose:
    t: float
    lat: float
    lon: float
    alt_rel: float
    roll: float
    pitch: float
    yaw: float


class PoseHistory:
    """Recent position and attitude samples, so a camera frame can be paired with the pose at the
    moment it was captured rather than when it was processed (at 20 deg/s yaw, 70 ms of latency is
    1.4 deg of bearing error - several metres on the ground at 30 m)."""

    def __init__(self, seconds: float = 5.0):
        self.seconds = seconds
        self._pos: deque = deque()   # (t, lat, lon, alt)
        self._att: deque = deque()   # (t, roll, pitch, yaw)
        self._lock = threading.Lock()

    def add_position(self, t, lat, lon, alt):
        with self._lock:
            self._pos.append((t, lat, lon, alt))
            while self._pos and self._pos[0][0] < t - self.seconds:
                self._pos.popleft()

    def add_attitude(self, t, roll, pitch, yaw):
        with self._lock:
            self._att.append((t, roll, pitch, yaw))
            while self._att and self._att[0][0] < t - self.seconds:
                self._att.popleft()

    @staticmethod
    def _interp(samples, t, angle_idx=()):
        times = [s[0] for s in samples]
        i = bisect.bisect_left(times, t)
        if i <= 0:
            return samples[0][1:]
        if i >= len(samples):
            return samples[-1][1:]
        a, b = samples[i - 1], samples[i]
        f = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        out = []
        for k in range(1, len(a)):
            if k in angle_idx:
                d = (b[k] - a[k] + math.pi) % (2 * math.pi) - math.pi
                out.append(a[k] + f * d)
            else:
                out.append(a[k] + f * (b[k] - a[k]))
        return tuple(out)

    def at(self, t: float, max_gap: float = 0.5) -> Pose | None:
        """Interpolated pose at time t, or None if there is no sample within max_gap of it."""
        with self._lock:
            if not self._pos or not self._att:
                return None
            if not (self._pos[0][0] - max_gap <= t <= self._pos[-1][0] + max_gap and
                    self._att[0][0] - max_gap <= t <= self._att[-1][0] + max_gap):
                return None
            lat, lon, alt = self._interp(self._pos, t)
            roll, pitch, yaw = self._interp(self._att, t, angle_idx=(1, 2, 3))
        return Pose(t, lat, lon, alt, roll, pitch, yaw)


class Vehicle:
    """Commands return True when the FC acknowledged them. Position targets are fire-and-forget."""

    tel: Telemetry
    poses: PoseHistory
    commanded_mode: str | None = None
    t_mode_commanded: float = 0.0
    last_mode_denied: bool = False         # the last set_mode() was explicitly refused (not just unanswered)

    def take_mode_events(self) -> list[tuple[str, str]]:
        """Mode changes nobody here asked for since the last call, as (source, mode): ("fc", mode) when
        a heartbeat showed a mode autonomy did not command, ("switch", mode) when the pilot moved the
        transmitter's flight-mode switch. Consumed on read."""
        return []

    def mode_is_foreign(self) -> bool:
        """The FC is in a mode autonomy neither commanded nor was leaving."""
        return False

    def switch_mode(self) -> str | None:
        """The mode the transmitter's flight-mode switch selects now, if known."""
        return None

    def read_mode_switch(self) -> bool:
        """(Re-)learn which RC channel is the flight-mode switch and what each position selects.
        True if the FC answered."""
        return False

    def set_mode(self, mode: str, timeout: float = 1.5, retries: int = 2) -> bool: raise NotImplementedError
    def arm(self) -> bool: raise NotImplementedError
    def disarm(self) -> bool: raise NotImplementedError
    def takeoff(self, alt_m: float) -> bool: raise NotImplementedError

    def goto(self, lat: float, lon: float, alt_rel: float, yaw_deg: float | None = None,
             yaw_rate_dps: float | None = None) -> None: raise NotImplementedError

    def set_speed(self, ms: float) -> bool: raise NotImplementedError
    def set_servo(self, channel: int, pwm: int) -> bool: raise NotImplementedError
    def gripper(self, release: bool) -> bool: raise NotImplementedError
    def upload_route(self, points: list[tuple[float, float]], alt_rel: float, speed_ms: float) -> int: raise NotImplementedError
    def upload_fence(self, polygon: list[tuple[float, float]]) -> bool: raise NotImplementedError
    def get_param(self, name: str, timeout: float = 2.0) -> float | None: raise NotImplementedError
    def set_param(self, name: str, value: float, timeout: float = 2.0) -> bool: raise NotImplementedError
    def request_home(self) -> bool: raise NotImplementedError
    def close(self) -> None: pass
