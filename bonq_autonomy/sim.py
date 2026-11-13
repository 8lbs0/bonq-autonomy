"""Built-in simulator: a fake ArduCopter that speaks real MAVLink over TCP, and a fake camera.

Enough of ArduCopter's behaviour to exercise the whole autonomy stack end to end on a laptop:
modes (GUIDED, AUTO, LOITER, RTL, LAND, STABILIZE...), arming, takeoff, position targets with yaw /
yaw rate, AUTO missions with MISSION_ITEM_REACHED, mission + fence upload, parameters, the gripper
(DO_GRIPPER) and servo commands - refused on an output assigned to a function, like ArduPilot -,
the transmitter's flight-mode switch (RC_CHANNELS), its own geofence breach -> RTL, battery drain,
and fault injection (GPS glitch, link drop, pilot mode change, refused modes, lost ACKs).
Kinematics are a point mass with speed / climb / acceleration limits. The parameters mirror the real
FC's (params/bonq_fc.param) where autonomy depends on them.

It is NOT ArduPilot SITL. Use SITL (same --connect, e.g. tcp:127.0.0.1:5760) before flying.
It listens on TCP like SITL does (pymavlink's udpout binds to its destination port on Windows, so
UDP between two endpoints on one Windows machine collides).

`speedup` makes the vehicle move faster than real time; the autonomy's own timers stay real time.
Velocities are reported as observed on the wall clock (x speedup), so telemetry stays consistent.
"""

from __future__ import annotations

import json
import math
import os
import random
import socket
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

from . import geo  # noqa: E402
from .vision import VisionFrame, VisionSource, parse  # noqa: E402

ml = mavutil.mavlink
MODES = {name: num for num, name in mavutil.mode_mapping_acm.items()}
ARMABLE = {"GUIDED", "LOITER", "STABILIZE", "ALT_HOLD", "POSHOLD"}
HOLDING = {"LOITER", "STABILIZE", "ALT_HOLD", "POSHOLD", "BRAKE"}
HOME_AMSL = 100.0
# Flight-mode switch positions (FLTMODE1..6, as in params/bonq_fc.param) and a PWM in each band.
# The switch starts low (LOITER), where it sits while autonomy flies.
FLTMODES = ("LOITER", "LOITER", "ALT_HOLD", "ALT_HOLD", "RTL", "LAND")
SWITCH_PWM = (1100, 1300, 1425, 1555, 1685, 1850)
CELLS = 6


class SimVehicle:
    def __init__(self, home: tuple[float, float], connect: str = "tcpin:127.0.0.1:5760", speedup: float = 1.0,
                 rate_hz: float = 50.0, speed_ms: float = 8.0, battery_drain_pct_min: float = 3.0, seed: int = 0):
        self.conn = mavutil.mavlink_connection(connect, source_system=1, source_component=1)
        # drop_link() must silence everything, not only the periodic streams: one-shot messages
        # (MISSION_ITEM_REACHED, STATUSTEXT) used to leak through a "dead" link.
        raw_write = self.conn.write
        self.conn.write = lambda buf: None if time.monotonic() < self.link_down_until else raw_write(buf)
        self.speedup, self.rate_hz = speedup, rate_hz
        self.home = home
        self.lat, self.lon, self.alt = home[0], home[1], 0.0
        self.vn = self.ve = self.vd = 0.0
        self.roll = self.pitch = self.yaw = 0.0
        self.armed, self.mode = False, "STABILIZE"
        self.goal: tuple[float, float, float] | None = None
        self.goal_yaw: float | None = None      # deg
        self.yaw_rate: float | None = None      # deg/s
        self.t_yaw_rate = 0.0
        self.speed = speed_ms
        self.climb, self.sink, self.land_speed, self.accel = 2.5, 1.5, 1.0, 4.0
        self.mission: list = []
        self.mission_seq = 0
        self.fence: list = []
        self.rtl_phase = None
        self.params = {"FENCE_ENABLE": 0.0, "FENCE_TYPE": 7.0, "FENCE_ALT_MAX": 100.0, "FENCE_ACTION": 1.0,
                       "RTL_ALT": 1500.0, "WPNAV_SPEED": speed_ms * 100,
                       "GRIP_ENABLE": 1.0, "SERVO9_FUNCTION": 28.0,      # payload release = gripper, as on the FC
                       "FLTMODE_CH": 6.0,
                       **{f"FLTMODE{i + 1}": float(MODES[m]) for i, m in enumerate(FLTMODES)}}
        self.servo: dict[int, int] = {}
        self.servo_log: list[tuple[float, int, int, float, float]] = []  # (t, ch, pwm, lat, lon)
        self.gripper_log: list[tuple[float, str, float, float]] = []      # (t, "release" | "grab", lat, lon)
        self.rc_mode_pwm = SWITCH_PWM[0]
        self.deny_modes: set[str] = set()       # fault injection: refuse these modes (e.g. RTL without home)
        self.drop_acks: dict[int, int] = {}     # fault injection: command id -> number of ACKs to swallow
        self.mute: set[str] = set()             # fault injection: streams not sent ("att", "ekf", "rc", "ext", ...)
        self.battery = 100.0
        self.drain = battery_drain_pct_min / 60.0
        self.gps_fix, self.sats = 3, 14
        self.gps_offset = (0.0, 0.0)
        self.link_down_until = 0.0
        self.streaming = True     # False after reboot() until someone sends SET_MESSAGE_INTERVAL
        self._upload = None
        self._peer = (1, 191)
        self._t0 = time.monotonic()
        self._next: dict[str, float] = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="sim-vehicle")

    # ---- public: lifecycle, truth, fault injection -------------------------------------------

    def start(self):
        self._thread.start()
        return self

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        self.conn.close()

    def truth(self) -> dict:
        with self._lock:
            return {"lat": self.lat, "lon": self.lon, "alt": self.alt, "roll": self.roll, "pitch": self.pitch,
                    "yaw": self.yaw, "armed": self.armed, "mode": self.mode}

    def pilot_set_mode(self, mode: str):
        """As if the pilot flipped the transmitter's mode switch (the switch moves too when `mode` is
        one of its positions)."""
        with self._lock:
            if mode in FLTMODES:
                self.rc_mode_pwm = SWITCH_PWM[FLTMODES.index(mode)]
            self._set_mode(mode)

    def force_mode(self, mode: str):
        """The FC changes mode with the switch staying put - e.g. a companion's mode command landing
        right after a pilot's switch flip."""
        with self._lock:
            self._set_mode(mode)

    def gps_glitch(self, north_m: float, east_m: float = 0.0):
        self.gps_offset = (north_m, east_m)

    def drop_link(self, seconds: float):
        self.link_down_until = time.monotonic() + seconds

    def reboot(self):
        """Like an FC brown-out: heartbeats resume at once, telemetry streams only when requested again."""
        self.streaming = False

    def set_battery(self, pct: float):
        self.battery = pct

    def respawn(self):
        """Back on the ground at home with a full battery and clean GPS (only while disarmed)."""
        with self._lock:
            if self.armed:
                return
            self.lat, self.lon, self.alt = self.home[0], self.home[1], 0.0
            self.vn = self.ve = self.vd = self.yaw = 0.0
            self.battery, self.gps_offset, self.mode = 100.0, (0.0, 0.0), "STABILIZE"

    # ---- loop --------------------------------------------------------------------------------

    def _loop(self):
        last = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            dt, last = (now - last) * self.speedup, now
            link_up = now >= self.link_down_until
            while True:
                try:
                    m = self.conn.recv_match(blocking=False)
                except OSError:
                    m = None
                if m is None:
                    break
                if link_up and m.get_type() != "BAD_DATA":
                    with self._lock:
                        self._handle(m, now)
            with self._lock:
                self._step(dt, now)
                if link_up:
                    self._emit(now)
            time.sleep(1.0 / self.rate_hz)

    def _due(self, name: str, hz: float, now: float) -> bool:
        if name in self.mute:
            return False
        if now >= self._next.get(name, 0.0):
            self._next[name] = now + 1.0 / hz
            return True
        return False

    # ---- MAVLink in --------------------------------------------------------------------------

    def _ack(self, cmd, result):
        if self.drop_acks.get(cmd, 0) > 0:
            self.drop_acks[cmd] -= 1
            return
        self.conn.mav.command_ack_send(cmd, result)

    def _text(self, text: str, severity=ml.MAV_SEVERITY_INFO):
        self.conn.mav.statustext_send(severity, text.encode()[:50])

    def _set_mode(self, mode: str) -> bool:
        if mode not in MODES:
            return False
        self.mode = mode
        self.goal_yaw = self.yaw_rate = None
        if mode == "GUIDED" or mode in HOLDING:
            self.goal = (self.lat, self.lon, self.alt)
        elif mode == "AUTO":
            self.mission_seq = max(self.mission_seq, 1)
        elif mode == "RTL":
            self.rtl_phase = "climb"
        return True

    def _handle(self, m, now):
        t = m.get_type()
        if t == "HEARTBEAT":
            self._peer = (m.get_srcSystem(), m.get_srcComponent())
        elif t == "COMMAND_LONG":
            self._command(m, now)
        elif t == "SET_MODE":
            name = mavutil.mode_mapping_acm.get(m.custom_mode)
            self._set_mode(name) if name else None
        elif t == "SET_POSITION_TARGET_GLOBAL_INT" and self.mode == "GUIDED":
            self.goal = (m.lat_int / 1e7, m.lon_int / 1e7, m.alt)
            self.goal_yaw = math.degrees(m.yaw) if not m.type_mask & (1 << 10) else None
            if not m.type_mask & (1 << 11):
                self.yaw_rate, self.t_yaw_rate = math.degrees(m.yaw_rate), now
            else:
                self.yaw_rate = None
        elif t == "MISSION_COUNT":
            self._upload = {"type": m.mission_type, "n": m.count, "items": []}
            self._request_item(0)
        elif t == "MISSION_ITEM_INT" and self._upload and m.mission_type == self._upload["type"]:
            up = self._upload
            if m.seq == len(up["items"]):
                up["items"].append(m)
                if len(up["items"]) < up["n"]:
                    self._request_item(m.seq + 1)
                else:
                    if up["type"] == ml.MAV_MISSION_TYPE_FENCE:
                        self.fence = [(it.x / 1e7, it.y / 1e7) for it in up["items"]]
                    else:
                        self.mission, self.mission_seq = up["items"], 0
                    self.conn.mav.mission_ack_send(*self._peer, ml.MAV_MISSION_ACCEPTED, mission_type=up["type"])
                    self._upload = None
        elif t == "PARAM_SET":
            self.params[m.param_id] = m.param_value
            self._param_value(m.param_id)
        elif t == "PARAM_REQUEST_READ" and m.param_id in self.params:
            self._param_value(m.param_id)

    def _request_item(self, seq):
        self.conn.mav.mission_request_int_send(*self._peer, seq, mission_type=self._upload["type"])

    def _param_value(self, name):
        names = sorted(self.params)
        self.conn.mav.param_value_send(name.encode(), self.params[name], ml.MAV_PARAM_TYPE_REAL32,
                                       len(names), names.index(name))

    def _command(self, m, now):
        c, OK, NO = m.command, ml.MAV_RESULT_ACCEPTED, ml.MAV_RESULT_DENIED
        if c == ml.MAV_CMD_COMPONENT_ARM_DISARM:
            if m.param1 == 1:
                ok = self.mode in ARMABLE and self.gps_fix >= 3 and self.battery > 10
                if ok:
                    self.armed = True
                else:
                    self._text(f"Arm: mode {self.mode} or GPS not ready", ml.MAV_SEVERITY_CRITICAL)
                self._ack(c, OK if ok else NO)
            else:
                ok = self.alt < 0.3 or m.param2 == 21196
                self.armed = self.armed and not ok
                self._ack(c, OK if ok else NO)
        elif c == ml.MAV_CMD_NAV_TAKEOFF:
            ok = self.mode == "GUIDED" and self.armed and self.alt < 1.0
            if ok:
                self.goal = (self.lat, self.lon, m.param7)
            self._ack(c, OK if ok else ml.MAV_RESULT_FAILED)
        elif c == ml.MAV_CMD_DO_SET_MODE:
            name = mavutil.mode_mapping_acm.get(int(m.param2))
            if name in self.deny_modes:
                self._text(f"Flight mode change failed: {name}", ml.MAV_SEVERITY_WARNING)
                self._ack(c, NO)
            else:
                self._ack(c, OK if name and self._set_mode(name) else NO)
        elif c == ml.MAV_CMD_DO_SET_SERVO:
            ch = int(m.param1)
            if self.params.get(f"SERVO{ch}_FUNCTION", 0.0) not in (0.0, 1.0):
                self._ack(c, ml.MAV_RESULT_FAILED)   # ArduPilot: output is assigned to a function
                return
            self.servo[ch] = int(m.param2)
            self.servo_log.append((now, ch, int(m.param2), self.lat, self.lon))
            self._ack(c, OK)
        elif c == ml.MAV_CMD_DO_GRIPPER:
            if not self.params.get("GRIP_ENABLE"):
                self._ack(c, ml.MAV_RESULT_FAILED)
                return
            action = "release" if int(m.param2) == ml.GRIPPER_ACTION_RELEASE else "grab"
            self.gripper_log.append((now, action, self.lat, self.lon))
            self._ack(c, OK)
        elif c == ml.MAV_CMD_DO_CHANGE_SPEED:
            self.speed = m.param2 if m.param2 > 0 else self.speed
            self._ack(c, OK)
        elif c == ml.MAV_CMD_SET_MESSAGE_INTERVAL:
            self.streaming = True
            self._ack(c, OK)
        elif c in (ml.MAV_CMD_REQUEST_MESSAGE, ml.MAV_CMD_GET_HOME_POSITION):
            self._send_home()
            self._ack(c, OK)
        elif c == ml.MAV_CMD_MISSION_START:
            self._ack(c, OK if self._set_mode("AUTO") else NO)
        else:
            self._ack(c, ml.MAV_RESULT_UNSUPPORTED)

    # ---- physics -----------------------------------------------------------------------------

    def _step(self, dt: float, now: float):
        if not self.armed:
            self.vn = self.ve = self.vd = 0.0
            self.roll = self.pitch = 0.0
            return
        self.battery = max(0.0, self.battery - self.drain * dt)
        goal, speed = self._goal(now)
        if goal is None:
            return
        n, e = geo.ne_offset(self.lat, self.lon, goal[0], goal[1])
        dist = math.hypot(n, e)
        want = min(speed, 0.8 * dist)
        wn, we = (n / dist * want, e / dist * want) if dist > 1e-3 else (0.0, 0.0)
        dvn, dve = wn - self.vn, we - self.ve
        dv = math.hypot(dvn, dve)
        if dv > self.accel * dt:
            dvn, dve = dvn / dv * self.accel * dt, dve / dv * self.accel * dt
        self.vn, self.ve = self.vn + dvn, self.ve + dve
        if self.mode == "LAND" or (self.mode == "RTL" and self.rtl_phase == "land"):
            vz = -self.land_speed
        else:
            vz = max(-self.sink, min(self.climb, goal[2] - self.alt))
        self.vd = -vz
        self.lat, self.lon = geo.offset(self.lat, self.lon, self.vn * dt, self.ve * dt)
        self.alt = max(0.0, self.alt + vz * dt)
        self._step_yaw(dt, now)
        h = self.yaw  # tilt into the direction of travel
        fwd = self.vn * math.cos(h) + self.ve * math.sin(h)
        right = -self.vn * math.sin(h) + self.ve * math.cos(h)
        self.pitch, self.roll = -0.02 * fwd, 0.02 * right
        if self.alt <= 0.0 and vz < 0:
            self.armed = False  # ArduCopter disarms itself after landing
            self.alt = 0.0
            self._text("Landed, disarmed")
        self._check_fence()

    def _goal(self, now):
        if self.mode == "AUTO":
            while 0 < self.mission_seq < len(self.mission):
                it = self.mission[self.mission_seq]
                if it.command == ml.MAV_CMD_DO_CHANGE_SPEED:
                    self.speed = it.param2 if it.param2 > 0 else self.speed
                    self.mission_seq += 1
                    continue
                if it.command == ml.MAV_CMD_NAV_TAKEOFF:
                    wp = (self.lat, self.lon, it.z)
                else:
                    wp = (it.x / 1e7, it.y / 1e7, it.z)
                if geo.distance_m(self.lat, self.lon, wp[0], wp[1]) < 2.0 and abs(self.alt - wp[2]) < 1.0:
                    self.conn.mav.mission_item_reached_send(self.mission_seq)
                    self.goal = wp
                    self.mission_seq += 1
                    continue
                return wp, self.speed
            return self.goal, self.speed
        if self.mode == "RTL":
            rtl_alt = max(self.alt, self.params["RTL_ALT"] / 100) if self.rtl_phase == "climb" else self.goal[2]
            if self.rtl_phase == "climb":
                self.goal = (self.lat, self.lon, rtl_alt)
                if self.alt >= rtl_alt - 0.5:
                    self.rtl_phase, self.goal = "return", (self.home[0], self.home[1], rtl_alt)
            elif self.rtl_phase == "return" and geo.distance_m(self.lat, self.lon, *self.home) < 1.0:
                self.rtl_phase = "land"
            return self.goal, self.speed
        if self.mode == "LAND":
            return (self.lat, self.lon, 0.0), 0.0
        return self.goal, self.speed

    def _step_yaw(self, dt, now):
        if self.yaw_rate is not None and now - self.t_yaw_rate < 1.0:
            self.yaw += math.radians(self.yaw_rate) * dt
        else:
            target = self.goal_yaw
            if target is None and math.hypot(self.vn, self.ve) > 1.0:
                target = math.degrees(math.atan2(self.ve, self.vn))
            if target is not None:
                err = geo.wrap180(target - math.degrees(self.yaw))
                step = max(-90 * dt, min(90 * dt, err))
                self.yaw += math.radians(step)
        self.yaw = (self.yaw + math.pi) % (2 * math.pi) - math.pi

    def _check_fence(self):
        if not self.params["FENCE_ENABLE"] or self.mode in ("RTL", "LAND") or self.alt < 1.0:
            return
        outside = self.fence and not geo.point_in_polygon(self.lat, self.lon, self.fence)
        if outside or self.alt > self.params["FENCE_ALT_MAX"]:
            self._set_mode("RTL" if self.params["FENCE_ACTION"] == 1 else "LAND")
            self._text("Fence breach", ml.MAV_SEVERITY_CRITICAL)

    # ---- MAVLink out -------------------------------------------------------------------------

    def _send_home(self):
        self.conn.mav.home_position_send(int(self.home[0] * 1e7), int(self.home[1] * 1e7), int(HOME_AMSL * 1000),
                                         0, 0, 0, [1, 0, 0, 0], 0, 0, 0)

    def _emit(self, now):
        mav, boot = self.conn.mav, int((now - self._t0) * 1000) & 0xFFFFFFFF
        if self._due("hb", 1, now):
            base = ml.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (ml.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            mav.heartbeat_send(ml.MAV_TYPE_QUADROTOR, ml.MAV_AUTOPILOT_ARDUPILOTMEGA, base, MODES[self.mode],
                               ml.MAV_STATE_ACTIVE if self.armed else ml.MAV_STATE_STANDBY)
        if not self.streaming:
            return
        if self._due("pos", 10, now):
            hdg = int(math.degrees(self.yaw) % 360 * 100)
            k = 100 * self.speedup
            mav.global_position_int_send(boot, int(self.lat * 1e7), int(self.lon * 1e7),
                                         int((HOME_AMSL + self.alt) * 1000), int(self.alt * 1000),
                                         int(self.vn * k), int(self.ve * k), int(self.vd * k), hdg)
        if self._due("att", 20, now):
            mav.attitude_send(boot, self.roll, self.pitch, self.yaw, 0, 0, 0)
        if self._due("gps", 5, now):
            glat, glon = geo.offset(self.lat, self.lon, *self.gps_offset)
            mav.gps_raw_int_send(boot * 1000, self.gps_fix, int(glat * 1e7), int(glon * 1e7),
                                 int((HOME_AMSL + self.alt) * 1000), 80, 120, int(math.hypot(self.vn, self.ve) * 100 * self.speedup),
                                 0, self.sats)
        if self._due("sys", 2, now):
            volts = CELLS * (3.3 + 0.9 * self.battery / 100)       # 3.3 V/cell empty .. 4.2 full
            mav.sys_status_send(0, 0, 0, 200, int(volts * 1000), 1000, int(self.battery), 0, 0, 0, 0, 0, 0)
        if self._due("rng", 10, now):
            d = self.alt / max(0.2, math.cos(self.roll) * math.cos(self.pitch))
            mav.distance_sensor_send(boot, 20, 4000, int(min(max(d, 0.2), 40.0) * 100), ml.MAV_DISTANCE_SENSOR_LASER,
                                     0, ml.MAV_SENSOR_ROTATION_PITCH_270, 255)
        if self._due("ext", 2, now):
            if self.armed and self.alt > 0.3:
                state = ml.MAV_LANDED_STATE_IN_AIR
            elif self.armed and self.goal and self.goal[2] > self.alt + 0.2:
                state = ml.MAV_LANDED_STATE_TAKEOFF
            else:
                state = ml.MAV_LANDED_STATE_ON_GROUND
            mav.extended_sys_state_send(0, state)
        if self._due("rc", 10, now):
            ch = [1500] * 18
            ch[int(self.params["FLTMODE_CH"]) - 1] = self.rc_mode_pwm
            mav.rc_channels_send(boot, 16, *ch, 255)
        if self._due("ekf", 2, now):
            mav.ekf_status_report_send(1 | 2 | 4 | 8 | 16 | 32 | 256 | 512, 0.1, 0.1, 0.1, 0.1, 0.0)
        if self._due("mcur", 2, now):
            mav.mission_current_send(self.mission_seq)
        if self._due("home", 0.2, now):
            self._send_home()


class TelemetryTruth:
    """Lets SimVision run against a real autopilot (ArduPilot SITL): the 'true' pose is whatever
    the FC reports. Same interface as SimVehicle.truth()."""

    def __init__(self, vehicle):
        self.vehicle = vehicle

    def truth(self) -> dict:
        t = self.vehicle.tel
        return {"lat": t.lat if t.lat is not None else 0.0, "lon": t.lon if t.lon is not None else 0.0,
                "alt": t.alt_rel or 0.0, "roll": t.roll, "pitch": t.pitch, "yaw": t.yaw, "armed": t.armed,
                "mode": t.mode}


class SimVision(VisionSource):
    """Fake camera + detector: projects the target (and red decoys) into the Camera Module 3 Wide's
    view from the simulated vehicle's true pose, and reports them the way bonq-vision would.

    - below `min_px` across: invisible; below `confirm_px`: `red_candidate`; above: `red_circle`,
      unless seen too obliquely for the shape test (axis ratio < 0.4) - then nothing
    - decoys are red non-circles: candidates while small, dropped once big enough to judge
    - noise on the bearing, random dropped frames, occasional spurious candidates
    Frames go through the same JSON wire format and parser as the real UDP feed (or out over UDP
    with `publish=(host, port)`).
    """

    def __init__(self, sim: SimVehicle, target: tuple[float, float] | None, cam_pitch_deg: float = 45.0,
                 hfov_deg: float = 102.0, width: int = 1280, height: int = 720, fps: float = 15.0,
                 latency_s: float = 0.06, noise_deg: float = 0.15, dropout: float = 0.1, false_rate: float = 0.02,
                 diameter_m: float = 1.0, decoys: list[tuple[float, float]] = (), seed: int = 0,
                 publish: tuple[str, int] | None = None):
        self.sim, self.target, self.decoys = sim, target, list(decoys)
        cam_pitch_deg = 90.0 if cam_pitch_deg is None else cam_pitch_deg   # waypoints missions don't set it
        self.cam_pitch, self.width, self.height, self.fps = cam_pitch_deg, width, height, fps
        self.f_px = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
        self.tan_h, self.tan_v = (width / 2) / self.f_px, (height / 2) / self.f_px
        self.latency, self.noise, self.dropout, self.false_rate = latency_s, noise_deg, dropout, false_rate
        self.diameter = diameter_m
        self.min_px, self.confirm_px = 4.0, 14.0
        self.rng = random.Random(seed)
        self.publish = publish
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if publish else None
        self._latest: VisionFrame | None = None
        self.enabled = True
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="sim-vision")
        self._thread.start()

    def _project(self, s: dict, lat: float, lon: float):
        n, e = geo.ne_offset(s["lat"], s["lon"], lat, lon)
        p = geo.project_to_camera(n, e, s["alt"], s["roll"], s["pitch"], s["yaw"], self.cam_pitch)
        if p is None:
            return None
        bx, by, rng = p
        if abs(math.tan(math.radians(bx))) > self.tan_h or abs(math.tan(math.radians(by))) > self.tan_v:
            return None
        return bx, by, rng, self.f_px * self.diameter / rng, s["alt"] / rng  # px size, axis ratio

    def frame_dict(self, t_cap: float, seq: int, s: dict) -> dict:
        dets = []
        for obj, is_target in ([(self.target, True)] if self.target else []) + [(d, False) for d in self.decoys]:
            p = self._project(s, *obj)
            if p is None:
                continue
            bx, by, rng, px, axis = p
            if px < self.min_px or self.rng.random() < self.dropout:
                continue
            if px >= self.confirm_px and (not is_target or axis < 0.4):
                continue  # big enough to judge shape, and it isn't a (visible) filled circle
            label = "red_circle" if px >= self.confirm_px else "red_candidate"
            dets.append({"label": label, "class_id": 0 if label == "red_circle" else 1,
                         "score": 0.9 if label == "red_circle" else 0.4, "diameter_px": round(px, 1),
                         "bearing_deg": [bx + self.rng.gauss(0, self.noise), by + self.rng.gauss(0, self.noise)],
                         "range_m": round(self.f_px * self.diameter / px, 1)})
        if self.rng.random() < self.false_rate:
            dets.append({"label": "red_candidate", "class_id": 1, "score": 0.3, "diameter_px": self.rng.uniform(4, 9),
                         "bearing_deg": [self.rng.uniform(-45, 45), self.rng.uniform(-30, 30)]})
        return {"v": 1, "t_mono": t_cap, "seq": seq, "w": self.width, "h": self.height, "f_px": self.f_px,
                "infer_ms": 5.0, "detections": dets}

    def _run(self):
        seq = 0
        while not self._stop.wait(1.0 / self.fps):
            if not self.enabled:
                continue
            t_cap, s = time.monotonic(), self.sim.truth()
            seq += 1
            data = json.dumps(self.frame_dict(t_cap, seq, s)).encode()
            time.sleep(self.latency)
            if self._sock:
                self._sock.sendto(data, self.publish)
            self._latest = parse(data)

    def latest(self) -> VisionFrame | None:
        return self._latest

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        if self._sock:
            self._sock.close()
