"""MAVLink 2 link to ArduPilot: telemetry in, commands out.

    MavVehicle("/dev/ttyAMA0", baud=921600)   Pi 5 UART0 (GPIO14 TX, GPIO15 RX) -> FC TELEM port
    MavVehicle("tcp:127.0.0.1:5760")          ArduPilot SITL / the built-in simulator

We identify as the onboard computer (sysid 1, compid 191, MAV_TYPE_ONBOARD_CONTROLLER), send a 1 Hz
heartbeat, ask the FC for the telemetry streams we need (SET_MESSAGE_INTERVAL), and keep everything
in a Telemetry snapshot updated by a reader thread. Commands go out as COMMAND_LONG and wait for
the matching COMMAND_ACK; missions and the geofence use the standard mission upload handshake.

Mode changes nobody here asked for are latched for the override guard: a heartbeat showing a mode
autonomy did not command (FC failsafe, pilot), and the transmitter's flight-mode switch moving
(RC_CHANNELS on FLTMODE_CH) - the second catches a pilot whose switch flip was overwritten by one of
our own mode commands before a heartbeat could show it.
"""

from __future__ import annotations

import contextlib
import math
import os
import queue
import threading
import time
from collections import deque

os.environ.setdefault("MAVLINK20", "1")  # must be set before pymavlink loads its dialect
from pymavlink import mavutil  # noqa: E402

from . import geo  # noqa: E402
from .vehicle import PoseHistory, Telemetry, Vehicle  # noqa: E402

ml = mavutil.mavlink

# SET_POSITION_TARGET type_mask: ignore velocity (bits 3-5), acceleration (6-8), yaw (10), yaw rate (11)
POS_ONLY = 0x0DF8
YAW_IGNORE, YAW_RATE_IGNORE = 1 << 10, 1 << 11

# EKF_STATUS_REPORT flags (ArduPilot EKF_STATUS_FLAGS)
EKF_ATTITUDE, EKF_POS_HORIZ_ABS, EKF_UNINITIALIZED, EKF_GPS_GLITCHING = 1, 16, 1024, 32768

ACK_OK = (ml.MAV_RESULT_ACCEPTED, ml.MAV_RESULT_IN_PROGRESS)

# ArduPilot's flight-mode switch bands (RC_Channel::get_mode_switch position, FLTMODE1..6)
MODE_SWITCH_EDGES = (1230, 1360, 1490, 1620, 1749)
SWITCH_DEBOUNCE_S = 0.2
GPS_JUMP_WINDOW_S = 2.0


def mode_switch_position(pwm: int) -> int:
    return sum(pwm > e for e in MODE_SWITCH_EDGES)


class MavVehicle(Vehicle):
    STREAMS_HZ = {"GLOBAL_POSITION_INT": 10, "ATTITUDE": 20, "GPS_RAW_INT": 5, "SYS_STATUS": 2,
                  "DISTANCE_SENSOR": 10, "EXTENDED_SYS_STATE": 2, "EKF_STATUS_REPORT": 2, "MISSION_CURRENT": 2,
                  "RC_CHANNELS": 10}

    def __init__(self, device: str, baud: int = 921600, source_system: int = 1, source_component: int = 191,
                 log=None):
        self.device = device
        self.conn = mavutil.mavlink_connection(device, baud=baud, source_system=source_system,
                                               source_component=source_component, autoreconnect=True)
        self.tel = Telemetry()
        self.poses = PoseHistory()
        self.log = log or (lambda *a, **k: None)
        self.target_system: int | None = None
        self.target_component = 1
        self.mav_type = ml.MAV_TYPE_QUADROTOR
        self.commanded_mode = None
        self.t_mode_commanded = 0.0
        self.last_mode_denied = False
        self._expected_modes: set[str] = set()       # modes the FC may show without it being someone else's doing
        self._mode_events: list[tuple[str, str]] = []
        self._events_lock = threading.Lock()
        self.fltmode_ch: int | None = None           # transmitter flight-mode channel (FLTMODE_CH)
        self.fltmodes: dict[int, str] = {}           # switch position 0..5 -> mode name (FLTMODE1..6)
        self._switch_pos: int | None = None
        self._switch_pending: tuple[int, float] | None = None
        self._gps_jumps: deque = deque()
        self._rerequesting = threading.Event()
        self._t0 = time.monotonic()
        self._subs: list[tuple[set, queue.Queue]] = []
        self._sub_lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._last_raw_fix = None
        self._t_streams = 0.0
        self.streams_unacked: list[str] = []
        self._stop = threading.Event()
        self._threads = [threading.Thread(target=self._rx_loop, daemon=True, name="mav-rx"),
                         threading.Thread(target=self._hb_loop, daemon=True, name="mav-hb")]
        for t in self._threads:
            t.start()

    # ---- connection --------------------------------------------------------------------------

    @property
    def connected(self) -> bool:
        return time.monotonic() - self.tel.t_heartbeat < 3.0

    def wait_connected(self, timeout: float = 30.0) -> bool:
        """Block until the autopilot's heartbeat is seen, then request telemetry and home."""
        deadline = time.monotonic() + timeout
        while self.tel.t_heartbeat == 0.0:
            if time.monotonic() > deadline:
                return False
            time.sleep(0.05)
        self.request_streams()
        self.request_home()
        threading.Thread(target=self.read_mode_switch, daemon=True, name="mav-fltmode").start()
        return True

    def read_mode_switch(self) -> bool:
        """Learn which RC channel is the flight-mode switch and what each position selects. Run at
        connect and again in PREFLIGHT, so FLTMODEn changed on a bench session with autonomy already
        running is picked up before the next flight (audit P1)."""
        ch = self.get_param("FLTMODE_CH")
        if not ch or not 1 <= int(ch) <= 18:
            self.log("mavlink", mode_switch="FLTMODE_CH not readable: switch moves won't be seen")
            return False
        names = mavutil.mode_mapping_bynumber(self.mav_type) or {}
        modes = {}
        for i in range(6):
            v = self.get_param(f"FLTMODE{i + 1}")
            if v is None:
                self.log("mavlink", mode_switch=f"FLTMODE{i + 1} not readable")
                return False
            modes[i] = names.get(int(v), str(int(v)))
        if int(ch) != self.fltmode_ch:
            self._switch_pos = self._switch_pending = None     # a different channel: start over
        self.fltmodes, self.fltmode_ch = modes, int(ch)
        return True

    def request_streams(self, names=None):
        """SET_MESSAGE_INTERVAL for each stream (all of them, or `names`). The ones the FC did not
        acknowledge are kept in streams_unacked and asked for again from the heartbeat loop."""
        self._t_streams = time.monotonic()
        missing = []
        for name in names or self.STREAMS_HZ:
            msg_id = getattr(ml, f"MAVLINK_MSG_ID_{name}")
            if not self.command(ml.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / self.STREAMS_HZ[name],
                                timeout=0.5, retries=1):
                missing.append(name)
        self.streams_unacked = missing
        if missing:
            self.log("mavlink", streams_unacked=missing)

    def close(self):
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        self.conn.close()

    # ---- receive -----------------------------------------------------------------------------

    def _rx_loop(self):
        while not self._stop.is_set():
            try:
                m = self.conn.recv_match(blocking=True, timeout=0.2)
            except (OSError, ValueError) as e:  # serial unplugged / garbage; autoreconnect retries
                self.log("mavlink", error=str(e))
                time.sleep(0.2)
                continue
            if m is None or m.get_type() == "BAD_DATA":
                continue
            # Once we know which autopilot we fly, ignore everything else on the link (a GCS, a
            # gimbal, forwarded traffic): their ACKs or positions must never be taken for the FC's.
            if (self.target_system is not None and m.get_type() != "HEARTBEAT"
                    and (m.get_srcSystem(), m.get_srcComponent()) != (self.target_system, self.target_component)):
                continue
            try:
                self._handle(m, time.monotonic())
            except Exception as e:  # one malformed packet must never kill the reader
                self.log("mavlink", error=f"{m.get_type()}: {e!r}")
            with self._sub_lock:
                for types, q in self._subs:
                    if m.get_type() in types:
                        q.put(m)

    def _handle(self, m, now: float):
        t, tel = m.get_type(), self.tel
        if t == "HEARTBEAT":
            if m.autopilot == ml.MAV_AUTOPILOT_INVALID or m.type in (ml.MAV_TYPE_GCS, ml.MAV_TYPE_ONBOARD_CONTROLLER):
                return
            if self.target_system is None:
                self.target_system, self.target_component = m.get_srcSystem(), m.get_srcComponent()
                self.log("mavlink", connected=f"sys {self.target_system} comp {self.target_component}")
            elif (m.get_srcSystem(), m.get_srcComponent()) != (self.target_system, self.target_component):
                return
            tel.t_heartbeat = now
            mode = mavutil.mode_string_v10(m)
            tel.armed = bool(m.base_mode & ml.MAV_MODE_FLAG_SAFETY_ARMED)
            self.mav_type = m.type
            self._check_mode(mode)
            tel.mode = mode
        elif t == "GLOBAL_POSITION_INT":
            tel.lat, tel.lon = m.lat / 1e7, m.lon / 1e7
            tel.alt_rel, tel.alt_amsl = m.relative_alt / 1000, m.alt / 1000
            tel.vn, tel.ve, tel.vd = m.vx / 100, m.vy / 100, m.vz / 100
            tel.t_position = now
            self.poses.add_position(now, tel.lat, tel.lon, tel.alt_rel)
        elif t == "ATTITUDE":
            tel.roll, tel.pitch, tel.yaw = m.roll, m.pitch, m.yaw
            tel.t_attitude = now
            self.poses.add_attitude(now, m.roll, m.pitch, m.yaw)
        elif t == "GPS_RAW_INT":
            self._handle_gps(m, now)
        elif t == "SYS_STATUS":
            tel.battery_pct = m.battery_remaining if m.battery_remaining >= 0 else None
            tel.voltage = m.voltage_battery / 1000 if m.voltage_battery != 65535 else None
        elif t == "DISTANCE_SENSOR":
            # Out of range high, ArduPilot keeps reporting just under max_distance (seen in SITL:
            # 7.89 m of 8 m while at 30 m) - treat the top 5% of the range as "no reading".
            if m.orientation == ml.MAV_SENSOR_ROTATION_PITCH_270:
                tel.rangefinder_max_m = m.max_distance / 100
                if m.min_distance <= m.current_distance <= 0.95 * m.max_distance:
                    tel.rangefinder_m, tel.t_rangefinder = m.current_distance / 100, now
        elif t == "HOME_POSITION":
            tel.home = (m.latitude / 1e7, m.longitude / 1e7, m.altitude / 1000)
        elif t == "EXTENDED_SYS_STATE":
            tel.landed_state = m.landed_state
        elif t == "EKF_STATUS_REPORT":
            f = m.flags
            tel.ekf_ok = bool(f & EKF_ATTITUDE and f & EKF_POS_HORIZ_ABS and not f & (EKF_UNINITIALIZED | EKF_GPS_GLITCHING))
            tel.t_ekf = now
        elif t == "MISSION_CURRENT":
            tel.mission_current = m.seq
        elif t == "MISSION_ITEM_REACHED":
            tel.mission_reached = max(tel.mission_reached, m.seq)
        elif t == "RC_CHANNELS":
            self._handle_rc(m, now)
        elif t == "STATUSTEXT":
            tel.statustext.append((round(time.time(), 1), m.severity, m.text))
            self.log("fc", severity=m.severity, text=m.text)

    def _handle_gps(self, m, now: float):
        """Raw GNSS: reject malformed fixes and measure the implied speed between fixes, so a
        corrupted or jumping position is caught before it is trusted (risk R-18)."""
        tel = self.tel
        tel.gps_fix, tel.sats = m.fix_type, m.satellites_visible
        tel.hdop = m.eph / 100 if m.eph != 65535 else None
        if m.fix_type < 3:
            self._last_raw_fix = None
            return
        lat, lon = m.lat / 1e7, m.lon / 1e7
        if not (-90 <= lat <= 90 and -180 <= lon <= 180) or (lat == 0 and lon == 0):
            tel.gps_bad_packets += 1
            return
        vel_now = m.vel / 100 if m.vel != 65535 else 0.0
        if self._last_raw_fix:
            t0, lat0, lon0, vel0 = self._last_raw_fix
            # The speed at the previous fix counts too: after a telemetry gap while braking, the distance
            # covered is more than "current speed x gap" and is not a jump.
            vel = max(vel_now, vel0, tel.ground_speed)
            self._gps_jumps.append((now, max(0.0, geo.distance_m(lat0, lon0, lat, lon) - vel * (now - t0))))
        self._last_raw_fix = (now, lat, lon, vel_now)
        # Report the worst step of the last couple of seconds, not just the latest one: the guard
        # runs between ticks, and a tick blocked on a command must not skip over a one-sample jump.
        while self._gps_jumps and now - self._gps_jumps[0][0] > GPS_JUMP_WINDOW_S:
            self._gps_jumps.popleft()
        tel.gps_jump_m = max((j for _, j in self._gps_jumps), default=0.0)

    # ---- mode changes made by someone else ---------------------------------------------------

    def _check_mode(self, mode: str):
        if self.commanded_mode is None or not mode:
            return
        if mode == self.commanded_mode:
            self._expected_modes = {mode}       # our command took effect
        elif mode not in self._expected_modes and mode != self.tel.mode:
            with self._events_lock:
                self._mode_events.append(("fc", mode))
            self.log("mavlink", foreign_mode=mode, commanded=self.commanded_mode)

    def _handle_rc(self, m, now: float):
        ch = self.fltmode_ch
        if not ch or m.chancount < ch:
            return
        pwm = getattr(m, f"chan{ch}_raw", 0)
        if not 800 <= pwm <= 2200:      # 0 / 65535: channel not present or no RC
            return
        self.tel.t_rc = now
        pos = mode_switch_position(pwm)
        if self._switch_pos is None or pos == self._switch_pos:
            self._switch_pos, self._switch_pending = pos, None
            return
        if self._switch_pending is None or self._switch_pending[0] != pos:
            self._switch_pending = (pos, now)
        elif now - self._switch_pending[1] >= SWITCH_DEBOUNCE_S:
            self._switch_pos, self._switch_pending = pos, None
            mode = self.fltmodes.get(pos, "")
            with self._events_lock:
                self._mode_events.append(("switch", mode))
            self.log("mavlink", mode_switch=pos, mode=mode)

    def take_mode_events(self) -> list[tuple[str, str]]:
        with self._events_lock:
            ev, self._mode_events = self._mode_events, []
        return ev

    def switch_mode(self) -> str | None:
        return self.fltmodes.get(self._switch_pos) if self._switch_pos is not None else None

    def mode_is_foreign(self) -> bool:
        mode = self.tel.mode
        return bool(self.commanded_mode and mode and mode != self.commanded_mode
                    and mode not in self._expected_modes)

    @contextlib.contextmanager
    def _subscribe(self, types):
        entry = (set(types), queue.Queue())
        with self._sub_lock:
            self._subs.append(entry)
        try:
            yield entry[1]
        finally:
            with self._sub_lock:
                self._subs.remove(entry)

    # ---- send --------------------------------------------------------------------------------

    def _send(self, fn):
        with self._tx_lock:
            fn(self.conn.mav)

    def _hb_loop(self):
        while not self._stop.wait(1.0):
            try:
                self._send(lambda mav: mav.heartbeat_send(ml.MAV_TYPE_ONBOARD_CONTROLLER, ml.MAV_AUTOPILOT_INVALID,
                                                          0, 0, ml.MAV_STATE_ACTIVE))
            except OSError:
                pass
            # An FC that rebooted (brown-out, or SITL restarted) keeps sending heartbeats but has
            # forgotten our SET_MESSAGE_INTERVAL requests: telemetry silently freezes. Ask again -
            # on its own thread, so our heartbeat keeps going during the (slow) requests.
            now = time.monotonic()
            if (self._t_streams and self.connected and now - self._t_streams > 5.0
                    and not self._rerequesting.is_set()):
                if now - self.tel.t_position > 2.0:
                    self.log("mavlink", telemetry="stale, re-requesting streams")
                    names, home = None, True
                elif self.streams_unacked:   # some requests went unanswered (audit P4)
                    names, home = list(self.streams_unacked), False
                else:
                    continue
                self._rerequesting.set()
                self._t_streams = now
                threading.Thread(target=self._rerequest, args=(names, home), daemon=True, name="mav-streams").start()

    def _rerequest(self, names=None, home=True):
        try:
            self.request_streams(names)
            if home:
                self.request_home()
        finally:
            self._rerequesting.clear()

    def _ts(self):
        return self.target_system or 1, self.target_component

    def command_result(self, cmd: int, *params: float, timeout: float = 1.5, retries: int = 2) -> int | None:
        """COMMAND_LONG, re-sent until a COMMAND_ACK for it arrives: the MAV_RESULT, or None if
        nothing answered. Only use retries > 0 for commands that are safe to receive twice."""
        if self.target_system is None:
            return None
        p = (list(params) + [0.0] * 7)[:7]
        ts, tc = self._ts()
        with self._subscribe(["COMMAND_ACK"]) as q:
            for attempt in range(retries + 1):
                self._send(lambda mav: mav.command_long_send(ts, tc, cmd, attempt, *p))
                deadline = time.monotonic() + timeout
                while (left := deadline - time.monotonic()) > 0:
                    try:
                        ack = q.get(timeout=left)
                    except queue.Empty:
                        break
                    if ack.command == cmd:
                        if ack.result not in ACK_OK:
                            self.log("mavlink", denied=cmd, result=ack.result)
                        return ack.result
        self.log("mavlink", no_ack=cmd)
        return None

    def command(self, cmd: int, *params: float, timeout: float = 1.5, retries: int = 2) -> bool:
        """True only if the FC acknowledged the command as accepted."""
        return self.command_result(cmd, *params, timeout=timeout, retries=retries) in ACK_OK

    def set_mode(self, mode: str, timeout: float = 1.5, retries: int = 2) -> bool:
        """Blocks until the FC answers or (retries + 1) x timeout have passed."""
        number = mavutil.mode_mapping_byname(self.mav_type).get(mode)
        if number is None:
            raise ValueError(f"unknown flight mode {mode!r}")
        prev, prev_expected = self.commanded_mode, self._expected_modes
        # Until a heartbeat confirms the new mode, the FC may still show the one it is leaving.
        self._expected_modes = {m for m in (prev, self.tel.mode, mode) if m}
        self.commanded_mode, self.t_mode_commanded = mode, time.monotonic()
        result = self.command_result(ml.MAV_CMD_DO_SET_MODE, ml.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number,
                                     timeout=timeout, retries=retries)
        ok = result in ACK_OK
        if ok:
            # The grace window for the heartbeat to show the new mode starts at the ACK: over a link
            # that needed retries, the time spent waiting must not count, or the override guard reads
            # "commanded X, FC still shows Y after 3 s" as someone else's mode change.
            self.t_mode_commanded = time.monotonic()
        self.last_mode_denied = result is not None and not ok
        if not ok:
            # Keep `mode` expected: with only the ACK lost, the FC may still switch to it, and that
            # must not be taken for someone else's mode change.
            self.commanded_mode = prev
            self._expected_modes = {m for m in prev_expected | {self.tel.mode, mode} if m}
        return ok

    def arm(self) -> bool:
        return self.command(ml.MAV_CMD_COMPONENT_ARM_DISARM, 1, timeout=3.0)

    def disarm(self) -> bool:
        return self.command(ml.MAV_CMD_COMPONENT_ARM_DISARM, 0, timeout=3.0)

    def takeoff(self, alt_m: float) -> bool:
        # Not retried: a second TAKEOFF reaching a copter that already lifted off is refused, which
        # would look like a failed takeoff mid-climb. Takeoff confirms the climb from telemetry.
        return self.command(ml.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m, timeout=3.0, retries=0)

    def goto(self, lat, lon, alt_rel, yaw_deg=None, yaw_rate_dps=None):
        """GUIDED position target (altitude above home). Optionally hold a heading or turn at a rate."""
        mask, yaw, rate = POS_ONLY, 0.0, 0.0
        if yaw_deg is not None:
            mask &= ~YAW_IGNORE
            yaw = math.radians(yaw_deg)
        elif yaw_rate_dps is not None:
            mask &= ~YAW_RATE_IGNORE
            rate = math.radians(yaw_rate_dps)
        ts, tc = self._ts()
        boot_ms = int((time.monotonic() - self._t0) * 1000) & 0xFFFFFFFF
        self._send(lambda mav: mav.set_position_target_global_int_send(
            boot_ms, ts, tc, ml.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, mask, int(lat * 1e7), int(lon * 1e7),
            alt_rel, 0, 0, 0, 0, 0, 0, yaw, rate))

    def set_speed(self, ms: float) -> bool:
        return self.command(ml.MAV_CMD_DO_CHANGE_SPEED, 1, ms, -1)

    def set_servo(self, channel: int, pwm: int) -> bool:
        """Only works on an output with SERVOn_FUNCTION 0 (disabled) or 1 (RCPassThru); ArduPilot
        refuses it on an output assigned to anything else (e.g. 28 = gripper)."""
        return self.command(ml.MAV_CMD_DO_SET_SERVO, channel, pwm)

    def gripper(self, release: bool) -> bool:
        """ArduPilot gripper (GRIP_ENABLE=1, SERVOn_FUNCTION=28): release or grab, using the
        GRIP_RELEASE / GRIP_GRAB PWMs set on the FC."""
        return self.command(ml.MAV_CMD_DO_GRIPPER, 1,
                            ml.GRIPPER_ACTION_RELEASE if release else ml.GRIPPER_ACTION_GRAB)

    def request_home(self) -> bool:
        return (self.command(ml.MAV_CMD_REQUEST_MESSAGE, ml.MAVLINK_MSG_ID_HOME_POSITION, timeout=1.0, retries=1)
                or self.command(ml.MAV_CMD_GET_HOME_POSITION, timeout=1.0, retries=1))

    # ---- parameters --------------------------------------------------------------------------

    def get_param(self, name: str, timeout: float = 2.0) -> float | None:
        ts, tc = self._ts()
        with self._subscribe(["PARAM_VALUE"]) as q:
            for _ in range(3):
                self._send(lambda mav: mav.param_request_read_send(ts, tc, name.encode(), -1))
                deadline = time.monotonic() + timeout / 3
                while (left := deadline - time.monotonic()) > 0:
                    try:
                        m = q.get(timeout=left)
                    except queue.Empty:
                        break
                    if m.param_id == name:
                        return m.param_value
        return None

    def set_param(self, name: str, value: float, timeout: float = 2.0) -> bool:
        ts, tc = self._ts()
        with self._subscribe(["PARAM_VALUE"]) as q:
            for _ in range(3):
                self._send(lambda mav: mav.param_set_send(ts, tc, name.encode(), float(value),
                                                          ml.MAV_PARAM_TYPE_REAL32))
                deadline = time.monotonic() + timeout / 3
                while (left := deadline - time.monotonic()) > 0:
                    try:
                        m = q.get(timeout=left)
                    except queue.Empty:
                        break
                    if m.param_id == name:
                        return abs(m.param_value - value) <= 1e-3 * max(1.0, abs(value))
        return False

    # ---- missions & fence --------------------------------------------------------------------

    def _upload(self, items: list[dict], mission_type: int) -> bool:
        """Standard MAVLink mission upload: COUNT -> (REQUEST_INT -> ITEM_INT)* -> ACK."""
        ts, tc = self._ts()
        n = len(items)

        def send_item(seq):
            it = items[seq]
            self._send(lambda mav: mav.mission_item_int_send(
                ts, tc, seq, it["frame"], it["command"], 0, 1, *it["params"], it["x"], it["y"], it["z"],
                mission_type=mission_type))

        with self._subscribe(["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"]) as q:
            self._send(lambda mav: mav.mission_count_send(ts, tc, n, mission_type=mission_type))
            silent, requested = 0, False
            deadline = time.monotonic() + 10 + 0.5 * n
            while time.monotonic() < deadline:
                try:
                    m = q.get(timeout=1.0)
                except queue.Empty:
                    silent += 1
                    if silent > 3:
                        break
                    if not requested:  # the COUNT itself may have been lost
                        self._send(lambda mav: mav.mission_count_send(ts, tc, n, mission_type=mission_type))
                    continue
                if getattr(m, "mission_type", 0) != mission_type:
                    continue
                silent = 0
                if m.get_type() == "MISSION_ACK":
                    if m.type != ml.MAV_MISSION_ACCEPTED:
                        self.log("mavlink", mission_rejected=m.type, mission_type=mission_type)
                    return m.type == ml.MAV_MISSION_ACCEPTED
                if m.seq < n:
                    requested = True
                    send_item(m.seq)
        self.log("mavlink", mission_upload="timed out", mission_type=mission_type)
        return False

    def upload_route(self, points, alt_rel, speed_ms) -> int:
        """Upload an AUTO mission: speed, then a waypoint per point. Returns the seq of the last
        waypoint (watch MISSION_ITEM_REACHED for it) or -1 on failure."""
        rel = ml.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        items = [  # seq 0 is reserved for home; ArduPilot overwrites it
            dict(frame=ml.MAV_FRAME_GLOBAL, command=ml.MAV_CMD_NAV_WAYPOINT, params=(0, 0, 0, 0),
                 x=int(points[0][0] * 1e7), y=int(points[0][1] * 1e7), z=0),
            dict(frame=rel, command=ml.MAV_CMD_DO_CHANGE_SPEED, params=(1, speed_ms, -1, 0), x=0, y=0, z=0),
        ]
        items += [dict(frame=rel, command=ml.MAV_CMD_NAV_WAYPOINT, params=(0, 2.0, 0, 0),
                       x=int(lat * 1e7), y=int(lon * 1e7), z=alt_rel) for lat, lon in points]
        if not self._upload(items, ml.MAV_MISSION_TYPE_MISSION):
            return -1
        self.tel.mission_reached = -1
        return len(items) - 1

    def upload_fence(self, polygon) -> bool:
        items = [dict(frame=ml.MAV_FRAME_GLOBAL, command=ml.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                      params=(len(polygon), 0, 0, 0), x=int(lat * 1e7), y=int(lon * 1e7), z=0)
                 for lat, lon in polygon]
        return self._upload(items, ml.MAV_MISSION_TYPE_FENCE)
