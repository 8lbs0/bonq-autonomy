"""Fly bonq-auto against real ArduPilot (SITL in Docker) through scripted scenarios.

    docker build -t bonq-sitl sitl
    python sitl/scenarios.py                       # all: waypoints payload strike switch restart gcs
    python sitl/scenarios.py payload restart       # some

Each scenario starts a fresh SITL container (ports 5760/5762/5763), runs `bonq-auto run` on 5760 with
the operator page on :8091, presses Start through the page, and plays the ground station / pilot on
5762 (reads SERVO_OUTPUT_RAW, sends RC overrides, flies by hand). About 20 min for all six; logs and
flight logs go to data/sitl/. On a laptop the script blocks sleep: Modern Standby freezes SITL and
autonomy mid-flight, which then (correctly) ends in a "lost the FC link" failsafe.

    waypoints  the course, RTL, landed; run marker written and removed
    payload    gripper closed (GRIP_GRAB 1100) before takeoff, opened (1900) over the target
    strike     lands on the target
    switch     pilot moves the channel-6 mode switch to the middle: PILOT_OVERRIDE, ALT_HOLD kept
    restart    autonomy killed mid-route and restarted: its own flight -> FAILSAFE RTL
    gcs        a ground station flies in GUIDED, autonomy (no marker) starts: watched, not taken over
"""

import json
import os
import subprocess
import sys
import threading
import time
import urllib.request

from pymavlink import mavutil

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORK = os.path.join(REPO, "data", "sitl")
TOKEN = "sitltoken"
PORT = 8091
IMAGE, NAME = "bonq-sitl", "bonq-sitl-run"


def log(*a):
    print(f"[{time.strftime('%H:%M:%S')}]", *a, flush=True)


# ---- SITL -----------------------------------------------------------------------------------

def sitl_restart():
    subprocess.run(["docker", "rm", "-f", NAME], capture_output=True)
    subprocess.run(["docker", "run", "-d", "--name", NAME, "-p", "5760:5760", "-p", "5762:5762", "-p", "5763:5763",
                    IMAGE], check=True, capture_output=True)
    for _ in range(60):
        if "Waiting for connection" in subprocess.run(["docker", "logs", NAME], capture_output=True, text=True).stdout:
            return
        time.sleep(0.5)
    raise RuntimeError("SITL did not start")


# ---- autonomy -------------------------------------------------------------------------------

class Auto:
    def __init__(self, mission, marker, extra=(), tag="auto"):
        env = dict(os.environ, BONQ_TOKEN=TOKEN, PYTHONUNBUFFERED="1")
        self.out = open(os.path.join(WORK, f"{tag}.log"), "a")
        self.p = subprocess.Popen([sys.executable, "-m", "bonq_autonomy", "run", mission,
                                   "--connect", "tcp:127.0.0.1:5760", "--port", str(PORT), "--wait", "60",
                                   "--log-dir", os.path.join(WORK, "flights"), "--run-marker", marker, *extra],
                                  env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines = []
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        for line in self.p.stdout:
            self.lines.append(line.rstrip())
            self.out.write(line)
            self.out.flush()
            if "->" in line or "FC " in line or "error" in line or "payload" in line or "Traceback" in line:
                print("   auto|", line.rstrip(), flush=True)

    def status(self):
        req = urllib.request.Request(f"http://127.0.0.1:{PORT}/status", headers={"X-Token": TOKEN})
        return json.loads(urllib.request.urlopen(req, timeout=3).read())

    def cmd(self, name):
        req = urllib.request.Request(f"http://127.0.0.1:{PORT}/cmd/{name}", method="POST", headers={"X-Token": TOKEN})
        return urllib.request.urlopen(req, timeout=3).read()

    def wait_page(self, timeout=90):
        end = time.time() + timeout
        while time.time() < end:
            try:
                return self.status()
            except Exception:
                if self.p.poll() is not None:
                    raise RuntimeError("bonq-auto exited:\n" + "\n".join(self.lines[-20:]))
                time.sleep(0.5)
        raise RuntimeError("operator page never came up")

    def wait_state(self, names, timeout):
        names = (names,) if isinstance(names, str) else names
        end = time.time() + timeout
        st = None
        while time.time() < end:
            try:
                st = self.status()
                if st["state"] in names:
                    return st
            except Exception:
                pass
            if self.p.poll() is not None:
                raise RuntimeError("bonq-auto exited")
            time.sleep(0.3)
        raise TimeoutError(f"waiting for {names}: now {st and st['state']} ({st and st['reason']}), "
                           f"detail {st and st['detail']}")

    def kill(self):
        self.p.kill()
        self.p.wait()

    def stop(self):
        if self.p.poll() is None:
            self.p.terminate()
            try:
                self.p.wait(15)
            except subprocess.TimeoutExpired:
                self.p.kill()


# ---- ground station (Mission Planner stand-in on SERIAL1) ------------------------------------

class GCS:
    def __init__(self):
        self.m = mavutil.mavlink_connection("tcp:127.0.0.1:5762", source_system=255, source_component=190)
        self.m.wait_heartbeat(timeout=30)
        self.servo9 = None
        self.servo9_log = []
        self.mode = None
        self.armed = False
        self.alt = None
        self.texts = []
        self.rc = {}            # channel -> pwm override
        self._stop = threading.Event()
        for msg_id, hz in ((36, 5), (33, 5), (0, 2)):    # SERVO_OUTPUT_RAW, GLOBAL_POSITION_INT, HEARTBEAT
            self.m.mav.command_long_send(1, 1, 511, 0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._tx, daemon=True).start()

    def _rx(self):
        while not self._stop.is_set():
            msg = self.m.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            t = msg.get_type()
            if t == "SERVO_OUTPUT_RAW":
                v = msg.servo9_raw
                if v != self.servo9:
                    self.servo9_log.append((round(time.time(), 1), v))
                    self.servo9 = v
            elif t == "HEARTBEAT" and msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1:
                self.mode = mavutil.mode_string_v10(msg)
                self.armed = bool(msg.base_mode & 128)
            elif t == "GLOBAL_POSITION_INT":
                self.alt = msg.relative_alt / 1000
            elif t == "STATUSTEXT":
                self.texts.append(msg.text)

    def _tx(self):
        while not self._stop.is_set():
            if self.rc:
                ch = [self.rc.get(i, 0) for i in range(1, 19)]   # 0 = no override
                self.m.mav.rc_channels_override_send(1, 1, *ch)
            time.sleep(0.1)

    def set_mode(self, mode):
        self.m.set_mode(self.m.mode_mapping()[mode])

    def close(self):
        self._stop.set()
        self.m.close()


# ---- scenarios ------------------------------------------------------------------------------

def _fresh(marker):
    if os.path.exists(marker):
        os.remove(marker)


def scenario_mission(mission, extra=(), expect_payload=False):
    sitl_restart()
    marker = os.path.join(WORK, "marker")
    _fresh(marker)
    a = Auto(mission, marker, extra, tag=os.path.basename(mission))
    try:
        a.wait_page()
        g = GCS()
        time.sleep(2)
        a.cmd("start")
        a.wait_state("TAKEOFF", 180)
        assert os.path.exists(marker), "run marker not written at PREFLIGHT"
        if expect_payload:
            assert g.servo9 == 1100, f"release not closed before takeoff: SERVO9 {g.servo9}"
            log("payload secured: SERVO9 =", g.servo9)
        st = a.wait_state(("DONE", "IDLE"), 900)
        log("final:", st["state"], st["reason"], json.dumps(st["result"]))
        log("SERVO9 changes:", g.servo9_log)
        assert st["state"] == "DONE", st["reason"]
        time.sleep(2)
        assert not os.path.exists(marker), "run marker left behind after landing"
        if expect_payload:
            assert st["result"]["payload"]["released"] is True
            assert 1900 in [v for _, v in g.servo9_log], "SERVO9 never went to GRIP_RELEASE 1900"
        g.close()
        return st
    finally:
        a.stop()


def scenario_switch():
    """Pilot flips the mode switch (channel 6) to the middle (ALT_HOLD) mid-route."""
    sitl_restart()
    marker = os.path.join(WORK, "marker")
    _fresh(marker)
    a = Auto("missions/sim_waypoints.yaml", marker, tag="switch")
    try:
        a.wait_page()
        g = GCS()
        g.rc = {6: 1000}                  # switch low; throttle stays low (ArduPilot won't arm otherwise)
        time.sleep(3)
        a.cmd("start")
        a.wait_state("NAV_WAYPOINTS", 240)
        g.rc = {3: 1500, 6: 1000}         # airborne: throttle to mid, as a pilot would before taking over
        time.sleep(8)
        log("pilot: switch to middle (1500)")
        g.rc = {3: 1500, 6: 1500}
        st = a.wait_state("PILOT_OVERRIDE", 10)
        log("override:", st["reason"])
        time.sleep(5)
        log("FC mode after 5 s:", g.mode)
        assert g.mode == "ALT_HOLD", g.mode
        a.cmd("land")
        st = a.wait_state("DONE", 240)
        log("final:", st["state"], st["reason"])
        g.close()
    finally:
        a.stop()


def scenario_restart():
    """Autonomy is killed mid-route and comes back (systemd Restart=always): its own flight -> FAILSAFE."""
    sitl_restart()
    marker = os.path.join(WORK, "marker")
    _fresh(marker)
    a = Auto("missions/sim_waypoints.yaml", marker, tag="restart1")
    try:
        a.wait_page()
        g = GCS()
        a.cmd("start")
        a.wait_state("NAV_WAYPOINTS", 240)
        time.sleep(8)
        log("kill -9 autonomy; mode", g.mode, "alt", g.alt, "marker", os.path.exists(marker))
        a.kill()
        time.sleep(3)
        a = Auto("missions/sim_waypoints.yaml", marker, tag="restart2")
        st = a.wait_state("FAILSAFE", 90)
        log("restarted:", st["reason"])
        st = a.wait_state("DONE", 300)
        log("final:", st["state"], st["reason"], "FC mode", g.mode)
        time.sleep(2)
        assert not os.path.exists(marker), "marker left behind"
        g.close()
    finally:
        a.stop()


def scenario_gcs():
    """A ground station flies the aircraft in GUIDED; autonomy starts with no marker: watch, don't RTL."""
    sitl_restart()
    marker = os.path.join(WORK, "marker")
    _fresh(marker)
    # autonomy must be the first client on 5760 (SITL waits for it), so start it, then fly from the GCS
    a = Auto("missions/sim_waypoints.yaml", marker, tag="gcs1")
    try:
        a.wait_page()
        a.stop()             # autonomy down while the GCS takes off
        g = GCS()
        end = time.time() + 150      # GUIDED needs a position estimate (~40 s after SITL boot)
        while time.time() < end and not (g.armed and g.mode == "GUIDED"):
            if g.mode != "GUIDED":
                g.set_mode("GUIDED")
            elif not g.armed:
                g.m.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)   # arm
            time.sleep(2)
        assert g.armed and g.mode == "GUIDED", f"GCS could not arm in GUIDED ({g.mode}): " + " | ".join(g.texts[-5:])
        g.m.mav.command_long_send(1, 1, 22, 0, 0, 0, 0, 0, 0, 0, 20)          # takeoff 20 m
        end = time.time() + 60
        while time.time() < end and (g.alt or 0) < 15:
            time.sleep(1)
        log("GCS flight up: mode", g.mode, "alt", g.alt)
        a = Auto("missions/sim_waypoints.yaml", marker, tag="gcs2")
        st = a.wait_state(("PILOT_OVERRIDE", "FAILSAFE"), 60)
        log("autonomy:", st["state"], st["reason"])
        assert st["state"] == "PILOT_OVERRIDE"
        time.sleep(10)
        log("FC mode 10 s later:", g.mode)
        assert g.mode == "GUIDED"
        g.set_mode("LAND")
        st = a.wait_state("DONE", 120)
        log("final:", st["state"], st["reason"])
        g.close()
    finally:
        a.stop()


SCENARIOS = {
    "waypoints": lambda: scenario_mission("missions/sim_waypoints.yaml"),
    "payload": lambda: scenario_mission("missions/sim_payload.yaml", ["--sim-vision"], expect_payload=True),
    "strike": lambda: scenario_mission("missions/sim_strike.yaml", ["--sim-vision"]),
    "switch": scenario_switch,
    "restart": scenario_restart,
    "gcs": scenario_gcs,
}

if __name__ == "__main__":
    os.chdir(REPO)                  # mission paths are relative to the repo root
    os.makedirs(WORK, exist_ok=True)
    if sys.platform == "win32":     # a laptop dropping into Modern Standby freezes SITL and autonomy mid-flight
        import ctypes
        ctypes.windll.kernel32.SetThreadExecutionState(ctypes.c_uint(0x80000003))  # CONTINUOUS|SYSTEM|DISPLAY
    results = {}
    for name in sys.argv[1:] or SCENARIOS:
        log(f"==== {name}")
        t0 = time.time()
        try:
            SCENARIOS[name]()
            results[name] = f"PASS ({time.time() - t0:.0f} s)"
        except Exception as e:
            results[name] = f"FAIL: {e!r}"
        log(f"==== {name}: {results[name]}")
    print(json.dumps(results, indent=1))
