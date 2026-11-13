"""bonq-auto: mission autonomy for BONQ.

    bonq-auto check missions/payload.yaml                     validate a mission, print a summary
    bonq-auto mav                                             watch FC telemetry (bring-up, wiring check)
    bonq-auto run missions/payload.yaml                       fly it: FC on /dev/ttyAMA0, vision on UDP 14600
    bonq-auto sim missions/sim_payload.yaml --autostart       the same, against the built-in simulator
"""

from __future__ import annotations

import argparse
import json
import math
import os
import secrets
import signal
import socket
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from . import geo
from . import mission as mission_mod


def _load(path) -> "mission_mod.Mission":
    try:
        return mission_mod.load(path)
    except (OSError, ValueError, TypeError) as e:
        sys.exit(f"{path}: {e}")


def _latlon(s: str) -> tuple[float, float]:
    a, b = s.split(",")
    return float(a), float(b)


def _free_port(kind=socket.SOCK_DGRAM) -> int:
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _printer(t0: float):
    def echo(rec: dict):
        k, dt = rec["kind"], time.monotonic() - t0
        if k == "transition":
            print(f"[{dt:7.1f}s] {rec['from'] or '-':>14} -> {rec['to']:<14} {rec['reason']}", flush=True)
        elif k == "fc":
            print(f"[{dt:7.1f}s] {'FC':>14}    {rec['text']}", flush=True)
        elif k in ("payload", "rejected", "error"):
            print(f"[{dt:7.1f}s] {k:>14}    " + json.dumps({x: y for x, y in rec.items() if x not in ('t', 'kind')}),
                  flush=True)
    return echo


def cmd_check(args):
    m = _load(args.mission)
    print(json.dumps(m.summary(), indent=1))
    problems = m.problems()
    for p in problems:
        print("PROBLEM:", p)
    if problems:
        sys.exit(1)
    print("OK")


def _new_since(items: list, last) -> list:
    """Entries of a bounded deque (as a list) that came after `last`, found by identity: each
    STATUSTEXT is its own tuple. A count or index stops working once the deque is full (audit R6)."""
    for i in range(len(items) - 1, -1, -1):
        if items[i] is last:
            return items[i + 1:]
    return items   # first call, or `last` already rolled off: everything still held is new


def cmd_mav(args):
    from .mavlink import MavVehicle

    v = MavVehicle(args.connect, baud=args.baud)
    print(f"waiting for a heartbeat on {args.connect} ...", flush=True)
    if not v.wait_connected(args.wait):
        sys.exit("no heartbeat: check wiring (Pi TX->FC RX, RX->TX, GND), SERIALn_PROTOCOL=2 and the baud rate")
    print(f"connected to sys {v.target_system} comp {v.target_component}")
    last = None
    t_end = time.monotonic() + args.seconds if args.seconds else float("inf")
    try:
        while time.monotonic() < t_end:
            t, now = v.tel, time.monotonic()
            for ts, sev, text in (new := _new_since(list(t.statustext), last)):
                print(f"  FC: {text}")
            last = new[-1] if new else last
            agl = t.agl(now)
            print(f"{t.mode or '?':<9} {'ARMED' if t.armed else 'disarmed':<8} fix {t.gps_fix} sats {t.sats:<2} "
                  f"pos {t.lat if t.lat is None else f'{t.lat:.6f},{t.lon:.6f}'} alt {t.alt_rel} "
                  f"agl {agl if agl is None else round(agl, 2)} rngfnd {t.rangefinder_m} batt {t.battery_pct}% "
                  f"ekf {t.ekf_ok} link {now - t.t_heartbeat:.1f}s", flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        v.close()


def _serve_and_run(auto, args, stop: threading.Event, until=None, actions=None):
    if args.port:
        from .control import serve

        serve(auto, port=args.port, token=args.token, actions=actions,
              mission_path=getattr(args, "mission_path", None), maps_dir=args.maps)
        # A one-off token is only usable if printed. A configured one (--token / $BONQ_TOKEN, the
        # service's /etc/default/bonq-autonomy) is not: stdout ends up in the journal, which more
        # people can read than the token file.
        if not args.token:
            q = ""
        elif getattr(args, "token_generated", False):
            q = f"?token={args.token}"
        else:
            q = "?token=<BONQ_TOKEN>"
        print(f"operator page: http://localhost:{args.port}/{q}  "
              f"(other machines: http://{socket.gethostname()}.local:{args.port}/{q})", flush=True)
    auto.run(stop, until=until)


def _vision_for_run(m, args, v):
    """The detection source for `run`. The UDP receiver is created whatever the start-up mission is:
    the operator page can change a waypoints mission to payload / strike, and nothing can create the
    receiver after start-up (audit R1). Listening costs nothing when no mission uses it."""
    from .vision import UdpVision

    if m.needs_target and args.sim_vision:
        from .sim import SimVision, TelemetryTruth

        target = m.sim.target or m.search.center
        print(f"simulated camera: target {target}, decoys {len(m.sim.decoys)}", flush=True)
        return SimVision(TelemetryTruth(v), target, cam_pitch_deg=m.camera_pitch_deg, decoys=list(m.sim.decoys))
    return UdpVision(port=args.vision_port)


def cmd_run(args):
    from .autonomy import Autonomy
    from .mavlink import MavVehicle

    m = _load(args.mission)
    if m.problems():
        sys.exit("mission has problems, run `bonq-auto check` on it")
    if args.port and not args.token:
        # Start arms and takes off: on the real aircraft the page is never open to anyone on the network.
        args.token = secrets.token_urlsafe(9)
        args.token_generated = True
        print("no --token / $BONQ_TOKEN given: using a one-off token for this run", flush=True)
    log = Path(args.log_dir) / f"flight_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
    v = MavVehicle(args.connect, baud=args.baud)
    print(f"waiting for the FC on {args.connect} ...", flush=True)
    if not v.wait_connected(args.wait):
        sys.exit("no heartbeat from the FC")
    vision = _vision_for_run(m, args, v)
    auto = Autonomy(v, vision, m, log_path=log, echo=_printer(time.monotonic()), run_marker=args.run_marker)
    args.mission_path = str(Path(args.mission).resolve())   # the operator page's mission editor saves here
    v.log = auto.event
    print(f"logging to {log}", flush=True)

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        _serve_and_run(auto, args, stop)
    finally:
        # Never leave the aircraft holding a stale GUIDED target with nobody steering it. (A crash
        # skips this; the restarted service finds the aircraft flying and goes to FAILSAFE itself.)
        st = auto.sm.state
        if st is not None and st.airborne and v.tel.armed:
            from .guards import descending

            action = "LAND" if descending(auto.ctx, st) else m.failsafe.action
            print(f"autonomy stopping in flight: commanding {action}", flush=True)
            v.set_mode(action)
        v.close()
        if vision:
            vision.close()


def cmd_sim(args):
    from .autonomy import Autonomy
    from .mavlink import MavVehicle
    from .sim import SimVehicle, SimVision
    from .vision import UdpVision

    m = _load(args.mission)
    if m.problems():
        sys.exit("mission has problems, run `bonq-auto check` on it")
    home = _latlon(args.home) if args.home else (m.sim.home or (m.fence.polygon and _centroid(m.fence.polygon)))
    if not home:
        sys.exit("give --home LAT,LON (or sim.home in the mission)")
    target = None if args.no_target else (_latlon(args.target) if args.target else m.sim.target or m.search.center)
    decoys = [_latlon(d) for d in args.decoy] if args.decoy else list(m.sim.decoys)

    port = _free_port(socket.SOCK_STREAM)
    sim = SimVehicle(tuple(home), f"tcpin:127.0.0.1:{port}", speedup=args.speedup).start()
    v = MavVehicle(f"tcp:127.0.0.1:{port}")
    vision_port = _free_port() if args.udp_vision else None
    cam_pitch = m.camera_pitch_deg if m.camera_pitch_deg is not None else 90.0   # waypoints missions: unused
    sim_vision = SimVision(sim, target, cam_pitch_deg=cam_pitch, decoys=decoys, seed=args.seed,
                           publish=("127.0.0.1", vision_port) if vision_port else None)
    vision = UdpVision(port=vision_port) if vision_port else sim_vision
    if not v.wait_connected(10):
        sys.exit("simulator did not come up")
    log = Path(args.log_dir) / f"sim_{datetime.now():%Y%m%d_%H%M%S}.jsonl" if args.log_dir else None
    t0 = time.monotonic()
    auto = Autonomy(v, vision, m, log_path=log, echo=_printer(t0))
    v.log = auto.event
    print(f"sim: home {home}, target {target}, decoys {len(decoys)}, speedup x{args.speedup}"
          + (f", log {log}" if log else ""), flush=True)

    def sim_status():
        est = auto.ctx.data.get("target")
        err = geo.distance_m(*target, est["lat"], est["lon"]) if target and est else None
        return {"truth": sim.truth(), "target": target, "decoys": decoys, "speedup": args.speedup,
                "target_error_m": err, "camera_on": sim_vision.enabled}

    def toggle_camera():
        sim_vision.enabled = not sim_vision.enabled

    auto.extra_status = sim_status
    actions = {"gps_glitch": ("GPS glitch (60 m)", lambda: sim.gps_glitch(60.0)),
               "gps_ok": ("GPS normal", lambda: sim.gps_glitch(0.0)),
               "battery_low": ("Battery to 20%", lambda: sim.set_battery(20)),
               "link_drop": ("Drop FC link 5 s", lambda: sim.drop_link(5.0)),
               "pilot_loiter": ("Pilot: LOITER", lambda: sim.pilot_set_mode("LOITER")),
               "pilot_land": ("Pilot: LAND", lambda: sim.pilot_set_mode("LAND")),
               "camera": ("Camera on / off", toggle_camera),
               "respawn": ("Respawn at home", sim.respawn)}

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    flags = {"started": False, "left_idle": False}

    def until(a):
        """--autostart: press Start once, stop when the run ends (DONE, or back to IDLE)."""
        if not flags["started"]:
            flags["started"] = a.request("start")
            return False
        flags["left_idle"] |= a.sm.name != "IDLE"
        return a.sm.name == "DONE" or (flags["left_idle"] and a.sm.name == "IDLE")

    try:
        _serve_and_run(auto, args, stop, until=until if args.autostart else None, actions=actions)
    finally:
        st = auto.status()
        result = {"final_state": st["state"], "reason": st["reason"], "target": st["target"], **st["result"],
                  "sim_seconds": round(time.monotonic() - t0, 1)}
        if target and st["target"]:
            result["target_error_m"] = round(geo.distance_m(*target, st["target"]["lat"], st["target"]["lon"]), 2)
        print(json.dumps(result, indent=1))
        for x in (vision, sim_vision):
            x.close()
        v.close()
        sim.close()


def cmd_basemap(args):
    from . import basemap

    if args.bounds:
        try:
            s, w, n, e = (float(x) for x in args.bounds.split(","))
        except ValueError:
            sys.exit("--bounds is SOUTH,WEST,NORTH,EAST in decimal degrees")
        bounds, name = (s, w, n, e), "field"
    elif args.mission:
        m = _load(args.mission)
        pts = list(m.fence.polygon) + m.route() + (m.search_points() if m.needs_target and m.search.center else [])
        pts += [m.sim.home] if m.sim.home else []
        if not pts:
            sys.exit("the mission has no fence or route to frame: use --bounds")
        bounds, name = basemap.bbox_around(pts, args.margin), Path(args.mission).stem
    else:
        sys.exit("give --mission <file> or --bounds SOUTH,WEST,NORTH,EAST")
    out = Path(args.out) if args.out else Path("data/maps") / name
    print(f"asking {basemap.SOURCE} for {bounds[0]:.6f},{bounds[1]:.6f} .. {bounds[2]:.6f},{bounds[3]:.6f} ...", flush=True)
    try:
        info = basemap.fetch(bounds, out, args.resolution)
    except (OSError, RuntimeError, ValueError) as e:
        sys.exit(f"no imagery: {e}")
    b = info["bounds"]
    w_m = (b["east"] - b["west"]) * basemap.M_PER_DEG_LON * math.cos(math.radians((b["south"] + b["north"]) / 2))
    print(f"saved {out.with_suffix('.jpg')} ({info['width']} x {info['height']} px, ~{w_m / info['width']:.2f} m/px) "
          f"and {out.with_suffix('.json')}")
    print(f"on the Pi it goes in ~/bonq-autonomy/data/maps/:  scp {out.with_suffix('.*')} lb@bonq.local:~/bonq-autonomy/data/maps/")


def _centroid(poly):
    return sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bonq-auto", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("check", help="validate a mission file")
    p.add_argument("mission")
    p.set_defaults(fn=cmd_check)

    def link_args(p):
        p.add_argument("--connect", default="/dev/ttyAMA0", help="serial device or udpin:/udpout:/tcp: (SITL)")
        p.add_argument("--baud", type=int, default=921600)
        p.add_argument("--wait", type=float, default=30, help="seconds to wait for the FC heartbeat")

    p = sub.add_parser("mav", help="print FC telemetry once a second")
    link_args(p)
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl-C)")
    p.set_defaults(fn=cmd_mav)

    def run_args(p):
        p.add_argument("mission")
        p.add_argument("--port", type=int, default=8081, help="operator page port (0 = off)")
        p.add_argument("--maps", default="data/maps",
                       help="folder of aerial images from `bonq-auto basemap` (the page picks the one covering the mission)")
        p.add_argument("--token", default=os.environ.get("BONQ_TOKEN") or None,
                       help="require this X-Token on operator commands (default $BONQ_TOKEN; `run` makes one up if unset)")

    p = sub.add_parser("run", help="fly a mission on the real aircraft")
    run_args(p)
    link_args(p)
    p.add_argument("--vision-port", type=int, default=14600, help="UDP port bonq-vision publishes to")
    p.add_argument("--sim-vision", action="store_true",
                   help="simulated camera instead of bonq-vision (for ArduPilot SITL): target from the mission's sim: section")
    p.add_argument("--log-dir", default="data/flights")
    p.add_argument("--run-marker", default="data/autonomy_flying",
                   help="file that marks a flight as autonomy's own, so a restarted instance takes it back "
                        "to a failsafe (and leaves flights a ground station is running alone)")
    p.set_defaults(fn=cmd_run)

    p = sub.add_parser("sim", help="fly a mission against the built-in simulator")
    run_args(p)
    p.add_argument("--autostart", action="store_true", help="press Start at once and exit when the mission ends")
    p.add_argument("--speedup", type=float, default=3.0, help="vehicle moves this many times faster than real time")
    p.add_argument("--home", help="LAT,LON (default: sim.home, else the fence centroid)")
    p.add_argument("--target", help="LAT,LON of the simulated target (default: sim.target, else search.center)")
    p.add_argument("--no-target", action="store_true", help="no target on the field (tests the search timeout)")
    p.add_argument("--decoy", action="append", help="LAT,LON of a red non-circle decoy (repeatable)")
    p.add_argument("--udp-vision", action="store_true", help="route simulated detections over UDP like the real feed")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--log-dir", default=None)
    p.set_defaults(fn=cmd_sim)

    p = sub.add_parser("basemap", help="download aerial imagery for the operator page's map (before the trip)")
    p.add_argument("--mission", help="frame this mission's fence, route and search area")
    p.add_argument("--bounds", help="SOUTH,WEST,NORTH,EAST in decimal degrees, instead of --mission")
    p.add_argument("--margin", type=float, default=100.0, help="metres added around the mission (default 100)")
    p.add_argument("--resolution", type=float, default=0.3, help="metres per pixel to ask for (default 0.3, max 4000 px)")
    p.add_argument("--out", help="output path without extension (default data/maps/<mission name>)")
    p.set_defaults(fn=cmd_basemap)

    args = ap.parse_args(argv)
    args.fn(args)


if __name__ == "__main__":
    main()
