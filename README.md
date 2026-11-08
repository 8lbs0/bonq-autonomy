# bonq-autonomy

Mission autonomy for the BONQ UAS: the state machine that flies the competition missions, and the
MAVLink link to the ArduPilot flight controller. Runs on the Raspberry Pi 5 next to
[bonq-vision](https://github.com/8lbs0/bonq-vision), which sends it target detections over UDP.
Full design, FC parameters and bring-up procedure: `C:\BONQ\docs\autonomy\AUTONOMY.md`.

```
bonq_autonomy/
  mavlink.py    MAVLink 2 link: telemetry, commands with ACK, mission/fence upload, params
  vehicle.py    Telemetry snapshot + pose history (pairs camera frames with the pose at capture)
  vision.py     UDP detection feed from bonq-vision (wire format v1 documented here)
  geo.py        flat-earth geodesy, camera ray <-> ground point
  mission.py    mission YAML + every pre-flight check on it
  mission_edit.py  the operator page's mission editor: coordinates as text (decimal / DMS / DDM), save + backup
  basemap.py    aerial imagery under the map: `bonq-auto basemap` downloads USGS NAIP for the field beforehand
  fsm.py        generic state machine (guards -> timeout -> state tick)
  states.py     IDLE PREFLIGHT TAKEOFF HOVER NAV_WAYPOINTS TARGET_SEARCH TARGET_ID
                PAYLOAD_DROP STRIKE RETURN_HOME LAND FAILSAFE PILOT_OVERRIDE DONE
  guards.py     operator abort, FC link, pilot override, GNSS sanity, geofence, battery, vision
  autonomy.py   tick loop, flight log (JSONL), status
  control.py    operator page :8081: live map + Start / Abort / Land / Reset, mission editor (+ sim fault buttons)
  mapview.py    what the map draws: fence, route, search points, trail, camera footprint, fixes
  sim.py        fake ArduCopter over real MAVLink + fake camera, for end-to-end tests
missions/       example missions (placeholder field - replace the coordinates)
params/         bonq_fc.param: the flight controller's ArduPilot parameters (load in Mission Planner)
sitl/           ArduPilot SITL in Docker, with params mirroring the FC; scenarios.py flies 6 scripted checks
```

```bash
pip install -e ".[dev]"

bonq-auto check missions/sim_payload.yaml                       # validate a mission
bonq-auto basemap --mission missions/sim_payload.yaml           # aerial image of the field -> data/maps/ (needs internet)
bonq-auto sim missions/sim_payload.yaml --autostart             # fly it in the simulator
bonq-auto sim missions/sim_payload.yaml                         # GUI: open http://localhost:8081, press Start
python -m pytest                                                # unit tests + simulated flights

# on the Pi (FC on UART0, bonq-vision run ... --hfov 102 --publish 127.0.0.1:14600)
./scripts/setup_pi.sh missions/<field>.yaml                     # venv, systemd unit, operator token
bonq-auto mav                                                   # telemetry: wiring / params check
bonq-auto run missions/<field>.yaml                             # operator page on :8081 (?token=...)
bonq-auto run missions/sim_waypoints.yaml --connect tcp:127.0.0.1:5760   # against ArduPilot SITL
```

Missions can be edited on the operator page (**Edit mission**: type or paste coordinates, see them on
the map, saved and loaded only on the ground, previous file kept in `missions/.mission-backups/`). With an
aerial image of the field in `data/maps/` (`bonq-auto basemap`, then copy it to the Pi) the map shows it
underneath, and clicking the map in the editor adds a point.
Missions only arm when Start is pressed on the operator page (token required). The RC transmitter
(mode switch, emergency stop) always overrides: if the pilot moves the mode switch or the flight
mode changes outside autonomy, it stops commanding. Copy a `missions/sim_*.yaml` for the real field:
replace every coordinate and set the measured `camera_pitch_deg`.

## Work in progress (as of 2026-11-06)

Validated in the built-in simulator (`python -m pytest`, 152 tests) and in ArduPilot SITL (below);
not yet on hardware. Not yet done:

- **Battery params are placeholders.** `params/bonq_fc.param` is set for a 6S 3500 mAh LiPo; the
  PACK-DEPENDENT values (top of the file) and `failsafe.cells` / `min_cell_v` /
  `preflight_min_cell_v` in the mission must be set once the flight pack is chosen.
- **ArduPilot SITL (Copter 4.7, 2026-11-07): all 6 scenarios in `sitl/scenarios.py` pass** -
  waypoints, payload (`DO_GRIPPER` closes at 1100 before takeoff, opens at 1900 over the target),
  strike, pilot mode switch on channel 6, restart in flight (marker -> FAILSAFE RTL), and a
  ground-station GUIDED flight left alone. Not covered in SITL: takeoff-without-ACK and FAILSAFE
  hand-over while the link is down (built-in simulator only). Next: props-off bench (`AUTONOMY.md`
  step 3). ArduPilot refuses to arm unless the throttle stick is low ("Throttle (RC3) is not neutral").
- **Transmitter-dependent:** `FLTMODE_CH` / `FLTMODE1..6` and `RC7_OPTION` (E-stop) assume a
  3-position switch on channel 6 (ELRS sends channel 5 as 2-position only) and the E-stop on
  channel 7 - check on the bench.
- **Team decisions pending:** Pi Wi-Fi in flight (the operator page needs it; the ICD says off),
  mavlink-router vs direct serial, an RC arm switch (REQ-15), the measured `camera_pitch_deg`.
- **Not built:** lens-distortion correction (needs a calibration of the real camera), a lawnmower
  search pattern for a straight-down camera, starting a mission without Wi-Fi.
