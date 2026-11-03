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
  fsm.py        generic state machine (guards -> timeout -> state tick)
  states.py     IDLE PREFLIGHT TAKEOFF HOVER NAV_WAYPOINTS TARGET_SEARCH TARGET_ID
                PAYLOAD_DROP STRIKE RETURN_HOME LAND FAILSAFE PILOT_OVERRIDE DONE
  guards.py     operator abort, FC link, pilot override, GNSS sanity, geofence, battery, vision
  autonomy.py   tick loop, flight log (JSONL), status
  control.py    operator page :8081: live map + Start / Abort / Land / Reset (+ sim fault buttons)
  mapview.py    what the map draws: fence, route, search points, trail, camera footprint, fixes
  sim.py        fake ArduCopter over real MAVLink + fake camera, for end-to-end tests
missions/       example missions (placeholder field - replace the coordinates)
```

```bash
pip install -e ".[dev]"

bonq-auto check missions/sim_payload.yaml                       # validate a mission
bonq-auto sim missions/sim_payload.yaml --autostart             # fly it in the simulator
bonq-auto sim missions/sim_payload.yaml                         # GUI: open http://localhost:8081, press Start
python -m pytest                                                # unit tests + simulated flights

# on the Pi (FC on UART0, bonq-vision run ... --publish 127.0.0.1:14600)
bonq-auto mav                                                   # telemetry: wiring / params check
bonq-auto run missions/mission.yaml                             # operator page on :8081
bonq-auto run missions/mission.yaml --connect tcp:127.0.0.1:5760   # against ArduPilot SITL
```

Missions only arm when Start is pressed on the operator page. The RC transmitter (mode switch,
emergency stop) always overrides: if the flight mode changes outside autonomy, it stops commanding.
