# ArduCopter SITL (the real ArduPilot flight code, simulated physics) for testing bonq-autonomy.
#   docker build -t bonq-sitl sitl
#   docker run --rm -it -p 5760:5760 -p 5762:5762 -p 5763:5763 bonq-sitl
# Then: bonq-auto run missions/sim_waypoints.yaml --connect tcp:127.0.0.1:5760
# or the scripted scenarios: python sitl/scenarios.py (starts its own containers).
# bonq_frame.json: SITL's quad model is a 3S one; with bonq.parm's 6S battery it had twice the thrust
# (10 m/s climbs, 15 m takeoff overshooting to 44 m). The model is rescaled to 6S.
# SERIAL0 = TCP 5760 (autonomy), SERIAL1 = TCP 5762 (Mission Planner, optional), SERIAL2 = 5763.
FROM ubuntu:24.04
ARG COPTER_URL=https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter
# default params from the same commit as the binary (Copter 4.7.2, fb77356)
ARG PARM_URL=https://raw.githubusercontent.com/ArduPilot/ardupilot/fb773567896014da007bca58358704d4a0d8516f/Tools/autotest/default_params/copter.parm
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates curl \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /sitl
RUN curl -fsSL -o arducopter "$COPTER_URL" && chmod +x arducopter \
    && curl -fsSL -o copter.parm "$PARM_URL"
COPY bonq.parm bonq_frame.json ./
# home = the placeholder field in missions/sim_*.yaml (lat,lon,alt AMSL,heading)
ENV HOME_LOC=32.78,-117.07,100,0 SPEEDUP=1
EXPOSE 5760 5762 5763
CMD exec ./arducopter --model "+:bonq_frame.json" --speedup "$SPEEDUP" --defaults copter.parm,bonq.parm -I0 --home "$HOME_LOC"
