"""What the operator page's map draws: mission geometry plus live state, as plain lat/lon lists."""

from __future__ import annotations

import math
import time

from . import geo

FOOTPRINT_CLIP_M = 150.0   # rays at or above the horizon are drawn this far out


def geometry(auto) -> dict:
    m, t = auto.mission, auto.vehicle.tel
    home = list(t.home[:2]) if t.home else (list(m.sim.home) if m.sim.home else None)
    return {"name": m.name, "kind": m.kind, "home": home, "fence": m.fence.polygon, "max_alt_m": m.fence.max_alt_m,
            "route": m.route(),
            "search": m.search_points() if m.needs_target and m.search.center else [],
            "search_center": m.search.center if m.needs_target else None,
            "max_target_dist_m": m.search.max_target_dist_m if m.needs_target else None,
            "rule_out_radius_m": m.target.rule_out_radius_m}


def footprint(auto) -> list | None:
    """Ground outline of the camera's view, from the latest frame's geometry and the current pose."""
    frame = auto.vision.latest() if auto.vision else None
    t, now = auto.vehicle.tel, time.monotonic()
    if frame is None or not frame.f_px or t.lat is None or auto.mission.camera_pitch_deg is None:
        return None
    agl = t.agl(now)
    if not agl or agl < 0.5:
        return None
    tx, ty = (frame.width / 2) / frame.f_px, (frame.height / 2) / frame.f_px
    edge = [(-tx + 2 * tx * i / 8, -ty) for i in range(8)] + [(tx, -ty + 2 * ty * i / 8) for i in range(8)] + \
           [(tx - 2 * tx * i / 8, ty) for i in range(8)] + [(-tx, ty - 2 * ty * i / 8) for i in range(8)]
    pts = []
    for a, b in edge:
        n, e, d = geo.ray_ned(math.degrees(math.atan(a)), math.degrees(math.atan(b)), t.roll, t.pitch, t.yaw,
                              auto.mission.camera_pitch_deg)
        h = math.hypot(n, e)
        if d > 1e-3 and h * agl / d <= FOOTPRINT_CLIP_M:
            n, e = n * agl / d, e * agl / d
        elif h > 1e-9:
            n, e = n / h * FOOTPRINT_CLIP_M, e / h * FOOTPRINT_CLIP_M
        else:
            continue
        pts.append(list(geo.offset(t.lat, t.lon, n, e)))
    return pts


def live(auto) -> dict:
    st, ctx, now = auto.sm.state, auto.ctx, time.monotonic()
    t = auto.vehicle.tel
    out = {"trail": list(auto.trail),
           "footprint": footprint(auto),
           "fixes": [[f.lat, f.lon, f.confirmed, round(now - f.t, 1)] for f in ctx.data.get("fix_log", ())
                     if now - f.t < 60],
           "ruled_out": [list(p) for p in ctx.data.get("ruled_out", ())],
           "target": ctx.data.get("target"),
           "estimate": None, "standoff": None, "aim": None,
           "aircraft": None if t.lat is None else {"lat": t.lat, "lon": t.lon, "alt": t.alt_rel,
                                                    "yaw_deg": math.degrees(t.yaw) % 360, "armed": t.armed}}
    if st is not None and st.name == "TARGET_ID":
        out["estimate"] = list(st.estimate) if st.estimate else None
        out["standoff"] = list(st.standoff[:2]) if st.standoff else None
    if st is not None and st.name in ("PAYLOAD_DROP", "STRIKE"):
        out["aim"] = [st.lat, st.lon]
    return out
