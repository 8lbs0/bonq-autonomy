"""Flat-earth geodesy for a field a few km across, and camera-ray <-> ground-point projection.

Frames:
  NED   north, east, down (m), local tangent plane at the vehicle
  body  FRD: x forward, y right, z down (ArduPilot convention)
  cam   x right, y down (image rows), z out of the lens

The camera is fixed to the body, pitched `cam_pitch_deg` below the nose (0 = looking straight ahead,
90 = straight down), with the top of the image toward the nose when it looks down. A detection's
bearing is (atan(dx / f), atan(dy / f)) from the image centre - exactly what the vision detector
reports as `bearing_deg` - so tan() of it is the ray in camera coordinates.
"""

from __future__ import annotations

import math

EARTH_R = 6_371_000.0

Vec = tuple[float, float, float]


def ne_offset(lat0: float, lon0: float, lat1: float, lon1: float) -> tuple[float, float]:
    """(north, east) metres from point 0 to point 1."""
    north = math.radians(lat1 - lat0) * EARTH_R
    east = math.radians(lon1 - lon0) * EARTH_R * math.cos(math.radians((lat0 + lat1) / 2))
    return north, east


def offset(lat: float, lon: float, north: float, east: float) -> tuple[float, float]:
    """The point `north`, `east` metres from (lat, lon)."""
    lat1 = lat + math.degrees(north / EARTH_R)
    lon1 = lon + math.degrees(east / (EARTH_R * math.cos(math.radians((lat + lat1) / 2))))
    return lat1, lon1


def distance_m(lat0: float, lon0: float, lat1: float, lon1: float) -> float:
    return math.hypot(*ne_offset(lat0, lon0, lat1, lon1))


def bearing_deg(lat0: float, lon0: float, lat1: float, lon1: float) -> float:
    """Compass bearing from point 0 to point 1, 0-360."""
    n, e = ne_offset(lat0, lon0, lat1, lon1)
    return math.degrees(math.atan2(e, n)) % 360


def wrap180(deg: float) -> float:
    return (deg + 180) % 360 - 180


def point_in_polygon(lat: float, lon: float, poly: list[tuple[float, float]]) -> bool:
    """Ray casting in a local metric frame around the first vertex."""
    pts = [ne_offset(poly[0][0], poly[0][1], a, b) for a, b in poly]
    y, x = ne_offset(poly[0][0], poly[0][1], lat, lon)
    inside = False
    for (y1, x1), (y2, x2) in zip(pts, pts[1:] + pts[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def body_to_ned(roll: float, pitch: float, yaw: float) -> list[list[float]]:
    """Rotation matrix (ZYX Euler, radians): v_ned = R @ v_body."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
            [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
            [-sp, sr * cp, cr * cp]]


def _mul(m, v: Vec) -> Vec:
    return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))


def _mul_t(m, v: Vec) -> Vec:
    return tuple(m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2] for i in range(3))


def _cam_axes(cam_pitch_deg: float) -> tuple[Vec, Vec, Vec]:
    """Camera x (right), y (down), z (optical) axes expressed in the body frame."""
    t = math.radians(cam_pitch_deg)
    return (0.0, 1.0, 0.0), (-math.sin(t), 0.0, math.cos(t)), (math.cos(t), 0.0, math.sin(t))


def ray_ned(bearing_x_deg: float, bearing_y_deg: float, roll: float, pitch: float, yaw: float,
            cam_pitch_deg: float) -> Vec:
    """Direction (not normalised) of the ray through a detection, in NED."""
    tx, ty = math.tan(math.radians(bearing_x_deg)), math.tan(math.radians(bearing_y_deg))
    cx, cy, cz = _cam_axes(cam_pitch_deg)
    body = tuple(tx * a + ty * b + c for a, b, c in zip(cx, cy, cz))
    return _mul(body_to_ned(roll, pitch, yaw), body)


def ground_point(bearing_x_deg: float, bearing_y_deg: float, agl_m: float, roll: float, pitch: float,
                 yaw: float, cam_pitch_deg: float, max_range_m: float = 500.0):
    """Where the ray through a detection meets flat ground `agl_m` below the camera.

    Returns (north, east, slant_range) metres from the vehicle, or None if the ray points at or
    above the horizon (or hits the ground absurdly far away - a ray grazing the horizon turns
    a fraction of a degree of attitude error into hundreds of metres)."""
    n, e, d = ray_ned(bearing_x_deg, bearing_y_deg, roll, pitch, yaw, cam_pitch_deg)
    if d <= 1e-6 or agl_m <= 0:
        return None
    s = agl_m / d
    north, east = n * s, e * s
    slant = math.sqrt(north * north + east * east + agl_m * agl_m)
    if slant > max_range_m:
        return None
    return north, east, slant


def project_to_camera(north: float, east: float, down: float, roll: float, pitch: float, yaw: float,
                      cam_pitch_deg: float):
    """Inverse of ground_point: bearing (x, y) in degrees and range of a point at NED offset
    (north, east, down) from the camera, or None if it is behind the lens."""
    bx, by, bz = _mul_t(body_to_ned(roll, pitch, yaw), (north, east, down))
    ax, ay, az = _cam_axes(cam_pitch_deg)
    cx = bx * ax[0] + by * ax[1] + bz * ax[2]
    cy = bx * ay[0] + by * ay[1] + bz * ay[2]
    cz = bx * az[0] + by * az[1] + bz * az[2]
    if cz <= 1e-6:
        return None
    return (math.degrees(math.atan(cx / cz)), math.degrees(math.atan(cy / cz)),
            math.sqrt(north * north + east * east + down * down))
