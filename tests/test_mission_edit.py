"""Operator-page mission editor: coordinate parsing, form <-> mission, saving with a backup."""

from pathlib import Path

import pytest

from bonq_autonomy import mission, mission_edit as me

ROOT = Path(__file__).parent.parent
LAT, LON = 32.781349, -117.068395          # 32°46'52.86"N 117°04'06.22"W


@pytest.mark.parametrize("text", [
    "32.781349, -117.068395",
    "32.781349 -117.068395",
    "32.781349;-117.068395",
    "  32.781349 ,  -117.068395  ",
    "32.781349N 117.068395W",
    "N32.781349 W117.068395",
    "32°46'52.8564\"N 117°04'06.222\"W",
    "32 46 52.8564 N, 117 4 6.222 W",
    "N32 46.88094 W117 04.1037",
    "32°46.88094'N 117°04.1037'W",
    "32 46.88094, -117 4.1037",
    "32 46 52.8564 -117 4 6.222",
    "W117 04.1037 N32 46.88094",            # longitude first is fine when the letters say so
    "n32.781349 w117.068395",                # lower case
    "32º46′52.8564″N 117º04′06.222″W",       # typographic marks
])
def test_parse_point_formats(text):
    lat, lon = me.parse_point(text)
    assert lat == pytest.approx(LAT, abs=1e-6) and lon == pytest.approx(LON, abs=1e-6)


@pytest.mark.parametrize("text, msg", [
    ("", "empty"),
    ("32.78", "expected latitude and longitude"),
    ("32.78 -117.07 5", "expected latitude and longitude"),
    ("-117.07, 32.78", "put latitude first"),
    ("32.78N 117.07N", "one of N/S and one of E/W"),
    ("-32.78S 117.07E", "either a minus sign or N/S/E/W"),
    ("32 61 0 N 117 0 0 W", "minutes must be under 60"),
    ("32.5 30 N 117 0 W", "degrees must be whole"),
    ("32 46 -52 N 117 4 6 W", "only the degrees can carry a sign"),
    ("95, 10", "latitude over 90: put latitude first"),
    ("95N 10E", "outside -90..90"),
    ("32.78, -190", "outside -180..180"),
    ("thirty-two, minus 117", "can't read"),
    ("32.78 117.07 W", "one of N/S and one of E/W"),
    ("32.78 N W 117.07", "put N/S/E/W after each number"),
])
def test_parse_point_errors(text, msg):
    with pytest.raises(ValueError, match=msg):
        me.parse_point(text)


def test_parse_points_lines_comments_and_errors():
    pts, errs = me.parse_points("# fence, clockwise\n32.78, -117.07\n\n32.79, -117.07  # NE\nnonsense\n")
    assert pts == [(32.78, -117.07), (32.79, -117.07)]
    assert errs == ["line 5: can't read 'nonsense' as a coordinate"]


@pytest.mark.parametrize("name", ["sim_waypoints", "sim_payload", "sim_strike"])
def test_editable_then_build_is_the_same_mission(name):
    m = mission.load(ROOT / "missions" / f"{name}.yaml")
    m2, errors = me.build(m, me.editable(m))
    assert errors == {} and m2 == m


def test_build_applies_the_form_and_keeps_everything_else():
    m = mission.load(ROOT / "missions" / "sim_payload.yaml")
    f = me.editable(m)
    f.update(search_center="N32 46.9 W117 4.1", drop_alt_m="12", camera_pitch_deg="60", name="day 2")
    m2, errors = me.build(m, f)
    assert errors == {}
    assert m2.search.center == pytest.approx((32 + 46.9 / 60, -(117 + 4.1 / 60)))
    assert (m2.payload.drop_alt_m, m2.camera_pitch_deg, m2.name) == (12.0, 60.0, "day 2")
    assert m2.target == m.target and m2.failsafe == m.failsafe and m2.sim == m.sim     # untouched


def test_build_reports_field_errors():
    m = mission.load(ROOT / "missions" / "sim_payload.yaml")
    f = me.editable(m)
    f.update(fence="32.78, -117.07\nbad line", takeoff_alt_m="ten", cruise_alt_m="", kind="survey",
             search_center="32.78, -117.07\n32.79, -117.07", camera_pitch_deg="")
    m2, errors = me.build(m, f)
    assert m2 is None
    assert errors["fence"].startswith("line 2:")
    assert errors["takeoff_alt_m"] == "must be a number" and errors["cruise_alt_m"] == "required"
    assert "waypoints" in errors["kind"] and errors["search_center"] == "one point only"
    assert "camera_pitch_deg" not in errors                 # may be empty (waypoint missions)


def test_problems_still_come_from_the_mission_checks():
    m = mission.load(ROOT / "missions" / "sim_payload.yaml")
    f = me.editable(m)
    f["search_center"] = "32.70, -117.07"                   # ~9 km south: outside the fence
    m2, errors = me.build(m, f)
    assert errors == {} and any("outside the fence" in p for p in m2.problems())


def test_servo_keys_only_written_for_the_servo_method(tmp_path):
    m = mission.load(ROOT / "missions" / "sim_payload.yaml")
    assert "servo" not in me.to_dict(m)["payload"]
    servo = mission.from_dict({**me.to_dict(m), "payload": {"method": "servo", "servo": 10}})
    assert me.to_dict(servo)["payload"]["servo"] == 10


def test_save_writes_a_loadable_file_and_keeps_a_backup(tmp_path):
    src = ROOT / "missions" / "sim_waypoints.yaml"
    path = tmp_path / "field.yaml"
    path.write_text(src.read_text())
    m = mission.load(path)
    f = me.editable(m)
    f["waypoints"] = "32.7815, -117.0695\n32.7818, -117.0679"
    m2, _ = me.build(m, f)
    tmp = me.write_tmp(path, m2)
    assert tmp.exists() and path.read_text() == src.read_text()           # nothing replaced yet
    backup = me.commit(path, tmp)
    assert mission.load(path) == m2 and not tmp.exists()
    assert backup.parent.name == ".mission-backups" and backup.read_text() == src.read_text()
    assert path.read_text().startswith("# Saved by the operator page mission editor")
