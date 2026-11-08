"""The FC parameter file (params/bonq_fc.param), the SITL parameters and the built-in simulator must
agree with what the autonomy code assumes. These are the mismatches the 2026-11-06 audit found
(payload output set up as a gripper while the code sent DO_SET_SERVO, no battery failsafe action,
TF03 rangefinder type for a TF-Luna); this keeps them from coming back."""

from pathlib import Path

from bonq_autonomy import mission, sim
from bonq_autonomy.cli import main  # noqa: F401  (import check: the CLI module loads)

ROOT = Path(__file__).parent.parent


def _load(path: Path) -> dict[str, float]:
    out = {}
    for line in path.read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        name, value = line.replace(",", " ").split()[:2]
        assert name not in out, f"{path.name}: {name} set twice"
        out[name] = float(value)
    return out


FC = _load(ROOT / "params" / "bonq_fc.param")
SITL = _load(ROOT / "sitl" / "bonq.parm")


def test_payload_release_matches_the_default_method():
    assert mission.Payload().method == "gripper"
    for p in (FC, SITL):
        assert p["GRIP_ENABLE"] == 1 and p["GRIP_TYPE"] == 1 and p["SERVO9_FUNCTION"] == 28


def test_gripper_pwms_match_the_release_hardware():
    """ArduPilot's GRIP_GRAB / GRIP_RELEASE defaults (1900 / 1100) are the reverse of this release
    (closed 1100, open 1900 - the servo method's hold_pwm / release_pwm). Left unset, preflight's GRAB
    would open it on the ground and the drop would close it."""
    pay = mission.Payload()
    for p in (FC, SITL):
        assert p["GRIP_GRAB"] == pay.hold_pwm == p["GRIP_NEUTRAL"]
        assert p["GRIP_RELEASE"] == pay.release_pwm


def test_simulator_mirrors_the_fc():
    s = sim.SimVehicle((32.78, -117.07), "tcpin:127.0.0.1:0")
    try:
        for name in ("GRIP_ENABLE", "SERVO9_FUNCTION", "FLTMODE_CH", *(f"FLTMODE{i}" for i in range(1, 7))):
            assert s.params[name] == FC[name], name
    finally:
        s.conn.close()


def test_battery_failsafe_has_actions():
    for p in (FC, SITL):
        assert p["BATT_FS_LOW_ACT"] == 2      # RTL
        assert p["BATT_FS_CRT_ACT"] == 1      # LAND
        assert p["BATT_CAPACITY"] > 0
        assert p["BATT_LOW_VOLT"] > p["BATT_CRT_VOLT"] > 0
    assert FC["BATT_MONITOR"] > 0             # autonomy's voltage checks need it


def test_companion_link_matches_the_cli_defaults():
    assert FC["SERIAL1_PROTOCOL"] == 2 and FC["SERIAL1_BAUD"] == 921 and FC["BRD_SER1_RTSCTS"] == 0


def test_esc_telemetry_port():
    # MicoAir743v2: UART7 is RX-only on the ESC harness = AM32 serial ESC telemetry (16). DisplayPort
    # (42) lives on SERIAL2 (DJI connector); 42 on SERIAL7 would lose ESC current / voltage logging.
    assert FC["SERIAL7_PROTOCOL"] == 16
    assert "OSD_TYPE" not in FC            # the board default (onboard analog OSD)


def test_rangefinder_is_a_serial_benewake_pointing_down():
    assert FC["RNGFND1_TYPE"] == 20 and FC["RNGFND1_ORIENT"] == 25 == SITL["RNGFND1_ORIENT"]
    assert FC["RNGFND1_MAX"] == SITL["RNGFND1_MAX"] == 8
    assert any(FC.get(f"SERIAL{n}_PROTOCOL") == 9 for n in range(1, 9))


def test_rc_setup():
    assert int(FC["RC_OPTIONS"]) & (1 << 13)  # ELRS at 420 kbaud
    assert 31 in [FC.get(f"RC{n}_OPTION") for n in range(1, 17)]    # motor emergency stop
    # ELRS sends channel 5 (AUX1) as 2-position only: a 3-position mode switch there never reaches the middle
    assert FC["FLTMODE_CH"] >= 6 and FC.get(f"RC{int(FC['FLTMODE_CH'])}_OPTION", 0) == 0
    for name in ("FLTMODE_CH", *(f"FLTMODE{i}" for i in range(1, 7))):
        assert FC[name] == SITL[name], name
    assert FC["FS_THR_ENABLE"] >= 1 and FC["FS_GCS_ENABLE"] >= 1
