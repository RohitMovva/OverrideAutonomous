"""Health checks for the drive motor health stream (DRIVEHEALTH).

Two layers, same shape as test_lift.py:
  * Parser round-trips on synthetic lines, so the format is verified even before
    a log carries the newest fields. The format IS the contract — if
    Robot::logDriveHealth / logSideHealth changes, these fail loudly.
  * Invariants over any real log in tests/logs/ that carries DRIVEHEALTH
    samples. Logs without it are skipped.

The headline invariant is test_partner_currents_balanced. The two motors on a
side are mechanically coupled — same shaft speed, same command — so under a
shared load their current draw should track. A sustained split means one motor
is not carrying its share, and the message names the port to pull. That is a
hardware alarm in the same spirit as test_drivetrain_sides_symmetric: a failure
here is evidence, not noise.

The invariants' thresholds, messages and logic live in log_analysis/checks.py (shared
with the log viewer's Findings panel); the docstrings there state each one.

Run:  pytest tests/test_health.py -v
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from log_analysis import checks
from log_analysis.health_parser import (
    parse_health_log,
    health_sessions_with_data,
)
from log_analysis.robot_config import profile

LOG_DIR = Path(__file__).parent / "logs"

SYNTHETIC_LOG = """\
[00:00:00.000] [INFO] Logger initialized successfully
[00:00:02.100] [LOG] DRIVEHEALTH auton L0 port=-18 tempC=35 curMA=810 W=5.2 eff=71 ovt=0
[00:00:02.100] [LOG] DRIVEHEALTH auton L1 port=19 tempC=36 curMA=888 W=5.6 eff=68 ovt=0
[00:00:02.100] [LOG] DRIVEHEALTH auton R0 port=15 tempC=35 curMA=489 W=3.1 eff=75 ovt=0
[00:00:02.100] [LOG] DRIVEHEALTH auton R1 port=-9 tempC=57 curMA=764 W=4.8 eff=70 ovt=1
[00:00:02.200] [LOG] DRIVEHEALTH driver L0 port=-18 tempC=-- curMA=-- W=-- eff=-- ovt=--
"""

LEGACY_LOG = """\
[00:00:00.000] [INFO] Logger initialized successfully
[00:00:02.192] [LOG] DRIVEHEALTH auton | L tempC=35,35 curMA=810,888 ovt=0,0 | R tempC=35,36 curMA=489,764 ovt=0,1
[00:00:02.292] [LOG] DRIVEHEALTH auton | L tempC=35,35 curMA=900,910 W=5.2,5.6 eff=71,68 ovt=0,0 | R tempC=35,36 curMA=500,700 W=3.1,4.8 eff=75,70 ovt=0,0
"""


# ------------------------------------------------------------------ parser

def test_parser_roundtrip(tmp_path):
    """The parser must recover every field of the per-motor DRIVEHEALTH format."""
    p = tmp_path / "synthetic.txt"
    p.write_text(SYNTHETIC_LOG)
    sessions = parse_health_log(p)
    assert len(sessions) == 1
    s = sessions[0]

    assert len(s.samples) == 5
    assert s.motors == [("L", 0), ("L", 1), ("R", 0), ("R", 1)]
    assert s.has_power and s.has_efficiency

    l0 = s.by_motor("L", 0)[0]
    assert l0.context == "auton" and l0.port == -18
    assert l0.temp_c == 35.0 and l0.current_ma == 810.0
    assert l0.power_w == 5.2 and l0.efficiency_pct == 71.0
    assert l0.over_temp is False
    # volts seen = P/I, the "is this motor receiving its command" discriminator
    assert abs(l0.volts - 5.2 / 0.810) < 1e-6

    r1 = s.by_motor("R", 1)[0]
    assert r1.port == -9 and r1.over_temp is True and r1.temp_c == 57.0

    assert s.ports() == {("L", 0): -18, ("L", 1): 19, ("R", 0): 15, ("R", 1): -9}
    assert {x.context for x in s.samples} == {"auton", "driver"}


def test_unreadable_channels_parse_as_nan(tmp_path):
    """"--" is what logDriveHealth prints for PROS_ERR_F/PROS_ERR; it must not
    become a number. A dropped motor has to stay visibly absent."""
    p = tmp_path / "synthetic.txt"
    p.write_text(SYNTHETIC_LOG)
    s = parse_health_log(p)[0]
    dead = [x for x in s.by_motor("L", 0) if x.context == "driver"][0]
    assert math.isnan(dead.temp_c) and math.isnan(dead.current_ma)
    assert math.isnan(dead.power_w) and math.isnan(dead.efficiency_pct)
    assert math.isnan(dead.volts)
    assert dead.over_temp is False


def test_parser_reads_legacy_per_side_format(tmp_path):
    """Logs captured before the per-motor split still parse, so they stay
    analysable. W=/eff= were added later again, hence optional."""
    p = tmp_path / "legacy.txt"
    p.write_text(LEGACY_LOG)
    s = parse_health_log(p)[0]

    assert len(s.samples) == 8          # 2 lines x 4 motors
    assert s.motors == [("L", 0), ("L", 1), ("R", 0), ("R", 1)]

    first_l1 = s.by_motor("L", 1)[0]
    assert first_l1.current_ma == 888.0 and first_l1.temp_c == 35.0
    assert first_l1.power_w is None and first_l1.efficiency_pct is None
    assert s.by_motor("R", 1)[0].over_temp is True

    second_l0 = s.by_motor("L", 0)[1]
    assert second_l0.power_w == 5.2 and second_l0.efficiency_pct == 71.0

    # No port= column in the legacy format, so ports come from the old robot's main.cpp
    # wiring (a log without a ROBOT line is the old robot's)
    DRIVE_PORTS = profile(None).drive_ports
    assert s.ports() == {("L", 0): DRIVE_PORTS["L"][0], ("L", 1): DRIVE_PORTS["L"][1],
                         ("R", 0): DRIVE_PORTS["R"][0], ("R", 1): DRIVE_PORTS["R"][1]}


# --------------------------------------------------- invariants over real logs

def _health_logs():
    if not LOG_DIR.exists():
        return []
    out = []
    for path in sorted(LOG_DIR.glob("*.txt")) + sorted(LOG_DIR.glob("*.log")):
        try:
            if health_sessions_with_data(parse_health_log(path)):
                out.append(path.name)
        except OSError:
            continue
    return out


_HEALTH_LOGS = _health_logs()


@pytest.fixture(params=_HEALTH_LOGS or [pytest.param("<none>", marks=pytest.mark.skip(
    reason="no log in tests/logs/ contains DRIVEHEALTH samples yet"))],
                ids=lambda n: n)
def health(request):
    sessions = health_sessions_with_data(parse_health_log(LOG_DIR / request.param))
    samples = [s for sess in sessions for s in sess.samples]
    return request.param, sessions, samples


def _check(check_id: str, health) -> None:
    """pytest's outcome for a shared check (log_analysis/checks.py)."""
    name, sessions, _samples = health
    result = checks.run_check(check_id, name, sessions)
    if result.status == "skip":
        pytest.skip(result.message)
    assert result.passed, result.message


def test_no_unreadable_channels(health):
    """checks.no_unreadable_channels"""
    _check("no_unreadable_channels", health)


def test_temperature_plausible(health):
    """checks.temperature_plausible"""
    _check("temperature_plausible", health)


def test_current_within_plausible_range(health):
    """checks.current_within_plausible_range"""
    _check("current_within_plausible_range", health)


def test_efficiency_in_range(health):
    """checks.efficiency_in_range"""
    _check("efficiency_in_range", health)


def test_battery_voltage_plausible(health):
    """checks.battery_voltage_plausible"""
    _check("battery_voltage_plausible", health)


def test_battery_holds_up_across_session(health):
    """checks.battery_holds_up_across_session"""
    _check("battery_holds_up_across_session", health)


def test_over_temp_flag_agrees_with_temperature(health):
    """checks.over_temp_flag_agrees_with_temperature"""
    _check("over_temp_flag_agrees_with_temperature", health)


def test_partner_currents_balanced(health):
    """checks.partner_currents_balanced"""
    _check("partner_currents_balanced", health)


def test_no_motor_cuts_out_under_load(health):
    """checks.no_motor_cuts_out_under_load"""
    _check("no_motor_cuts_out_under_load", health)


def test_ports_match_wiring(health):
    """checks.ports_match_wiring"""
    _check("ports_match_wiring", health)


def test_sampling_period_matches_firmware(health):
    """checks.sampling_period_matches_firmware"""
    _check("sampling_period_matches_firmware", health)


def test_timestamps_monotonic_within_session(health):
    """checks.health_timestamps_monotonic_within_session"""
    _check("health_timestamps_monotonic_within_session", health)
