"""Health checks for the roller mech debug stream (ROLLERDBG).

The roller mech is geared onto the intake, so a roller cycle and the intake turn the
same PTO motors, gears and roller. Given the same 12 V command they must reach the same
speed. The drivers saw the roller turn slower in a roller cycle than while intaking.
That was traced to the idle intake braking the motors every tick, just before
RollerMech drove them (fixed 2026-09-26 in Intake::update). These invariants are the
check that the fix worked.

Two layers, as in test_lift.py:
  * Parser and metric tests on synthetic lines (always run).
  * Invariants over real logs in tests/logs/ that carry ROLLERDBG ticks. Logs without
    them are skipped.

A failure on a real log is a finding about the robot, not a broken test. Do not loosen a
threshold to make a log pass.

Run:  pytest tests/test_roller.py -v
"""

from __future__ import annotations

from pathlib import Path

import pytest

from log_analysis import checks
from log_analysis.checks import FULL_MV, MIN_APPLIED_FRACTION, MIN_ROLLER_VS_INTAKE
from log_analysis.roller_parser import (
    lockout_spans,
    parse_roller_log,
    roller_sessions_with_data,
    runs,
    steady_speeds,
    steady_ticks,
)

LOG_DIR = Path(__file__).parent / "logs"

# Thresholds (FULL_MV, MIN_APPLIED_FRACTION, ...), messages and logic of the real-log
# invariants live in log_analysis/checks.py, shared with the log viewer's Findings panel.


def _line(t_ms: int, src: str, state: str, cmd: int, rpm: float, mv: int, ma: int,
          pos: float | None = None, dps: float | None = None) -> str:
    """One ROLLERDBG line; pass pos/dps for the pre-2026-10-19 format with AXLE."""
    s, ms = divmod(t_ms, 1000)
    line = (f"[00:00:{s:02d}.{ms:03d}] [LOG] ROLLERDBG src={src} state={state} cmd={cmd} "
            f"| PTO rpm={rpm:.0f},{rpm:.0f},{-rpm:.0f} mv={mv},{mv},{mv} ma={ma},{ma},{ma}")
    if pos is not None:
        line += f" | AXLE pos={pos:.1f} dps={dps:.0f}"
    return line


def _synthetic_log() -> str:
    lines = ["[00:00:00.000] [INFO] Logger initialized successfully"]
    # Intake: 1 s at full voltage, 180 rpm after a 100 ms spin-up
    for i in range(100):
        t = 1000 + i * 10
        rpm = 180.0 if i >= 10 else 18.0 * i
        lines.append(_line(t, "INTAKE", "IDLE", 12000, rpm, 11800, 900, i * 4.0, 400))
    # Gap, then a roller cycle: 0.5 s SEEKING at 120 rpm, measured volts sagging. Current
    # format (no rotation sensor, so no AXLE)
    for i in range(50):
        t = 3000 + i * 10
        lines.append(_line(t, "ROLLER", "SEEKING", 12000, 120.0, 7000, 2100))
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------------ parser

def test_parser_roundtrip(tmp_path):
    p = tmp_path / "synthetic.txt"
    p.write_text(_synthetic_log())
    sessions = parse_roller_log(p)
    assert len(sessions) == 1
    ticks = sessions[0].ticks
    assert len(ticks) == 150

    tk = ticks[20]
    assert tk.src == "INTAKE" and tk.state == "IDLE" and tk.cmd == 12000
    assert tk.rpm == (180.0, 180.0, -180.0)
    assert tk.mv == (11800, 11800, 11800) and tk.ma == (900, 900, 900)
    assert tk.axle_pos == 80.0 and tk.axle_dps == 400.0
    assert tk.motor_rpm == 180.0  # |rpm| averaged, so a reversed motor does not cancel

    assert ticks[-1].src == "ROLLER" and ticks[-1].state == "SEEKING"
    assert ticks[-1].axle_pos is None and ticks[-1].axle_dps is None


def test_runs_and_steady_window(tmp_path):
    p = tmp_path / "synthetic.txt"
    p.write_text(_synthetic_log())
    ticks = parse_roller_log(p)[0].ticks
    rs = runs(ticks)
    assert [r[0].src for r in rs] == ["INTAKE", "ROLLER"]
    # First 200 ms of each run are spin-up and do not count
    assert len(steady_ticks(ticks, "INTAKE")) == 80
    assert len(steady_ticks(ticks, "ROLLER")) == 30

    sp = steady_speeds(ticks)
    assert sp["INTAKE"].motor_rpm == 180.0 and sp["ROLLER"].motor_rpm == 120.0
    assert sp["ROLLER"].motor_mv == 7000.0 and sp["ROLLER"].axle_dps is None
    assert sp["INTAKE"].axle_dps == 400.0


def _opt_line(t_ms: int, a_lock: int, b_lock: int, a_prox: int = 40, b_prox: int = 12) -> str:
    s, ms = divmod(t_ms, 1000)
    return (f"[00:00:{s:02d}.{ms:03d}] [LOG] ROLLEROPT state=IDLE "
            f"| A prox={a_prox} hue=8 col=RED lock={a_lock} "
            f"| B prox={b_prox} hue=62 col=YELLOW lock={b_lock}")


def test_rolleropt_parse_and_lockout_spans(tmp_path):
    lines = ["[00:00:00.000] [INFO] Logger initialized successfully"]
    # A locked 1.0-3.0 s (cleared at 3.0), B locked from 2.5 s to the end of the log
    for i in range(40):
        t = i * 100
        lines.append(_opt_line(t, int(1000 <= t < 3000), int(t >= 2500)))
    p = tmp_path / "opt.txt"
    p.write_text("\n".join(lines) + "\n")
    s = parse_roller_log(p)[0]
    assert len(s.optical) == 40 and not s.ticks
    a = s.optical[0].sensors["A"]
    assert a.prox == 40 and a.hue == 8.0 and a.color == "RED" and not a.locked
    assert s.optical[0].sensors["B"].color == "YELLOW"
    assert lockout_spans(s.optical, "A") == [(1.0, pytest.approx(2.0))]
    assert lockout_spans(s.optical, "B") == [(2.5, pytest.approx(1.4))]


# --------------------------------------------------- invariants over real logs

def _roller_logs():
    if not LOG_DIR.exists():
        return []
    out = []
    for path in sorted(LOG_DIR.glob("*.txt")) + sorted(LOG_DIR.glob("*.log")):
        try:
            if roller_sessions_with_data(parse_roller_log(path)):
                out.append(path.name)
        except OSError:
            continue
    return out


_ROLLER_LOGS = _roller_logs()


@pytest.fixture(params=_ROLLER_LOGS or [pytest.param("<none>", marks=pytest.mark.skip(
    reason="no log in tests/logs/ contains ROLLERDBG samples yet"))],
                ids=lambda n: n)
def roller_sessions(request):
    return request.param, roller_sessions_with_data(parse_roller_log(LOG_DIR / request.param))


def _assert(result: checks.CheckResult) -> None:
    """pytest's outcome for a shared check (log_analysis/checks.py)."""
    if result.status == "skip":
        pytest.skip(result.message)
    assert result.passed, result.message


def test_roller_command_reaches_motors(roller_sessions):
    """checks.roller_command_reaches_motors"""
    name, sessions = roller_sessions
    _assert(checks.run_check("roller_command_reaches_motors", name, sessions))


def test_roller_as_fast_as_intake(roller_sessions):
    """checks.roller_as_fast_as_intake"""
    name, sessions = roller_sessions
    _assert(checks.run_check("roller_as_fast_as_intake", name, sessions))


def test_synthetic_slow_roller_is_caught(tmp_path):
    """The synthetic log's roller runs at 120/180 rpm on 7 V; both invariants must flag it."""
    p = tmp_path / "synthetic.txt"
    p.write_text(_synthetic_log())
    sp = steady_speeds(parse_roller_log(p)[0].ticks)
    assert sp["ROLLER"].motor_mv < MIN_APPLIED_FRACTION * FULL_MV
    assert sp["ROLLER"].motor_rpm / sp["INTAKE"].motor_rpm < MIN_ROLLER_VS_INTAKE


def _optical_logs():
    if not LOG_DIR.exists():
        return []
    out = []
    for path in sorted(LOG_DIR.glob("*.txt")) + sorted(LOG_DIR.glob("*.log")):
        try:
            if any(s.optical for s in parse_roller_log(path)):
                out.append(path.name)
        except OSError:
            continue
    return out


_OPTICAL_LOGS = _optical_logs()


@pytest.mark.parametrize("name", _OPTICAL_LOGS or [pytest.param("<none>", marks=pytest.mark.skip(
    reason="no log in tests/logs/ contains ROLLEROPT samples yet"))])
def test_roller_lockout_expires(name):
    """checks.roller_lockout_expires"""
    _assert(checks.run_check("roller_lockout_expires", name, parse_roller_log(LOG_DIR / name)))
