"""Checks for the chainbar debug stream (CHAINDBG).

Two layers, as in test_roller.py:
  * Parser and metric tests on synthetic lines (always run).
  * Invariants over real logs in tests/logs/ that carry CHAINDBG ticks. Logs without
    them are skipped.

A failure on a real log is a finding about the robot, not a broken test. Do not loosen a
threshold to make a log pass.

Run:  pytest tests/test_chainbar.py -v
"""

from __future__ import annotations

from pathlib import Path

import pytest

from log_analysis import checks
from log_analysis.chainbar_parser import (
    chainbar_sessions_with_data,
    moves,
    parse_chainbar_log,
)

LOG_DIR = Path(__file__).parent / "logs"
# Numeric constants from the old robot's chainbar.hpp (frozen in
# log_analysis/legacy/; the chainbar left the robot in the 2026-11-28 rebuild). The real-log invariants (their thresholds, messages and logic) live in
# log_analysis/checks.py, shared with the log viewer's Findings panel.
_C = checks.chainbar_constants()


def _line(t_ms: int, pose: str, state: str, claw: str, tgt: float, act: float,
          dps: float = 0.0, mv: int = 0) -> str:
    s, ms = divmod(t_ms, 1000)
    return (f"[00:00:{s:02d}.{ms:03d}] [LOG] CHAINDBG pose={pose} state={state} claw={claw} "
            f"| BAR tgt={tgt:.1f} act={act:.1f} err={tgt - act:.1f} dps={dps:.1f} mv={mv}")


def _synthetic_log() -> str:
    lines = ["[00:00:00.000] [INFO] Logger initialized successfully"]
    # Pickup at STACK: claw opens and the bar swings 0 -> 60 deg over 300 ms
    for i in range(30):
        lines.append(_line(1000 + i * 10, "STACK", "MOVING", "OPEN", 60.0, 2.0 * i, 200.0, 8000))
    lines.append(_line(1300, "STACK", "HOLDING", "OPEN", 60.0, 59.0))
    # Prime ALLIANCE_PIN: 250 ms clamp, then 60 -> 120 deg
    for i in range(25):
        lines.append(_line(2000 + i * 10, "ALLIANCE_PIN", "CLAMPING", "CLOSED", 60.0, 59.0))
    for i in range(30):
        lines.append(_line(2250 + i * 10, "ALLIANCE_PIN", "MOVING", "CLOSED", 120.0,
                           60.0 + 2.0 * i, 200.0, 9000))
    lines.append(_line(2550, "ALLIANCE_PIN", "HOLDING", "CLOSED", 120.0, 121.0))
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------------ parser

def test_constants_parsed():
    for name in ("CLAW_CLOSE_MS", "MOVE_TIMEOUT_MS", "ANGLE_TOLERANCE_DEG", "MAX_MV"):
        assert name in _C, f"{name} not found in chainbar.hpp"


def test_parser_roundtrip(tmp_path):
    p = tmp_path / "synthetic.txt"
    p.write_text(_synthetic_log())
    sessions = parse_chainbar_log(p)
    assert len(sessions) == 1
    ticks = sessions[0].ticks
    assert len(ticks) == 31 + 56
    assert ticks[0].pose == "STACK" and ticks[0].claw == "OPEN"
    assert ticks[-1].state == "HOLDING" and ticks[-1].err == pytest.approx(-1.0)


def test_moves_split(tmp_path):
    p = tmp_path / "synthetic.txt"
    p.write_text(_synthetic_log())
    ms = moves(parse_chainbar_log(p)[0].ticks)
    assert [m.pose for m in ms] == ["STACK", "ALLIANCE_PIN"]
    assert ms[0].clamp_s == 0.0
    assert ms[1].clamp_s == pytest.approx(0.25)
    assert ms[1].duration_s == pytest.approx(0.30)
    assert all(m.settle is not None for m in ms)


def test_interrupted_move_splits_on_pose_change(tmp_path):
    lines = ["[00:00:00.000] [INFO] Logger initialized successfully",
             _line(1000, "STACK", "MOVING", "OPEN", 60.0, 0.0),
             _line(1010, "DORMANT", "MOVING", "OPEN", 10.0, 1.0),
             _line(1020, "DORMANT", "HOLDING", "OPEN", 10.0, 10.0)]
    p = tmp_path / "interrupted.txt"
    p.write_text("\n".join(lines) + "\n")
    ms = moves(parse_chainbar_log(p)[0].ticks)
    assert [m.pose for m in ms] == ["STACK", "DORMANT"]
    assert ms[0].settle is None and ms[1].settle is not None


# ------------------------------------------------------------- real logs

def _log_moves():
    out = []
    for path in sorted(LOG_DIR.glob("*.txt")):
        for s in chainbar_sessions_with_data(parse_chainbar_log(path)):
            for i, m in enumerate(moves(s.ticks)):
                out.append(pytest.param(m, id=f"{path.stem}-boot{s.index}-{i}-{m.pose}"))
    return out


_MOVES = _log_moves()
_skip_no_logs = pytest.mark.skipif(not _MOVES, reason="no CHAINDBG ticks in tests/logs/")


def _assert(result: checks.CheckResult) -> None:
    """pytest's outcome for a shared check (log_analysis/checks.py)."""
    if result.status == "skip":
        pytest.skip(result.message)
    assert result.passed, result.message


@_skip_no_logs
@pytest.mark.parametrize("move", _MOVES or [None])
def test_claw_matches_pose(move):
    """checks.claw_matches_pose"""
    _assert(checks.run_check("claw_matches_pose", move))


@_skip_no_logs
@pytest.mark.parametrize("move", _MOVES or [None])
def test_prime_grips_before_moving(move):
    """checks.prime_grips_before_moving"""
    _assert(checks.run_check("prime_grips_before_moving", move))


@_skip_no_logs
@pytest.mark.parametrize("move", _MOVES or [None])
def test_move_settles_on_target(move):
    """checks.move_settles_on_target"""
    _assert(checks.run_check("move_settles_on_target", move))


@_skip_no_logs
@pytest.mark.parametrize("move", _MOVES or [None])
def test_voltage_within_cap(move):
    """checks.voltage_within_cap"""
    _assert(checks.run_check("voltage_within_cap", move))
