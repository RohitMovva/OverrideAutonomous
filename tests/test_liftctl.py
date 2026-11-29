"""LIFTCTL / CLAWCTL (robot4) end to end: the C++ format strings, the parser that reads
them (log_analysis/liftctl.py) and the sweep split tools/lift_banding uses. Run:

    tests/.venv/bin/python -m pytest tests/test_liftctl.py -q
"""

import math
import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))

from log_analysis import liftctl  # noqa: E402

REPO = Path(__file__).resolve().parents[1]


def _format(text: str, head: str) -> str:
    """The C format string (adjacent literals joined) that starts with ``head``."""
    for m in re.finditer(r'"' + re.escape(head) + r'(?:[^"\\]|\\.)*"\s*(?:"(?:[^"\\]|\\.)*"\s*)*', text):
        fmt = "".join(re.findall(r'"((?:[^"\\]|\\.)*)"', m.group(0)))
        if "%" in fmt:
            return fmt
    raise AssertionError(f"no format string starting {head!r}")


def _render(fmt: str, values: list) -> str:
    """printf-render a format with %s / %d / %.Nf conversions."""
    it = iter(values)

    def one(m):
        v = next(it)
        conv = m.group(0)
        if conv.endswith("s"):
            return str(v)
        if conv.endswith("d"):
            return str(int(v))
        return conv % v
    return re.sub(r"%(?:\.\d+)?[sdf]", one, fmt)


def _docstring_formats() -> str:
    """liftctl.py's module docstring, with the quoted literals joined the C way."""
    text = (REPO / "tests" / "log_analysis" / "liftctl.py").read_text(encoding="utf-8")
    return text.replace('"""', "")  # the docstring's own quotes would start a false literal


@pytest.mark.parametrize("path, head", [("src/hardware/lift.cpp", "LIFTCTL "),
                                        ("src/hardware/claw.cpp", "CLAWCTL "),
                                        ("src/hardware/differential.cpp", "DIFFCTL ")])
def test_parser_docstring_matches_the_firmware(path, head):
    cpp = _format((REPO / path).read_text(encoding="utf-8"), head)
    assert _format(_docstring_formats(), head) == cpp, f"{path} changed: update log_analysis/liftctl.py"


def _write(tmp_path, lines):
    log = tmp_path / "boot.txt"
    log.write_text("\n".join(f"[00:00:{i // 100:02d}.{(i % 100) * 10:03d}] [LOG] {msg}"
                             for i, msg in enumerate(lines)) + "\n")
    return log


def test_rendered_firmware_lines_parse(tmp_path):
    lift_fmt = _format((REPO / "src/hardware/lift.cpp").read_text(encoding="utf-8"), "LIFTCTL ")
    claw_fmt = _format((REPO / "src/hardware/claw.cpp").read_text(encoding="utf-8"), "CLAWCTL ")
    diff_fmt = _format((REPO / "src/hardware/differential.cpp").read_text(encoding="utf-8"), "DIFFCTL ")
    lines = [
        "ROBOT id=robot4",
        _render(lift_fmt, ["SWEEP", 42.5, 0.0, 24.1, 0, -3120, 640, 31, -3120, 16.0, 0.412, 170.0]),
        _render(claw_fmt, ["IDLE", 1, 45, 9999, 8000, 0, 42.5]),
        _render(diff_fmt, ["INTAKE", 12000, -12000, 11800, -11750, 95.0, -94.5, 900, 880, 0.2, 0.19, 360.0, -360.0]),
    ]
    log = liftctl.parse_lift_log(_write(tmp_path, lines))
    assert log.robot == "robot4"
    s = log.lift[0]
    assert (s.state, s.pos, s.vel, s.mv, s.cur_ma) == ("SWEEP", 42.5, 24.1, -3120, 640)
    assert (s.meas_mv, s.rpm, s.torque_nm, s.motor_deg) == (-3120, 16.0, 0.412, 170.0)
    c = log.claw[0]
    assert c.closed and c.clamp_mm == 45 and c.tower_mm == 9999 and not c.armed
    d = log.diff[0]
    assert d.owner == "INTAKE" and d.cmd == (12000, -12000) and d.rpm == (95.0, -94.5) and d.deg == (360.0, -360.0)


def test_lines_from_before_the_motor_fields_still_parse(tmp_path):
    old = "LIFTCTL state=HOLD pos=10.0 tgt=10.0 vel=0.0 want=300 mv=300 curMA=120 tempC=30"
    s = liftctl.parse_lift_log(_write(tmp_path, [old])).lift[0]
    assert s.state == "HOLD" and s.mv == 300 and math.isnan(s.rpm)


def test_sweeps_split_on_state_and_gaps(tmp_path):
    def lift(state, pos):
        return f"LIFTCTL state={state} pos={pos} tgt=0.0 vel=0.0 want=0 mv=0 curMA=0 tempC=30"
    lines = ([lift("HOLD", 0)] + [lift("SWEEP", p) for p in range(5)] + [lift("HOLD", 4)]
             + [lift("SWEEP", p) for p in range(3)])
    found = liftctl.sweeps(liftctl.parse_lift_log(_write(tmp_path, lines)).lift)
    assert [len(s) for s in found] == [5, 3]
