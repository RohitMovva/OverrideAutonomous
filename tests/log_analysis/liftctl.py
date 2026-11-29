"""LIFTCTL, CLAWCTL and DIFFCTL lines (robot4, the 2026-11-28 rebuild) as time series.

Firmware format strings, copied from the C++ (tests/test_liftctl.py renders them from the
source files and checks the patterns here accept them):

  src/hardware/lift.cpp  Lift::log_state():
      "LIFTCTL state=%s pos=%.1f tgt=%.1f vel=%.1f want=%d mv=%d curMA=%d tempC=%.0f "
      "measMv=%d rpm=%.1f torqNm=%.3f motDeg=%.1f"
      (measMv..motDeg added for tools/lift_banding/from_logs.py; older robot4 lines lack them)
  src/hardware/claw.cpp  Claw::log_state():
      "CLAWCTL state=%s closed=%d clamp=%d tower=%d roller=%d armed=%d lift=%.1f"
  src/hardware/differential.cpp  Differential::log_state():
      "DIFFCTL owner=%s cmd1=%d cmd2=%d mv1=%d mv2=%d rpm1=%.1f rpm2=%.1f "
      "ma1=%d ma2=%d t1=%.3f t2=%.3f deg1=%.1f deg2=%.1f"

From the differential (2026-11-29) on, LIFTCTL's motor fields are the lift side of the
two differential motors: mean voltage / speed / position, summed current and torque.

The old robot's lift stream (LIFTDBG) is lift_parser.py's.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path

from .parser import FLOAT, LINE_RE, parse_float
from .robot_config import ROBOT_LINE_RE

_KV = re.compile(rf"(\w+)=({FLOAT}|[A-Z_]+)")


@dataclass
class LiftSample:
    t: float
    state: str
    pos: float          # rotation sensor, deg above the bottom
    tgt: float
    vel: float          # deg/s
    want_mv: float
    mv: float
    cur_ma: float
    temp_c: float
    meas_mv: float = math.nan   # motor's applied voltage
    rpm: float = math.nan       # cartridge output speed (crank = rpm / ratio)
    torque_nm: float = math.nan # motor's own torque estimate (cartridge output)
    motor_deg: float = math.nan # cartridge output position (crank = motor_deg / ratio)


@dataclass
class ClawSample:
    t: float
    state: str
    closed: bool
    clamp_mm: float
    tower_mm: float
    roller_mv: float
    armed: bool
    lift: float


@dataclass
class DiffSample:
    t: float
    owner: str          # NONE / LIFT / INTAKE / TURN
    cmd: tuple          # (M1, M2) commanded mV
    mv: tuple           # applied mV
    rpm: tuple
    ma: tuple
    torque_nm: tuple
    deg: tuple


@dataclass
class LiftLog:
    robot: str
    lift: list
    claw: list
    diff: list = None


def _fields(msg: str) -> dict:
    return dict(_KV.findall(msg))


def _num(d: dict, key: str) -> float:
    return parse_float(d[key]) if key in d else math.nan


def parse_lift_log(path: str | Path) -> LiftLog:
    """Every LIFTCTL / CLAWCTL line in one log, with the log's robot id."""
    robot = "planes"
    lift, claw, diff = [], [], []
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            m = LINE_RE.match(raw.strip())
            if not m:
                continue
            h, mnt, s, ms, _level, msg = m.groups()
            t = int(h) * 3600 + int(mnt) * 60 + int(s) + int(ms) / 1000.0
            if msg.startswith("LIFTCTL "):
                d = _fields(msg)
                lift.append(LiftSample(
                    t=t, state=d.get("state", "?"), pos=_num(d, "pos"), tgt=_num(d, "tgt"),
                    vel=_num(d, "vel"), want_mv=_num(d, "want"), mv=_num(d, "mv"),
                    cur_ma=_num(d, "curMA"), temp_c=_num(d, "tempC"), meas_mv=_num(d, "measMv"),
                    rpm=_num(d, "rpm"), torque_nm=_num(d, "torqNm"), motor_deg=_num(d, "motDeg")))
            elif msg.startswith("CLAWCTL "):
                d = _fields(msg)
                claw.append(ClawSample(
                    t=t, state=d.get("state", "?"), closed=_num(d, "closed") == 1,
                    clamp_mm=_num(d, "clamp"), tower_mm=_num(d, "tower"), roller_mv=_num(d, "roller"),
                    armed=_num(d, "armed") == 1, lift=_num(d, "lift")))
            elif msg.startswith("DIFFCTL "):
                d = _fields(msg)
                pair = lambda k: (_num(d, k + "1"), _num(d, k + "2"))  # noqa: E731
                diff.append(DiffSample(t=t, owner=d.get("owner", "?"), cmd=pair("cmd"), mv=pair("mv"),
                                       rpm=pair("rpm"), ma=pair("ma"), torque_nm=pair("t"), deg=pair("deg")))
            elif msg.startswith("ROBOT "):
                rm = ROBOT_LINE_RE.match(msg)
                if rm:
                    robot = rm.group(1)
    return LiftLog(robot, lift, claw, diff)


def sweeps(samples: list, gap_s: float = 0.5) -> list[list]:
    """Consecutive runs of SWEEP samples (one per Lift::sweep), split at gaps."""
    out, cur = [], []
    for s in samples:
        if s.state == "SWEEP" and (not cur or s.t - cur[-1].t <= gap_s):
            cur.append(s)
        else:
            if cur:
                out.append(cur)
            cur = [s] if s.state == "SWEEP" else []
    if cur:
        out.append(cur)
    return out
