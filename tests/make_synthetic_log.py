"""Make a synthetic log in the firmware-from-2026-11-11 format from a real older log.

No real log carries the lines added on 2026-11-11 yet (BUILD, COMPSTATE, DRIVECTL and
TRACKWHEEL's imu= field), so the parser, the checks and the log viewer are tested on a
real log with those lines inserted, using values consistent with the log's own data:

- ``BUILD`` once early in initialize() and again beside each run's ``Build config:``
  line, which also gains ``imuScale=``.
- ``COMPSTATE`` lines: competition_initialize after boot, autonomous before each run,
  and (``end``) how the last run ended: ``completed`` keeps the run and adds a disable
  after it; ``disabled`` cuts the last run at ``cut_fraction`` of its ticks and adds
  ``COMPSTATE disabled`` there, as PROS deleting the autonomous task would leave it;
  ``log_end`` cuts the file there with no state line (power loss).
- ``DRIVECTL`` before every ``Voltages:`` line: idx/row/hold from the run's own samples,
  action rows and wait_lift holds; ff/fb/i/aff from the drivetrain model on the logged
  setpoints, with the feedback absorbing whatever makes the demand desaturate to the
  logged Voltages exactly (so the self-consistency checks pass on it).
- ``imu=`` on every TRACKWHEEL line: the raw rotation that the next Pose heading implies
  (deg, CW+, before IMU_HEADING_SCALE).

The format strings below are the firmware's, character for character;
tests/test_drivectl.py checks them against the C++ source.

    python tests/make_synthetic_log.py suite_cruise_8ft-1.txt /tmp/synth.txt --end disabled
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

from log_analysis.metrics import desaturate  # noqa: E402
from log_analysis.robot_config import _C  # noqa: E402

LOG_DIR = Path(__file__).parent / "logs"

# --- the firmware's format strings (see tests/test_drivectl.py) --------------------------
#: include/utilities/build_stamp.hpp, logBuildStamp()
BUILD_FMT = "BUILD epoch=%d stamp=%s"
#: src/main.cpp, logCompState()
COMPSTATE_FMT = "COMPSTATE %s status=%u connected=%d auton=%d disabled=%d field=%d"
#: src/hardware/robot.cpp, Robot::processTrajectory()
DRIVECTL_FMT = ("DRIVECTL idx=%u row=%u hold=%d ffL=%.2f ffR=%.2f fbL=%.2f fbR=%.2f iL=%.2f iR=%.2f "
                "aff=%.2f demL=%.2f demR=%.2f ovr=%d")
#: src/navigation/odometry.cpp, Odometry::update() (the field appended 2026-11-11)
TRACKWHEEL_IMU_SUFFIX = " imu=%f"

#: A fixed fake build: Nov 11 2026 14:03:22 local, as _PROS_COMPILE_TIMESTAMP_INT encodes it
#: (unix seconds of the local wall-clock time read as UTC).
DEFAULT_EPOCH = 1794405802
DEFAULT_STAMP = "Nov 11 2026 14:03:22"

# competition status bits (include/pros/misc.h)
_DISABLED, _AUTONOMOUS, _CONNECTED, _SYSTEM = 1, 2, 4, 8

_LINE = re.compile(r"^(\[\d{2}:\d{2}:\d{2}\.\d{3}\] )\[(\w+)\] (.*)$")
_FLOAT = r"[-+]?(?:nan|inf|[\d.]+(?:e[-+]?\d+)?)"
_POSE = re.compile(rf"^Pose: ({_FLOAT}) ({_FLOAT}) ({_FLOAT})$")
_WV = re.compile(rf"^(Left|Right) wheel velocities: ({_FLOAT}) ({_FLOAT})$")
_VOLTS = re.compile(r"^Voltages: (-?\d+) (-?\d+)$")


def compstate_line(mode: str, connected: bool = True, auton: bool = True,
                   disabled: bool = False, field: bool = False) -> str:
    status = ((_CONNECTED if connected else 0) | (_AUTONOMOUS if auton else 0)
              | (_DISABLED if disabled else 0) | (_SYSTEM if field else 0))
    return COMPSTATE_FMT % (mode, status, int(connected), int(auton), int(disabled), int(field))


def _ts(t: float) -> str:
    ms = int(round(t * 1000))
    return f"[{ms // 3600000 % 24:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d}.{ms % 1000:03d}] "


def _t(prefix: str) -> float:
    h, m, rest = prefix.strip("[] ").split(":")
    return int(h) * 3600 + int(m) * 60 + float(rest)


def _demand_for(volts: tuple[int, int], model: tuple[float, float]) -> tuple[float, float]:
    """A demand (2 decimals) that desaturates to exactly the logged voltages; the model's
    own demand when it already does, else the nearest of a few candidates."""
    def r2(x: float) -> float:
        return round(x, 2)

    vl, vr = volts
    sgn = lambda v: 1.0 if v > 0 else -1.0 if v < 0 else 0.0  # noqa: E731
    cands = [tuple(map(r2, model)),
             (r2(vl + 0.5 * sgn(vl) if vl else 0.25), r2(vr + 0.5 * sgn(vr) if vr else 0.25)),
             (r2(vl * 1.15 + sgn(vl)), r2(vr * 1.15 + sgn(vr))),
             (r2(vl + 12 * sgn(vl)), r2(vr + 12 * sgn(vr)))]
    common, diff = 0.5 * (vl + vr), 0.5 * (vr - vl)
    for extra in (1.0, 5.0, 20.0):
        c = common + extra * sgn(common)
        cands.append((r2(c - diff), r2(c + diff)))
    for c in cands:
        if desaturate(*c) == (vl, vr):
            return c
    raise ValueError(f"no demand reproduces Voltages {volts}")


def synthesize(src: str | Path, dst: str | Path, *, end: str = "completed",
               cut_fraction: float = 0.6, epoch: int = DEFAULT_EPOCH,
               stamp: str = DEFAULT_STAMP, field: bool = False,
               imu_nan_every: int = 0) -> dict:
    """Write ``dst``: ``src`` (a path, or a name in tests/logs) with the 2026-11-11 lines.

    Returns {"runs", "ticks", "cut_t", "end"}: the run count, DRIVECTL lines written, and
    where the last run was cut (None for end="completed"). imu_nan_every > 0 logs every
    n-th TRACKWHEEL imu as nan (a failed read)."""
    if end not in ("completed", "disabled", "log_end"):
        raise ValueError(end)
    src = Path(src)
    if not src.exists():
        src = LOG_DIR / src
    raw = src.read_text(encoding="utf-8", errors="replace").splitlines()
    parsed = []
    for line in raw:
        m = _LINE.match(line.strip())
        parsed.append((m.group(1), m.group(2), m.group(3)) if m else None)

    scale = _C.get("IMU_HEADING_SCALE", 1.0)
    # Feedforward from kS/kV on the logged setpoints (the accel term is left to the
    # feedback, which absorbs whatever reproduces the logged Voltages)
    ks, kv = _C["KS"], _C["KV"]
    kp, ki = _C["KP"], _C["KI"]
    ks_ang, kv_ang = _C.get("KS_ANGULAR", 0.0), _C.get("KV_ANGULAR", 0.0)
    deadband = _C.get("ANGULAR_FF_DEADBAND", 0.05)
    track = _C["WHEEL_BASE_WIDTH"]

    # Runs: index of each "Initial pose:" line, and the end of each (the next run start,
    # the "completed" line, or the end of the file).
    starts = [i for i, p in enumerate(parsed) if p and p[2].startswith("Initial pose:")]
    if not starts:
        raise ValueError(f"{src.name}: no runs")
    # Pose line index -> heading, for the TRACKWHEEL imu= values (the next Pose's heading)
    pose_idx = [i for i, p in enumerate(parsed) if p and _POSE.match(p[2])]

    cut_at = None          # line index where the file is cut / the disable goes
    last = starts[-1]
    if end != "completed":
        run_poses = [i for i in pose_idx if i > last]
        if len(run_poses) < 10:
            raise ValueError("last run too short to cut")
        cut_at = run_poses[int(len(run_poses) * cut_fraction)]

    out: list[str] = []
    stamp_line = BUILD_FMT % (epoch, stamp)
    did_boot_stamp = False
    did_comp_init = False
    run_no = -1
    in_run = False
    hold = False
    idx = -1
    row = 0
    integ = [0.0, 0.0]
    wv: dict[str, tuple[float, float]] = {}
    n_ticks = 0
    # unwrapped heading at each Pose line, and the raw IMU it implies
    theta_unwrapped: dict[int, float] = {}
    prev = None
    acc = 0.0
    for i in pose_idx:
        th = float(_POSE.match(parsed[i][2]).group(3))
        if prev is None:
            acc = th
        else:
            d = th - prev
            d = (d + math.pi) % (2 * math.pi) - math.pi
            acc += d
        prev = th
        theta_unwrapped[i] = acc
    imu0 = 37.25          # arbitrary raw rotation at the first pose (deg)
    th_ref = theta_unwrapped[pose_idx[0]] if pose_idx else 0.0
    next_pose = {}
    j = 0
    for i in range(len(parsed)):
        while j < len(pose_idx) and pose_idx[j] < i:
            j += 1
        next_pose[i] = pose_idx[j] if j < len(pose_idx) else (pose_idx[-1] if pose_idx else None)
    tw_count = 0
    cut_t = None

    for i, (line, p) in enumerate(zip(raw, parsed)):
        if p is None:
            out.append(line)
            continue
        prefix, level, msg = p
        if cut_at is not None and i == cut_at:
            cut_t = _t(prefix)
            if end == "disabled":
                t_dis = cut_t + 0.004
                out.append(f"{_ts(t_dis)}[LOG] " + compstate_line(
                    "disabled", auton=True, disabled=True, field=field))
            break
        if not did_boot_stamp and (msg.startswith("=== INITIALIZE START") or msg == "Robot initialized"):
            if msg == "Robot initialized":
                out.append(f"{prefix}[LOG] {stamp_line}")
                out.append(line)
            else:
                out.append(line)
                out.append(f"{prefix}[LOG] {stamp_line}")
            did_boot_stamp = True
            if msg == "Robot initialized" and not did_comp_init:
                out.append(f"{prefix}[LOG] " + compstate_line(
                    "competition_initialize", auton=False, disabled=True, field=field))
                did_comp_init = True
            continue
        if msg == "Robot initialized" and not did_comp_init:
            out.append(line)
            out.append(f"{prefix}[LOG] " + compstate_line(
                "competition_initialize", auton=False, disabled=True, field=field))
            did_comp_init = True
            continue
        if msg.startswith("Program type:") or (msg == "Starting trajectory following"
                                               and not (out and "COMPSTATE autonomous" in out[-1])):
            if not any("COMPSTATE autonomous" in o for o in out[-4:]):
                out.append(f"{prefix}[LOG] " + compstate_line("autonomous", field=field))
            out.append(line)
            continue
        if msg.startswith("Build config:"):
            if "imuScale=" not in msg:
                line = f"{line} imuScale={scale:.6f}"
            out.append(line)
            out.append(f"{prefix}[LOG] {stamp_line}")
            continue
        if msg.startswith("Initial pose:"):
            run_no += 1
            in_run = True
            hold = False
            idx = -1
            row = 0
            integ = [0.0, 0.0]
            out.append(line)
            continue
        if msg.startswith("TRACKWHEEL ") and "imu=" not in msg:
            tw_count += 1
            k = next_pose.get(i)
            if k is None:
                imu = float("nan")
            else:
                imu = imu0 - math.degrees(theta_unwrapped[k] - th_ref) / scale
            if imu_nan_every and tw_count % imu_nan_every == 0:
                imu = float("nan")
            out.append(line + TRACKWHEEL_IMU_SUFFIX % imu)
            continue
        if in_run:
            if msg.startswith("Executing action with"):
                row += 1
            elif msg.startswith("wait_lift: holding"):
                hold = True
            elif msg.startswith("wait_lift done after") or msg.startswith("wait_lift TIMED OUT"):
                hold = False
            elif msg == "Trajectory following completed":
                in_run = False
            elif _POSE.match(msg):
                if not hold or idx < 0:
                    idx += 1
                    row += 1
                wv = {}
            elif _WV.match(msg):
                m = _WV.match(msg)
                wv[m.group(1)] = (float(m.group(2)), float(m.group(3)))
            elif _VOLTS.match(msg) and idx >= 0:
                volts = tuple(int(x) for x in _VOLTS.match(msg).groups())
                (spl, acl), (spr, acr) = wv.get("Left", (0.0, 0.0)), wv.get("Right", (0.0, 0.0))
                on_hold = hold and idx >= 0
                ff = []
                for sp in (spl, spr):
                    f = math.copysign(ks, sp) + kv * sp if sp else 0.0
                    ff.append(round(f, 2))
                w = (spr - spl) / track
                aff = 0.0 if abs(w) < deadband else math.copysign(ks_ang, w) + kv_ang * w
                aff = round(aff, 2)
                for s, (sp, ac) in enumerate(((spl, acl), (spr, acr))):
                    integ[s] = max(-5.0, min(5.0, integ[s] + (sp - ac) * 0.01))
                ii = [round(ki * integ[0], 2), round(ki * integ[1], 2)]
                model = (ff[0] + kp * (spl - acl) + ii[0] - aff,
                         ff[1] + kp * (spr - acr) + ii[1] + aff)
                dem = _demand_for(volts, model)
                fb = [round(dem[0] - ff[0] + aff, 2), round(dem[1] - ff[1] - aff, 2)]
                out.append(f"{prefix}[LOG] " + DRIVECTL_FMT % (
                    idx, row, 1 if on_hold else 0, ff[0], ff[1], fb[0], fb[1], ii[0], ii[1],
                    aff, dem[0], dem[1], 0))
                n_ticks += 1
        out.append(line)

    if end == "completed":
        # The robot was disabled a moment after the route finished
        t_last = _t(parsed[max(i for i, p in enumerate(parsed) if p)][0]) + 0.5
        out.append(f"{_ts(t_last)}[LOG] " + compstate_line(
            "disabled", auton=True, disabled=True, field=field))
    Path(dst).write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")
    return {"runs": run_no + 1, "ticks": n_ticks, "cut_t": cut_t, "end": end}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("src", help="real log (path or name in tests/logs)")
    ap.add_argument("dst", help="where to write the synthetic log")
    ap.add_argument("--end", choices=("completed", "disabled", "log_end"), default="completed")
    ap.add_argument("--cut", type=float, default=0.6, help="fraction of the last run kept")
    ap.add_argument("--field", action="store_true", help="field control instead of a switch")
    a = ap.parse_args(argv)
    info = synthesize(a.src, a.dst, end=a.end, cut_fraction=a.cut, field=a.field)
    print(f"wrote {a.dst}: {info}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
