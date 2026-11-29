"""Parser for OverrideAutonomous robot logs.

Log structure (produced by src/utilities/logger.cpp):
    [HH:MM:SS.mmm] [LEVEL] message

A "session" starts at each "Robot initialized" line (same convention as
tests/logs/splitter.py). Within a session, each call to
Robot::followTrajectory() produces a "run", opened by an "Initial pose:" line.

Within a run, each 10 ms control-loop iteration that lands on a
TrajectoryPoint emits (see Robot::processTrajectory):
    Pose: x y theta
    Goal: x y theta
    Left wheel velocities: <setpoint> <actual>
    Right wheel velocities: <setpoint> <actual>
    Voltages: <left> <right>
Some logs additionally contain odometry / feedforward internals
(Ramsete Output, MP Output, Left Feedforward, Velocity/Acceleration, ...).
Firmware from 2026-11-11 adds a DRIVECTL line per tick (controller terms and the
trajectory sample index), imu= on TRACKWHEEL, BUILD (link stamp) at boot and per run,
and COMPSTATE on every competition-mode entry, from which each run's end_reason comes
(see the format strings beside _PATTERNS and tests/README.md).

The parser groups those lines into ControlTick records anchored on the
"Pose:" line, and collects action points, distance resets, and warnings.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from .robot_config import ROBOT_LINE_RE

LINE_RE = re.compile(r"^\[(\d{2}):(\d{2}):(\d{2})\.(\d{3})\] \[(\w+)\] (.*)$")

# printf("%f") of nan/inf shows up as nan/-nan/inf/-inf
FLOAT = r"[-+]?(?:nan|inf|[\d.]+(?:e[-+]?\d+)?)"


def _f(s: str) -> float:
    return float(s)  # python parses 'nan'/'-nan'? '-nan' -> ValueError, handle:


def parse_float(s: str) -> float:
    s = s.strip()
    if s in ("-nan", "nan"):
        return math.nan
    if s == "inf":
        return math.inf
    if s == "-inf":
        return -math.inf
    return float(s)


@dataclass
class ControlTick:
    t: float                     # seconds since midnight (log timestamp)
    pose: tuple[float, float, float] | None = None
    goal: tuple[float, float, float] | None = None
    left_vel_setpoint: float | None = None
    left_vel_actual: float | None = None
    right_vel_setpoint: float | None = None
    right_vel_actual: float | None = None
    voltage_left: int | None = None
    voltage_right: int | None = None
    ramsete_v: float | None = None
    ramsete_w: float | None = None
    mp_v: float | None = None
    mp_w: float | None = None
    ff_left: float | None = None
    ff_right: float | None = None
    fb_left: float | None = None
    fb_right: float | None = None
    delta_theta: float | None = None
    imu_heading: float | None = None
    heading: float | None = None            # filtered heading (rad)
    left_positions: list[float] | None = None    # per-motor encoder positions
    right_positions: list[float] | None = None
    cum_left: float | None = None           # cumulative avg position (inches)
    cum_right: float | None = None
    # Raw wall-reset sensor readings this tick, mm ("DISTREAD" line; -1 no sensor,
    # 9999 no object). Only in logs from firmware that logs them every tick.
    distance_mm: dict[str, int] | None = None
    # Tracking wheels this tick ("TRACKWHEEL" line, Odometry::update): vert/lat absolute
    # inches, dvert/dlat this tick's deltas (nan when unusable), ddrive the drive-encoder
    # forward delta, vok/lok 1 when the wheel was used. Absent from older logs.
    tracking_wheel: dict[str, float] | None = None
    # Raw primary IMU get_rotation() this tick (TRACKWHEEL "imu=", firmware from
    # 2026-11-11): degrees, continuous, CW+ as PROS reports it, before the odometry's
    # negation and IMU_HEADING_SCALE. nan when the read failed. Deliberately NOT in
    # numeric_fields(): a failed IMU read is logged as nan by design (the odometry holds
    # its heading that tick and warns), so it is not a NaN reaching the controller.
    imu_rotation: float | None = None
    # DRIVECTL line (Robot::processTrajectory, firmware from 2026-11-11), the controller's
    # terms in ±127 motor units. ff_left/ff_right/fb_left/fb_right above are filled from it
    # too. sample_index: 0-based sample being driven to (action rows not counted);
    # sample_row: trajectory rows read so far; hold: 1 on a wait_lift hold tick;
    # int_left/int_right: the integral share of fb (kI * integral); ang_ff: scrub
    # feedforward (left -, right +); demand_left/right: before desaturation;
    # ctl_override: 1 when m_min_voltage replaced the controller's output.
    sample_index: int | None = None
    sample_row: int | None = None
    hold: int | None = None
    int_left: float | None = None
    int_right: float | None = None
    ang_ff: float | None = None
    demand_left: float | None = None
    demand_right: float | None = None
    ctl_override: int | None = None

    def numeric_fields(self):
        for name in ("left_vel_setpoint", "left_vel_actual",
                     "right_vel_setpoint", "right_vel_actual",
                     "ramsete_v", "ramsete_w", "mp_v", "mp_w",
                     "ff_left", "ff_right", "fb_left", "fb_right",
                     "int_left", "int_right", "ang_ff", "demand_left", "demand_right"):
            v = getattr(self, name)
            if v is not None:
                yield name, v
        for name in ("pose", "goal"):
            v = getattr(self, name)
            if v is not None:
                for i, x in enumerate(v):
                    yield f"{name}[{i}]", x


@dataclass
class DistanceReset:
    t: float
    tick_index: int          # index into run.ticks of the last tick before reset
    sensor_reading_in: float | None = None
    reset_axis: str | None = None    # 'x' or 'y', from the "resettingX:" line
    correction_in: float | None = None   # what the firmware computed (applied or not)
    applied: bool = False            # False when a gate after the correction line refused it


@dataclass
class Run:
    """One Robot::followTrajectory() invocation."""
    t_start: float
    label: str = ""              # e.g. "s3r0" (session 3, run 0 within it)
    initial_pose: tuple[float, float, float] | None = None
    route_size: int | None = None
    # Constants the firmware was actually built with, from the "Build config:"
    # line (wheelBase, wheelDia, kS, kV, kA, kP). Empty for logs recorded before
    # that line was added. Without it there is no way to know which constants a
    # log ran with, so a mismatch against today's config.hpp is unattributable.
    build_config: dict[str, float] = field(default_factory=dict)
    # Route the run followed: the last "trajectory '<folder/name>' loaded" before it
    # (initialize or the route selector). None for logs from before that line existed.
    route: str | None = None
    ticks: list[ControlTick] = field(default_factory=list)
    actions: list[float] = field(default_factory=list)   # timestamps of action points
    resets: list[DistanceReset] = field(default_factory=list)
    warnings: list[tuple[float, str]] = field(default_factory=list)
    errors: list[tuple[float, str]] = field(default_factory=list)
    completed: bool = False
    # Firmware build that drove the run: the BUILD line logged beside "Build config:"
    # (firmware from 2026-11-11). build_stamp is _PROS_COMPILE_TIMESTAMP ("Nov 11 2026
    # 14:03:22"), build_epoch _PROS_COMPILE_TIMESTAMP_INT. None for older logs.
    build_stamp: str | None = None
    build_epoch: int | None = None
    # Robot that drove the run: the boot's "ROBOT id=" line (firmware from the 2026-11-28
    # rebuild), else robot_config.DEFAULT_ROBOT. robot_config.profile(run.robot) has its
    # ports, sensor geometry and constants.
    robot: str = "planes"
    # Gyro bias odometry subtracted this run: the "IMUBIAS run" line logged just before
    # "Initial pose" (firmware from 2026-11-11, ImuBiasEstimator). Keys rate, window, n,
    # fit (numbers; rate/fit in raw IMU deg/s, CW+, window in ms) and src
    # ("measured" | "previous" | "none"), why. None for older logs (no bias subtracted).
    imu_bias: dict | None = None
    # wait_lift holds: (t_start, t_end or None if the log ends inside one), from the
    # "wait_lift: holding" line to "wait_lift done" / "wait_lift TIMED OUT".
    lift_waits: list[tuple[float, float | None]] = field(default_factory=list)
    # Controller X abort: time of "Trajectory following stopped:" (firmware from
    # 2026-11-11; older firmware logged "completed" after an X abort too).
    stopped_t: float | None = None
    # How the run ended (set by _assign_end_reasons; parser.end_summary words it): "completed", "stopped" (controller X),
    # "disabled" / "opcontrol" / other COMPSTATE mode (the competition state changed with
    # the route unfinished: PROS deleted the autonomous task), "log_end" (no completion
    # and no state line before the log ends: power loss, crash or an unflushed buffer),
    # or None when the firmware logs no COMPSTATE lines and the run did not complete.
    end_reason: str | None = None
    end_t: float | None = None           # log time of the line that decided end_reason


@dataclass
class CompState:
    """A COMPSTATE line: main.cpp entered a competition mode (firmware from 2026-11-11)."""
    t: float
    mode: str            # competition_initialize | disabled | autonomous | opcontrol
    fields: dict[str, float] = field(default_factory=dict)   # status, connected, auton, ...


@dataclass
class Session:
    """One boot of the robot ("Robot initialized" ... next one)."""
    t_start: float
    runs: list[Run] = field(default_factory=list)
    warnings: list[tuple[float, str]] = field(default_factory=list)
    errors: list[tuple[float, str]] = field(default_factory=list)
    build_stamp: str | None = None       # BUILD line from initialize() (see Run)
    build_epoch: int | None = None
    robot: str = "planes"                # ROBOT line from initialize() (see Run)
    comp_states: list[CompState] = field(default_factory=list)
    # "IMUBIAS still" lines: (t, rate deg/s, window ms), once a second while the robot sat
    # still after IMU calibration; the boot's drift measurement even with no run
    imu_bias_still: list[tuple[float, float, float]] = field(default_factory=list)


# Firmware format strings the patterns below read, copied from the C++ (a test,
# tests/test_drivectl.py, renders the C++ strings from the source files and checks these
# patterns accept them, so the two cannot drift silently):
#   include/utilities/build_stamp.hpp  logBuildStamp():
#       "BUILD epoch=%d stamp=%s"
#   src/main.cpp  initialize():
#       "ROBOT id=%s"
#   src/main.cpp  logCompState():
#       "COMPSTATE %s status=%u connected=%d auton=%d disabled=%d field=%d"
#   src/hardware/robot.cpp  Robot::processTrajectory():
#       "DRIVECTL idx=%u row=%u hold=%d ffL=%.2f ffR=%.2f fbL=%.2f fbR=%.2f iL=%.2f iR=%.2f "
#       "aff=%.2f demL=%.2f demR=%.2f ovr=%d"
#   src/navigation/odometry.cpp  Odometry::update():
#       "TRACKWHEEL vert=%f lat=%f dvert=%f dlat=%f ddrive=%f vok=%d lok=%d imu=%f"
#       (imu= added 2026-11-11; read through the TRACKWHEEL key=value pattern)
#   src/navigation/imu_bias_estimator.cpp:
#       "IMUBIAS still rate=%.4f window=%u n=%d"
#       "IMUBIAS run rate=%.4f window=%u n=%d fit=%.4f src=%s why=%s"
#: DRIVECTL key -> ControlTick attribute (and the parse: int or float)
DRIVECTL_FIELDS = {
    "idx": ("sample_index", int), "row": ("sample_row", int), "hold": ("hold", int),
    "ffL": ("ff_left", float), "ffR": ("ff_right", float),
    "fbL": ("fb_left", float), "fbR": ("fb_right", float),
    "iL": ("int_left", float), "iR": ("int_right", float), "aff": ("ang_ff", float),
    "demL": ("demand_left", float), "demR": ("demand_right", float),
    "ovr": ("ctl_override", int),
}


_PATTERNS = {
    "pose": re.compile(rf"^Pose: ({FLOAT}) ({FLOAT}) ({FLOAT})$"),
    "goal": re.compile(rf"^Goal: ({FLOAT}) ({FLOAT}) ({FLOAT})$"),
    "lwv": re.compile(rf"^Left wheel velocities: ({FLOAT}) ({FLOAT})$"),
    "rwv": re.compile(rf"^Right wheel velocities: ({FLOAT}) ({FLOAT})$"),
    "volts": re.compile(r"^Voltages: (-?\d+) (-?\d+)$"),
    "ramsete": re.compile(rf"^Ramsete Output: ({FLOAT}) ({FLOAT})$"),
    "mp": re.compile(rf"^MP Output: ({FLOAT}) ({FLOAT})$"),
    "ff": re.compile(rf"^Left Feedforward: ({FLOAT}), Right Feedforward: ({FLOAT})$"),
    "fb": re.compile(rf"^Left Feedback: ({FLOAT}), Right Feedback: ({FLOAT})$"),
    "dtheta": re.compile(rf"^Delta theta: ({FLOAT})$"),
    "imu": re.compile(rf"^IMU Heading: ({FLOAT})$"),
    "initial_pose": re.compile(rf"^Initial pose: ({FLOAT}) ({FLOAT}) ({FLOAT})$"),
    "route_size": re.compile(r"^Route size: (\d+)$"),
    "action": re.compile(r"^Executing action with (\d+) parameters$"),
    "sensor_reading": re.compile(rf"^Distance sensor reading: ({FLOAT}) in$"),
    "heading": re.compile(rf"^Heading: ({FLOAT})$"),
    "positions_l": re.compile(rf"^Left Positions: ((?:{FLOAT}[ ]?)+)$"),
    "positions_r": re.compile(rf"^Right Positions: ((?:{FLOAT}[ ]?)+)$"),
    "cum_pos": re.compile(rf"^Left: ({FLOAT}), Right: ({FLOAT})$"),
    "build_config": re.compile(r"^Build config: (.*)$"),
    "imu_bias": re.compile(r"^IMUBIAS (still|run) (.*)$"),
    "route_loaded": re.compile(r"trajectory '([^']*)' loaded"),
    "trackwheel": re.compile(r"^TRACKWHEEL (.*)$"),
    "drivectl": re.compile(r"^DRIVECTL (.*)$"),
    "build": re.compile(r"^BUILD epoch=(-?\d+) stamp=(.*)$"),
    "compstate": re.compile(r"^COMPSTATE (\w+)(.*)$"),
    "lift_wait_start": re.compile(r"^wait_lift: holding for the lift"),
    "lift_wait_end": re.compile(r"^wait_lift (?:done after|TIMED OUT after)"),
    "distread": re.compile(r"^DISTREAD front=(-?\d+) back=(-?\d+) left=(-?\d+) right=(-?\d+)$"),
    "reset_result": re.compile(
        rf"^resettingX: (\d), wallSign: {FLOAT}, wallToCenter: {FLOAT}, correction: ({FLOAT})$"),
}

_KV_PAIR = re.compile(rf"(\w+)=({FLOAT})")


def parse_log(path: str | Path) -> list[Session]:
    """Parse a raw log file into sessions -> runs -> control ticks."""
    sessions: list[Session] = []
    session: Session | None = None
    run: Run | None = None
    tick: ControlTick | None = None
    pending_reset = False
    pending_build: dict = {}
    pending_imu_bias: dict | None = None
    pending_route: str | None = None
    pending_stamp: tuple[int, str] | None = None
    pending_robot: str | None = None
    # Odometry logs its lines (IMU Heading, Heading, positions, Delta theta)
    # BEFORE processTrajectory logs Pose for the same iteration, so buffer them
    # and attach to the tick the next Pose line creates.
    pending_odo: dict = {}

    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            m = LINE_RE.match(raw.strip())
            if not m:
                continue
            h, mnt, s, ms, level, msg = m.groups()
            t = int(h) * 3600 + int(mnt) * 60 + int(s) + int(ms) / 1000.0

            # Before the session check: initialize() loads the first route before it
            # logs "Robot initialized".
            pm = _PATTERNS["route_loaded"].search(msg)
            if pm:
                pending_route = pm.group(1)
                continue
            # Also before the session check: initialize() logs one before "Robot
            # initialized"; followTrajectory() logs another beside "Build config:".
            if msg.startswith("BUILD "):
                pm = _PATTERNS["build"].match(msg)
                if pm:
                    pending_stamp = (int(pm.group(1)), pm.group(2).strip())
                    if session is not None and session.build_stamp is None:
                        session.build_epoch, session.build_stamp = pending_stamp
                    continue

            # Before "Robot initialized" too, like BUILD
            if msg.startswith("ROBOT "):
                pm = ROBOT_LINE_RE.match(msg)
                if pm:
                    pending_robot = pm.group(1)
                    continue

            if msg == "Robot initialized":
                session = Session(t_start=t)
                if pending_stamp is not None:
                    session.build_epoch, session.build_stamp = pending_stamp
                if pending_robot is not None:
                    session.robot = pending_robot
                sessions.append(session)
                run = None
                tick = None
                continue
            if session is None:
                continue

            if msg.startswith("COMPSTATE "):
                pm = _PATTERNS["compstate"].match(msg)
                if pm:
                    session.comp_states.append(CompState(
                        t, pm.group(1),
                        {k: parse_float(v) for k, v in _KV_PAIR.findall(pm.group(2))}))
                    continue

            if msg.startswith("IMUBIAS "):
                pm = _PATTERNS["imu_bias"].match(msg)
                if pm:
                    kv = {k: parse_float(v) for k, v in _KV_PAIR.findall(pm.group(2))}
                    if pm.group(1) == "still":
                        session.imu_bias_still.append(
                            (t, kv.get("rate", math.nan), kv.get("window", math.nan)))
                    else:
                        # Logged before "Initial pose": held for the Run made there
                        pending_imu_bias = kv
                        for key in ("src", "why"):
                            km = re.search(rf"\b{key}=(\S+)", pm.group(2))
                            if km:
                                pending_imu_bias[key] = km.group(1)
                    continue

            if level == "WARNING":
                (run.warnings if run else session.warnings).append((t, msg))
                # The one gate after the "resettingX:" line
                if run and run.resets and msg.startswith("Distance reset rejected:") \
                        and "correction" in msg:
                    run.resets[-1].applied = False
                if run and msg.startswith("Trajectory following stopped:"):
                    run.stopped_t = t
                continue
            if level == "ERROR":
                (run.errors if run else session.errors).append((t, msg))
                if run and run.lift_waits and run.lift_waits[-1][1] is None \
                        and _PATTERNS["lift_wait_end"].match(msg):
                    run.lift_waits[-1] = (run.lift_waits[-1][0], t)
                continue

            # Logged just before "Initial pose", i.e. before the Run exists.
            pm = _PATTERNS["build_config"].match(msg)
            if pm:
                pending_build = {k: parse_float(v)
                                 for k, v in _KV_PAIR.findall(pm.group(1))}
                continue

            pm = _PATTERNS["initial_pose"].match(msg)
            if pm:
                run = Run(t_start=t,
                          label=f"s{len(sessions)-1}r{len(session.runs)}",
                          initial_pose=tuple(parse_float(x) for x in pm.groups()),
                          build_config=dict(pending_build),
                          route=pending_route)
                if pending_stamp is not None:
                    run.build_epoch, run.build_stamp = pending_stamp
                run.robot = session.robot
                run.imu_bias, pending_imu_bias = pending_imu_bias, None
                session.runs.append(run)
                tick = None
                pending_odo = {}
                continue

            if run is None:
                continue

            pm = _PATTERNS["route_size"].match(msg)
            if pm:
                run.route_size = int(pm.group(1))
                continue

            if msg == "Trajectory following completed":
                run.completed = True
                run.end_t = t
                continue

            if msg.startswith("wait_lift"):
                if _PATTERNS["lift_wait_start"].match(msg):
                    run.lift_waits.append((t, None))
                    continue
                if run.lift_waits and run.lift_waits[-1][1] is None \
                        and _PATTERNS["lift_wait_end"].match(msg):
                    run.lift_waits[-1] = (run.lift_waits[-1][0], t)
                    continue

            # Odometry-phase lines: buffer for the upcoming tick
            pm = _PATTERNS["distread"].match(msg)
            if pm:
                pending_odo["distance_mm"] = dict(
                    zip(("front", "back", "left", "right"), (int(x) for x in pm.groups())))
                continue
            pm = _PATTERNS["trackwheel"].match(msg)
            if pm:
                tw = {k: parse_float(v) for k, v in _KV_PAIR.findall(pm.group(1))}
                pending_odo["tracking_wheel"] = tw
                if "imu" in tw:
                    pending_odo["imu_rotation"] = tw["imu"]
                continue
            pm = _PATTERNS["heading"].match(msg)
            if pm:
                pending_odo["heading"] = parse_float(pm.group(1))
                continue
            pm = _PATTERNS["imu"].match(msg)
            if pm:
                pending_odo["imu_heading"] = parse_float(pm.group(1))
                continue
            pm = _PATTERNS["dtheta"].match(msg)
            if pm:
                pending_odo["delta_theta"] = parse_float(pm.group(1))
                continue
            pm = _PATTERNS["positions_l"].match(msg)
            if pm:
                pending_odo["left_positions"] = [parse_float(x) for x in pm.group(1).split()]
                continue
            pm = _PATTERNS["positions_r"].match(msg)
            if pm:
                pending_odo["right_positions"] = [parse_float(x) for x in pm.group(1).split()]
                continue
            pm = _PATTERNS["cum_pos"].match(msg)
            if pm:
                pending_odo["cum_left"] = parse_float(pm.group(1))
                pending_odo["cum_right"] = parse_float(pm.group(2))
                continue

            pm = _PATTERNS["pose"].match(msg)
            if pm:
                tick = ControlTick(t=t, pose=tuple(parse_float(x) for x in pm.groups()),
                                   **pending_odo)
                pending_odo = {}
                run.ticks.append(tick)
                continue

            pm = _PATTERNS["action"].match(msg)
            if pm:
                run.actions.append(t)
                continue

            if msg == "DISTANCE RESET":
                run.resets.append(DistanceReset(t=t, tick_index=len(run.ticks) - 1))
                pending_reset = True
                continue

            pm = _PATTERNS["reset_result"].match(msg)
            if pm and run.resets:
                run.resets[-1].reset_axis = "x" if pm.group(1) == "1" else "y"
                run.resets[-1].correction_in = parse_float(pm.group(2))
                # Only the max-correction gate follows this line, and it warns.
                run.resets[-1].applied = True
                continue

            pm = _PATTERNS["sensor_reading"].match(msg)
            if pm and pending_reset and run.resets:
                run.resets[-1].sensor_reading_in = parse_float(pm.group(1))
                pending_reset = False
                continue

            if tick is None:
                continue

            for key, attrs in (
                ("goal", ("goal",)),
                ("lwv", ("left_vel_setpoint", "left_vel_actual")),
                ("rwv", ("right_vel_setpoint", "right_vel_actual")),
                ("ramsete", ("ramsete_v", "ramsete_w")),
                ("mp", ("mp_v", "mp_w")),
                ("ff", ("ff_left", "ff_right")),
                ("fb", ("fb_left", "fb_right")),
            ):
                pm = _PATTERNS[key].match(msg)
                if pm:
                    vals = [parse_float(x) for x in pm.groups()]
                    if attrs == ("goal",):
                        tick.goal = tuple(vals)
                    else:
                        for attr, val in zip(attrs, vals):
                            setattr(tick, attr, val)
                    break
            else:
                pm = _PATTERNS["volts"].match(msg)
                if pm:
                    tick.voltage_left = int(pm.group(1))
                    tick.voltage_right = int(pm.group(2))
                    continue
                pm = _PATTERNS["drivectl"].match(msg)
                if pm:
                    for k, v in _KV_PAIR.findall(pm.group(1)):
                        spec = DRIVECTL_FIELDS.get(k)
                        if spec is not None:
                            val = parse_float(v)
                            setattr(tick, spec[0], int(val) if spec[1] is int and
                                    math.isfinite(val) else val)

    for s in sessions:
        _assign_end_reasons(s)
    return sessions


def _assign_end_reasons(session: Session) -> None:
    """Fill Run.end_reason / end_t for every run of a session (see Run.end_reason).

    A run that did not complete is decided by the first COMPSTATE line after its last
    tick (and before the next run starts): PROS deleted the autonomous task for that mode
    change. With no such line, a session from firmware that logs COMPSTATE ("new
    firmware": it has a BUILD or COMPSTATE line) ends with "log_end"; older firmware gives
    no evidence either way, so end_reason stays None.
    """
    new_firmware = bool(session.comp_states) or session.build_stamp is not None
    for i, run in enumerate(session.runs):
        if run.completed:
            run.end_reason = "completed"
            continue
        if run.stopped_t is not None:
            run.end_reason, run.end_t = "stopped", run.stopped_t
            continue
        last = run.ticks[-1].t if run.ticks else run.t_start
        nxt = session.runs[i + 1].t_start if i + 1 < len(session.runs) else math.inf
        state = next((c for c in session.comp_states if last <= c.t < nxt), None)
        if state is not None:
            run.end_reason, run.end_t = state.mode, state.t
        elif new_firmware and nxt == math.inf:
            run.end_reason, run.end_t = "log_end", last


def end_summary(run: Run) -> str:
    """One-line human description of how a run ended, e.g. "ended by disable at 14.8 s"."""
    after = (f" at {run.end_t - run.t_start:.1f} s"
             if run.end_t is not None else "")
    return {
        "completed": f"completed{after}",
        "stopped": f"stopped by controller X{after}",
        "disabled": f"ended by disable{after} (field control / switch)",
        "opcontrol": f"ended by driver control{after}",
        "log_end": f"cut{after}: log ends with no state line (power loss, crash or unflushed log)",
    }.get(run.end_reason or "", f"ended by {run.end_reason}{after}" if run.end_reason
          else "end unknown (firmware before COMPSTATE)")


def trajectory_runs(sessions: list[Session], min_ticks: int = 20) -> list[Run]:
    """Runs with enough control ticks to analyze meaningfully."""
    return [r for s in sessions for r in s.runs if len(r.ticks) >= min_ticks]


def select_runs(sessions: list[Session], session: int | None = None,
                run: int | str | None = None, min_ticks: int = 20) -> list[Run]:
    """Resolve --session/--run CLI selectors to a list of runs.

    session: index into the file's sessions (None = all sessions).
    run: index into the selected runs ('all' or None = all).
    """
    if session is not None:
        if session >= len(sessions):
            raise IndexError(f"session {session} out of range (file has {len(sessions)})")
        pool = [r for r in sessions[session].runs if len(r.ticks) >= min_ticks]
    else:
        pool = trajectory_runs(sessions, min_ticks)
    if run is None or run == "all":
        return pool
    idx = int(run)
    if idx >= len(pool):
        raise IndexError(f"run {idx} out of range ({len(pool)} runs selected)")
    return [pool[idx]]
