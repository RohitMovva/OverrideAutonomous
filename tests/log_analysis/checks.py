"""The log invariants as data: each check's metric call, threshold, verdict, message,
firmware source location and failing time spans, shared by pytest and the log viewer.

The pytest files (``tests/test_path_following.py``, ``test_health.py``, ``test_lift.py``,
``test_roller.py``, ``test_chainbar.py``) call these functions and assert on the result,
and the viewer's Findings panel shows the same results per run, so the two can never
disagree. A FAILURE is a finding about the robot, not a broken check: do not loosen a
threshold to make a log pass.

    result = run_check("cross_track_error_bounded", "09122026-3.txt", runs)
    result.status      # "pass" | "fail" | "skip"
    result.message     # the assertion (or skip) message, naming the source location
    result.measured    # what was measured, as text;  result.value: headline number
    result.spans       # [Span(t0, t1, run, note)] where it failed, in log time (s)

``REGISTRY`` maps a check id (the pytest test name without ``test_``) to its ``Check``:
``title``, ``group``, ``data`` (what it runs on), ``scope`` ("run": judged per
trajectory run; "log": over the whole log, as pytest does), ``threshold`` and
``source`` (plain text), ``doc`` (the invariant, from the old test docstring).

Data kinds and what a check function receives:

- ``drive``: ``fn(name, runs, labels=None)``, ``runs`` a list of parser ``Run``s (one
  log's runs for pytest, a single run for the viewer); ``labels`` names them in messages
  (default ``run0``, ``run1``... as the tests always printed)
- ``health`` / ``lift`` / ``roller``: ``fn(name, sessions)``, the parser's sessions with
  data (``health_sessions_with_data`` etc.)
- ``optical``: ``fn(name, sessions)``, every ``parse_roller_log`` session
- ``chainbar``: ``fn(move)`` per ``ChainbarMove`` (pytest parametrises per move);
  ``chainbar_log(check_id, moves)`` aggregates a log's moves for the viewer

``evaluate_log(path)`` runs every check on one log file the way the viewer needs it
(drive checks per run, the rest per log) and returns plain JSON-able dicts.

Spans are absolute log times (seconds since midnight, the parser's ``t``); a viewer
cursor time is ``t - run.t0``. Standard library only, no pytest or Qt: the viewer runs
``evaluate_log`` in worker processes.
"""

from __future__ import annotations

import inspect
import math
import re
import statistics
import time
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable

from . import metrics
from .parser import Run, parse_log, trajectory_runs
from .robot_config import DT_NOMINAL, profile

#: Bump when a check, its message or its spans change: cached viewer results are dropped.
CHECKS_VERSION = 4  # 4: judged per robot (robot_config.profile), 2026-11-28

#: At most this many spans are kept per result (a saturated run has hundreds).
MAX_SPANS = 60
#: Failing ticks closer than this (s) merge into one span.
SPAN_GAP_S = 0.05

# ---------------------------------------------------------------- constants
# Thresholds that used to live in the test files. The tests import them from here.

# test_health.py
#: A V5 motor's steady current limit is 2.5 A; transients run higher (3.3 A appears in
#: 08012026-9). Anything past this is a bad reading, not a motor.
MAX_PLAUSIBLE_MA = 5000.0
#: V5 motors live around 30-55 C; the firmware derates in steps above ~55 C.
MAX_PLAUSIBLE_TEMP_C = 100.0
#: The V5 raises its over-temp flag around 55 C. Asserted well below that, so this only
#: fires on a genuinely inconsistent pair of readings rather than on rounding.
OVER_TEMP_MIN_C = 45.0
#: Load-sharing split, measured only over samples where BOTH motors are engaged. Healthy
#: pairs sit at 1.00-1.10 (08012026-10: left x1.05, right x1.10).
MAX_PARTNER_CURRENT_RATIO = 1.4
#: Share of loaded samples where one motor sits at ~0 mA while its partner pulls. Healthy
#: pairs are a couple of percent of transition samples (08012026-10 left is 1.6%); port
#: 15 in the same log is 32%, entirely at stall.
MAX_CUTOUT_FRACTION = 0.10

# test_lift.py
#: Lift::MAX_VOLTAGE, and the V5 range move_voltage clamps to anyway.
V5_MV_LIMIT = 12000
#: Lift::MAX_LOWER_MV -- gravity already helps, so the winch is never driven down harder.
MAX_LOWER_MV = 10000
#: Lift::MAX_HEIGHT_DEG -- drive() cuts upward command at the cap.
MAX_HEIGHT_DEG = 2000.0
#: Pto::SHIFT_TIME_MS, the window where own=0 is legitimate while the gears mesh.
SHIFT_TIME_MS = 150
#: Lift::CLAW_SQUEEZE_MV -- what a closed claw keeps pushing with once it is shut.
CLAW_SQUEEZE_MV = 3000
#: test_winch_moves_when_driven: a full-voltage stretch this long must move this fast.
WINCH_STALL_MS = 400.0
WINCH_MIN_DEG_PER_S = 30.0

# test_roller.py
#: RollerMech::SPIN_MV / Intake::MAX_VOLTAGE
FULL_MV = 12000
#: A full-voltage command must actually show up at the motors. Measured voltage sags a
#: little under load, but a median under this means the motors are being handed
#: something else (a brake) for a good share of the ticks.
MIN_APPLIED_FRACTION = 0.8
#: Same motors, same gearing, same roller: a roller cycle must reach this fraction of the
#: intake's steady speed.
MIN_ROLLER_VS_INTAKE = 0.85
#: Enough steady ticks on each side for a median to mean something.
MIN_STEADY_TICKS = 10
#: ROLLEROPT comes every 100 ms, so a lockout's measured length can overshoot
#: LOCKOUT_MAX_S by up to one period either side.
LOCKOUT_SLACK_S = 0.2

# test_chainbar.py: read on first use from a frozen copy of the old robot's
# include/hardware/chainbar.hpp (tag planes-bot-final). The chainbar left the robot in the
# 2026-11-28 rebuild, so only old logs have CHAINBAR lines to judge.
_CHAINBAR_HPP = Path(__file__).resolve().parent / "legacy" / "planes" / "chainbar.hpp"
_CONST_RE = re.compile(r"static constexpr \w+ (\w+) = ([-\d.]+);")
#: A command can land up to one 10 ms tick before the first update() logs it, and the
#: log timestamps are whole ms.
CHAINBAR_TICK_S = 0.011
_chainbar_consts: dict[str, float] | None = None


def chainbar_constants() -> dict[str, float]:
    """Numeric constants from chainbar.hpp (so the checks judge against what was
    flashed), plus the derived CLAW_CLOSE_S / MOVE_TIMEOUT_S. Raises OSError when the
    header is not there (a copied tree without include/)."""
    global _chainbar_consts
    if _chainbar_consts is None:
        c = {name: float(val) for name, val in _CONST_RE.findall(_CHAINBAR_HPP.read_text(encoding="utf-8"))}
        c["CLAW_CLOSE_S"] = c["CLAW_CLOSE_MS"] / 1000.0
        c["MOVE_TIMEOUT_S"] = c["MOVE_TIMEOUT_MS"] / 1000.0
        _chainbar_consts = c
    return _chainbar_consts


# ---------------------------------------------------------------- data types

@dataclass
class Span:
    """Where a check failed: log time t0..t1 (s), the run it belongs to (label or None
    for log-wide checks) and a short note."""
    t0: float
    t1: float
    run: str | None = None
    note: str = ""

    def to_json(self) -> list:
        return [self.t0, self.t1, self.run, self.note]

    @classmethod
    def from_json(cls, v) -> "Span":
        return cls(float(v[0]), float(v[1]), v[2], v[3])


@dataclass
class CheckResult:
    status: str                     # "pass" | "fail" | "skip" | "error"
    message: str = ""               # assertion / skip message (the tests' own words)
    measured: str = ""              # what was measured, as text
    value: float | None = None      # headline number (for the table cell)
    spans: list[Span] = field(default_factory=list)

    @property
    def passed(self) -> bool:
        return self.status == "pass"

    def to_json(self) -> dict:
        v = self.value
        return {"status": self.status, "message": self.message, "measured": self.measured,
                "value": v if v is not None and math.isfinite(v) else None,
                "spans": [s.to_json() for s in self.spans]}

    @classmethod
    def from_json(cls, d: dict) -> "CheckResult":
        return cls(d["status"], d.get("message", ""), d.get("measured", ""), d.get("value"),
                   [Span.from_json(s) for s in d.get("spans", [])])


@dataclass(frozen=True)
class Check:
    id: str
    title: str
    group: str
    data: str            # drive | health | lift | roller | optical | chainbar
    scope: str           # "run" or "log"
    threshold: str
    source: str
    unit: str
    fn: Callable
    doc: str
    test: str            # the pytest test that asserts it ("tests/test_lift.py::test_...")


REGISTRY: dict[str, Check] = {}

#: Display order of the groups.
GROUPS = ("Pipeline", "Timing", "Tracking", "Velocity", "Saturation", "Odometry",
          "Kinematics", "Tracking wheels", "Spins", "Feedforward", "Resets",
          "Drive health", "Battery", "Lift", "Roller", "Chainbar")


_TEST_FILES = {"drive": "test_path_following.py", "health": "test_health.py",
               "lift": "test_lift.py", "roller": "test_roller.py", "optical": "test_roller.py",
               "chainbar": "test_chainbar.py"}


def check(check_id: str, title: str, group: str, *, data: str = "drive", threshold: str,
          source: str = "", unit: str = "", test: str | None = None):
    """Register a check function under ``check_id`` (the test name without test_)."""
    def deco(fn):
        scope = "run" if data == "drive" else "log"
        test_id = f"tests/{_TEST_FILES[data]}::{test or 'test_' + check_id}"
        REGISTRY[check_id] = Check(check_id, title, group, data, scope, threshold, source,
                                   unit, fn, inspect.cleandoc(fn.__doc__ or ""), test_id)
        return fn
    return deco


def run_check(check_id: str, *args, **kwargs) -> CheckResult:
    return REGISTRY[check_id].fn(*args, **kwargs)


def checks(data: str | None = None) -> list[Check]:
    return [c for c in REGISTRY.values() if data is None or c.data == data]


# ---------------------------------------------------------------- helpers

def _ok(measured: str = "", value: float | None = None, message: str = "") -> CheckResult:
    return CheckResult("pass", message, measured, value)


def _fail(message: str, measured: str = "", value: float | None = None,
          spans: list[Span] | None = None) -> CheckResult:
    return CheckResult("fail", message, measured, value, _cap(spans or []))


def _skip(message: str) -> CheckResult:
    return CheckResult("skip", message)


def _verdict(ok: bool, message: str, measured: str, value: float | None,
             spans: list[Span]) -> CheckResult:
    return _ok(measured, value) if ok else _fail(message, measured, value, spans)


def _cap(spans: list[Span]) -> list[Span]:
    spans = sorted(spans, key=lambda s: s.t0)
    return spans[:MAX_SPANS]


def _labels(runs, labels):
    return list(labels) if labels is not None else [f"run{i}" for i in range(len(runs))]


def _merge(times: list[tuple[float, float]], run: str | None = None, note: str = "",
           gap: float = SPAN_GAP_S) -> list[Span]:
    """Merge (t0, t1) intervals closer than ``gap`` into Spans."""
    out: list[Span] = []
    for t0, t1 in sorted(times):
        if out and t0 - out[-1].t1 <= gap:
            out[-1].t1 = max(out[-1].t1, t1)
        else:
            out.append(Span(t0, t1, run, note))
    return out


def _tick_spans(ticks, pred, run: str | None = None, note: str = "",
                gap: float = SPAN_GAP_S) -> list[Span]:
    """Spans of consecutive ticks where pred(tick) is true."""
    hits = []
    for tk in ticks:
        try:
            if pred(tk):
                hits.append((tk.t, tk.t))
        except (TypeError, ValueError):
            continue
    return _merge(hits, run, note, gap)


def _run_span(run: Run, label: str, note: str = "") -> list[Span]:
    if not run.ticks:
        return []
    return [Span(run.ticks[0].t, run.ticks[-1].t, label, note)]


def _fin(*vals) -> bool:
    return all(v is not None and not math.isnan(v) for v in vals)


# Memoised metric calls, only inside ``memo()`` (evaluate_log): several checks read the
# same metric of the same run. Outside it every call recomputes, exactly as the tests did.
_MEMO: dict | None = None


@contextmanager
def memo():
    global _MEMO
    old, _MEMO = _MEMO, {}
    try:
        yield
    finally:
        _MEMO = old


def _m(fn, run):
    if _MEMO is None:
        return fn(run)
    key = (fn.__name__, id(run))
    hit = _MEMO.get(key)
    if hit is None or hit[0] is not run:
        hit = (run, fn(run))
        _MEMO[key] = hit
    return hit[1]


def _spin_spans(run: Run, label: str, note: str = "spin") -> list[Span]:
    samples, _ = metrics._spin_samples(run)
    return _merge([(s["tick"].t, s["tick"].t) for s in samples], label, note, gap=0.1)


# ================================================================ drive (per run)

@check("no_nan_in_control_pipeline", "No NaN reaches control", "Pipeline",
       threshold="0 NaN/inf values",
       source="src/navigation/trajectory.cpp:32-33 (Trajectory::loadFromFile)")
def no_nan_in_control_pipeline(name, runs, labels=None):
    """NaNs must never reach the controller.

    Trajectory::loadFromFile divides by (tp.time - past_time) with no
    zero guard, so the first waypoint (t=0) gets NaN accelerations, which
    flow through Robot::processTrajectory into
    DrivetrainController::calculateFeedforward and poison the voltage cast.
    """
    labels = _labels(runs, labels)
    total: dict[str, int] = {}
    spans = []
    for run, lab in zip(runs, labels):
        for field_name, count in metrics.nan_report(run).items():
            total[field_name] = total.get(field_name, 0) + count
        spans += _tick_spans(run.ticks, lambda tk: any(math.isnan(v) or math.isinf(v)
                                                       for _, v in tk.numeric_fields()), lab)
    n = sum(total.values())
    return _verdict(not total, (
        f"{name}: NaN/inf values reached the control pipeline: {total}. "
        "Root cause: unguarded division in Trajectory::loadFromFile "
        "(src/navigation/trajectory.cpp:32-33)"), f"{n} NaN/inf values", float(n), spans)


@check("loop_period_holds_10ms", "Loop period holds 10 ms", "Timing",
       threshold="worst period <= 15 ms and <= 1% of periods over 15 ms", unit="ms",
       source="src/hardware/robot.cpp:347-375 (Robot::followTrajectory)")
def loop_period_holds_10ms(name, runs, labels=None):
    """Control loop must hold Config::DT (10 ms) within 50% tolerance.

    Overruns break trajectory tracking because followTrajectory advances
    exactly one waypoint per iteration with no time-based indexing
    (src/hardware/robot.cpp:347-375): a late loop = robot permanently
    behind the trajectory time base.
    """
    labels = _labels(runs, labels)
    worst = 0.0
    total_overruns = 0
    total_periods = 0
    spans = []
    for run, lab in zip(runs, labels):
        tm = _m(metrics.loop_timing, run)
        if tm.get("n", 0) == 0:
            continue
        worst = max(worst, tm["worst_stall_ms"])
        total_overruns += tm["overrun_count"]
        total_periods += tm["n"]
        spans += _merge([(a.t, b.t) for a, b in zip(run.ticks, run.ticks[1:])
                         if b.t - a.t > DT_NOMINAL * 1.5], lab, "loop overrun")
    if not total_periods > 0:
        return _fail(f"{name}: no timing data", "no timing data")
    frac = total_overruns / total_periods
    return _verdict(worst <= 15.0 and frac <= 0.01, (
        f"{name}: loop overruns {total_overruns}/{total_periods} "
        f"({100*frac:.2f}%), worst period {worst:.1f} ms (nominal 10 ms). "
        "The one-waypoint-per-iteration loop in Robot::followTrajectory "
        "cannot compensate for lost iterations."),
        f"worst {worst:.1f} ms, {total_overruns}/{total_periods} over ({100*frac:.2f}%)",
        worst, spans)


@check("no_mid_run_odometry_stalls", "No mid-run odometry stalls", "Timing",
       threshold="0 mid-run 'Invalid deltaTime' warnings (0.1-2 s)",
       source="src/navigation/odometry.cpp:40-44 (Odometry::update)")
def no_mid_run_odometry_stalls(name, runs, labels=None):
    """Odometry::update must never see deltaTime > 100 ms mid-run.

    When it does, it silently substitutes 10 ms (src/navigation/odometry.cpp:40-44),
    which multiplies measured wheel velocity by real_dt/10ms and corrupts
    the velocity feedback for that tick.
    """
    labels = _labels(runs, labels)
    stalls = 0
    worst = 0.0
    spans = []
    for run, lab in zip(runs, labels):
        ws = metrics.warning_summary(run)
        stalls += ws["mid_run_stall_count"]
        worst = max(worst, ws["worst_stall_s"])
        for t, w in run.warnings:
            if not w.startswith("Invalid deltaTime"):
                continue
            try:
                v = float(w.split(":")[1].split(",")[0])
            except (IndexError, ValueError):
                continue
            if 0.1 < v < 2.0:
                spans.append(Span(t - v, t, lab, f"deltaTime {v*1000:.0f} ms"))
    return _verdict(stalls == 0, (
        f"{name}: {stalls} mid-run 'Invalid deltaTime' warnings "
        f"(worst {worst*1000:.0f} ms). Odometry velocity was scaled by up to "
        f"{worst/0.010:.0f}x on those ticks."),
        f"{stalls} stalls" + (f", worst {worst*1000:.0f} ms" if stalls else ""), float(stalls),
        spans)


def _cross_series(run):
    """(tick, signed cross-track, heading error) per usable tick, metrics.tracking_errors' formula."""
    out = []
    for tk in run.ticks:
        if tk.pose is None or tk.goal is None:
            continue
        px, py, pth = tk.pose
        gx, gy, gth = tk.goal
        if any(math.isnan(v) for v in (px, py, pth, gx, gy, gth)):
            continue
        ex, ey = gx - px, gy - py
        c, s = math.cos(pth), math.sin(pth)
        out.append((tk, -ex * s + ey * c, metrics._wrap(gth - pth)))
    return out


@check("cross_track_error_bounded", "Cross-track error bounded", "Tracking",
       threshold="rms <= 1 in and max <= 4 in", unit="in")
def cross_track_error_bounded(name, runs, labels=None):
    """RMS cross-track error should stay under 1 inch, max under 4 inches."""
    labels = _labels(runs, labels)
    failures = []
    spans = []
    worst_rms = worst_max = None
    for i, run in enumerate(runs):
        te = _m(metrics.tracking_errors, run)
        ct = te["cross_track"]
        if ct.get("n", 0) == 0:
            continue
        worst_rms = max(worst_rms or 0.0, ct["rms"])
        worst_max = max(worst_max or 0.0, ct["max"])
        if ct["rms"] > 1.0 or ct["max"] > 4.0:
            failures.append(f"{labels[i]}: rms={ct['rms']:.2f}in max={ct['max']:.2f}in")
            lim = 4.0 if ct["max"] > 4.0 else 1.0
            series = _cross_series(run)
            spans += _merge([(tk.t, tk.t) for tk, c, _ in series if abs(c) > lim], labels[i],
                            f"|cross| > {lim:g} in", gap=0.1)
    measured = (f"rms {worst_rms:.2f} in, max {worst_max:.2f} in" if worst_rms is not None
                else "no pose/goal data")
    return _verdict(not failures, f"{name}: cross-track error out of bounds: {failures}",
                    measured, worst_max, spans)


@check("final_pose_error_bounded", "Final pose error bounded", "Tracking",
       threshold="< 2 in and < 0.15 rad at the last waypoint", unit="in")
def final_pose_error_bounded(name, runs, labels=None):
    """Position error at the last waypoint should be < 2 in and < 0.15 rad."""
    labels = _labels(runs, labels)
    failures = []
    spans = []
    worst = worst_h = None
    for i, run in enumerate(runs):
        te = _m(metrics.tracking_errors, run)
        fe, fh = te["final_position_error_in"], te["final_heading_error_rad"]
        if math.isnan(fe):
            continue
        worst = max(worst or 0.0, fe)
        worst_h = max(worst_h or 0.0, fh)
        if fe > 2.0 or fh > 0.15:
            failures.append(f"{labels[i]}: pos={fe:.2f}in heading={fh:.3f}rad")
            last = next((tk for tk in reversed(run.ticks) if tk.pose and tk.goal), run.ticks[-1])
            spans.append(Span(last.t, last.t, labels[i], "last waypoint"))
    measured = (f"{worst:.2f} in, {worst_h:.3f} rad" if worst is not None else "no pose/goal data")
    return _verdict(not failures, f"{name}: final pose error too large: {failures}",
                    measured, worst, spans)


@check("heading_error_bounded", "Heading error bounded", "Tracking",
       threshold="p95 |heading error| <= 0.20 rad (~11 deg)", unit="rad",
       source="src/navigation/odometry.cpp:145 (Odometry::update IMU re-tare)")
def heading_error_bounded(name, runs, labels=None):
    """Heading error should stay under ~11 deg (0.2 rad) at p95.

    Heading is the weakest estimate: Odometry::update re-tares the IMU
    every 10 ms (src/navigation/odometry.cpp:145) and integrates deltas,
    discarding the IMU's absolute reference and accumulating quantization
    drift without bound.
    """
    labels = _labels(runs, labels)
    failures = []
    spans = []
    worst = None
    for i, run in enumerate(runs):
        te = _m(metrics.tracking_errors, run)
        h = te["heading"]
        if h.get("n", 0) == 0:
            continue
        worst = max(worst or 0.0, h["p95"])
        if h["p95"] > 0.20:
            failures.append(f"{labels[i]}: p95={h['p95']:.3f}rad max={h['max']:.3f}rad")
            spans += _merge([(tk.t, tk.t) for tk, _c, e in _cross_series(run) if abs(e) > 0.20],
                            labels[i], "|heading error| > 0.20 rad", gap=0.1)
    return _verdict(not failures, f"{name}: heading tracking error too large: {failures}",
                    f"p95 {worst:.3f} rad" if worst is not None else "no pose/goal data",
                    worst, spans)


@check("wheel_velocity_tracking", "Wheel velocity tracking", "Velocity",
       threshold="rms |setpoint - measured| <= 6 in/s per side", unit="in/s",
       source="DrivetrainController (kI=0/kD=0, feedforward gains)")
def wheel_velocity_tracking(name, runs, labels=None):
    """Measured wheel velocity should track setpoint within 6 in/s RMS."""
    labels = _labels(runs, labels)
    failures = []
    spans = []
    worst = None
    for i, run in enumerate(runs):
        vt = _m(metrics.velocity_tracking, run)
        for side in ("left_abs", "right_abs"):
            st = vt[side]
            if st.get("n", 0) == 0:
                continue
            worst = max(worst or 0.0, st["rms"])
            if st["rms"] > 6.0:
                failures.append(f"{labels[i]} {side}: rms={st['rms']:.1f}in/s")
                s = side.split("_")[0]
                spans += _tick_spans(
                    run.ticks,
                    lambda tk, s=s: _fin(getattr(tk, f"{s}_vel_setpoint"), getattr(tk, f"{s}_vel_actual"))
                    and abs(getattr(tk, f"{s}_vel_setpoint") - getattr(tk, f"{s}_vel_actual")) > 6.0,
                    labels[i], f"{s} |error| > 6 in/s", gap=0.1)
    return _verdict(not failures, (
        f"{name}: wheel velocity tracking poor: {failures}. "
        "DrivetrainController has kI=0/kD=0 and feedforward gains that may "
        "not match the drivetrain."),
        f"rms {worst:.1f} in/s (worse side)" if worst is not None else "no wheel data",
        worst, spans)


@check("no_impossible_measured_velocities", "No impossible velocities", "Velocity",
       threshold=f"|measured wheel speed| <= {metrics.MAX_WHEEL_SPEED:.0f} in/s", unit="in/s",
       source="Odometry::update deltaTime fallback")
def no_impossible_measured_velocities(name, runs, labels=None):
    """Measured wheel velocity must never exceed the drivetrain's physical max.

    Spikes indicate the Odometry deltaTime fallback dividing a long
    encoder delta by the nominal 10 ms.
    """
    labels = _labels(runs, labels)
    total = 0
    worst = 0.0
    spans = []
    lim = metrics.MAX_WHEEL_SPEED
    for run, lab in zip(runs, labels):
        vs = metrics.velocity_spikes(run)
        total += vs["count"]
        worst = max(worst, vs["worst"])
        if vs["count"]:
            spans += _tick_spans(run.ticks, lambda tk: any(
                v is not None and not math.isnan(v) and abs(v) > lim
                for v in (tk.left_vel_actual, tk.right_vel_actual)), lab, "velocity spike")
    return _verdict(total == 0, (
        f"{name}: {total} physically impossible measured velocities "
        f"(worst {worst:.0f} in/s vs ~57 in/s max). These feed straight into "
        "the drivetrain PID as feedback."),
        f"{total} spikes" + (f", worst {worst:.0f} in/s" if total else ""), worst, spans)


@check("voltage_saturation_low", "Voltage saturation low", "Saturation",
       threshold="each side at +/-127 on <= 15% of ticks", unit="%")
def voltage_saturation_low(name, runs, labels=None):
    """Motors should saturate (+/-127) on < 15% of ticks; more means the
    trajectory or RAMSETE demands more than the drivetrain can deliver and
    tracking degrades open-loop."""
    labels = _labels(runs, labels)
    failures = []
    spans = []
    worst = None
    for i, run in enumerate(runs):
        st = _m(metrics.saturation, run)
        if st.get("n", 0) < 50:
            continue
        frac = max(st["left_fraction"], st["right_fraction"])
        worst = max(worst or 0.0, 100 * frac)
        if st["left_fraction"] > 0.15 or st["right_fraction"] > 0.15:
            failures.append(
                f"{labels[i]}: L={100*st['left_fraction']:.0f}% R={100*st['right_fraction']:.0f}%")
            spans += _tick_spans(run.ticks, lambda tk: tk.voltage_left is not None and (
                abs(tk.voltage_left) >= metrics.VOLTAGE_LIMIT
                or abs(tk.voltage_right) >= metrics.VOLTAGE_LIMIT), labels[i], "saturated")
    return _verdict(not failures, f"{name}: heavy voltage saturation: {failures}",
                    f"{worst:.0f}% (worse side)" if worst is not None else "under 50 ticks",
                    worst, spans)


@check("no_creep_when_stopped", "No creep when stopped", "Saturation",
       threshold="0 ticks with ~0 setpoint and nonzero voltage",
       source="src/hardware/robot.cpp:198-205 (Robot::processTrajectory m_min_voltage)")
def no_creep_when_stopped(name, runs, labels=None):
    """When the trajectory commands ~0 velocity the voltage must be 0.

    Robot::processTrajectory replaces voltage==0 with m_min_voltage
    (src/hardware/robot.cpp:198-205), so the robot creeps during
    intentional stops.
    """
    labels = _labels(runs, labels)
    total_creep = 0
    spans = []
    for run, lab in zip(runs, labels):
        mv = metrics.min_voltage_substitution(run)
        total_creep += mv["creep_count"]
        if mv["creep_count"]:
            spans += _tick_spans(run.ticks, lambda tk: (
                tk.left_vel_setpoint is not None and tk.voltage_left is not None
                and not math.isnan(tk.left_vel_setpoint)
                and abs(tk.left_vel_setpoint) < 0.05 and abs(tk.right_vel_setpoint) < 0.05
                and (tk.voltage_left != 0 or tk.voltage_right != 0)), lab, "creep")
    return _verdict(total_creep == 0, (
        f"{name}: {total_creep} ticks with ~0 velocity setpoint but nonzero "
        "voltage (min-voltage substitution / PID bias)."),
        f"{total_creep} creep ticks", float(total_creep), spans)


@check("no_unexplained_pose_jumps", "No unexplained pose jumps", "Odometry",
       threshold="0 jumps >= 2 in not near a distance reset")
def no_unexplained_pose_jumps(name, runs, labels=None):
    """Pose must be continuous except at commanded distance-sensor resets."""
    labels = _labels(runs, labels)
    total = 0
    examples = []
    spans = []
    for i, run in enumerate(runs):
        pj = _m(metrics.pose_jumps, run)
        total += pj["unexplained_jump_count"]
        examples += [f"{labels[i]}@t={t:.2f}s d={d:.1f}in" for t, d in pj["unexplained_jumps"][:3]]
        spans += [Span(t, t + 0.01, labels[i], f"jump {d:.1f} in")
                  for t, d in pj["unexplained_jumps"]]
    return _verdict(total == 0, (
        f"{name}: {total} pose discontinuities >2in not near a DISTANCE RESET "
        f"(e.g. {examples[:5]})"), f"{total} jumps", float(total), spans)


@check("effective_track_width_consistent", "Track width matches build",
       "Kinematics", threshold="median fit within 10% of the log's Build config wheelBase",
       unit="in", source="Config::WHEEL_BASE_WIDTH (include/config.hpp:13)")
def effective_track_width_consistent(name, runs, labels=None):
    """Measured wheel differential should imply the configured track width
    (Config::WHEEL_BASE_WIDTH, config.hpp:13).

    Estimated by regressing (v_r - v_l) on IMU rotation rate per tick.
    This tests wheel/IMU agreement, which depends on geometry, encoder accuracy,
    slip, and sensor timing. A mismatch requires investigation before tuning.

    Only estimates with r_squared >= 0.8 are trusted; a poorly-conditioned run
    (little turning) must not be allowed to indict the constant.

    Judged against the track width the log's own "Build config:" line says the
    firmware ran with -- NOT against today's config.hpp. Logs recorded before
    that line existed are skipped: the robot has been rebuilt since, so a
    mismatch would only be telling us the geometry changed, which is not a bug.
    Keep the Build config line in the firmware; it is what makes old logs
    interpretable.
    """
    nominal = next((metrics.declared_track_width(r) for r in runs
                    if metrics.declared_track_width(r)), None)
    if nominal is None:
        return _skip(f"{name}: no 'Build config:' line — the constants this log "
                     "ran with are unknown, so config.hpp cannot be judged by it")
    estimates = []
    for run in runs:
        tw = metrics.effective_track_width(run)
        if tw.get("estimate_in") and tw.get("r_squared", 0) >= 0.8:
            estimates.append(tw["estimate_in"])
    if not estimates:
        return _skip(f"{name}: no run with a well-conditioned track-width fit")
    median = sorted(estimates)[len(estimates) // 2]
    return _verdict(abs(median - nominal) / nominal <= 0.10, (
        f"{name}: effective track width median {median:.1f} in "
        f"(runs: {[f'{e:.1f}' for e in sorted(estimates)]}) vs the "
        f"{nominal:.1f} in this build used. Wheel motion and IMU yaw disagree; "
        "check encoder agreement, slip, and sensor timing before calibrating "
        "Config::WHEEL_BASE_WIDTH."),
        f"{median:.1f} in vs {nominal:.1f} in built", median, [])


def _dead_reckon_check(name, runs, labels, source, limit):
    labels = _labels(runs, labels)
    if not any(metrics.declared_track_width(r) for r in runs):
        return None, labels, [], [], None
    failures, spans = [], []
    worst = None
    for i, run in enumerate(runs):
        short = replace(run, ticks=run.ticks[:300])
        dr = metrics.dead_reckon(short, source=source)
        if not dr.get("n") or dr["error"].get("n", 0) < 100:
            continue
        worst = max(worst or 0.0, dr["error"]["rms"])
        if dr["error"]["rms"] > limit:
            failures.append(f"{labels[i]}: rms={dr['error']['rms']:.1f}in "
                            f"end={dr['endpoint_drift_in']:.1f}in")
            spans += _run_span(short, labels[i], "first 300 ticks integrated")
    return True, labels, failures, spans, worst


_NO_BUILD_DR = ("{name}: no 'Build config:' line — the track width this log "
                "ran with is unknown, so dead reckoning cannot be attributed")


@check("dead_reckoned_actual_wheels_match_goal", "Measured wheels match goal",
       "Kinematics", threshold="rms <= 4 in over the first 3 s (300 ticks)", unit="in",
       source="track width / wheel diameter (include/config.hpp) vs the trajectory generator")
def dead_reckoned_actual_wheels_match_goal(name, runs, labels=None):
    """Integrating the MEASURED wheel velocities over the first 3 s should
    reproduce the goal path within 4 in RMS.

    Measured wheels + configured track width = the kinematic chain alone. This
    is the version of the check that genuinely tests kinematics: if the wheels
    actually turned this much and the robot still isn't where the goal says, the
    geometry constants are wrong. Compounding drift is why only the first 300
    ticks are integrated.

    Requires the log to declare its build config: this integration divides by a
    track width, so on a log from an unknown build it would just be measuring
    our guess at the constant rather than the robot.
    """
    ok, labels, failures, spans, worst = _dead_reckon_check(name, runs, labels, "wheel_actuals", 4.0)
    if ok is None:
        return _skip(_NO_BUILD_DR.format(name=name))
    return _verdict(not failures, (
        f"{name}: the path the wheels actually drove diverges from the goal "
        f"path: {failures}. Kinematic constants (track width, wheel diameter) "
        "are inconsistent with the trajectory generator."),
        f"rms {worst:.1f} in" if worst is not None else "under 100 ticks", worst, spans)


@check("commanded_wheel_path_is_delivered", "Commanded path delivered", "Kinematics",
       threshold="rms <= 6 in over the first 3 s (300 ticks)", unit="in",
       source="drivetrain delivery (saturation, feedforward); compare the measured-wheel check")
def commanded_wheel_path_is_delivered(name, runs, labels=None):
    """Integrating the COMMANDED wheel velocities should also reproduce the
    goal path within 6 in RMS.

    Same integration as above but seeded with setpoints, so it fails when the
    drivetrain does not deliver what RAMSETE asked for -- saturation, feedforward
    error, a weak side. Read it *together* with the measured-wheel test:

      measured OK + commanded BAD  -> delivery problem (voltage/feedforward)
      measured BAD + commanded OK  -> kinematics problem (track width)
      both BAD                     -> could be either; check rotation_deficit

    The old suite had only this half and called it a kinematics test, which sent
    tuning after track width when the real fault was voltage saturation.

    Requires a declared build config for the same reason as the measured-wheel
    version: RAMSETE produced these setpoints by dividing by *its* track width,
    so replaying them through a different one proves nothing.
    """
    ok, labels, failures, spans, worst = _dead_reckon_check(name, runs, labels, "wheel_setpoints", 6.0)
    if ok is None:
        return _skip(_NO_BUILD_DR.format(name=name))
    return _verdict(not failures, (
        f"{name}: the wheels did not deliver the commanded path: {failures}. "
        "Compare with test_dead_reckoned_actual_wheels_match_goal to tell "
        "delivery failure apart from bad kinematics."),
        f"rms {worst:.1f} in" if worst is not None else "under 100 ticks", worst, spans)


@check("commanded_rotation_is_delivered", "Commanded turn delivered", "Kinematics",
       threshold=">= 90% of the commanded wheel differential (runs with >= 10 in of it)",
       unit="%")
def commanded_rotation_is_delivered(name, runs, labels=None):
    """The wheels should deliver >= 90% of the commanded wheel differential.

    Rotation is driven by the *difference* of two large wheel speeds, so it is
    the first thing to break when a wheel cannot hit its setpoint: a few in/s of
    shortfall on the outside wheel is a large fraction of the differential. The
    expected effect under ideal kinematics is under-rotation. IMU yaw must be
    checked independently: slip or sensor errors can reverse that conclusion.

    Asserted on the integrated wheel differential (actual vs commanded), which
    never divides by a track width and so is valid even for logs whose build
    constants are unknown. Where the log does declare its build config, the
    message also compares the observed yaw gap with the wheel-tracking
    contribution. Opposite signs rule out wheel shortfall as the sole cause.
    """
    labels = _labels(runs, labels)
    failures = []
    worst = None
    for i, run in enumerate(runs):
        rd = metrics.rotation_deficit(run)
        if not rd.get("n") or abs(rd["commanded_differential_in"]) < 10.0:
            continue
        frac = rd["differential_delivered_fraction"]
        worst = 100 * frac if worst is None else min(worst, 100 * frac)
        if frac < 0.90:
            detail = ""
            if metrics.declared_track_width(run):
                detail = (f"; rotation {rd['achieved_rotation_rad']:+.2f} of "
                          f"{rd['commanded_rotation_rad']:+.2f} rad, "
                          f"wheel-tracking contribution {rd['tracking_loss_rad']:+.2f} rad "
                          f"versus observed gap {rd['deficit_rad']:+.2f} rad "
                          "(opposite signs mean wheel shortfall alone cannot explain yaw)")
            failures.append(
                f"{labels[i]}: wheels delivered {100*frac:.0f}% of the commanded "
                f"turn differential{detail}")
    return _verdict(not failures, f"{name}: wheel differential shortfall: {failures}",
                    f"{worst:.0f}% delivered" if worst is not None else "too little turning",
                    worst, [])


@check("cross_track_error_not_one_sided", "Cross-track not one-sided", "Tracking",
       threshold="not (|bias| > 0.75 in and |bias|/rms > 70%)", unit="in")
def cross_track_error_not_one_sided(name, runs, labels=None):
    """Cross-track error must not sit consistently on one side of the path.

    Magnitude alone (test_cross_track_error_bounded) cannot tell noise from
    bias. If |mean| is most of the RMS, the robot is always on the same side --
    a systematic kinematic or delivery fault, not tracking noise. On a route
    that mostly turns one way, that is the signature of under-rotation.
    """
    labels = _labels(runs, labels)
    failures = []
    worst = None
    measured = "under 100 ticks"
    for i, run in enumerate(runs):
        te = _m(metrics.tracking_errors, run)
        ct = te["cross_track"]
        if ct.get("n", 0) < 100:
            continue
        bias = te["cross_track_bias_in"]
        if math.isnan(bias):
            continue
        if worst is None or abs(bias) > abs(worst):
            worst = bias
            measured = f"bias {bias:+.2f} in of rms {ct['rms']:.2f} in"
        # bias dominating RMS => one-sided. Allow small biases outright.
        if abs(bias) > 0.75 and abs(bias) / ct["rms"] > 0.70:
            failures.append(f"{labels[i]}: bias={bias:+.2f}in of rms={ct['rms']:.2f}in "
                            f"({100*abs(bias)/ct['rms']:.0f}% one-sided)")
    return _verdict(not failures, (
        f"{name}: cross-track error is systematically one-sided: {failures}. "
        "The robot is always off the path in the same direction — check "
        "test_commanded_rotation_is_delivered for under-rotation."), measured, worst, [])


def _reverse_spans(run, label, min_speed_in=0.05, min_cmd=0.5):
    """metrics.reverse_driving's unintended ticks, as spans."""
    hits = []
    for a, b in zip(run.ticks, run.ticks[1:]):
        if a.pose is None or b.pose is None:
            continue
        if a.left_vel_setpoint is None or a.right_vel_setpoint is None:
            continue
        dx, dy = b.pose[0] - a.pose[0], b.pose[1] - a.pose[1]
        if math.hypot(dx, dy) < min_speed_in:
            continue
        cmd = (a.left_vel_setpoint + a.right_vel_setpoint) / 2.0
        if math.isnan(cmd) or abs(cmd) < min_cmd:
            continue
        backwards = abs(metrics._wrap(math.atan2(dy, dx) - a.pose[2])) > math.pi / 2
        if backwards != (cmd < 0):
            hits.append((a.t, b.t))
    return _merge(hits, label, "moving against the command")


@check("no_unintended_reverse_driving", "No unintended reversing", "Odometry",
       threshold="<= 2% of moving ticks opposite the command", unit="%")
def no_unintended_reverse_driving(name, runs, labels=None):
    """The robot should not move opposite its commanded direction on more
    than 2% of moving ticks (wheel slip, collisions, or sign errors)."""
    labels = _labels(runs, labels)
    failures = []
    spans = []
    worst = None
    for i, run in enumerate(runs):
        rv = metrics.reverse_driving(run)
        if rv["n"] < 100:
            continue
        worst = max(worst or 0.0, 100 * rv["unintended_fraction"])
        if rv["unintended_fraction"] > 0.02:
            failures.append(f"{labels[i]}: {100*rv['unintended_fraction']:.1f}% "
                            f"({rv['unintended_count']}/{rv['n']})")
            spans += _reverse_spans(run, labels[i])
    return _verdict(not failures, f"{name}: unintended reverse driving: {failures}",
                    f"{worst:.1f}%" if worst is not None else "under 100 moving ticks",
                    worst, spans)


@check("encoder_consistency", "Same-side encoders agree", "Odometry",
       threshold="net divergence <= 1% of travel per side (>= 40 in travelled)", unit="%",
       source="Odometry::getAveragePosition")
def encoder_consistency(name, runs, labels=None):
    """Motors on one side are geared to the same wheels, so their encoders
    cannot legitimately travel different distances. Net divergence above 1% of
    that side's travel means one motor slips or reads wrong, and
    Odometry::getAveragePosition averages the bad reading into
    forwardDisplacement.

    Asserted on the *fraction* of travel, not raw ticks: 'Left/Right Positions'
    are absolute untared counts, so raw spread scales with route length and is
    not comparable between a 95 in straight and a 230 in curve route. Healthy
    sides measure 0.00-0.07% across the whole corpus; a bad one measures 2-7%.
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    worst = None
    for i, run in enumerate(runs):
        ed = _m(metrics.encoder_disagreement, run)
        for side in ("left", "right"):
            st = ed[side]
            # <2 live encoders is the expected shape once a motor has been cut
            # out of the average -- nothing to cross-check, so nothing to assert.
            if st.get("n", 0) < 100 or st.get("motors", 0) < 2:
                continue
            # Short/slow runs accumulate too little travel for the ratio to mean
            # anything (square.txt moves ~11 in total).
            if st["travel_in"] < 40.0:
                continue
            checked = True
            worst = max(worst or 0.0, 100 * st["slip_fraction"])
            if st["slip_fraction"] > 0.01:
                failures.append(
                    f"{labels[i]} {side}: {100*st['slip_fraction']:.1f}% of travel "
                    f"({st['net_divergence_ticks']:.0f} ticks = "
                    f"{st['net_divergence_in']:.1f} in over {st['travel_in']:.0f} in, "
                    f"per-motor net {[round(x) for x in st['per_motor_net_ticks']]})")
    if not checked:
        return _skip(f"{name}: no usable multi-motor Left/Right Positions lines")
    return _verdict(not failures, (
        f"{name}: same-side encoder divergence (motors on one side are geared "
        f"together and cannot really travel different distances): {failures}"),
        f"{worst:.2f}% of travel (worse side)", worst, [])


@check("encoder_columns_are_integral", "Encoder counts integral", "Odometry",
       threshold="0 non-integral Left/Right Positions samples",
       source="src/navigation/odometry.cpp:96-99 (out-of-bounds get_position_all read)")
def encoder_columns_are_integral(name, runs, labels=None):
    """Encoder counts are whole numbers. Fractional values in the logged
    'Left/Right Positions' columns are memory garbage, not readings.

    Odometry::update logs get_position_all()[0], [1] and [2] but the drivetrain
    has two motors per side (main.cpp), so [2] is an out-of-bounds read on a
    2-element vector. It prints 0.0 most ticks and occasionally whatever float
    was adjacent (-1984.052930, 25.331436). Log only the elements that exist --
    iterate the vector instead of indexing a fixed three.
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    spans = []
    total = 0
    for i, run in enumerate(runs):
        ed = _m(metrics.encoder_disagreement, run)
        for side in ("left", "right"):
            st = ed[side]
            if "corrupt_samples" not in st:
                continue
            checked = True
            total += st["corrupt_samples"]
            if st["corrupt_samples"] > 0:
                failures.append(f"{labels[i]} {side}: {st['corrupt_samples']} non-integral samples")
                attr = f"{side}_positions"
                spans += _tick_spans(run.ticks, lambda tk, attr=attr: any(
                    not math.isnan(v) and not math.isinf(v) and v != int(v)
                    for v in (getattr(tk, attr) or ())), labels[i], f"{side} non-integral")
    if not checked:
        return _skip(f"{name}: no Left/Right Positions lines in this log")
    return _verdict(not failures, (
        f"{name}: non-integral encoder samples -- out-of-bounds read at "
        f"odometry.cpp:96-99: {failures}"), f"{total} non-integral samples", float(total), spans)


@check("tracking_wheels_read_every_tick", "Tracking wheels every tick", "Tracking wheels",
       threshold="0 ticks of vertical or lateral fallback",
       source="rotation sensor ports in src/main.cpp and the wiring (Odometry::update)")
def tracking_wheels_read_every_tick(name, runs, labels=None):
    """Both tracking wheels must be usable on every tick of a run.

    When one is not (sensor unplugged, PROS_ERR, or a delta no drivetrain can make),
    Odometry::update silently substitutes the drive encoders for the vertical wheel or
    "no sideslip" for the lateral one, and the pose quietly loses what the wheels were
    added for. The first tick of each outage also logs a WARNING naming the wheel.
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    spans = []
    worst = 0
    for i, run in enumerate(runs):
        tw = _m(metrics.tracking_wheel_agreement, run)
        if not tw["ticks"]:
            continue
        checked = True
        worst = max(worst, tw["vertical_fallback"], tw["lateral_fallback"])
        if tw["vertical_fallback"] or tw["lateral_fallback"]:
            failures.append(f"{labels[i]}: vertical {tw['vertical_fallback']}, lateral "
                            f"{tw['lateral_fallback']} of {tw['ticks']} ticks")
            spans += _tick_spans(run.ticks, lambda tk: bool(tk.tracking_wheel) and (
                tk.tracking_wheel.get("vok") != 1 or tk.tracking_wheel.get("lok") != 1),
                labels[i], "tracking-wheel fallback")
    if not checked:
        return _skip(f"{name}: no TRACKWHEEL lines (pre-tracking-wheel firmware)")
    return _verdict(not failures, (
        f"{name}: odometry fell back from the tracking wheels (check the rotation "
        f"sensor ports in main.cpp and the wiring): {failures}"),
        f"{worst} fallback ticks", float(worst), spans)


@check("vertical_tracking_wheel_direction", "Vertical wheel direction",
       "Tracking wheels", threshold="sum(dvert * ddrive) >= 0",
       source="vertical_encoder's port sign in src/main.cpp")
def vertical_tracking_wheel_direction(name, runs, labels=None):
    """The vertical tracking wheel must count the same way as the drive.

    A reversed rotation sensor (wrong sign on its port in main.cpp) makes the pose run
    backwards while the robot drives forwards. Its per-tick delta then anti-correlates
    with the drive-encoder delta, which no amount of slip can cause.
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    measured = ""
    for i, run in enumerate(runs):
        tw = _m(metrics.tracking_wheel_agreement, run)
        if tw.get("n", 0) < 100 or tw["wheel_travel_in"] < 10.0:
            continue
        checked = True
        measured = f"wheel {tw['wheel_net_in']:+.1f} in vs drive {tw['drive_net_in']:+.1f} in"
        if tw["direction_dot"] < 0:
            failures.append(f"{labels[i]}: wheel net {tw['wheel_net_in']:+.1f} in vs "
                            f"drive net {tw['drive_net_in']:+.1f} in")
    if not checked:
        return _skip(f"{name}: no usable TRACKWHEEL lines")
    return _verdict(not failures, (
        f"{name}: vertical tracking wheel counts opposite to the drive -- negate "
        f"vertical_encoder's port in main.cpp: {failures}"), measured, None, [])


@check("drive_slip_against_tracking_wheel", "Drive vs vertical wheel",
       "Tracking wheels", threshold="|drive - wheel| <= 5% of wheel travel (>= 40 in)", unit="%",
       source="Config::VERTICAL_TRACKING_WHEEL_DIAMETER / WHEEL_DIAMETER (include/config.hpp)")
def drive_slip_against_tracking_wheel(name, runs, labels=None):
    """Drive encoders should agree with the vertical tracking wheel within 5% of travel.

    The tracking wheel is unpowered and on the centre line, so it measures what the
    chassis travelled. A larger gap is drive-wheel slip, or a diameter that has not
    been calibrated: push-test Config::VERTICAL_TRACKING_WHEEL_DIAMETER (and check
    Config::WHEEL_DIAMETER) before reading it as slip. Odometry no longer integrates
    the drive encoders, so a failure here is a control (feedforward/velocity) concern,
    not a pose error.
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    worst = None
    for i, run in enumerate(runs):
        tw = _m(metrics.tracking_wheel_agreement, run)
        if tw.get("n", 0) < 100 or tw["wheel_travel_in"] < 40.0:
            continue
        checked = True
        worst = max(worst or 0.0, 100 * tw["slip_fraction"])
        if tw["slip_fraction"] > 0.05:
            failures.append(f"{labels[i]}: {100*tw['slip_fraction']:.1f}% (drive "
                            f"{tw['drive_net_in']:+.1f} in vs wheel {tw['wheel_net_in']:+.1f} in "
                            f"over {tw['wheel_travel_in']:.0f} in)")
    if not checked:
        return _skip(f"{name}: no TRACKWHEEL runs with enough travel")
    return _verdict(not failures, f"{name}: drive encoders vs vertical tracking wheel: {failures}",
                    f"{worst:.1f}% gap", worst, [])


@check("pose_follows_vertical_wheel", "Pose keeps wheel travel",
       "Tracking wheels", threshold="|pose forward - wheel| <= 5% (>= 40 in rolled)", unit="%",
       source="Config::TRACKING_WHEEL_MAX_STALE_TICKS (odometry.cpp); sensor data rate (main.cpp initialize)")
def pose_follows_vertical_wheel(name, runs, labels=None):
    """Odometry's forward travel should match what the vertical wheel rolled within 5%.

    The wheel's absolute reading counts every inch it rolled, including deltas
    Odometry::update rejected as implausible. When the gate drops real travel the pose
    falls behind, RAMSETE chases the goal, and the robot overshoots on the field: boot
    989 integrated 68.8 in of 114.9 in rolled and drove 116 in of a 96 in route. Check
    the tracking-wheel gate (Config::TRACKING_WHEEL_MAX_STALE_TICKS, odometry.cpp) and
    the rotation sensors' data rate (main.cpp initialize).
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    worst = None
    for i, run in enumerate(runs):
        tw = _m(metrics.tracking_wheel_agreement, run)
        wheel = tw.get("wheel_abs_net_in", 0.0)
        if abs(wheel) < 40.0:
            continue
        checked = True
        gap = abs(tw["pose_forward_in"] - wheel) / abs(wheel)
        worst = max(worst or 0.0, 100 * gap)
        if gap > 0.05:
            failures.append(f"{labels[i]}: pose {tw['pose_forward_in']:+.1f} in vs wheel "
                            f"{wheel:+.1f} in ({100*gap:.0f}%)")
    if not checked:
        return _skip(f"{name}: no TRACKWHEEL runs with 40 in of vertical travel")
    return _verdict(not failures, f"{name}: odometry lost vertical-wheel travel: {failures}",
                    f"{worst:.1f}% gap", worst, [])


@check("tracking_wheel_offsets_match_config", "Wheel offsets match config",
       "Spins", threshold="fitted offsets within 0.25 in (spins of >= 2 revolutions)", unit="in",
       source="Config::LATERAL_WHEEL_OFFSET / VERTICAL_WHEEL_OFFSET (include/config.hpp)")
def tracking_wheel_offsets_match_config(name, runs, labels=None):
    """Spins must show the tracking wheels where config.hpp says they sit, within 0.25 in.

    In a pure spin each wheel rolls only by its offset from the pivot times the angle
    turned (metrics.tracking_wheel_offsets), so the spin routes (suite spin_w*) measure
    Config::LATERAL_WHEEL_OFFSET and VERTICAL_WHEEL_OFFSET directly. A mismatch makes
    every turn leak into the pose as fake translation. The pivot is where the drive
    actually turns about, so the offsets move when the traction wheels do: re-measure
    after a traction change, and move the distance-sensor offsets in main.cpp with them.
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    spans = []
    worst = None
    for i, run in enumerate(runs):
        off = _m(metrics.tracking_wheel_offsets, run)
        if "lateral_offset_in" not in off or off["radians"] < 4 * math.pi:
            continue
        checked = True
        bad = False
        # The robot that drove the run: robot4's TRACKWHEEL is already the tracking
        # centre's motion, so its declared offsets are 0 and a fitted one is the pods'
        # spin offset (Config::*_POD_SPIN_OFFSET) being wrong
        robot = profile(run.robot)
        for key, declared, const in (("lateral_offset_in", robot.lateral_wheel_offset, "LATERAL_WHEEL_OFFSET"),
                                     ("vertical_offset_in", robot.vertical_wheel_offset, "VERTICAL_WHEEL_OFFSET")):
            worst = max(worst or 0.0, abs(off[key] - declared))
            if abs(off[key] - declared) > 0.25:
                bad = True
                failures.append(f"{labels[i]}: measured {const} {off[key]:+.2f} in vs config {declared:+.2f}")
        if bad:
            spans += _spin_spans(run, labels[i])
    if not checked:
        return _skip(f"{name}: no tracking-wheel spin with 2 revolutions")
    return _verdict(not failures, f"{name}: tracking-wheel offsets (include/config.hpp): {failures}",
                    f"off by up to {worst:.2f} in", worst, spans)


@check("spin_pivot_same_both_ways", "Spin pivot same both ways", "Spins",
       threshold="CCW and CW offsets within 0.3 in", unit="in",
       source="traction / scrub (compare double vs single traction, tests/traction_ab.py)")
def spin_pivot_same_both_ways(name, runs, labels=None):
    """The offsets fitted from CCW and CW spins should agree within 0.3 in.

    If they do not, the robot is not turning about a fixed point: scrub walks the pivot
    one way per direction, and no single offset in config.hpp can be right for both.
    Compare double vs single traction on this (tests/traction_ab.py).
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    spans = []
    worst = None
    for i, run in enumerate(runs):
        off = _m(metrics.tracking_wheel_offsets, run)
        if "lateral_ccw_in" not in off or off["radians"] < 4 * math.pi:
            continue
        checked = True
        bad = False
        for axis in ("lateral", "vertical"):
            gap = off[f"{axis}_ccw_in"] - off[f"{axis}_cw_in"]
            worst = max(worst or 0.0, abs(gap))
            if abs(gap) > 0.3:
                bad = True
                failures.append(f"{labels[i]} {axis}: CCW {off[f'{axis}_ccw_in']:+.2f} vs CW "
                                f"{off[f'{axis}_cw_in']:+.2f} in")
        if bad:
            spans += _spin_spans(run, labels[i])
    if not checked:
        return _skip(f"{name}: no tracking-wheel spin with 2 revolutions")
    return _verdict(not failures, f"{name}: spin pivot differs by direction: {failures}",
                    f"CCW-CW gap {worst:.2f} in", worst, spans)


@check("spin_commands_no_creep", "No creep in spins", "Spins",
       threshold="|RAMSETE v| <= 0.2 in per radian turned", unit="in/rad",
       source="LATERAL_WHEEL_OFFSET (include/config.hpp)")
def spin_commands_no_creep(name, runs, labels=None):
    """RAMSETE should command no forward speed while the plan spins in place.

    It does when the pose believes the robot moves sideways during the turn, which a
    wrong Config::LATERAL_WHEEL_OFFSET produces (metrics.spin_creep): the robot then
    walks forward or back through every spin, and through every turn on a route.
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    spans = []
    worst = None
    for i, run in enumerate(runs):
        cr = metrics.spin_creep(run)
        if not cr:
            continue
        checked = True
        if worst is None or abs(cr["creep_in_per_rad"]) > abs(worst):
            worst = cr["creep_in_per_rad"]
        if abs(cr["creep_in_per_rad"]) > 0.2:
            failures.append(f"{labels[i]}: {cr['creep_in_per_rad']:+.2f} in per radian")
            spans += _spin_spans(run, labels[i])
    if not checked:
        return _skip(f"{name}: no spin in place")
    return _verdict(not failures, (
        f"{name}: RAMSETE drives during spins -- check LATERAL_WHEEL_OFFSET "
        f"(include/config.hpp) against metrics.tracking_wheel_offsets: {failures}"),
        f"{worst:+.2f} in/rad", worst, spans)


@check("spin_delivers_planned_rate", "Spin rate as planned", "Spins",
       threshold="plateau rate within 10% of plan (unsaturated spins)", unit="x",
       source="Config::KS_ANGULAR / KV_ANGULAR (DrivetrainController)")
def spin_delivers_planned_rate(name, runs, labels=None):
    """On the plateau of an unsaturated spin the robot should turn within 10% of plan.

    The turn feedforward (Config::KS_ANGULAR / KV_ANGULAR, DrivetrainController) has to
    pay the scrub; when it falls short the spin lags the plan and the follower starts
    the next segment behind in heading. spin_max is planned past the robot's limit on
    purpose and is skipped by its saturation.
    """
    labels = _labels(runs, labels)
    checked = False
    failures = []
    spans = []
    worst = None
    for i, run in enumerate(runs):
        sc = metrics.spin_scrub(run)
        if "delivered_ratio" not in sc or sc["plateau_n"] < 50 or sc["saturated_fraction"] > 0.3:
            continue
        checked = True
        if worst is None or abs(sc["delivered_ratio"] - 1) > abs(worst - 1):
            worst = sc["delivered_ratio"]
        if abs(sc["delivered_ratio"] - 1.0) > 0.10:
            failures.append(f"{labels[i]}: {sc['rate_mean']:.2f} rad/s for {sc['plan_rate_mean']:.2f} planned "
                            f"(extra turn voltage {sc['scrub_v']:.1f})")
            spans += _spin_spans(run, labels[i])
    if not checked:
        return _skip(f"{name}: no unsaturated spin plateau")
    return _verdict(not failures, f"{name}: spin rate vs plan: {failures}",
                    f"{worst:.2f}x planned rate", worst, spans)


@check("distance_integral_drift_bounded", "Distance drift bounded", "Feedforward",
       threshold="|measured - commanded| <= 12% of travel per side (>= 100 in)", unit="%",
       source="kS/kV in DrivetrainController (kI=0)")
def distance_integral_drift_bounded(name, runs, labels=None):
    """Net delivered distance should stay within 12% of commanded distance
    per side (∫actual dt vs ∫setpoint dt). Persistent drift means the
    feedforward (kS/kV in DrivetrainController) is mis-calibrated with no
    integral term (kI=0) to absorb it."""
    labels = _labels(runs, labels)
    failures = []
    worst = None
    for i, run in enumerate(runs):
        di = metrics.distance_integral_drift(run)
        if not di.get("n"):
            continue
        for side in ("left", "right"):
            travel = di[f"{side}_travel_in"]
            if travel < 100:
                continue
            rel = abs(di[f"{side}_drift_in"]) / travel
            worst = max(worst or 0.0, 100 * rel)
            if rel > 0.12:
                failures.append(f"{labels[i]} {side}: {100*rel:.0f}% "
                                f"({di[f'{side}_drift_in']:+.1f}in of {travel:.0f}in)")
    return _verdict(not failures, f"{name}: cumulative distance drift: {failures}",
                    f"{worst:.1f}% (worse side)" if worst is not None else "under 100 in travelled",
                    worst, [])


@check("mp_ramsete_agreement", "RAMSETE near MP", "Tracking",
       threshold="rms |RAMSETE - MP| < 2 in/s linear and < 0.5 rad/s angular", unit="in/s")
def mp_ramsete_agreement(name, runs, labels=None):
    """RAMSETE output should stay close to the MP reference when tracking is
    healthy (rms divergence < 2 in/s linear, < 0.5 rad/s angular). Sustained
    divergence = the controller constantly fighting the pose estimate.
    Requires MP/Ramsete Output lines (square/init-style logs)."""
    labels = _labels(runs, labels)
    checked = False
    failures = []
    spans = []
    worst = None
    measured = ""
    for i, run in enumerate(runs):
        d = metrics.mp_ramsete_divergence(run)
        if d["linear"].get("n", 0) < 100:
            continue
        checked = True
        if worst is None or d["linear"]["rms"] > worst:
            worst = d["linear"]["rms"]
            measured = f"v rms {d['linear']['rms']:.2f} in/s, w rms {d['angular']['rms']:.2f} rad/s"
        if d["linear"]["rms"] > 2.0 or d["angular"]["rms"] > 0.5:
            failures.append(f"{labels[i]}: v_rms={d['linear']['rms']:.2f}in/s "
                            f"w_rms={d['angular']['rms']:.2f}rad/s")
            spans += _tick_spans(run.ticks, lambda tk: _fin(tk.ramsete_v, tk.mp_v, tk.ramsete_w, tk.mp_w)
                                 and (abs(tk.ramsete_v - tk.mp_v) > 2.0
                                      or abs(tk.ramsete_w - tk.mp_w) > 0.5),
                                 labels[i], "RAMSETE far from MP", gap=0.1)
    if not checked:
        return _skip(f"{name}: no MP/Ramsete Output lines in this log")
    return _verdict(not failures, f"{name}: RAMSETE diverges from MP reference: {failures}",
                    measured, worst, spans)


def _regime_spans(runs, labels, regime, straight_min_v=20.0, turn_min_w=8.0):
    """metrics.motion_regimes' classification, as spans of one regime."""
    spans = []
    for run, lab in zip(runs, labels):
        def is_regime(tk):
            pairs = metrics._wheel_pairs(tk)
            if pairs is None:
                return False
            v = (pairs[0][0] + pairs[1][0]) / 2.0
            w = (pairs[1][0] - pairs[0][0]) / 2.0
            if abs(v) > straight_min_v and abs(w) < 0.15 * abs(v):
                return regime == "straight"
            if abs(w) > turn_min_w and abs(v) < 0.3 * abs(w):
                return regime == "turn"
            return False
        spans += _tick_spans(run.ticks, is_regime, lab, f"{regime} in place" if regime == "turn"
                             else regime, gap=0.1)
    return spans


@check("turning_gain_matches_straight_gain", "Turn gain vs straight", "Feedforward",
       threshold="turn-in-place gain >= 85% of straight gain", unit="x",
       source="kS/kV/kA (include/config.hpp:17-19), DrivetrainController")
def turning_gain_matches_straight_gain(name, runs, labels=None):
    """Delivered/commanded wheel speed during in-place turns should be
    within 15% of the straight-line value.

    A larger gap is turning scrub the shared feedforward cannot represent:
    kS/kV/kA (config.hpp:17-19) are fitted to straight driving and applied
    per wheel, so turns are systematically under-driven even with P feedback
    helping. Fix: separate angular feedforward constants superposed in wheel
    space, and/or heading-rate feedback from the IMU gyro.
    """
    labels = _labels(runs, labels)
    mr = metrics.motion_regimes(runs)
    if mr["turn"]["n"] < 100 or mr["straight"]["n"] < 200:
        return _skip(f"{name}: not enough in-place-turn data")
    ratio = mr["turn_to_straight_ratio"]
    sd_t = mr["turn"].get("heading_err_sd_rad")
    sd_s = mr["straight"].get("heading_err_sd_rad")
    ok = ratio >= 0.85
    return _verdict(ok, (
        f"{name}: wheel gain {mr['turn']['gain']:.2f} turning in place vs "
        f"{mr['straight']['gain']:.2f} straight (ratio {ratio:.2f}) — the "
        f"drivetrain delivers only {100 * mr['turn']['gain']:.0f}% of the "
        "commanded wheel speed while turning. Heading-error spread: "
        f"{math.degrees(sd_t) if sd_t else float('nan'):.1f} deg turning vs "
        f"{math.degrees(sd_s) if sd_s else float('nan'):.1f} deg straight."),
        f"ratio {ratio:.2f} ({mr['turn']['gain']:.2f} turning, {mr['straight']['gain']:.2f} straight)",
        ratio, [] if ok else _regime_spans(runs, labels, "turn"))


@check("steady_state_velocity_gain_near_unity", "Steady-state gain near 1", "Feedforward",
       threshold="settled measured/setpoint within 0.97-1.03 per side", unit="x",
       source="KV (include/config.hpp:18)")
def steady_state_velocity_gain_near_unity(name, runs, labels=None):
    """On settled, feasible cruise stretches, measured wheel speed should
    match the setpoint within 3%.

    The residual after feedback settles isolates feedforward calibration:
    gain < 0.97 means Config::KV under-delivers and kP carries the
    difference (with kI = 0 nothing removes it). Raise kV by ~1/gain.
    """
    ss = _m(metrics.steady_state_gain, runs[0]) if len(runs) == 1 else metrics.steady_state_gain(runs)
    if ss["left"]["n"] < 100 and ss["right"]["n"] < 100:
        return _skip(f"{name}: no settled cruise stretches")
    failures = []
    gains = []
    for side in ("left", "right"):
        st = ss[side]
        if st["n"] >= 100:
            gains.append(f"{side[0].upper()} {st['gain']:.3f}")
        if st["n"] >= 100 and not 0.97 <= st["gain"] <= 1.03:
            failures.append(f"{side}: gain={st['gain']:.3f} (n={st['n']})")
    worst = max((ss[s]["gain"] for s in ("left", "right") if ss[s]["n"] >= 100),
                key=lambda g: abs(g - 1.0))
    return _verdict(not failures, (
        f"{name}: steady-state velocity gain off unity: {failures}. "
        "KV (config.hpp:18) is mis-calibrated for the drivetrain."), ", ".join(gains), worst, [])


@check("drivetrain_sides_symmetric", "Drivetrain sides symmetric", "Feedforward",
       threshold="left/right settled gains within 3%", unit="%",
       source="mechanical: a failing motor or friction on one side")
def drivetrain_sides_symmetric(name, runs, labels=None):
    """Left and right steady-state gains should agree within 3%.

    A larger gap is mechanical (failing motor, friction), not tuning — the
    state-competition logs showed the right side at 0.92 vs left 0.97 all
    event with nobody noticing. Worth a pre-match open-loop health check.
    """
    ss = _m(metrics.steady_state_gain, runs[0]) if len(runs) == 1 else metrics.steady_state_gain(runs)
    # 25, not 100: a short (~3 s) run yields only a few dozen settled ticks on
    # the inside wheel, so a threshold of 100 skipped this check entirely on
    # exactly the logs where a weak side matters. A median over 25 is stable.
    if ss["left"]["n"] < 25 or ss["right"]["n"] < 25:
        return _skip(f"{name}: not enough settled data on both sides")
    return _verdict(ss["asymmetry"] <= 0.03, (
        f"{name}: side asymmetry {100 * ss['asymmetry']:.1f}% "
        f"(L={ss['left']['gain']:.3f} n={ss['left']['n']}, "
        f"R={ss['right']['gain']:.3f} n={ss['right']['n']})."),
        f"{100 * ss['asymmetry']:.1f}% (L {ss['left']['gain']:.3f}, R {ss['right']['gain']:.3f})",
        100 * ss["asymmetry"], [])


@check("wheel_setpoints_feasible", "Wheel setpoints feasible", "Saturation",
       threshold="<= 0.5% of setpoints above Config::MAX_WHEEL_VELOCITY", unit="%",
       source="RamseteController::calculate_wheel_velocities (wheel-space desaturation)")
def wheel_setpoints_feasible(name, runs, labels=None):
    """Commanded wheel speeds must stay within Config::MAX_WHEEL_VELOCITY -- what
    the drivetrain can actually hold under load (~85% of free speed).

    The bar is deliberately below free speed. A setpoint the motors can only reach
    by pinning the voltage at ±127 leaves the feedback term zero authority exactly
    when the robot is off-path and needs it, and a saturated wheel is open-loop.
    (The old threshold was a hardcoded 74 in/s -- above this drivetrain's no-load
    ceiling -- so nothing could ever fail it.)

    RamseteController::calculate_wheel_velocities now desaturates to this budget,
    so a log recorded after that change should not be able to fail this test. If it
    does, either the desaturation is not running (check the maxWheelVel field in the
    log's "Build config:" line) or the budget is set above what the motors deliver.
    Pre-desaturation logs fail here by design -- that is the bug being fixed.
    """
    labels = _labels(runs, labels)
    sf = metrics.setpoint_feasibility(runs)
    if sf["n"] < 200:
        return _skip(f"{name}: too little setpoint data")
    ok = sf["infeasible_fraction"] <= 0.005
    spans = []
    if not ok:
        cap = sf["vmax_in_s"] * (1 + metrics._SETPOINT_REL_TOL)
        for run, lab in zip(runs, labels):
            spans += _tick_spans(run.ticks, lambda tk: any(
                sp is not None and not math.isnan(sp) and abs(sp) > cap
                for sp in (tk.left_vel_setpoint, tk.right_vel_setpoint)), lab, "infeasible setpoint")
    return _verdict(ok, (
        f"{name}: {100 * sf['infeasible_fraction']:.1f}% of wheel setpoints "
        f"exceed the usable {sf['vmax_in_s']:.0f} in/s (worst "
        f"{sf['max_setpoint_in_s']:.0f} in/s; free speed "
        f"{sf['free_speed_in_s']:.0f} in/s). Wheel-space desaturation in "
        "RamseteController::calculate_wheel_velocities should make this impossible."),
        f"{100 * sf['infeasible_fraction']:.1f}% over {sf['vmax_in_s']:.0f} in/s "
        f"(worst {sf['max_setpoint_in_s']:.0f})", 100 * sf["infeasible_fraction"], spans)


@check("saturation_cost_bounded", "Saturation cost bounded", "Saturation",
       threshold="mean |velocity error| <= 8 in/s on saturated ticks", unit="in/s")
def saturation_cost_bounded(name, runs, labels=None):
    """Mean |velocity error| on saturated ticks should stay under 8 in/s.

    Saturated ticks are effectively open-loop; a large gap vs unsaturated
    ticks means the controller regularly demands more than the drivetrain
    can deliver (see test_wheel_setpoints_feasible) instead of saturating
    only during brief transients.
    """
    labels = _labels(runs, labels)
    sc = metrics.saturation_cost(runs)
    if sc["saturated"].get("n", 0) < 30:
        return _skip(f"{name}: too few saturated ticks to compare")
    ok = sc["saturated"]["mean"] <= 8.0
    spans = []
    if not ok:
        for run, lab in zip(runs, labels):
            spans += _tick_spans(run.ticks, lambda tk: tk.voltage_left is not None and (
                abs(tk.voltage_left) >= metrics.VOLTAGE_LIMIT
                or abs(tk.voltage_right) >= metrics.VOLTAGE_LIMIT), lab, "saturated")
    return _verdict(ok, (
        f"{name}: mean |vel err| {sc['saturated']['mean']:.1f} in/s while "
        f"saturated vs {sc['unsaturated'].get('mean', float('nan')):.1f} "
        f"unsaturated ({sc['mean_ratio']:.1f}x)."),
        f"{sc['saturated']['mean']:.1f} in/s saturated vs "
        f"{sc['unsaturated'].get('mean', float('nan')):.1f} unsaturated",
        sc["saturated"]["mean"], spans)


@check("distance_resets_are_small_corrections", "Resets are small",
       "Resets", threshold="every reset jump < 6 in", unit="in")
def distance_resets_are_small_corrections(name, runs, labels=None):
    """A distance-sensor reset should be a small correction (< 6 in).

    Large jumps mean odometry had already drifted badly, and the jump
    itself destabilizes RAMSETE (sudden huge error -> aggressive response).
    """
    labels = _labels(runs, labels)
    worst = 0.0
    big = []
    spans = []
    for i, run in enumerate(runs):
        pj = _m(metrics.pose_jumps, run)
        if pj["reset_jump_max_in"] > worst:
            worst = pj["reset_jump_max_in"]
        big += [f"{labels[i]}@t={t:.2f}s d={d:.1f}in" for t, d in pj["reset_jumps"] if d > 6.0]
        spans += [Span(t, t + 0.01, labels[i], f"reset moved {d:.1f} in")
                  for t, d in pj["reset_jumps"] if d > 6.0]
    return _verdict(not big, (
        f"{name}: distance resets moved the pose estimate by up to "
        f"{worst:.1f} in: {big[:5]}. Odometry drift between resets is large."),
        f"largest {worst:.1f} in", worst, spans)


@check("offline_wall_math_matches_firmware", "Wall math = firmware",
       "Resets", threshold="offline correction within 0.25 in of the logged one", unit="in",
       source="metrics.wall_estimate vs src/navigation/distance_reset_odometry.cpp")
def offline_wall_math_matches_firmware(name, runs, labels=None):
    """metrics.wall_estimate must reproduce every correction the firmware logged.

    The walls plot and the stop report only mean anything if the offline geometry
    (sensor offsets parsed from main.cpp, wall position from config.hpp, the beam /
    wall snapping) is the firmware's. A mismatch means one side changed: re-sync
    wall_estimate with src/navigation/distance_reset_odometry.cpp, or the offsets.
    Needs the per-tick DISTREAD line to tell which sensor made each reset.
    """
    labels = _labels(runs, labels)
    rows = [(i, a) for i, run in enumerate(runs) for a in metrics.reset_agreement(run)]
    if not rows:
        return _skip(f"{name}: no resets with DISTREAD data")
    bad = [f"{labels[i]}@t={a['t'] % 60:.2f}s {a['sensor']} {a['axis']}: logged {a['logged_in']:+.2f} "
           f"offline {a['offline_in']:+.2f}" for i, a in rows if abs(a["diff_in"]) > 0.25]
    spans = [Span(a["t"], a["t"] + 0.01, labels[i], f"{a['sensor']} {a['axis']} off by "
                  f"{a['diff_in']:+.2f} in") for i, a in rows if abs(a["diff_in"]) > 0.25]
    worst = max(abs(a["diff_in"]) for _, a in rows)
    return _verdict(not bad, f"{name}: offline wall math disagrees with the firmware: {bad[:5]}",
                    f"{len(bad)} of {len(rows)} resets off, worst {worst:.2f} in", worst, spans)


# ---------------------------------------------------------------- DRIVECTL / raw IMU
# Firmware from 2026-11-11. Consistency checks on what the firmware logs about itself:
# each skips when the stream is absent, so every older log skips them.

_NO_DRIVECTL = "{name}: no DRIVECTL lines (firmware before 2026-11-11)"


@check("drivectl_terms_add_up", "Controller terms add up", "Pipeline",
       threshold=f"|ff + fb -/+ aff - dem| <= {metrics.DRIVECTL_SUM_TOL:.2f} (print rounding)",
       source="DRIVECTL in src/hardware/robot.cpp (Robot::processTrajectory) and "
              "DrivetrainController::Terms (src/controllers/drivetrain_controller.cpp)")
def drivectl_terms_add_up(name, runs, labels=None):
    """The logged feedforward, feedback and scrub terms must sum to the logged demand.

    DrivetrainController builds the demand as ff + fb - aff (left) and ff + fb + aff
    (right) and lastTerms() records each piece, so the only slack is the "%.2f" print of
    four numbers. A residual beyond that means the DRIVECTL line and the controller have
    drifted apart (a term added to the controller and not to Terms, a sign flipped in
    the log line), and every plot of the split is then wrong.
    """
    labels = _labels(runs, labels)
    checked = False
    bad, spans = [], []
    worst = 0.0
    for run, lab in zip(runs, labels):
        c = _m(metrics.drivectl_consistency, run)
        if not c["n"]:
            continue
        checked = True
        worst = max(worst, c["worst_sum"])
        if c["sum_bad"]:
            bad.append(f"{lab}: {len(c['sum_bad'])} of {c['n']} ticks, worst {c['worst_sum']:.3f}")
            spans += _merge([(tk.t, tk.t) for tk in c["sum_bad"]], lab, "terms do not add up")
    if not checked:
        return _skip(_NO_DRIVECTL.format(name=name))
    return _verdict(not bad, (
        f"{name}: DRIVECTL ff + fb -/+ aff differs from dem beyond print rounding: {bad}. "
        "The log line and DrivetrainController::Terms disagree (src/hardware/robot.cpp "
        "Robot::processTrajectory, src/controllers/drivetrain_controller.cpp)"),
        f"worst residual {worst:.3f}", worst, spans)


@check("drivectl_demand_matches_voltages", "Demand -> Voltages", "Saturation",
       threshold="|desaturate(dem) - Voltages| <= 1 count on every ovr=0 tick", unit="counts",
       source="DrivetrainController::calculateVoltages desaturation "
              "(src/controllers/drivetrain_controller.cpp)")
def drivectl_demand_matches_voltages(name, runs, labels=None):
    """Desaturating the logged demand must give the logged Voltages.

    calculateVoltages keeps the turn first (differential clamped to ±127), clamps the
    forward part into the headroom left, and truncates to int; metrics.desaturate
    restates it. Applied to DRIVECTL's dem it must reproduce the "Voltages:" line within
    one count (dem is printed to 0.01, which can move a truncation across an integer).
    A bigger gap means the desaturation changed without the analysis (or the log line
    reports something other than what was applied). Ticks where m_min_voltage replaced
    the output (ovr=1) are not judged. Also reports how often the demand went over the
    rail, which is the saturation the Voltages line alone cannot show.
    """
    labels = _labels(runs, labels)
    checked = False
    bad, spans = [], []
    worst = 0.0
    over = n = 0
    for run, lab in zip(runs, labels):
        c = _m(metrics.drivectl_consistency, run)
        if not c["n"] or not c["n_volt"]:
            continue
        checked = True
        worst = max(worst, c["worst_volt"])
        over += c["over_rail"]
        n += c["n"]
        if c["volt_bad"]:
            bad.append(f"{lab}: {len(c['volt_bad'])} of {c['n_volt']} ticks, worst "
                       f"{c['worst_volt']:.0f} counts")
            spans += _merge([(tk.t, tk.t) for tk in c["volt_bad"]], lab,
                            "desaturated demand != Voltages")
    if not checked:
        return _skip(_NO_DRIVECTL.format(name=name))
    return _verdict(not bad, (
        f"{name}: the logged Voltages are not the desaturated DRIVECTL demand: {bad}. "
        "metrics.desaturate and DrivetrainController::calculateVoltages "
        "(src/controllers/drivetrain_controller.cpp) disagree"),
        f"worst {worst:.0f} counts; demand over ±127 on {over} of {n} ticks", worst, spans)


@check("sample_index_steps_one_per_tick", "Sample index steps by one", "Timing",
       threshold="index +1 per driving tick, +0 per hold tick, never back; "
                 "hold ticks only inside a logged wait_lift hold",
       source="Robot::followTrajectory sample loop and wait_lift hold (src/hardware/robot.cpp)")
def sample_index_steps_one_per_tick(name, runs, labels=None):
    """The follower must take exactly one trajectory sample per driving tick.

    followTrajectory reads action rows and samples until it consumes one sample per
    10 ms tick, and the wait_lift hold re-drives the held sample (hold=1) without
    consuming one. So the DRIVECTL index steps by 1 between driving ticks, by 0 on a
    hold tick, and never goes back; a hold tick outside a logged "wait_lift: holding"
    ... "done"/"TIMED OUT" window is a hold the log does not explain. A skipped sample
    (step > 1) would put the robot ahead of its own plan; a repeat outside a hold, behind
    it. Odometry-hold ticks log no DRIVECTL line, so they are not judged here.
    """
    labels = _labels(runs, labels)
    checked = False
    bad, spans = [], []
    behind = []
    for run, lab in zip(runs, labels):
        r = _m(metrics.sample_index_report, run)
        if not r["n"]:
            continue
        checked = True
        behind.append(f"{lab} {r['behind_samples']}")
        for key, note in (("backwards", "index went back"), ("bad_steps", "index step != 1/0"),
                          ("stray_holds", "hold tick outside wait_lift")):
            if r[key]:
                bad.append(f"{lab}: {len(r[key])} ticks {note} (first t={r[key][0].t % 60:.2f}s)")
                spans += _merge([(tk.t, tk.t) for tk in r[key]], lab, note)
    if not checked:
        return _skip(_NO_DRIVECTL.format(name=name))
    return _verdict(not bad, (
        f"{name}: the trajectory sample index did not advance one sample per tick: {bad}. "
        "See the sample loop in Robot::followTrajectory (src/hardware/robot.cpp)"),
        "samples behind plan at the end: " + ", ".join(behind), None, spans)


#: Pose heading vs -scale * raw IMU change. Both are printed "%f" (1e-6 rad / deg) and the
#: scale to 6 decimals, so an exact pipeline stays within ~1e-4 rad even after ten
#: revolutions; 1e-3 rad (0.06 deg) leaves room for that and nothing else.
IMU_HEADING_TOL_RAD = 1e-3


@check("raw_imu_matches_pose_heading", "Raw IMU = pose heading", "Odometry",
       threshold=f"|pose heading change + scale * raw IMU change| <= {IMU_HEADING_TOL_RAD} rad",
       unit="rad",
       source="Odometry::update heading integration (src/navigation/odometry.cpp) and "
              "Config::IMU_HEADING_SCALE")
def raw_imu_matches_pose_heading(name, runs, labels=None):
    """The pose heading must be the raw IMU rotation, negated and scaled, and nothing else.

    Odometry::update integrates theta only from the IMU (-delta * IMU_HEADING_SCALE,
    degrees to radians, CCW+) and wall resets keep theta, so over a run the pose
    heading's change equals -scale * the raw rotation's change (TRACKWHEEL imu=) on every
    tick with a good reading, less the gyro bias the run logged (IMUBIAS run rate, firmware
    from 2026-11-11) times the elapsed time. Judged against the run's own Build config
    imuScale (the scale that was flashed). A gap means something else moved the heading (a reset
    that touched theta, a filter) or the scale in the log is not the one in use. Ticks
    whose IMU read failed (imu=nan) are skipped; the odometry holds the heading then.
    """
    labels = _labels(runs, labels)
    checked = False
    bad, spans = [], []
    worst = 0.0
    for run, lab in zip(runs, labels):
        r = _m(metrics.imu_heading_agreement, run)
        if not r["n"]:
            continue
        checked = True
        worst = max(worst, r["worst_rad"])
        if r["worst_rad"] > IMU_HEADING_TOL_RAD:
            bad.append(f"{lab}: {r['worst_rad']:.4f} rad at t={r['worst_t'] % 60:.2f}s "
                       f"(scale {r['scale']:.6f}, turned {r['turned_deg']:.0f} deg)")
            spans += _merge([(t, t) for t, _, _, d in r["series"]
                             if abs(d) > IMU_HEADING_TOL_RAD], lab, "heading != scaled IMU")
    if not checked:
        return _skip(f"{name}: no TRACKWHEEL imu= field (firmware before 2026-11-11)")
    return _verdict(not bad, (
        f"{name}: the pose heading is not the scaled raw IMU rotation: {bad}. Check "
        "Odometry::update (src/navigation/odometry.cpp) and Config::IMU_HEADING_SCALE"),
        f"worst {worst:.5f} rad", worst, spans)


# ================================================================ drive health (per log)

def _samples(sessions):
    return [s for sess in sessions for s in sess.samples]


@check("no_unreadable_channels", "No unreadable motors", "Drive health",
       data="health", threshold='0 "--" readings', source="the motor's smart-port wiring/connector")
def no_unreadable_channels(name, sessions):
    """A "--" reading means PROS could not reach that motor on its smart port.

    Occasional dropouts are a wiring/connector problem, not a logging one, so
    this is an alarm rather than a parser check.
    """
    samples = _samples(sessions)
    bad = [s for s in samples if not math.isfinite(s.temp_c) or not math.isfinite(s.current_ma)]
    if bad:
        ports = sorted({f"{s.label}" for s in bad})
        return _fail(f"{name}: {len(bad)}/{len(samples)} unreadable health readings "
                     f"on {', '.join(ports)} — the motor dropped off the smart port",
                     f"{len(bad)}/{len(samples)} unreadable", float(len(bad)),
                     _merge([(s.t, s.t) for s in bad], None, "unreadable", gap=0.15))
    return _ok(f"0/{len(samples)} unreadable", 0.0)


def _first_violation(name, violations, measured_ok):
    """violations: [(t, message)] in the order the old test asserted; first one decides."""
    if not violations:
        return _ok(measured_ok)
    return _fail(violations[0][1], f"{len(violations)} violation{'s' if len(violations) > 1 else ''}",
                 float(len(violations)), _merge([(t, t) for t, _ in violations], None, "", gap=0.15))


@check("temperature_plausible", "Temperatures plausible", "Drive health", data="health",
       threshold=f"0-{MAX_PLAUSIBLE_TEMP_C:.0f} C", unit="C")
def temperature_plausible(name, sessions):
    """Temperatures must be physical; a wild value means a bad device read."""
    v = [(s.t, f"{name}: {s.label} reported {s.temp_c} C at t={s.t:.3f}")
         for s in _samples(sessions)
         if math.isfinite(s.temp_c) and not 0.0 <= s.temp_c <= MAX_PLAUSIBLE_TEMP_C]
    return _first_violation(name, v, "all plausible")


@check("current_within_plausible_range", "Currents plausible", "Drive health",
       data="health", threshold=f"-1 to {MAX_PLAUSIBLE_MA:.0f} mA", unit="mA")
def current_within_plausible_range(name, sessions):
    """Current must be non-negative and inside what a V5 motor can pull."""
    v = [(s.t, f"{name}: {s.label} drew {s.current_ma} mA at t={s.t:.3f}")
         for s in _samples(sessions)
         if math.isfinite(s.current_ma) and not -1.0 <= s.current_ma <= MAX_PLAUSIBLE_MA]
    return _first_violation(name, v, "all plausible")


@check("efficiency_in_range", "Efficiency in range", "Drive health", data="health",
       threshold="0-100 %", unit="%")
def efficiency_in_range(name, sessions):
    """Efficiency is a percentage. Logs predating the eff= column are skipped."""
    if not any(sess.has_efficiency for sess in sessions):
        return _skip(f"{name}: log predates the eff= column")
    v = [(s.t, f"{name}: {s.label} reported {s.efficiency_pct}% efficiency at t={s.t:.3f}")
         for s in _samples(sessions)
         if s.efficiency_pct is not None and math.isfinite(s.efficiency_pct)
         and not -0.1 <= s.efficiency_pct <= 100.1]
    return _first_violation(name, v, "all in range")


@check("battery_voltage_plausible", "Battery readings plausible", "Battery", data="health",
       threshold="4.0-14.5 V and 0-100 %", unit="V")
def battery_voltage_plausible(name, sessions):
    """Every BATT reading must be a voltage a 7-cell V5 pack can actually hold.

    Logs recorded before the BATT line existed are skipped rather than passed, so
    adding the field cannot silently retro-bless old data.
    """
    if not any(sess.has_battery for sess in sessions):
        return _skip(f"{name}: log predates the BATT line")
    v = []
    for sess in sessions:
        for b in sess.battery:
            if math.isfinite(b.volts) and not 4.0 <= b.volts <= 14.5:
                v.append((b.t, f"{name}: battery read {b.volts:.2f} V at t={b.t:.3f} — "
                               f"outside anything a V5 pack can hold"))
            if math.isfinite(b.capacity_pct) and not -0.1 <= b.capacity_pct <= 100.1:
                v.append((b.t, f"{name}: battery reported {b.capacity_pct}% at t={b.t:.3f}"))
    return _first_violation(name, v, "all plausible")


@check("battery_holds_up_across_session", "Battery holds up", "Battery",
       data="health", threshold="min >= LOW_BATTERY_V and sag <= MAX_SESSION_SAG_V", unit="V",
       source="recharge and re-run (not a code regression)")
def battery_holds_up_across_session(name, sessions):
    """The pack must stay high enough, and steady enough, for the session to mean
    something.

    This is the invariant behind the metric: a feedforward calibrated at 12.5 V
    delivers proportionally less at 11 V, so a run on a drained pack looks like a
    tuning regression when nothing was tuned. A failure here says "recharge and
    re-run", not "the code got worse".
    """
    from .health_parser import LOW_BATTERY_V, MAX_SESSION_SAG_V, battery_health

    if not any(sess.has_battery for sess in sessions):
        return _skip(f"{name}: log predates the BATT line")
    measured = ""
    lowest = None
    for sess in sessions:
        bh = battery_health(sess)
        if bh is None:
            continue
        lowest = bh.min_v if lowest is None else min(lowest, bh.min_v)
        measured = f"min {bh.min_v:.2f} V, sag {bh.sag_v:.2f} V"
        dip = [b.t for b in sess.battery if math.isfinite(b.volts) and b.volts == bh.min_v][:1]
        spans = [Span(t, t, None, f"battery at {bh.min_v:.2f} V") for t in dip]
        if not bh.min_v >= LOW_BATTERY_V:
            return _fail(
                f"{name}: battery fell to {bh.min_v:.2f} V (started {bh.start_v:.2f}, "
                f"{bh.start_pct:.0f}%) — below {LOW_BATTERY_V} V the drivetrain cannot "
                f"deliver the feedforward's volts, so this session is not comparable",
                measured, bh.min_v, spans)
        if not bh.sag_v <= MAX_SESSION_SAG_V:
            return _fail(
                f"{name}: battery sagged {bh.sag_v:.2f} V within the session "
                f"({bh.start_v:.2f} -> {bh.min_v:.2f}) — later runs are not comparable "
                f"to earlier ones", measured, bh.min_v, spans)
    return _ok(measured or "no battery voltages", lowest)


@check("over_temp_flag_agrees_with_temperature", "Over-temp flag consistent",
       "Drive health", data="health", threshold=f"flagged samples >= {OVER_TEMP_MIN_C:.0f} C",
       unit="C", source="field order in Robot::logSideHealth")
def over_temp_flag_agrees_with_temperature(name, sessions):
    """A raised over-temp flag must be backed by a hot reading.

    The two come from separate device fields in the same sample; disagreement
    means the columns drifted out of order in logSideHealth.
    """
    v = [(s.t, f"{name}: {s.label} flagged over-temp at only {s.temp_c} C "
               "(check the field order in Robot::logSideHealth)")
         for s in _samples(sessions)
         if s.over_temp and math.isfinite(s.temp_c) and not s.temp_c >= OVER_TEMP_MIN_C]
    return _first_violation(name, v, "consistent")


@check("partner_currents_balanced", "Partner motors share load", "Drive health", data="health",
       threshold=f"current split <= x{MAX_PARTNER_CURRENT_RATIO} (>= 10 engaged samples)", unit="x",
       source="the lower-draw motor's port, its motor and coupling")
def partner_currents_balanced(name, sessions):
    """While both motors are engaged, the two on a side must share load evenly.

    They are mechanically coupled, so they run at the same speed under the same
    command — the healthy one is a built-in control for the sick one, and no
    baseline run is needed. A sustained split while both are drawing means one
    is weaker than the other: a failing winding, or a coupling letting it slip.
    """
    from .health_parser import all_partner_imbalances

    problems = []
    worst = None
    for sess in sessions:
        for pi in all_partner_imbalances(sess):
            if pi.n_engaged >= 10:
                worst = max(worst or 0.0, pi.current_ratio)
            if pi.n_engaged >= 10 and pi.current_ratio > MAX_PARTNER_CURRENT_RATIO:
                problems.append(
                    f"boot #{sess.index} {pi.side} pair: x{pi.current_ratio:.2f} split over "
                    f"{pi.n_engaged} engaged samples; lower draw = port {pi.worst_port}")
    return _verdict(not problems, (
        f"{name}: drive motors on a side are not sharing load —\n  "
        + "\n  ".join(problems)
        + f"\n  (healthy pairs measure 1.00-1.10; threshold {MAX_PARTNER_CURRENT_RATIO}). "
          "Inspect that port's motor and its coupling."),
        f"worst x{worst:.2f}" if worst is not None else "too few engaged samples", worst, [])


@check("no_motor_cuts_out_under_load", "No motor cuts out", "Drive health",
       data="health", threshold=f"<= {MAX_CUTOUT_FRACTION:.0%} of loaded samples at ~0 mA",
       unit="%", source="swap that motor and its cable")
def no_motor_cuts_out_under_load(name, sessions):
    """No motor may sit at ~0 mA while its coupled partner is pulling.

    Distinct from the sharing ratio above, and the sharper alarm: a motor that
    drives normally but contributes nothing in some regime is failing under a
    specific stress rather than being uniformly weak. In 08012026-9/-10 port 15
    does this in 32-38% of loaded samples, all of them at STALL — where back-EMF
    is zero and current draw peaks — while driving normally the rest of the time.
    That points at the motor cutting out under peak electrical stress (internal
    protection, a marginal connector, or a failing winding), not at wear.
    """
    from .health_parser import all_partner_imbalances

    problems = []
    worst = None
    for sess in sessions:
        for pi in all_partner_imbalances(sess):
            worst = max(worst or 0.0, 100 * pi.cutout_frac)
            if pi.cutout_frac > MAX_CUTOUT_FRACTION:
                problems.append(
                    f"boot #{sess.index} {pi.side} pair: port {pi.cutout_port} at ~0 mA in "
                    f"{pi.cutout_frac * 100:.0f}% of {pi.n} loaded samples while its partner pulled")
    return _verdict(not problems, (
        f"{name}: a drive motor stops contributing under load —\n  "
        + "\n  ".join(problems)
        + f"\n  (healthy pairs stay under {MAX_CUTOUT_FRACTION * 100:.0f}%). Swap that motor "
          "and its cable to confirm which one follows the fault."),
        f"worst {worst:.0f}%" if worst is not None else "no loaded samples", worst, [])


@check("ports_match_wiring", "Logged ports match main.cpp", "Drive health", data="health",
       threshold="every logged port as wired in src/main.cpp", source="MotorGroups in src/main.cpp")
def ports_match_wiring(name, sessions):
    """Logged ports must match the MotorGroups in src/main.cpp.

    Guards the index -> physical motor mapping the whole diagnosis rests on: if
    they disagree, either the robot was rewired without updating main.cpp, or
    the analysis is naming the wrong motor.
    """
    for sess in sessions:
        drive_ports = profile(sess.robot).drive_ports
        for (side, idx), port in sess.ports().items():
            logged = [s.port for s in sess.by_motor(side, idx) if s.port is not None]
            if not logged:
                continue                      # legacy log, no port column
            expected = drive_ports.get(side, [])
            if not (idx < len(expected) and logged[0] == expected[idx]):
                return _fail(f"{name}: {side}{idx} logged port {logged[0]}, but src/main.cpp wires "
                             f"{side} as {expected}", f"{side}{idx} on port {logged[0]}")
    return _ok("as wired")


@check("sampling_period_matches_firmware", "Health sample rate", "Drive health",
       data="health", threshold="median sample gap >= 50 ms", unit="ms",
       source="DRIVE_HEALTH_LOG_MS throttle in Robot::logDriveHealth")
def sampling_period_matches_firmware(name, sessions):
    """Samples must arrive at the throttle rate, not the control-loop rate.

    logDriveHealth self-throttles to Robot::DRIVE_HEALTH_LOG_MS (100 ms). A
    median much below that means the gate broke and the health stream is now
    costing smart-port reads on every 10 ms tick.
    """
    lowest = None
    for sess in sessions:
        for side, idx in sess.motors:
            ts = [s.t for s in sess.by_motor(side, idx)]
            if len(ts) < 10:
                continue
            gaps = [b - a for a, b in zip(ts, ts[1:]) if b > a]
            if not gaps:
                continue
            median_ms = statistics.median(gaps) * 1000.0
            lowest = median_ms if lowest is None else min(lowest, median_ms)
            if not median_ms >= 50.0:
                return _fail(f"{name}: {side}{idx} sampled every {median_ms:.0f} ms — the "
                             "DRIVE_HEALTH_LOG_MS throttle in Robot::logDriveHealth is not holding",
                             f"{median_ms:.0f} ms", median_ms)
    return _ok(f"median {lowest:.0f} ms" if lowest is not None else "too few samples", lowest)


@check("health_timestamps_monotonic_within_session", "Health samples in time order",
       "Drive health", data="health", threshold="time-ordered within a boot",
       test="test_timestamps_monotonic_within_session")
def health_timestamps_monotonic(name, sessions):
    """Samples within one boot must be time-ordered (sane parse/clock)."""
    for sess in sessions:
        for side, idx in sess.motors:
            ts = [s.t for s in sess.by_motor(side, idx)]
            if ts != sorted(ts):
                return _fail(f"{name}: boot #{sess.index} {side}{idx} samples out of time order",
                             "out of order")
    return _ok("ordered")


# ================================================================ lift (per log)

def _lift_ticks(sessions):
    return [tk for s in sessions for tk in s.ticks]


@check("no_nan_in_lift_fields", "No NaN in lift fields", "Lift", data="lift",
       threshold="0 non-finite lift values", source="the angler PID math (Lift)")
def no_nan_in_lift_fields(name, sessions):
    """No NaN/inf should reach the lift log: it means a bad PID computation."""
    bad = 0
    hits = []
    for tk in _lift_ticks(sessions):
        n = 0
        for v in (tk.winch_tgt, tk.winch_act, tk.ang_tgt, tk.ang_set, tk.ang_act,
                  tk.clamp_act):
            if v is not None and not math.isfinite(v):
                n += 1
        if n:
            bad += n
            hits.append((tk.t, tk.t))
    return _verdict(bad == 0, f"{name}: {bad} non-finite lift values (check the angler PID math)",
                    f"{bad} non-finite", float(bad), _merge(hits))


@check("claw_rests_after_its_move", "Claw rests after its move", "Lift", data="lift",
       threshold=f"open: 0 mV once done; closed: <= {CLAW_SQUEEZE_MV} mV", unit="mV",
       source="Lift::apply_end_effector")
def claw_rests_after_its_move(name, sessions):
    """Once a claw move's time is up, the motor must back off (timed claw motor logs).

    An open that is done brakes (mv=0); a close that is done squeezes at no more than
    CLAW_SQUEEZE_MV. Anything else is the claw stalled against its stop at full voltage
    for as long as it sits there, which overheats it. See Lift::apply_end_effector.
    """
    v = []
    for tk in _lift_ticks(sessions):
        if tk.clamp_mv is None or not tk.clamp_done:
            continue
        if tk.clamp_tgt == "OPEN":
            if not tk.clamp_mv == 0:
                v.append((tk.t, f"{name}: claw still driven {tk.clamp_mv} mV after its open finished "
                                "(Lift::apply_end_effector should brake)"))
        elif not abs(tk.clamp_mv) <= CLAW_SQUEEZE_MV:
            v.append((tk.t, f"{name}: closed claw driven {tk.clamp_mv} mV after closing, past "
                            f"CLAW_SQUEEZE_MV={CLAW_SQUEEZE_MV} (Lift::apply_end_effector)"))
    return _first_violation(name, v, "rests")


@check("err_matches_target_minus_actual", "Lift err = tgt - act", "Lift",
       data="lift", threshold="|tgt - act - err| < 0.2", source="Lift::log_debug_state column order")
def err_matches_target_minus_actual(name, sessions):
    """The logged err column must equal target-actual (guards field ordering).

    Both come from Lift::log_debug_state; a mismatch means either a parser bug or the
    log columns drifted out of order. Tolerance covers %.1f rounding.
    """
    v = []
    for tk in _lift_ticks(sessions):
        for tgt, act, err, who in ((tk.winch_tgt, tk.winch_act, tk.winch_err, "winch"),
                                   (tk.ang_tgt, tk.ang_act, tk.ang_err, "angler")):
            if tgt is None:
                continue  # no angler from 2026-10-09
            if not abs((tgt - act) - err) < 0.2:
                v.append((tk.t, f"{name}: {who} err column ({err}) != tgt-act ({tgt - act:.1f})"))
    return _first_violation(name, v, "consistent")


@check("commands_within_voltage_limits", "Lift mV within 12000", "Lift", data="lift",
       threshold=f"|mV| <= {V5_MV_LIMIT}", unit="mV",
       source="Lift::drive / apply_end_effector clamps")
def commands_within_voltage_limits(name, sessions):
    """Every logged motor command must sit inside the V5 +/-12000 mV range."""
    v = []
    for tk in _lift_ticks(sessions):
        for mv, who in ((tk.winch_mv, "winch"), (tk.ang_mv, "angler"),
                        (tk.roller_mv, "roller"), (tk.clamp_mv, "claw")):
            if mv is None:
                continue
            if not abs(mv) <= V5_MV_LIMIT + 1:
                v.append((tk.t, f"{name}: {who} command {mv} mV exceeds the +/-{V5_MV_LIMIT} clamp "
                                "(Lift::drive / apply_end_effector should clamp before move_voltage)"))
    return _first_violation(name, v, "within limits")


@check("winch_respects_lowering_cap", "Winch lowering cap", "Lift", data="lift",
       threshold=f"winch mV >= -{MAX_LOWER_MV}", unit="mV", source="MAX_LOWER_MV in Lift::drive()")
def winch_respects_lowering_cap(name, sessions):
    """Downward winch command is capped at MAX_LOWER_MV in Lift::drive().

    Gravity already helps on the way down, and a winch driven down harder than the
    cascade falls pays out string faster than it is taken up -- that is how the spool
    tangles. A command past the cap means drive() was bypassed.
    """
    v = [(tk.t, f"{name}: winch driven {tk.winch_mv} mV down, past the "
                f"MAX_LOWER_MV={MAX_LOWER_MV} cap in Lift::drive()")
         for tk in _lift_ticks(sessions) if not tk.winch_mv >= -(MAX_LOWER_MV + 1)]
    return _first_violation(name, v, "within the cap")


@check("no_upward_drive_at_height_cap", "Winch height cap", "Lift", data="lift",
       threshold=f"winch mV <= 0 at >= {MAX_HEIGHT_DEG:.0f} deg", source="MAX_HEIGHT_DEG in Lift::drive()")
def no_upward_drive_at_height_cap(name, sessions):
    """Lift::drive() zeroes upward command at or above MAX_HEIGHT_DEG."""
    v = [(tk.t, f"{name}: winch driven {tk.winch_mv} mV up at {tk.winch_act:.1f} deg, "
                f"at/above the MAX_HEIGHT_DEG={MAX_HEIGHT_DEG:.0f} cap")
         for tk in _lift_ticks(sessions) if tk.winch_act >= MAX_HEIGHT_DEG and not tk.winch_mv <= 0]
    return _first_violation(name, v, "never")


@check("winch_not_commanded_without_pto", "Winch only with PTO", "Lift",
       data="lift", threshold=f"<= {2 * SHIFT_TIME_MS} ms of winch command with own=0", unit="ms",
       source="Pto::SHIFT_TIME_MS / Lift::drive()")
def winch_not_commanded_without_pto(name, sessions):
    """A winch command while own=0 goes nowhere, and Lift::drive() says nothing about it.

    Legitimate for up to Pto::SHIFT_TIME_MS while the gears mesh. A longer run means the
    lift is being told to move with the intake holding the motors -- the failure mode
    that looks exactly like a mechanical stall in the prose log.
    """
    first = None
    spans = []
    count = 0
    for s in sessions:
        run_start = None
        failing_since = None
        last_t = None
        for tk in s.ticks:
            if tk.winch_mv != 0 and not tk.own:
                run_start = tk.t if run_start is None else run_start
                held_ms = (tk.t - run_start) * 1000.0
                if not held_ms <= SHIFT_TIME_MS * 2:
                    if first is None:
                        first = (f"{name}: boot #{s.index} commanded the winch {tk.winch_mv} mV for "
                                 f"{held_ms:.0f} ms while the PTO was {tk.pto}/own=0 "
                                 f"(> 2x Pto::SHIFT_TIME_MS={SHIFT_TIME_MS}); "
                                 "the motors never saw it")
                    if failing_since is None:
                        failing_since = run_start
                        count += 1
                last_t = tk.t
            else:
                if failing_since is not None:
                    spans.append(Span(failing_since, last_t, None, "winch commanded, PTO elsewhere"))
                run_start = failing_since = None
        if failing_since is not None:
            spans.append(Span(failing_since, last_t, None, "winch commanded, PTO elsewhere"))
    if first is None:
        return _ok("never past the shift window")
    return _fail(first, f"{count} stretch{'es' if count > 1 else ''}", float(count), spans)


@check("winch_moves_when_driven", "Winch moves when driven", "Lift", data="lift",
       threshold=f">= {WINCH_MIN_DEG_PER_S:.0f} deg/s over full-voltage stretches >= {WINCH_STALL_MS:.0f} ms",
       unit="deg/s", source="Lift::update() HEIGHT_MOVE (no stall check of its own)")
def winch_moves_when_driven(name, sessions):
    """A winch held at full voltage must actually be moving.

    This is the boot-0161 failure: HEIGHT_MOVE pushed MAX_VOLTAGE for 1.8 s and the
    cascade went 204.7 -> 211.3 deg, ~3.6 deg/s against the ~550 deg/s a healthy raise
    manages. Lift::update()'s HEIGHT_MOVE has no stall check of its own, so this is
    where it gets caught. Only full-voltage stretches count, so the slew ramp and the
    gentler HEIGHT_APPROACH_MV / LOADING_CLEAR_MV moves do not trip it.
    """
    v = []
    slowest = None
    for s in sessions:
        run = []
        for tk in s.ticks + [None]:
            driving = tk is not None and tk.own and abs(tk.winch_mv) >= V5_MV_LIMIT
            if driving:
                run.append(tk)
                continue
            if len(run) >= 2:
                span_ms = (run[-1].t - run[0].t) * 1000.0
                moved = abs(run[-1].winch_act - run[0].winch_act)
                if span_ms >= WINCH_STALL_MS:
                    rate = moved / (span_ms / 1000.0)
                    slowest = rate if slowest is None else min(slowest, rate)
                    if not rate >= WINCH_MIN_DEG_PER_S:
                        v.append((run[0].t, run[-1].t, rate, (
                            f"{name}: boot #{s.index} winch stalled -- {run[0].winch_mv} mV "
                            f"for {span_ms:.0f} ms moved {moved:.1f} deg ({rate:.1f} deg/s) "
                            f"in state {run[0].state} at {run[0].winch_act:.1f} deg. "
                            "Something is mechanically jammed, or the claw is hooked.")))
            run = []
    if not v:
        return _ok(f"slowest {slowest:.0f} deg/s" if slowest is not None else "no full-voltage stretch",
                   slowest)
    return _fail(v[0][3], f"{len(v)} stall{'s' if len(v) > 1 else ''}, slowest {min(x[2] for x in v):.1f} deg/s",
                 min(x[2] for x in v), [Span(a, b, None, f"{r:.1f} deg/s") for a, b, r, _ in v])


@check("lift_timestamps_monotonic_within_session", "Lift samples in time order", "Lift",
       data="lift", threshold="time-ordered within a boot",
       test="test_timestamps_monotonic_within_session")
def lift_timestamps_monotonic(name, sessions):
    """Lift samples within one boot must be time-ordered (sane parse/clock)."""
    for s in sessions:
        ts = [tk.t for tk in s.ticks]
        if ts != sorted(ts):
            return _fail(f"{name}: boot #{s.index} lift samples out of time order", "out of order")
    return _ok("ordered")


# ================================================================ roller (per log)

@check("roller_command_reaches_motors", "Roller mV reaches motors", "Roller",
       data="roller", threshold=f"median >= {MIN_APPLIED_FRACTION:.0%} of {FULL_MV} mV", unit="mV",
       source="Intake::update / RollerMech::update ordering")
def roller_command_reaches_motors(name, sessions):
    """A full-voltage roller cycle must show near-full voltage at the motors.

    A low median means something else commanded these motors in the same ticks. The
    known case: Intake::update braking the idle PTO every tick, just before
    RollerMech::update drove it.
    """
    from .roller_parser import steady_speeds

    lowest = None
    for s in sessions:
        sp = steady_speeds(s.ticks).get("ROLLER")
        if sp is None or sp.ticks < MIN_STEADY_TICKS:
            continue
        lowest = sp.motor_mv if lowest is None else min(lowest, sp.motor_mv)
        if not sp.motor_mv >= MIN_APPLIED_FRACTION * FULL_MV:
            return _fail(
                f"{name}: boot #{s.index} roller cycles commanded {FULL_MV} mV but the PTO "
                f"motors measured a median {sp.motor_mv:.0f} mV over {sp.ticks} steady ticks. "
                "Something else is driving the motors in the same tick "
                "(see Intake::update / RollerMech::update ordering).",
                f"median {sp.motor_mv:.0f} mV", sp.motor_mv)
    return _ok(f"median {lowest:.0f} mV" if lowest is not None else "no steady roller cycle", lowest)


@check("roller_as_fast_as_intake", "Roller as fast as intake", "Roller", data="roller",
       threshold=f"roller rpm >= {MIN_ROLLER_VS_INTAKE:.0%} of intake rpm", unit="%")
def roller_as_fast_as_intake(name, sessions):
    """A roller cycle must spin the shared motors about as fast as the intake does.

    They are geared together, so at the same command the only way the roller cycle is
    slower is a software difference in what the motors are sent.
    """
    from .roller_parser import steady_speeds

    lowest = None
    for s in sessions:
        sp = steady_speeds(s.ticks)
        roller, intake = sp.get("ROLLER"), sp.get("INTAKE")
        if (roller is None or intake is None or roller.ticks < MIN_STEADY_TICKS
                or intake.ticks < MIN_STEADY_TICKS or intake.motor_rpm <= 0):
            continue
        ratio = roller.motor_rpm / intake.motor_rpm
        lowest = ratio if lowest is None else min(lowest, ratio)
        if not ratio >= MIN_ROLLER_VS_INTAKE:
            return _fail(
                f"{name}: boot #{s.index} roller cycles ran the PTO motors at "
                f"{roller.motor_rpm:.0f} rpm vs {intake.motor_rpm:.0f} rpm intaking "
                f"({ratio:.0%}, want >= {MIN_ROLLER_VS_INTAKE:.0%}); measured "
                f"{roller.motor_mv:.0f} vs {intake.motor_mv:.0f} mV", f"{ratio:.0%}", 100 * ratio)
    return _ok(f"{lowest:.0%}" if lowest is not None else "no steady roller + intake",
               100 * lowest if lowest is not None else None)


@check("roller_lockout_expires", "Optical lockouts expire", "Roller", data="optical",
       threshold="every lockout <= LOCKOUT_MAX_S + 0.2 s", unit="s",
       source="RollerMech::update_lockouts (src/hardware/roller_mech.cpp)")
def roller_lockout_expires(name, sessions):
    """No optical may stay locked out longer than RollerMech::LOCKOUT_MAX_MS.

    Boot 0026 (2026-10-21) locked both sensors out within 10 s and never cleared them,
    because PROXIMITY_THRESHOLD = 0 meant the roller never read out of view; the mech
    ignored a wrong-colour roller for the rest of driver control.
    """
    from .roller_parser import LOCKOUT_MAX_S, lockout_spans

    v = []
    longest = None
    for s in sessions:
        if not s.optical:
            continue
        for sensor in ("A", "B"):
            for start, dur in lockout_spans(s.optical, sensor):
                longest = dur if longest is None else max(longest, dur)
                if not dur <= LOCKOUT_MAX_S + LOCKOUT_SLACK_S:
                    v.append((start, dur, (
                        f"{name}: boot #{s.index} opt={sensor} locked out {dur:.1f} s from "
                        f"t={start - s.t_start:.1f} s (max {LOCKOUT_MAX_S} s). "
                        "See RollerMech::update_lockouts (src/hardware/roller_mech.cpp).")))
    if not v:
        return _ok(f"longest {longest:.1f} s" if longest is not None else "no lockout", longest)
    return _fail(v[0][2], f"{len(v)} too long, longest {max(x[1] for x in v):.1f} s",
                 max(x[1] for x in v), [Span(a, a + d, None, f"locked {d:.1f} s") for a, d, _ in v])


# ================================================================ chainbar (per move)

def _move_span(move, note=""):
    return [Span(move.ticks[0].t, move.ticks[-1].t, None, note or move.pose)] if move.ticks else []


@check("claw_matches_pose", "Claw matches pose", "Chainbar", data="chainbar",
       threshold="claw OPEN for open poses, CLOSED otherwise, on every moving tick",
       source="Chainbar::command / pose_claw_open")
def claw_matches_pose(move):
    from .chainbar_parser import OPEN_POSES

    want = "OPEN" if move.pose in OPEN_POSES else "CLOSED"
    bad = [tk for tk in move.moving_ticks if tk.claw != want]
    if bad:
        return _fail(f"{move.pose} moved with the claw {bad[0].claw}, expected {want} "
                     "(Chainbar::command / pose_claw_open)", f"{len(bad)} ticks wrong",
                     float(len(bad)), _merge([(tk.t, tk.t) for tk in bad], None, move.pose))
    return _ok("matches")


@check("prime_grips_before_moving", "Prime grips first", "Chainbar",
       data="chainbar", threshold="bar waits >= CLAW_CLOSE_MS after the claw starts closing",
       unit="ms", source="Chainbar::update CLAMPING")
def prime_grips_before_moving(move):
    from .chainbar_parser import PRIME_POSES

    c = chainbar_constants()
    if move.pose not in PRIME_POSES or not move.clamp_ticks or not move.moving_ticks:
        return _skip("not a prime from an open claw")
    ok = move.clamp_s >= c["CLAW_CLOSE_S"] - CHAINBAR_TICK_S
    return _verdict(ok, (
        f"{move.pose}: bar started moving {move.clamp_s * 1000:.0f} ms after the claw "
        f"began closing, under CLAW_CLOSE_MS (Chainbar::update CLAMPING)"),
        f"{move.clamp_s * 1000:.0f} ms", move.clamp_s * 1000, _move_span(move))


@check("move_settles_on_target", "Move settles on target", "Chainbar", data="chainbar",
       threshold="|err| <= ANGLE_TOLERANCE_DEG within MOVE_TIMEOUT_MS", unit="deg",
       source="Chainbar::update, KP/KG_MV/pose angles")
def move_settles_on_target(move):
    c = chainbar_constants()
    if move.settle is None:
        return _skip("log ends, or another command came in, before the move settled")
    measured = f"{move.settle.err:+.1f} deg after {move.duration_s * 1000:.0f} ms"
    if not abs(move.settle.err) <= c["ANGLE_TOLERANCE_DEG"]:
        return _fail(
            f"{move.pose} TIMED OUT {move.settle.err:.1f} deg short of {move.settle.tgt:.1f} "
            f"after {move.duration_s * 1000:.0f} ms: bar jammed, gains too soft, or the "
            "target is out of reach (Chainbar::update, KP/KG_MV/pose angles)",
            measured, abs(move.settle.err), _move_span(move))
    if not move.duration_s <= c["MOVE_TIMEOUT_S"] + CHAINBAR_TICK_S:
        return _fail(f"{move.pose} took {move.duration_s * 1000:.0f} ms to settle, over "
                     f"MOVE_TIMEOUT_MS ({c['MOVE_TIMEOUT_S'] * 1000:.0f} ms)",
                     measured, abs(move.settle.err), _move_span(move))
    return _ok(measured, abs(move.settle.err))


@check("voltage_within_cap", "Chainbar mV within cap", "Chainbar", data="chainbar",
       threshold="|mV| <= MAX_MV", unit="mV", source="Chainbar::drive_to_target")
def voltage_within_cap(move):
    c = chainbar_constants()
    worst = max(abs(tk.mv) for tk in move.ticks)
    return _verdict(worst <= c["MAX_MV"],
                    f"{move.pose}: commanded {worst} mV, over MAX_MV (Chainbar::drive_to_target)",
                    f"max {worst} mV", float(worst), _move_span(move))


def chainbar_log(check_id: str, moves: list) -> CheckResult:
    """One chainbar check over every move of a log (the viewer's per-log view of the
    per-move pytest parametrisation)."""
    if not moves:
        return _skip("no CHAINDBG moves in this log")
    results = [REGISTRY[check_id].fn(m) for m in moves]
    fails = [r for r in results if r.status == "fail"]
    judged = [r for r in results if r.status != "skip"]
    if not judged:
        return _skip(results[0].message)
    if not fails:
        return _ok(f"{len(judged)} move{'s' if len(judged) > 1 else ''} ok")
    spans = [s for r in fails for s in r.spans]
    return _fail(f"{len(fails)} of {len(judged)} moves failed; first: {fails[0].message}",
                 f"{len(fails)} of {len(judged)} moves", float(len(fails)), spans)


# ================================================================ whole-log evaluation

def _safe(fn, *args) -> CheckResult:
    try:
        return fn(*args)
    except Exception as exc:  # a check that raises is an error, never a pass
        return CheckResult("error", f"{type(exc).__name__}: {exc}")


def evaluate_log(path: str | Path, min_ticks: int = 20) -> dict:
    """Every check on one log, as the viewer shows it.

    Returns ``{"version", "log", "runs": {label: {check_id: result_json}},
    "log_checks": {check_id: result_json}, "timing": {...}}``. Drive checks are judged
    per trajectory run (``trajectory_runs(min_ticks)``, the viewer's runs); the others
    over the whole log, exactly as pytest does.
    """
    from .chainbar_parser import chainbar_sessions_with_data, moves, parse_chainbar_log
    from .health_parser import health_sessions_with_data, parse_health_log
    from .lift_parser import lift_sessions_with_data, parse_lift_log
    from .roller_parser import parse_roller_log, roller_sessions_with_data

    path = Path(path)
    name = path.name
    timing: dict[str, float] = {}
    t0 = time.perf_counter()
    runs = trajectory_runs(parse_log(path), min_ticks)
    timing["parse_drive_s"] = time.perf_counter() - t0
    out: dict = {"version": CHECKS_VERSION, "log": name, "runs": {}, "log_checks": {},
                 "timing": timing}
    t0 = time.perf_counter()
    with memo():
        for run in runs:
            out["runs"][run.label] = {c.id: _safe(c.fn, name, [run], [run.label]).to_json()
                                      for c in checks("drive")}
    timing["drive_checks_s"] = time.perf_counter() - t0

    t0 = time.perf_counter()
    subsystems: dict = {}
    failed: dict[str, str] = {}

    def parse(kinds, fn):
        try:
            subsystems.update(fn())
        except Exception as exc:  # a parser that raises makes its checks errors, not passes
            for k in kinds:
                failed[k] = f"{type(exc).__name__} while parsing: {exc}"

    def roller():
        sessions = parse_roller_log(path)
        return {"roller": roller_sessions_with_data(sessions),
                "optical": [s for s in sessions if s.optical]}

    parse(("health",), lambda: {"health": health_sessions_with_data(parse_health_log(path))})
    parse(("lift",), lambda: {"lift": lift_sessions_with_data(parse_lift_log(path))})
    parse(("roller", "optical"), roller)
    parse(("chainbar",), lambda: {"chainbar": [
        m for s in chainbar_sessions_with_data(parse_chainbar_log(path)) for m in moves(s.ticks)]})
    timing["parse_subsystems_s"] = time.perf_counter() - t0

    t0 = time.perf_counter()
    missing = {"health": "no DRIVEHEALTH samples in this log",
               "lift": "no LIFTDBG samples in this log",
               "roller": "no ROLLERDBG samples in this log",
               "optical": "no ROLLEROPT samples in this log",
               "chainbar": "no CHAINDBG moves in this log"}
    for c in REGISTRY.values():
        if c.data == "drive":
            continue
        data = subsystems.get(c.data)
        if c.data in failed:
            r = CheckResult("error", failed[c.data])
        elif c.data == "chainbar":
            r = (_skip(missing["chainbar"]) if not data else _safe(chainbar_log, c.id, data))
        elif not data:
            r = _skip(missing[c.data])
        else:
            r = _safe(c.fn, name, data)
        out["log_checks"][c.id] = r.to_json()
    timing["subsystem_checks_s"] = time.perf_counter() - t0
    return out
