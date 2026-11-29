"""One run in plotting form: numpy arrays per 10 ms control tick, plus its events
and metrics. Built from ``log_analysis.parser.Run`` and cached on disk.

``RunData`` is what every panel, lane and view receives. Arrays (``run["name"]``,
all the same length as ``run.t``; NaN where a tick did not log the value):

==================  ===========================================================
``t``               s since the run's first control tick (overlaid runs align on it)
``t_abs``           log timestamp, s since boot (``t_abs = t + run.t0``)
``x y theta``       pose (odometry), inches / rad, log frame: origin field centre,
                    +x right, +y up the screen (the planner's -y), theta CCW from +x
``gx gy gtheta``    goal (planned) pose, same frame
``along cross``     signed tracking error in the robot frame, inches (``metrics.
                    tracking_errors``: +along = goal ahead, +cross = goal to the left)
``heading_err``     wrap(gtheta - theta), rad
``pos_err``         |goal - pose|, inches
``lsp lact``        left wheel velocity setpoint / measured, in/s
``rsp ract``        right wheel velocity setpoint / measured
``vl vr``           commanded voltages, motor units (+-127)
``saturated``       1.0 where |vl| or |vr| >= 127, else 0.0
``speed``           |mean of measured wheel velocities|, in/s
``goal_speed``      planned speed from the goal path, in/s
``ramsete_v ramsete_w mp_v mp_w ff_l ff_r fb_l fb_r imu_heading heading_f``
                    optional internals (all-NaN when the log has none)
``dist_front dist_back dist_left dist_right``  DISTREAD mm (-1 none, 9999 no object)
``idx row hold``    DRIVECTL (firmware from 2026-11-11): sample index, rows read, 1 on
                    a wait_lift hold tick
``int_l int_r aff dem_l dem_r ovr``
                    DRIVECTL, motor units: integral share of the feedback, scrub
                    feedforward (left -, right +), demand before desaturation, 1 where
                    m_min_voltage replaced the output (``ff_l``.. ``fb_r`` above are
                    filled from DRIVECTL too)
``behind``          samples behind plan: elapsed 10 ms ticks since the first DRIVECTL
                    tick minus the index advance (``metrics.samples_behind_plan``)
``imu_raw``         TRACKWHEEL imu= (firmware from 2026-11-11): raw IMU rotation, deg,
                    CW+, unscaled; NaN on a failed read
``hdg_pose hdg_imu hdg_diff``
                    heading change since the run's first IMU tick, deg CCW: pose
                    (unwrapped theta), IMU (-(imu - imu0) * imuScale), and pose - IMU
==================  ===========================================================

Also ``build_stamp`` / ``build_epoch`` (the BUILD line), ``end_reason`` and ``end_t``
(how the run ended and when, cursor time; ``parser.Run.end_reason``).

Events (times in s on the same ``t`` axis): ``actions`` (list of t),
``resets`` (list of dicts: t, tick, axis, correction_in, sensor_in, applied),
``warnings`` / ``errors`` (lists of (t, message)).

``metrics``: flat dict of headline numbers from ``log_analysis.metrics`` (see
``METRIC_FIELDS``), so the Run panel matches ``run_analysis.py``.

The raw log stays reachable: ``run.log_path`` and the run's window in log time,
``run.t_start_abs`` (its "Initial pose" line) .. ``run.t_end_abs`` (its last tick).
"""

from __future__ import annotations

import hashlib
import json
import logging
import math
import threading
from collections import OrderedDict
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .log_index import RunKey
from .paths import cache_dir, ensure_log_analysis

ensure_log_analysis()
from log_analysis import metrics as M  # noqa: E402
from log_analysis.parser import Run, parse_log  # noqa: E402

logger = logging.getLogger(__name__)

#: Bump when the arrays, events or metrics change; older cache files are ignored.
RUN_CACHE_VERSION = 5  # 5: per-robot metrics (sensor geometry, odometry motors)
VOLTAGE_LIMIT = M.VOLTAGE_LIMIT

_TICK_FIELDS = {
    "lsp": "left_vel_setpoint", "lact": "left_vel_actual",
    "rsp": "right_vel_setpoint", "ract": "right_vel_actual",
    "vl": "voltage_left", "vr": "voltage_right",
    "ramsete_v": "ramsete_v", "ramsete_w": "ramsete_w", "mp_v": "mp_v", "mp_w": "mp_w",
    "ff_l": "ff_left", "ff_r": "ff_right", "fb_l": "fb_left", "fb_r": "fb_right",
    "imu_heading": "imu_heading", "heading_f": "heading",
    "idx": "sample_index", "row": "sample_row", "hold": "hold",
    "int_l": "int_left", "int_r": "int_right", "aff": "ang_ff",
    "dem_l": "demand_left", "dem_r": "demand_right", "ovr": "ctl_override",
    "imu_raw": "imu_rotation",
}

#: metric key -> (label, unit, format). The Run panel shows them in this order.
METRIC_FIELDS: dict[str, tuple[str, str, str]] = {
    "duration_s": ("Duration", "s", "{:.2f}"),
    "ticks": ("Ticks", "", "{:.0f}"),
    "completed": ("Completed", "", "bool"),
    "cross_mean": ("Cross-track |e| mean", "in", "{:.2f}"),
    "cross_rms": ("Cross-track rms", "in", "{:.2f}"),
    "cross_p95": ("Cross-track p95", "in", "{:.2f}"),
    "cross_max": ("Cross-track max", "in", "{:.2f}"),
    "cross_bias": ("Cross-track bias", "in", "{:+.2f}"),
    "along_rms": ("Along-track rms", "in", "{:.2f}"),
    "along_max": ("Along-track max", "in", "{:.2f}"),
    "along_bias": ("Along-track bias", "in", "{:+.2f}"),
    "heading_mean_deg": ("Heading |e| mean", "deg", "{:.2f}"),
    "heading_max_deg": ("Heading |e| max", "deg", "{:.1f}"),
    "final_pos_err": ("Final position error", "in", "{:.2f}"),
    "final_heading_deg": ("Final heading error", "deg", "{:.2f}"),
    "sat_left_pct": ("Saturated left", "%", "{:.1f}"),
    "sat_right_pct": ("Saturated right", "%", "{:.1f}"),
    "vel_err_left": ("Wheel |e| mean left", "in/s", "{:.2f}"),
    "vel_err_right": ("Wheel |e| mean right", "in/s", "{:.2f}"),
    "loop_mean_ms": ("Loop period mean", "ms", "{:.2f}"),
    "loop_overruns": ("Loop overruns", "", "{:.0f}"),
    "loop_worst_ms": ("Worst loop period", "ms", "{:.0f}"),
    "loop_slip_ms": ("Cumulative slip", "ms", "{:.0f}"),
    "pose_jumps": ("Unexplained pose jumps", "", "{:.0f}"),
    "resets_applied": ("Resets applied", "", "{:.0f}"),
    "resets_total": ("Resets attempted", "", "{:.0f}"),
    "actions": ("Action points", "", "{:.0f}"),
    "warnings": ("Warnings", "", "{:.0f}"),
    "errors": ("Errors", "", "{:.0f}"),
}


def _nan(v) -> float:
    return math.nan if v is None else float(v)


def _wrap(a: np.ndarray) -> np.ndarray:
    """metrics._wrap, vectorised: into [-pi, pi] (pi itself stays pi)."""
    out = (a + np.pi) % (2 * np.pi) - np.pi
    out[(out == -np.pi) & (a > 0)] = np.pi
    return out


@dataclass
class RunData:
    """A loaded run (see the module docstring for the array names)."""

    key: RunKey
    log_path: Path
    route: str | None
    completed: bool
    t0: float  # log time of t = 0 (the first tick)
    t_start_abs: float  # "Initial pose" line
    t_end_abs: float  # last tick
    arrays: dict[str, np.ndarray]
    actions: list[float] = field(default_factory=list)
    resets: list[dict] = field(default_factory=list)
    warnings: list[tuple[float, str]] = field(default_factory=list)
    errors: list[tuple[float, str]] = field(default_factory=list)
    metrics: dict = field(default_factory=dict)
    build_config: dict = field(default_factory=dict)
    build_stamp: str | None = None  # firmware build ("Nov 11 2026 14:03:22"), BUILD line
    build_epoch: int | None = None
    end_reason: str | None = None  # parser.Run.end_reason
    end_t: float | None = None  # when it ended, cursor time
    robot: str = "planes"  # parser.Run.robot: whose constants and geometry the metrics use
    #: free-form per-run scratch for lanes and panels (see Lane.prepare); not cached
    extras: dict = field(default_factory=dict, compare=False, repr=False)

    def __getitem__(self, name: str) -> np.ndarray:
        return self.arrays[name]

    def has(self, name: str) -> bool:
        """True if the array exists and is not all NaN."""
        a = self.arrays.get(name)
        return a is not None and len(a) > 0 and bool(np.isfinite(a).any())

    @property
    def t(self) -> np.ndarray:
        return self.arrays["t"]

    @property
    def label(self) -> str:
        return self.key.label

    @property
    def duration(self) -> float:
        t = self.t
        return float(t[-1]) if len(t) else 0.0

    def index_at(self, t: float) -> int:
        """The tick at or just before time t (clamped to the run)."""
        ts = self.t
        if not len(ts):
            return 0
        i = int(np.searchsorted(ts, t, side="right")) - 1
        return min(max(i, 0), len(ts) - 1)

    def value_at(self, name: str, t: float) -> float:
        a = self.arrays.get(name)
        if a is None or not len(a):
            return math.nan
        return float(a[self.index_at(t)])

    def pose_at(self, t: float) -> tuple[float, float, float]:
        i = self.index_at(t)
        return float(self["x"][i]), float(self["y"][i]), float(self["theta"][i])

    def short_name(self) -> str:
        """"10242026-169 s0r0": log stem and run label."""
        return f"{self.key.log.rsplit('.', 1)[0]} {self.key.label}"

    def tag(self, with_day: bool = False) -> str:
        """Compact column title: "169" (boot), "169 s1r0" for a later run of the boot,
        "10/24 169" with_day; legacy names fall back to the file stem."""
        stem = self.key.log.rsplit(".", 1)[0]
        day, _, boot = stem.partition("-")
        if len(day) == 8 and day.isdigit() and boot:
            text = boot
            if with_day:
                text = f"{day[:2]}/{day[2:4]} {boot}"
        else:
            text = stem
        return text if self.key.label == "s0r0" else f"{text} {self.key.label}"


# ---------------------------------------------------------------- building

def build_arrays(run: Run) -> dict[str, np.ndarray]:
    ticks = run.ticks
    n = len(ticks)
    a: dict[str, np.ndarray] = {}
    tabs = np.array([tk.t for tk in ticks], dtype=float)
    a["t_abs"] = tabs
    a["t"] = tabs - tabs[0] if n else tabs
    pose = np.array([tk.pose if tk.pose is not None else (math.nan,) * 3 for tk in ticks],
                    dtype=float).reshape(n, 3)
    goal = np.array([tk.goal if tk.goal is not None else (math.nan,) * 3 for tk in ticks],
                    dtype=float).reshape(n, 3)
    a["x"], a["y"], a["theta"] = pose.T.copy()
    a["gx"], a["gy"], a["gtheta"] = goal.T.copy()
    for key, attr in _TICK_FIELDS.items():
        a[key] = np.array([_nan(getattr(tk, attr)) for tk in ticks], dtype=float)
    # Tracking errors, the same formula as metrics.tracking_errors
    ex, ey = a["gx"] - a["x"], a["gy"] - a["y"]
    c, s = np.cos(a["theta"]), np.sin(a["theta"])
    a["along"] = ex * c + ey * s
    a["cross"] = -ex * s + ey * c
    a["heading_err"] = _wrap(a["gtheta"] - a["theta"])
    a["pos_err"] = np.hypot(ex, ey)
    with np.errstate(invalid="ignore"):
        a["saturated"] = ((np.abs(a["vl"]) >= VOLTAGE_LIMIT)
                          | (np.abs(a["vr"]) >= VOLTAGE_LIMIT)).astype(float)
        a["speed"] = np.abs((a["lact"] + a["ract"]) / 2.0)
    gs = np.full(n, math.nan)
    if n > 1:
        dt = np.diff(a["t"])
        dt[(dt <= 0) | (dt > 0.1)] = 0.01
        gs[1:] = np.hypot(np.diff(a["gx"]), np.diff(a["gy"])) / dt
        gs[0] = gs[1]
    a["goal_speed"] = gs
    for side in ("front", "back", "left", "right"):
        a[f"dist_{side}"] = np.array(
            [tk.distance_mm.get(side, math.nan) if tk.distance_mm else math.nan for tk in ticks],
            dtype=float)
    # Samples behind plan (DRIVECTL): elapsed ticks minus index advance
    behind = np.full(n, math.nan)
    has_idx = np.isfinite(a["idx"])
    if has_idx.any():
        k0 = int(np.flatnonzero(has_idx)[0])
        with np.errstate(invalid="ignore"):
            behind = np.where(has_idx, (a["t"] - a["t"][k0]) / M.DT_NOMINAL
                              - (a["idx"] - a["idx"][k0]), math.nan)
    a["behind"] = behind
    # Raw IMU vs pose heading (TRACKWHEEL imu=), as metrics.imu_heading_agreement
    for key in ("hdg_pose", "hdg_imu", "hdg_diff"):
        a[key] = np.full(n, math.nan)
    good = np.isfinite(a["imu_raw"]) & np.isfinite(a["theta"])
    if good.sum() >= 2:
        scale = run.build_config.get("imuScale") or M.imu_scale_default()
        k = np.flatnonzero(good)
        pose = np.degrees(np.unwrap(a["theta"][k]))
        a["hdg_pose"][k] = pose - pose[0]
        # less the gyro bias odometry subtracted (IMUBIAS run, raw deg/s)
        bias = (run.imu_bias or {}).get("rate", 0.0)
        bias = bias if math.isfinite(bias) else 0.0
        a["hdg_imu"][k] = -((a["imu_raw"][k] - a["imu_raw"][k[0]])
                            - bias * (a["t"][k] - a["t"][k[0]])) * scale
        # to the log's print precision (%f of rad and deg, ~1e-4 deg), so an exact
        # pipeline draws a flat 0 rather than autoscaled rounding noise
        a["hdg_diff"][k] = np.round(a["hdg_pose"][k] - a["hdg_imu"][k], 3)
    return a


def _f(d: dict, *path, scale: float = 1.0) -> float:
    for p in path:
        if not isinstance(d, dict) or p not in d:
            return math.nan
        d = d[p]
    try:
        return float(d) * scale
    except (TypeError, ValueError):
        return math.nan


def compute_metrics(run: Run) -> dict:
    """The Run panel's numbers, from log_analysis.metrics (so they match run_analysis.py)."""
    te = M.tracking_errors(run)
    lt = M.loop_timing(run)
    sat = M.saturation(run)
    vt = M.velocity_tracking(run)
    pj = M.pose_jumps(run)
    dur = run.ticks[-1].t - run.ticks[0].t if run.ticks else 0.0
    deg = 180.0 / math.pi
    return {
        "duration_s": dur,
        "ticks": float(len(run.ticks)),
        "completed": 1.0 if run.completed else 0.0,
        "cross_mean": _f(te, "cross_track", "mean"),
        "cross_rms": _f(te, "cross_track", "rms"),
        "cross_p95": _f(te, "cross_track", "p95"),
        "cross_max": _f(te, "cross_track", "max"),
        "cross_bias": _f(te, "cross_track_bias_in"),
        "along_rms": _f(te, "along_track", "rms"),
        "along_max": _f(te, "along_track", "max"),
        "along_bias": _f(te, "along_track_bias_in"),
        "heading_mean_deg": _f(te, "heading", "mean", scale=deg),
        "heading_max_deg": _f(te, "heading", "max", scale=deg),
        "final_pos_err": _f(te, "final_position_error_in"),
        "final_heading_deg": _f(te, "final_heading_error_rad", scale=deg),
        "sat_left_pct": _f(sat, "left_fraction", scale=100.0),
        "sat_right_pct": _f(sat, "right_fraction", scale=100.0),
        "vel_err_left": _f(vt, "left_abs", "mean"),
        "vel_err_right": _f(vt, "right_abs", "mean"),
        "loop_mean_ms": _f(lt, "mean", scale=1000.0),
        "loop_overruns": _f(lt, "overrun_count"),
        "loop_worst_ms": _f(lt, "worst_stall_ms"),
        "loop_slip_ms": _f(lt, "cumulative_slip_ms"),
        "pose_jumps": float(pj["unexplained_jump_count"]),
        "resets_applied": float(sum(1 for r in run.resets if r.applied)),
        "resets_total": float(len(run.resets)),
        "actions": float(len(run.actions)),
        "warnings": float(len(run.warnings)),
        "errors": float(len(run.errors)),
    }


def build_run_data(run: Run, key: RunKey, log_path: Path) -> RunData:
    arrays = build_arrays(run)
    t0 = run.ticks[0].t if run.ticks else run.t_start
    resets = []
    for r in run.resets:
        resets.append({"t": r.t - t0, "tick": r.tick_index, "axis": r.reset_axis,
                       "correction_in": r.correction_in, "sensor_in": r.sensor_reading_in,
                       "applied": bool(r.applied)})
    return RunData(
        key=key, log_path=Path(log_path), route=run.route, completed=run.completed,
        t0=t0, t_start_abs=run.t_start,
        t_end_abs=run.ticks[-1].t if run.ticks else run.t_start,
        arrays=arrays,
        actions=[t - t0 for t in run.actions],
        resets=resets,
        warnings=[(t - t0, m) for t, m in run.warnings],
        errors=[(t - t0, m) for t, m in run.errors],
        metrics=compute_metrics(run),
        build_config=dict(run.build_config),
        build_stamp=run.build_stamp, build_epoch=run.build_epoch,
        end_reason=run.end_reason,
        end_t=(run.end_t - t0) if run.end_t is not None else None,
        robot=run.robot,
    )


def runs_from_log(path: Path, min_ticks: int = 20) -> list[RunData]:
    """Every analyzable run in a log (parse_log + trajectory_runs' tick floor)."""
    path = Path(path)
    out = []
    for session in parse_log(path):
        for run in session.runs:
            if len(run.ticks) >= min_ticks:
                out.append(build_run_data(run, RunKey(path.name, run.label), path))
    return out


# ---------------------------------------------------------------- disk cache

class RunCache:
    """Parsed runs on disk, one ``.npz`` per log, keyed by the log's name, size,
    mtime and ``RUN_CACHE_VERSION``; plus an in-memory LRU of recent logs.

    Thread-safe: the loader calls ``load_log`` from worker threads.
    """

    MEMORY_LOGS = 24

    def __init__(self, folder: Path | None = None):
        self.folder = Path(folder) if folder else cache_dir() / "runs"
        self.folder.mkdir(parents=True, exist_ok=True)
        self._memory: OrderedDict[str, list[RunData]] = OrderedDict()
        self._lock = threading.Lock()
        self._log_locks: dict[str, threading.Lock] = {}
        self.hits = {"memory": 0, "disk": 0, "parsed": 0}

    @staticmethod
    def fingerprint(path: Path) -> str:
        st = path.stat()
        raw = f"{path.name}|{st.st_size}|{st.st_mtime_ns}|{RUN_CACHE_VERSION}"
        return hashlib.sha1(raw.encode()).hexdigest()[:16]

    def file_for(self, path: Path) -> Path:
        stem = Path(path).name.replace(".", "_")
        return self.folder / f"{stem}-{self.fingerprint(Path(path))}.npz"

    def load_log(self, path: Path) -> list[RunData]:
        """Every analyzable run of a log: memory, else disk cache, else parse (and cache)."""
        path = Path(path)
        fp = self.fingerprint(path)
        mem_key = f"{path}|{fp}"
        with self._lock:
            if mem_key in self._memory:
                self._memory.move_to_end(mem_key)
                self.hits["memory"] += 1
                return self._memory[mem_key]
            log_lock = self._log_locks.setdefault(str(path), threading.Lock())
        with log_lock:  # two requests for one log parse it once
            with self._lock:
                if mem_key in self._memory:
                    return self._memory[mem_key]
            file = self.file_for(path)
            runs = None
            if file.is_file():
                try:
                    runs = self._read(file, path)
                    self.hits["disk"] += 1
                except Exception:
                    logger.exception("Run cache %s unreadable; re-parsing", file)
                    runs = None
            if runs is None:
                runs = runs_from_log(path)
                self.hits["parsed"] += 1
                try:
                    self._write(file, runs)
                    self._prune(path, keep=file)
                except OSError:
                    logger.exception("Could not write the run cache %s", file)
            with self._lock:
                self._memory[mem_key] = runs
                while len(self._memory) > self.MEMORY_LOGS:
                    self._memory.popitem(last=False)
            return runs

    def load_run(self, path: Path, label: str) -> RunData | None:
        return next((r for r in self.load_log(path) if r.key.label == label), None)

    def _prune(self, path: Path, keep: Path) -> None:
        stem = Path(path).name.replace(".", "_")
        for old in self.folder.glob(f"{stem}-*.npz"):
            if old != keep:
                try:
                    old.unlink()
                except OSError:
                    pass

    @staticmethod
    def _write(file: Path, runs: list[RunData]) -> None:
        meta = []
        arrays = {}
        for i, r in enumerate(runs):
            meta.append({
                "label": r.key.label, "route": r.route, "completed": r.completed,
                "t0": r.t0, "t_start_abs": r.t_start_abs, "t_end_abs": r.t_end_abs,
                "actions": r.actions, "resets": r.resets, "warnings": r.warnings,
                "errors": r.errors, "metrics": r.metrics, "build_config": r.build_config,
                "build_stamp": r.build_stamp, "build_epoch": r.build_epoch,
                "end_reason": r.end_reason, "end_t": r.end_t, "robot": r.robot,
                "arrays": sorted(r.arrays)})
            for name, arr in r.arrays.items():
                arrays[f"r{i}__{name}"] = arr
        text = json.dumps(meta, allow_nan=True)
        arrays["__meta__"] = np.frombuffer(text.encode("utf-8"), dtype=np.uint8)
        tmp = file.with_suffix(".tmp")
        with open(tmp, "wb") as fh:
            np.savez(fh, **arrays)
        tmp.replace(file)

    @staticmethod
    def _read(file: Path, log_path: Path) -> list[RunData]:
        with np.load(file, allow_pickle=False) as z:
            meta = json.loads(bytes(z["__meta__"]).decode("utf-8"))
            runs = []
            for i, m in enumerate(meta):
                arrays = {name: z[f"r{i}__{name}"] for name in m["arrays"]}
                metrics = {k: (math.nan if v is None else v) for k, v in m["metrics"].items()}
                runs.append(RunData(
                    key=RunKey(log_path.name, m["label"]), log_path=log_path,
                    route=m["route"], completed=m["completed"], t0=m["t0"],
                    t_start_abs=m["t_start_abs"], t_end_abs=m["t_end_abs"], arrays=arrays,
                    actions=m["actions"], resets=m["resets"],
                    warnings=[tuple(w) for w in m["warnings"]],
                    errors=[tuple(e) for e in m["errors"]],
                    metrics=metrics, build_config=m["build_config"],
                    build_stamp=m.get("build_stamp"), build_epoch=m.get("build_epoch"),
                    end_reason=m.get("end_reason"), end_t=m.get("end_t"),
                    robot=m.get("robot", "planes")))
            return runs

    def clear(self) -> None:
        with self._lock:
            self._memory.clear()
        for f in self.folder.glob("*.npz"):
            try:
                f.unlink()
            except OSError:
                pass

