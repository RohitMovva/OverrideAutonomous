"""Subsystem streams for the subsystem lanes: parse a raw log once, cache it, slice it
per run.

The lift, roller, chainbar and drive-health streams are logged by their own code
(LIFTDBG, ROLLERDBG / ROLLEROPT, CHAINDBG, DRIVEHEALTH) and run in autonomous and
driver control alike, so ``RunData`` (built from ``log_analysis.parser``) does not
carry them; neither does it keep the per-tick odometry internals (``TRACKWHEEL``,
``Left/Right Positions``, ``Left: .., Right: ..``). This module:

1. ``extract(path)``: reads the log once (one network read: the bytes go to a local
   temp file the parsers then read), runs the existing parsers
   (``lift_parser``, ``roller_parser``, ``chainbar_parser``, ``health_parser`` and,
   only when the log has odometry internals, ``parser.parse_log``) and flattens their
   output into numpy columns for the whole log. Categorical fields become integer
   codes over the fixed vocabularies below, so a code means the same in every run.
2. ``SubsystemCache``: those columns on disk (``<cache>/subsystems/<log>-<fp>.npz``,
   keyed by log name + size + mtime + ``SUBSYS_CACHE_VERSION``) plus an in-memory LRU.
   Thread-safe; two runs of one log parse it once.
3. ``prepare(run)``: the lanes' worker-thread hook. Picks the boot the run belongs to,
   slices each stream to the run's window (``run.t_start_abs .. run.t_end_abs``),
   converts times to cursor time (``t_abs - run.t0``), breaks lines across gaps in a
   stream (NaN rows), precomputes shaded spans and the wall / tracking-wheel
   derivations, and stores everything in ``run.extras["subsys"]``. Idempotent, so
   every subsystem lane can name it as its ``prepare``.

Which boot: the subsystem parsers split sessions on "Logger initialized successfully",
``parse_log`` on "Robot initialized", and the brain's clock restarts every boot, so a
multi-boot log repeats timestamps. A one-line scan of the markers maps the run's
robot session (the ``s<N>`` of its label) to the logger session it sits in.
"""

from __future__ import annotations

import json
import logging
import math
import os
import re
import tempfile
import threading
import warnings
from collections import OrderedDict
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from ..paths import cache_dir, ensure_log_analysis

logger = logging.getLogger(__name__)

#: Bump when the cached columns change; older cache files are ignored and pruned.
SUBSYS_CACHE_VERSION = 1

# ------------------------------------------------------------ vocabularies
# Codes are positions in these tuples (firmware enum order, older names after). A name
# a log uses that is not listed gets the next free code for that log only.

LIFT_STATES = (
    "IDLE", "HEIGHT_MOVE", "RAISING", "SLEWING", "LOWERING", "LOWERING_HELD",
    "SCORE_POSE", "SCORE_DESCEND", "SCORE_UNLOAD", "SCORE_RELEASE",
    "ML_MOVE", "ML_POSE", "ML_DESCEND", "ML_SETTLE", "ML_CLEAR", "ML_CLAMP", "ML_DROP",
    "ML_RAISE", "LOAD_LOWER", "LOAD_POSE", "LOAD_RAISE", "PRIME_CLAMP", "PRIME_RAISE",
    "ML_PUSH_DOWN", "KICK",
)
LIFT_MODES = ("PRIMED", "SCORING", "MATCHLOAD", "LOADING", "UNLOADING")
PTO_OWNERS = ("LIFT", "INTAKE")
#: ordered from closed to open, so the code reads as "how open"
CLAMP_TARGETS = ("CLOSED", "CLEAR", "MATCHLOAD", "MATCHLOAD_STACK", "OPEN")
ROLLER_SOURCES = ("INTAKE", "ROLLER")
ROLLER_STATES = ("IDLE", "SEEKING", "OVERRUN")
OPTICAL_COLORS = ("UNKNOWN", "RED", "BLUE", "YELLOW")
CHAIN_POSES = ("BOOT", "STACK", "PIN", "ALLIANCE_EMPTY", "ALLIANCE_PIN", "NEUTRAL_PIN",
               "DORMANT")
CHAIN_STATES = ("CLAMPING", "MOVING", "HOLDING")
CLAW_STATES = ("CLOSED", "OPEN")
HEALTH_CONTEXTS = ("auton", "driver")

#: Chainbar::ANGLE_TOLERANCE_DEG (include/hardware/chainbar.hpp): a settle tick
#: outside it is a move that timed out
CHAIN_TOLERANCE_DEG = 3.0

#: lines break where a stream skips more than this (s): 10 ms streams / 100 ms streams
GAP_FAST = 0.05
GAP_SLOW = 0.35
#: sample periods, for shaded spans
DT_FAST = 0.01
DT_SLOW = 0.1

#: raw sentinels: device missing (PROS_ERR) and "nothing in view"
PROS_ERR = 2147483647
NO_OBJECT_MM = 9999

_MARKER_RE = re.compile(
    rb"^\s*\[(\d{2}):(\d{2}):(\d{2})\.(\d{3})\] \[\w+\] "
    rb"(Logger initialized successfully.*?|Robot initialized)\s*$", re.MULTILINE)
_LABEL_RE = re.compile(r"^s(\d+)r(\d+)$")


def _log_analysis():
    ensure_log_analysis()
    from log_analysis import (  # noqa: PLC0415
        chainbar_parser,
        health_parser,
        lift_parser,
        metrics,
        parser,
        robot_config,
        roller_parser,
    )
    return SimpleNamespace(lift=lift_parser, roller=roller_parser, chain=chainbar_parser,
                           health=health_parser, parser=parser, metrics=metrics,
                           config=robot_config)


# ------------------------------------------------------------ extraction

class _Codes:
    """Name -> code over a fixed vocabulary, growing for names it has not seen."""

    def __init__(self, vocab):
        self.names = list(vocab)
        self._index = {n: i for i, n in enumerate(self.names)}

    def __call__(self, name) -> float:
        if name is None:
            return math.nan
        code = self._index.get(name)
        if code is None:
            code = self._index[name] = len(self.names)
            self.names.append(name)
        return float(code)


def _num(v) -> float:
    """A parsed value as float: None, +-inf and the PROS_ERR sentinel become NaN."""
    if v is None:
        return math.nan
    v = float(v)
    if not math.isfinite(v) or abs(v) >= PROS_ERR:
        return math.nan
    return v


def _flag(v) -> float:
    return math.nan if v is None else (1.0 if v else 0.0)


def _columns(rows: list[tuple], names: tuple[str, ...]) -> dict[str, np.ndarray]:
    if not rows:
        return {n: np.zeros(0) for n in names}
    arr = np.array(rows, dtype=float).reshape(len(rows), len(names))
    return {n: arr[:, i].copy() for i, n in enumerate(names)}


def _session_offset(sessions: list, n_markers: int) -> int:
    """1 when a parser opened an implicit session for lines before the first marker."""
    return 1 if len(sessions) == n_markers + 1 else 0


def _markers(data: bytes) -> tuple[int, list[int]]:
    """(logger markers, logger ordinal of each robot session; -1 = before any)."""
    n_logger = 0
    robot: list[int] = []
    for m in _MARKER_RE.finditer(data):
        if m.group(5).startswith(b"Logger"):
            n_logger += 1
        else:
            robot.append(n_logger - 1)
    return n_logger, robot


def _extract_lift(la, path, n_markers, cats) -> dict:
    sessions = la.lift.parse_lift_log(path)
    off = _session_offset(sessions, n_markers)
    mode, state, pto, clamp = (_Codes(LIFT_MODES), _Codes(LIFT_STATES), _Codes(PTO_OWNERS),
                               _Codes(CLAMP_TARGETS))
    names = ("t", "sess", "mode", "state", "pto", "own", "tower", "loader",
             "winch_tgt", "winch_act", "winch_mv", "ang_tgt", "ang_set", "ang_act", "ang_mv",
             "clamp_tgt", "clamp_act", "clamp_mv", "clamp_piston", "clamp_done",
             "roller_on", "roller_mv", "roller_rpm", "roller_ma")
    rows = []
    for k, s in enumerate(sessions):
        for tk in s.ticks:
            rows.append((tk.t, k - off, mode(tk.mode), state(tk.state), pto(tk.pto),
                         _flag(tk.own), _num(tk.tower), _num(tk.loader),
                         _num(tk.winch_tgt), _num(tk.winch_act), _num(tk.winch_mv),
                         _num(tk.ang_tgt), _num(tk.ang_set), _num(tk.ang_act), _num(tk.ang_mv),
                         clamp(tk.clamp_tgt), _num(tk.clamp_act), _num(tk.clamp_mv),
                         _flag(tk.clamp_piston), _flag(tk.clamp_done),
                         _flag(tk.roller_on), _num(tk.roller_mv), _num(tk.roller_rpm),
                         _num(tk.roller_ma)))
    cats["lift.mode"], cats["lift.state"] = mode.names, state.names
    cats["lift.pto"], cats["lift.clamp_tgt"] = pto.names, clamp.names
    return _columns(rows, names)


def _extract_roller(la, path, n_markers, cats) -> tuple[dict, dict, dict]:
    sessions = la.roller.parse_roller_log(path)
    off = _session_offset(sessions, n_markers)
    src, state, ostate, col = (_Codes(ROLLER_SOURCES), _Codes(ROLLER_STATES),
                               _Codes(ROLLER_STATES), _Codes(OPTICAL_COLORS))
    dbg, opt, lock = [], [], []
    for k, s in enumerate(sessions):
        for tk in s.ticks:
            dbg.append((tk.t, k - off, src(tk.src), state(tk.state), _num(tk.cmd),
                        *(_num(v) for v in tk.rpm), *(_num(v) for v in tk.mv),
                        *(_num(v) for v in tk.ma), _num(tk.axle_pos), _num(tk.axle_dps)))
        for smp in s.optical:
            a, b = smp.sensors.get("A"), smp.sensors.get("B")
            opt.append((smp.t, k - off, ostate(smp.state),
                        *((_num(r.prox), _num(r.hue), col(r.color), _flag(r.locked))
                          if r is not None else (math.nan,) * 4 for r in (a, b))))
        if s.optical:
            for code, sensor in enumerate(("A", "B")):
                if all(sensor in smp.sensors for smp in s.optical):
                    for t0, dur in la.roller.lockout_spans(s.optical, sensor):
                        lock.append((k - off, float(code), t0, dur))
    # flatten the per-sensor tuples written above
    opt = [(r[0], r[1], r[2], *r[3], *r[4]) for r in opt]
    cats["roller.src"], cats["roller.state"] = src.names, state.names
    cats["optical.state"], cats["optical.col"] = ostate.names, col.names
    return (
        _columns(dbg, ("t", "sess", "src", "state", "cmd", "rpm0", "rpm1", "rpm2",
                       "mv0", "mv1", "mv2", "ma0", "ma1", "ma2", "axle_pos", "axle_dps")),
        _columns(opt, ("t", "sess", "state", "a_prox", "a_hue", "a_col", "a_lock",
                       "b_prox", "b_hue", "b_col", "b_lock")),
        _columns(lock, ("sess", "sensor", "t0", "dur")),
    )


def _extract_chain(la, path, n_markers, cats) -> tuple[dict, dict]:
    sessions = la.chain.parse_chainbar_log(path)
    off = _session_offset(sessions, n_markers)
    pose, state, claw = _Codes(CHAIN_POSES), _Codes(CHAIN_STATES), _Codes(CLAW_STATES)
    rows, moves = [], []
    for k, s in enumerate(sessions):
        for tk in s.ticks:
            rows.append((tk.t, k - off, pose(tk.pose), state(tk.state), claw(tk.claw),
                         _num(tk.tgt), _num(tk.act), _num(tk.dps), _num(tk.mv)))
        for mv in la.chain.moves(s.ticks):
            settle = mv.settle
            timed_out = settle is not None and abs(settle.err) > CHAIN_TOLERANCE_DEG
            moves.append((k - off, mv.ticks[0].t, mv.ticks[-1].t, pose(mv.pose),
                          _flag(settle is not None), _flag(timed_out)))
    cats["chain.pose"], cats["chain.state"], cats["chain.claw"] = (
        pose.names, state.names, claw.names)
    return (_columns(rows, ("t", "sess", "pose", "state", "claw", "tgt", "act", "dps", "mv")),
            _columns(moves, ("sess", "t0", "t1", "pose", "settled", "timeout")))


def _extract_health(la, path, n_markers, cats) -> tuple[dict, dict]:
    sessions = la.health.parse_health_log(path)
    off = _session_offset(sessions, n_markers)
    ctx = _Codes(HEALTH_CONTEXTS)
    motors = _Codes(())
    rows, batt = [], []
    for k, s in enumerate(sessions):
        for smp in s.samples:
            rows.append((smp.t, k - off, motors(f"{smp.side}{smp.index}"), ctx(smp.context),
                         _num(smp.port), _num(smp.temp_c), _num(smp.current_ma),
                         _num(smp.power_w), _num(smp.efficiency_pct), _flag(smp.over_temp)))
        for b in s.battery:
            batt.append((b.t, k - off, ctx(b.context), _num(b.millivolts), _num(b.milliamps),
                         _num(b.capacity_pct), _num(b.temp_c)))
    cats["health.motor"], cats["health.context"] = motors.names, ctx.names
    return (_columns(rows, ("t", "sess", "motor", "context", "port", "temp", "current",
                            "power", "eff", "ovt")),
            _columns(batt, ("t", "sess", "context", "mv", "ma", "pct", "temp")))


_TW_FIELDS = ("vert", "lat", "dvert", "dlat", "ddrive", "vok", "lok")


def _extract_odometry(la, path, min_ticks: int = 20) -> tuple[dict, dict]:
    """Per run label: per-tick odometry internals (aligned with RunData's ticks) and the
    metrics that summarise them."""
    streams, metrics = {}, {}
    for session in la.parser.parse_log(path):
        for run in session.runs:
            if len(run.ticks) < min_ticks:
                continue
            ticks = run.ticks
            cols = {}
            if any(tk.tracking_wheel for tk in ticks):
                for f in _TW_FIELDS:
                    cols[f"tw_{f}"] = np.array(
                        [_num(tk.tracking_wheel.get(f)) if tk.tracking_wheel else math.nan
                         for tk in ticks])
            for side, attr in (("l", "left_positions"), ("r", "right_positions")):
                rows = [getattr(tk, attr) for tk in ticks]
                width = max((len(r) for r in rows if r), default=0)
                for i in range(width):
                    cols[f"pos_{side}{i}"] = np.array(
                        [_num(r[i]) if r and i < len(r) else math.nan for r in rows])
            if any(tk.cum_left is not None for tk in ticks):
                cols["cum_l"] = np.array([_num(tk.cum_left) for tk in ticks])
                cols["cum_r"] = np.array([_num(tk.cum_right) for tk in ticks])
            if not cols:
                continue
            streams[run.label] = cols
            twa = la.metrics.tracking_wheel_agreement(run)
            ed = la.metrics.encoder_disagreement(run)
            metrics[run.label] = {
                "ticks": len(ticks),
                "tracking_wheel": {k: v for k, v in twa.items()
                                   if isinstance(v, (int, float))},
                "encoders": {side: {"channels": list(d.get("channels", [])),
                                    "net_divergence_in": d.get("net_divergence_in"),
                                    "slip_fraction": d.get("slip_fraction")}
                             for side, d in ed.items()},
            }
    return streams, metrics


def extract(path: Path) -> tuple[dict[str, dict[str, np.ndarray]], dict]:
    """Every subsystem stream of a log as numpy columns, plus metadata (see module doc).

    Returns ``(streams, meta)``: ``streams["lift"]["winch_act"]`` etc. (absolute log
    times in ``t``, logger-session ordinal in ``sess``), odometry internals under
    ``streams["odo:<label>"]``; ``meta`` holds the category names, marker map and
    per-run odometry metrics.
    """
    la = _log_analysis()
    path = Path(path)
    data = path.read_bytes()  # the one read of a (possibly remote) log
    n_markers, robot_to_logger = _markers(data)
    has_odo = b"TRACKWHEEL" in data or b"Positions:" in data or b"Left: " in data
    cats: dict[str, list[str]] = {}
    streams: dict[str, dict[str, np.ndarray]] = {}
    fd, tmp_name = tempfile.mkstemp(prefix="subsys-", suffix=".txt", dir=cache_dir())
    tmp = Path(tmp_name)
    try:
        with os.fdopen(fd, "wb") as fh:
            fh.write(data)
        del data
        streams["lift"] = _extract_lift(la, tmp, n_markers, cats)
        streams["roller"], streams["optical"], streams["lockout"] = _extract_roller(
            la, tmp, n_markers, cats)
        streams["chain"], streams["chain_moves"] = _extract_chain(la, tmp, n_markers, cats)
        streams["health"], streams["battery"] = _extract_health(la, tmp, n_markers, cats)
        odo_metrics = {}
        if has_odo:
            odo, odo_metrics = _extract_odometry(la, tmp)
            for label, cols in odo.items():
                streams[f"odo:{label}"] = cols
    finally:
        try:
            tmp.unlink()
        except OSError:
            pass
    meta = {"cats": cats, "n_markers": n_markers, "robot_to_logger": robot_to_logger,
            "odo_metrics": odo_metrics}
    return streams, meta


# ------------------------------------------------------------ cache

class SubsystemCache:
    """``extract`` results on disk (npz per log) and in memory (LRU). Thread-safe."""

    MEMORY_LOGS = 12

    def __init__(self, folder: Path | None = None):
        self._folder = Path(folder) if folder else None
        self._memory: OrderedDict[str, tuple[dict, dict]] = OrderedDict()
        self._lock = threading.Lock()
        self._log_locks: dict[str, threading.Lock] = {}
        self.hits = {"memory": 0, "disk": 0, "parsed": 0}

    @property
    def folder(self) -> Path:
        # resolved late: tests point LOG_VIEWER_CACHE elsewhere after import
        folder = self._folder or cache_dir() / "subsystems"
        folder.mkdir(parents=True, exist_ok=True)
        return folder

    @staticmethod
    def fingerprint(path: Path) -> str:
        import hashlib  # noqa: PLC0415

        st = path.stat()
        raw = f"{path.name}|{st.st_size}|{st.st_mtime_ns}|{SUBSYS_CACHE_VERSION}"
        return hashlib.sha1(raw.encode()).hexdigest()[:16]

    def _file(self, path: Path, fp: str) -> Path:
        return self.folder / f"{path.name.replace('.', '_')}-{fp}.npz"

    def load(self, path: Path) -> tuple[dict, dict]:
        path = Path(path)
        fp = self.fingerprint(path)
        key = f"{path.name}|{fp}"
        with self._lock:
            if key in self._memory:
                self._memory.move_to_end(key)
                self.hits["memory"] += 1
                return self._memory[key]
            log_lock = self._log_locks.setdefault(key, threading.Lock())
        with log_lock:
            with self._lock:
                if key in self._memory:
                    return self._memory[key]
            file = self._file(path, fp)
            result = None
            if file.is_file():
                try:
                    result = self._read(file)
                    self.hits["disk"] += 1
                except Exception:
                    logger.exception("Subsystem cache %s unreadable; re-parsing", file)
            if result is None:
                result = extract(path)
                self.hits["parsed"] += 1
                try:
                    self._write(file, *result)
                    self._prune(path, keep=file)
                except OSError:
                    logger.exception("Could not write the subsystem cache %s", file)
            with self._lock:
                self._memory[key] = result
                while len(self._memory) > self.MEMORY_LOGS:
                    self._memory.popitem(last=False)
            return result

    def _prune(self, path: Path, keep: Path) -> None:
        for old in self.folder.glob(f"{path.name.replace('.', '_')}-*.npz"):
            if old != keep:
                try:
                    old.unlink()
                except OSError:
                    pass

    @staticmethod
    def _write(file: Path, streams: dict, meta: dict) -> None:
        arrays: dict[str, np.ndarray] = {}
        layout: dict[str, list[list[str]]] = {}
        for name, cols in streams.items():
            layout[name] = []
            for field_name, arr in cols.items():
                key = f"a{len(arrays)}"
                arrays[key] = np.asarray(arr, dtype=float)
                layout[name].append([field_name, key])
        text = json.dumps({"meta": meta, "layout": layout}, allow_nan=True)
        arrays["__meta__"] = np.frombuffer(text.encode("utf-8"), dtype=np.uint8)
        tmp = file.with_suffix(".tmp")
        with open(tmp, "wb") as fh:
            np.savez(fh, **arrays)
        tmp.replace(file)

    @staticmethod
    def _read(file: Path) -> tuple[dict, dict]:
        with np.load(file, allow_pickle=False) as z:
            info = json.loads(bytes(z["__meta__"]).decode("utf-8"))
            streams = {name: {f: z[k] for f, k in fields}
                       for name, fields in info["layout"].items()}
        return streams, info["meta"]

    def clear(self) -> None:
        with self._lock:
            self._memory.clear()


CACHE = SubsystemCache()

# ------------------------------------------------------------ per-run slicing


def logger_session(meta: dict, label: str) -> int | None:
    """The logger-session ordinal a run (by label "s<N>r<M>") belongs to."""
    m = _LABEL_RE.match(label)
    if not m:
        return None
    n = int(m.group(1))
    robot = meta.get("robot_to_logger", [])
    return robot[n] if n < len(robot) else None


def _window(cols: dict, sess: int, t0: float, t1: float) -> np.ndarray:
    t = cols["t"]
    return np.flatnonzero((cols["sess"] == sess) & (t >= t0) & (t <= t1))


def break_gaps(t: np.ndarray, cols: dict[str, np.ndarray], gap: float):
    """Insert a NaN row wherever consecutive samples are more than `gap` s apart, so
    lines do not bridge a stretch the stream was silent."""
    if len(t) < 2:
        return t, cols
    idx = np.flatnonzero(np.diff(t) > gap) + 1
    if not len(idx):
        return t, cols
    t2 = np.insert(t, idx, t[idx - 1] + 1e-4)
    return t2, {k: np.insert(v.astype(float), idx, np.nan) for k, v in cols.items()}


def sample_spans(t: np.ndarray, mask: np.ndarray, dt: float) -> list[tuple[float, float]]:
    """Spans of samples where mask is true, each sample holding for `dt` s (or until
    the next sample, whichever is sooner)."""
    mask = np.asarray(mask, dtype=bool) & np.isfinite(t)
    if not mask.any():
        return []
    edges = np.flatnonzero(np.diff(np.concatenate(([0], mask.view(np.int8), [0]))))
    out = []
    for a, b in zip(edges[::2], edges[1::2] - 1):
        end = float(t[b]) + dt
        if b + 1 < len(t) and np.isfinite(t[b + 1]):
            end = min(end, float(t[b + 1]))
        out.append((float(t[a]), end))
    return out


def _slice(streams, name, sess, run, gap, extra_t=0.0):
    cols = streams.get(name)
    if not cols or not len(cols.get("t", ())):
        return None
    idx = _window(cols, sess, run.t_start_abs - extra_t, run.t_end_abs + extra_t)
    if not len(idx):
        return None
    t = cols["t"][idx] - run.t0
    fields = {k: v[idx] for k, v in cols.items() if k not in ("t", "sess")}
    t, fields = break_gaps(t, fields, gap)
    out = {"t": t}
    out.update(fields)
    return out


def _lift(streams, meta, sess, run):
    d = _slice(streams, "lift", sess, run, GAP_FAST)
    if d is None:
        return None
    state_names = meta["cats"].get("lift.state", list(LIFT_STATES))
    height_move = state_names.index("HEIGHT_MOVE") if "HEIGHT_MOVE" in state_names else -1
    with np.errstate(invalid="ignore"):
        d["winch_tgt_hm"] = np.where(d["state"] == height_move, d["winch_tgt"], np.nan)
        for k in ("tower", "loader"):
            d[f"{k}_mm"] = np.where(d[k] >= NO_OBJECT_MM, np.nan, d[k])
        piston = d["clamp_piston"]
        # piston on the clamp-target scale: 0 = closed, 4 = open
        d["piston_open"] = np.where(np.isfinite(piston), (1.0 - piston) * 4.0, np.nan)
        d["claw_cmd"] = np.where(np.isfinite(d["clamp_mv"]), d["clamp_mv"], d["roller_mv"])
        d["spans_unowned"] = sample_spans(d["t"], (d["winch_mv"] != 0) & (d["own"] == 0),
                                          DT_FAST)
        d["spans_pto_intake"] = sample_spans(d["t"], d["own"] == 0, DT_FAST)
        d["spans_claw_moving"] = sample_spans(d["t"], d["clamp_done"] == 0, DT_FAST)
    d["names"] = {k.split(".", 1)[1]: v for k, v in meta["cats"].items()
                  if k.startswith("lift.")}
    return d


def _roller(streams, meta, sess, run):
    d = _slice(streams, "roller", sess, run, GAP_FAST)
    if d is None:
        return None
    with np.errstate(invalid="ignore"), warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # all-NaN columns at gap rows
        d["mv_mean"] = np.nanmean(np.abs(np.vstack([d["mv0"], d["mv1"], d["mv2"]])), axis=0)
    src_names = meta["cats"].get("roller.src", list(ROLLER_SOURCES))
    roller_code = src_names.index("ROLLER") if "ROLLER" in src_names else -1
    d["spans_roller"] = sample_spans(d["t"], d["src"] == roller_code, DT_FAST)
    d["names"] = {k.split(".", 1)[1]: v for k, v in meta["cats"].items()
                  if k.startswith("roller.")}
    return d


def _optical(streams, meta, sess, run):
    d = _slice(streams, "optical", sess, run, GAP_SLOW)
    if d is None:
        return None
    lock = streams.get("lockout") or {}
    t_lo, t_hi = run.t_start_abs, run.t_end_abs
    for code, sensor in enumerate(("a", "b")):
        spans = []
        if lock and len(lock.get("t0", ())):
            for s, k, a, dur in zip(lock["sess"], lock["sensor"], lock["t0"], lock["dur"]):
                if s != sess or k != code:
                    continue
                b = a + max(dur, DT_SLOW)
                if b < t_lo or a > t_hi:
                    continue
                spans.append((max(a, t_lo) - run.t0, min(b, t_hi) - run.t0))
        d[f"spans_lock_{sensor}"] = spans
    return d


def _chain(streams, meta, sess, run):
    d = _slice(streams, "chain", sess, run, GAP_FAST)
    if d is None:
        return None
    moves = streams.get("chain_moves") or {}
    spans, timeouts, timeout_events = [], [], []
    pose_names = meta["cats"].get("chain.pose", list(CHAIN_POSES))
    if moves and len(moves.get("t0", ())):
        for s, a, b, to, pose in zip(moves["sess"], moves["t0"], moves["t1"], moves["timeout"],
                                     moves["pose"]):
            if s != sess or b < run.t_start_abs or a > run.t_end_abs:
                continue
            span = (max(a, run.t_start_abs) - run.t0, min(b, run.t_end_abs) - run.t0 + DT_FAST)
            spans.append(span)
            if to == 1:
                timeouts.append(span)
                code = int(pose) if np.isfinite(pose) else -1
                name = pose_names[code] if 0 <= code < len(pose_names) else "?"
                timeout_events.append((span[1] - DT_FAST, f"move to {name} timed out: settled "
                                       f"outside {CHAIN_TOLERANCE_DEG:g} deg after "
                                       f"{(b - a) * 1000:.0f} ms"))
    d["spans_moves"] = spans
    d["spans_timeouts"] = timeouts
    d["timeout_events"] = timeout_events
    d["names"] = {k.split(".", 1)[1]: v for k, v in meta["cats"].items()
                  if k.startswith("chain.")}
    claw_names = meta["cats"].get("chain.claw", list(CLAW_STATES))
    open_code = claw_names.index("OPEN") if "OPEN" in claw_names else -1
    state_names = meta["cats"].get("chain.state", list(CHAIN_STATES))
    clamping = state_names.index("CLAMPING") if "CLAMPING" in state_names else -1
    d["spans_claw_open"] = sample_spans(d["t"], d["claw"] == open_code, DT_FAST)
    d["spans_clamping"] = sample_spans(d["t"], d["state"] == clamping, DT_FAST)
    return d


def _health(streams, meta, sess, run, la):
    cols = streams.get("health")
    if not cols or not len(cols.get("t", ())):
        return None
    idx = _window(cols, sess, run.t_start_abs, run.t_end_abs)
    if not len(idx):
        return None
    names = meta["cats"].get("health.motor", [])
    motors = {}
    for code in sorted(set(cols["motor"][idx].astype(int).tolist())):
        name = names[code] if code < len(names) else f"M{code}"
        sel = idx[cols["motor"][idx] == code]
        ports = cols["port"][sel]
        port = next((int(p) for p in ports if np.isfinite(p)), None)
        if port is None and len(name) >= 2 and name[1:].isdigit():
            port = la.config.drive_port(name[0], int(name[1:]))
        t = cols["t"][sel] - run.t0
        f = {k: cols[k][sel] for k in ("temp", "current", "power", "eff", "ovt")}
        with np.errstate(invalid="ignore", divide="ignore"):
            # MotorSample.volts: P / I, NaN below 100 mA where the quotient is noise
            f["volts"] = np.where(f["current"] >= 100, f["power"] / (f["current"] / 1000.0),
                                  np.nan)
        t, f = break_gaps(t, f, GAP_SLOW)
        f["t"] = t
        f["port"] = port
        f["label"] = name + (f" (port {port})" if port is not None else "")
        f["spans_ovt"] = sample_spans(t, f["ovt"] == 1, DT_SLOW)
        motors[name] = f
    return motors


def _battery(streams, meta, sess, run):
    d = _slice(streams, "battery", sess, run, GAP_SLOW)
    if d is None:
        return None
    d["volts"] = d["mv"] / 1000.0
    d["amps"] = d["ma"] / 1000.0
    return d


class _Tick(SimpleNamespace):
    pass


def _walls(run, la):
    """metrics.wall_samples / stop_windows over the run's own arrays, on the tick grid."""
    if not any(run.has(f"dist_{s}") for s in ("front", "back", "left", "right")):
        return None
    t = run.t
    x, y, th = run["x"], run["y"], run["theta"]
    gx, gy, gth = run["gx"], run["gy"], run["gtheta"]
    dists = {s: run[f"dist_{s}"] for s in ("front", "back", "left", "right")}
    ticks = []
    for i in range(len(t)):
        dm = {s: int(v[i]) for s, v in dists.items() if np.isfinite(v[i])}
        pose = (float(x[i]), float(y[i]), float(th[i])) if np.isfinite(x[i]) else None
        goal = (float(gx[i]), float(gy[i]), float(gth[i])) if np.isfinite(gx[i]) else None
        ticks.append(_Tick(t=float(t[i]), pose=pose, goal=goal, distance_mm=dm or None))
    fake = SimpleNamespace(ticks=ticks, resets=[], robot=run.robot)
    samples = la.metrics.wall_samples(fake)
    index = {round(float(v), 6): i for i, v in enumerate(t)}
    out = {"t": t, "sensors": {}}
    for s in samples:
        i = index.get(round(s.t, 6))
        if i is None:
            continue
        key = f"{s.axis}_{s.sensor}"
        arr = out["sensors"].setdefault(key, np.full(len(t), np.nan))
        arr[i] = s.error_in
    stops = la.metrics.stop_windows(fake)
    out["spans_stops"] = [(float(t[a]), float(t[b - 1])) for a, b in stops]
    for axis in ("x", "y"):
        for applied in (True, False):
            rs = [r for r in run.resets
                  if r.get("axis") == axis and bool(r.get("applied")) == applied
                  and r.get("correction_in") is not None and math.isfinite(r["correction_in"])]
            st, sy, ev = [], [], []
            for r in rs:
                st += [r["t"], r["t"], r["t"]]
                sy += [0.0, r["correction_in"], math.nan]
                sensor = r.get("sensor_in")
                text = (f"{axis.upper()} reset {'applied' if applied else 'refused'}: "
                        f"{r['correction_in']:+.2f} in")
                if sensor is not None and math.isfinite(sensor):
                    text += f" (sensor {sensor:.1f} in)"
                ev.append((float(r["t"]), text))
            out[f"resets_{axis}_{'applied' if applied else 'refused'}"] = (
                np.array(st, float), np.array(sy, float))
            out[f"reset_events_{axis}_{'applied' if applied else 'refused'}"] = ev
    # raw readings in mm, sentinels (-1 none, 9999 nothing, PROS_ERR) as gaps
    for s, v in dists.items():
        with np.errstate(invalid="ignore"):
            ok = (v >= 0) & (v < NO_OBJECT_MM)
        out[f"raw_{s}"] = np.where(ok, v, np.nan) if ok.any() else None
    return out


def _odometry(streams, meta, run, la):
    cols = streams.get(f"odo:{run.key.label}")
    if not cols:
        return None
    n = len(run.t)
    if any(len(v) != n for v in cols.values()):
        logger.warning("Odometry internals of %s do not line up with its ticks", run.key)
        return None
    out = {"t": run.t}
    m = meta.get("odo_metrics", {}).get(run.key.label, {})
    out["metrics"] = m
    if "tw_dvert" in cols:
        dvert, ddrive, dlat = cols["tw_dvert"], cols["tw_ddrive"], cols["tw_dlat"]
        vok, lok = cols["tw_vok"], cols["tw_lok"]
        # the ticks tracking_wheel_agreement sums over
        used = (vok == 1) & np.isfinite(dvert) & np.isfinite(ddrive)
        lat_used = (lok == 1) & np.isfinite(dlat)
        has_line = np.isfinite(cols["tw_vok"])
        wheel = np.cumsum(np.where(used, dvert, 0.0))
        drive = np.cumsum(np.where(used, ddrive, 0.0))
        lateral = np.cumsum(np.where(lat_used, dlat, 0.0))
        for arr in (wheel, drive, lateral):
            arr[~has_line] = np.nan
        out["tw_wheel_net"], out["tw_drive_net"], out["tw_lat_net"] = wheel, drive, lateral
        out["tw_gap"] = drive - wheel
        dt = np.diff(run.t, prepend=np.nan)
        dt[~((dt > 0) & (dt <= 0.1))] = np.nan
        with np.errstate(invalid="ignore"):
            out["tw_v_wheel"] = np.where(used, dvert / dt, np.nan)
            out["tw_v_drive"] = np.where(used, ddrive / dt, np.nan)
            out["tw_v_lat"] = np.where(lat_used, dlat / dt, np.nan)
        out["spans_fallback"] = sample_spans(run.t, has_line & (vok != 1), DT_FAST)
        out["spans_lat_fallback"] = sample_spans(run.t, has_line & (lok != 1), DT_FAST)
    ipt = la.config.INCHES_PER_TICK
    enc = m.get("encoders", {})
    for side, short in (("left", "l"), ("right", "r")):
        live = enc.get(side, {}).get("channels") or []
        mats = [cols[f"pos_{short}{i}"] for i in live if f"pos_{short}{i}" in cols]
        if len(mats) >= 2:
            arr = np.vstack(mats)
            first = np.array([row[np.isfinite(row)][0] if np.isfinite(row).any() else np.nan
                              for row in arr])
            rel = arr - first[:, None]
            with np.errstate(invalid="ignore"):
                out[f"enc_div_{short}"] = (np.max(rel, axis=0) - np.min(rel, axis=0)) * ipt
            out[f"enc_motors_{short}"] = len(mats)
    if "cum_l" in cols:
        out["cum_l"], out["cum_r"] = cols["cum_l"], cols["cum_r"]
    return out


def prepare(run) -> None:
    """Lane prepare hook (worker thread): fill ``run.extras["subsys"]`` once."""
    if "subsys" in run.extras:
        return
    la = _log_analysis()
    streams, meta = CACHE.load(run.log_path)
    sess = logger_session(meta, run.key.label)
    out: dict = {"session": sess}
    if sess is not None:
        out["lift"] = _lift(streams, meta, sess, run)
        out["roller"] = _roller(streams, meta, sess, run)
        out["optical"] = _optical(streams, meta, sess, run)
        out["chain"] = _chain(streams, meta, sess, run)
        out["health"] = _health(streams, meta, sess, run, la)
        out["battery"] = _battery(streams, meta, sess, run)
    out["walls"] = _walls(run, la)
    out["odometry"] = _odometry(streams, meta, run, la)
    run.extras["subsys"] = out


def get(run, name: str):
    """A prepared stream of a run, or None (not prepared, or the log lacks it)."""
    sub = run.extras.get("subsys")
    return sub.get(name) if sub else None
