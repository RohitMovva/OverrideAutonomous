"""Events panel data: one raw log read into compact per-line arrays, every line
classified into a category, the action dumps folded into one entry each.

No Qt here (the read runs in a worker thread and is unit-tested on its own).

``read_log(path)`` returns a ``LogLines``: per entry (one per raw line, in file order)

- ``t``      log time, s since boot (``[HH:MM:SS.mmm]``, the parser's formula, so it
             compares exactly with ``RunData.t0`` / ``t_start_abs`` / ``t_end_abs``)
- ``level``  index into ``LEVELS``
- ``cat``    index into ``CATEGORIES``
- ``msg``    index into ``LogLines.msgs`` (interned message text; an action header's
             text is the decoded action, its ``Action: x`` lines keep their own text)
- ``run_spans``: run label (``"s0r0"``, as ``log_analysis.parser`` labels them) ->
  ``(first, end)`` entry range from its ``Initial pose`` line to the next run, session
  or boot; ``boot_starts``: entry index where each boot segment starts (a file that
  holds several boots restarts its clock).

``run_regions(lines, label, t_end_abs)`` splits a run into ``pre`` (since the
previous run or the boot), ``run`` (its ``Initial pose`` line .. last line at or before
``t_end_abs``) and ``post`` (until the next run or boot) entry ranges.

``LineCache`` keeps recent reads in memory keyed by (name, size, mtime_ns).
"""

from __future__ import annotations

import math
import re
import threading
from collections import OrderedDict
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

LINE_RE = re.compile(r"^\[(\d{2}):(\d{2}):(\d{2})\.(\d{3})\] \[(\w+)\] (.*)$")
_ACTION_HEAD = re.compile(r"^Executing action with (\d+) parameters$")
_INITIAL_POSE = "Initial pose:"
_SESSION = "Robot initialized"

#: level names; "RAW" is a line without the ``[time] [LEVEL]`` prefix (kept as is)
LEVELS = ("LOG", "INFO", "WARNING", "ERROR", "DEBUG", "RAW")
LEVEL_INDEX = {name: i for i, name in enumerate(LEVELS)}
LV_WARNING = LEVEL_INDEX["WARNING"]
LV_ERROR = LEVEL_INDEX["ERROR"]
LV_RAW = LEVEL_INDEX["RAW"]
#: short level text for the table
LEVEL_SHORT = {"LOG": "log", "INFO": "info", "WARNING": "WARN", "ERROR": "ERROR",
               "DEBUG": "debug", "RAW": "raw"}


@dataclass(frozen=True)
class Category:
    key: str
    label: str
    default: bool  # shown by default
    telemetry: bool  # a per-tick stream (lives in the Telemetry menu, not a chip)
    description: str


CATEGORIES: tuple[Category, ...] = (
    Category("error", "Errors", True, False, "[ERROR] lines"),
    Category("warning", "Warnings", True, False, "[WARNING] lines"),
    Category("action", "Actions", True, False,
             "Action points: 'Executing action with N parameters' and its N values, one row"),
    Category("lift", "Lift", True, False, "Lift state changes, PTO shifts, wait_lift holds"),
    Category("roller", "Roller", True, False, "RollerMech and roller-force messages"),
    Category("intake", "Intake", True, False, "Intake state changes"),
    Category("chainbar", "Chainbar", True, False, "Chainbar moves and claw"),
    Category("reset", "Resets", True, False,
             "Distance resets: DISTANCE RESET, sensor readings, windows, corrections"),
    Category("init", "Init / route", True, False,
             "Boot, initialize, BUILD stamp, route selector, program start, run start and end"),
    Category("state", "Comp state", True, False,
             "COMPSTATE lines: the competition mode the brain entered (disabled, "
             "autonomous, opcontrol...), which is what ends a run cut by field control"),
    Category("other", "Other", True, False, "Any line no other category claims"),
    Category("pid", "PID resets", False, False,
             "'PID Controller reset' lines (about seven a run; noise unless a controller "
             "is suspect)"),
    Category("health", "DRIVEHEALTH", False, True, "Drive motor and battery health"),
    Category("heartbeat", "Heartbeat", False, True, "hb count= heap / loop period lines"),
    Category("liftdbg", "LIFTDBG", False, True, "Lift state per tick"),
    Category("rollerdbg", "ROLLERDBG / OPT", False, True, "Roller motor and optical sensors per tick"),
    Category("chaindbg", "CHAINDBG", False, True, "Chainbar per tick"),
    Category("sensors", "DISTREAD / TRACKWHEEL", False, True, "Distance sensors and tracking wheels per tick"),
    Category("tick", "Control tick", False, True,
             "Pose, Goal, Voltages, wheel velocities, RAMSETE, MP, odometry, PID output"),
    Category("drivectl", "DRIVECTL", False, True,
             "Controller terms per tick: sample index, feedforward, feedback, integral, "
             "scrub term, demand before desaturation"),
    Category("action_raw", "Action values", False, True,
             "The raw 'Action: x' lines (already folded into the action rows)"),
)
CAT_INDEX = {c.key: i for i, c in enumerate(CATEGORIES)}
#: categories added after the Events dock started saving which ones are shown: a saved
#: setting from before them does not hide them (they take their default)
ADDED_2026_11_11 = frozenset({"state", "drivectl"})

# First word of the message -> category (the fast path)
_FIRST_WORD = {
    "Pose:": "tick", "Goal:": "tick", "Voltages:": "tick", "Left": "tick", "Right": "tick",
    "Left:": "tick", "Ramsete": "tick", "MP": "tick", "DeltaLeft:": "tick", "Delta": "tick",
    "DeltaX:": "tick", "IMU": "tick", "Heading:": "tick", "Forward": "tick",
    "Velocity:": "tick",
    "TRACKWHEEL": "sensors", "DISTREAD": "sensors",
    "LIFTDBG": "liftdbg", "ROLLERDBG": "rollerdbg", "ROLLEROPT": "rollerdbg",
    "CHAINDBG": "chaindbg", "DRIVEHEALTH": "health", "hb": "heartbeat",
    "DRIVECTL": "drivectl", "COMPSTATE": "state", "BUILD": "init",
    "Action:": "action_raw", "Executing": "action",
    "Lift": "lift", "PTO": "lift", "wait_lift:": "lift", "wait_lift": "lift",
    "RollerMech": "roller", "Roller": "roller",
    "Intake": "intake",
    "Chainbar": "chainbar",
    "DISTANCE": "reset", "Distance": "reset", "resettingX:": "reset",
    "sensorToWall:": "reset", "Beam": "reset",
    "init:": "init", "RouteSelector:": "init", "Program": "init", "Starting": "init",
    "Initial": "init", "Route": "init", "Has": "init", "Build": "init", "===": "init",
    "Logger": "init", "Log": "init", "Following": "init", "Trajectory": "init",
}
# Prefixes checked when the first word is ambiguous or unknown
_PREFIXES = (
    ("PID Controller reset", "pid"),
    ("PID Output", "tick"),
    ("PID Controller initialized", "init"),
    ("Robot initialized", "init"),
    ("Robot heading", "reset"),
)
_FIRST_CAT = {w: CAT_INDEX[c] for w, c in _FIRST_WORD.items()}
_PREFIX_CAT = tuple((p, CAT_INDEX[c]) for p, c in _PREFIXES)
_ERROR_CAT = CAT_INDEX["error"]
_WARNING_CAT = CAT_INDEX["warning"]
_OTHER_CAT = CAT_INDEX["other"]
_ACTION_CAT = CAT_INDEX["action"]
_ACTION_RAW_CAT = CAT_INDEX["action_raw"]


def classify(level: str, msg: str) -> int:
    """Category index of one line (the level wins for warnings and errors)."""
    if level == "ERROR":
        return _ERROR_CAT
    if level == "WARNING":
        return _WARNING_CAT
    for prefix, cat in _PREFIX_CAT:
        if msg.startswith(prefix):
            return cat
    first = msg.split(" ", 1)[0]
    return _FIRST_CAT.get(first, _OTHER_CAT)


# ------------------------------------------------------------------ actions

#: (slot name, value meanings) in VexAutonomousPlanner/docs/action-slots.md order.
#: None for a slot whose value is a number (lift_height: winch degrees).
ACTION_SLOTS: tuple[tuple[str, dict | None], ...] = (
    ("intake", {0: "off", 1: "intake", 2: "outtake"}),
    ("lift_state", {-1: "home", 1: "score", 2: "matchload", 3: "close claw", 4: "matchload",
                    5: "matchload, raise while closing", 6: "matchload, claw closed",
                    7: "open claw"}),
    ("right_reset", {1: "reset"}),
    ("left_reset", {1: "reset"}),
    ("front_reset", {}),
    ("lift_height", None),
    ("intake_lift", {1: "raise", -1: "lower"}),
    ("roller", {1: "enable", 2: "enable + force PTO", -1: "disable"}),
    ("wait_lift", {1: "hold"}),
    ("chainbar", {1: "STACK", 2: "PIN", 3: "ALLIANCE_EMPTY", 4: "ALLIANCE_PIN",
                  5: "NEUTRAL_PIN", -1: "DORMANT"}),
    ("sticks", {1: "up", -1: "down"}),
)


def _num(v: float) -> str:
    return str(int(v)) if math.isfinite(v) and v == int(v) else f"{v:g}"


def describe_action(values: list[float]) -> str:
    """One line for an action point: the slots that do something, then the raw values.

    ``intake`` is always shown (0 is a real command: off); other slots only when
    non-zero, since 0 means "no command" for them.
    """
    parts = []
    for i, v in enumerate(values):
        if i < len(ACTION_SLOTS):
            name, meanings = ACTION_SLOTS[i]
        else:
            name, meanings = f"slot{i}", {}
        if v == 0 and i != 0:
            continue
        if meanings is None:
            parts.append(f"{name}={_num(v)} deg")
            continue
        meaning = meanings.get(int(v)) if math.isfinite(v) and v == int(v) else None
        if i == 0:
            parts.append(f"intake {meaning or _num(v)}")
        elif meaning:
            parts.append(f"{name}={_num(v)} {meaning}")
        else:
            parts.append(f"{name}={_num(v)}" + (" reset" if name == "front_reset" else ""))
    raw = " ".join(_num(v) for v in values)
    return f"Action: {', '.join(parts) if parts else 'no command'}   [{raw}]"


# ------------------------------------------------------------------ reading

@dataclass
class LogLines:
    name: str
    t: np.ndarray  # float64, s since boot
    level: np.ndarray  # int8
    cat: np.ndarray  # int8
    msg: np.ndarray  # int32 into msgs
    msgs: list[str]
    #: int32 per entry: equal for warnings / errors that differ only in their numbers;
    #: any other line's shape is its exact text
    shape: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=np.int32))
    run_spans: dict[str, tuple[int, int]] = field(default_factory=dict)
    boot_starts: list[int] = field(default_factory=list)
    read_s: float = 0.0

    def __len__(self) -> int:
        return len(self.t)

    def text(self, i: int) -> str:
        return self.msgs[int(self.msg[i])]

    def raw(self, i: int, original_action: bool = True) -> str:
        """The line as it is in the file (an action header gets its original text back)."""
        lv = LEVELS[int(self.level[i])]
        msg = self.text(i)
        if lv == "RAW":
            return msg
        if original_action and int(self.cat[i]) == _ACTION_CAT and msg.startswith("Action: "):
            n = self.action_count(i)
            msg = f"Executing action with {n} parameters"
        return f"[{format_clock(float(self.t[i]))}] [{lv}] {msg}"

    def action_count(self, i: int) -> int:
        """How many ``Action:`` lines follow the action header at entry i."""
        n = 0
        j = i + 1
        while j < len(self.cat) and int(self.cat[j]) == _ACTION_RAW_CAT:
            n += 1
            j += 1
        return n


def format_clock(t: float) -> str:
    ms = int(round(t * 1000))
    h, ms = divmod(ms, 3_600_000)
    m, ms = divmod(ms, 60_000)
    s, ms = divmod(ms, 1000)
    return f"{h:02d}:{m:02d}:{s:02d}.{ms:03d}"


def read_log(path: Path) -> LogLines:
    """Read and classify every line of a log (run it off the UI thread)."""
    import time as _time

    started = _time.perf_counter()
    path = Path(path)
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        text = fh.read()
    raw_lines = text.splitlines()
    n = len(raw_lines)
    t = np.empty(n, dtype=np.float64)
    level = np.empty(n, dtype=np.int8)
    cat = np.empty(n, dtype=np.int8)
    msg = np.empty(n, dtype=np.int32)
    msgs: list[str] = []
    msg_cat: list[int] = []  # category of each message's first line
    intern: dict[str, int] = {}
    run_spans: dict[str, tuple[int, int]] = {}
    boot_starts = [0]

    level_index = LEVEL_INDEX
    match = LINE_RE.match
    first_cat = _FIRST_CAT
    prefix_cat = _PREFIX_CAT
    k = 0  # entries written
    last_t = 0.0
    session = -1
    runs_in_session = 0
    open_run: str | None = None
    action_at = -1  # entry of the action header being filled
    action_left = 0
    action_values: list[float] = []

    def close_action():
        nonlocal action_at, action_left, action_values
        if action_at >= 0:
            text_ = describe_action(action_values)
            mid = intern.get(text_)
            if mid is None:
                mid = intern[text_] = len(msgs)
                msgs.append(text_)
                msg_cat.append(_ACTION_CAT)
            msg[action_at] = mid
        action_at = -1
        action_left = 0
        action_values = []

    for raw in raw_lines:
        m = match(raw.strip())
        if m is None:
            stripped = raw.strip()
            if not stripped:
                continue
            ti, lv, text_, ci = last_t, LV_RAW, stripped, _OTHER_CAT
        else:
            hh, mm, ss, ms, lvname, text_ = m.groups()
            ti = int(hh) * 3600 + int(mm) * 60 + int(ss) + int(ms) / 1000.0
            lv = level_index.get(lvname, LV_RAW)
            if lvname == "ERROR":
                ci = _ERROR_CAT
            elif lvname == "WARNING":
                ci = _WARNING_CAT
            else:
                ci = -1
                for prefix, c in prefix_cat:
                    if text_.startswith(prefix):
                        ci = c
                        break
                if ci < 0:
                    ci = first_cat.get(text_.split(" ", 1)[0], _OTHER_CAT)
            if ti + 1.0 < last_t and k > 0:  # the clock went back: a new boot in this file
                if open_run is not None:
                    run_spans[open_run] = (run_spans[open_run][0], k)
                    open_run = None
                boot_starts.append(k)
            last_t = ti
        # Action dump: the header, then N "Action: x" lines
        if action_left > 0:
            if ci == _ACTION_RAW_CAT:
                try:
                    action_values.append(float(text_.split(" ", 1)[1]))
                except (IndexError, ValueError):
                    action_values.append(float("nan"))
                action_left -= 1
                if action_left == 0:
                    close_action()
            else:
                close_action()
        if ci == _ACTION_CAT:
            hm = _ACTION_HEAD.match(text_)
            if hm:
                close_action()
                action_at = k
                action_left = int(hm.group(1))
                if action_left == 0:
                    text_ = describe_action([])
                    action_at = -1
        # Run boundaries, labelled like log_analysis.parser
        if text_ == _SESSION and lv != LV_RAW:
            if open_run is not None:
                run_spans[open_run] = (run_spans[open_run][0], k)
                open_run = None
            session += 1
            runs_in_session = 0
        elif session >= 0 and text_.startswith(_INITIAL_POSE) and lv != LV_RAW:
            if open_run is not None:
                run_spans[open_run] = (run_spans[open_run][0], k)
            open_run = f"s{session}r{runs_in_session}"
            runs_in_session += 1
            run_spans[open_run] = (k, -1)
        mid = intern.get(text_)
        if mid is None:
            mid = intern[text_] = len(msgs)
            msgs.append(text_)
            msg_cat.append(ci)
        t[k] = ti
        level[k] = lv
        cat[k] = ci
        msg[k] = mid
        k += 1
    close_action()
    if open_run is not None:
        run_spans[open_run] = (run_spans[open_run][0], k)
    msg = msg[:k].copy()
    lines = LogLines(name=path.name, t=t[:k].copy(), level=level[:k].copy(), cat=cat[:k].copy(),
                     msg=msg, msgs=msgs, shape=_shapes(msgs, msg_cat)[msg],
                     run_spans=run_spans, boot_starts=boot_starts)
    lines.read_s = _time.perf_counter() - started
    return lines


_NUMBER = re.compile(r"-?\d+(?:\.\d+)?")
#: Only warnings and errors fold by shape: elsewhere the numbers are the news
#: ("Intake state -> 1" then "-> 2" is a state change, not a repeat)
_SIMILAR_CATS = frozenset((_WARNING_CAT, _ERROR_CAT))


def _shapes(msgs: list[str], msg_cat: list[int]) -> np.ndarray:
    """Shape id per message: a warning's or error's text with every number replaced by
    '#'; any other message is its own shape."""
    ids: dict[str, int] = {}
    out = np.empty(len(msgs), dtype=np.int32)
    sub = _NUMBER.sub
    for i, (text, c) in enumerate(zip(msgs, msg_cat)):
        key = sub("#", text) if c in _SIMILAR_CATS else "\0" + text
        out[i] = ids.setdefault(key, len(ids))
    return out


def shape_text(text: str) -> str:
    return _NUMBER.sub("#", text)


def run_regions(lines: LogLines, label: str, t_end_abs: float) -> dict[str, tuple[int, int]] | None:
    """Entry ranges ``pre``, ``run``, ``post`` of a run (None if the label is not in the log)."""
    span = lines.run_spans.get(label)
    if span is None:
        return None
    first, end = span
    # pre: since the previous run's end (its own span end) or the start of this boot
    boot = max((b for b in lines.boot_starts if b <= first), default=0)
    prev_end = boot
    for other, (o_first, o_end) in lines.run_spans.items():
        if other != label and boot <= o_first < first:
            prev_end = max(prev_end, _run_end(lines, o_first, o_end))
    # run: up to the last line at or before t_end_abs (times rise within a run)
    run_end = first + int(np.searchsorted(lines.t[first:end], t_end_abs, side="right"))
    run_end = max(run_end, first + 1)
    return {"pre": (prev_end, first), "run": (first, run_end), "post": (run_end, end)}


def _run_end(lines: LogLines, first: int, end: int) -> int:
    """A run's end when its t_end_abs is unknown: its last Pose line (its last tick)."""
    idx = np.nonzero(lines.cat[first:end] == CAT_INDEX["tick"])[0]
    return first + int(idx[-1]) + 1 if len(idx) else end


# ------------------------------------------------------------------ cache

class LineCache:
    """Recent ``LogLines`` in memory, keyed by (name, size, mtime_ns). Thread-safe."""

    def __init__(self, size: int = 12):
        self.size = size
        self._items: OrderedDict[tuple, LogLines] = OrderedDict()
        self._lock = threading.Lock()
        self.hits = 0
        self.reads = 0

    @staticmethod
    def key_for(path: Path) -> tuple:
        st = Path(path).stat()
        return (Path(path).name, st.st_size, st.st_mtime_ns)

    def get(self, path: Path) -> LogLines:
        """From memory if the file is unchanged, else read (call from a worker)."""
        key = self.key_for(path)
        with self._lock:
            hit = self._items.get(key)
            if hit is not None:
                self._items.move_to_end(key)
                self.hits += 1
                return hit
        lines = read_log(path)
        with self._lock:
            self.reads += 1
            self._items[key] = lines
            while len(self._items) > self.size:
                self._items.popitem(last=False)
        return lines

    def peek(self, path: Path) -> LogLines | None:
        """Memory only, without touching the file (UI thread)."""
        name = Path(path).name
        with self._lock:
            for key in reversed(self._items):
                if key[0] == name:
                    return self._items[key]
        return None
