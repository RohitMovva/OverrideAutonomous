"""The lane registry: what the Lanes dock can plot.

A lane is one plot row with a shared time axis. It is described, not drawn: the
Lanes dock asks each visible lane for its series per selected run and draws them,
with the shared cursor line, hover readout and (for 2+ runs) a mean +- 1 standard
deviation band. Adding a lane never touches the plotting code.

Colours, as the planner's Motion dock: with one run shown every series has its own
hue (the lane's ``colors``, else ``palette.LANE_HUES`` / ``GROUP_HUES``; left cyan,
right purple), and a reference series named "setpoint", "target", "planned",
"profile", "ramped" or "<name> sp" takes the hue of the series before it, dimmer and
in its own (dashed) style. With several runs the run colour is what tells them apart,
and a run's series differ by line style and tone.

    from log_viewer.lanes import Lane, Series

    def _battery(run):                       # RunData -> list[Series]
        mv = run.extras.get("battery_mv")    # filled by prepare(), see below
        if mv is None:
            return []                        # [] = this run has no data for the lane
        return [Series("battery", run.t, mv)]

    LANE = Lane(id="battery", title="Battery", unit="mV", series=_battery,
                group="Health", prepare=_load_battery, visible=False)

Lane modules are listed in ``LANE_MODULES``; each defines ``lanes() -> list[Lane]``.
``path_following`` is the built-in set; ``subsystems`` loads the lift, roller,
chainbar, drive-health, wall-sensor and odometry-internals groups beside it.

Rules for a lane's callables:

- ``series(run)`` runs on the UI thread every time the selection changes: keep it
  to slicing arrays. Do slow work (parsing the raw log at ``run.log_path`` for
  another stream) in ``prepare(run)``, which runs once per loaded run in the loader's
  worker thread, and stash results in ``run.extras[<your key>]``.
- Series times are on the run's ``t`` axis (s since run start). A series may have
  its own sample times (e.g. a 50 ms stream); they need not match ``run.t``.
- Raising from either callable is caught and logged; the lane then shows no data for
  that run.
- ``prepare`` runs only while a lane that names it is shown: when such a lane is
  turned on, the Lanes dock runs it for the runs already loaded (in a worker thread,
  the lane reads "loading" meanwhile), and the loader runs it for runs loaded after.

Beyond plain lines a lane can show:

- **states**: ``Lane(categories=("IDLE", "HEIGHT_MOVE", ...))`` (or per series,
  ``Series(categories=...)``): y holds integer codes; the lane draws a step line with
  the names as y labels and the readout shows the name;
- **events**: ``Series(name, t=[], y=[], events=[(t, "text"), ...])`` draws a vertical
  tick per event, with the text on hover (a series may have both a line and events);
- **many series per run** (several runs shown): each series of a run gets a lightness
  step on top of the run colour (``Lane(tones=True)``, automatic past three series), as
  well as its ``style``, so four drive motors stay apart;
- **not logged**: ``Lane(streams=("drivectl",))`` names the log streams the lane reads
  (``index_scan.STREAMS``); when no shown run's log carries one, the lane reads "not
  logged by this log's firmware (needs DRIVECTL, firmware from 2026-11-11)" (from
  ``index_scan.STREAM_SINCE``, or ``needs=``) instead of "no data", and its toggle and
  menu entry are dimmed;
- **shade colour**: ``Series(shade_color=...)``: ``None`` (the series' colour), ``"neutral"``
  (the text colour, quiet) or a ``#rrggbb``. With two or more runs a run's spans are
  drawn as its own thin strip along the lane's bottom edge instead of tinting the whole
  lane, so three runs' spans never blend into grey.
"""

from __future__ import annotations

import importlib
import logging
from dataclasses import dataclass, field
from typing import Callable, Optional, Sequence

import numpy as np

logger = logging.getLogger(__name__)

#: style names a Series may use
STYLES = ("solid", "dash", "dot")


@dataclass
class Series:
    """One line of one run in a lane."""

    name: str  # "setpoint", "actual", "left"...: the readout and the band group by it
    t: np.ndarray  # s since run start
    y: np.ndarray
    style: str = "solid"  # one of STYLES
    band: bool = True  # include in the mean +- spread band when 2+ runs are shown
    #: shaded time spans for this series, [(t0, t1), ...] (e.g. voltage saturation)
    shade: Sequence[tuple[float, float]] = ()
    #: point events [(t, text), ...]: a vertical tick each, the text on hover
    events: Sequence[tuple[float, str]] = ()
    #: state names for integer y codes (overrides the lane's ``categories``)
    categories: Optional[Sequence[str]] = None
    #: shade colour: None = the run colour, "neutral", or "#rrggbb"
    shade_color: Optional[str] = None
    #: lightness step for this series (default: its position, when the lane uses tones)
    tone: Optional[int] = None


@dataclass
class Lane:
    id: str  # unique, stable: stored in the saved layout
    title: str
    unit: str
    series: Callable  # (RunData) -> list[Series]
    group: str = "Path following"  # the lane picker groups by this
    visible: bool = True  # shown by default
    #: (lo, hi) fixed y range; None autoscales
    y_range: Optional[tuple[float, float]] = None
    #: horizontal reference lines (e.g. 0, +-127)
    ref_lines: Sequence[float] = (0.0,)
    #: worker-thread hook, once per loaded run: (RunData) -> None
    prepare: Optional[Callable] = None
    #: format for the readout values
    fmt: str = "{:.2f}"
    description: str = ""
    min_height: int = 70
    extra: dict = field(default_factory=dict)
    #: state names: y values are integer codes 0..n-1, drawn as steps, read as names
    categories: Optional[Sequence[str]] = None
    #: a lightness step per series index on top of the run colour (automatic past 3)
    tones: bool = False
    #: the lane toggle's text in the Lanes toolbar ("" = the title)
    short: str = ""
    #: its main series' hues in a single-run view (palette.HUES names or #rrggbb);
    #: None = palette.LANE_HUES, else the group's hue
    colors: Optional[Sequence[str]] = None
    #: the log streams the lane reads (``index_scan.STREAMS`` names; any one is enough).
    #: When none of the shown runs' logs has one, the lane says it is not logged by
    #: that firmware instead of "no data", and its toggle is dimmed. () = not checked.
    streams: Sequence[str] = ()
    #: what the lane needs, for that note ("DRIVECTL, firmware from 2026-11-11");
    #: "" = built from ``index_scan.STREAM_SINCE`` for ``streams``
    needs: str = ""

    @property
    def categorical(self) -> bool:
        return bool(self.categories)

    @property
    def needs_text(self) -> str:
        """"DRIVECTL, firmware from 2026-11-11": what a log must carry for this lane."""
        if self.needs or not self.streams:
            return self.needs
        from ..index_scan import STREAM_SINCE  # noqa: PLC0415
        known = [STREAM_SINCE[s] for s in self.streams if s in STREAM_SINCE]
        if not known:
            return ""
        name, since = known[0]
        return f"{name}, firmware from {since}"



_REGISTRY: dict[str, Lane] = {}
LANE_MODULES = ("log_viewer.lanes.path_following", "log_viewer.lanes.subsystems")
_loaded = False


def register_lane(lane: Lane) -> Lane:
    """Add (or replace, by id) a lane. Order of registration is display order."""
    _REGISTRY[lane.id] = lane
    return lane


def unregister_lane(lane_id: str) -> None:
    _REGISTRY.pop(lane_id, None)


def load_lane_modules() -> None:
    """Import every module in LANE_MODULES and register its lanes() (once). A module
    that fails to import is logged and skipped, so one broken lane file never stops
    the viewer."""
    global _loaded
    if _loaded:
        return
    _loaded = True
    for name in LANE_MODULES:
        try:
            module = importlib.import_module(name)
            for lane in module.lanes():
                register_lane(lane)
        except Exception:
            logger.exception("Lane module %s failed to load", name)


def all_lanes() -> list[Lane]:
    load_lane_modules()
    return list(_REGISTRY.values())


def get_lane(lane_id: str) -> Lane | None:
    load_lane_modules()
    return _REGISTRY.get(lane_id)


def safe_series(lane: Lane, run) -> list[Series]:
    try:
        return list(lane.series(run) or [])
    except Exception:
        logger.exception("Lane %s failed on %s", lane.id, getattr(run, "key", run))
        return []


PREPARED_KEY = "_prepared"


def _hook_id(fn) -> str:
    return f"{getattr(fn, '__module__', '')}.{getattr(fn, '__qualname__', repr(fn))}"


def is_prepared(run, fn) -> bool:
    return _hook_id(fn) in run.extras.get(PREPARED_KEY, ())


def run_prepare(run, fn) -> None:
    """Run one prepare hook on a run once (any thread; failures are logged and the
    hook is still marked done, so a broken log is not re-parsed on every redraw)."""
    if is_prepared(run, fn):
        return
    try:
        fn(run)
    except Exception:
        logger.exception("Lane prepare %s failed on %s", _hook_id(fn), getattr(run, "key", run))
    run.extras.setdefault(PREPARED_KEY, set()).add(_hook_id(fn))


def prepares_for(lane_ids) -> list:
    """The distinct prepare hooks the given lanes need, in lane order."""
    out, seen = [], set()
    for lane_id in lane_ids:
        lane = get_lane(lane_id)
        if lane is None or lane.prepare is None:
            continue
        hid = _hook_id(lane.prepare)
        if hid not in seen:
            seen.add(hid)
            out.append(lane.prepare)
    return out


def prepare_lanes(run, lane_ids) -> None:
    """Run the prepare hooks of the given (shown) lanes on a run (loader worker)."""
    for fn in prepares_for(lane_ids):
        run_prepare(run, fn)


def prepare_all(run) -> None:
    """Run every lane's prepare hook on a run (scripts and tests; the viewer only
    prepares what a shown lane needs, ``prepare_lanes``)."""
    prepare_lanes(run, [lane.id for lane in all_lanes()])


def lane_categories(lane: Lane, series: Series | None = None):
    """The state names a series is read with, or None for a numeric one."""
    if series is not None and series.categories:
        return series.categories
    return lane.categories or None


def category_name(names, value: float) -> str:
    """The state name of a code (the number itself when out of range)."""
    if value != value:
        return "–"
    i = int(round(value))
    if names and 0 <= i < len(names):
        return str(names[i])
    return f"{value:.0f}"


def spans(t: np.ndarray, mask: np.ndarray) -> list[tuple[float, float]]:
    """Contiguous spans of t where mask is true (helper for Series.shade)."""
    mask = np.asarray(mask, dtype=bool)
    if not mask.any():
        return []
    edges = np.flatnonzero(np.diff(np.concatenate(([0], mask.view(np.int8), [0]))))
    starts, ends = edges[::2], edges[1::2] - 1
    dt = 0.005
    return [(float(t[a]) - dt, float(t[b]) + dt) for a, b in zip(starts, ends)]
