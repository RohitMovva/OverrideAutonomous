"""Wall-reset sensor lanes: the raw DISTREAD readings (``run["dist_*"]``) and, per
axis, what each sensor squarely facing a wall says odometry is off by
(``metrics.wall_samples``: the correction a reset at that tick would apply), with the
route's stops shaded (``metrics.stop_windows``) and the firmware's own resets drawn as
vertical sticks from 0 to the correction it computed. The ``walls_figure`` view, on
the shared cursor. See tests/README.md "Wall-reset sensor stream"."""

from __future__ import annotations

from . import Lane, Series
from .subsystem_data import prepare
from .subsystem_series import one, stream

GROUP = "Wall sensors"
#: style per sensor, the same in every wall lane (the current robot has no back sensor)
SENSOR_STYLE = {"front": "solid", "back": "solid", "left": "dash", "right": "dot"}


def _raw(sensors):
    def series(run):
        d = stream(run, "walls")
        if d is None:
            return []
        out = []
        for i, sensor in enumerate(sensors):
            # band=False here and below: the readings come and go (no object, beam off
            # the wall), and a cross-run band would bridge every gap
            s = one(sensor, d["t"], d.get(f"raw_{sensor}"), style=("solid", "dash")[i],
                    band=False)
            if s:
                out.append(s)
        return out
    return series


def _axis(axis):
    def series(run):
        d = stream(run, "walls")
        if d is None:
            return []
        out = []
        first = True
        for sensor in ("front", "back", "left", "right"):
            y = d["sensors"].get(f"{axis}_{sensor}")
            s = one(sensor, d["t"], y, style=SENSOR_STYLE[sensor], band=False,
                    shade=d["spans_stops"] if first else ())
            if s:
                out.append(s)
                first = False
        for kind, style in (("applied", "solid"), ("refused", "dot")):
            t, y = d[f"resets_{axis}_{kind}"]
            if len(t):
                out.append(Series(f"reset {kind}", t, y, style=style, band=False,
                                  events=d.get(f"reset_events_{axis}_{kind}", ())))
        return out
    return series


def lanes() -> list[Lane]:
    kw = dict(group=GROUP, visible=False, prepare=prepare)
    axis_desc = ("Wall position minus odometry, per sensor facing a wall within the reset "
                 "beam gate (front solid, left dashed, right dotted). Steady bands = "
                 "odometry drift; one sensor jumping alone = its beam clipping a field "
                 "element. Vertical sticks = firmware resets on this axis, 0 to the "
                 "correction it computed (solid applied, dotted refused), with a tick "
                 "along the top to hover for the numbers. Shaded = the route's stops")
    return [
        Lane("wall_raw_fb", "Wall sensors front / back", "mm", _raw(("front", "back")),
             fmt="{:.0f}", ref_lines=(0.0,),
             description="Raw DISTREAD readings: solid = front, dashed = back. Gaps = no "
                         "object (9999) or no sensor", **kw),
        Lane("wall_raw_lr", "Wall sensors left / right", "mm", _raw(("left", "right")),
             fmt="{:.0f}", ref_lines=(0.0,),
             description="Raw DISTREAD readings: solid = left, dashed = right. Gaps = no "
                         "object (9999) or no sensor", **kw),
        Lane("wall_err_x", "Wall − odometry X", "in", _axis("x"), y_range=(-8.0, 8.0),
             description=axis_desc, **kw),
        Lane("wall_err_y", "Wall − odometry Y", "in", _axis("y"), y_range=(-8.0, 8.0),
             description=axis_desc, **kw),
    ]

