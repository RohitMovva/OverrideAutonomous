"""Built-in lanes: tracking errors, wheel velocities and voltages from RunData arrays."""

from __future__ import annotations

import numpy as np

from . import Lane, Series, spans

VOLTAGE_LIMIT = 127.0


def _one(name, key, scale=1.0):
    def series(run):
        if not run.has(key):
            return []
        return [Series(name, run.t, run[key] * scale)]
    return series


def _wheel(side):
    def series(run):
        sp, act = f"{side}sp", f"{side}act"
        out = []
        if run.has(act):
            out.append(Series("actual", run.t, run[act]))
        if run.has(sp):
            out.append(Series("setpoint", run.t, run[sp], style="dash", band=False))
        return out
    return series


def _wheels(run):
    """Both sides, measured solid and setpoint dashed; the right side one tone step
    darker (the lane sets tones)."""
    out = []
    # left in the run colour, right one step darker (tone 2): clear of the lighter
    # tones that read as white on bright run colours
    for tone, (side, short) in ((0, ("l", "L")), (2, ("r", "R"))):
        sp, act = f"{side}sp", f"{side}act"
        if run.has(act):
            # no cross-run band: four lines per run are enough in one lane
            out.append(Series(short, run.t, run[act], band=False, tone=tone))
        if run.has(sp):
            out.append(Series(f"{short} sp", run.t, run[sp], style="dash", band=False,
                              tone=tone))
    return out


def _voltage(run):
    out = []
    for name, key, style in (("left", "vl", "solid"), ("right", "vr", "dash")):
        if run.has(key):
            v = run[key]
            with np.errstate(invalid="ignore"):
                sat = np.abs(v) >= VOLTAGE_LIMIT
            out.append(Series(name, run.t, v, style=style, shade=spans(run.t, sat)))
    return out


def _speed(run):
    out = []
    if run.has("speed"):
        out.append(Series("measured", run.t, run["speed"]))
    if run.has("goal_speed"):
        out.append(Series("planned", run.t, run["goal_speed"], style="dash", band=False))
    return out


def lanes() -> list[Lane]:
    return [
        Lane("cross", "Cross-track error", "in", _one("cross", "cross"), short="Cross-track",
             description="Signed, robot frame; + = goal to the robot's left"),
        Lane("along", "Along-track error", "in", _one("along", "along"), visible=False,
             short="Along-track",
             description="Signed; + = goal ahead of the robot"),
        Lane("heading", "Heading error", "deg", _one("heading", "heading_err", 180.0 / np.pi),
             fmt="{:.1f}", short="Heading"),
        Lane("wheels", "Wheel velocity", "in/s", _wheels, fmt="{:.1f}", tones=True,
             short="Wheels",
             description="Setpoint (dashed) vs measured (solid). One run: left cyan, right "
                         "purple; several runs: left in the run colour, right a darker tone"),
        Lane("left_wheel", "Left wheel velocity", "in/s", _wheel("l"), fmt="{:.1f}",
             visible=False, short="Left wheel", description="Solid = measured, dashed = setpoint"),
        Lane("right_wheel", "Right wheel velocity", "in/s", _wheel("r"), fmt="{:.1f}",
             visible=False, short="Right wheel", description="Solid = measured, dashed = setpoint"),
        Lane("voltage", "Voltage", "motor units", _voltage, fmt="{:.0f}", visible=False,
             y_range=(-135.0, 135.0), ref_lines=(0.0, VOLTAGE_LIMIT, -VOLTAGE_LIMIT),
             short="Voltage",
             description="Solid = left, dashed = right; shaded where a side is at +-127"),
        Lane("pos_err", "Position error", "in", _one("|e|", "pos_err"), visible=False,
             short="Position error",
             description="Distance from pose to goal"),
        Lane("speed", "Speed", "in/s", _speed, visible=False, fmt="{:.1f}", short="Speed",
             description="Solid = measured (mean of wheels), dashed = planned"),
    ]
