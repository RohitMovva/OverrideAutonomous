"""Drive controller internals from the DRIVECTL line (firmware from 2026-11-11): the
demand before desaturation against what the motors were given, the integral share of
the feedback, and how far the follower is behind its own plan. All read ``RunData``
arrays (``run_data`` parses DRIVECTL with the control ticks), so no ``prepare``.

Units: motor units (±127) for the controller terms, as ``DrivetrainController::Terms``;
samples (10 ms each) for the plan lag.
"""

from __future__ import annotations

import numpy as np

from ..paths import ensure_log_analysis
from . import Lane, spans
from .subsystem_series import one

ensure_log_analysis()
from log_analysis.robot_config import _C  # noqa: E402

GROUP = "Drive controller"
RAIL = 127.0
#: DrivetrainController's integrator clamp (integralLimit = 5.0) times kI: the most the
#: integral share can contribute, drawn as reference lines on the integral lane
INTEGRAL_CAP = 5.0 * float(_C.get("KI", 0.0))
STREAMS = ("drivectl",)


def _demand(side):
    dem, applied = f"dem_{side}", f"v{side}"

    def series(run):
        if not run.has(dem):
            return []
        d = run[dem]
        with np.errstate(invalid="ignore"):
            over = np.abs(d) > RAIL
        out = [one("applied", run.t, run[applied]) if run.has(applied) else None,
               one("demand", run.t, d, style="dash", band=False, shade=spans(run.t, over))]
        return [s for s in out if s]
    return series


def _integral(run):
    out = [one("left", run.t, run["int_l"]) if run.has("int_l") else None,
           one("right", run.t, run["int_r"], style="dash") if run.has("int_r") else None]
    return [s for s in out if s]


def _behind(run):
    if not run.has("behind"):
        return []
    hold = run["hold"] if run.has("hold") else np.zeros(len(run.t))
    with np.errstate(invalid="ignore"):
        held = hold > 0.5
    s = one("behind", run.t, run["behind"], shade=spans(run.t, held))
    return [s] if s else []


def _aff(run):
    s = one("scrub ff", run.t, run["aff"]) if run.has("aff") else None
    return [s] if s else []


def lanes() -> list[Lane]:
    kw = dict(group=GROUP, visible=False, streams=STREAMS)
    rails = (0.0, RAIL, -RAIL)
    return [
        Lane("ctl_demand_l", "Left demand vs applied", "motor units", _demand("l"),
             fmt="{:.0f}", ref_lines=rails, short="Left demand",
             description="Solid = the left voltage applied (Voltages:), dashed = what the "
                         "controller asked for before desaturation (DRIVECTL demL = ff + "
                         "fb − scrub). Shaded where the demand went past ±127: the part "
                         "desaturation cut", **kw),
        Lane("ctl_demand_r", "Right demand vs applied", "motor units", _demand("r"),
             fmt="{:.0f}", ref_lines=rails, short="Right demand",
             description="Solid = the right voltage applied, dashed = the demand before "
                         "desaturation (DRIVECTL demR = ff + fb + scrub). Shaded where it "
                         "went past ±127", **kw),
        Lane("ctl_integral", "Integral term", "motor units", _integral, fmt="{:.1f}",
             ref_lines=(0.0, INTEGRAL_CAP, -INTEGRAL_CAP) if INTEGRAL_CAP else (0.0,),
             short="Integral",
             description="kI × integral, the integral share of each wheel's feedback "
                         f"(DRIVECTL iL / iR); dashed lines at the clamp, ±{INTEGRAL_CAP:g}. "
                         "Solid = left, dashed = right. Sitting on the clamp is wind-up",
             **kw),
        Lane("ctl_scrub", "Scrub feedforward", "motor units", _aff, fmt="{:.1f}",
             short="Scrub ff",
             description="The turning-scrub feedforward (DRIVECTL aff): subtracted from "
                         "the left wheel, added to the right; 0 inside the angular "
                         "deadband", **kw),
        Lane("ctl_behind", "Samples behind plan", "samples", _behind, fmt="{:.0f}",
             short="Behind plan",
             description="Elapsed 10 ms ticks since the run's first DRIVECTL tick minus "
                         "how far the sample index advanced: flat = on the plan's clock, "
                         "a ramp = a hold or lag (one sample per 10 ms). Shaded on "
                         "wait_lift hold ticks (hold=1)", **kw),
    ]
