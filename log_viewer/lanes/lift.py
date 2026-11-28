"""Lift lanes, from the LIFTDBG stream (``lift_parser``): winch target vs actual and
command, state / mode codes, claw, loader and tower sensors, and the angler of logs
from before 2026-10-09. See tests/README.md "Lift debug stream" for the fields."""

from __future__ import annotations

from . import Lane
from .subsystem_data import (
    CLAMP_TARGETS,
    LIFT_MODES,
    LIFT_STATES,
    prepare,
)
from .subsystem_series import names, one, stream

GROUP = "Lift"
MAX_MV = 12000.0  # Lift::MAX_VOLTAGE


def _winch(run):
    d = stream(run, "lift")
    if d is None:
        return []
    return [s for s in (
        one("actual", d["t"], d["winch_act"], shade=d["spans_unowned"]),
        one("target", d["t"], d["winch_tgt_hm"], style="dash", band=False),
    ) if s]


def _winch_mv(run):
    d = stream(run, "lift")
    return [s for s in (one("command", d["t"], d["winch_mv"]),) if s] if d else []


def _state(run):
    d = stream(run, "lift")
    return [s for s in (one("state", d["t"], d["state"], band=False,
                            shade=d["spans_pto_intake"], shade_color="neutral",
                            categories=names(d, "state", LIFT_STATES)),) if s] if d else []


def _mode(run):
    d = stream(run, "lift")
    return [s for s in (one("mode", d["t"], d["mode"], band=False,
                            categories=names(d, "mode", LIFT_MODES)),) if s] if d else []


def _claw(run):
    d = stream(run, "lift")
    if d is None:
        return []
    cats = names(d, "clamp_tgt", CLAMP_TARGETS)
    return [s for s in (
        one("target", d["t"], d["clamp_tgt"], band=False, shade=d["spans_claw_moving"],
            shade_color="neutral", categories=cats),
        # the piston (2026-09-27..10-08) on the same scale: 0 closed, 4 open
        one("piston", d["t"], d["piston_open"], style="dash", band=False, categories=cats),
    ) if s]


def _claw_mv(run):
    d = stream(run, "lift")
    return [s for s in (one("command", d["t"], d["claw_cmd"]),) if s] if d else []


def _claw_pos(run):
    d = stream(run, "lift")
    return [s for s in (one("position", d["t"], d["clamp_act"]),) if s] if d else []


def _sensors(run):
    d = stream(run, "lift")
    if d is None:
        return []
    return [s for s in (
        # no cross-run band: 9999 (nothing in view) gaps would be bridged
        one("loader", d["t"], d["loader_mm"], band=False),
        one("tower", d["t"], d["tower_mm"], style="dash", band=False),
    ) if s]


def _angler(run):
    d = stream(run, "lift")
    if d is None:
        return []
    return [s for s in (
        one("actual", d["t"], d["ang_act"]),
        one("target", d["t"], d["ang_tgt"], style="dash", band=False),
        one("ramped", d["t"], d["ang_set"], style="dot", band=False),
    ) if s]


def _angler_mv(run):
    d = stream(run, "lift")
    return [s for s in (one("command", d["t"], d["ang_mv"]),) if s] if d else []


def lanes() -> list[Lane]:
    kw = dict(group=GROUP, visible=False, prepare=prepare)
    return [
        Lane("lift_winch", "Lift winch", "winch deg", _winch, fmt="{:.0f}",
             description="Solid = actual, dashed = target (shown only in HEIGHT_MOVE, "
                         "elsewhere the logged target is stale). Shaded where the winch is "
                         "commanded while the PTO is not the lift's (the motors never see it)",
             **kw),
        Lane("lift_winch_mv", "Lift winch command", "mV", _winch_mv, fmt="{:.0f}",
             y_range=(-13000.0, 13000.0), ref_lines=(0.0, MAX_MV, -MAX_MV),
             description="What Lift::drive() was asked for, + = up, before the PTO check",
             **kw),
        Lane("lift_state", "Lift state", "state", _state, fmt="{:.0f}", ref_lines=(),
             categories=LIFT_STATES,
             description="Lift::State, drawn as steps with the state names. Shaded "
                         "(grey) while the PTO is not the lift's (own=0)", **kw),
        Lane("lift_mode", "Lift mode", "state", _mode, fmt="{:.0f}", ref_lines=(),
             categories=LIFT_MODES, description="Lift::Mode: " + ", ".join(LIFT_MODES), **kw),
        Lane("lift_claw", "Claw target", "state", _claw, fmt="{:.0f}", ref_lines=(),
             categories=CLAMP_TARGETS,
             description="Claw target, closed to open: " + ", ".join(CLAMP_TARGETS)
                         + ". Dashed = piston (2026-09-27..10-08 logs): CLOSED or OPEN. "
                           "Shaded (grey) while the claw is still actuating (done=0)", **kw),
        Lane("lift_claw_mv", "Claw motor command", "mV", _claw_mv, fmt="{:.0f}",
             y_range=(-13000.0, 13000.0), ref_lines=(0.0, MAX_MV, -MAX_MV),
             description="Timed claw motor (+ = open; from 2026-10-09) or the claw roller "
                         "(2026-09-25/26)", **kw),
        Lane("lift_claw_pos", "Claw motor position", "deg", _claw_pos, fmt="{:.0f}",
             description="Claw motor encoder (tared closed at boot); it creeps while "
                         "holding closed", **kw),
        Lane("lift_sensors", "Loader / tower sensors", "mm", _sensors, fmt="{:.0f}",
             ref_lines=(0.0,),
             description="Solid = loader (matchload detection), dashed = tower (score "
                         "macro). Gaps = nothing in view (9999)", **kw),
        Lane("lift_angler", "Angler", "deg", _angler, fmt="{:.1f}",
             description="Logs before 2026-10-09 only. Solid = actual, dashed = target, "
                         "dotted = ramped setpoint the PID tracks", **kw),
        Lane("lift_angler_mv", "Angler command", "mV", _angler_mv, fmt="{:.0f}",
             y_range=(-13000.0, 13000.0), ref_lines=(0.0, MAX_MV, -MAX_MV),
             description="Logs before 2026-10-09 only", **kw),
    ]
