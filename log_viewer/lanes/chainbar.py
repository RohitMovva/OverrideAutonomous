"""Chainbar lanes, from CHAINDBG (every 10 ms while the bar is CLAMPING or MOVING, plus
the settle tick), via ``chainbar_parser``. See tests/README.md "Chainbar stream"."""

from __future__ import annotations

from . import Lane
from .subsystem_data import CHAIN_POSES, prepare
from .subsystem_series import names, one, stream

GROUP = "Chainbar"
MAX_MV = 12000.0  # Chainbar::MAX_MV


def _angle(run):
    d = stream(run, "chain")
    if d is None:
        return []
    return [s for s in (
        one("actual", d["t"], d["act"], band=False, shade=d["spans_moves"]),
        one("target", d["t"], d["tgt"], style="dash", band=False),
    ) if s]


def _mv(run):
    d = stream(run, "chain")
    return [s for s in (one("command", d["t"], d["mv"], band=False,
                            events=d.get("timeout_events", ())),)
            if s] if d else []


def _speed(run):
    d = stream(run, "chain")
    return [s for s in (one("speed", d["t"], d["dps"], band=False),) if s] if d else []


def _pose(run):
    d = stream(run, "chain")
    return [s for s in (one("pose", d["t"], d["pose"], band=False,
                            shade=d["spans_claw_open"], shade_color="neutral",
                            categories=names(d, "pose", CHAIN_POSES)),) if s] if d else []


def lanes() -> list[Lane]:
    kw = dict(group=GROUP, visible=False, prepare=prepare)
    return [
        Lane("chain_angle", "Chainbar angle", "bar deg", _angle, fmt="{:.1f}",
             description="Solid = actual, dashed = target (bar deg from the boot pose). "
                         "Shaded = one move (chainbar_parser.moves), first tick to settle. "
                         "Logged only while moving, so lines stop between moves", **kw),
        Lane("chain_mv", "Chainbar command", "mV", _mv, fmt="{:.0f}",
             y_range=(-13000.0, 13000.0), ref_lines=(0.0, MAX_MV, -MAX_MV),
             description="Ticks along the top = a move that settled outside "
                         "ANGLE_TOLERANCE_DEG (3 deg), i.e. hit MOVE_TIMEOUT_MS (hover one "
                         "for the move)", **kw),
        Lane("chain_speed", "Chainbar speed", "deg/s", _speed, fmt="{:.0f}", **kw),
        Lane("chain_pose", "Chainbar pose", "state", _pose, fmt="{:.0f}", ref_lines=(),
             categories=CHAIN_POSES,
             description="Chainbar::Pose: " + ", ".join(CHAIN_POSES)
                         + ". Shaded (grey) while the claw is commanded open", **kw),
    ]
