"""Roller / intake lanes, from ROLLERDBG (every 10 ms while the PTO runs the intake)
and ROLLEROPT (both opticals every 100 ms, from 2026-10-21), via ``roller_parser``.
See tests/README.md "Roller mech stream"."""

from __future__ import annotations

from . import Lane
from .subsystem_data import ROLLER_STATES, prepare
from .subsystem_series import names, one, stream

GROUP = "Roller / intake"
# ROLLERDBG and CHAINDBG only log while their mechanism runs, so their lanes draw no
# cross-run mean band (band=False): it would bridge every silent stretch
MAX_MV = 12000.0
#: RollerMech::PROXIMITY_THRESHOLD (include/hardware/roller_mech.hpp, 2026-11)
PROXIMITY_THRESHOLD = 50.0
_MOTOR_STYLES = ("solid", "dash", "dot")


def _cmd(run):
    d = stream(run, "roller")
    if d is None:
        return []
    return [s for s in (
        one("command", d["t"], d["cmd"], band=False, shade=d["spans_roller"]),
        one("applied |mean|", d["t"], d["mv_mean"], style="dash", band=False),
    ) if s]


def _state(run):
    d = stream(run, "roller")
    return [s for s in (one("state", d["t"], d["state"], band=False,
                            shade=d["spans_roller"], shade_color="neutral",
                            categories=names(d, "state", ROLLER_STATES)),) if s] if d else []


def _per_motor(prefix):
    def series(run):
        d = stream(run, "roller")
        if d is None:
            return []
        return [s for s in (one(f"motor {i + 1}", d["t"], d[f"{prefix}{i}"], style=st,
                                band=False, tone=i)
                            for i, st in enumerate(_MOTOR_STYLES)) if s]
    return series


def _axle(run):
    d = stream(run, "roller")
    return [s for s in (one("axle", d["t"], d["axle_dps"], band=False),) if s] if d else []


def _optical(field):
    def series(run):
        d = stream(run, "optical")
        if d is None:
            return []
        return [s for s in (
            one("A (port 2)", d["t"], d[f"a_{field}"], shade=d["spans_lock_a"]),
            one("B (port 10)", d["t"], d[f"b_{field}"], style="dash", shade=d["spans_lock_b"]),
        ) if s]
    return series


def lanes() -> list[Lane]:
    kw = dict(group=GROUP, visible=False, prepare=prepare)
    return [
        Lane("roller_cmd", "Roller / intake command", "mV", _cmd, fmt="{:.0f}",
             y_range=(-13000.0, 13000.0), ref_lines=(0.0, MAX_MV, -MAX_MV),
             description="Solid = last PTO command, dashed = mean |applied| voltage of "
                         "the PTO motors. Shaded during roller cycles (src=ROLLER; "
                         "unshaded = the intake). Gaps = PTO not in INTAKE mode", **kw),
        Lane("roller_state", "Roller state", "state", _state, fmt="{:.0f}", ref_lines=(),
             categories=ROLLER_STATES,
             description="RollerMech::State: " + ", ".join(ROLLER_STATES)
                         + ". Shaded (grey) during roller cycles", **kw),
        Lane("roller_rpm", "PTO motor speed", "rpm", _per_motor("rpm"), fmt="{:.0f}", tones=True,
             description="The three PTO motors (solid / dashed / dotted), cartridge rpm, "
                         "sign-corrected", **kw),
        Lane("roller_current", "PTO motor current", "mA", _per_motor("ma"), fmt="{:.0f}",
             tones=True,
             description="The three PTO motors (solid / dashed / dotted)", **kw),
        Lane("roller_axle", "Roller axle speed", "deg/s", _axle, fmt="{:.0f}",
             description="Roller rotation sensor; logs before 2026-10-19 only", **kw),
        Lane("roller_prox", "Roller optical proximity", "0-255", _optical("prox"),
             fmt="{:.0f}", y_range=(0.0, 260.0), ref_lines=(PROXIMITY_THRESHOLD,),
             description="Solid = optical A, dashed = B; higher = closer. Dashed line = "
                         "PROXIMITY_THRESHOLD (50). Shaded while that sensor is locked out "
                         "after an abort (roller_parser.lockout_spans)", **kw),
        Lane("roller_hue", "Roller optical hue", "deg", _optical("hue"), fmt="{:.0f}",
             y_range=(0.0, 360.0), ref_lines=(),
             description="Solid = optical A, dashed = B; raw hue. Shaded while locked out",
             **kw),
    ]
