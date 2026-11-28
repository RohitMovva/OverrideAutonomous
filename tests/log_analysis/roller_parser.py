"""Parser and speed metrics for the roller mech debug stream (ROLLERDBG).

RollerMech::log_debug_state (src/hardware/roller_mech.cpp) emits one line per 10 ms tick
while the shared PTO motors run in INTAKE mode:

    ROLLERDBG src=S state=ST cmd=C
        | PTO rpm=a,b,c mv=a,b,c ma=a,b,c
        [| AXLE pos=P dps=D]          (logs before 2026-10-19 only)

Reading the columns:
  * src   -- ROLLER while a roller cycle drives the motors, INTAKE while the intake does.
    The roller mech is geared onto the intake, so both turn the same motors, gears and
    roller -- the same command should give the same speed either way.
  * state -- RollerMech::State (IDLE while the intake is the one driving).
  * cmd   -- last voltage sent to the PTO motors (Pto::last_command_mv), mV.
  * PTO   -- what each of the three PTO motors measures: rpm at the cartridge output
    (sign-corrected for reversed ports), voltage actually applied (mV), current (mA).
  * AXLE  -- the roller rotation sensor: travel in deg along the spin direction, and the
    sensor's own velocity reading in deg/s. The sensor was removed on 2026-10-19 (its
    port went to RollerMech's second optical), so newer lines stop after PTO and the
    axle fields parse as None.

RollerMech::log_optical_state logs both opticals every 100 ms in every state (from
2026-10-21):

    ROLLEROPT state=ST | A prox=P hue=H col=C lock=L | B prox=P hue=H col=C lock=L

  * prox -- optical proximity, 0-255, higher = closer. roller_in_view is
    prox > PROXIMITY_THRESHOLD, so this is what to set the threshold from.
  * hue  -- raw hue in degrees; col is the colour read_color maps it to.
  * lock -- 1 while that sensor is locked out after a safety abort.

`steady_speeds()` compares the two sources on ticks well into a continuous run at full
command, so spin-up does not count against the short roller cycles.
"""

from __future__ import annotations

import re
import statistics
from dataclasses import dataclass, field
from pathlib import Path

from .parser import FLOAT, LINE_RE, parse_float

_INT = r"[-+]?\d+"
# Mirrors RollerMech::log_debug_state; one regex so format drift fails loudly.
_ROLLERDBG_RE = re.compile(
    r"ROLLERDBG src=(\w+) state=(\w+) cmd=({I}) "
    r"\| PTO rpm=({F}),({F}),({F}) mv=({I}),({I}),({I}) ma=({I}),({I}),({I})"
    r"(?: \| AXLE pos=({F}) dps=({F}))?"
    .replace("{F}", FLOAT).replace("{I}", _INT)
)

_OPT_SENSOR = r"(\w) prox=({I}) hue=({F}) col=(\w+) lock=([01])"
# Mirrors RollerMech::log_optical_state
_ROLLEROPT_RE = re.compile(
    (r"ROLLEROPT state=(\w+) \| " + _OPT_SENSOR + r" \| " + _OPT_SENSOR)
    .replace("{F}", FLOAT).replace("{I}", _INT)
)

# RollerMech::LOCKOUT_MAX_MS, s
LOCKOUT_MAX_S = 2.0

# A run only counts as steady this long after it starts (motors up to speed).
STEADY_AFTER_S = 0.2
# Ticks further apart than this split a run (the stream stops while the PTO is idle).
RUN_GAP_S = 0.05


@dataclass
class RollerTick:
    """One ROLLERDBG line."""
    t: float                  # seconds since midnight (log timestamp)
    src: str                  # ROLLER or INTAKE
    state: str                # RollerMech::State
    cmd: int                  # commanded PTO voltage, mV
    rpm: tuple[float, float, float]
    mv: tuple[int, int, int]  # measured motor voltage, mV
    ma: tuple[int, int, int]  # measured motor current, mA
    axle_pos: float | None    # roller travel, deg (None once the rotation sensor was removed)
    axle_dps: float | None    # roller speed from the rotation sensor, deg/s

    @property
    def motor_rpm(self) -> float:
        """Mean |rpm| of the PTO motors."""
        return statistics.fmean(abs(r) for r in self.rpm)

    @property
    def motor_mv(self) -> float:
        """Mean |measured voltage| of the PTO motors."""
        return statistics.fmean(abs(v) for v in self.mv)


@dataclass
class OpticalReading:
    """One sensor's half of a ROLLEROPT line."""
    prox: int      # 0-255, higher = closer
    hue: float     # deg
    color: str     # RollerMech::Color name read_color mapped hue to
    locked: bool   # locked out after a safety abort


@dataclass
class OpticalSample:
    """One ROLLEROPT line."""
    t: float
    state: str                         # RollerMech::State
    sensors: dict[str, OpticalReading]  # keyed "A" / "B"


@dataclass
class RollerSession:
    """One power-on (from a "Logger initialized successfully" line)."""
    t_start: float
    index: int = 0
    ticks: list[RollerTick] = field(default_factory=list)
    optical: list[OpticalSample] = field(default_factory=list)


def _parse_dbg(t: float, m: re.Match) -> RollerTick:
    g = m.groups()
    return RollerTick(
        t=t, src=g[0], state=g[1], cmd=int(g[2]),
        rpm=(parse_float(g[3]), parse_float(g[4]), parse_float(g[5])),
        mv=(int(g[6]), int(g[7]), int(g[8])),
        ma=(int(g[9]), int(g[10]), int(g[11])),
        axle_pos=parse_float(g[12]) if g[12] is not None else None,
        axle_dps=parse_float(g[13]) if g[13] is not None else None,
    )


def _parse_opt(t: float, m: re.Match) -> OpticalSample:
    g = m.groups()
    sensors = {}
    for k in (1, 6):
        sensors[g[k]] = OpticalReading(prox=int(g[k + 1]), hue=parse_float(g[k + 2]),
                                       color=g[k + 3], locked=g[k + 4] == "1")
    return OpticalSample(t=t, state=g[0], sensors=sensors)


def parse_roller_log(path: str | Path) -> list[RollerSession]:
    """Parse a raw log into per-boot RollerSessions (ROLLERDBG and ROLLEROPT streams)."""
    sessions: list[RollerSession] = []
    session: RollerSession | None = None
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            m = LINE_RE.match(raw.strip())
            if not m:
                continue
            h, mnt, s, ms, _level, msg = m.groups()
            t = int(h) * 3600 + int(mnt) * 60 + int(s) + int(ms) / 1000.0
            if msg.startswith("Logger initialized successfully"):
                session = RollerSession(t_start=t, index=len(sessions))
                sessions.append(session)
                continue
            if not msg.startswith(("ROLLERDBG", "ROLLEROPT")):
                continue
            if session is None:
                session = RollerSession(t_start=t, index=0)
                sessions.append(session)
            if msg.startswith("ROLLEROPT"):
                om = _ROLLEROPT_RE.match(msg)
                if om:
                    session.optical.append(_parse_opt(t, om))
                continue
            dm = _ROLLERDBG_RE.match(msg)
            if dm:
                session.ticks.append(_parse_dbg(t, dm))
    return sessions


def lockout_spans(samples: list[OpticalSample], sensor: str) -> list[tuple[float, float]]:
    """(start t, duration s) of each continuous stretch where `sensor` reads locked.

    Duration runs from the first locked sample to the first unlocked one after it (or
    the last sample, for a lockout still in force when the log ends).
    """
    out = []
    start = None
    for smp in samples:
        locked = smp.sensors[sensor].locked
        if locked and start is None:
            start = smp.t
        elif not locked and start is not None:
            out.append((start, smp.t - start))
            start = None
    if start is not None:
        out.append((start, samples[-1].t - start))
    return out


def roller_sessions_with_data(sessions: list[RollerSession],
                              min_ticks: int = 1) -> list[RollerSession]:
    """Sessions that produced ROLLERDBG ticks."""
    return [s for s in sessions if len(s.ticks) >= min_ticks]


def runs(ticks: list[RollerTick]) -> list[list[RollerTick]]:
    """Split ticks into continuous runs of one source at one command."""
    out: list[list[RollerTick]] = []
    for tk in ticks:
        cur = out[-1] if out else None
        if (cur and tk.t - cur[-1].t <= RUN_GAP_S and tk.src == cur[-1].src
                and tk.cmd == cur[-1].cmd):
            cur.append(tk)
        else:
            out.append([tk])
    return out


def steady_ticks(ticks: list[RollerTick], src: str, full_mv: int = 12000) -> list[RollerTick]:
    """Ticks from `src` at full command, at least STEADY_AFTER_S into their run."""
    return [tk for run in runs(ticks)
            if run[0].src == src and abs(run[0].cmd) >= full_mv
            for tk in run if tk.t - run[0].t >= STEADY_AFTER_S - 1e-6]  # ms timestamps in float s


@dataclass
class SpeedSummary:
    src: str
    ticks: int
    motor_rpm: float     # median mean-|rpm| of the PTO motors
    motor_mv: float      # median mean-|measured mV|
    axle_dps: float | None  # median |roller deg/s|; None if no tick carried AXLE


def steady_speeds(ticks: list[RollerTick]) -> dict[str, SpeedSummary]:
    """Median steady-state speed per source (ROLLER / INTAKE) that has any steady ticks."""
    out = {}
    for src in ("ROLLER", "INTAKE"):
        st = steady_ticks(ticks, src)
        if st:
            out[src] = SpeedSummary(
                src=src, ticks=len(st),
                motor_rpm=statistics.median(tk.motor_rpm for tk in st),
                motor_mv=statistics.median(tk.motor_mv for tk in st),
                axle_dps=(statistics.median(axle) if (axle := [abs(tk.axle_dps) for tk in st
                                                               if tk.axle_dps is not None])
                          else None),
            )
    return out
