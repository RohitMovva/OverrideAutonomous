"""Parser and move metrics for the chainbar debug stream (CHAINDBG).

Chainbar::log_debug_state (src/hardware/chainbar.cpp) emits one line per 10 ms tick
while the bar is CLAMPING or MOVING, plus the tick it settles:

    CHAINDBG pose=P state=S claw=C | BAR tgt=T act=A err=E dps=D mv=V

Reading the columns:
  * pose  -- Chainbar::Pose being commanded (STACK, PIN, ALLIANCE_EMPTY, ...).
  * state -- CLAMPING (prime: claw closing, bar held), MOVING, or HOLDING on the settle
    tick. A settle tick whose |err| is outside the tolerance is a move that timed out.
  * claw  -- OPEN or CLOSED, as commanded to the piston.
  * BAR   -- target and actual angle (bar deg from the boot pose), error, speed (deg/s)
    and the voltage sent (mV).

`moves()` splits a session into one ChainbarMove per pose command.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path

from .parser import FLOAT, LINE_RE, parse_float

_INT = r"[-+]?\d+"
# Mirrors Chainbar::log_debug_state; one regex so format drift fails loudly.
_CHAINDBG_RE = re.compile(
    r"CHAINDBG pose=(\w+) state=(\w+) claw=(\w+) "
    r"\| BAR tgt=({F}) act=({F}) err=({F}) dps=({F}) mv=({I})"
    .replace("{F}", FLOAT).replace("{I}", _INT)
)

# Chainbar::pose_claw_open
OPEN_POSES = frozenset({"STACK", "PIN", "DORMANT"})
PRIME_POSES = frozenset({"ALLIANCE_EMPTY", "ALLIANCE_PIN", "NEUTRAL_PIN"})


@dataclass
class ChainbarTick:
    """One CHAINDBG line."""
    t: float      # seconds since midnight (log timestamp)
    pose: str
    state: str    # CLAMPING / MOVING / HOLDING
    claw: str     # OPEN / CLOSED
    tgt: float    # bar deg
    act: float    # bar deg
    err: float    # bar deg
    dps: float    # bar deg/s
    mv: int


@dataclass
class ChainbarMove:
    """The ticks of one pose command, from its first CLAMPING/MOVING tick to settling."""
    pose: str
    ticks: list[ChainbarTick] = field(default_factory=list)

    @property
    def clamp_ticks(self) -> list[ChainbarTick]:
        return [tk for tk in self.ticks if tk.state == "CLAMPING"]

    @property
    def moving_ticks(self) -> list[ChainbarTick]:
        return [tk for tk in self.ticks if tk.state == "MOVING"]

    @property
    def settle(self) -> ChainbarTick | None:
        """The HOLDING tick that ended the move, or None if the log stops mid-move."""
        last = self.ticks[-1]
        return last if last.state == "HOLDING" else None

    @property
    def clamp_s(self) -> float:
        """Time from the first CLAMPING tick to the first MOVING tick (0 with no clamp)."""
        clamp, moving = self.clamp_ticks, self.moving_ticks
        if not clamp or not moving:
            return 0.0
        return moving[0].t - clamp[0].t

    @property
    def duration_s(self) -> float:
        """First MOVING tick to the settle tick."""
        moving = self.moving_ticks
        if not moving:
            return 0.0
        return self.ticks[-1].t - moving[0].t


@dataclass
class ChainbarSession:
    """One power-on (from a "Logger initialized successfully" line)."""
    t_start: float
    index: int = 0
    ticks: list[ChainbarTick] = field(default_factory=list)


def _parse_dbg(t: float, m: re.Match) -> ChainbarTick:
    g = m.groups()
    return ChainbarTick(
        t=t, pose=g[0], state=g[1], claw=g[2],
        tgt=parse_float(g[3]), act=parse_float(g[4]), err=parse_float(g[5]),
        dps=parse_float(g[6]), mv=int(g[7]),
    )


def parse_chainbar_log(path: str | Path) -> list[ChainbarSession]:
    """Parse a raw log into per-boot ChainbarSessions (CHAINDBG stream only)."""
    sessions: list[ChainbarSession] = []
    session: ChainbarSession | None = None
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            m = LINE_RE.match(raw.strip())
            if not m:
                continue
            h, mnt, s, ms, _level, msg = m.groups()
            t = int(h) * 3600 + int(mnt) * 60 + int(s) + int(ms) / 1000.0
            if msg.startswith("Logger initialized successfully"):
                session = ChainbarSession(t_start=t, index=len(sessions))
                sessions.append(session)
                continue
            if not msg.startswith("CHAINDBG"):
                continue
            if session is None:
                session = ChainbarSession(t_start=t, index=0)
                sessions.append(session)
            dm = _CHAINDBG_RE.match(msg)
            if dm:
                session.ticks.append(_parse_dbg(t, dm))
    return sessions


def chainbar_sessions_with_data(sessions: list[ChainbarSession],
                                min_ticks: int = 1) -> list[ChainbarSession]:
    """Sessions that produced CHAINDBG ticks."""
    return [s for s in sessions if len(s.ticks) >= min_ticks]


def moves(ticks: list[ChainbarTick]) -> list[ChainbarMove]:
    """Split ticks into one move per pose command.

    A move ends on its HOLDING tick; a pose change also starts a new move (a command
    that interrupted the last one before it settled).
    """
    out: list[ChainbarMove] = []
    cur: ChainbarMove | None = None
    for tk in ticks:
        if cur is None or tk.pose != cur.pose:
            cur = ChainbarMove(pose=tk.pose)
            out.append(cur)
        cur.ticks.append(tk)
        if tk.state == "HOLDING":
            cur = None
    return out
