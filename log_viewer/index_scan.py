"""Fast scans of one raw log file for the Library index. Standard library only.

Two tiers (see ``log_index``):

- ``head_scan``: the first ``HEAD_BYTES`` of a file. The firmware loads the boot's
  route in ``initialize()``, so the route name is almost always there.
- ``detail_scan``: the whole file, but with ``bytes.find`` / ``bytes.count`` over
  literal markers instead of a line-by-line regex parse (~10x faster than
  ``parse_log``). It reproduces the parser's run boundaries and labels exactly:
  a session starts at each "Robot initialized" line, a run at each "Initial pose:"
  line inside a session, labelled ``s<session>r<run>``, and a run's route is the
  last "trajectory '<name>' loaded" before it. Runs with fewer than
  ``MIN_TICKS`` Pose lines are kept but flagged (``parse_log``'s
  ``trajectory_runs`` drops them).

Runs in worker processes (``log_index`` uses a spawn process pool), so this module
must stay importable without Qt or numpy.
"""

from __future__ import annotations

import bisect
import datetime as dt
import os
import re
from pathlib import Path

HEAD_BYTES = 20 * 1024
MIN_TICKS = 20  # parser.trajectory_runs' default

#: How a run ended (``end_state``): the firmware logged "Trajectory following
#: completed"; it ran to a match time limit (or its route's planned length) without
#: completing, i.e. field control or the timer stopped it; or it stopped early.
END_COMPLETED, END_TIMEOUT, END_CUT = "completed", "timeout", "cut"
#: Exact ends, from firmware that logs COMPSTATE (2026-11-11 on; the parser's
#: ``Run.end_reason``): stopped by controller X; ended by field control or the
#: competition switch (a COMPSTATE disabled / opcontrol line with the route unfinished:
#: PROS deleted the autonomous task); cut with no state line at all (power loss, crash
#: or an unflushed log). Older logs keep the duration-based guess above.
END_STOPPED, END_FIELD, END_LOST = "stopped", "field", "lost"
#: Autonomous and skills time limits (s). Runs measured from the "Initial pose" line
#: to the last Pose line that hit the limit sit within 0.2 s of it (2026-11 logs:
#: 14.84..15.04 s and 59.97..60.01 s)
TIME_LIMITS_S = (15.0, 60.0)
TIME_LIMIT_TOL_S = 0.2
#: The route file's samples are this far apart ("trajectory '<name>' loaded size=N")
ROUTE_DT_S = 0.01
END_TEXT = {END_COMPLETED: "completed", END_TIMEOUT: "timed out", END_CUT: "cut short",
            END_STOPPED: "stopped by controller X", END_FIELD: "ended by field control",
            END_LOST: "cut with no state line"}
END_TIPS = {
    END_COMPLETED: "Completed: the firmware logged \"Trajectory following completed\"",
    END_TIMEOUT: "Timed out: ran to the 15 s autonomous or 60 s skills limit (or to the "
                 "route's planned length) without logging completion: field control or "
                 "the timer stopped it",
    END_CUT: "Cut short: stopped before the time limit and before its route's end "
             "(disabled, a crash, a hold that never ended, or a manual stop)",
    END_STOPPED: "Stopped: the driver pressed X (\"Trajectory following stopped\")",
    END_FIELD: "Ended by field control: the competition state changed (COMPSTATE "
               "disabled / opcontrol) before the route finished, so PROS ended autonomous",
    END_LOST: "Cut with no state line: the log ends mid-run with no COMPSTATE line, so "
              "the brain lost power, crashed, or the log was not flushed",
}
#: Parser end reasons (``Run.end_reason``) that map onto END_FIELD
_FIELD_REASONS = ("disabled", "opcontrol", "autonomous", "competition_initialize")


def exact_end(end_reason: str | None) -> str | None:
    """The badge for an exact end reason, or None to fall back on ``end_state``."""
    if end_reason is None:
        return None
    if end_reason == "completed":
        return END_COMPLETED
    if end_reason == "stopped":
        return END_STOPPED
    if end_reason == "log_end":
        return END_LOST
    return END_FIELD


def end_text(end: str, end_reason: str | None = None, end_after_s: float | None = None) -> str:
    """Human words for a run's end, with the time and state when they are known
    ("ended by field control (disabled) at 9.8 s")."""
    text = END_TEXT.get(end, "cut short")
    if end == END_FIELD and end_reason:
        text += f" ({end_reason})"
    if end in (END_FIELD, END_LOST, END_STOPPED) and end_after_s is not None:
        text += f" at {end_after_s:.1f} s"
    return text


def build_label(stamp: str | None, epoch: int | None) -> str:
    """The build stamp as shown and searched: "Nov 11 2026 14:03:22" (+ its epoch)."""
    if not stamp:
        return ""
    return " ".join(stamp.split()) + (f" (build {epoch})" if epoch is not None else "")


def end_state(completed: bool, duration: float | None, planned_s: float | None = None) -> str:
    """``END_COMPLETED``, ``END_TIMEOUT`` or ``END_CUT`` for a run."""
    if completed:
        return END_COMPLETED
    if duration is None:
        return END_CUT
    if any(abs(duration - limit) <= TIME_LIMIT_TOL_S for limit in TIME_LIMITS_S):
        return END_TIMEOUT
    if planned_s and duration >= planned_s - TIME_LIMIT_TOL_S:
        return END_TIMEOUT
    return END_CUT

NAME_RE = re.compile(r"^(\d{2})(\d{2})(\d{4})(?:-(\d+)([a-z]?))?(?:-(\S+?))?$")
ROUTE_RE = re.compile(rb"trajectory '([^'\n]*)' loaded(?: size=(\d+))?")
STAMP_RE = re.compile(rb"\[(\d{2}):(\d{2}):(\d{2})\.(\d{3})\]")

#: stream name -> the line prefixes that mark it (tests/README.md documents each)
STREAMS = {
    "lift": (b"LIFTDBG",),
    "health": (b"DRIVEHEALTH",),
    "roller": (b"ROLLERDBG", b"ROLLEROPT"),
    "chainbar": (b"CHAINDBG",),
    "walls": (b"DISTREAD",),
    "trackwheel": (b"TRACKWHEEL",),
    # firmware from 2026-11-11
    "drivectl": (b"] DRIVECTL ",),
    "imu_raw": (b"lok=0 imu=", b"lok=1 imu="),        # TRACKWHEEL's imu= field
    "compstate": (b"] COMPSTATE ",),
    "build": (b"] BUILD epoch=",),
    # the feedforward / feedback lines a few early tuning logs printed
    "ff_lines": (b"] Left Feedforward: ",),
}
#: When each stream first appears in tests/logs (the firmware date a lane needs), for
#: the Lanes dock's "not logged by this log's firmware" note
STREAM_SINCE = {
    "lift": ("LIFTDBG", "2026-07-29"),
    "health": ("DRIVEHEALTH", "2026-08-01"),
    "roller": ("ROLLERDBG / ROLLEROPT", "2026-09-28"),
    "chainbar": ("CHAINDBG", "2026-10-19"),
    "walls": ("DISTREAD", "2026-09-30"),
    "trackwheel": ("TRACKWHEEL", "2026-10-09"),
    "drivectl": ("DRIVECTL", "2026-11-11"),
    "imu_raw": ("TRACKWHEEL imu=", "2026-11-11"),
    "compstate": ("COMPSTATE", "2026-11-11"),
    "build": ("BUILD", "2026-11-11"),
}

_SESSION = b"] Robot initialized"
_RUN = b"] Initial pose: "
_POSE = b"] Pose: "
_DONE = b"] Trajectory following completed"
_LOADED = b"' loaded"
_WARN = b"] [WARNING] "
_ERROR = b"] [ERROR] "
_STOPPED = b"] Trajectory following stopped:"   # a [WARNING] line
_BUILD = b"] BUILD epoch="
_COMPSTATE = b"] COMPSTATE "
BUILD_RE = re.compile(rb"BUILD epoch=(-?\d+) stamp=([^\r\n]*)")
COMPSTATE_RE = re.compile(rb"COMPSTATE (\w+)")


def _is_log_name(name: str) -> bool:
    if name.startswith("."):
        return False
    return Path(name).suffix in (".txt", ".log", "")


def list_logs(folder: Path) -> list[tuple[str, int, int]]:
    """``(name, size, mtime_ns)`` of every log file in a folder, sorted by name, from
    one directory listing.

    ``os.scandir`` matters over ``\\\\wsl.localhost`` (the Windows app reading WSL's
    logs): Windows returns each file's size and times with the listing itself, so
    1,460 logs list in 0.01 s where a ``stat`` per file took 5 s. On Linux
    ``entry.stat()`` is one local stat. Files that vanish mid-listing are skipped.
    """
    out = []
    try:
        with os.scandir(folder) as it:
            for entry in it:
                if not _is_log_name(entry.name):
                    continue
                try:
                    if not entry.is_file():
                        continue
                    st = entry.stat()
                except OSError:
                    continue
                out.append((entry.name, st.st_size, st.st_mtime_ns))
    except OSError:
        return []
    out.sort()
    return out


def log_files(folder: Path) -> list[Path]:
    """The log files in a folder: .txt / .log (and extension-less) regular files,
    not hidden ones or scripts."""
    folder = Path(folder)
    return [folder / name for name, _size, _mtime in list_logs(folder)]


def parse_name(name: str) -> dict:
    """Day and boot from a log name: <MMDDYYYY>-<boot>[suffix].txt ("10242026-10b"),
    or prefixes like suite_<route>-<n>. Unknown shapes give day None."""
    stem = name.rsplit(".", 1)[0] if "." in name else name
    m = NAME_RE.match(stem)
    if m:
        mm, dd, yyyy, boot, suffix, _rest = m.groups()
        try:
            day = dt.date(int(yyyy), int(mm), int(dd)).isoformat()
        except ValueError:
            day = None
        return {"day": day, "boot": int(boot) if boot else None, "suffix": suffix or ""}
    m = re.match(r"^(.*?)-(\d+)$", stem)
    if m:
        return {"day": None, "boot": int(m.group(2)), "suffix": ""}
    return {"day": None, "boot": None, "suffix": ""}


def _finds(buf: bytes, needle: bytes) -> list[int]:
    out = []
    i = buf.find(needle)
    while i >= 0:
        out.append(i)
        i = buf.find(needle, i + 1)
    return out


def _line_start(buf: bytes, pos: int) -> int:
    return buf.rfind(b"\n", 0, pos) + 1


def _stamp_at(buf: bytes, line_start: int) -> float | None:
    m = STAMP_RE.match(buf, line_start)
    if not m:
        return None
    h, mi, s, ms = (int(x) for x in m.groups())
    return h * 3600 + mi * 60 + s + ms / 1000.0


def _route_at(buf: bytes, pos: int) -> tuple[str, int | None] | None:
    """(route name, sample count or None) of the "... trajectory '<name>' loaded
    [size=N]" line holding pos."""
    start = _line_start(buf, pos)
    end = buf.find(b"\n", pos)
    m = ROUTE_RE.search(buf, start, end if end >= 0 else len(buf))
    if not m:
        return None
    return m.group(1).decode("utf-8", "replace"), int(m.group(2)) if m.group(2) else None


def head_scan(path: Path) -> dict:
    """Tier 1: route loaded at boot (the last one in the head), from the first
    HEAD_BYTES. ``route`` is None when the head names none."""
    with open(path, "rb") as fh:
        head = fh.read(HEAD_BYTES)
    routes = ROUTE_RE.findall(head)
    return {"route": routes[-1][0].decode("utf-8", "replace") if routes else None}


def head_route(path: str) -> tuple[str, str | None, bool]:
    """Thread-pool entry point for the head tier: (name, route or None, read ok)."""
    p = Path(path)
    try:
        return p.name, head_scan(p)["route"], True
    except OSError:
        return p.name, None, False


def _is_session_line(buf: bytes, pos: int) -> bool:
    end = pos + len(_SESSION)
    return end >= len(buf) or buf[end:end + 1] in (b"\n", b"\r")


def detail_scan(path: Path) -> dict:
    """Tier 2: the whole file's sessions, runs, counts and streams.

    Returns ``{"sessions": int, "duration_s": float, "warnings": int,
    "errors": int, "streams": [names], "runs": [run, ...]}`` where each run is
    ``{"label", "route", "t_start", "t_end", "ticks", "planned_s", "end",
    "completed", "warnings", "errors", "analyzable", "end_reason", "end_after_s",
    "build", "build_epoch"}`` (times are log timestamps, seconds since boot;
    ``planned_s`` the route's length from its "loaded size=N" line, or None;
    ``end_reason`` / ``end_after_s`` the parser's ``Run.end_reason`` and its time after
    the run start, from COMPSTATE lines on firmware from 2026-11-11, else None unless
    completed; ``end`` is ``exact_end(end_reason)`` when that is known, else
    ``end_state``: completed / timeout / cut; ``build`` / ``build_epoch`` the last BUILD
    line before the run, as the parser's ``Run.build_stamp`` / ``build_epoch``).
    """
    buf = Path(path).read_bytes()
    sessions = [p for p in _finds(buf, _SESSION) if _is_session_line(buf, p)]
    run_starts = _finds(buf, _RUN)
    loaded, loaded_routes, loaded_sizes = [], [], []
    for pos in _finds(buf, _LOADED):
        found = _route_at(buf, pos)
        if found is not None:
            loaded.append(pos)
            loaded_routes.append(found[0])
            loaded_sizes.append(found[1])
    done = _finds(buf, _DONE)
    warns = _finds(buf, _WARN)
    errors = _finds(buf, _ERROR)
    stopped = _finds(buf, _STOPPED)
    builds: list[tuple[int, int, str]] = []          # (pos, epoch, stamp)
    for pos in _finds(buf, _BUILD):
        m = BUILD_RE.match(buf, pos + 2)
        if m:
            builds.append((pos, int(m.group(1)), m.group(2).decode("utf-8", "replace").strip()))
    build_pos = [b[0] for b in builds]
    comps: list[tuple[int, str, float | None]] = []  # (pos, mode, log time)
    for pos in _finds(buf, _COMPSTATE):
        m = COMPSTATE_RE.match(buf, pos + 2)
        if m:
            comps.append((pos, m.group(1).decode("ascii", "replace"),
                          _stamp_at(buf, _line_start(buf, pos))))

    # Run windows end at the next run or session start (the parser closes a run there)
    boundaries = sorted(set(sessions) | set(run_starts)) + [len(buf)]
    runs = []
    per_session: dict[int, int] = {}
    in_session = [r for r in run_starts if bisect.bisect_right(sessions, r) > 0]
    for k, start in enumerate(in_session):
        s_idx = bisect.bisect_right(sessions, start) - 1
        r_idx = per_session.get(s_idx, 0)
        per_session[s_idx] = r_idx + 1
        end = boundaries[bisect.bisect_right(boundaries, start)]
        li = bisect.bisect_left(loaded, start) - 1
        route = loaded_routes[li] if li >= 0 else None
        size = loaded_sizes[li] if li >= 0 else None
        planned = size * ROUTE_DT_S if size else None
        ticks = buf.count(_POSE, start, end)
        last_pose = buf.rfind(_POSE, start, end)
        t_start = _stamp_at(buf, _line_start(buf, start))
        t_end = _stamp_at(buf, _line_start(buf, last_pose)) if last_pose >= 0 else t_start
        completed = bisect.bisect_left(done, start) < bisect.bisect_left(done, end)
        duration = (t_end - t_start) if t_start is not None and t_end is not None else None
        # The parser's Run.end_reason (parser._assign_end_reasons), restated on positions
        s_end = sessions[s_idx + 1] if s_idx + 1 < len(sessions) else len(buf)
        nxt = in_session[k + 1] if k + 1 < len(in_session) and in_session[k + 1] < s_end else None
        nxt_t = _stamp_at(buf, _line_start(buf, nxt)) if nxt is not None else None
        end_reason, end_t = None, None
        if completed:
            end_reason = "completed"
            end_t = _stamp_at(buf, _line_start(buf, done[bisect.bisect_left(done, start)]))
        else:
            si = bisect.bisect_left(stopped, start)
            if si < len(stopped) and stopped[si] < end:
                end_reason = "stopped"
                end_t = _stamp_at(buf, _line_start(buf, stopped[bisect.bisect_left(stopped, end) - 1]))
            else:
                last = t_end if last_pose >= 0 else t_start
                session_comps = [c for c in comps if sessions[s_idx] < c[0] < s_end]
                state = next((c for c in session_comps
                              if c[2] is not None and last is not None and last <= c[2]
                              and (nxt_t is None or c[2] < nxt_t)), None)
                if state is not None:
                    end_reason, end_t = state[1], state[2]
                elif nxt is None and (session_comps or bisect.bisect_left(build_pos, s_end) > 0):
                    end_reason, end_t = "log_end", last
        bi = bisect.bisect_left(build_pos, start) - 1
        build = builds[bi] if bi >= 0 else None
        exact = exact_end(end_reason)
        runs.append({
            "label": f"s{s_idx}r{r_idx}",
            "route": route,
            "t_start": t_start,
            "t_end": t_end,
            "ticks": ticks,
            "planned_s": planned,
            "end": exact or end_state(completed, duration, planned),
            "completed": completed,
            "warnings": bisect.bisect_left(warns, end) - bisect.bisect_left(warns, start),
            "errors": bisect.bisect_left(errors, end) - bisect.bisect_left(errors, start),
            "analyzable": ticks >= MIN_TICKS,
            "end_reason": end_reason,
            "end_after_s": (end_t - t_start) if end_t is not None and t_start is not None
            else None,
            "build": build[2] if build else None,
            "build_epoch": build[1] if build else None,
        })

    # Last timestamp in the file (the final line may be cut short by a power-off)
    duration = 0.0
    pos = len(buf)
    for _ in range(50):
        start = _line_start(buf, pos - 1) if pos > 0 else 0
        stamp = _stamp_at(buf, start)
        if stamp is not None:
            duration = stamp
            break
        if start == 0:
            break
        pos = start - 1
    streams = [name for name, marks in STREAMS.items() if any(m in buf for m in marks)]
    return {
        "sessions": len(sessions),
        "duration_s": duration,
        "warnings": len(warns),
        "errors": len(errors),
        "streams": streams,
        "runs": runs,
    }


def scan_file(path: str) -> tuple[str, dict | None, str | None]:
    """Process-pool entry point: (name, detail or None, error message or None)."""
    p = Path(path)
    try:
        return p.name, detail_scan(p), None
    except OSError as exc:
        return p.name, None, str(exc)
