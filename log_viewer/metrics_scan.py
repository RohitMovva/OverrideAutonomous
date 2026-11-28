"""Worker-process entry point for the Library's "Max xt" column: every analyzable
run's worst cross-track error, from the real parser (``log_analysis.parser`` and
``metrics.tracking_errors``), so the badge equals the Run panel's "Cross-track max"
to the last digit.

Runs in a spawn process pool at low priority (``log_index.MetricsFiller``), after the
index passes; no Qt here.
"""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path

#: parser.trajectory_runs' and run_data.runs_from_log's tick floor
MIN_TICKS = 20


def lower_priority() -> None:
    """Pool initializer: run below the UI (and below normal work) on every OS."""
    try:
        if hasattr(os, "nice"):
            os.nice(10)
        elif sys.platform == "win32":
            import ctypes
            from ctypes import wintypes

            BELOW_NORMAL_PRIORITY_CLASS = 0x4000
            kernel32 = ctypes.windll.kernel32
            # HANDLE-typed: the default int return truncates the pseudo-handle (-1) to
            # 32 bits, and SetPriorityClass then fails silently
            kernel32.GetCurrentProcess.restype = wintypes.HANDLE
            kernel32.SetPriorityClass.argtypes = (wintypes.HANDLE, wintypes.DWORD)
            kernel32.SetPriorityClass.restype = wintypes.BOOL
            kernel32.SetPriorityClass(kernel32.GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS)
    except Exception:  # cosmetic: a normal-priority worker still works
        pass


def max_cross_file(path: str) -> tuple[str, dict | None, str | None]:
    """(log name, {run label: worst |cross-track| in or None}, error or None)."""
    p = Path(path)
    try:
        from .paths import ensure_log_analysis

        ensure_log_analysis()
        from log_analysis import metrics as M
        from log_analysis.parser import parse_log

        out: dict = {}
        for session in parse_log(p):
            for run in session.runs:
                if len(run.ticks) < MIN_TICKS:
                    continue
                v = M.tracking_errors(run)["cross_track"].get("max")
                out[run.label] = float(v) if isinstance(v, (int, float)) and math.isfinite(v) else None
        return p.name, out, None
    except Exception as exc:  # reported, never raised into the pool
        return p.name, None, f"{type(exc).__name__}: {exc}"
