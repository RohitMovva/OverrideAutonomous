"""Every location the viewer uses, each with an environment-variable override.

This is the only module that knows the repo layout. Its defaults assume the viewer
runs from its checkout (``OverrideAutonomous/log_viewer``) beside the planner
(``../VexAutonomousPlanner``). A launcher that runs a *copy* of the code (the Windows
app, reading logs live from WSL over ``\\\\wsl.localhost``) sets the variables below
instead; nothing else in the viewer derives a path from ``__file__``.

=========================  ==================================================  ===========================
variable                   what                                                default
=========================  ==================================================  ===========================
``LOG_VIEWER_LOG_DIR``     robot logs (may be a slow network path)             ``<repo>/tests/logs``
``LOG_VIEWER_ANALYSIS``    folder that *contains* the ``log_analysis``         ``<repo>/tests``
                           package (``tests/``)
``LOG_VIEWER_PLANNER``     VexAutonomousPlanner checkout (``src/`` for the     ``<repo>/../VexAutonomousPlanner``
                           theme and title bar, ``assets/`` for field images)
``LOG_VIEWER_CACHE``       index + parsed-run cache, field tint, viewer.log;   ``<repo>/log_viewer/.cache``
                           put it on a local disk when the logs are remote
``LOG_VIEWER_VIEW_STATE``  INI file for window layout instead of Qt's          Qt per-user settings
                           per-user settings
``LOG_VIEWER_CARD``        SD card mount point (Import from Card)              ``/mnt/sdcard``
=========================  ==================================================  ===========================

Cache entries are keyed by log file *name + size + mtime*, never by absolute path,
so a cache stays valid however the log folder is reached.

Imports nothing beyond the standard library (the index scanner's worker processes
use it) and does no work at import time.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent
REPO = PACKAGE.parent

LOG_DIR_ENV = "LOG_VIEWER_LOG_DIR"
ANALYSIS_ENV = "LOG_VIEWER_ANALYSIS"
PLANNER_ENV = "LOG_VIEWER_PLANNER"
CACHE_ENV = "LOG_VIEWER_CACHE"
VIEW_STATE_ENV = "LOG_VIEWER_VIEW_STATE"
CARD_ENV = "LOG_VIEWER_CARD"

ALL_ENV = (LOG_DIR_ENV, ANALYSIS_ENV, PLANNER_ENV, CACHE_ENV, VIEW_STATE_ENV, CARD_ENV)


def _env_path(name: str) -> Path | None:
    value = os.environ.get(name, "").strip()
    return Path(value) if value else None


def log_dir() -> Path:
    return _env_path(LOG_DIR_ENV) or REPO / "tests" / "logs"


def analysis_dir() -> Path:
    """The folder holding the ``log_analysis`` package (and ``import_logs.py``)."""
    return _env_path(ANALYSIS_ENV) or REPO / "tests"


def planner_root() -> Path:
    return _env_path(PLANNER_ENV) or REPO.parent / "VexAutonomousPlanner"


def planner_src() -> Path:
    return planner_root() / "src"


def planner_assets() -> Path:
    return planner_root() / "assets"


def cache_dir() -> Path:
    path = _env_path(CACHE_ENV) or PACKAGE / ".cache"
    path.mkdir(parents=True, exist_ok=True)
    return path


def view_state_file() -> Path | None:
    return _env_path(VIEW_STATE_ENV)


def card_dir() -> Path:
    return _env_path(CARD_ENV) or Path("/mnt/sdcard")


def ensure_log_analysis() -> None:
    """Make ``import log_analysis`` work (it lives in tests/, which is not a package).
    Appended, never prepended, so it cannot shadow anything."""
    folder = str(analysis_dir())
    if folder not in sys.path:
        sys.path.append(folder)
