"""Where the viewer remembers its window between launches (dock layout, lanes, filters).

Qt's per-user settings ("Team 1069A" / "Log Viewer"), the planner's pattern
(``gui/view_state.py``): never a file in the repo. ``$LOG_VIEWER_VIEW_STATE`` points
it at an INI file instead (the tests use a temporary one).
"""

from __future__ import annotations

from PyQt6.QtCore import QSettings

from .paths import view_state_file

ORGANIZATION = "Team 1069A"
APPLICATION = "Log Viewer"


def store() -> QSettings:
    path = view_state_file()
    if path is not None:
        return QSettings(str(path), QSettings.Format.IniFormat)
    return QSettings(ORGANIZATION, APPLICATION)


def as_bool(value, default: bool) -> bool:
    """QSettings hands back "true"/"false" strings from an INI file."""
    if value is None:
        return default
    if isinstance(value, str):
        return value.lower() in ("true", "1")
    return bool(value)


def as_list(value) -> list[str]:
    if value is None:
        return []
    if isinstance(value, str):
        return [v for v in value.split(",") if v] if value else []
    return [str(v) for v in value]
