"""Shared fixtures: offscreen Qt, and every cache / settings file in a temp folder.

The environment is set at import, before anything imports Qt or the viewer, so no
test ever writes to log_viewer/.cache or the user's Qt settings.
"""

from __future__ import annotations

import os
import shutil
import tempfile
import time
from pathlib import Path

import pytest
from PyQt6.QtCore import Qt

_TMP = Path(tempfile.mkdtemp(prefix="log_viewer_tests_"))
os.environ["QT_QPA_PLATFORM"] = "offscreen"
os.environ["LOG_VIEWER_CACHE"] = str(_TMP / "cache")
os.environ["LOG_VIEWER_VIEW_STATE"] = str(_TMP / "view_state.ini")
os.environ.pop("LOG_VIEWER_LOG_DIR", None)

from log_viewer import paths  # noqa: E402

REAL_LOGS = paths.REPO / "tests" / "logs"
SUITE = [f"suite_cruise_8ft-{i}.txt" for i in (1, 2, 3)]


def pytest_sessionfinish(session, exitstatus):
    shutil.rmtree(_TMP, ignore_errors=True)


@pytest.fixture(scope="session")
def qapp():
    from PyQt6.QtWidgets import QApplication

    from log_viewer import planner_bridge
    from log_viewer.app import configure_pyqtgraph

    planner_bridge.load()
    app = QApplication.instance() or QApplication([])
    configure_pyqtgraph()
    planner_bridge.theme.apply()
    yield app


@pytest.fixture
def log_folder(tmp_path) -> Path:
    """A folder with copies of the three suite_cruise_8ft logs (mtimes kept)."""
    folder = tmp_path / "logs"
    folder.mkdir()
    for name in SUITE:
        shutil.copy2(REAL_LOGS / name, folder / name)
    return folder


@pytest.fixture
def fresh_cache(tmp_path, monkeypatch) -> Path:
    cache = tmp_path / "cache"
    monkeypatch.setenv("LOG_VIEWER_CACHE", str(cache))
    monkeypatch.setenv("LOG_VIEWER_VIEW_STATE", str(tmp_path / "view_state.ini"))
    return cache


def wait_until(predicate, timeout=30.0, step_ms=20):
    """Pump the Qt event loop until predicate() is true (or fail)."""
    from PyQt6.QtTest import QTest

    end = time.time() + timeout
    while not predicate():
        if time.time() > end:
            raise AssertionError("timed out waiting for the window")
        QTest.qWait(step_ms)


def send_mouse(widget, kind, x: float, y: float, button=None):
    """A synthetic mouse event with explicit buttons (QTest keeps a button state
    across tests, which made a later hover look like a drag)."""
    from PyQt6.QtCore import QEvent, QPointF
    from PyQt6.QtGui import QMouseEvent
    from PyQt6.QtWidgets import QApplication

    local = QPointF(x, y)
    glob = QPointF(widget.mapToGlobal(local.toPoint()))
    btn = button or Qt.MouseButton.NoButton
    buttons = btn if kind == QEvent.Type.MouseButtonDblClick else Qt.MouseButton.NoButton
    ev = QMouseEvent(kind, local, glob, btn, buttons, Qt.KeyboardModifier.NoModifier)
    QApplication.sendEvent(widget, ev)
