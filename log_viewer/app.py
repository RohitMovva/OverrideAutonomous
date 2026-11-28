"""Start the log viewer: ``tests/.venv/bin/python -m log_viewer`` from the repo root.

Options: ``--logs DIR`` (another log folder), ``--frame native|custom`` (force the
window frame, as the planner's PATH_PLANNER_FRAME does).
"""

from __future__ import annotations

import argparse
import logging
import os
import sys
import time
from pathlib import Path

from . import paths


class _LFFileHandler(logging.FileHandler):
    """viewer.log with "\n" line ends on Windows too (every file the app writes)."""

    def _open(self):
        return open(self.baseFilename, self.mode, encoding=self.encoding, newline="\n")


def _setup_logging() -> None:
    from .paths import cache_dir

    root = logging.getLogger()
    if root.handlers:
        return
    root.setLevel(logging.INFO)
    try:
        fh = _LFFileHandler(cache_dir() / "viewer.log", encoding="utf-8")
        fh.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(name)s: %(message)s"))
        root.addHandler(fh)
    except OSError:
        pass
    if sys.stderr is None:  # pythonw: no console at all
        return
    sh = logging.StreamHandler()
    sh.setLevel(logging.WARNING)
    sh.setFormatter(logging.Formatter("%(levelname)s %(name)s: %(message)s"))
    root.addHandler(sh)


#: The Windows taskbar groups windows (and picks their icon) by this id; distinct from
#: the planner's ("Flip.PathPlanner..."), so the two apps get separate taskbar buttons.
APP_USER_MODEL_ID = "Team1069A.LogViewer"


def _windows_identity() -> None:
    if sys.platform != "win32":
        return
    try:
        import ctypes

        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(APP_USER_MODEL_ID)
    except Exception:  # cosmetic only
        logging.getLogger(__name__).warning("Could not set the taskbar identity", exc_info=True)


def configure_pyqtgraph() -> None:
    import pyqtgraph as pg

    pg.setConfigOptions(antialias=True, imageAxisOrder="row-major", useNumba=False)


def main(argv: list[str] | None = None) -> int:
    started = time.perf_counter()
    ap = argparse.ArgumentParser(prog="python -m log_viewer", description="1069A robot log viewer")
    ap.add_argument("--logs", type=Path, help="log folder (default: tests/logs)")
    ap.add_argument("--frame", choices=("native", "custom"), help="force the window frame")
    args, qt_args = ap.parse_known_args(argv if argv is not None else sys.argv[1:])
    if args.logs:
        os.environ[paths.LOG_DIR_ENV] = str(args.logs.resolve())
    if args.frame:
        os.environ["PATH_PLANNER_FRAME"] = args.frame
    _setup_logging()

    marks = {}
    from . import planner_bridge

    try:
        planner_bridge.load()
        marks["planner modules"] = time.perf_counter()
    except planner_bridge.PlannerMissing as exc:
        logging.getLogger(__name__).error("%s", exc)
        if sys.stderr is not None:
            print(f"log viewer: {exc}", file=sys.stderr)
        else:  # pythonw: say it in a window, there is no console
            from PyQt6.QtWidgets import QApplication, QMessageBox

            _app = QApplication([sys.argv[0]])  # noqa: F841 (needed for the box)
            QMessageBox.critical(None, "Log Viewer", str(exc))
        return 2

    if sys.platform.startswith("linux"):  # the planner's WSLg cursor size
        os.environ["XCURSOR_SIZE"] = os.environ.get("PATH_PLANNER_CURSOR_SIZE", "16")

    from PyQt6.QtCore import Qt
    from PyQt6.QtGui import QIcon
    from PyQt6.QtWidgets import QApplication

    _windows_identity()  # before the first window exists
    app = QApplication([sys.argv[0], *qt_args])
    app.setOrganizationName("Team 1069A")
    app.setApplicationName("Log Viewer")
    app.setWindowIcon(QIcon(str(planner_bridge.icon_path())))
    configure_pyqtgraph()
    planner_bridge.theme.apply()
    from .widgets.style import apply_app_style

    apply_app_style(app)  # the viewer's one table look on top of the planner theme
    marks["Qt + theme"] = time.perf_counter()

    from .main_window import MainWindow

    marks["viewer modules"] = time.perf_counter()
    window = MainWindow()
    marks["window built"] = time.perf_counter()
    window.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
    if planner_bridge.title_bar.wanted():
        planner_bridge.title_bar.install(window)
    window.show()
    planner_bridge.theme.style_native_frame(window)  # Windows: title bar in the theme (DWM)
    marks["shown"] = time.perf_counter()
    steps, last = [], started
    for name, at in marks.items():
        steps.append(f"{name} {at - last:.2f}")
        last = at
    logging.getLogger(__name__).info(
        "Window shown %.2f s after start (%s s; Python %s on %s, device pixel ratio %.2f; "
        "logs %s)", last - started, ", ".join(steps), sys.version.split()[0], sys.platform,
        window.devicePixelRatioF(), paths.log_dir())
    return app.exec()
