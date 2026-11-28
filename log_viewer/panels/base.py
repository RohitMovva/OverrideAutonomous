"""``ViewerPanel``: the base class of every extension dock (Events, Findings, Notes).

A panel is a QWidget that the main window puts in its own dock. It receives the
``ViewerContext`` (``log_viewer/context.py``) and is told about changes through
three hooks; it never needs to connect to the window itself.

    class EventsPanel(ViewerPanel):
        TITLE = "Events"            # dock title and View-menu entry
        DOCK_ID = "events"          # stable id: saved layouts refer to it
        AREA = "bottom"             # "left" | "right" | "bottom" | "top" default dock area

        def __init__(self, ctx, parent=None):
            super().__init__(ctx, parent)
            ...build widgets...

        def on_runs_changed(self, runs):   # list[RunData], selection order
            ...
        def on_cursor_changed(self, t):    # float, s since run start
            ...
        def on_focus_changed(self, key):   # RunKey | None
            ...

What a panel gets for each run (``RunData``): ``key`` (``RunKey(log, label)``),
``log_path`` (the raw log), ``t0`` / ``t_start_abs`` / ``t_end_abs`` (the run's window
in log time: a raw line stamped ``t_abs`` is at cursor time ``t_abs - run.t0``),
numpy arrays (``run.t``, ``run["cross"]``...), ``actions``, ``resets``, ``warnings``,
``errors``, ``metrics``. ``self.ctx.selection.color(run.key)`` is its colour.

What a panel may do: ``self.ctx.set_cursor(t)``, ``self.ctx.select_run(key,
exclusive=False)``, ``self.ctx.focus_run(key)``, ``self.ctx.status(msg)``. Writing
files: under ``self.ctx.cache_dir`` or a folder of your own, always with
``newline="\\n"``.

Hooks are called on the UI thread; exceptions raised in them are caught and logged
by the window (an exception escaping a Qt handler would kill the app), but keep them
fast: ``on_cursor_changed`` fires up to 60 times a second during playback.
"""

from __future__ import annotations

import logging

from PyQt6.QtWidgets import QWidget

logger = logging.getLogger(__name__)


class ViewerPanel(QWidget):
    TITLE = "Panel"
    DOCK_ID = "panel"
    AREA = "right"

    def __init__(self, ctx, parent=None):
        super().__init__(parent)
        self.ctx = ctx

    def on_runs_changed(self, runs: list) -> None:
        """The loaded selected runs changed (RunData list, selection order)."""

    def on_cursor_changed(self, t: float) -> None:
        """The shared cursor moved (s since run start)."""

    def on_focus_changed(self, key) -> None:
        """The focused run (last clicked in the Library) changed; RunKey or None."""


def connect_panel(panel: ViewerPanel, ctx) -> None:
    """Wire a panel's hooks to the context (the main window does this)."""

    def guard(name):
        def call(*args):
            try:
                getattr(panel, name)(*args)
            except Exception:
                logger.exception("%s.%s failed", type(panel).__name__, name)
        return call

    ctx.selection.runs_changed.connect(guard("on_runs_changed"))
    ctx.timeline.changed.connect(guard("on_cursor_changed"))
    ctx.selection.focus_changed.connect(guard("on_focus_changed"))
