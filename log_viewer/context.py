"""``ViewerContext``: everything a panel, lane module or action may use.

One instance per window, made before any dock. Panels receive it in their
constructor and must reach the rest of the app only through it, so they never import
the main window or each other.

Read:

- ``ctx.index``: ``LogIndex`` (every log, its runs; ``ctx.index.path(name)``)
- ``ctx.selection``: ``Selection`` (``runs()``, ``keys()``, ``color(key)``, ``focus``;
  signals ``runs_changed``, ``keys_changed``, ``focus_changed``)
- ``ctx.timeline``: ``Timeline`` (``time``, ``duration``; signal ``changed(float)``)
- ``ctx.runs()``: the loaded selected runs (``RunData``), in selection order
- ``ctx.log_path(key)``: the raw log file of a run
- ``ctx.cache_dir``: a folder the app may write to (gitignored)

Act:

- ``ctx.set_cursor(t)``: move the shared cursor (s since run start)
- ``ctx.select_run(key, exclusive=False)``: check a run (``exclusive`` unchecks the rest)
- ``ctx.deselect_run(key)``, ``ctx.focus_run(key)``
- ``ctx.status(message, ms=5000)``: status-bar message
- ``ctx.refresh_index()``: rescan the log folder (after importing new logs)
"""

from __future__ import annotations

from pathlib import Path
from typing import Callable

from PyQt6.QtCore import QObject, pyqtSignal

from .log_index import LogIndex, RunKey
from .paths import cache_dir
from .run_data import RunCache, RunData
from .selection import RunLoader, Selection
from .timeline import Timeline


class ViewerContext(QObject):
    #: the index changed (rescan finished, detail batch arrived): list of log names
    index_changed = pyqtSignal(object)
    #: a status-bar message (message, timeout ms)
    status_message = pyqtSignal(str, int)

    def __init__(self, index: LogIndex, cache: RunCache | None = None, parent=None):
        super().__init__(parent)
        self.index = index
        self.run_cache = cache or RunCache()
        self.loader = RunLoader(index, self.run_cache, parent=self)
        self.selection = Selection(self.loader, parent=self)
        self.timeline = Timeline(self)
        self.cache_dir: Path = cache_dir()
        #: set by the main window: rescans the folder and rebuilds the Library
        self._refresh: Callable[[], None] | None = None
        self.selection.runs_changed.connect(self._update_duration)

    # ---- read
    def runs(self) -> list[RunData]:
        return self.selection.runs()

    def log_path(self, key: RunKey) -> Path:
        return self.index.path(key.log)

    # ---- act
    def set_cursor(self, t: float) -> None:
        self.timeline.set_time(t)

    def select_run(self, key: RunKey, exclusive: bool = False) -> None:
        key = RunKey(*key)
        if exclusive:
            self.selection.set_keys([key])
        else:
            self.selection.add(key)
        self.selection.set_focus(key)

    def deselect_run(self, key: RunKey) -> None:
        self.selection.remove(RunKey(*key))

    def focus_run(self, key: RunKey | None) -> None:
        self.selection.set_focus(RunKey(*key) if key is not None else None)

    def status(self, message: str, ms: int = 5000) -> None:
        self.status_message.emit(message, ms)

    def refresh_index(self) -> None:
        if self._refresh is not None:
            self._refresh()

    def shutdown(self) -> None:
        self.timeline.pause()
        self.loader.shutdown()

    def _update_duration(self, runs) -> None:
        self.timeline.set_duration(max((r.duration for r in runs), default=0.0))
