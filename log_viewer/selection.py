"""Which runs are selected (checked in the Library), their colours, and loading them.

``Selection`` is the single source of truth for "the runs on screen":

- ``keys()``: the checked ``RunKey``s in the order they were checked;
- ``runs()``: the ``RunData`` of those that have loaded (same order);
- ``slot(key)`` / ``color(key)``: the run's palette colour, stable while selected;
- ``focus``: the one run last clicked (panels that show one run use it).

Signals: ``keys_changed(list[RunKey])`` at once, ``runs_changed(list[RunData])``
when the loaded set changes (after background loading), ``focus_changed(key)``,
``loading_changed(int)`` (runs still loading).

``RunLoader`` parses logs in worker threads through ``RunCache`` and hands the
results back on the UI thread.
"""

from __future__ import annotations

import logging
from concurrent.futures import ThreadPoolExecutor
from typing import Callable, Iterable

from PyQt6.QtCore import QObject, pyqtSignal
from PyQt6.QtGui import QColor

from . import palette
from .log_index import LogIndex, RunKey
from .run_data import RunCache, RunData

logger = logging.getLogger(__name__)


class RunLoader(QObject):
    """Loads every analyzable run of a log off the UI thread.

    ``request(log_name)``; results arrive as ``loaded(log_name, list[RunData])`` or
    ``failed(log_name, message)``. ``prepare_hooks`` (callables taking a RunData) run
    in the worker after loading: lanes use them for expensive derivations.
    """

    loaded = pyqtSignal(str, object)
    failed = pyqtSignal(str, str)

    def __init__(self, index: LogIndex, cache: RunCache, workers: int = 2, parent=None):
        super().__init__(parent)
        self.index = index
        self.cache = cache
        self.prepare_hooks: list[Callable[[RunData], None]] = []
        self._pool = ThreadPoolExecutor(workers, thread_name_prefix="run-loader")
        self._inflight: set[str] = set()

    def request(self, log_name: str) -> None:
        if log_name in self._inflight:
            return
        self._inflight.add(log_name)
        path = self.index.path(log_name)
        self._pool.submit(self._work, log_name, path)

    def _work(self, log_name, path) -> None:
        try:
            runs = self.cache.load_log(path)
            for run in runs:
                for hook in self.prepare_hooks:
                    try:
                        hook(run)
                    except Exception:
                        logger.exception("Lane prepare hook failed on %s", run.key)
            self.loaded.emit(log_name, runs)
        except Exception as exc:  # emit, never raise in a worker
            logger.exception("Could not load %s", log_name)
            self.failed.emit(log_name, f"{type(exc).__name__}: {exc}")
        finally:
            self._inflight.discard(log_name)

    def load_now(self, log_name: str) -> list[RunData]:
        """Synchronous load (tests and scripts)."""
        runs = self.cache.load_log(self.index.path(log_name))
        for run in runs:
            for hook in self.prepare_hooks:
                hook(run)
        return runs

    def shutdown(self) -> None:
        self._pool.shutdown(wait=False, cancel_futures=True)


class Selection(QObject):
    keys_changed = pyqtSignal(object)
    runs_changed = pyqtSignal(object)
    focus_changed = pyqtSignal(object)
    loading_changed = pyqtSignal(int)
    #: a log failed to load: (RunKey list, message)
    load_failed = pyqtSignal(object, str)

    def __init__(self, loader: RunLoader, parent=None):
        super().__init__(parent)
        self.loader = loader
        self._keys: list[RunKey] = []
        self._slots: dict[RunKey, int] = {}
        self._loaded: dict[RunKey, RunData] = {}
        self._missing: set[RunKey] = set()  # asked for but not in the parsed log
        self.focus: RunKey | None = None
        loader.loaded.connect(self._on_loaded)
        loader.failed.connect(self._on_failed)

    # ---- queries
    def keys(self) -> list[RunKey]:
        return list(self._keys)

    def runs(self) -> list[RunData]:
        return [self._loaded[k] for k in self._keys if k in self._loaded]

    def run(self, key: RunKey) -> RunData | None:
        return self._loaded.get(key) if key in self._keys else None

    def pending(self) -> list[RunKey]:
        return [k for k in self._keys if k not in self._loaded and k not in self._missing]

    def slot(self, key: RunKey) -> int:
        return self._slots.get(key, 0)

    def color(self, key: RunKey) -> QColor:
        return palette.color_for_slot(self.slot(key))

    def hex(self, key: RunKey) -> str:
        return palette.hex_for_slot(self.slot(key))

    def is_selected(self, key: RunKey) -> bool:
        return key in self._slots

    # ---- changes
    def set_keys(self, keys: Iterable[RunKey]) -> None:
        keys = list(dict.fromkeys(RunKey(*k) for k in keys))
        if keys == self._keys:
            return
        for k in list(self._slots):
            if k not in keys:
                del self._slots[k]
        used = set(self._slots.values())
        for k in keys:
            if k not in self._slots:
                slot = 0
                while slot in used:
                    slot += 1
                self._slots[k] = slot
                used.add(slot)
        old_loaded = [k for k in self._keys if k in self._loaded]
        self._keys = keys
        if self.focus not in self._slots:
            self.set_focus(keys[-1] if keys else None)
        self.keys_changed.emit(self.keys())
        for log in dict.fromkeys(k.log for k in self.pending()):
            self.loader.request(log)
        self.loading_changed.emit(len(self.pending()))
        if [k for k in self._keys if k in self._loaded] != old_loaded:
            self.runs_changed.emit(self.runs())

    def add(self, key: RunKey) -> None:
        if key not in self._keys:
            self.set_keys(self._keys + [key])

    def remove(self, key: RunKey) -> None:
        if key in self._keys:
            self.set_keys([k for k in self._keys if k != key])

    def clear(self) -> None:
        self.set_keys([])

    def set_focus(self, key: RunKey | None) -> None:
        if key == self.focus:
            return
        self.focus = key
        self.focus_changed.emit(key)

    # ---- loader results
    def _on_loaded(self, log_name: str, runs: list) -> None:
        changed = False
        labels = set()
        for run in runs:
            labels.add(run.key.label)
            if run.key not in self._loaded:
                self._loaded[run.key] = run
                changed = changed or run.key in self._keys
        for k in self._keys:
            if k.log == log_name and k.label not in labels:
                self._missing.add(k)  # the index listed it, the parser did not keep it
        # Keep memory bounded: forget loaded runs nobody has selected (RunCache keeps them)
        for k in [k for k in self._loaded if k not in self._slots]:
            if len(self._loaded) > 64:
                del self._loaded[k]
        self.loading_changed.emit(len(self.pending()))
        if changed:
            self.runs_changed.emit(self.runs())

    def _on_failed(self, log_name: str, message: str) -> None:
        bad = [k for k in self._keys if k.log == log_name]
        self._missing.update(bad)
        self.loading_changed.emit(len(self.pending()))
        self.load_failed.emit(bad, message)
