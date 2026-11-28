"""``FindingsRunner``: evaluates logs' checks in a spawn process pool and hands the results
back on the UI thread (polled with a timer, like ``IndexBuilder``), through
``FindingsCache``. Falls back to a worker thread when processes are unavailable.

Signals: ``ready(log_name, result)`` and ``failed(log_name, message)``. The pool is
shut down after ``IDLE_MS`` without work, so an idle viewer keeps no worker processes.
"""

from __future__ import annotations

import logging
from concurrent.futures import Future, ProcessPoolExecutor, ThreadPoolExecutor
from multiprocessing import get_context
from pathlib import Path

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from . import findings_engine as engine

logger = logging.getLogger(__name__)


class FindingsRunner(QObject):
    IDLE_MS = 20000

    ready = pyqtSignal(str, object)
    failed = pyqtSignal(str, str)

    def __init__(self, cache: engine.FindingsCache, workers: int = 2, parent=None):
        super().__init__(parent)
        self.cache = cache
        self.workers = workers
        self._pool = None
        self._futures: dict[str, tuple[Future, Path]] = {}
        self._timer = QTimer(self)
        self._timer.setInterval(60)
        self._timer.timeout.connect(self._collect)
        self._idle = QTimer(self)
        self._idle.setSingleShot(True)
        self._idle.setInterval(self.IDLE_MS)
        self._idle.timeout.connect(self._shutdown_pool)

    def busy(self) -> int:
        return len(self._futures)

    def pending(self, log_name: str) -> bool:
        return log_name in self._futures

    def request(self, log_name: str, path: Path) -> dict | None:
        """The cached result at once, or None after queuing an evaluation."""
        hit = self.cache.get(path)
        if hit is not None:
            return hit
        if log_name not in self._futures:
            try:
                fut = self._executor().submit(engine.evaluate_file, str(path))
            except Exception:  # broken pool: one retry on threads
                logger.warning("Findings process pool unavailable; using a thread", exc_info=True)
                self._shutdown_pool()
                self._pool = ThreadPoolExecutor(1, thread_name_prefix="findings")
                fut = self._pool.submit(engine.evaluate_file, str(path))
            self._futures[log_name] = (fut, Path(path))
            self._idle.stop()
            self._timer.start()
        return None

    def _executor(self):
        if self._pool is None:
            try:
                self._pool = ProcessPoolExecutor(self.workers, mp_context=get_context("spawn"))
            except Exception:
                logger.warning("No process pool for findings; using a thread", exc_info=True)
                self._pool = ThreadPoolExecutor(1, thread_name_prefix="findings")
        return self._pool

    def _collect(self) -> None:
        try:
            for name, (fut, path) in list(self._futures.items()):
                if not fut.done():
                    continue
                del self._futures[name]
                try:
                    log_name, result, err = fut.result()
                except Exception as exc:  # a dead worker process
                    log_name, result, err = name, None, f"{type(exc).__name__}: {exc}"
                    self._shutdown_pool()
                if result is None:
                    self.failed.emit(name, err or "unknown error")
                    continue
                self.cache.put(path, result)
                self.ready.emit(name, result)
            if not self._futures:
                self._timer.stop()
                self._idle.start()
        except Exception:
            logger.exception("Findings collection failed")

    def _shutdown_pool(self) -> None:
        if self._pool is not None:
            try:
                self._pool.shutdown(wait=False, cancel_futures=True)
            except Exception:
                pass
            self._pool = None

    def shutdown(self) -> None:
        try:
            self._timer.stop()
            self._idle.stop()
        except RuntimeError:  # the timers' C++ side is already gone
            pass
        self._futures.clear()
        self._shutdown_pool()
