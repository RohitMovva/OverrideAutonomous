"""The Library's data: every log in the log folder, what route it ran, and its runs.

Two tiers, both cached on disk (``<cache>/index.json``) keyed by each file's size
and mtime, so a second launch only stats the folder:

1. **Head** (``LogIndex.refresh``, ~0.03 ms a file locally, ~3 ms over
   ``\\wsl.localhost``): name, day and boot from the file name, the route loaded at
   boot from the first 20 KB, the import time from ``tests/logs/.imported.json``.
   Enough to draw the tree. The folder is read with one listing (no stat per file);
   with a time budget, heads that do not fit are finished by ``HeadScanner`` in a
   thread pool while the window is already up.
2. **Detail** (``IndexBuilder``, in a spawn process pool, never on the UI thread):
   sessions, runs (label, route, how it ended: completed / timed out / cut short, or
   exactly from COMPSTATE lines on newer firmware; build stamp, duration, tick count,
   warning and error counts) and which streams the log
   carries, from ``index_scan.detail_scan``.

A third kind of fact needs a full parse: a run's worst cross-track error (the
Library's "Max xt"). ``MetricsFiller`` computes it for every run in the background
after the two index passes (low-priority processes, newest logs first), the viewer
records it as well whenever it loads a run, and ``LogIndex.set_run_metrics`` caches
it with the rest.

A run's identity everywhere in the viewer is ``RunKey(log, label)``.
"""

from __future__ import annotations

import json
import logging
import os
import tempfile
import time
from concurrent.futures import Future, ProcessPoolExecutor, ThreadPoolExecutor
from dataclasses import dataclass, field
from multiprocessing import get_context
from pathlib import Path
from typing import Iterable, Iterator, NamedTuple

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from . import index_scan
from .paths import cache_dir, log_dir

logger = logging.getLogger(__name__)

#: Bump when what is stored per entry changes; older caches are rebuilt.
INDEX_VERSION = 4
NO_ROUTE = "(no route recorded)"
REGISTRY_NAME = ".imported.json"


class RunKey(NamedTuple):
    """One run: the log file's name (in the log folder) and the parser's run label."""

    log: str
    label: str

    def __str__(self) -> str:
        return f"{self.log}:{self.label}"


@dataclass
class RunInfo:
    """What the index knows about one run (from the detail tier)."""

    key: RunKey
    route: str | None
    t_start: float | None  # log timestamps, s since boot
    t_end: float | None
    ticks: int
    completed: bool
    warnings: int
    errors: int
    analyzable: bool  # >= index_scan.MIN_TICKS ticks, i.e. parse_log's trajectory_runs keeps it
    metrics: dict = field(default_factory=dict)  # e.g. {"max_cross": 2.1} once loaded
    #: index_scan.END_COMPLETED / END_TIMEOUT / END_CUT, or from COMPSTATE (firmware
    #: from 2026-11-11) END_STOPPED / END_FIELD / END_LOST
    end: str = index_scan.END_CUT
    planned_s: float | None = None  # the route's length, when its load line says
    end_reason: str | None = None   # the parser's Run.end_reason
    end_after_s: float | None = None  # when it ended, s after the run start
    build: str | None = None        # firmware build stamp ("Nov 11 2026 14:03:22")
    build_epoch: int | None = None

    @property
    def end_text(self) -> str:
        return index_scan.end_text(self.end, self.end_reason, self.end_after_s)

    @property
    def build_label(self) -> str:
        return index_scan.build_label(self.build, self.build_epoch)

    @property
    def duration(self) -> float:
        if self.t_start is None or self.t_end is None:
            return 0.0
        return max(0.0, self.t_end - self.t_start)

    @property
    def route_name(self) -> str:
        return self.route or NO_ROUTE


@dataclass
class LogEntry:
    name: str
    size: int
    mtime_ns: int
    day: str | None  # ISO date from the name, None for legacy names
    boot: int | None
    suffix: str
    route_head: str | None  # route loaded at boot (head tier)
    imported: str | None = None  # import time from .imported.json
    detail: dict | None = None  # index_scan.detail_scan output
    run_metrics: dict = field(default_factory=dict)  # label -> {"max_cross": ...}

    def runs(self) -> list[RunInfo]:
        if not self.detail:
            return []
        out = []
        for r in self.detail["runs"]:
            out.append(RunInfo(
                key=RunKey(self.name, r["label"]), route=r["route"], t_start=r["t_start"],
                t_end=r["t_end"], ticks=r["ticks"], completed=r["completed"],
                warnings=r["warnings"], errors=r["errors"], analyzable=r["analyzable"],
                metrics=dict(self.run_metrics.get(r["label"], {})),
                end=r.get("end") or index_scan.end_state(
                    r["completed"], (r["t_end"] - r["t_start"])
                    if r["t_start"] is not None and r["t_end"] is not None else None),
                planned_s=r.get("planned_s"), end_reason=r.get("end_reason"),
                end_after_s=r.get("end_after_s"), build=r.get("build"),
                build_epoch=r.get("build_epoch")))
        return out

    def to_json(self) -> dict:
        return {k: getattr(self, k) for k in (
            "size", "mtime_ns", "day", "boot", "suffix", "route_head", "imported",
            "detail", "run_metrics")}

    @classmethod
    def from_json(cls, name: str, data: dict) -> "LogEntry":
        return cls(name=name, **{k: data.get(k) for k in (
            "size", "mtime_ns", "day", "boot", "suffix", "route_head", "imported",
            "detail")}, run_metrics=data.get("run_metrics") or {})


class LogIndex:
    """All logs in a folder. Plain data (no Qt); ``IndexBuilder`` fills the detail."""

    def __init__(self, folder: Path | None = None, cache_path: Path | None = None):
        self.folder = Path(folder) if folder else log_dir()
        self.cache_path = cache_path or cache_dir() / "index.json"
        self.entries: dict[str, LogEntry] = {}
        self.heads_pending: list[str] = []  # listed, head not read yet (HeadScanner)
        self.stats = {"cached": 0, "scanned": 0, "dropped": 0}

    # ---- loading
    def _read_cache(self) -> dict:
        try:
            data = json.loads(self.cache_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}
        # Entries are keyed by file name + size + mtime only (never the folder's path),
        # so a cache stays valid however the log folder is reached (WSL or \\wsl.localhost)
        if data.get("version") != INDEX_VERSION:
            return {}
        return data.get("entries", {})

    def _registry(self) -> dict:
        try:
            return json.loads((self.folder / REGISTRY_NAME).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}

    def refresh(self, head_budget_s: float | None = None) -> "LogIndex":
        """Bring the index up to date with the folder: reuse cached entries whose size
        and mtime match, head-scan the rest, drop files that are gone.

        The folder is read with one listing (``index_scan.list_logs``), never a stat
        per file. ``head_budget_s`` bounds the head scans done here: once it is spent
        the remaining new files are listed with no route yet and named in
        ``heads_pending``, for ``HeadScanner`` to finish in the background. Locally
        all 1,460 heads take 0.04 s and fit any budget; over ``\\\\wsl.localhost``
        they take ~4 s. ``None`` (the default) scans them all here."""
        cached = self._read_cache() if not self.entries else {
            n: e.to_json() for n, e in self.entries.items() if n not in self.heads_pending}
        registry = self._registry()
        fresh: dict[str, LogEntry] = {}
        stats = {"cached": 0, "scanned": 0, "dropped": 0}
        pending: list[str] = []
        deadline = None if head_budget_s is None else time.perf_counter() + head_budget_s
        for name, size, mtime_ns in index_scan.list_logs(self.folder):
            old = cached.get(name)
            if old and old.get("size") == size and old.get("mtime_ns") == mtime_ns:
                entry = LogEntry.from_json(name, old)
                stats["cached"] += 1
            else:
                name_info = index_scan.parse_name(name)
                entry = LogEntry(name=name, size=size, mtime_ns=mtime_ns,
                                 day=name_info["day"], boot=name_info["boot"],
                                 suffix=name_info["suffix"], route_head=None)
                if deadline is not None and time.perf_counter() > deadline:
                    pending.append(name)
                else:
                    try:
                        entry.route_head = index_scan.head_scan(self.folder / name)["route"]
                    except OSError:
                        pass
                stats["scanned"] += 1
            reg = registry.get(name)
            entry.imported = reg.get("imported") if isinstance(reg, dict) else entry.imported
            fresh[name] = entry
        stats["dropped"] = len(set(cached) - set(fresh))
        self.entries = fresh
        self.heads_pending = pending
        self.stats = stats
        return self

    def apply_head(self, name: str, route: str | None) -> None:
        """A background head scan's result (``HeadScanner``)."""
        entry = self.entries.get(name)
        if entry is not None:
            entry.route_head = route
        try:
            self.heads_pending.remove(name)
        except ValueError:
            pass

    def save(self) -> None:
        """Write the cache atomically (newline="\\n"). Entries whose head has not been
        read yet are left out, so the next launch reads them again."""
        skip = set(self.heads_pending)
        payload = {"version": INDEX_VERSION, "log_dir": str(self.folder),
                   "saved": time.time(),
                   "entries": {n: e.to_json() for n, e in sorted(self.entries.items())
                               if n not in skip}}
        self.cache_path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=self.cache_path.parent, prefix="index.", suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
                json.dump(payload, fh, separators=(",", ":"))
            os.replace(tmp, self.cache_path)
        except OSError:
            logger.exception("Could not save the log index")
            try:
                os.unlink(tmp)
            except OSError:
                pass

    # ---- detail
    def pending(self) -> list[str]:
        """Names whose detail tier is missing."""
        return [n for n, e in self.entries.items() if e.detail is None]

    def apply_detail(self, name: str, detail: dict | None) -> None:
        entry = self.entries.get(name)
        if entry is not None and detail is not None:
            entry.detail = detail

    def scan_details_now(self, names: Iterable[str] | None = None) -> None:
        """Fill the detail tier synchronously (tests, or one file the user needs now)."""
        for name in list(names if names is not None else self.pending()):
            _, detail, _err = index_scan.scan_file(str(self.folder / name))
            self.apply_detail(name, detail)

    def set_run_metrics(self, key: RunKey, **values) -> bool:
        """Record facts known only after a full parse (e.g. max_cross). Returns True
        if anything changed."""
        entry = self.entries.get(key.log)
        if entry is None:
            return False
        current = entry.run_metrics.setdefault(key.label, {})
        changed = any(current.get(k) != v for k, v in values.items())
        current.update(values)
        return changed

    # ---- queries
    def path(self, name: str) -> Path:
        return self.folder / name

    def run(self, key: RunKey) -> RunInfo | None:
        entry = self.entries.get(key.log)
        if entry is None:
            return None
        return next((r for r in entry.runs() if r.key == key), None)

    def iter_runs(self) -> Iterator[tuple[LogEntry, RunInfo]]:
        for entry in self.entries.values():
            for run in entry.runs():
                yield entry, run

    def routes(self) -> list[str]:
        names = set()
        for entry in self.entries.values():
            if entry.detail:
                names.update(r.route_name for r in entry.runs())
            else:
                names.add(entry.route_head or NO_ROUTE)
        return sorted(names)



class IndexBuilder(QObject):
    """Fills the index's detail tier in a spawn process pool.

    Signals: ``progress(done, total)``; ``updated(names)`` in batches (at most every
    ``BATCH_MS``); ``finished()`` once every pending file is scanned (the index is
    saved then). ``start()`` returns at once.
    """

    BATCH_MS = 700

    progress = pyqtSignal(int, int)
    updated = pyqtSignal(object)
    finished = pyqtSignal()

    def __init__(self, index: LogIndex, workers: int | None = None, parent=None):
        super().__init__(parent)
        self.index = index
        self.workers = workers or max(1, min(4, (os.cpu_count() or 2) - 1))
        self._pool: ProcessPoolExecutor | None = None
        self._futures: list[Future] = []
        self._ready: list[tuple[str, dict | None, str | None]] = []
        self._done = 0
        self._total = 0
        self._timer = QTimer(self)
        self._timer.setInterval(50)
        self._timer.timeout.connect(self._collect)
        self._last_emit = 0.0
        self._batch: list[str] = []
        self.running = False

    def start(self, names: list[str] | None = None) -> None:
        names = list(names if names is not None else self.index.pending())
        if not names or self.running:
            if not names:
                self.finished.emit()
            return
        self.running = True
        self._done, self._total = 0, len(names)
        try:
            self._pool = ProcessPoolExecutor(self.workers, mp_context=get_context("spawn"))
            # Big files first, so the pool's tail is short
            names.sort(key=lambda n: -(self.index.entries[n].size if n in self.index.entries else 0))
            self._futures = [self._pool.submit(index_scan.scan_file, str(self.index.path(n)))
                             for n in names]
        except Exception:  # no processes here: scan on a timer in this process instead
            logger.exception("Process pool unavailable; scanning in-process")
            self._pool = None
            self._futures = []
            self._inline = names
        else:
            self._inline = []
        self.progress.emit(0, self._total)
        self._timer.start()

    def _collect(self) -> None:
        try:
            if self._inline:
                budget = time.perf_counter() + 0.03
                while self._inline and time.perf_counter() < budget:
                    self._apply(index_scan.scan_file(str(self.index.path(self._inline.pop()))))
            else:
                still = []
                for fut in self._futures:
                    if fut.done():
                        try:
                            self._apply(fut.result())
                        except Exception as exc:  # a dead worker: skip that file
                            logger.warning("Index scan failed: %s", exc)
                            self._done += 1
                    else:
                        still.append(fut)
                self._futures = still
            now = time.perf_counter()
            finished = not self._futures and not self._inline
            if self._batch and (finished or (now - self._last_emit) * 1000 >= self.BATCH_MS):
                batch, self._batch = self._batch, []
                self._last_emit = now
                self.updated.emit(batch)
            self.progress.emit(self._done, self._total)
            if finished:
                self._finish()
        except Exception:
            logger.exception("Index builder tick failed")

    def _apply(self, result) -> None:
        name, detail, err = result
        if err:
            logger.warning("Could not scan %s: %s", name, err)
        self.index.apply_detail(name, detail)
        self._batch.append(name)
        self._done += 1

    def _finish(self) -> None:
        self._timer.stop()
        self.running = False
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._pool = None
        self.index.save()
        self.finished.emit()

    def stop(self) -> None:
        self._timer.stop()
        self.running = False
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._pool = None


class HeadScanner(QObject):
    """Reads the head tier (route at boot) of the files ``LogIndex.refresh`` left in
    ``heads_pending``, in a thread pool: over ``\\\\wsl.localhost`` each file open
    costs a few ms of latency, so 1,460 heads take ~4 s one after another and ~1 s
    eight at a time. Same signals as ``IndexBuilder``; ``start()`` returns at once.
    """

    BATCH_MS = 300
    THREADS = 8

    progress = pyqtSignal(int, int)
    updated = pyqtSignal(object)
    finished = pyqtSignal()

    def __init__(self, index: LogIndex, threads: int | None = None, parent=None):
        super().__init__(parent)
        self.index = index
        self.threads = threads or self.THREADS
        self._pool: ThreadPoolExecutor | None = None
        self._futures: list[Future] = []
        self._done = 0
        self._total = 0
        self._batch: list[str] = []
        self._last_emit = 0.0
        self._timer = QTimer(self)
        self._timer.setInterval(40)
        self._timer.timeout.connect(self._collect)
        self.running = False

    def start(self, names: list[str] | None = None) -> None:
        names = list(names if names is not None else self.index.heads_pending)
        if self.running:
            return
        if not names:
            self.finished.emit()
            return
        self.running = True
        self._done, self._total = 0, len(names)
        self._pool = ThreadPoolExecutor(self.threads, thread_name_prefix="log-head")
        self._futures = [self._pool.submit(index_scan.head_route, str(self.index.path(n)))
                         for n in names]
        self.progress.emit(0, self._total)
        self._timer.start()

    def _collect(self) -> None:
        try:
            still = []
            for fut in self._futures:
                if not fut.done():
                    still.append(fut)
                    continue
                try:
                    name, route, _ok = fut.result()
                except Exception as exc:
                    logger.warning("Head scan failed: %s", exc)
                else:
                    self.index.apply_head(name, route)
                    self._batch.append(name)
                self._done += 1
            self._futures = still
            now = time.perf_counter()
            finished = not self._futures
            if self._batch and (finished or (now - self._last_emit) * 1000 >= self.BATCH_MS):
                batch, self._batch = self._batch, []
                self._last_emit = now
                self.updated.emit(batch)
            self.progress.emit(self._done, self._total)
            if finished:
                self._timer.stop()
                self.running = False
                self._shutdown()
                self.finished.emit()
        except Exception:
            logger.exception("Head scanner tick failed")

    def _shutdown(self) -> None:
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._pool = None

    def stop(self) -> None:
        self._timer.stop()
        self.running = False
        self._futures = []
        self._shutdown()


class MetricsFiller(QObject):
    """Fills the Library's "Max xt" for every analyzable run that lacks it, in the
    background after the index passes: a spawn process pool at low priority
    (``metrics_scan``), newest logs first, a few files in flight at a time so closing
    the window (``stop``) leaves at most those to finish. Results are cached in the
    index (``LogIndex.set_run_metrics``), so each log is parsed once ever.

    Signals: ``updated(list[RunKey])`` in batches, ``progress(done, total)``,
    ``finished()``. ``start()`` returns at once; ``timings["total_s"]`` is the pass.
    """

    BATCH_MS = 1500
    #: files submitted ahead of the workers (bounded, so stop() is quick)
    IN_FLIGHT = 4

    progress = pyqtSignal(int, int)
    updated = pyqtSignal(object)
    finished = pyqtSignal()

    def __init__(self, index: LogIndex, workers: int | None = None, parent=None):
        super().__init__(parent)
        self.index = index
        self.workers = workers or max(1, min(2, (os.cpu_count() or 2) - 2))
        self._pool: ProcessPoolExecutor | None = None
        self._futures: list[Future] = []
        self._queue: list[str] = []
        self._done = 0
        self._total = 0
        self._batch: list[RunKey] = []
        self._last_emit = 0.0
        self._started = 0.0
        self._timer = QTimer(self)
        self._timer.setInterval(100)
        self._timer.timeout.connect(self._collect)
        self.running = False
        self.timings: dict[str, float] = {}

    def pending(self) -> list[str]:
        """Logs with an analyzable run whose max cross-track is not known, newest first."""
        out = []
        for name, entry in self.index.entries.items():
            if not entry.detail:
                continue
            for r in entry.detail["runs"]:
                if r["analyzable"] and "max_cross" not in entry.run_metrics.get(r["label"], {}):
                    out.append(name)
                    break
        out.sort(key=lambda n: (-self.index.entries[n].mtime_ns, n))
        return out

    def start(self, names: list[str] | None = None) -> None:
        if self.running:
            return
        names = list(names if names is not None else self.pending())
        if not names:
            return
        self._queue = names
        self._done, self._total = 0, len(names)
        try:
            from . import metrics_scan

            self._pool = ProcessPoolExecutor(self.workers, mp_context=get_context("spawn"),
                                             initializer=metrics_scan.lower_priority)
        except Exception:
            logger.exception("Max xt: no process pool; the badge fills as runs are opened")
            return
        self.running = True
        self._started = time.perf_counter()
        self._submit()
        self._timer.start()
        logger.info("Max xt: filling %d logs in the background", len(names))

    def _submit(self) -> None:
        from . import metrics_scan

        while self._pool is not None and self._queue and len(self._futures) < self.IN_FLIGHT:
            name = self._queue.pop(0)
            self._futures.append(self._pool.submit(metrics_scan.max_cross_file,
                                                   str(self.index.path(name))))

    def _collect(self) -> None:
        try:
            still = []
            for fut in self._futures:
                if not fut.done():
                    still.append(fut)
                    continue
                self._done += 1
                try:
                    name, values, err = fut.result()
                except Exception as exc:
                    logger.warning("Max xt scan failed: %s", exc)
                    continue
                if err:
                    logger.warning("Max xt: could not read %s: %s", name, err)
                    values = {}
                entry = self.index.entries.get(name)
                if entry is None or not entry.detail:
                    continue
                for r in entry.detail["runs"]:
                    if not r["analyzable"]:
                        continue
                    key = RunKey(name, r["label"])
                    if key.label in entry.run_metrics and "max_cross" in entry.run_metrics[key.label]:
                        continue  # opened meanwhile: the full parse's value stands
                    self.index.set_run_metrics(key, max_cross=values.get(r["label"]))
                    self._batch.append(key)
            self._futures = still
            self._submit()
            now = time.perf_counter()
            finished = not self._futures and not self._queue
            if self._batch and (finished or (now - self._last_emit) * 1000 >= self.BATCH_MS):
                batch, self._batch = self._batch, []
                self._last_emit = now
                self.updated.emit(batch)
            self.progress.emit(self._done, self._total)
            if finished:
                self.timings["total_s"] = now - self._started
                logger.info("Max xt: %d logs in %.1f s", self._total, self.timings["total_s"])
                self.stop()
                self.finished.emit()
        except Exception:
            logger.exception("Max xt tick failed")

    def stop(self) -> None:
        self._timer.stop()
        self.running = False
        self._queue = []
        self._futures = []
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._pool = None
