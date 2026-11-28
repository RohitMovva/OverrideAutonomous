"""Findings engine: evaluates ``log_analysis.checks`` on whole logs, off the UI thread,
and caches the results on disk. No Qt here, and nothing but the standard library at
import time: ``evaluate_file`` runs in spawned worker processes, which import this
module fresh.

One evaluation covers a whole log: the drive checks per trajectory run (keyed by run
label, as ``RunKey.label``) and the subsystem checks (health, lift, roller, chainbar)
over the log, as pytest judges them. See ``checks.evaluate_log``.

Cache: one JSON file per log under ``<cache>/findings/``, named by the log and a
fingerprint of its name, size, mtime and ``cache_version()`` (``checks.CHECKS_VERSION``
plus ``ENGINE_VERSION``), like ``RunCache``.
"""

from __future__ import annotations

import hashlib
import json
import logging
import threading
import time
from collections import OrderedDict
from pathlib import Path

logger = logging.getLogger(__name__)

#: Bump when what this module stores changes (``checks.CHECKS_VERSION`` covers the checks).
ENGINE_VERSION = 1


def _checks():
    from log_viewer.paths import ensure_log_analysis  # stdlib only

    ensure_log_analysis()
    from log_analysis import checks  # noqa: PLC0415

    return checks


def cache_version() -> str:
    return f"{_checks().CHECKS_VERSION}.{ENGINE_VERSION}"


def evaluate_file(path: str) -> tuple[str, dict | None, str | None]:
    """Worker entry point: (log name, result dict, error text). Never raises."""
    name = Path(path).name
    try:
        t0 = time.perf_counter()
        result = _checks().evaluate_log(path)
        result["timing"]["total_s"] = time.perf_counter() - t0
        return name, result, None
    except Exception as exc:  # noqa: BLE001 - reported to the panel, never raised in a worker
        logger.exception("Findings evaluation failed for %s", name)
        return name, None, f"{type(exc).__name__}: {exc}"


class FindingsCache:
    """Results per log: memory LRU, then the JSON file. Thread-safe."""

    MEMORY_LOGS = 64

    def __init__(self, folder: Path):
        self.folder = Path(folder)
        self._memory: OrderedDict[str, dict] = OrderedDict()
        self._lock = threading.Lock()
        self._version = cache_version()

    def fingerprint(self, path: Path) -> str:
        st = path.stat()
        raw = f"{path.name}|{st.st_size}|{st.st_mtime_ns}|{self._version}"
        return hashlib.sha1(raw.encode()).hexdigest()[:16]

    def _file(self, path: Path, fp: str) -> Path:
        return self.folder / f"{path.name.replace('.', '_')}-{fp}.json"

    def get(self, path: Path) -> dict | None:
        path = Path(path)
        try:
            fp = self.fingerprint(path)
        except OSError:
            return None
        key = f"{path.name}|{fp}"
        with self._lock:
            if key in self._memory:
                self._memory.move_to_end(key)
                return self._memory[key]
        file = self._file(path, fp)
        if not file.is_file():
            return None
        try:
            data = json.loads(file.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            logger.warning("Findings cache %s unreadable; re-evaluating", file)
            return None
        self._remember(key, data)
        return data

    def put(self, path: Path, data: dict) -> None:
        path = Path(path)
        try:
            fp = self.fingerprint(path)
        except OSError:
            return
        self._remember(f"{path.name}|{fp}", data)
        file = self._file(path, fp)
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            tmp = file.with_suffix(".tmp")
            with open(tmp, "w", encoding="utf-8", newline="\n") as fh:
                json.dump(data, fh, allow_nan=False, separators=(",", ":"))
            tmp.replace(file)
            stem = path.name.replace(".", "_")
            for old in self.folder.glob(f"{stem}-*.json"):
                if old != file:
                    old.unlink(missing_ok=True)
        except (OSError, ValueError):
            logger.warning("Could not write the findings cache %s", file, exc_info=True)

    def _remember(self, key: str, data: dict) -> None:
        with self._lock:
            self._memory[key] = data
            self._memory.move_to_end(key)
            while len(self._memory) > self.MEMORY_LOGS:
                self._memory.popitem(last=False)
