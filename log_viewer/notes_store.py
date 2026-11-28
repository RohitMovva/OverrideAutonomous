"""Per-run notes and tags, shared by the Notes dock, the Library and Import from Card.

Where they live
---------------
One file, ``run_notes.json``, **in the log folder** (``ctx.index.folder``, so
``tests/logs/run_notes.json`` by default), or wherever ``$LOG_VIEWER_NOTES`` points.

- It survives clearing the viewer cache (``log_viewer/.cache``) because it is not in it.
- The WSL run and the Windows run (which reads the logs live over
  ``\\\\wsl.localhost``) both reach the log folder, so they share one notes file. Qt's
  per-user settings would give each its own.
- Notes are keyed by log *file name* + run label, the same key as everything in the
  viewer, and log names are only unique within their folder: the notes belong with
  the folder.
- The index scanner skips it (``index_scan.log_files`` lists only ``.txt`` / ``.log``).

The format is JSON written with sorted keys, two-space indent and one tag list per
run, so a change to one run's note is a small, readable git diff::

    {
      "format": "log-viewer-notes",
      "logs": {
        "10242026-169.txt": {
          "*": {"note": "battery swapped before this boot"},
          "s0r0": {"note": "clipped the goal", "tags": ["bad start", "field B"]}
        }
      },
      "version": 1
    }

The label ``"*"`` holds a note / tags for the whole log (every run of that boot).
A run's *effective* tags are its own plus its log's. Two tags carry meaning:
``star`` and ``exclude`` (the quick states; the Library can hide excluded runs).

Writes are atomic (temp file in the same folder, then ``os.replace``) with
``newline="\\n"``. Before each write the file is re-read if another viewer changed
it, and only the edited run is replaced, so two viewers editing different runs do
not lose each other's notes (the same run edited in both: the later save wins).

``store_for(folder)`` returns the one ``NotesStore`` per notes file, so the Notes dock
and the Library (which never see each other) edit the same object; its ``changed``
signal tells both what moved.
"""

from __future__ import annotations

import json
import logging
import os
import re
import tempfile
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

from PyQt6.QtCore import QObject, pyqtSignal

logger = logging.getLogger(__name__)

NOTES_ENV = "LOG_VIEWER_NOTES"
FILE_NAME = "run_notes.json"
FORMAT = "log-viewer-notes"
VERSION = 1
#: run label of a note about the whole log
LOG_LABEL = "*"

STAR = "star"
EXCLUDE = "exclude"
#: offered as quick-toggle chips even before anyone has used them
COMMON_TAGS = ("good baseline", "bad start", "low battery", "field A", "field B")

_SPACE = re.compile(r"\s+")


def normalize_tag(tag: str) -> str:
    """Trim, collapse spaces, drop commas (they separate tags when typed)."""
    return _SPACE.sub(" ", str(tag).replace(",", " ")).strip()


def tag_sort_key(tag: str) -> tuple:
    return (tag.casefold(), tag)


def parse_tags(text: str) -> list[str]:
    """``"field B, low battery"`` -> ``["field B", "low battery"]``."""
    return [t for t in (normalize_tag(p) for p in str(text).split(",")) if t]


@dataclass(frozen=True)
class Note:
    text: str = ""
    tags: tuple[str, ...] = ()

    @property
    def empty(self) -> bool:
        return not self.text.strip() and not self.tags

    def to_json(self) -> dict:
        out: dict = {}
        if self.text.strip():
            out["note"] = self.text.rstrip()
        if self.tags:
            out["tags"] = list(self.tags)
        return out

    @classmethod
    def from_json(cls, data) -> "Note":
        if not isinstance(data, dict):
            return cls()
        tags = data.get("tags") or []
        if isinstance(tags, str):
            tags = parse_tags(tags)
        return cls(str(data.get("note") or ""), _clean_tags(tags))


def _clean_tags(tags: Iterable[str]) -> tuple[str, ...]:
    seen: dict[str, str] = {}
    for t in tags:
        t = normalize_tag(t)
        if t and t.casefold() not in seen:
            seen[t.casefold()] = t
    return tuple(sorted(seen.values(), key=tag_sort_key))


def _key(key) -> tuple[str, str]:
    log, label = key
    return str(log), str(label)


def notes_path(folder: Path | str) -> Path:
    override = os.environ.get(NOTES_ENV, "").strip()
    return Path(override) if override else Path(folder) / FILE_NAME


class NotesStore(QObject):
    """Notes for one log folder. Plain dict behind a Qt signal; all on the UI thread."""

    #: set of (log, label) whose note changed; label LOG_LABEL = the whole log.
    #: ``None`` means "anything may have changed" (the file was reloaded).
    changed = pyqtSignal(object)
    #: the Library's user clicked a run row (checked or not): the Notes dock edits it
    focus_requested = pyqtSignal(object)
    #: someone (Import from Card) wants a run shown in the Library
    reveal_requested = pyqtSignal(object)
    #: a save failed (message) or succeeded again ("")
    save_error = pyqtSignal(str)

    def __init__(self, path: Path, parent=None):
        super().__init__(parent)
        self.path = Path(path)
        self._data: dict[tuple[str, str], Note] = {}
        self._stamp: tuple[int, int] | None = None
        self.last_error = ""
        self._load()

    # ---- file
    def _file_stamp(self) -> tuple[int, int] | None:
        try:
            st = self.path.stat()
        except OSError:
            return None
        return (st.st_size, st.st_mtime_ns)

    def _read(self) -> dict[tuple[str, str], Note]:
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return {}
        except (OSError, ValueError) as exc:
            logger.warning("Could not read notes %s: %s", self.path, exc)
            return dict(self._data)
        out = {}
        logs = raw.get("logs") if isinstance(raw, dict) else None
        for log, runs in (logs or {}).items():
            if not isinstance(runs, dict):
                continue
            for label, data in runs.items():
                note = Note.from_json(data)
                if not note.empty:
                    out[(str(log), str(label))] = note
        return out

    def _load(self) -> None:
        self._stamp = self._file_stamp()
        self._data = self._read()

    def reload_if_changed(self) -> bool:
        """Re-read the file if another viewer wrote it. Cheap (one stat)."""
        stamp = self._file_stamp()
        if stamp == self._stamp:
            return False
        old = self._data
        self._load()
        if old != self._data:
            self.changed.emit(None)
        return True

    def to_json_text(self) -> str:
        logs: dict[str, dict] = {}
        for (log, label), note in self._data.items():
            if not note.empty:
                logs.setdefault(log, {})[label] = note.to_json()
        payload = {"format": FORMAT, "version": VERSION, "logs": logs}
        return json.dumps(payload, indent=2, sort_keys=True, ensure_ascii=False) + "\n"

    def _write(self) -> None:
        text = self.to_json_text()
        folder = self.path.parent
        folder.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=folder, prefix=".run_notes.", suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(text)
            os.replace(tmp, self.path)
        except BaseException:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
        self._stamp = self._file_stamp()

    def _commit(self, changes: dict[tuple[str, str], Note]) -> None:
        """Apply edits on top of the file as it is now, write, then announce."""
        if self._file_stamp() != self._stamp:
            self._data = self._read()  # another viewer wrote: keep its other edits
        really = {}
        for k, note in changes.items():
            if self._data.get(k, Note()) != note:
                really[k] = note
        for k, note in really.items():
            if note.empty:
                self._data.pop(k, None)
            else:
                self._data[k] = note
        if not really:
            return
        try:
            self._write()
        except OSError as exc:
            self.last_error = f"Could not save notes to {self.path}: {exc.strerror or exc}"
            logger.warning(self.last_error)
            self.save_error.emit(self.last_error)
        else:
            if self.last_error:
                self.last_error = ""
                self.save_error.emit("")
        self.changed.emit(set(really))

    # ---- read
    def get(self, key) -> Note:
        return self._data.get(_key(key), Note())

    def log_note(self, log: str) -> Note:
        return self._data.get((str(log), LOG_LABEL), Note())

    def tags(self, key) -> tuple[str, ...]:
        """Effective tags of a run: its own and its log's."""
        log, label = _key(key)
        own = self._data.get((log, label))
        whole = self._data.get((log, LOG_LABEL)) if label != LOG_LABEL else None
        if whole is None:
            return own.tags if own else ()
        return _clean_tags((own.tags if own else ()) + whole.tags)

    def has(self, key, tag: str) -> bool:
        tag = tag.casefold()
        return any(t.casefold() == tag for t in self.tags(key))

    def is_excluded(self, key) -> bool:
        return self.has(key, EXCLUDE)

    def is_starred(self, key) -> bool:
        return self.has(key, STAR)

    def has_text(self, key) -> bool:
        log, label = _key(key)
        own = self._data.get((log, label))
        whole = self._data.get((log, LOG_LABEL))
        return bool((own and own.text.strip()) or (whole and whole.text.strip()))

    def search_text(self, key) -> str:
        """Lower-case tags + note text (run and log) for the Library's search."""
        log, label = _key(key)
        parts = list(self.tags(key))
        for k in ((log, label), (log, LOG_LABEL)):
            n = self._data.get(k)
            if n and n.text:
                parts.append(n.text)
        return " ".join(parts).lower()

    def tag_counts(self) -> Counter:
        """How many notes use each tag (spelling as first stored)."""
        counts: Counter = Counter()
        spelling: dict[str, str] = {}
        for note in self._data.values():
            for t in note.tags:
                spelling.setdefault(t.casefold(), t)
                counts[spelling[t.casefold()]] += 1
        return counts

    def all_tags(self) -> list[str]:
        return sorted(self.tag_counts(), key=tag_sort_key)

    def keys(self) -> list[tuple[str, str]]:
        return sorted(self._data)

    def canonical(self, tag: str) -> str:
        """An existing spelling of ``tag`` (case-insensitive), so "Field b" -> "field B"."""
        tag = normalize_tag(tag)
        low = tag.casefold()
        for known in list(self.tag_counts()) + list(COMMON_TAGS) + [STAR, EXCLUDE]:
            if known.casefold() == low:
                return known
        return tag

    # ---- write
    def set_note(self, key, text: str) -> None:
        k = _key(key)
        old = self._data.get(k, Note())
        self._commit({k: Note(str(text), old.tags)})

    def set_tags(self, key, tags: Iterable[str]) -> None:
        k = _key(key)
        old = self._data.get(k, Note())
        self._commit({k: Note(old.text, _clean_tags(self.canonical(t) for t in tags))})

    def add_tag(self, keys, tag: str) -> None:
        tag = self.canonical(tag)
        if not tag:
            return
        changes = {}
        for key in keys:
            k = _key(key)
            old = self._data.get(k, Note())
            tags = list(old.tags)
            if tag == STAR:
                tags = [t for t in tags if t.casefold() != EXCLUDE]
            elif tag == EXCLUDE:
                tags = [t for t in tags if t.casefold() != STAR]
            changes[k] = Note(old.text, _clean_tags(tags + [tag]))
        self._commit(changes)

    def remove_tag(self, keys, tag: str) -> None:
        low = normalize_tag(tag).casefold()
        changes = {}
        for key in keys:
            k = _key(key)
            old = self._data.get(k, Note())
            changes[k] = Note(old.text, tuple(t for t in old.tags if t.casefold() != low))
        self._commit(changes)

    def toggle_tag(self, key, tag: str) -> bool:
        """Flip a tag on one run's own tags. Returns the new state."""
        own = self.get(key).tags
        on = any(t.casefold() == tag.casefold() for t in own)
        if on:
            self.remove_tag([key], tag)
        else:
            self.add_tag([key], tag)
        return not on


_STORES: dict[str, NotesStore] = {}


def store_for(folder: Path | str) -> NotesStore:
    """The shared store of a log folder (``$LOG_VIEWER_NOTES`` overrides the file)."""
    path = notes_path(folder)
    try:
        ident = str(path.resolve())
    except OSError:
        ident = str(path)
    store = _STORES.get(ident)
    if store is None:
        store = _STORES[ident] = NotesStore(path)
    else:
        store.reload_if_changed()
    return store


def store_for_context(ctx) -> NotesStore:
    return store_for(ctx.index.folder)
