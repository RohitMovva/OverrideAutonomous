"""The work behind Import from Card, free of Qt: what is on the card, and importing it.

Everything that decides *what* an import does (hash dedupe against
``.imported.json``, the ``<MMDDYYYY>-<boot>.txt`` names, legacy splitting, the registry,
unreadable files) is ``tests/import_logs.py``. This module only adds what a GUI needs
around it: a preview of the card before importing, one file at a time (so progress
can be shown and a cancel lands between files), and archiving after the copy rather
than inside it (see ``import_files``).

Both entry points run in a worker thread and take ``progress(done, total, text)`` and
``should_stop()`` callbacks.
"""

from __future__ import annotations

import datetime as dt
import os
import shutil
import threading
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

from . import paths

Progress = Callable[[int, int, str], None]
Stop = Callable[[], bool]

_SWAP_LOCK = threading.Lock()


def import_logs_module():
    """``tests/import_logs.py`` (imported on first use, never at viewer import)."""
    paths.ensure_log_analysis()
    import import_logs  # noqa: PLC0415

    return import_logs


def today_stamp() -> str:
    return dt.date.today().strftime("%m%d%Y")


# ---- card state ------------------------------------------------------------------


def card_status(card: Path | None = None, windows: bool | None = None) -> tuple[bool, str]:
    """(usable, why not). Only stats the card, so it is cheap enough for a menu."""
    explicit = bool(os.environ.get(paths.CARD_ENV, "").strip())
    card = Path(card) if card is not None else paths.card_dir()
    if windows is None:
        windows = os.name == "nt"
    if windows and not explicit:
        return False, ("The SD card is mounted inside WSL, and this Windows copy of the "
                       f"viewer was not told where: set {paths.CARD_ENV} (for example "
                       r"\\wsl.localhost\Ubuntu\mnt\sdcard), or import from the WSL viewer.")
    try:
        if not card.is_dir():
            return False, f"No SD card at {card}. Insert the card (WSL mounts it there)."
        if not any(card.iterdir()):
            return False, f"Nothing is mounted at {card}. Insert the card, or run: sdcard status"
        # No logs/ folder is fine: the firmware then writes boot_NNNN.txt to the
        # card root, and import_logs.find_card_logs looks there too.
    except OSError as exc:
        return False, f"The card at {card} cannot be read: {exc.strerror or exc}"
    return True, ""


def card_writable(card: Path) -> tuple[bool, str]:
    """Whether files can be moved on the card (archiving). A FAT error remounts it
    read-only."""
    logs = card / "logs"
    if not os.access(logs if logs.is_dir() else card, os.W_OK):
        return False, ("The card is mounted read-only (a FAT error does that): re-insert "
                       "it to archive.")
    return True, ""


# ---- preview ---------------------------------------------------------------------


@dataclass
class CardFile:
    """One file on the card as the import would see it."""

    path: Path
    kind: str  # "boot" | "legacy"
    boot: int | None
    size: int
    state: str  # "new" | "imported" | "unreadable"
    summary: object | None = None  # import_logs.Summary of the new content
    new_chunks: int = 0  # legacy dumps: boots in it not yet imported
    readable_bytes: int = 0
    error: str = ""

    @property
    def label(self) -> str:
        return f"boot {self.boot}" if self.kind == "boot" else self.path.name


@dataclass
class CardScan:
    card: Path
    files: list[CardFile] = field(default_factory=list)
    cancelled: bool = False

    @property
    def new(self) -> list[CardFile]:
        return [f for f in self.files if f.state == "new"]

    @property
    def imported(self) -> list[CardFile]:
        return [f for f in self.files if f.state == "imported"]

    @property
    def unreadable(self) -> list[CardFile]:
        return [f for f in self.files if f.state == "unreadable"]


def scan_card(card: Path, log_dir: Path, progress: Progress | None = None,
              should_stop: Stop | None = None) -> CardScan:
    """Read every card log once and say which are new (by content hash, like the
    import: boot numbers restart when the card is cleared, so names prove nothing)."""
    il = import_logs_module()
    registry = il.load_registry(log_dir)
    known = {e.get("sha256") for e in registry.values() if isinstance(e, dict)}
    found = il.find_card_logs(card)
    scan = CardScan(card)
    for i, c in enumerate(found):
        if should_stop and should_stop():
            scan.cancelled = True
            break
        if progress:
            progress(i, len(found), c.path.name)
        try:
            size = c.path.stat().st_size
        except OSError:
            size = 0
        item = CardFile(c.path, c.kind, c.boot, size, "imported")
        try:
            text = c.path.read_text(encoding="utf-8", errors="surrogateescape")
        except OSError as exc:
            item.state = "unreadable"
            item.error = exc.strerror or str(exc)
            item.readable_bytes = il.readable_prefix_size(c.path)
            scan.files.append(item)
            continue
        chunks = [text] if c.kind == "boot" else il.split_boots(text)
        new = [ch for ch in chunks if il.sha256(ch) not in known]
        if new:
            item.state = "new"
            item.new_chunks = len(new)
            item.summary = il.summarize("".join(new))
        scan.files.append(item)
    if progress:
        progress(len(found), len(found), "")
    return scan


# ---- import ----------------------------------------------------------------------


@dataclass
class ImportResult:
    imported: list = field(default_factory=list)  # import_logs.Imported
    skipped: list = field(default_factory=list)  # CardLog already imported
    unreadable: list = field(default_factory=list)  # import_logs.Unreadable
    archived: list[Path] = field(default_factory=list)
    archive_error: str = ""
    error: str = ""  # a failure that stopped the import (log folder not writable...)
    cancelled: bool = False
    details: dict = field(default_factory=dict)  # dest name -> index_scan detail

    @property
    def names(self) -> list[str]:
        return [i.dest.name for i in self.imported]


@contextmanager
def _only(il, wanted: set[Path]):
    """Make ``import_new`` see only ``wanted`` on the card, for one call.

    ``import_new`` walks the whole card; there is no per-file entry point, and
    re-implementing its loop would fork the naming / dedupe / registry rules. Its
    lookup of ``find_card_logs`` is a module global, so it is narrowed for the
    duration of one call (under a lock; nothing else in the viewer calls it then).
    """
    with _SWAP_LOCK:
        original = il.find_card_logs

        def narrowed(card):
            return [c for c in original(card) if c.path in wanted]

        il.find_card_logs = narrowed
        try:
            yield
        finally:
            il.find_card_logs = original


def _archive(card: Path, source: Path) -> Path:
    """Move one imported file to logs/imported/ on the card (never overwriting an
    older archived boot of the same name: numbers restart when the card is cleared)."""
    folder = card / "logs" / "imported"
    folder.mkdir(parents=True, exist_ok=True)
    dest = folder / source.name
    n = 2
    while dest.exists():
        dest = folder / f"{source.stem}.{n}{source.suffix}"
        n += 1
    shutil.move(str(source), str(dest))
    return dest


def import_files(card: Path, log_dir: Path, files: list[Path], date: str | None = None,
                 archive: bool = False, progress: Progress | None = None,
                 should_stop: Stop | None = None, scan_details: bool = True) -> ImportResult:
    """Import ``files`` (card paths) one at a time with ``import_logs.import_new``.

    Archiving is done here, after ``import_new`` has written the copy *and* the
    registry: inside ``import_new`` a move that fails (a card gone read-only) would
    raise before the registry is saved, and the next import would copy that boot
    again under a ``b`` name.
    """
    il = import_logs_module()
    from . import index_scan  # noqa: PLC0415  (stdlib only)

    date = date or today_stamp()
    result = ImportResult()
    total = len(files)
    for i, path in enumerate(files):
        if should_stop and should_stop():
            result.cancelled = True
            break
        if progress:
            progress(i, total, path.name)
        try:
            with _only(il, {path}):
                imported, skipped, unreadable = il.import_new(card, log_dir, date)
        except OSError as exc:
            result.error = f"Stopped at {path.name}: {exc.strerror or exc} ({exc.filename or log_dir})"
            break
        result.imported.extend(imported)
        result.skipped.extend(skipped)
        result.unreadable.extend(unreadable)
        if archive and imported and not result.archive_error:
            try:
                result.archived.append(_archive(card, path))
            except OSError as exc:
                result.archive_error = (f"Archiving stopped at {path.name}: "
                                        f"{exc.strerror or exc}. The rest stay in logs/ on "
                                        "the card (they are imported).")
        if scan_details:
            for item in imported:
                name, detail, _err = index_scan.scan_file(str(item.dest))
                if detail is not None:
                    result.details[name] = detail
    if progress:
        progress(total if not result.cancelled else len(result.imported), total, "")
    return result


def unreadable_line(bad) -> str:
    """``boot_0031.txt: Input/output error (12,288 of 40,960 B readable)`` (as the CLI)."""
    path = bad.source.path if hasattr(bad, "source") else bad.path
    try:
        size = path.stat().st_size
    except OSError:
        size = getattr(bad, "size", 0)
    err = bad.error if isinstance(bad.error, str) else (bad.error.strerror or str(bad.error))
    return f"{path.name}: {err} ({bad.readable_bytes:,} of {size:,} B readable)"


UNREADABLE_ADVICE = (
    "The card's filesystem is damaged, not the log (a boot cut short by power loss). "
    "The healthy boots were imported. Salvage the readable part with "
    "dd if=<file> of=<dest> bs=512 conv=noerror,sync, then repair the card: "
    "sdcard eject, fsck.vfat -a the device (or chkdsk /f on Windows), re-insert. "
    "The same error remounts the card read-only.")
