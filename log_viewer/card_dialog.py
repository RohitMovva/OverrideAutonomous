"""The Import from Card dialog: preview what is new, import it off the UI thread.

States: *reading* the card (every file is read once to hash it, as the import
does), *ready* (the new boots listed, ticked), *importing* (progress; Stop lands
between files), *done* (counts, unreadable files, Show newest run). Work runs in a
plain thread; results come back through Qt signals (queued onto the UI thread).
"""

from __future__ import annotations

import logging
import threading
from pathlib import Path

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtGui import QBrush, QColor
from PyQt6.QtWidgets import (
    QCheckBox,
    QDialog,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QProgressBar,
    QPushButton,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
)

from . import card_scan, palette
from .log_index import RunKey
from .planner_bridge import theme
from .widgets.style import apply_table_style, shape_icon

logger = logging.getLogger(__name__)

COLUMNS = ("Boot", "Size", "Program", "Route", "Runs", "Length", "Warnings")


def _size(n: int) -> str:
    if n >= 1024 * 1024:
        return f"{n / 1048576:.1f} MB"
    if n >= 1024:
        return f"{n / 1024:.0f} KB"
    return f"{n} B"


class CardImportDialog(QDialog):
    scanned = pyqtSignal(object)  # CardScan
    imported = pyqtSignal(object)  # ImportResult
    progressed = pyqtSignal(int, int, str)
    failed = pyqtSignal(str)

    def __init__(self, ctx, card: Path, parent=None):
        super().__init__(parent)
        self.ctx = ctx
        self.card = Path(card)
        self.log_dir = Path(ctx.index.folder)
        self.date = card_scan.today_stamp()
        self.scan: card_scan.CardScan | None = None
        self.result: card_scan.ImportResult | None = None
        self.state = "reading"
        self.newest: RunKey | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

        self.setWindowTitle("Import from Card")
        self.setModal(True)
        self.resize(820, 520)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 12, 14, 12)
        lay.setSpacing(8)
        self.headline = QLabel()
        self.headline.setStyleSheet("font-size: 11pt; font-weight: 600;")
        self.headline.setWordWrap(True)
        lay.addWidget(self.headline)
        self.subline = QLabel()
        self.subline.setStyleSheet(f"color: {theme.MUTED};")
        self.subline.setWordWrap(True)
        self.subline.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.subline)

        self.table = QTreeWidget()
        self.table.setColumnCount(len(COLUMNS))
        self.table.setHeaderLabels(COLUMNS)
        self.table.setRootIsDecorated(False)
        self.table.setUniformRowHeights(True)
        apply_table_style(self.table)  # the viewer's one table look (widgets/style.py)
        header = self.table.header()
        header.setStretchLastSection(False)
        for col in range(len(COLUMNS)):
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        self.table.itemChanged.connect(self._guard(self._update_buttons))
        lay.addWidget(self.table, 1)

        self.message = QLabel()
        self.message.setWordWrap(True)
        self.message.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.message.hide()
        lay.addWidget(self.message)

        self.archive_box = QCheckBox("Move imported boots to logs/imported/ on the card")
        self.archive_box.setChecked(False)
        lay.addWidget(self.archive_box)
        self.progress = QProgressBar()
        self.progress.setTextVisible(True)
        self.progress.setFormat("%v / %m")
        lay.addWidget(self.progress)

        buttons = QHBoxLayout()
        self.rescan_button = QPushButton("Read Card Again")
        self.rescan_button.setToolTip("Re-read the card (after inserting or changing it)")
        self.rescan_button.clicked.connect(self._guard(lambda *_: self.start_scan()))
        buttons.addWidget(self.rescan_button)
        buttons.addStretch(1)
        self.show_button = QPushButton("Show Newest Run")
        self.show_button.setToolTip("Check the newest imported run and show it in the Library")
        self.show_button.clicked.connect(self._guard(lambda *_: self.show_newest()))
        self.show_button.hide()
        buttons.addWidget(self.show_button)
        self.cancel_button = QPushButton("Cancel")
        self.cancel_button.clicked.connect(self._guard(lambda *_: self._cancel_clicked()))
        buttons.addWidget(self.cancel_button)
        self.import_button = QPushButton("Import")
        self.import_button.setDefault(True)
        self.import_button.clicked.connect(self._guard(lambda *_: self.start_import()))
        buttons.addWidget(self.import_button)
        lay.addLayout(buttons)

        self.scanned.connect(self._guard(self._on_scanned))
        self.imported.connect(self._guard(self._on_imported))
        self.progressed.connect(self._guard(self._on_progress))
        self.failed.connect(self._guard(self._on_failed))
        self._apply_writable()
        self.start_scan()

    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                return fn(*args)
            except Exception:
                logger.exception("Card import handler failed")
        return call

    # ---- threads
    def _run(self, work) -> None:
        self._stop.clear()

        def body():
            try:
                work()
            except Exception as exc:
                logger.exception("Card import worker failed")
                try:
                    self.failed.emit(f"{type(exc).__name__}: {exc}")
                except RuntimeError:  # dialog already gone
                    pass
        self._thread = threading.Thread(target=body, name="card-import", daemon=True)
        self._thread.start()

    def _emit_progress(self, done, total, text):
        try:
            self.progressed.emit(done, total, text)
        except RuntimeError:
            pass

    def busy(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    # ---- reading the card
    def _apply_writable(self) -> None:
        ok, why = card_scan.card_writable(self.card)
        self.archive_box.setEnabled(ok)
        if ok:
            self.archive_box.setToolTip("After copying, move each imported boot file into "
                                        "logs/imported/ on the card, so the next import "
                                        "lists only newer boots. Off by default.")
        else:
            self.archive_box.setChecked(False)
            self.archive_box.setToolTip(why)
            self.archive_box.setText("Move imported boots to logs/imported/ on the card "
                                     "(card is read-only)")

    def start_scan(self) -> None:
        if self.busy():
            return
        self.state = "reading"
        self.table.clear()
        self.message.hide()
        self.show_button.hide()
        self.headline.setText("Reading the card…")
        self.subline.setText(f"{self.card} · every file is read once to check whether it "
                             "is already imported")
        self.progress.setRange(0, 0)
        self.progress.show()
        self._update_buttons()
        card, log_dir = self.card, self.log_dir

        def work():
            scan = card_scan.scan_card(card, log_dir, self._emit_progress, self._stop.is_set)
            try:
                self.scanned.emit(scan)
            except RuntimeError:
                pass
        self._run(work)

    def _on_progress(self, done, total, text) -> None:
        self.progress.setRange(0, max(total, 1))
        self.progress.setValue(done)
        if text and self.state == "reading":
            self.headline.setText(f"Reading the card… {done + 1} of {total}")
        elif text and self.state == "importing":
            self.headline.setText(f"Importing {done + 1} of {total}: {text}")

    def _on_failed(self, message) -> None:
        self.state = "done"
        self.progress.hide()
        self.headline.setText("Import from card failed")
        self._show_message(message, error=True)
        self._update_buttons()

    def _on_scanned(self, scan: card_scan.CardScan) -> None:
        self.scan = scan
        self.state = "ready"
        self.progress.hide()
        self.table.clear()
        self.table.blockSignals(True)
        for f in scan.new + scan.unreadable:
            self._add_row(f)
        self.table.blockSignals(False)
        # ResizeToContents leaves out the check box: size the Boot column by hand
        fm = self.table.fontMetrics()
        widest = max([fm.horizontalAdvance(self.table.topLevelItem(i).text(0))
                      for i in range(self.table.topLevelItemCount())] + [40])
        self.table.header().setSectionResizeMode(0, QHeaderView.ResizeMode.Fixed)
        self.table.setColumnWidth(0, widest + 48)
        n_new, n_old, n_bad = len(scan.new), len(scan.imported), len(scan.unreadable)
        dest = f"{self.log_dir.name}/{self.date}-<boot>.txt"
        if scan.cancelled:
            self.headline.setText("Stopped reading the card")
        elif not scan.files:
            self.headline.setText("No logs on the card")
            self._show_message(f"{self.card / 'logs'} has no boot_NNNN.txt files. Run the "
                               "robot with the card in, then try again.")
        elif not n_new and not n_bad:
            self.headline.setText("Nothing new on the card")
            self._show_message(f"All {n_old} log{'s' if n_old != 1 else ''} on the card "
                               "are already imported.")
        else:
            bits = [f"{n_new} new boot{'s' if n_new != 1 else ''} on the card"]
            if n_bad:
                bits.append(f"{n_bad} unreadable")
            self.headline.setText(", ".join(bits))
        self.subline.setText(f"{n_old} already imported · copies go to {dest} "
                             f"({self.log_dir})")
        if n_bad:
            self._show_message(
                (f"{n_bad} files cannot be read (damaged FAT chain): they are listed in red"
                 if n_bad != 1 else
                 "1 file cannot be read (damaged FAT chain): it is listed in red")
                + " and is reported, not copied. The others import normally.",
                error=True)
        self._update_buttons()

    def _add_row(self, f: card_scan.CardFile) -> None:
        s = f.summary
        if f.state == "unreadable":
            cells = [f.label, _size(f.size), "", "", "", "",
                     f"unreadable: {f.readable_bytes:,} of {f.size:,} B"]
        else:
            label = f.label if f.kind == "boot" else f"{f.label} ({f.new_chunks} boots)"
            problems = []
            if s.errors:
                problems.append(f"{s.errors} err")
            if s.warnings:
                problems.append(f"{s.warnings} warn")
            route = "" if s.route == "?" else s.route
            cells = [label, _size(f.size), "" if s.program == "?" else s.program, route,
                     str(s.runs), f"{s.duration_s:.0f} s", " ".join(problems)]
        item = QTreeWidgetItem(cells)
        item.setData(0, Qt.ItemDataRole.UserRole, str(f.path))
        for col in (1, 4, 5):
            item.setTextAlignment(col, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        if f.state == "unreadable":
            item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsUserCheckable)
            red = QBrush(QColor(palette.ERROR))
            for col in range(len(COLUMNS)):
                item.setForeground(col, red)
            item.setToolTip(0, f"{f.path}: {f.error}. The card's filesystem is damaged here; "
                               "this file is skipped.")
        else:
            item.setFlags(item.flags() | Qt.ItemFlag.ItemIsUserCheckable)
            item.setCheckState(0, Qt.CheckState.Checked)
            tip = f"{f.path.name}: {s}"
            for col in range(len(COLUMNS)):
                item.setToolTip(col, tip)
            if s.errors:
                item.setForeground(6, QBrush(QColor(palette.ERROR)))
            elif s.warnings:
                item.setForeground(6, QBrush(QColor(palette.WARNING)))
            if not s.runs:
                item.setForeground(4, QBrush(QColor(theme.MUTED)))
        self.table.addTopLevelItem(item)

    def checked_files(self) -> list[Path]:
        out = []
        for i in range(self.table.topLevelItemCount()):
            item = self.table.topLevelItem(i)
            if (item.flags() & Qt.ItemFlag.ItemIsUserCheckable
                    and item.checkState(0) == Qt.CheckState.Checked):
                out.append(Path(item.data(0, Qt.ItemDataRole.UserRole)))
        return out

    # ---- importing
    def start_import(self) -> None:
        if self.busy() or self.state != "ready":
            return
        files = self.checked_files()
        # unreadable files go through the import too, so they are reported as the CLI does
        if self.scan is not None:
            files += [f.path for f in self.scan.unreadable]
        if not files:
            return
        self.state = "importing"
        self.table.setEnabled(False)
        self.archive_box.setEnabled(False)
        self.progress.setRange(0, len(files))
        self.progress.setValue(0)
        self.progress.show()
        self._update_buttons()
        card, log_dir, date, archive = self.card, self.log_dir, self.date, self.archive_box.isChecked()

        def work():
            result = card_scan.import_files(card, log_dir, files, date, archive,
                                            self._emit_progress, self._stop.is_set)
            try:
                self.imported.emit(result)
            except RuntimeError:
                pass
        self._run(work)

    def _on_imported(self, result: card_scan.ImportResult) -> None:
        self.result = result
        self.state = "done"
        self.progress.hide()
        self.table.setEnabled(True)
        n = len(result.imported)
        runs = sum(i.summary.runs for i in result.imported)
        head = f"Imported {n} boot{'s' if n != 1 else ''}" if n else "Nothing imported"
        if result.cancelled:
            head += " (stopped)"
        self.headline.setText(head)
        lines = []
        if n:
            names = result.names
            span = names[0] if n == 1 else f"{names[0]} … {names[-1]}"
            lines.append(f"{span} · {runs} trajectory run{'s' if runs != 1 else ''}")
        if result.archived:
            lines.append(f"Moved {len(result.archived)} to logs/imported/ on the card.")
        self.subline.setText("  ·  ".join(lines) if lines else str(self.log_dir))
        problems = []
        if result.unreadable:
            problems.append(f"{len(result.unreadable)} unreadable on the card:")
            problems += ["   " + card_scan.unreadable_line(b) for b in result.unreadable]
            problems.append(card_scan.UNREADABLE_ADVICE)
        if result.archive_error:
            problems.append(result.archive_error)
        if result.error:
            problems.append(result.error)
        if problems:
            self._show_message("\n".join(problems), error=True)
        elif n:
            self._show_message("The new logs are in the Library.")
        self._mark_rows(result)
        self._after_import(result)
        self._update_buttons()

    def _mark_rows(self, result) -> None:
        done = {str(i.source) for i in result.imported}
        names = {}
        for i in result.imported:
            names.setdefault(str(i.source), []).append(i.dest.name)
        for i in range(self.table.topLevelItemCount()):
            item = self.table.topLevelItem(i)
            src = item.data(0, Qt.ItemDataRole.UserRole)
            if src in done:
                item.setIcon(0, shape_icon("check", theme.CYAN))  # imported
                item.setToolTip(0, "Imported as " + ", ".join(names[src]))
                item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsUserCheckable)
                item.setData(0, Qt.ItemDataRole.CheckStateRole, None)

    def _after_import(self, result) -> None:
        """Bring the index up to date (with the detail the worker already scanned), so
        the new runs are in the Library at once, then report."""
        ctx = self.ctx
        if result.imported:
            ctx.index.refresh()
            for name, detail in result.details.items():
                ctx.index.apply_detail(name, detail)
            ctx.index.save()
            ctx.refresh_index()
            self.newest = self._newest_run(result.names)
        n = len(result.imported)
        msg = f"Imported {n} boot{'s' if n != 1 else ''} from the card"
        if result.unreadable:
            msg += f", {len(result.unreadable)} unreadable (see the dialog)"
        if result.cancelled:
            msg += ", stopped early"
        if result.error:
            msg += f": {result.error}"
        ctx.status(msg, 10000)

    def _newest_run(self, names) -> RunKey | None:
        for name in reversed(names):
            entry = self.ctx.index.entries.get(name)
            if entry is None:
                continue
            runs = [r for r in entry.runs() if r.analyzable]
            if runs:
                return runs[-1].key
        return None

    def show_newest(self) -> None:
        if self.newest is None:
            return
        from .notes_store import store_for_context  # noqa: PLC0415

        self.ctx.select_run(self.newest)
        store_for_context(self.ctx).reveal_requested.emit(self.newest)
        self.accept()

    # ---- buttons
    def _update_buttons(self, *_):
        st = self.state
        n = len(self.checked_files()) if st == "ready" else 0
        self.import_button.setVisible(st in ("reading", "ready", "importing"))
        self.import_button.setEnabled(st == "ready" and n > 0)
        self.import_button.setText(f"Import {n} boot{'s' if n != 1 else ''}" if n else "Import")
        self.rescan_button.setEnabled(st in ("ready", "done"))
        self.cancel_button.setText({"reading": "Cancel", "ready": "Cancel",
                                    "importing": "Stop after this file",
                                    "done": "Close"}[st])
        self.cancel_button.setEnabled(not (st == "importing" and self._stop.is_set()))
        self.show_button.setVisible(st == "done" and self.newest is not None)
        if st == "done":
            (self.show_button if self.newest is not None else self.cancel_button).setDefault(True)

    def _cancel_clicked(self) -> None:
        if self.state == "importing":
            self._stop.set()
            self.headline.setText(self.headline.text() + " — stopping after this file")
            self._update_buttons()
            return
        self._stop.set()
        self.reject() if self.state != "done" else self.accept()

    def _show_message(self, text: str, error: bool = False) -> None:
        color = palette.ERROR if error else theme.FOREGROUND
        self.message.setStyleSheet(f"color: {color}; background: {theme.PANEL};"
                                   f" border: 1px solid {theme.BORDER}; border-radius: 4px;"
                                   " padding: 6px 8px;")
        self.message.setText(text)
        self.message.show()

    def done(self, r):
        # Never close mid-copy: stop after the current file, then close
        if self.state == "importing" and self.busy():
            self._stop.set()
            self._update_buttons()
            return
        self._stop.set()
        super().done(r)
