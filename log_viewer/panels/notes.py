"""Notes dock: a note and tags for the focused run, and the context of every selected run.

The run it edits is the one last clicked in the Library (checked or not, so junk runs
can be tagged without opening them) or the focused selected run. Edits autosave after
a short pause into the log folder's ``run_notes.json`` (``log_viewer/notes_store.py``
says where and why). With several runs checked, a compact list shows each one's tags
and note, so differences in context are visible, and a tag can be added to or removed
from all of them at once.
"""

from __future__ import annotations

import datetime as dt
import html
import logging

from PyQt6 import sip
from PyQt6.QtCore import QStringListModel, Qt, QTimer
from PyQt6.QtWidgets import (
    QApplication,
    QCompleter,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from .. import palette
from ..log_index import RunKey
from ..notes_store import COMMON_TAGS, EXCLUDE, LOG_LABEL, STAR, parse_tags, store_for_context
from ..notes_widgets import Chip, FlowLayout, chip_style
from ..planner_bridge import theme
from .base import ViewerPanel

logger = logging.getLogger(__name__)

SAVE_DELAY_MS = 450
STAR_COLOR = "#ffb84f"
QUICK_MAX = 9


def tag_color(tag: str) -> str:
    low = tag.casefold()
    if low == STAR:
        return STAR_COLOR
    if low == EXCLUDE:
        return palette.ERROR
    return theme.PURPLE


def run_title(ctx, key) -> tuple[str, str]:
    """("boot 169 · s0r1", "suite/cruise_8ft · Thu 24 Oct · 12.3 s · done")."""
    entry = ctx.index.entries.get(key.log)
    if entry is not None and entry.boot is not None and entry.day is not None:
        title = f"boot {entry.boot}{entry.suffix}"
    else:
        title = key.log.rsplit(".", 1)[0]
    if key.label != "s0r0":
        title += f" · {key.label}"
    bits = []
    info = ctx.index.run(key)
    if info is not None:
        bits.append(info.route_name)
    elif entry is not None and entry.route_head:
        bits.append(entry.route_head)
    if entry is not None and entry.day:
        bits.append(dt.date.fromisoformat(entry.day).strftime("%a %d %b"))
    if info is not None:
        bits.append(f"{info.duration:.1f} s")
        bits.append("done" if info.completed else "cut short")
    return title, " · ".join(bits)


def _section(text: str) -> QLabel:
    lab = QLabel(text.upper())
    lab.setStyleSheet(f"color: {theme.MUTED}; font-size: 8pt; letter-spacing: 1px;"
                      " margin-top: 6px;")
    return lab


class _NoteEdit(QPlainTextEdit):
    """Plain text box that calls back when it loses focus (flush the autosave)."""

    def __init__(self, on_leave, lines: int, parent=None):
        super().__init__(parent)
        self._on_leave = on_leave
        self.setTabChangesFocus(True)
        fm = self.fontMetrics()
        self.setMinimumHeight(fm.lineSpacing() * lines + 14)
        self.setMaximumHeight(fm.lineSpacing() * (lines + 3) + 14)

    def focusOutEvent(self, event):
        super().focusOutEvent(event)
        try:
            self._on_leave()
        except Exception:
            logger.exception("Note flush failed")


class NotesPanel(ViewerPanel):
    TITLE = "Notes"
    DOCK_ID = "notes"
    AREA = "right"

    def __init__(self, ctx, parent=None):
        super().__init__(ctx, parent)
        self.store = store_for_context(ctx)
        self.target: RunKey | None = None
        self._loading = False
        self._dirty_run: RunKey | None = None  # key the run editor's unsaved text belongs to
        self._dirty_log: str | None = None

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        outer.addWidget(scroll)
        body = QWidget()
        scroll.setWidget(body)
        lay = QVBoxLayout(body)
        lay.setContentsMargins(10, 8, 10, 8)
        lay.setSpacing(5)

        # header: run name + star / exclude
        head = QHBoxLayout()
        head.setSpacing(6)
        titles = QVBoxLayout()
        titles.setSpacing(0)
        self.title = QLabel()
        self.title.setTextFormat(Qt.TextFormat.RichText)
        self.title.setStyleSheet("font-weight: 600; font-size: 11pt;")
        self.subtitle = QLabel()
        self.subtitle.setStyleSheet(f"color: {theme.MUTED};")
        self.subtitle.setWordWrap(True)
        titles.addWidget(self.title)
        titles.addWidget(self.subtitle)
        head.addLayout(titles, 1)
        self.star_button = self._state_button("Star", STAR,
                                              "Mark as a reference run worth comparing against")
        self.exclude_button = self._state_button("Exclude", EXCLUDE,
                                                 "Junk run: the Library can hide it "
                                                 "(Hide excluded)")
        head.addWidget(self.star_button, 0, Qt.AlignmentFlag.AlignTop)
        head.addWidget(self.exclude_button, 0, Qt.AlignmentFlag.AlignTop)
        lay.addLayout(head)

        self.placeholder = QLabel("Click a run in the Library to write a note or tag it.\n"
                                  "Notes are saved beside the logs and shared by every "
                                  "copy of the viewer.")
        self.placeholder.setWordWrap(True)
        self.placeholder.setStyleSheet(f"color: {theme.MUTED};")
        lay.addWidget(self.placeholder)

        # editor (hidden without a target)
        self.editor = QWidget()
        ed = QVBoxLayout(self.editor)
        ed.setContentsMargins(0, 0, 0, 0)
        ed.setSpacing(5)
        ed.addWidget(_section("Tags"))
        self.tags_box = QWidget()
        self.tags_flow = FlowLayout(self.tags_box)
        ed.addWidget(self.tags_box)
        self.tag_entry = QLineEdit()
        self.tag_entry.setPlaceholderText("Add a tag and press Enter (commas for several)")
        self.tag_entry.setClearButtonEnabled(True)
        self._tag_model = QStringListModel(self)
        self._completer = QCompleter(self._tag_model, self)
        self._completer.setCaseSensitivity(Qt.CaseSensitivity.CaseInsensitive)
        self._completer.setFilterMode(Qt.MatchFlag.MatchContains)
        self.tag_entry.setCompleter(self._completer)
        self.tag_entry.returnPressed.connect(self._guard(self._add_typed_tags))
        ed.addWidget(self.tag_entry)
        self.quick_box = QWidget()
        self.quick_flow = FlowLayout(self.quick_box)
        ed.addWidget(self.quick_box)

        ed.addWidget(_section("Note on this run"))
        self.note_edit = _NoteEdit(self._guard(self._flush), 3)
        self.note_edit.setPlaceholderText("What the log does not say: field, battery, "
                                          "what went wrong, what changed…")
        self.note_edit.textChanged.connect(self._guard(self._run_text_changed))
        ed.addWidget(self.note_edit)
        self.log_heading = _section("Note on the whole boot")
        ed.addWidget(self.log_heading)
        self.log_edit = _NoteEdit(self._guard(self._flush), 1)
        self.log_edit.setPlaceholderText("Applies to every run of this boot")
        self.log_edit.textChanged.connect(self._guard(self._log_text_changed))
        ed.addWidget(self.log_edit)
        self.save_label = QLabel()
        self.save_label.setWordWrap(True)
        self.save_label.setStyleSheet(f"color: {theme.MUTED}; font-size: 8pt;")
        ed.addWidget(self.save_label)
        lay.addWidget(self.editor)

        # several selected runs
        self.multi = QWidget()
        ml = QVBoxLayout(self.multi)
        ml.setContentsMargins(0, 0, 0, 0)
        ml.setSpacing(4)
        line = QFrame()
        line.setFrameShape(QFrame.Shape.HLine)
        line.setStyleSheet(f"color: {theme.BORDER};")
        ml.addWidget(line)
        self.multi_heading = _section("Selected runs")
        ml.addWidget(self.multi_heading)
        self.multi_rows = QVBoxLayout()
        self.multi_rows.setSpacing(3)
        ml.addLayout(self.multi_rows)
        bulk = QHBoxLayout()
        bulk.setSpacing(4)
        self.bulk_entry = QLineEdit()
        self.bulk_entry.setPlaceholderText("Tag for all selected")
        self.bulk_entry.setCompleter(self._make_completer())
        self.bulk_entry.returnPressed.connect(self._guard(lambda *_: self._bulk(True)))
        self.bulk_add = QPushButton("Add")
        self.bulk_add.setToolTip("Add this tag to every selected run")
        self.bulk_add.clicked.connect(self._guard(lambda *_: self._bulk(True)))
        self.bulk_remove = QPushButton("Remove")
        self.bulk_remove.setToolTip("Remove this tag from every selected run")
        self.bulk_remove.clicked.connect(self._guard(lambda *_: self._bulk(False)))
        bulk.addWidget(self.bulk_entry, 1)
        bulk.addWidget(self.bulk_add)
        bulk.addWidget(self.bulk_remove)
        ml.addLayout(bulk)
        lay.addWidget(self.multi)
        lay.addStretch(1)

        self._save_timer = QTimer(self)
        self._save_timer.setSingleShot(True)
        self._save_timer.setInterval(SAVE_DELAY_MS)
        self._save_timer.timeout.connect(self._guard(self._flush))
        # another viewer (WSL or Windows) may write the same file
        self._poll = QTimer(self)
        self._poll.setInterval(4000)
        self._poll.timeout.connect(self._guard(self._poll_file))
        self._poll.start()

        self.store.changed.connect(self._guard(self._on_store_changed))
        self.store.focus_requested.connect(self._guard(self.set_target))
        self.store.save_error.connect(self._guard(self._show_save_state))
        ctx.selection.keys_changed.connect(self._guard(self._on_keys_changed))
        app = QApplication.instance()
        if app is not None:
            # A slot on the panel itself (not a lambda): Qt drops the connection when
            # the panel is deleted, so quitting after the window closed (and deleted
            # it) never calls _flush on a deleted panel
            app.aboutToQuit.connect(self.flush)
        self._refresh_completer()
        self._render_target()
        self._render_multi()

    # ---- helpers
    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                return fn(*args)
            except Exception:
                logger.exception("Notes handler failed")
        return call

    def _state_button(self, text, tag, tip) -> QToolButton:
        b = QToolButton()
        b.setText(text)
        b.setCheckable(True)
        b.setToolTip(tip)
        b.setStyleSheet(chip_style(tag_color(tag), False))
        b.toggled.connect(lambda on, b=b, tag=tag: b.setStyleSheet(chip_style(tag_color(tag), on)))
        b.clicked.connect(self._guard(lambda _c=False, tag=tag: self._toggle(tag)))
        return b

    def _make_completer(self) -> QCompleter:
        c = QCompleter(self._tag_model, self)
        c.setCaseSensitivity(Qt.CaseSensitivity.CaseInsensitive)
        c.setFilterMode(Qt.MatchFlag.MatchContains)
        return c

    def _refresh_completer(self) -> None:
        tags = self.store.all_tags()
        extra = [t for t in COMMON_TAGS if t.casefold() not in {x.casefold() for x in tags}]
        self._tag_model.setStringList(tags + extra)

    # ---- hooks
    def on_runs_changed(self, runs):
        self._render_multi()

    def on_focus_changed(self, key):
        if key is not None:
            self.set_target(key)

    def _on_keys_changed(self, keys):
        if self.target is None and keys:
            self.set_target(keys[-1])
        self._render_multi()

    def set_target(self, key) -> None:
        key = RunKey(*key) if key is not None else None
        if key == self.target:
            return
        self._flush()
        self.store.reload_if_changed()
        self.target = key
        self._render_target()
        self._render_multi()

    # ---- rendering
    def _render_target(self) -> None:
        key = self.target
        has = key is not None
        self.placeholder.setVisible(not has)
        self.editor.setVisible(has)
        self.star_button.setVisible(has)
        self.exclude_button.setVisible(has)
        if not has:
            self.title.setText("Notes")
            self.subtitle.setText("")
            return
        title, sub = run_title(self.ctx, key)
        # a selected run's title in its run colour (no dot glyph)
        if self.ctx.selection.is_selected(key):
            self.title.setText(f"<span style='color:{self.ctx.selection.hex(key)}'>"
                               f"{html.escape(title)}</span>")
        else:
            self.title.setText(html.escape(title))
        self.subtitle.setText(sub)
        self.subtitle.setToolTip(f"{key.log}, run {key.label}")
        self.log_heading.setText(f"NOTE ON THE WHOLE BOOT ({html.escape(title.split(' · ')[0])},"
                                 " EVERY RUN)")
        self._loading = True
        try:
            # setPlainText moves the caret to the start: only when the text differs
            text = self.store.get(key).text
            if self._dirty_run != key and self.note_edit.toPlainText().rstrip() != text.rstrip():
                self.note_edit.setPlainText(text)
            text = self.store.log_note(key.log).text
            if self._dirty_log != key.log and self.log_edit.toPlainText().rstrip() != text.rstrip():
                self.log_edit.setPlainText(text)
        finally:
            self._loading = False
        self._render_tags()
        self._show_save_state(self.store.last_error)

    def _render_tags(self) -> None:
        key = self.target
        if key is None:
            return
        own = self.store.get(key).tags
        own_low = {t.casefold() for t in own}
        self.star_button.blockSignals(True)
        self.exclude_button.blockSignals(True)
        self.star_button.setChecked(STAR in own_low)
        self.exclude_button.setChecked(EXCLUDE in own_low)
        self.star_button.blockSignals(False)
        self.exclude_button.blockSignals(False)
        for b, tag in ((self.star_button, STAR), (self.exclude_button, EXCLUDE)):
            b.setStyleSheet(chip_style(tag_color(tag), b.isChecked()))

        self.tags_flow.clear()
        shown = [t for t in own if t.casefold() not in (STAR, EXCLUDE)]
        for t in shown:
            chip = Chip(t, tag_color(t), removable=True)
            chip.remove_tag.connect(self._guard(self._remove_tag))
            self.tags_flow.addWidget(chip)
        inherited = [t for t in self.store.log_note(key.log).tags if t.casefold() not in own_low]
        for t in inherited:
            chip = Chip(f"{t} (boot)", theme.MUTED)
            chip.setEnabled(False)
            chip.setToolTip("Tagged on the whole boot")
            self.tags_flow.addWidget(chip)
        if not shown and not inherited:
            none = QLabel("No tags yet")
            none.setStyleSheet(f"color: {theme.MUTED};")
            self.tags_flow.addWidget(none)

        self.quick_flow.clear()
        counts = self.store.tag_counts()
        quick = list(COMMON_TAGS)
        for t, _n in counts.most_common():
            if len(quick) >= QUICK_MAX:
                break
            if t.casefold() not in {q.casefold() for q in quick} and t.casefold() not in (
                    STAR, EXCLUDE):
                quick.append(t)
        for t in quick:
            chip = Chip(t, theme.CYAN, checkable=True)
            chip.set_on(t.casefold() in own_low)
            chip.toggled_tag.connect(self._guard(self._quick_toggled))
            self.quick_flow.addWidget(chip)
        self.tags_box.updateGeometry()
        self.quick_box.updateGeometry()

    def _render_multi(self) -> None:
        keys = self.ctx.selection.keys()
        while self.multi_rows.count():
            item = self.multi_rows.takeAt(0)
            if item.widget() is not None:
                item.widget().deleteLater()
        self.multi.setVisible(len(keys) >= 2)
        if len(keys) < 2:
            return
        self.multi_heading.setText(f"SELECTED RUNS ({len(keys)})")
        self.bulk_add.setText(f"Add to {len(keys)}")
        for i, key in enumerate(keys):
            title, _sub = run_title(self.ctx, key)
            tags = self.store.tags(key)
            tag_html = f" <span style='color:{theme.MUTED}'>·</span> ".join(
                f"<span style='color:{tag_color(t) if t.casefold() in (STAR, EXCLUDE) else theme.CYAN}'>"
                f"{html.escape(t)}</span>" for t in tags)
            note = self.store.get(key).text.strip() or self.store.log_note(key.log).text.strip()
            first = note.splitlines()[0] if note else ""
            if len(first) > 70:
                first = first[:68] + "…"
            weight = "font-weight:600;" if key == self.target else ""
            parts = [f"<a href='{i}' style='color:{self.ctx.selection.hex(key)};"
                     "text-decoration:none;"
                     f"{weight}'>{html.escape(title)}</a>"]
            if tag_html:
                parts.append(f"&nbsp; {tag_html}")
            if first:
                parts.append(f"<br><span style='color:{theme.MUTED}'>&nbsp;&nbsp;&nbsp;"
                             f"{html.escape(first)}</span>")
            elif not tag_html:
                parts.append(f"&nbsp; <span style='color:{theme.MUTED}'>no notes</span>")
            row = QLabel("".join(parts))
            row.setTextFormat(Qt.TextFormat.RichText)
            row.setWordWrap(True)
            row.setToolTip(note or "No note")
            row.linkActivated.connect(self._guard(lambda _h, key=key: self.set_target(key)))
            self.multi_rows.addWidget(row)

    def _show_save_state(self, error: str) -> None:
        if error:
            self.save_label.setStyleSheet(f"color: {palette.ERROR}; font-size: 8pt;")
            self.save_label.setText(error)
        else:
            self.save_label.setStyleSheet(f"color: {theme.MUTED}; font-size: 8pt;")
            self.save_label.setText(f"Saved automatically to {self.store.path.name} "
                                    "beside the logs")
            self.save_label.setToolTip(str(self.store.path))

    # ---- edits
    def _run_text_changed(self) -> None:
        if self._loading or self.target is None:
            return
        self._dirty_run = self.target
        self.save_label.setText("Editing…")
        self._save_timer.start()

    def _log_text_changed(self) -> None:
        if self._loading or self.target is None:
            return
        self._dirty_log = self.target.log
        self.save_label.setText("Editing…")
        self._save_timer.start()

    def _flush(self) -> None:
        """Write any unsaved note text now (timer, focus out, switch, quit)."""
        if sip.isdeleted(self) or sip.isdeleted(self._save_timer):
            return  # the window is gone (its focus-out / quit came after deletion)
        self._save_timer.stop()
        run, log = self._dirty_run, self._dirty_log
        # read both boxes before writing: a write re-renders the editors
        run_text, log_text = self.note_edit.toPlainText(), self.log_edit.toPlainText()
        self._dirty_run = self._dirty_log = None
        if run is not None:
            self.store.set_note(run, run_text)
        if log is not None:
            self.store.set_note((log, LOG_LABEL), log_text)
        if run is not None or log is not None:
            self._show_save_state(self.store.last_error)

    def flush(self) -> None:
        try:
            self._flush()
        except Exception:
            logger.exception("Note flush failed")

    def _add_typed_tags(self) -> None:
        if self.target is None:
            return
        tags = parse_tags(self.tag_entry.text())
        self.tag_entry.clear()
        for t in tags:
            self.store.add_tag([self.target], t)

    def _remove_tag(self, tag: str) -> None:
        if self.target is not None:
            self.store.remove_tag([self.target], tag)

    def _quick_toggled(self, tag: str, on: bool) -> None:
        if self.target is None:
            return
        if on:
            self.store.add_tag([self.target], tag)
        else:
            self.store.remove_tag([self.target], tag)

    def _toggle(self, tag: str) -> None:
        if self.target is not None:
            self.store.toggle_tag(self.target, tag)

    def _bulk(self, add: bool) -> None:
        keys = self.ctx.selection.keys()
        tags = parse_tags(self.bulk_entry.text())
        if not keys or not tags:
            return
        for t in tags:
            (self.store.add_tag if add else self.store.remove_tag)(keys, t)
        self.bulk_entry.clear()
        verb = "Tagged" if add else "Untagged"
        self.ctx.status(f"{verb} {len(keys)} runs: {', '.join(tags)}", 4000)

    # ---- store
    def _on_store_changed(self, keys) -> None:
        self._refresh_completer()
        if self.target is not None:
            touched = keys is None or any(
                k[0] == self.target.log and k[1] in (self.target.label, LOG_LABEL) for k in keys)
            if touched:
                self._render_target()
        self._render_multi()

    def _poll_file(self) -> None:
        if self.isVisible():
            self.store.reload_if_changed()

    def hideEvent(self, event):
        self._flush()
        super().hideEvent(event)
