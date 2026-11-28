"""Library dock: every log as route -> day -> boot -> run, with checkboxes and filters.

Checking a run adds it to the selection (``Selection``); several runs of one route
overlay on the field and in the lanes. Clicking a run focuses it; double-clicking
shows it alone. A boot with several runs gets a checkbox of its own that checks
them all.

The tree is a QStandardItemModel behind a filtering proxy, rebuilt from the
``LogIndex`` when it changes (checked state and expanded rows survive a rebuild).

Notes and tags (``notes_store``) show on run rows: a star, a note marker and tag
chips, drawn by ``RunRowDelegate`` (only visible rows are painted, so 1,400 rows cost
nothing extra), and excluded runs are struck through. The Tag filter and "Hide
excluded" narrow the tree; the search matches tags and note text. A note edit
updates just the rows it touches (``_on_notes_changed``), never a rebuild.
"""

from __future__ import annotations

import datetime as dt
import logging
from collections import defaultdict

from PyQt6.QtCore import QDate, QPointF, QRectF, QSortFilterProxyModel, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QFontMetrics,
    QIcon,
    QPainter,
    QPen,
    QPixmap,
    QStandardItem,
    QStandardItemModel,
)
from PyQt6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QDateEdit,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QStyle,
    QStyledItemDelegate,
    QStyleOptionViewItem,
    QToolButton,
    QTreeView,
    QVBoxLayout,
    QWidget,
)

from .. import index_scan, palette, view_state
from ..log_index import NO_ROUTE, LogEntry, RunInfo, RunKey
from ..notes_store import EXCLUDE, STAR, store_for_context, tag_sort_key
from ..planner_bridge import theme
from .style import apply_table_style, paint_note, paint_star, shape_icon

logger = logging.getLogger(__name__)

ROLE_KIND = Qt.ItemDataRole.UserRole + 1  # "route" | "day" | "log" | "run" | "empty"
ROLE_KEY = Qt.ItemDataRole.UserRole + 2  # RunKey on run rows; log name on log rows
ROLE_ID = Qt.ItemDataRole.UserRole + 3  # stable path id, for expansion state
ROLE_FILTER = Qt.ItemDataRole.UserRole + 4  # dict for the proxy
ROLE_BADGES = Qt.ItemDataRole.UserRole + 5  # (starred, noted, excluded, tags) on run rows

#: Tag-filter choices that are not a tag (combo item data)
TAG_ANY, TAG_STAR, TAG_NOTED, TAG_UNTAGGED = "", "\x00star", "\x00noted", "\x00untagged"
STAR_COLOR = "#ffb84f"

COLUMNS = ("Run", "", "Dur", "Max xt", "W/E")
COL_STATUS, COL_DUR, COL_XT, COL_WE = 1, 2, 3, 4

#: How a run ended (index_scan.end_state): badge text and colour, quiet on purpose
END_BADGES = {
    index_scan.END_COMPLETED: ("done", "#5cf0a0"),
    index_scan.END_TIMEOUT: ("time", "#9a96b8"),
    index_scan.END_CUT: ("cut", "#ffb84f"),
    index_scan.END_STOPPED: ("stop", "#9a96b8"),
    index_scan.END_FIELD: ("field", "#7fc8ff"),
    index_scan.END_LOST: ("lost", palette.ERROR),
}
ROLE_END = Qt.ItemDataRole.UserRole + 6  # end state on a run row's status cell


def _dot_icon(color: str, size: int = 12) -> QIcon:
    pm = QPixmap(size, size)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setBrush(QColor(color))
    p.setPen(Qt.PenStyle.NoPen)
    p.drawEllipse(1, 1, size - 2, size - 2)
    p.end()
    return QIcon(pm)


def _day_label(day: str | None) -> str:
    if not day:
        return "undated"
    d = dt.date.fromisoformat(day)
    return d.strftime("%a %d %b %Y")


def _boot_label(entry: LogEntry) -> str:
    if entry.boot is not None and entry.day is not None:
        return f"boot {entry.boot}{entry.suffix}"
    return entry.name.rsplit(".", 1)[0]


class LibraryFilter(QSortFilterProxyModel):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.text = ""
        self.completed_only = False
        self.problems_only = False
        self.hide_empty = True
        self.date_from: str | None = None
        self.date_to: str | None = None
        self.tag = TAG_ANY  # casefolded tag, or one of the TAG_* choices
        self.hide_excluded = False
        self.setRecursiveFilteringEnabled(True)

    def filterAcceptsRow(self, row, parent):
        index = self.sourceModel().index(row, 0, parent)
        kind = index.data(ROLE_KIND)
        if kind in ("route", "day", "log"):
            return False  # shown when a run under it is
        info = index.data(ROLE_FILTER) or {}
        if kind == "empty":
            if self.hide_empty or self.completed_only or self.problems_only or self.tag:
                return False
        elif kind == "pending":
            if self.completed_only or self.problems_only or self.tag:
                return False
        elif self.completed_only and not info.get("completed"):
            return False
        if self.problems_only and not info.get("problems"):
            return False
        if self.hide_excluded and info.get("excluded"):
            return False
        if self.tag:
            tags = info.get("tags", ())
            if self.tag == TAG_STAR:
                if STAR not in tags:
                    return False
            elif self.tag == TAG_NOTED:
                if not info.get("noted"):
                    return False
            elif self.tag == TAG_UNTAGGED:
                if tags or info.get("noted"):
                    return False
            elif self.tag not in tags:
                return False
        day = info.get("day")
        if self.date_from and (day is None or day < self.date_from):
            return False
        if self.date_to and (day is None or day > self.date_to):
            return False
        if self.text:
            hay = info.get("text", "")
            return all(word in hay for word in self.text.split())
        return True

    def refilter(self):
        self.invalidateRowsFilter()


class RunRowDelegate(QStyledItemDelegate):
    """Draws the Run column, then a star, a note marker and tag chips after the text
    of run rows that have notes. Excluded runs are struck through and muted."""

    def paint(self, painter, option, index):
        badges = index.data(ROLE_BADGES) if index.column() == 0 else None
        if not badges:
            super().paint(painter, option, index)
            return
        starred, noted, excluded, tags = badges
        opt = QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        if excluded:
            opt.font.setStrikeOut(True)
            if index.data(Qt.ItemDataRole.ForegroundRole) is None:
                opt.palette.setColor(opt.palette.ColorRole.Text, QColor(theme.MUTED))
        widget = opt.widget
        style = widget.style() if widget is not None else None
        if style is None:
            super().paint(painter, option, index)
            return
        text_rect = style.subElementRect(QStyle.SubElement.SE_ItemViewItemText, opt, widget)
        fm = QFontMetrics(opt.font)
        small = QFont(opt.font)
        small.setStrikeOut(False)
        small.setPointSizeF(max(6.0, opt.font.pointSizeF() * 0.82))
        sfm = QFontMetrics(small)
        mark_w = fm.height() * 0.8  # a painted star / note mark, one per kind
        marks = int(bool(starred)) + int(bool(noted))
        chips = [t for t in tags if t not in (STAR, EXCLUDE)]
        if excluded:
            chips.insert(0, "excluded")
        pad, gap = 4, 3
        marks_w = marks * (mark_w + 3) + 2 if marks else 0
        chip_ws = [sfm.horizontalAdvance(c) + 2 * pad for c in chips]
        want = marks_w + sum(w + gap for w in chip_ws)
        text_w = fm.horizontalAdvance(opt.text) + 4
        avail = text_rect.width()
        # the run's name keeps at least ~55% of the cell; chips take what is left
        text_space = max(min(text_w, avail), min(text_w, avail - want), int(avail * 0.55))
        text_space = min(text_space, avail)
        opt.text = fm.elidedText(opt.text, Qt.TextElideMode.ElideRight, text_space)
        style.drawControl(QStyle.ControlElement.CE_ItemViewItem, opt, painter, widget)

        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        x = text_rect.left() + min(text_space, text_w) + 4
        right = text_rect.right()
        cy = text_rect.center().y()
        if marks:
            # painted, not ★ / ✎ text: the same shapes in every font and on Windows
            if starred:
                if x + mark_w <= right:
                    paint_star(painter, QPointF(x + mark_w / 2, cy), mark_w * 0.52,
                               STAR_COLOR)
                x += mark_w + 3
            if noted:
                if x + mark_w <= right:
                    paint_note(painter, QRectF(x + mark_w * 0.15, cy - mark_w * 0.45,
                                               mark_w * 0.7, mark_w * 0.9), theme.MUTED)
                x += mark_w + 3
            x += 2
        painter.setFont(small)
        h = sfm.height() + 1
        for i, (chip, w) in enumerate(zip(chips, chip_ws)):
            more = len(chips) - i
            if x + w > right:
                # the first chip that does not fit is shortened if a few letters fit
                rest = f"+{more - 1}" if more > 1 else ""
                room = right - x - (sfm.horizontalAdvance(rest) + gap if rest else 0)
                min_w = sfm.horizontalAdvance("ab…") + 2 * pad
                if room >= min_w:
                    chip = sfm.elidedText(chip, Qt.TextElideMode.ElideRight, int(room - 2 * pad))
                    w = sfm.horizontalAdvance(chip) + 2 * pad
                    more = 0 if not rest else more - 1
                    self._chip(painter, chip, x, cy, w, h, chips[i] == "excluded")
                    x += w + gap
                if rest and more and x + sfm.horizontalAdvance(f"+{more}") <= right:
                    painter.setPen(QColor(theme.MUTED))
                    painter.drawText(QRectF(x, text_rect.top(), right - x, text_rect.height()),
                                     Qt.AlignmentFlag.AlignVCenter, f"+{more}")
                break
            self._chip(painter, chip, x, cy, w, h, chip == "excluded")
            x += w + gap
        painter.restore()

    @staticmethod
    def _chip(painter, text, x, cy, w, h, error):
        color = QColor(palette.ERROR if error else theme.CYAN)
        rect = QRectF(x, cy - h / 2, w, h)
        fill = QColor(color)
        fill.setAlpha(40)
        painter.setBrush(fill)
        painter.setPen(QPen(QColor(color.red(), color.green(), color.blue(), 120), 1))
        painter.drawRoundedRect(rect, h / 2, h / 2)
        painter.setPen(color.lighter(115))
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)


class StatusDelegate(QStyledItemDelegate):
    """The run-end badge: the word on a faint pill of its colour."""

    def paint(self, painter, option, index):
        end = index.data(ROLE_END)
        if end not in END_BADGES:
            super().paint(painter, option, index)
            return
        opt = QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        text, color = END_BADGES[end]
        opt.text = ""
        widget = opt.widget
        style = widget.style() if widget is not None else None
        if style is not None:
            style.drawControl(QStyle.ControlElement.CE_ItemViewItem, opt, painter, widget)
        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        small = QFont(opt.font)
        small.setPointSizeF(max(6.0, opt.font.pointSizeF() * 0.82))
        fm = QFontMetrics(small)
        w = fm.horizontalAdvance(text) + 8
        h = fm.height()
        r = option.rect
        rect = QRectF(r.center().x() - w / 2, r.center().y() - h / 2, w, h)
        c = QColor(color)
        fill = QColor(c)
        fill.setAlpha(28)
        painter.setBrush(fill)
        edge = QColor(c)
        edge.setAlpha(70)
        painter.setPen(QPen(edge, 1))
        painter.drawRoundedRect(rect, h / 2, h / 2)
        painter.setFont(small)
        painter.setPen(c)
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)
        painter.restore()

    def sizeHint(self, option, index):
        size = super().sizeHint(option, index)
        if index.data(ROLE_END) in END_BADGES:
            small = QFont(option.font)
            small.setPointSizeF(max(6.0, option.font.pointSizeF() * 0.82))
            size.setWidth(QFontMetrics(small).horizontalAdvance("done") + 12)
        return size


class LibraryWidget(QWidget):
    #: user clicked a run row (focus it)
    run_clicked = pyqtSignal(object)

    def __init__(self, ctx, parent=None):
        super().__init__(parent)
        self.ctx = ctx
        self.model = QStandardItemModel(0, len(COLUMNS), self)
        self.model.setHorizontalHeaderLabels(COLUMNS)
        self.proxy = LibraryFilter(self)
        self.proxy.setSourceModel(self.model)
        self._run_items: dict[RunKey, QStandardItem] = {}
        self._log_items: dict[str, QStandardItem] = {}
        self._syncing = False
        self.notes = store_for_context(ctx)
        self._wanted_tag: str | None = None  # restored before the combo knew the tag

        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(5)
        self.search = QLineEdit()
        self.search.setPlaceholderText("Search routes, logs, runs, tags, notes")
        self.search.setClearButtonEnabled(True)
        layout.addWidget(self.search)

        row = QHBoxLayout()
        row.setSpacing(10)
        self.completed_box = QCheckBox("Completed")
        self.completed_box.setToolTip("Only runs that reached the end of their trajectory")
        self.problems_box = QCheckBox("Warnings")
        self.problems_box.setToolTip("Only runs that logged warnings or errors")
        self.empty_box = QCheckBox("Empty boots")
        self.empty_box.setToolTip("Also list boots with no trajectory run")
        for w in (self.completed_box, self.problems_box, self.empty_box):
            row.addWidget(w)
        row.addStretch(1)
        layout.addLayout(row)

        drow = QHBoxLayout()
        drow.setSpacing(6)
        self.date_box = QCheckBox("Dates")
        self.date_from = QDateEdit()
        self.date_to = QDateEdit()
        for w in (self.date_from, self.date_to):
            w.setCalendarPopup(True)
            w.setDisplayFormat("MM/dd/yy")
            w.setEnabled(False)
        today = QDate.currentDate()
        self.date_from.setDate(today.addDays(-30))
        self.date_to.setDate(today)
        drow.addWidget(self.date_box)
        drow.addWidget(self.date_from, 1)
        drow.addWidget(QLabel("to"))
        drow.addWidget(self.date_to, 1)
        layout.addLayout(drow)

        trow = QHBoxLayout()
        trow.setSpacing(6)
        tag_label = QLabel("Tag")
        trow.addWidget(tag_label)
        self.tag_combo = QComboBox()
        self.tag_combo.setToolTip("Only runs with this tag (from the Notes dock)")
        self.tag_combo.setMinimumContentsLength(8)
        self.tag_combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        trow.addWidget(self.tag_combo, 1)
        self.excluded_box = QCheckBox("Hide excluded")
        self.excluded_box.setToolTip("Hide runs tagged 'exclude' in the Notes dock")
        trow.addWidget(self.excluded_box)
        layout.addLayout(trow)
        self._fill_tag_combo()

        self.tree = QTreeView()
        self.tree.setModel(self.proxy)
        self.tree.setUniformRowHeights(True)
        self.tree.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.tree.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.tree.setIndentation(10)
        apply_table_style(self.tree)  # the viewer's one table look (widgets/style.py)
        self.tree.setItemDelegateForColumn(0, RunRowDelegate(self.tree))
        self.tree.setItemDelegateForColumn(COL_STATUS, StatusDelegate(self.tree))
        header = self.tree.header()
        header.setStretchLastSection(False)
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        for col in (COL_STATUS, COL_DUR, COL_XT, COL_WE):
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        layout.addWidget(self.tree, 1)

        bottom = QHBoxLayout()
        self.summary = QLabel()
        self.summary.setStyleSheet(f"color: {theme.MUTED};")
        bottom.addWidget(self.summary, 1)
        self.clear_button = QToolButton()
        self.clear_button.setText("Clear")
        self.clear_button.setToolTip("Uncheck every run")
        bottom.addWidget(self.clear_button)
        layout.addLayout(bottom)

        self._search_timer = QTimer(self)
        self._search_timer.setSingleShot(True)
        self._search_timer.setInterval(150)
        self._search_timer.timeout.connect(self._apply_filters)
        self.search.textChanged.connect(lambda _t: self._search_timer.start())
        for box in (self.completed_box, self.problems_box, self.empty_box):
            box.toggled.connect(self._apply_filters)
        self.excluded_box.toggled.connect(self._apply_filters)
        self.tag_combo.currentIndexChanged.connect(self._guard(self._apply_filters))
        self.notes.changed.connect(self._guard(self._on_notes_changed))
        self.notes.reveal_requested.connect(self._guard(self._on_reveal_requested))
        self.date_box.toggled.connect(self._date_toggled)
        self.date_from.dateChanged.connect(self._apply_filters)
        self.date_to.dateChanged.connect(self._apply_filters)
        self.clear_button.clicked.connect(self._guard(lambda *_: ctx.selection.clear()))
        self._item_changed_slot = self._guard(self._on_item_changed)
        self.model.itemChanged.connect(self._item_changed_slot)
        self.tree.clicked.connect(self._guard(self._on_clicked))
        self.tree.doubleClicked.connect(self._guard(self._on_double_clicked))
        ctx.selection.keys_changed.connect(self._guard(self._sync_checks))

    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                fn(*args)
            except Exception:
                logger.exception("Library handler failed")
        return call

    # ---- filters
    def _date_toggled(self, on):
        self.date_from.setEnabled(on)
        self.date_to.setEnabled(on)
        self._apply_filters()

    def _apply_filters(self, *_):
        p = self.proxy
        p.text = self.search.text().strip().lower()
        p.completed_only = self.completed_box.isChecked()
        p.problems_only = self.problems_box.isChecked()
        p.hide_empty = not self.empty_box.isChecked()
        p.hide_excluded = self.excluded_box.isChecked()
        data = self.tag_combo.currentData()
        p.tag = data if isinstance(data, str) else TAG_ANY
        if self.date_box.isChecked():
            p.date_from = self.date_from.date().toString("yyyy-MM-dd")
            p.date_to = self.date_to.date().toString("yyyy-MM-dd")
        else:
            p.date_from = p.date_to = None
        p.refilter()
        self._span_group_rows()
        if p.text or p.tag:
            self.tree.expandAll()
        self._update_summary()

    def filter_state(self) -> dict:
        return {"text": self.search.text(), "completed": self.completed_box.isChecked(),
                "problems": self.problems_box.isChecked(), "empty": self.empty_box.isChecked(),
                "dates": self.date_box.isChecked(),
                "from": self.date_from.date().toString("yyyy-MM-dd"),
                "to": self.date_to.date().toString("yyyy-MM-dd"),
                "hide_excluded": self.excluded_box.isChecked(),
                "tag": self.tag_combo.currentData() or ""}

    def set_filter_state(self, state: dict) -> None:
        self.completed_box.setChecked(bool(state.get("completed")))
        self.problems_box.setChecked(bool(state.get("problems")))
        self.empty_box.setChecked(bool(state.get("empty")))
        for edit, key in ((self.date_from, "from"), (self.date_to, "to")):
            d = QDate.fromString(str(state.get(key, "")), "yyyy-MM-dd")
            if d.isValid():
                edit.setDate(d)
        self.date_box.setChecked(bool(state.get("dates")))
        self.search.setText(str(state.get("text", "")))
        # The window restores the keys it knows; the notes filters it saved
        # (library/hide_excluded, library/tag) are read back here
        saved = None
        if "hide_excluded" not in state or "tag" not in state:
            try:
                saved = view_state.store()
            except Exception:
                saved = None
        hide = state.get("hide_excluded")
        if hide is None and saved is not None:
            hide = view_state.as_bool(saved.value("library/hide_excluded"), False)
        self.excluded_box.setChecked(bool(hide))
        tag = state.get("tag")
        if tag is None and saved is not None:
            tag = saved.value("library/tag", "")
        self.set_tag_filter(str(tag or ""))
        self._apply_filters()

    # ---- notes and tags
    def set_tag_filter(self, tag: str) -> None:
        """Filter by a tag (any case) or a TAG_* choice; "" shows every run."""
        low = tag if tag.startswith("\x00") else tag.casefold()
        i = self.tag_combo.findData(low)
        if i < 0 and low:
            self._wanted_tag = low  # not used yet (notes may load later)
            return
        self._wanted_tag = None
        self.tag_combo.setCurrentIndex(max(i, 0))

    def _fill_tag_combo(self) -> None:
        current = self._wanted_tag or self.tag_combo.currentData() or TAG_ANY
        counts = self.notes.tag_counts()
        self.tag_combo.blockSignals(True)
        try:
            self.tag_combo.clear()
            self.tag_combo.addItem("Any", TAG_ANY)
            self.tag_combo.addItem(shape_icon("star", STAR_COLOR), "Starred", TAG_STAR)
            self.tag_combo.addItem("Has a note", TAG_NOTED)
            self.tag_combo.addItem("No notes or tags", TAG_UNTAGGED)
            tags = [t for t in sorted(counts, key=tag_sort_key) if t.casefold() != STAR]
            if tags:
                self.tag_combo.insertSeparator(self.tag_combo.count())
            for t in tags:
                self.tag_combo.addItem(f"{t}  ({counts[t]})", t.casefold())
            i = self.tag_combo.findData(current)
            if i >= 0:
                self._wanted_tag = None
            self.tag_combo.setCurrentIndex(max(i, 0))
        finally:
            self.tag_combo.blockSignals(False)

    def _notes_info(self, key) -> tuple[dict, tuple | None]:
        """Filter fields and row badges for one run's notes."""
        notes = self.notes
        tags = notes.tags(key)
        if not tags and not notes.has_text(key):
            return {"tags": (), "excluded": False, "noted": False, "notes_text": ""}, None
        low = tuple(t.casefold() for t in tags)
        excluded = EXCLUDE in low
        starred = STAR in low
        noted = notes.has_text(key)
        info = {"tags": low, "excluded": excluded, "noted": noted,
                "notes_text": notes.search_text(key)}
        return info, (starred, noted, excluded, tuple(tags))

    def _apply_notes(self, item: QStandardItem, key) -> None:
        info = dict(item.data(ROLE_FILTER) or {})
        extra, badges = self._notes_info(key)
        info.update(extra)
        base = info.get("base_text", info.get("text", ""))
        info["base_text"] = base
        info["text"] = f"{base} {extra['notes_text']}" if extra["notes_text"] else base
        item.setData(info, ROLE_FILTER)
        item.setData(badges, ROLE_BADGES)
        if badges:
            tip = item.toolTip().split("\n\nTags:")[0].split("\n\nNote:")[0]
            tags = [t for t in badges[3]]
            if tags:
                tip += "\n\nTags: " + ", ".join(tags)
            note = self.notes.get(key).text.strip()
            whole = self.notes.log_note(key[0]).text.strip()
            if note or whole:
                tip += "\n\nNote: " + "\n".join(x for x in (note, whole) if x)
            item.setToolTip(tip)

    def _on_notes_changed(self, keys) -> None:
        """Update just the rows whose notes changed (``None``: every row)."""
        if keys is None:
            targets = list(self._run_items.items())
        else:
            logs_whole = {log for log, label in keys if label == "*"}
            runs = {RunKey(log, label) for log, label in keys if label != "*"}
            targets = [(k, it) for k, it in self._run_items.items()
                       if k in runs or k.log in logs_whole]
        for key, item in targets:
            self._apply_notes(item, key)
        self._fill_tag_combo()
        if self.proxy.tag or self.proxy.hide_excluded or self.proxy.text:
            self.proxy.refilter()
            self._span_group_rows()
        self._update_summary()

    def _on_reveal_requested(self, key) -> None:
        key = RunKey(*key)
        self.reveal(key)
        item = self._run_items.get(key)
        if item is not None:
            idx = self.proxy.mapFromSource(item.index())
            if idx.isValid():
                self.tree.setCurrentIndex(idx)

    # ---- building
    def rebuild(self) -> None:
        """Rebuild the tree from the index, keeping checks and expansion."""
        expanded = self._expanded_ids()
        self._syncing = True
        try:
            # Fill a model nothing is watching, then swap it in: appending rows to the
            # model the view shows costs a view update per row (~4x slower)
            old = self.model
            self.model = QStandardItemModel(0, len(COLUMNS), self)
            self.model.setHorizontalHeaderLabels(COLUMNS)
            self._run_items.clear()
            self._log_items.clear()
            self._populate()
            self.proxy.setSourceModel(self.model)
            self.model.itemChanged.connect(self._item_changed_slot)
            old.deleteLater()
        finally:
            self._syncing = False
        self._fill_tag_combo()
        self._span_group_rows()
        self._sync_checks(self.ctx.selection.keys())
        self._restore_expanded(expanded)
        self._update_summary()

    def _populate(self) -> None:
        index = self.ctx.index
        # route -> day -> [(entry, [runs])]
        tree: dict[str, dict[str | None, list[tuple[LogEntry, list[RunInfo]]]]] = defaultdict(
            lambda: defaultdict(list))
        for entry in index.entries.values():
            if entry.detail is None:
                tree[entry.route_head or NO_ROUTE][entry.day].append((entry, []))
                continue
            runs = [r for r in entry.runs() if r.analyzable]
            if not runs:
                tree[entry.route_head or NO_ROUTE][entry.day].append((entry, []))
                continue
            by_route = defaultdict(list)
            for r in runs:
                by_route[r.route_name].append(r)
            for route, rs in by_route.items():
                tree[route][entry.day].append((entry, rs))

        def latest(route):
            days = [d for d in tree[route] if d]
            return max(days) if days else ""

        routes = sorted(tree, key=lambda r: (r == NO_ROUTE, _neg_date(latest(r)), r))
        root = self.model.invisibleRootItem()
        muted = QBrush(QColor(theme.MUTED))
        for route in routes:
            days = tree[route]
            n_runs = sum(len(rs) for logs in days.values() for _, rs in logs)
            r_item = self._row(root, f"{route}   {n_runs}" if n_runs else route, kind="route",
                               rid=f"R|{route}")
            r_item.setToolTip(f"{route}: {n_runs} runs")
            if route == NO_ROUTE:
                r_item.setForeground(muted)
            font = r_item.font()
            font.setBold(True)
            r_item.setFont(font)
            for day in sorted(days, key=lambda d: (d is None, _neg_date(d or ""))):
                logs = days[day]
                d_runs = sum(len(rs) for _, rs in logs)
                d_item = self._row(r_item, f"{_day_label(day)}   {d_runs}" if d_runs else _day_label(day),
                                   kind="day", rid=f"D|{route}|{day}")
                logs.sort(key=lambda er: (-(er[0].boot if er[0].boot is not None else -1),
                                          er[0].name))
                for entry, runs in logs:
                    self._add_log(d_item, route, entry, runs)

    def _row(self, parent, text, kind, rid, extra=("", "", "", ""), flags_checkable=False):
        item = QStandardItem(text)
        item.setData(kind, ROLE_KIND)
        item.setData(rid, ROLE_ID)
        item.setEditable(False)
        cells = [item]
        for value in extra:
            c = QStandardItem(value)
            c.setEditable(False)
            c.setData(kind, ROLE_KIND)
            cells.append(c)
        cells[COL_DUR].setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        cells[COL_XT].setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        parent.appendRow(cells)
        return item

    def _add_log(self, day_item, route, entry: LogEntry, runs: list[RunInfo]) -> None:
        boot = _boot_label(entry)
        base_text = f"{route} {entry.name} {boot}".lower()
        tip = entry.name + (f"\nimported {entry.imported}" if entry.imported else "")
        if entry.detail and entry.detail.get("streams"):
            tip += "\nstreams: " + ", ".join(entry.detail["streams"])
        if not runs:
            pending = entry.detail is None
            item = self._row(day_item, f"{boot}  ({'scanning' if pending else 'no runs'})",
                             kind="pending" if pending else "empty",
                             rid=f"L|{route}|{entry.name}")
            item.setForeground(QBrush(QColor(theme.MUTED)))
            item.setData({"text": base_text, "day": entry.day}, ROLE_FILTER)
            item.setData(entry.name, ROLE_KEY)
            item.setToolTip(tip)
            return
        if len(runs) == 1:
            label = runs[0].key.label
            self._add_run(day_item, route, entry, runs[0],
                          boot if label == "s0r0" else f"{boot} · {label}",
                          base_text, tip)
            return
        log_item = self._row(day_item, f"{boot}  ({len(runs)} runs)", kind="log",
                             rid=f"L|{route}|{entry.name}")
        log_item.setCheckable(True)
        log_item.setData(entry.name, ROLE_KEY)
        log_item.setToolTip(tip)
        self._log_items[f"{route}|{entry.name}"] = log_item
        for run in runs:
            self._add_run(log_item, route, entry, run, run.key.label, base_text, tip)

    def _add_run(self, parent, route, entry, run: RunInfo, text, base_text, tip) -> None:
        problems = run.warnings + run.errors
        badge, badge_color = END_BADGES.get(run.end, END_BADGES[index_scan.END_CUT])
        item = self._row(parent, text, kind="run", rid=f"K|{run.key}", extra=[
            badge,
            f"{run.duration:.1f}s",
            self._xt_text(run),
            " ".join(t for t in (f"{run.warnings}w" if run.warnings else "",
                                 f"{run.errors}e" if run.errors else "") if t),
        ])
        item.setCheckable(True)
        item.setData(run.key, ROLE_KEY)
        build = run.build_label
        # the build stamp is searchable ("nov 11 2026 14:03", "build 1794405802")
        item.setData({"text": f"{base_text} {run.key.label} {build.lower()}".rstrip(),
                      "day": entry.day, "completed": run.completed,
                      "problems": problems > 0}, ROLE_FILTER)
        item.setToolTip(f"{tip}\nrun {run.key.label}: {run.ticks} ticks, {run.end_text}"
                        + (f"\nfirmware {build}" if build else ""))
        self._apply_notes(item, run.key)
        row = item.row()
        status = parent.child(row, COL_STATUS)
        status.setForeground(QBrush(QColor(badge_color)))
        status.setData(run.end, ROLE_END)
        status.setToolTip(index_scan.END_TIPS.get(run.end, "")
                          + (f"\n\nThis run: {run.end_text}" if run.end_reason else ""))
        we = parent.child(row, COL_WE)
        if run.errors:
            we.setForeground(QBrush(QColor(palette.ERROR)))
        elif run.warnings:
            we.setForeground(QBrush(QColor(palette.WARNING)))
        parent.child(row, COL_XT).setToolTip("Worst cross-track error, inches (filled in "
                                             "the background, newest logs first)")
        self._run_items[run.key] = item

    @staticmethod
    def _xt_text(run: RunInfo) -> str:
        v = run.metrics.get("max_cross")
        return f"{v:.1f}" if isinstance(v, (int, float)) and v == v else ""

    def update_metrics(self, keys) -> None:
        """Refresh the Max xt badge for runs whose metrics became known."""
        for key in keys:
            item = self._run_items.get(key)
            info = self.ctx.index.run(key)
            if item is None or info is None:
                continue
            parent = item.parent() or self.model.invisibleRootItem()
            cell = parent.child(item.row(), COL_XT)
            if cell is not None:
                cell.setText(self._xt_text(info))

    def _span_group_rows(self) -> None:
        """Route and day rows use the whole width (long route names, no badges)."""
        def walk(parent_index, depth):
            for row in range(self.proxy.rowCount(parent_index)):
                idx = self.proxy.index(row, 0, parent_index)
                if idx.data(ROLE_KIND) in ("route", "day"):
                    self.tree.setFirstColumnSpanned(row, parent_index, True)
                    if depth < 1:
                        walk(idx, depth + 1)
        walk(self.tree.rootIndex(), 0)

    # ---- checks <-> selection
    def _on_item_changed(self, item: QStandardItem) -> None:
        if self._syncing or item.column() != 0:
            return
        kind = item.data(ROLE_KIND)
        sel = self.ctx.selection
        if kind == "run":
            key = item.data(ROLE_KEY)
            if item.checkState() == Qt.CheckState.Checked:
                sel.add(key)
                sel.set_focus(key)
            else:
                sel.remove(key)
        elif kind == "log":
            keys = [item.child(i).data(ROLE_KEY) for i in range(item.rowCount())]
            state = item.checkState()
            if state == Qt.CheckState.PartiallyChecked:
                return
            current = sel.keys()
            if state == Qt.CheckState.Checked:
                sel.set_keys(current + [k for k in keys if k not in current])
            else:
                sel.set_keys([k for k in current if k not in keys])

    def _sync_checks(self, keys) -> None:
        """Make the checkboxes and colour dots match the selection."""
        selected = set(keys)
        self._syncing = True
        try:
            for key, item in self._run_items.items():
                on = key in selected
                state = Qt.CheckState.Checked if on else Qt.CheckState.Unchecked
                if item.checkState() != state:
                    item.setCheckState(state)
                if on:
                    color = self.ctx.selection.hex(key)
                    item.setIcon(_dot_icon(color))
                    item.setForeground(QBrush(QColor(color)))
                elif item.data(Qt.ItemDataRole.DecorationRole) is not None:
                    item.setIcon(QIcon())
                    item.setData(None, Qt.ItemDataRole.ForegroundRole)
            for log_item in self._log_items.values():
                states = [log_item.child(i).checkState() for i in range(log_item.rowCount())]
                if all(s == Qt.CheckState.Checked for s in states):
                    st = Qt.CheckState.Checked
                elif any(s == Qt.CheckState.Checked for s in states):
                    st = Qt.CheckState.PartiallyChecked
                else:
                    st = Qt.CheckState.Unchecked
                if log_item.checkState() != st:
                    log_item.setCheckState(st)
        finally:
            self._syncing = False
        self._update_summary()

    def _on_clicked(self, proxy_index) -> None:
        src = self.proxy.mapToSource(proxy_index)
        item = self.model.itemFromIndex(src.siblingAtColumn(0))
        if item is None:
            return
        kind = item.data(ROLE_KIND)
        if kind == "run":
            key = item.data(ROLE_KEY)
            self.run_clicked.emit(key)
            self.notes.focus_requested.emit(key)
            if self.ctx.selection.is_selected(key):
                self.ctx.selection.set_focus(key)
        elif kind == "pending":
            # The background pass has not reached it: scan this one now (~10 ms)
            name = item.data(ROLE_KEY)
            self.ctx.index.scan_details_now([name])
            self.rebuild()

    def _on_double_clicked(self, proxy_index) -> None:
        src = self.proxy.mapToSource(proxy_index)
        item = self.model.itemFromIndex(src.siblingAtColumn(0))
        if item is not None and item.data(ROLE_KIND) == "run":
            self.ctx.select_run(item.data(ROLE_KEY), exclusive=True)

    # ---- expansion
    def _expanded_ids(self) -> set[str]:
        out = set()

        def walk(parent_index):
            for row in range(self.proxy.rowCount(parent_index)):
                idx = self.proxy.index(row, 0, parent_index)
                if self.tree.isExpanded(idx):
                    out.add(idx.data(ROLE_ID))
                    walk(idx)
        walk(self.tree.rootIndex())
        return out

    def _restore_expanded(self, ids: set[str]) -> None:
        if not ids:
            return

        def walk(parent_index):
            for row in range(self.proxy.rowCount(parent_index)):
                idx = self.proxy.index(row, 0, parent_index)
                if idx.data(ROLE_ID) in ids:
                    self.tree.setExpanded(idx, True)
                    walk(idx)
        walk(self.tree.rootIndex())

    def expanded_ids(self) -> list[str]:
        return sorted(self._expanded_ids())

    def restore_expanded(self, ids) -> None:
        self._restore_expanded(set(ids))

    def reveal(self, key: RunKey) -> None:
        """Expand to a run's row and scroll to it."""
        item = self._run_items.get(key)
        if item is None:
            return
        idx = self.proxy.mapFromSource(item.index())
        if not idx.isValid():
            return
        parent = idx.parent()
        while parent.isValid():
            self.tree.setExpanded(parent, True)
            parent = parent.parent()
        self.tree.scrollTo(idx)

    def _update_summary(self) -> None:
        n_logs = len(self.ctx.index.entries)
        n_runs = len(self._run_items)
        sel = len(self.ctx.selection.keys())
        hidden = ""
        if self.proxy.hide_excluded:
            n_ex = sum(1 for it in self._run_items.values()
                       if (it.data(ROLE_FILTER) or {}).get("excluded"))
            if n_ex:
                hidden = f"  ·  {n_ex} excluded hidden"
        self.summary.setText(f"{n_logs} logs, {n_runs} runs" + (f"  ·  {sel} selected" if sel else "")
                             + hidden)


def _neg_date(day: str) -> str:
    """Sort key that puts later ISO dates first."""
    if not day:
        return "\x7f" * 10
    return "".join(chr(0x7F - ord(c)) for c in day)
