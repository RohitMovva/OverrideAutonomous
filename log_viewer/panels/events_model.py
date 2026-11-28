"""Events panel: the row builder (filter, collapse, merge; numpy, no per-line Python)
and the ``QAbstractTableModel`` the table view reads from.

A *source* is one selected run with its ``LogLines`` and entry regions. ``build_rows``
turns the sources into ``Rows``: parallel arrays sorted by time since run start, one
element per table row. A row stands for ``count`` identical consecutive lines of one
run (same level and text, among the shown lines).
"""

from __future__ import annotations

import re
from dataclasses import dataclass

import numpy as np
from PyQt6.QtCore import QAbstractTableModel, QModelIndex, Qt
from PyQt6.QtGui import QBrush, QColor, QFont, QIcon, QPainter, QPixmap

from .events_parse import (ACTION_SLOTS, CAT_INDEX, CATEGORIES, LEVEL_SHORT, LEVELS, LV_ERROR,
                           LV_WARNING, LogLines)

REGION_PRE, REGION_RUN, REGION_POST = 0, 1, 2
REGION_NAMES = ("pre", "run", "post")

COL_TIME, COL_RUN, COL_LEVEL, COL_CAT, COL_MSG = range(5)
HEADERS = ("t (s)", "Run", "Level", "Category", "Message")


@dataclass
class Source:
    """One selected run's lines: ``regions`` maps pre/run/post to entry ranges."""

    key: object  # RunKey
    tag: str  # short run name for the Run column
    color: str  # run colour hex
    t0: float
    lines: LogLines
    regions: dict[str, tuple[int, int]]


@dataclass
class Rows:
    time: np.ndarray  # float64, s since the run's first tick
    src: np.ndarray  # int16 into sources
    entry: np.ndarray  # int32 into the source's LogLines
    count: np.ndarray  # int32, identical consecutive lines folded into this row
    region: np.ndarray  # int8 REGION_*
    last: np.ndarray  # int32: the last line folded into the row (== entry when count is 1)
    total_lines: int = 0  # lines in the shown regions before category filtering
    lines_shown: int = 0  # lines the rows stand for (sum of count)

    def __len__(self) -> int:
        return len(self.time)

    @classmethod
    def empty(cls) -> "Rows":
        return cls(np.zeros(0), np.zeros(0, np.int16), np.zeros(0, np.int32),
                   np.zeros(0, np.int32), np.zeros(0, np.int8), np.zeros(0, np.int32))

    def take(self, idx: np.ndarray) -> "Rows":
        return Rows(self.time[idx], self.src[idx], self.entry[idx], self.count[idx],
                    self.region[idx], self.last[idx], self.total_lines, int(self.count[idx].sum()))


FOLD_OFF, FOLD_EXACT, FOLD_SIMILAR = "off", "exact", "similar"


def build_rows(sources: list[Source], visible_cats: np.ndarray, regions=("pre", "run"),
               fold: str = FOLD_EXACT) -> Rows:
    """Shown lines of every source, merged by time since run start.

    ``visible_cats``: bool per category index. ``regions``: which of pre/run/post.
    ``fold``: consecutive shown lines of one run that are identical (``exact``), or
    identical apart from their numbers (``similar``; warnings and errors only),
    become one row with a count; ``off`` keeps every line.
    """
    parts = []
    total = 0
    for si, s in enumerate(sources):
        L = s.lines
        chunks, region_of = [], []
        for name in regions:
            a, b = s.regions.get(name, (0, 0))
            if b > a:
                chunks.append(np.arange(a, b, dtype=np.int32))
                region_of.append(np.full(b - a, REGION_NAMES.index(name), dtype=np.int8))
        if not chunks:
            continue
        idx = np.concatenate(chunks)
        reg = np.concatenate(region_of)
        total += len(idx)
        keep = visible_cats[L.cat[idx]]
        idx, reg = idx[keep], reg[keep]
        if not len(idx):
            continue
        if fold != FOLD_OFF:
            key = (L.shape if fold == FOLD_SIMILAR and len(L.shape) == len(L) else L.msg)[idx]
            lvl = L.level[idx]
            first = np.ones(len(idx), dtype=bool)
            first[1:] = (key[1:] != key[:-1]) | (lvl[1:] != lvl[:-1]) | (reg[1:] != reg[:-1])
            starts = np.nonzero(first)[0]
            ends = np.append(starts[1:], len(idx))
            count = (ends - starts).astype(np.int32)
            last = idx[ends - 1]
            idx, reg = idx[starts], reg[starts]
        else:
            count = np.ones(len(idx), dtype=np.int32)
            last = idx
        parts.append((L.t[idx] - s.t0, np.full(len(idx), si, dtype=np.int16), idx, count, reg,
                      last))
    if not parts:
        rows = Rows.empty()
        rows.total_lines = total
        return rows
    time = np.concatenate([p[0] for p in parts])
    src = np.concatenate([p[1] for p in parts])
    entry = np.concatenate([p[2] for p in parts])
    count = np.concatenate([p[3] for p in parts])
    region = np.concatenate([p[4] for p in parts])
    last = np.concatenate([p[5] for p in parts])
    if len(parts) > 1:
        order = np.lexsort((entry, src, time))
        time, src, entry, count, region, last = (
            a[order] for a in (time, src, entry, count, region, last))
    return Rows(time, src, entry, count, region, last, total, int(count.sum()))


def compile_query(text: str, regex: bool, case: bool = False):
    """A compiled pattern for the search box, or None (empty), or a str error."""
    if not text:
        return None
    flags = 0 if case else re.IGNORECASE
    try:
        return re.compile(text if regex else re.escape(text), flags)
    except re.error as exc:
        return f"bad regex: {exc}"


def row_text(sources: list[Source], rows: Rows, i: int) -> str:
    s = sources[int(rows.src[i])]
    return s.lines.text(int(rows.entry[i]))


def search_rows(sources: list[Source], rows: Rows, pattern) -> np.ndarray:
    """Row positions whose message matches ``pattern`` (a compiled regex)."""
    if pattern is None or not len(rows):
        return np.zeros(0, dtype=np.int64)
    search = pattern.search
    # Search each distinct (source, message) once: repeated messages are common
    hits = []
    seen: dict[tuple[int, int], bool] = {}
    for i in range(len(rows)):
        si = int(rows.src[i])
        L = sources[si].lines
        mid = int(L.msg[int(rows.entry[i])])
        key = (si, mid)
        hit = seen.get(key)
        if hit is None:
            hit = seen[key] = search(L.msgs[mid]) is not None
        if hit:
            hits.append(i)
    return np.asarray(hits, dtype=np.int64)


def dot_icon(color: str, size: int = 10) -> QIcon:
    pm = QPixmap(size, size)
    pm.fill(QColor(0, 0, 0, 0))
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QColor(color))
    p.drawEllipse(1, 1, size - 2, size - 2)
    p.end()
    return QIcon(pm)


class EventsModel(QAbstractTableModel):
    """Rows over the sources; no item objects, every cell computed on request."""

    def __init__(self, colors: dict, parent=None):
        super().__init__(parent)
        self.sources: list[Source] = []
        self.rows = Rows.empty()
        self.cursor_row = -1
        self.match_set: set[int] = set()
        self.multi = False
        self.c = colors  # foreground, muted, warning, error, cursor, match
        self._icons: dict[str, QIcon] = {}
        self._brushes: dict[str, QBrush] = {}
        self._cursor_brush = QBrush(QColor(colors["cursor"]))
        self._match_brush = QBrush(QColor(colors["match"]))
        self._warn = QBrush(QColor(colors["warning"]))
        self._err = QBrush(QColor(colors["error"]))
        self._muted = QBrush(QColor(colors["muted"]))
        self._stripe = QBrush(QColor(255, 255, 255, 8))
        self._bold = QFont()
        self._bold.setBold(True)
        self._cat_brush = {i: QBrush(QColor(colors["cats"].get(c.key, colors["muted"])))
                           for i, c in enumerate(CATEGORIES)}

    # ---- data in
    def set_rows(self, sources: list[Source], rows: Rows) -> None:
        self.beginResetModel()
        self.sources = sources
        self.rows = rows
        self.multi = len(sources) > 1
        self.cursor_row = -1
        self.match_set = set()
        self._brushes = {}
        for s in sources:
            tint = QColor(s.color)
            tint.setAlpha(22)
            self._brushes[s.color] = QBrush(tint)
        self.endResetModel()

    def set_matches(self, rows_hit) -> None:
        self.match_set = set(int(i) for i in rows_hit)
        if len(self.rows):
            self.dataChanged.emit(self.index(0, 0), self.index(len(self.rows) - 1, COL_MSG),
                                  [Qt.ItemDataRole.BackgroundRole])

    def set_cursor_row(self, row: int) -> None:
        old = self.cursor_row
        if row == old:
            return
        self.cursor_row = row
        roles = [Qt.ItemDataRole.BackgroundRole]
        for r in (old, row):
            if 0 <= r < len(self.rows):
                self.dataChanged.emit(self.index(r, 0), self.index(r, COL_MSG), roles)

    def row_at_time(self, t: float) -> int:
        """The last row at or before t (binary search), -1 before the first."""
        return int(np.searchsorted(self.rows.time, t, side="right")) - 1

    # ---- Qt
    def rowCount(self, parent=QModelIndex()):
        return 0 if parent.isValid() else len(self.rows)

    def columnCount(self, parent=QModelIndex()):
        return 0 if parent.isValid() else len(HEADERS)

    def headerData(self, section, orientation, role=Qt.ItemDataRole.DisplayRole):
        if orientation == Qt.Orientation.Horizontal and role == Qt.ItemDataRole.DisplayRole:
            return HEADERS[section]
        return None

    def source_of(self, row: int) -> Source:
        return self.sources[int(self.rows.src[row])]

    def message(self, row: int) -> str:
        s = self.source_of(row)
        text = s.lines.text(int(self.rows.entry[row]))
        n = int(self.rows.count[row])
        if n == 1:
            return text
        if s.lines.msg[int(self.rows.last[row])] != s.lines.msg[int(self.rows.entry[row])]:
            return f"{text}   ×{n} similar"
        return f"{text}   ×{n}"

    def level_of(self, row: int) -> int:
        s = self.source_of(row)
        return int(s.lines.level[int(self.rows.entry[row])])

    def cat_of(self, row: int) -> int:
        s = self.source_of(row)
        return int(s.lines.cat[int(self.rows.entry[row])])

    def data(self, index, role=Qt.ItemDataRole.DisplayRole):
        if not index.isValid():
            return None
        row, col = index.row(), index.column()
        if row >= len(self.rows):
            return None
        R = Qt.ItemDataRole
        if role == R.DisplayRole:
            if col == COL_TIME:
                return f"{float(self.rows.time[row]):.3f}"
            if col == COL_RUN:
                return self.source_of(row).tag
            if col == COL_LEVEL:
                return LEVEL_SHORT[LEVELS[self.level_of(row)]]
            if col == COL_CAT:
                return CATEGORIES[self.cat_of(row)].label
            return self.message(row)
        if role == R.BackgroundRole:
            if row == self.cursor_row:
                return self._cursor_brush
            if row in self.match_set:
                return self._match_brush
            if self.multi:
                return self._brushes.get(self.source_of(row).color)
            return self._stripe if row % 2 else None
        if role == R.ForegroundRole:
            lv = self.level_of(row)
            if col in (COL_LEVEL, COL_MSG):
                if lv == LV_ERROR:
                    return self._err
                if lv == LV_WARNING:
                    return self._warn
            if col == COL_CAT:
                return self._cat_brush.get(self.cat_of(row), self._muted)
            if col == COL_TIME and int(self.rows.region[row]) != REGION_RUN:
                return self._muted
            if col == COL_LEVEL:
                return self._muted
            return None
        if role == R.FontRole and col == COL_MSG and row in self.match_set:
            return self._bold
        if role == R.DecorationRole and col == COL_RUN:
            color = self.source_of(row).color
            icon = self._icons.get(color)
            if icon is None:
                icon = self._icons[color] = dot_icon(color)
            return icon
        if role == R.TextAlignmentRole and col == COL_TIME:
            return int(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        if role == R.ToolTipRole:
            return self.tooltip(row, col)
        return None

    def tooltip(self, row: int, col: int) -> str | None:
        s = self.source_of(row)
        e = int(self.rows.entry[row])
        region = int(self.rows.region[row])
        if col == COL_TIME:
            where = {REGION_PRE: "before the run", REGION_POST: "after the run"}.get(region, "")
            return (f"log time {float(s.lines.t[e]):.3f} s since boot"
                    + (f" ({where})" if where else ""))
        if col == COL_RUN:
            return f"{s.key.log} {s.key.label}"
        if col == COL_CAT:
            return CATEGORIES[self.cat_of(row)].description
        if col == COL_MSG:
            text = self.message(row)
            if self.cat_of(row) == CAT_INDEX["action"]:
                raw = text.rsplit("[", 1)[-1].rstrip("]").split()
                lines = [text, ""]
                for i, v in enumerate(raw):
                    name = ACTION_SLOTS[i][0] if i < len(ACTION_SLOTS) else f"slot{i}"
                    lines.append(f"{i:2d} {name}: {v}")
                return "\n".join(lines)
            n = int(self.rows.count[row])
            if n > 1:
                last = int(self.rows.last[row])
                last_text = s.lines.text(last)
                first_text = s.lines.text(e)
                if last_text == first_text:
                    return f"{first_text}\n\nThe same line {n} times in a row."
                dt = float(s.lines.t[last] - s.lines.t[e])
                return (f"first: {first_text}\nlast:  {last_text}\n\n{n} lines in a row that "
                        f"differ only in their numbers, over {dt:.2f} s.")
            return text if len(text) > 80 else None
        return None
