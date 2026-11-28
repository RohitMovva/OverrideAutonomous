"""Events dock: what the robot said, in time order, tied to the shared cursor.

The selected runs' raw log lines (each run's window, optionally the lines before and
after it), classified into categories (``events_parse.CATEGORIES``). Per-tick
telemetry is hidden by default; the chips and the Telemetry menu turn any stream on.
The ``Executing action with N parameters`` dump is one row with the decoded slots,
and identical consecutive lines fold into one row with a count. Several runs merge by
time since run start, each row tinted with its run colour.

The row nearest the cursor is highlighted and kept in view (binary search, two rows
repainted per cursor move; scrolling by hand pauses following for a moment); clicking
or arrowing to a row moves the cursor. Lines are read in a worker thread and cached
in memory by (name, size, mtime).

Modules: ``events_parse`` (read + classify, no Qt), ``events_model`` (row builder,
table model), this file (the dock).
"""

from __future__ import annotations

import logging
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PyQt6.QtCore import QObject, QSignalBlocker, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QAction, QColor, QFontDatabase, QKeySequence, QTextCharFormat, QTextCursor
from PyQt6.QtWidgets import (QAbstractItemView, QApplication, QDialog, QHBoxLayout, QHeaderView,
                             QLabel, QLineEdit, QMenu, QPlainTextEdit, QSizePolicy, QTableView, QTextEdit,
                             QToolButton, QVBoxLayout)

from .. import palette, planner_bridge, view_state
from ..widgets.style import PriorityRow, apply_table_style
from .base import ViewerPanel
from .events_model import (FOLD_EXACT, FOLD_SIMILAR, COL_CAT, COL_LEVEL, COL_MSG, COL_RUN, COL_TIME, EventsModel, Source,
                           build_rows, compile_query, dot_icon, search_rows)
from .events_parse import (
    ADDED_2026_11_11,
    CAT_INDEX,
    CATEGORIES,
    LEVEL_SHORT,
    LEVELS,
    LineCache,
    run_regions,
)

logger = logging.getLogger(__name__)

#: Shared by every Events panel in the process (the window has one)
LINE_CACHE = LineCache(size=12)
_EXECUTOR: ThreadPoolExecutor | None = None

#: After a hand scroll, following the cursor waits this long (s)
USER_SCROLL_HOLD_S = 2.0
#: Lines shown either side in "Show raw lines around"
NEIGHBOURS = 40
#: Categories with an inline toggle beside the Categories menu, and the priority to
#: keep each when the dock is narrow (higher stays longer)
INLINE_CHIPS = (("error", 25), ("warning", 24), ("action", 22))


def _executor() -> ThreadPoolExecutor:
    global _EXECUTOR
    if _EXECUTOR is None:
        _EXECUTOR = ThreadPoolExecutor(max_workers=2, thread_name_prefix="events-read")
    return _EXECUTOR


def _theme_colors() -> dict:
    theme = planner_bridge.theme
    cyan = theme.CYAN if theme else "#4fd6ff"
    purple = theme.PURPLE if theme else "#b57bff"
    muted = theme.MUTED if theme else "#9a96b8"
    cursor = QColor(cyan)
    cursor.setAlpha(60)
    match = QColor("#f2f27a")
    match.setAlpha(75)
    return {
        "foreground": theme.FOREGROUND if theme else "#e7e5f6",
        "muted": muted,
        "border": theme.BORDER if theme else "#36325c",
        "input": theme.INPUT if theme else "#2a2747",
        "selection": theme.SELECTION_FILL if theme else "rgba(139, 69, 240, 102)",
        "warning": palette.WARNING,
        "error": palette.ERROR,
        "cursor": cursor.name(QColor.NameFormat.HexArgb),
        "match": match.name(QColor.NameFormat.HexArgb),
        "cats": {
            "error": palette.ERROR, "warning": palette.WARNING, "action": cyan,
            "lift": purple, "roller": "#ff8360", "intake": "#5cf0a0", "chainbar": "#8fa2ff",
            "reset": "#ff5fae", "init": "#c9c5e8", "state": "#7fc8ff", "other": muted,
        },
    }


class _Bridge(QObject):
    """Delivers worker results to the UI thread (queued signal)."""

    loaded = pyqtSignal(str, object, float)  # log name, LogLines or Exception, worker seconds


class EventsPanel(ViewerPanel):
    TITLE = "Events"
    DOCK_ID = "events"
    AREA = "bottom"

    def __init__(self, ctx, parent=None):
        super().__init__(ctx, parent)
        self.colors = _theme_colors()
        self._runs: list = []
        self._lines: dict[str, object] = {}  # log name -> LogLines for the selected runs
        self._requested: dict[str, float] = {}  # log name -> perf_counter at request
        self._failed: dict[str, str] = {}
        self._hidden_runs: set = set()
        self._seen_runs: dict = {}  # RunKey -> id(RunData) last shown
        self._sources: list[Source] = []
        self._base = None  # Rows before the search filter
        self._matches = np.zeros(0, dtype=np.int64)  # positions in the shown rows
        self._pattern = None
        self._was_filtered = False
        self._own_cursor: tuple[float, int] | None = None  # (t, row) we set ourselves
        self._user_scroll_at = -1e9
        self._auto_scrolling = False
        self._dialogs: list[QDialog] = []
        self.timings: dict[str, float] = {}
        self.ready = False  # every selected run's lines are read and the rows built

        self._bridge = _Bridge(self)
        self._bridge.loaded.connect(self._guard(self._on_loaded))
        self._rebuild_timer = QTimer(self)
        self._rebuild_timer.setSingleShot(True)
        self._rebuild_timer.setInterval(0)
        self._rebuild_timer.timeout.connect(self._guard(self._rebuild))
        self._search_timer = QTimer(self)
        self._search_timer.setSingleShot(True)
        self._search_timer.setInterval(150)
        self._search_timer.timeout.connect(self._guard(self._apply_search))

        self._build_ui()
        self._restore()
        self._update_summary()

    # ------------------------------------------------------------ construction
    def _build_ui(self) -> None:
        c = self.colors
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 4, 6, 4)
        layout.setSpacing(4)

        # One row (``PriorityRow``): the categories in one menu button that says how
        # many are on, the most used ones inline, the runs menu, the search with its
        # options, an Options menu (before / after the run, fold, only matches) and
        # Follow. Narrow, the inline chips and search options hide first; everything
        # stays reachable through the menus.
        bar = PriorityRow(margins=(0, 0, 0, 0), spacing=4)
        self.chips: dict[str, QAction] = {}
        self.telemetry_actions: dict[str, QAction] = {}
        self.categories_menu = QMenu(self)
        self.categories_menu.setToolTipsVisible(True)
        self.categories_menu.addSection("Messages")
        for cat in CATEGORIES:
            if cat.telemetry:
                continue
            a = QAction(cat.label, self)
            a.setCheckable(True)
            a.setChecked(cat.default)
            a.setToolTip(cat.description)
            a.toggled.connect(self._guard(lambda _on: self._filters_changed()))
            self.chips[cat.key] = a
            self.categories_menu.addAction(a)
        self.categories_menu.addSection("Telemetry (per tick)")
        for cat in CATEGORIES:
            if not cat.telemetry:
                continue
            a = QAction(cat.label, self)
            a.setCheckable(True)
            a.setChecked(cat.default)
            a.setToolTip(cat.description)
            a.toggled.connect(self._guard(lambda _on: self._filters_changed()))
            self.telemetry_actions[cat.key] = a
            self.categories_menu.addAction(a)
        self.categories_menu.addSeparator()
        none_action = self.categories_menu.addAction("Hide all telemetry")
        none_action.triggered.connect(self._guard(lambda *_: self._set_telemetry(False)))
        self.categories_menu.aboutToHide.connect(self._guard(self._update_chip_text))
        self.categories_button = QToolButton()
        self.categories_button.setText("Categories")
        self.categories_button.setToolTip("Which kinds of line to show (and the per-tick "
                                          "telemetry streams)")
        self.categories_button.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.categories_button.setMenu(self.categories_menu)
        self.categories_button.setStyleSheet(self._chip_qss(c["muted"], menu=True))
        bar.add(self.categories_button)
        #: kept for older callers: the Telemetry streams now live in the categories menu
        self.telemetry_button = self.categories_button
        self.telemetry_menu = self.categories_menu
        self.inline_chips: dict[str, QToolButton] = {}
        for key, prio in INLINE_CHIPS:
            b = QToolButton()
            b.setDefaultAction(self.chips[key])
            b.setStyleSheet(self._chip_qss(c["cats"].get(key, c["muted"])))
            self.inline_chips[key] = b
            bar.add(b, priority=prio)
        self.runs_button = QToolButton()
        self.runs_button.setText("Runs")
        self.runs_button.setToolTip("Show or hide each selected run's lines")
        self.runs_button.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.runs_button.setStyleSheet(self._chip_qss(c["muted"], menu=True))
        self.runs_menu = QMenu(self)
        self.runs_button.setMenu(self.runs_menu)
        bar.add(self.runs_button, priority=40)
        bar.add_spacing(4)

        self.search = QLineEdit()
        self.search.setPlaceholderText("Search  (Enter: next, Shift+Enter: previous)")
        self.search.setClearButtonEnabled(True)
        self.search.setMinimumWidth(80)
        self.search.textChanged.connect(lambda _t: self._search_timer.start())
        self.search.returnPressed.connect(self._guard(lambda: self.find_next(1)))
        bar.add(self.search, stretch=1)
        self.regex_button = self._toggle(".*", False, "Regular expression")
        self.case_button = self._toggle("Aa", False, "Match case")
        for a in (self.regex_button, self.case_button):
            a.toggled.connect(lambda _on: self._search_timer.start())
            bar.add(self._chip_for(a), priority=30)
        self.prev_button = QToolButton()
        self.prev_button.setArrowType(Qt.ArrowType.UpArrow)
        self.prev_button.setAutoRaise(True)
        self.prev_button.setToolTip("Previous match (Shift+Enter)")
        self.prev_button.clicked.connect(self._guard(lambda *_: self.find_next(-1)))
        self.next_button = QToolButton()
        self.next_button.setArrowType(Qt.ArrowType.DownArrow)
        self.next_button.setAutoRaise(True)
        self.next_button.setToolTip("Next match (Enter)")
        self.next_button.clicked.connect(self._guard(lambda *_: self.find_next(1)))
        bar.add(self.prev_button, priority=35)
        bar.add(self.next_button, priority=35)
        self.match_label = QLabel()
        self.match_label.setStyleSheet(f"color: {c['muted']};")
        bar.add(self.match_label, priority=38)

        self.pre_button = self._toggle("Before run", True,
                                       "Also show the lines before the run: boot, initialize, "
                                       "the wait before autonomous (negative times)")
        self.post_button = self._toggle("After run", False,
                                        "Also show the lines after the run's last tick "
                                        "(driver control, until the next run)")
        self.fold_button = self._toggle(
            "Fold similar", True,
            "Fold consecutive warnings or errors that differ only in their numbers into one row "
            "(×N similar; the tooltip shows the first and last). Identical consecutive lines "
            "always fold.")
        for a in (self.pre_button, self.post_button, self.fold_button):
            a.toggled.connect(self._guard(lambda _on: self._filters_changed()))
        self.only_matches = self._toggle("Only matches", False, "Show only the rows that match")
        self.only_matches.toggled.connect(self._guard(lambda _on: self._apply_search(reset=True)))
        self.options_menu = QMenu(self)
        self.options_menu.setToolTipsVisible(True)
        self.options_menu.addSection("Lines")
        for a in (self.pre_button, self.post_button, self.fold_button):
            self.options_menu.addAction(a)
        self.options_menu.addSection("Search")
        for a in (self.only_matches, self.regex_button, self.case_button):
            self.options_menu.addAction(a)
        self.options_button = QToolButton()
        self.options_button.setText("Options")
        self.options_button.setToolTip("Lines before / after the run, folding, search options")
        self.options_button.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.options_button.setMenu(self.options_menu)
        self.options_button.setStyleSheet(self._chip_qss(c["muted"], menu=True))
        bar.add(self.options_button)
        self.follow_button = self._toggle("Follow", True,
                                          "Follow the cursor: keep the row at the cursor in view "
                                          "as it moves")
        self.follow_button.toggled.connect(self._guard(self._follow_toggled))
        bar.add(self._chip_for(self.follow_button))
        # buttons keep their text whole; the search box is what gives way
        for b in [self.categories_button, self.runs_button, self.options_button,
                  *self.inline_chips.values()]:
            b.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        self.top_bar = bar
        layout.addWidget(bar)

        # Table
        self.model = EventsModel(self.colors, self)
        self.view = QTableView()
        self.view.setModel(self.model)
        self.view.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.view.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        self.view.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.view.setShowGrid(False)
        self.view.setWordWrap(False)
        self.view.setTextElideMode(Qt.TextElideMode.ElideRight)
        self.view.setAlternatingRowColors(False)  # the model stripes (a stylesheet + alternate
        # rows would paint over BackgroundRole on every other row)
        self.view.setHorizontalScrollMode(QAbstractItemView.ScrollMode.ScrollPerPixel)
        self.view.setVerticalScrollMode(QAbstractItemView.ScrollMode.ScrollPerItem)
        self.view.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self.view.customContextMenuRequested.connect(self._guard(self._context_menu))
        self.view.setStyleSheet(
            f"QTableView::item {{ padding: 0px 4px; }}"
            f"QTableView::item:selected {{ background: {c['selection']}; color: {c['foreground']}; }}")
        apply_table_style(self.view)  # the viewer's one table look (widgets/style.py)
        self.view.setAlternatingRowColors(False)  # the model stripes by run
        fm = self.view.fontMetrics()
        vh = self.view.verticalHeader()
        vh.hide()
        hh = self.view.horizontalHeader()
        hh.setStretchLastSection(True)
        hh.setDefaultAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        for col in (COL_TIME, COL_RUN, COL_LEVEL, COL_CAT):
            hh.setSectionResizeMode(col, QHeaderView.ResizeMode.Interactive)
        hh.resizeSection(COL_TIME, fm.horizontalAdvance("-0000.000") + 18)
        hh.resizeSection(COL_LEVEL, fm.horizontalAdvance("ERROR") + 20)
        self.view.setColumnHidden(COL_RUN, True)
        self.view.selectionModel().currentRowChanged.connect(self._guard(self._on_current_row))
        self.view.clicked.connect(self._guard(lambda idx: self._cursor_to_row(idx.row())))
        self.view.doubleClicked.connect(self._guard(lambda idx: self.show_neighbours(idx.row())))
        sb = self.view.verticalScrollBar()
        sb.valueChanged.connect(self._on_scrolled)
        sb.sliderPressed.connect(self._on_scrolled)
        layout.addWidget(self.view, 1)
        #: summary under the table: run names, rows shown, lines in the window
        self.label = QLabel()
        self.label.setStyleSheet(f"color: {c['muted']};")
        self.label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        layout.addWidget(self.label)

        self.copy_action = QAction("Copy rows", self)
        self.copy_action.setShortcut(QKeySequence.StandardKey.Copy)
        self.copy_action.setShortcutContext(Qt.ShortcutContext.WidgetWithChildrenShortcut)
        self.copy_action.triggered.connect(self._guard(lambda *_: self.copy_rows()))
        self.view.addAction(self.copy_action)
        self.raw_action = QAction("Copy raw lines", self)
        self.raw_action.setShortcut(QKeySequence("Ctrl+Shift+C"))
        self.raw_action.setShortcutContext(Qt.ShortcutContext.WidgetWithChildrenShortcut)
        self.raw_action.triggered.connect(self._guard(lambda *_: self.copy_rows(raw=True)))
        self.view.addAction(self.raw_action)
        # Ctrl+F is the window's (``MainWindow.find``): it calls focus_search when focus
        # is in this dock, so the two never compete for the key
        prev = QAction(self.search)
        prev.setShortcut(QKeySequence("Shift+Return"))
        prev.setShortcutContext(Qt.ShortcutContext.WidgetShortcut)
        prev.triggered.connect(self._guard(lambda *_: self.find_next(-1)))
        self.search.addAction(prev)

    def focus_search(self) -> None:
        self.search.setFocus()
        self.search.selectAll()

    def _toggle(self, text: str, checked: bool, tip: str) -> QAction:
        """A checkable action (shown inline with ``_chip_for`` and / or in a menu)."""
        a = QAction(text, self)
        a.setCheckable(True)
        a.setChecked(checked)
        a.setToolTip(tip)
        return a

    def _chip_for(self, action: QAction) -> QToolButton:
        b = QToolButton()
        b.setDefaultAction(action)
        b.setStyleSheet(self._chip_qss(self.colors["cats"]["action"]))
        return b

    def _chip_qss(self, color: str, menu: bool = False) -> str:
        c = self.colors
        pad = "1px 14px 1px 8px" if menu else "1px 8px"
        return (
            f"QToolButton {{ border: 1px solid {c['border']}; border-radius: 9px; padding: {pad};"
            f" color: {c['muted']}; background: transparent; }}"
            f"QToolButton:hover {{ border-color: {color}; }}"
            f"QToolButton:checked {{ color: {c['foreground']}; background: {c['input']};"
            f" border-color: {color}; }}"
            "QToolButton::menu-indicator { subcontrol-position: right center; right: 4px; }")

    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                return fn(*args)
            except Exception:
                logger.exception("Events panel handler failed")
        return call

    # ------------------------------------------------------------ settings
    def _restore(self) -> None:
        try:
            s = view_state.store()
            shown = s.value("events/categories")
            if shown is not None:
                keys = set(view_state.as_list(shown))
                # a category the saved setting never knew about keeps its default
                known_raw = s.value("events/known")
                known = (set(view_state.as_list(known_raw)) if known_raw is not None else
                         {c.key for c in CATEGORIES} - ADDED_2026_11_11)
                default = {c.key for c in CATEGORIES if c.default}

                def on(k):
                    return k in keys if k in known else k in default
                with_blockers = [QSignalBlocker(b) for b in self.chips.values()]
                for k, b in self.chips.items():
                    b.setChecked(on(k))
                for k, a in self.telemetry_actions.items():
                    a.blockSignals(True)
                    a.setChecked(on(k))
                    a.blockSignals(False)
                del with_blockers
            for key, button in (("pre", self.pre_button), ("post", self.post_button),
                                ("follow", self.follow_button), ("regex", self.regex_button),
                                ("fold_similar", self.fold_button)):
                value = s.value(f"events/{key}")
                if value is not None:
                    blocker = QSignalBlocker(button)
                    button.setChecked(view_state.as_bool(value, button.isChecked()))
                    del blocker
        except Exception:
            logger.exception("Could not restore the Events panel settings")
        self._update_chip_text()

    def _save(self) -> None:
        try:
            s = view_state.store()
            s.setValue("events/categories", ",".join(self.visible_categories()))
            s.setValue("events/known", ",".join(c.key for c in CATEGORIES))
            s.setValue("events/pre", self.pre_button.isChecked())
            s.setValue("events/post", self.post_button.isChecked())
            s.setValue("events/follow", self.follow_button.isChecked())
            s.setValue("events/regex", self.regex_button.isChecked())
            s.setValue("events/fold_similar", self.fold_button.isChecked())
        except Exception:
            logger.exception("Could not save the Events panel settings")

    # ------------------------------------------------------------ filters
    def visible_categories(self) -> list[str]:
        out = [k for k, b in self.chips.items() if b.isChecked()]
        out += [k for k, a in self.telemetry_actions.items() if a.isChecked()]
        return out

    def set_category_visible(self, key: str, on: bool) -> None:
        if key in self.chips:
            self.chips[key].setChecked(on)
        elif key in self.telemetry_actions:
            self.telemetry_actions[key].setChecked(on)

    def _set_telemetry(self, on: bool) -> None:
        for a in self.telemetry_actions.values():
            a.blockSignals(True)
            a.setChecked(on)
            a.blockSignals(False)
        self._filters_changed()

    def _filters_changed(self) -> None:
        self._save()
        self._rebuild_timer.start()

    def _follow_toggled(self, on: bool) -> None:
        self._save()
        if on:
            self._user_scroll_at = -1e9
            self._sync_cursor(self.ctx.timeline.time, scroll=True)

    # ------------------------------------------------------------ hooks
    def on_runs_changed(self, runs) -> None:
        self._runs = list(runs)
        names = {r.log_path.name for r in self._runs}
        for name in [n for n in self._lines if n not in names]:
            del self._lines[name]
        seen, self._seen_runs = self._seen_runs, {r.key: id(r) for r in self._runs}
        for run in self._runs:
            name = run.log_path.name
            if name in self._requested:
                continue
            # A new RunData for a run we had means the log was parsed again (re-imported
            # or rescanned): ask again; the worker's cache answers at once if unchanged
            reloaded = run.key in seen and seen[run.key] != id(run)
            if name not in self._lines or reloaded:
                self._request(run.log_path)
        keys = {r.key for r in self._runs}
        self._hidden_runs &= keys
        self._fill_runs_menu()
        self.ready = False
        self._rebuild_timer.start()

    def on_cursor_changed(self, t: float) -> None:
        self._sync_cursor(t)

    def on_focus_changed(self, key) -> None:
        pass  # the merged table shows every run; the Runs menu narrows it

    # ------------------------------------------------------------ reading
    def _request(self, path: Path) -> None:
        name = Path(path).name
        self._requested[name] = time.perf_counter()
        bridge = self._bridge

        def work():
            start = time.perf_counter()
            try:
                result = LINE_CACHE.get(Path(path))
            except Exception as exc:  # reported on the UI thread
                result = exc
            try:
                bridge.loaded.emit(name, result, time.perf_counter() - start)
            except RuntimeError:
                pass  # the panel was deleted meanwhile

        _executor().submit(work)

    def _on_loaded(self, name: str, result, worker_s: float) -> None:
        requested = self._requested.pop(name, None)
        if name not in {r.log_path.name for r in self._runs}:
            return  # deselected while reading
        if isinstance(result, Exception):
            self._failed[name] = str(result)
            logger.warning("Events: could not read %s: %s", name, result)
        else:
            self._failed.pop(name, None)
            self._lines[name] = result
            self.timings["read_s"] = result.read_s
            self.timings["worker_s"] = worker_s
            if requested is not None:
                self.timings["request_to_result_s"] = time.perf_counter() - requested
        self._result_at = time.perf_counter()
        self._rebuild_timer.start()

    # ------------------------------------------------------------ rows
    def _sources_for(self) -> list[Source]:
        out = []
        for run in self._runs:
            if run.key in self._hidden_runs:
                continue
            lines = self._lines.get(run.log_path.name)
            if lines is None:
                continue
            regions = run_regions(lines, run.key.label, run.t_end_abs)
            if regions is None:
                continue
            out.append(Source(key=run.key, tag=run.tag(), color=self.ctx.selection.hex(run.key),
                              t0=run.t0, lines=lines, regions=regions))
        return out

    def _rebuild(self) -> None:
        start = time.perf_counter()
        self._sources = self._sources_for()
        visible = np.zeros(len(CATEGORIES), dtype=bool)
        for k in self.visible_categories():
            visible[CAT_INDEX[k]] = True
        regions = ["run"]
        if self.pre_button.isChecked():
            regions.insert(0, "pre")
        if self.post_button.isChecked():
            regions.append("post")
        fold = FOLD_SIMILAR if self.fold_button.isChecked() else FOLD_EXACT
        self._base = build_rows(self._sources, visible, tuple(regions), fold)
        self._update_chip_text()
        self._apply_search(reset=True)
        self.ready = (bool(self._runs) and not self._requested
                      and all(r.log_path.name in self._lines or r.log_path.name in self._failed
                              for r in self._runs))
        self.timings["build_ms"] = (time.perf_counter() - start) * 1000.0
        result_at = getattr(self, "_result_at", None)
        if self.ready and result_at is not None:
            self.timings["result_to_shown_ms"] = (time.perf_counter() - result_at) * 1000.0
            self._result_at = None

    def _apply_search(self, reset: bool = False) -> None:
        if self._base is None:
            return
        query = compile_query(self.search.text(), self.regex_button.isChecked(),
                              self.case_button.isChecked())
        error = isinstance(query, str)
        self._pattern = None if error else query
        self.search.setStyleSheet(f"color: {self.colors['error']};" if error else "")
        self.search.setToolTip(query if error else "")
        base_hits = search_rows(self._sources, self._base, self._pattern)
        filter_on = self.only_matches.isChecked() and self._pattern is not None
        want = self._base.take(base_hits) if filter_on else self._base
        if reset or filter_on or self._was_filtered:
            self._set_model_rows(want)
        self._was_filtered = filter_on
        self._matches = np.arange(len(want), dtype=np.int64) if filter_on else base_hits
        self.model.set_matches(self._matches if self._pattern is not None and not filter_on else [])
        self._update_match_label()
        self._update_summary()

    def _set_model_rows(self, rows) -> None:
        self._own_cursor = None
        self.model.set_rows(self._sources, rows)
        multi = len(self._sources) > 1
        self.view.setColumnHidden(COL_RUN, not multi)
        fm = self.view.fontMetrics()
        hh = self.view.horizontalHeader()
        if multi:
            widest = max(fm.horizontalAdvance(s.tag) for s in self._sources)
            hh.resizeSection(COL_RUN, max(widest + 40, fm.horizontalAdvance("Run") + 24))
        shown_cats = {CATEGORIES[CAT_INDEX[k]].label for k in self.visible_categories()}
        widest = max((fm.horizontalAdvance(t) for t in shown_cats), default=60)
        hh.resizeSection(COL_CAT, max(widest, fm.horizontalAdvance("Category")) + 20)
        self._sync_cursor(self.ctx.timeline.time)
        # Scroll once the view has laid out the new rows (a scrollTo straight after a
        # model reset is lost)
        QTimer.singleShot(0, self._guard(
            lambda: self._sync_cursor(self.ctx.timeline.time, scroll=True, force=True)))

    # ------------------------------------------------------------ cursor sync
    def _sync_cursor(self, t: float, scroll: bool = False, force: bool = False) -> None:
        own = self._own_cursor
        if own is not None and own[0] == t and own[1] < len(self.model.rows):
            row = own[1]
        else:
            self._own_cursor = None
            row = self.model.row_at_time(t)
        changed = row != self.model.cursor_row
        self.model.set_cursor_row(row)
        if not (changed or force or scroll) or row < 0:
            return
        if not self.follow_button.isChecked() or not self.isVisible():
            return
        if not force and time.monotonic() - self._user_scroll_at < USER_SCROLL_HOLD_S:
            return
        if self.view.verticalScrollBar().isSliderDown():
            return
        self._ensure_row_visible(row)

    def _ensure_row_visible(self, row: int) -> None:
        top, bottom = self.visible_rows()
        if top >= 0 and top < row < bottom:
            return  # already in view (not on an edge row): leave the scroll alone
        self._auto_scrolling = True
        try:
            hint = (QAbstractItemView.ScrollHint.PositionAtCenter
                    if top < 0 or row < top - 1 or row > bottom + 1
                    else QAbstractItemView.ScrollHint.EnsureVisible)
            self.view.scrollTo(self.model.index(row, COL_MSG), hint)
        finally:
            self._auto_scrolling = False

    def visible_rows(self) -> tuple[int, int]:
        """First and last row in view (rows are one fixed height)."""
        top = self.view.rowAt(0)
        if top < 0:
            return -1, -1
        per_page = max(1, self.view.viewport().height() // self.view.verticalHeader().defaultSectionSize())
        return top, min(top + per_page - 1, len(self.model.rows) - 1)

    def _on_scrolled(self, *_):
        if not self._auto_scrolling:
            self._user_scroll_at = time.monotonic()

    def _on_current_row(self, current, _previous) -> None:
        if current.isValid():
            self._cursor_to_row(current.row())
            self._update_match_label()

    def _cursor_to_row(self, row: int) -> None:
        if not 0 <= row < len(self.model.rows):
            return
        tl = self.ctx.timeline
        t = min(max(float(self.model.rows.time[row]), 0.0), tl.duration)
        self._own_cursor = (t, row)
        self._user_scroll_at = -1e9
        if t == tl.time:
            self._sync_cursor(t)
        else:
            self.ctx.set_cursor(t)

    # ------------------------------------------------------------ search
    def find_next(self, step: int) -> None:
        if not len(self._matches):
            return
        cur = self.view.currentIndex()
        ref = cur.row() if cur.isValid() else self.model.cursor_row
        m = self._matches
        if step > 0:
            i = int(np.searchsorted(m, ref, side="right"))
            target = int(m[i]) if i < len(m) else int(m[0])
        else:
            i = int(np.searchsorted(m, ref, side="left")) - 1
            target = int(m[i]) if i >= 0 else int(m[-1])
        index = self.model.index(target, COL_MSG)
        self.view.setCurrentIndex(index)  # moves the cursor (currentRowChanged)
        self._auto_scrolling = True
        try:
            self.view.scrollTo(index, QAbstractItemView.ScrollHint.PositionAtCenter)
        finally:
            self._auto_scrolling = False
        self._update_match_label()

    def _update_match_label(self) -> None:
        if self._pattern is None:
            self.match_label.setText("")
            return
        n = len(self._matches)
        cur = self.view.currentIndex()
        if n and cur.isValid():
            i = int(np.searchsorted(self._matches, cur.row()))
            if i < n and int(self._matches[i]) == cur.row():
                self.match_label.setText(f"{i + 1} / {n}")
                return
        self.match_label.setText(f"{n} match" + ("" if n == 1 else "es"))

    # ------------------------------------------------------------ chrome
    def _update_chip_text(self) -> None:
        counts = np.zeros(len(CATEGORIES), dtype=np.int64)
        for s in self._sources:
            regions = ["run"] + (["pre"] if self.pre_button.isChecked() else []) \
                + (["post"] if self.post_button.isChecked() else [])
            for name in regions:
                a, b = s.regions.get(name, (0, 0))
                if b > a:
                    counts += np.bincount(s.lines.cat[a:b], minlength=len(CATEGORIES))
        has = bool(self._sources)
        for k, b in self.chips.items():
            n = int(counts[CAT_INDEX[k]])
            b.setText(f"{CATEGORIES[CAT_INDEX[k]].label} {n:,}" if has else
                      CATEGORIES[CAT_INDEX[k]].label)
        tele = 0
        for k, a in self.telemetry_actions.items():
            n = int(counts[CAT_INDEX[k]])
            a.setText(f"{CATEGORIES[CAT_INDEX[k]].label}  ({n:,})" if has else
                      CATEGORIES[CAT_INDEX[k]].label)
            tele += a.isChecked()
        on = sum(a.isChecked() for a in self.chips.values())
        text = f"Categories {on}/{len(self.chips)}"
        if tele:
            text += f" +{tele} telemetry"
        self.categories_button.setText(text)

    def _fill_runs_menu(self) -> None:
        self.runs_menu.clear()
        for run in self._runs:
            a = QAction(dot_icon(self.ctx.selection.hex(run.key), 12), run.short_name(), self)
            a.setCheckable(True)
            a.setChecked(run.key not in self._hidden_runs)
            a.toggled.connect(self._guard(lambda on, key=run.key: self._run_toggled(key, on)))
            self.runs_menu.addAction(a)
        self.top_bar.set_wanted(self.runs_button, len(self._runs) > 1)
        self._update_runs_button()

    def _run_toggled(self, key, on: bool) -> None:
        if on:
            self._hidden_runs.discard(key)
        else:
            self._hidden_runs.add(key)
        self._update_runs_button()
        self._rebuild_timer.start()

    def _update_runs_button(self) -> None:
        n = len(self._runs)
        hidden = len(self._hidden_runs)
        self.runs_button.setText(f"Runs {n - hidden}/{n}" if hidden else "Runs")

    def _update_summary(self) -> None:
        if not self._runs:
            self.label.setText("Select runs in the Library to read their log lines.")
            return
        if len(self._runs) <= 3:
            names = ", ".join(r.short_name() for r in self._runs)
        else:
            names = f"{len(self._runs)} runs"
        reading = [n for n in self._requested]
        if reading and not self._lines:
            self.label.setText(f"{names}: reading {', '.join(Path(n).stem for n in reading)}…")
            return
        rows = self.model.rows
        text = f"{names}: {len(rows):,} rows, {rows.lines_shown:,} of {rows.total_lines:,} lines"
        if reading:
            text += f" (reading {len(reading)} more…)"
        if self._failed:
            text += f"; could not read {', '.join(self._failed)}"
        self.label.setText(text)
        self.label.setToolTip("\n".join(f"{r.log_path}  {r.key.label}" for r in self._runs))

    # ------------------------------------------------------------ copy, neighbours
    def selected_rows(self) -> list[int]:
        rows = sorted({i.row() for i in self.view.selectionModel().selectedRows()})
        if not rows and self.view.currentIndex().isValid():
            rows = [self.view.currentIndex().row()]
        return rows

    def row_as_text(self, row: int) -> str:
        m = self.model
        s = m.source_of(row)
        return "\t".join((f"{float(m.rows.time[row]):.3f}", s.tag,
                          LEVEL_SHORT[LEVELS[m.level_of(row)]],
                          CATEGORIES[m.cat_of(row)].label, m.message(row)))

    def row_raw_lines(self, row: int) -> list[str]:
        m = self.model
        s = m.source_of(row)
        e = int(m.rows.entry[row])
        out = [s.lines.raw(e)]
        if m.cat_of(row) == CAT_INDEX["action"]:
            out += [s.lines.raw(e + 1 + j) for j in range(s.lines.action_count(e))]
        return out

    def copy_rows(self, raw: bool = False) -> str:
        rows = self.selected_rows()
        if not rows:
            return ""
        if raw:
            text = "\n".join(line for r in rows for line in self.row_raw_lines(r))
        else:
            text = "\n".join(self.row_as_text(r) for r in rows)
        QApplication.clipboard().setText(text)
        self.ctx.status(f"Copied {len(rows)} row{'s' if len(rows) != 1 else ''}", 2000)
        return text

    def neighbours_text(self, row: int, around: int = NEIGHBOURS) -> tuple[str, int]:
        """The unfiltered raw lines around a row's line, and the target's line index."""
        m = self.model
        s = m.source_of(row)
        e = int(m.rows.entry[row])
        a = max(0, e - around)
        b = min(len(s.lines), e + around + 1)
        lines = [s.lines.raw(i, original_action=True) for i in range(a, b)]
        return "\n".join(lines), e - a

    def show_neighbours(self, row: int) -> QDialog | None:
        if not 0 <= row < len(self.model.rows):
            return None
        s = self.model.source_of(row)
        text, target = self.neighbours_text(row)
        dlg = QDialog(self)
        dlg.setWindowTitle(f"{s.key.log} {s.key.label}: raw lines at "
                           f"t = {float(self.model.rows.time[row]):.3f} s")
        dlg.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        lay = QVBoxLayout(dlg)
        note = QLabel(f"{NEIGHBOURS} lines either side, unfiltered. The highlighted line is the row.")
        note.setStyleSheet(f"color: {self.colors['muted']};")
        lay.addWidget(note)
        edit = QPlainTextEdit()
        edit.setReadOnly(True)
        edit.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        edit.setFont(QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont))
        edit.setPlainText(text)
        block = edit.document().findBlockByNumber(target)
        cursor = QTextCursor(block)
        sel = QTextEdit.ExtraSelection()
        fmt = QTextCharFormat()
        fmt.setBackground(QColor(self.colors["cursor"]))
        fmt.setProperty(QTextCharFormat.Property.FullWidthSelection, True)
        sel.format = fmt
        sel.cursor = cursor
        edit.setExtraSelections([sel])
        edit.setTextCursor(cursor)
        lay.addWidget(edit, 1)
        dlg.resize(min(1100, self.window().width() - 80) if self.window() else 1000, 560)
        dlg.show()
        edit.centerCursor()
        self._dialogs = [d for d in self._dialogs if d.isVisible()] + [dlg]
        return dlg

    def _context_menu(self, pos) -> None:
        index = self.view.indexAt(pos)
        menu = QMenu(self)
        menu.addAction(self.copy_action)
        menu.addAction(self.raw_action)
        if index.isValid():
            row = index.row()
            around = menu.addAction("Show raw lines around")
            around.triggered.connect(self._guard(lambda *_: self.show_neighbours(row)))
            menu.addSeparator()
            cat = CATEGORIES[self.model.cat_of(row)]
            hide = menu.addAction(f"Hide {cat.label}")
            hide.triggered.connect(self._guard(lambda *_: self.set_category_visible(cat.key, False)))
            if len(self._runs) > 1:
                key = self.model.source_of(row).key
                only = menu.addAction(f"Only {self.model.source_of(row).tag}")
                only.triggered.connect(self._guard(lambda *_: self._only_run(key)))
        menu.exec(self.view.viewport().mapToGlobal(pos))

    def _only_run(self, key) -> None:
        self._hidden_runs = {r.key for r in self._runs if r.key != key}
        self._fill_runs_menu()
        self._rebuild_timer.start()

    def closeEvent(self, event):
        for d in self._dialogs:
            d.close()
        super().closeEvent(event)


