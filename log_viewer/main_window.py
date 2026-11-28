"""The main window: field in the centre, Library left, Lanes bottom, Run panel right,
the extension docks (Events, Findings, Notes), and the Import from Card action.

The window owns the wiring and nothing else: views draw, ``ViewerContext`` holds the
state, and the extension modules are found through ``panels.panel_classes()``,
``lanes.LANE_MODULES`` and ``card_import``, so extending the viewer never means
editing this file.
"""

from __future__ import annotations

import logging
import time

from PyQt6.QtCore import QByteArray, Qt, QTimer
from PyQt6.QtGui import QAction, QIcon, QKeySequence
from PyQt6.QtWidgets import (
    QApplication,
    QDockWidget,
    QLabel,
    QMainWindow,
    QProgressBar,
    QToolBar,
    QVBoxLayout,
    QWidget,
)

from . import card_import, lanes, planner_bridge, view_state
from .context import ViewerContext
from .log_index import HeadScanner, IndexBuilder, LogIndex, MetricsFiller, RunKey
from .panels import panel_classes
from .panels.base import ViewerPanel, connect_panel
from .timeline import SPEEDS
from .widgets.field_view import FieldView
from .widgets.lanes_view import LanesView
from .widgets.library import LibraryWidget
from .widgets.run_panel import RunPanel
from .widgets.style import fit_all_combo_popups
from .widgets.transport import TransportBar

logger = logging.getLogger(__name__)

#: Bump when default dock sizes change: a saved layout of an older version is ignored
#: once, so everyone gets the new defaults
LAYOUT_VERSION = 2
#: QSettings key of the shown lanes (renamed when the default lanes changed)
LANES_KEY = "lanes/visible_v2"
#: Head scans done before the window shows; the rest go to HeadScanner. Locally every
#: log fits (1,460 in 0.04 s); over \\wsl.localhost this is ~100 of them.
HEAD_BUDGET_S = 0.3
#: Default dock sizes (px): wide enough for the Run panel's labels and three runs
DEFAULT_LIBRARY_W = 380
DEFAULT_RUN_W = 480
DEFAULT_LANES_H = 320
AREAS = {
    "left": Qt.DockWidgetArea.LeftDockWidgetArea,
    "right": Qt.DockWidgetArea.RightDockWidgetArea,
    "bottom": Qt.DockWidgetArea.BottomDockWidgetArea,
    "top": Qt.DockWidgetArea.TopDockWidgetArea,
}


def guarded(fn):
    """Wrap a Qt slot so an exception is logged instead of killing the app."""

    def call(*args):
        try:
            return fn(*args)
        except Exception:
            logger.exception("Handler %s failed", getattr(fn, "__name__", fn))
    call.__name__ = getattr(fn, "__name__", "slot")
    return call


class MainWindow(QMainWindow):
    def __init__(self, ctx: ViewerContext | None = None, start_index: bool = True,
                 restore: bool = True):
        super().__init__()
        theme = planner_bridge.theme
        self.ctx = ctx or ViewerContext(LogIndex())
        self.ctx._refresh = self.rescan
        self.ctx.setParent(self)
        self.setWindowTitle("Log Viewer · 1069A After Hours")
        self.setWindowIcon(QIcon(str(planner_bridge.icon_path())))
        self.resize(1680, 1020)
        self.setDockOptions(QMainWindow.DockOption.AnimatedDocks
                            | QMainWindow.DockOption.AllowTabbedDocks
                            | QMainWindow.DockOption.AllowNestedDocks)
        self.setCorner(Qt.Corner.BottomLeftCorner, Qt.DockWidgetArea.LeftDockWidgetArea)
        self.setCorner(Qt.Corner.BottomRightCorner, Qt.DockWidgetArea.RightDockWidgetArea)

        # Centre: field + playback bar
        central = QWidget()
        cl = QVBoxLayout(central)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.setSpacing(0)
        self.field = FieldView(self.ctx)
        self.transport = TransportBar(self.ctx.timeline)
        cl.addWidget(self.field, 1)
        cl.addWidget(self.transport)
        self.setCentralWidget(central)

        # Docks
        self.library = LibraryWidget(self.ctx)
        self.lanes = LanesView(self.ctx)
        self.run_panel = RunPanel(self.ctx)
        self.docks: dict[str, QDockWidget] = {}
        self._dock("library", "Library", self.library, "left")
        self._dock("lanes", "Lanes", self.lanes, "bottom")
        self._dock("run", "Run", self.run_panel, "right")
        self.panels: dict[str, ViewerPanel] = {}
        for cls in panel_classes():
            try:
                panel = cls(self.ctx)
            except Exception:
                logger.exception("Could not build panel %s", cls.__name__)
                continue
            self.panels[cls.DOCK_ID] = panel
            self._dock(cls.DOCK_ID, cls.TITLE, panel, cls.AREA)
            connect_panel(panel, self.ctx)
        self._default_tabs()

        # Status bar
        self.progress = QProgressBar()
        self.progress.setMaximumWidth(220)
        self.progress.setMaximumHeight(14)
        self.progress.setTextVisible(False)
        self.progress.hide()
        # The pointer's field position, bottom left, as the planner shows it
        # (gui_manager._create_status_bar): a normal status-bar widget, so a timed
        # message covers it only while it shows
        self.coords_label = QLabel()
        self.coords_label.setObjectName("coords_label")
        self.coords_label.setToolTip("Field position under the mouse, inches from the field "
                                     "centre (log frame: +y up the screen, the planner's −y)")
        self.coords_label.setMinimumWidth(
            self.coords_label.fontMetrics().horizontalAdvance("x -000.00   y -000.00 in") + 8)
        self.statusBar().addWidget(self.coords_label)
        self.field.coords_changed.connect(guarded(self.coords_label.setText))
        self.index_label = QLabel()
        self.index_label.setStyleSheet(f"color: {theme.MUTED};")
        self.statusBar().addPermanentWidget(self.index_label)
        self.statusBar().addPermanentWidget(self.progress)

        self._build_actions()

        # Wiring
        sel, tl = self.ctx.selection, self.ctx.timeline
        # Runs arrive one log at a time; redraw once per burst, not once per log
        self._runs_timer = QTimer(self)
        self._runs_timer.setSingleShot(True)
        self._runs_timer.setInterval(15)
        self._runs_timer.timeout.connect(guarded(lambda: self._on_runs_changed(sel.runs())))
        sel.runs_changed.connect(lambda _runs: self._runs_timer.start())
        sel.loading_changed.connect(guarded(self._on_loading))
        sel.load_failed.connect(guarded(self._on_load_failed))
        tl.changed.connect(guarded(self._on_cursor))
        self.ctx.status_message.connect(guarded(lambda m, ms: self.statusBar().showMessage(m, ms)))
        # Only the shown lanes' prepare hooks run as a run loads (the Lanes dock
        # prepares the loaded runs when a lane that needs one is turned on)
        self.ctx.loader.prepare_hooks.append(
            lambda run: lanes.prepare_lanes(run, self.lanes.shown_ids_snapshot))

        self.builder = IndexBuilder(self.ctx.index, parent=self)
        self.builder.updated.connect(guarded(self._on_index_batch))
        self.builder.progress.connect(guarded(self._on_index_progress))
        self.builder.finished.connect(guarded(self._on_index_finished))
        self._rebuild_timer = QTimer(self)
        self._rebuild_timer.setSingleShot(True)
        self._rebuild_timer.setInterval(400)
        self._rebuild_timer.timeout.connect(guarded(self.library.rebuild))
        self._save_index_timer = QTimer(self)
        self._save_index_timer.setSingleShot(True)
        self._save_index_timer.setInterval(2000)
        self._save_index_timer.timeout.connect(guarded(self.ctx.index.save))

        # Max xt for every run, after the index passes (low priority, newest first)
        self.xt_filler = MetricsFiller(self.ctx.index, parent=self)
        self.xt_filler.updated.connect(guarded(self._on_xt_batch))
        self.xt_filler.finished.connect(guarded(self._on_xt_finished))
        self.heads = HeadScanner(self.ctx.index, parent=self)
        self.heads.updated.connect(guarded(self._on_index_batch))
        self.heads.progress.connect(guarded(self._on_head_progress))
        self.heads.finished.connect(guarded(self._on_heads_finished))

        self.timings: dict[str, float] = {}
        t0 = time.perf_counter()
        self.ctx.index.refresh(head_budget_s=HEAD_BUDGET_S)
        self.timings["index_refresh_s"] = time.perf_counter() - t0
        s = self.ctx.index.stats
        logger.info("Index of %s: %d logs (%d cached, %d new or changed, %d heads left for "
                    "the background) in %.2f s", self.ctx.index.folder, len(self.ctx.index.entries),
                    s["cached"], s["scanned"], len(self.ctx.index.heads_pending),
                    self.timings["index_refresh_s"])
        t0 = time.perf_counter()
        self.library.rebuild()
        self.timings["library_build_s"] = time.perf_counter() - t0
        self._update_index_label()
        self._default_sizes_pending = True
        self._loading_message = ""
        fit_all_combo_popups(self)
        if restore:
            self.restore_view_state()
        self._start_index = start_index
        if start_index:
            QTimer.singleShot(0, guarded(self.start_index_pass))

    # ---- construction
    def _dock(self, dock_id, title, widget, area) -> QDockWidget:
        dock = QDockWidget(title, self)
        dock.setObjectName(f"dock_{dock_id}")
        dock.setWidget(widget)
        dock.setFeatures(QDockWidget.DockWidgetFeature.DockWidgetMovable
                         | QDockWidget.DockWidgetFeature.DockWidgetFloatable
                         | QDockWidget.DockWidgetFeature.DockWidgetClosable)
        self.addDockWidget(AREAS.get(area, Qt.DockWidgetArea.RightDockWidgetArea), dock)
        self.docks[dock_id] = dock
        return dock

    def _default_tabs(self) -> None:
        """Extension docks start as tabs behind the built-in dock of their area."""
        built_in = {"left": "library", "right": "run", "bottom": "lanes"}
        for dock_id, panel in self.panels.items():
            host = built_in.get(type(panel).AREA)
            if host:
                self.tabifyDockWidget(self.docks[host], self.docks[dock_id])
        for host in built_in.values():
            self.docks[host].raise_()

    def _build_actions(self) -> None:
        """Menus and shortcuts. The bindings follow the path planner's wherever the
        same action exists (``gui_manager._create_view_menu``, the Motion panel's
        keys), so muscle memory carries over; the README lists them."""
        win = Qt.ShortcutContext.WindowShortcut
        mb = self.menuBar()
        file_menu = mb.addMenu("&File")
        self.rescan_action = QAction("Rescan Logs", self)
        self.rescan_action.setShortcut(QKeySequence("F5"))
        self.rescan_action.triggered.connect(guarded(lambda *_: self.rescan()))
        self.import_action = QAction(card_import.ACTION_TEXT, self)
        self.import_action.setShortcut(QKeySequence("Ctrl+I"))
        self.import_action.setToolTip(card_import.ACTION_TIP)
        self.import_action.setStatusTip(card_import.ACTION_TIP)
        self.import_action.triggered.connect(guarded(lambda *_: self.import_from_card()))
        self.find_action = QAction("Find Run…", self)
        self.find_action.setShortcuts([QKeySequence("Ctrl+O"), QKeySequence("Ctrl+F")])
        self.find_action.setToolTip("Search the Library (Ctrl+F searches the Events dock "
                                    "when it has focus)")
        self.find_action.triggered.connect(guarded(lambda *_: self.find()))
        clear_action = QAction("Clear Run Cache", self)
        clear_action.triggered.connect(guarded(lambda *_: self._clear_run_cache()))
        quit_action = QAction("Quit", self)
        # Spelled out: StandardKey.Quit has no binding on Windows (or offscreen)
        quit_action.setShortcut(QKeySequence("Ctrl+Q"))
        quit_action.triggered.connect(self.close)
        for a in (self.find_action, self.rescan_action, self.import_action):
            file_menu.addAction(a)
        file_menu.addSeparator()
        file_menu.addAction(clear_action)
        file_menu.addSeparator()
        file_menu.addAction(quit_action)
        file_menu.aboutToShow.connect(guarded(self._refresh_import_enabled))

        view_menu = mb.addMenu("&View")
        # Ctrl+1..3 as the planner's docks (Routes, Control Panel, Motion Graphs),
        # then the viewer's own
        order = ["library", "run", "lanes", "events", "findings", "notes"]
        order += [d for d in self.docks if d not in order]
        self.dock_actions: dict[str, QAction] = {}
        for i, dock_id in enumerate(order):
            dock = self.docks.get(dock_id)
            if dock is None:
                continue
            act = dock.toggleViewAction()
            if i < 9:
                act.setShortcut(QKeySequence(f"Ctrl+{i + 1}"))
                act.setShortcutContext(win)
            self.dock_actions[dock_id] = act
            view_menu.addAction(act)
            self.addAction(act)
        view_menu.addSeparator()
        self.robot_action = QAction("Robot Preview", self)
        self.robot_action.setCheckable(True)
        self.robot_action.setChecked(True)
        self.robot_action.setShortcut(QKeySequence("Ctrl+R"))
        self.robot_action.setToolTip("The robot at the cursor on the field (always shown "
                                     "while playing)")
        self.robot_action.toggled.connect(guarded(self.field.set_robot_visible))
        view_menu.addAction(self.robot_action)
        # the same action as a button in the Lanes toolbar, as the planner's Motion dock
        self.lanes.add_robot_toggle(self.robot_action)
        self.fit_field_action = QAction("Fit Field to Window", self)
        self.fit_field_action.setShortcut(QKeySequence("Ctrl+0"))
        self.fit_field_action.triggered.connect(guarded(lambda *_: self.field.fit_field()))
        self.fit_runs_action = QAction("Fit to Runs", self)
        self.fit_runs_action.setShortcuts([QKeySequence("Ctrl+9"), QKeySequence("Z")])
        self.fit_runs_action.triggered.connect(guarded(lambda *_: self.field.fit_runs()))
        zoom_in = QAction("Zoom In", self)
        zoom_in.setShortcuts([QKeySequence("Ctrl+="), QKeySequence("Ctrl++")])
        zoom_in.triggered.connect(guarded(lambda *_: self.field.zoom(1.3)))
        zoom_out = QAction("Zoom Out", self)
        zoom_out.setShortcut(QKeySequence("Ctrl+-"))
        zoom_out.triggered.connect(guarded(lambda *_: self.field.zoom(1 / 1.3)))
        for a in (self.fit_field_action, self.fit_runs_action, zoom_in, zoom_out):
            view_menu.addAction(a)
        view_menu.addSeparator()
        reset = QAction("Reset Layout", self)
        reset.triggered.connect(guarded(lambda *_: self.reset_layout()))
        view_menu.addAction(reset)

        play_menu = mb.addMenu("&Playback")
        tl = self.ctx.timeline
        self.play_action = QAction("Play / Pause", self)
        self.play_action.setShortcut(QKeySequence("Ctrl+Space"))
        self.play_action.triggered.connect(guarded(lambda *_: tl.toggle()))
        play_menu.addAction(self.play_action)
        for a in (self.rescan_action, self.import_action, self.find_action, quit_action,
                  self.robot_action, self.fit_field_action, self.fit_runs_action, zoom_in,
                  zoom_out, self.play_action):
            a.setShortcutContext(win)
            self.addAction(a)  # active even while the menu bar is the planner's title bar
        # Keys for the cursor while the field or the lanes have focus (never stealing
        # arrows from the Library tree, the tables or a text box): the Motion panel's
        tick = 0.01  # one control tick
        view_keys = (
            ("Play / Pause", "Space", lambda: tl.toggle(), False),
            ("Back to Start", "Home", lambda: tl.restart(), True),
            ("Go to End", "End", lambda: tl.set_time(tl.duration), True),
            ("Step Back One Tick", "Left", lambda: tl.step(-tick), True),
            ("Step Forward One Tick", "Right", lambda: tl.step(tick), True),
            ("Step Back Ten Ticks", "Shift+Left", lambda: tl.step(-10 * tick), True),
            ("Step Forward Ten Ticks", "Shift+Right", lambda: tl.step(10 * tick), True),
            ("Clear Hover", "Esc", lambda: self._clear_hover(), False),
        )
        play_menu.addSeparator()
        self.view_key_actions: dict[str, QAction] = {}
        for text, key, fn, in_menu in view_keys:
            a = QAction(text, self)
            a.setShortcut(QKeySequence(key))
            a.setShortcutContext(Qt.ShortcutContext.WidgetWithChildrenShortcut)
            a.triggered.connect(guarded(lambda *_, fn=fn: fn()))
            self.field.addAction(a)
            self.lanes.addAction(a)
            if in_menu:
                play_menu.addAction(a)
            self.view_key_actions[key] = a
        play_menu.addSeparator()
        speed_menu = play_menu.addMenu("Speed")
        for s in SPEEDS:
            act = QAction(f"{s:g}x", self)
            act.triggered.connect(guarded(lambda *_, s=s: tl.set_speed(s)))
            speed_menu.addAction(act)
        for w in (self.field.plot, self.lanes.chart):
            w.setFocusPolicy(Qt.FocusPolicy.ClickFocus)

        tb = QToolBar("Main")
        tb.setObjectName("toolbar_main")
        tb.setMovable(False)
        tb.addAction(self.rescan_action)
        tb.addAction(self.import_action)
        self.addToolBar(Qt.ToolBarArea.TopToolBarArea, tb)
        self.toolbar = tb
        self._refresh_import_enabled()
        # The card comes and goes while the window is open: a few stats every 2 s
        self._card_timer = QTimer(self)
        self._card_timer.setInterval(2000)
        self._card_timer.timeout.connect(guarded(self._refresh_import_enabled))
        self._card_timer.start()

    def find(self) -> None:
        """Ctrl+O / Ctrl+F: the Library's search, or the Events search when focus is
        in the Events dock."""
        events = self.panels.get("events")
        focus = QApplication.focusWidget()
        if (events is not None and focus is not None and hasattr(events, "focus_search")
                and (focus is events or events.isAncestorOf(focus))):
            events.focus_search()
            return
        dock = self.docks["library"]
        dock.show()
        dock.raise_()
        self.library.search.setFocus()
        self.library.search.selectAll()

    def _clear_hover(self) -> None:
        self.lanes.clear_hover()
        self.coords_label.setText("")
        focus = QApplication.focusWidget()
        if focus is not None:
            focus.clearFocus()

    # ---- title bar (planner's frame under WSLg)
    def menuBar(self):
        bar = getattr(self, "title_bar", None)
        return bar.menu_bar if bar is not None else super().menuBar()

    def paintEvent(self, event):
        super().paintEvent(event)
        try:
            planner_bridge.title_bar.paint_border(self)
        except Exception:
            logger.exception("Border paint failed")

    # ---- index
    def start_index_pass(self) -> None:
        """Background indexing: heads the refresh left over first (routes for the
        tree), then the detail tier (runs)."""
        if self.heads.running:
            return  # _on_heads_finished starts the detail pass
        if self.ctx.index.heads_pending:
            self.progress.setRange(0, len(self.ctx.index.heads_pending))
            self.progress.setValue(0)
            self.progress.show()
            self._heads_started = time.perf_counter()
            self.heads.start()
            return
        pending = self.ctx.index.pending()
        if not pending:
            self.start_metrics_pass()
            return
        self.progress.setRange(0, len(pending))
        self.progress.setValue(0)
        self.progress.show()
        self._index_started = time.perf_counter()
        self.builder.start(pending)

    def _on_head_progress(self, done, total) -> None:
        self.progress.setRange(0, max(total, 1))
        self.progress.setValue(done)
        self.index_label.setText(f"Reading logs {done}/{total}")

    def _on_heads_finished(self) -> None:
        started = getattr(self, "_heads_started", None)
        if started is not None:
            self.timings["index_heads_s"] = time.perf_counter() - started
            logger.info("Read %d log heads in the background in %.2f s",
                        self.heads._total, self.timings["index_heads_s"])
        self._rebuild_timer.stop()
        self.library.rebuild()
        self._update_index_label()
        self.start_index_pass()

    def _on_index_batch(self, names) -> None:
        if not self._rebuild_timer.isActive():
            self._rebuild_timer.start()

    def _on_index_progress(self, done, total) -> None:
        self.progress.setRange(0, max(total, 1))
        self.progress.setValue(done)
        self.index_label.setText(f"Scanning logs {done}/{total}")

    def _on_index_finished(self) -> None:
        self.progress.hide()
        started = getattr(self, "_index_started", None)
        if started is not None:
            self.timings["index_detail_s"] = time.perf_counter() - started
            logger.info("Scanned %d logs' runs in the background in %.2f s",
                        self.builder._total, self.timings["index_detail_s"])
            self._index_started = None
        self._rebuild_timer.stop()
        self.library.rebuild()
        self._update_index_label()
        self.ctx.index_changed.emit(list(self.ctx.index.entries))
        self.start_metrics_pass()

    # ---- Max xt (background)
    def start_metrics_pass(self) -> None:
        if getattr(self, "_start_index", True) and not self.xt_filler.running:
            self.xt_filler.start()

    def _on_xt_batch(self, keys) -> None:
        self.library.update_metrics(keys)
        self._save_index_timer.start()

    def _on_xt_finished(self) -> None:
        self.ctx.index.save()
        self.timings["max_xt_s"] = self.xt_filler.timings.get("total_s", 0.0)

    def _update_index_label(self) -> None:
        idx = self.ctx.index
        n = len(idx.entries)
        runs = sum(1 for _e, r in idx.iter_runs() if r.analyzable)
        self.index_label.setText(f"{n} logs · {runs} runs")

    def rescan(self) -> None:
        """Re-read the log folder (new or changed logs), then scan their detail."""
        if self.heads.running:
            self.heads.stop()
        self.ctx.index.refresh(head_budget_s=HEAD_BUDGET_S)
        self.library.rebuild()
        self._update_index_label()
        self.ctx.index_changed.emit(list(self.ctx.index.entries))
        self.start_index_pass()
        s = self.ctx.index.stats
        self.statusBar().showMessage(
            f"Rescanned: {s['scanned']} new or changed, {s['dropped']} gone", 5000)

    def import_from_card(self) -> None:
        card_import.run_import(self.ctx, self)

    def _refresh_import_enabled(self) -> None:
        try:
            self.import_action.setEnabled(bool(card_import.card_available()))
        except Exception:
            logger.exception("card_available failed")
            self.import_action.setEnabled(True)

    def _clear_run_cache(self) -> None:
        self.ctx.run_cache.clear()
        self.statusBar().showMessage("Run cache cleared", 4000)

    # ---- selection and cursor
    def _on_runs_changed(self, runs) -> None:
        self.field.set_runs(runs)
        self.lanes.set_runs(runs)
        self.run_panel.set_runs(runs)
        # Facts known only after a full parse go back into the index (Max xt badge)
        changed = []
        for r in runs:
            v = r.metrics.get("cross_max")
            if v is not None and v == v and self.ctx.index.set_run_metrics(r.key, max_cross=float(v)):
                changed.append(r.key)
        if changed:
            self.library.update_metrics(changed)
            self._save_index_timer.start()

    def _on_cursor(self, t: float) -> None:
        self.field.on_cursor(t)
        self.lanes.on_cursor(t)
        self.run_panel.on_cursor(t)

    def _on_loading(self, n: int) -> None:
        # Only ever clear our own "Loading" message: an import's "Imported N boots"
        # (shown just before the import selects its newest run) must stay
        bar = self.statusBar()
        if n:
            self._loading_message = f"Loading {n} run{'s' if n > 1 else ''}…"
            if not bar.currentMessage() or bar.currentMessage().startswith("Loading "):
                bar.showMessage(self._loading_message)
        else:
            if bar.currentMessage() == self._loading_message:
                bar.clearMessage()
            self._loading_message = ""

    def _on_load_failed(self, keys, message) -> None:
        self.statusBar().showMessage(f"Could not load {', '.join(map(str, keys))}: {message}", 10000)

    # ---- layout persistence
    def _apply_default_sizes(self) -> None:
        # A small window (a 1280 px laptop) gives the field its share first
        w = self.width()
        lib_w = int(min(DEFAULT_LIBRARY_W, max(260, w * 0.21)))
        run_w = int(min(DEFAULT_RUN_W, max(self.run_panel.minimumSizeHint().width(), w * 0.3)))
        self.resizeDocks([self.docks["library"], self.docks["run"]], [lib_w, run_w],
                         Qt.Orientation.Horizontal)
        # Tall enough for the three default lanes at their minimum height, a third of
        # the window on a tall one
        lanes_h = int(max(DEFAULT_LANES_H, min(DEFAULT_LANES_H + 40, self.height() * 0.33)))
        self.resizeDocks([self.docks["lanes"]], [lanes_h], Qt.Orientation.Vertical)

    def showEvent(self, event):
        super().showEvent(event)
        if self._default_sizes_pending:
            self._default_sizes_pending = False
            if not getattr(self, "_restored_layout", False):
                QTimer.singleShot(0, guarded(self._apply_default_sizes))

    def reset_layout(self) -> None:
        for dock_id, dock in self.docks.items():
            dock.setFloating(False)
            dock.show()
            area = {"library": "left", "lanes": "bottom", "run": "right"}.get(dock_id)
            if area is None:
                area = type(self.panels[dock_id]).AREA if dock_id in self.panels else "right"
            self.addDockWidget(AREAS[area], dock)
        self._default_tabs()
        self._apply_default_sizes()

    def save_view_state(self) -> None:
        s = view_state.store()
        s.setValue("window/geometry", self.saveGeometry())
        s.setValue("window/state", self.saveState(LAYOUT_VERSION))
        s.setValue(LANES_KEY, ",".join(self.lanes.visible_ids))
        s.setValue("lanes/band", self.lanes.show_band)
        fs = self.field.state()
        s.setValue("field/color", fs["color"])
        s.setValue("field/field", fs["field"])
        s.setValue("field/markers", fs["markers"])
        s.setValue("field/robot", self.robot_action.isChecked())
        for k, v in self.library.filter_state().items():
            s.setValue(f"library/{k}", v)
        s.setValue("library/expanded", "\n".join(self.library.expanded_ids()))
        s.setValue("selection/runs", "\n".join(f"{k.log}|{k.label}" for k in self.ctx.selection.keys()))
        s.setValue("timeline/speed", self.ctx.timeline.speed)
        s.sync()

    def restore_view_state(self) -> None:
        s = view_state.store()
        geom = s.value("window/geometry")
        if isinstance(geom, QByteArray) and not geom.isEmpty():
            self.restoreGeometry(geom)
        state = s.value("window/state")
        if isinstance(state, QByteArray) and not state.isEmpty():
            self._restored_layout = self.restoreState(state, LAYOUT_VERSION)
        visible = s.value(LANES_KEY)
        if visible:
            self.lanes.set_visible_ids(view_state.as_list(visible))
        self.lanes.band_box.setChecked(view_state.as_bool(s.value("lanes/band"), True))
        self.robot_action.setChecked(view_state.as_bool(s.value("field/robot"), True))
        self.field.set_state({"color": s.value("field/color", "run"),
                              "field": s.value("field/field", "Auto"),
                              "markers": view_state.as_bool(s.value("field/markers"), True)})
        if s.value("library/completed") is not None:
            self.library.set_filter_state({
                "text": s.value("library/text", ""),
                "completed": view_state.as_bool(s.value("library/completed"), False),
                "problems": view_state.as_bool(s.value("library/problems"), False),
                "empty": view_state.as_bool(s.value("library/empty"), False),
                "dates": view_state.as_bool(s.value("library/dates"), False),
                "from": s.value("library/from", ""), "to": s.value("library/to", ""),
                "hide_excluded": view_state.as_bool(s.value("library/hide_excluded"), False),
                "tag": str(s.value("library/tag", "") or "")})
        expanded = s.value("library/expanded")
        if expanded:
            self.library.restore_expanded(str(expanded).split("\n"))
        speed = s.value("timeline/speed")
        try:
            if speed is not None:
                self.ctx.timeline.set_speed(float(speed))
        except (TypeError, ValueError):
            pass
        runs = s.value("selection/runs")
        if runs:
            keys = []
            for line in str(runs).split("\n"):
                if "|" in line:
                    log, label = line.rsplit("|", 1)
                    if log in self.ctx.index.entries:
                        keys.append(RunKey(log, label))
            if keys:
                self.ctx.selection.set_keys(keys)

    def closeEvent(self, event):
        try:
            self.save_view_state()
        except Exception:
            logger.exception("Could not save the window layout")
        try:
            self.heads.stop()
            self.builder.stop()
            self.xt_filler.stop()
            self.lanes.shutdown()
            for panel in self.panels.values():  # their pools (Findings evaluates in one)
                stop = getattr(panel, "shutdown", None)
                if callable(stop):
                    stop()
            self.ctx.shutdown()
            if self._save_index_timer.isActive():
                self.ctx.index.save()
        except Exception:
            logger.exception("Shutdown failed")
        super().closeEvent(event)
