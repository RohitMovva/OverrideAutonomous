"""The second UI round: the play button really plays, Run panel rows never light up,
lanes colour per series for one run and per run for several, the planner-style lane
toggles, the status-bar coordinates, Fit actions in the View menu only, and no text
glyphs used as icons."""

from __future__ import annotations

import logging
import re
from collections import Counter

import pytest
from PyQt6.QtCore import QEvent, QPointF, Qt
from PyQt6.QtGui import QColor, QMouseEvent
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import (
    QAbstractButton,
    QApplication,
    QLabel,
    QToolButton,
    QTreeWidget,
)

from log_viewer.log_index import LogIndex, RunKey

from .conftest import SUITE, send_mouse, wait_until

KEYS = [RunKey(n, "s0r0") for n in SUITE]
#: text glyphs the app no longer uses as icons
GLYPHS = "✗✓★✎⊘◀▶●×"


@pytest.fixture
def window(qapp, log_folder, fresh_cache, caplog):
    from log_viewer.context import ViewerContext
    from log_viewer.main_window import MainWindow
    from log_viewer.widgets.style import apply_app_style

    apply_app_style(qapp)
    caplog.set_level(logging.ERROR)
    ctx = ViewerContext(LogIndex(log_folder))
    w = MainWindow(ctx)
    w.resize(1500, 950)
    w.show()
    wait_until(lambda: not ctx.index.pending() and not w.builder.running, timeout=60)
    wait_until(lambda: len(w.library._run_items) == 3)
    w._apply_default_sizes()
    QTest.qWait(50)
    yield w
    w.ctx.timeline.pause()
    w.close()
    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert not errors, [r.getMessage() for r in errors]


def _load(w, keys):
    w.ctx.selection.set_keys(keys)
    wait_until(lambda: len(w.ctx.runs()) == len(keys) and len(w.lanes.runs) == len(keys))


def click(widget, x=None, y=None):
    """A real left click: press and release with a proper global position (the
    release with no buttons held), as a mouse sends them."""
    if x is None:
        x, y = widget.width() / 2, widget.height() / 2
    local = QPointF(x, y)
    glob = QPointF(widget.mapToGlobal(local.toPoint()))
    left = Qt.MouseButton.LeftButton
    for kind, buttons in ((QEvent.Type.MouseButtonPress, left),
                          (QEvent.Type.MouseButtonRelease, Qt.MouseButton.NoButton)):
        QApplication.sendEvent(widget, QMouseEvent(kind, local, glob, left, buttons,
                                                   Qt.KeyboardModifier.NoModifier))


# ------------------------------------------------------------------ 1. play button

@pytest.mark.parametrize("n_runs", [1, 3])
def test_play_button_click_plays(window, n_runs):
    """A click on the transport's play button starts playback (it used to pass
    clicked's ``checked`` into toggle(), which raised inside the guard)."""
    w = window
    _load(w, KEYS[:n_runs])
    tl = w.ctx.timeline
    t = w.transport
    for start in (0.0, tl.duration / 2):
        tl.set_time(start)
        click(t.play_button)
        assert tl.playing
        assert t.play_button.icon().cacheKey() == t._icons["pause"].cacheKey()
        QTest.qWait(300)
        assert tl.time > start + 0.1
        click(t.play_button)
        assert not tl.playing
        assert t.play_button.icon().cacheKey() == t._icons["play"].cacheKey()
    # at the end, play starts again from 0
    tl.set_time(tl.duration)
    click(t.play_button)
    QTest.qWait(200)
    assert tl.playing and 0.0 < tl.time < 1.0
    tl.pause()
    # the restart button and the Lanes toolbar's play button work the same way
    click(t.restart_button)
    assert tl.time == 0.0
    click(w.lanes.toolbar.play_button)
    QTest.qWait(200)
    assert tl.playing and tl.time > 0.05
    click(w.lanes.toolbar.play_button)
    assert not tl.playing


# ------------------------------------------------------------------ 2. Run panel rows

def _row_colour(img, y0, y1, x0, x1) -> QColor:
    """The commonest colour in a band of an image (the row's background)."""
    counts = Counter()
    for y in range(y0, y1):
        for x in range(x0, x1, 2):
            counts[img.pixelColor(x, y).rgb()] += 1
    return QColor.fromRgb(counts.most_common(1)[0][0])


def test_run_panel_rows_no_loud_highlight(window):
    from log_viewer.planner_bridge import theme

    w = window
    _load(w, KEYS)
    panel = w.run_panel
    rows = panel.section_rows[-1]  # Events and resets: "Run end" first
    panel.scroll.ensureWidgetVisible(rows)
    QTest.qWait(30)
    h = panel.row_h
    dpr = rows.devicePixelRatioF()

    def band(row):
        img = rows.grab().toImage()
        y0, y1 = int((row * h + 2) * dpr), int(((row + 1) * h - 2) * dpr)
        return _row_colour(img, y0, y1, int(2 * dpr), int(rows.width() * 0.3 * dpr))

    plain = band(0)
    send_mouse(rows, QEvent.Type.MouseMove, 30, h * 0.5)
    hovered = band(0)
    # a faint purple over the panel, never the green #b57bff1c read as ARGB
    assert hovered != plain
    assert hovered.green() < hovered.blue() and hovered.green() <= hovered.red() + 8
    bg = QColor(theme.BACKGROUND)
    assert abs(hovered.lightness() - bg.lightness()) < 25
    click(rows, 30, h * 0.5)
    send_mouse(rows, QEvent.Type.MouseMove, 30, h * 3.5)  # pointer to another row
    assert band(0) == plain  # nothing stays selected


def test_palette_highlight_is_the_theme(window):
    from log_viewer.planner_bridge import theme

    pal = QApplication.instance().palette()
    assert pal.color(pal.ColorRole.Highlight).name() == QColor(theme.SELECTION_SOLID).name()


# ------------------------------------------------------------------ 3. colours

def _lane(w, lane_id):
    return next(ld for ld in w.lanes.plots if ld.lane.id == lane_id)


def test_single_run_colours_per_series(window):
    from log_viewer import palette

    w = window
    _load(w, KEYS[:1])
    wheels = _lane(w, "wheels")
    by_name = {it.series.name: it for it in wheels.items}
    assert {"L", "R", "L sp", "R sp"} <= set(by_name)
    cyan, purple = QColor(palette.HUES["cyan"]), QColor(palette.HUES["purple"])
    assert by_name["L"].color.name() == cyan.name()
    assert by_name["R"].color.name() == purple.name()
    # the setpoint: its side's hue, dimmer, and a reference
    assert by_name["L sp"].ref and by_name["L sp"].color.name() not in (cyan.name(), purple.name())
    assert abs(by_name["L sp"].color.hslHue() - cyan.hslHue()) <= 6
    assert by_name["L sp"].color.lightness() < cyan.lightness()
    # each lane its own signature colour (cross pink, heading lilac)
    assert _lane(w, "cross").items[0].color.name() == QColor(palette.HUES["pink"]).name()
    assert _lane(w, "heading").items[0].color.name() == QColor(palette.HUES["lilac"]).name()
    # the pill colours each value as its series
    k = w.lanes.plots.index(wheels)
    parts = w.lanes.chart.readout_parts(k, 1.0)
    colours = {p[1].name() for p in parts[2:]}
    assert cyan.name() in colours and purple.name() in colours
    w.lanes.chart.repaint()


def test_several_runs_use_run_colours(window):
    w = window
    _load(w, KEYS)
    sel = w.ctx.selection
    cross = _lane(w, "cross")
    assert {it.color.name() for it in cross.items} == {sel.hex(k) for k in KEYS}
    wheels = _lane(w, "wheels")
    for it in wheels.items:  # a tone of the run colour: the run's hue
        run_c = QColor(sel.hex(it.run.key))
        assert abs(it.color.hslHue() - run_c.hslHue()) <= 6, it.series.name
    k = w.lanes.plots.index(cross)
    parts = w.lanes.chart.readout_parts(k, 1.0)
    dots = [p[2].name() for p in parts if len(p) > 2 and p[2] is not None]
    assert dots == [sel.hex(key) for key in KEYS]  # a dot per run, in its colour


# ------------------------------------------------------------------ 4. lane toggles

def test_lane_toggle_buttons(window):
    from log_viewer.main_window import LANES_KEY
    from log_viewer import view_state

    w = window
    w.resize(2400, 950)
    w.docks["lanes"].setFloating(True)
    w.docks["lanes"].resize(2200, 400)
    QTest.qWait(50)
    bar = w.lanes.toolbar
    bar.refit()
    buttons = {b.defaultAction(): b for b in bar.findChildren(QToolButton)
               if b.defaultAction() is not None}
    along = w.lanes.lane_actions["along"]
    assert along in buttons and buttons[along].isVisible()
    assert not along.isChecked() and "along" not in w.lanes.visible_ids
    click(buttons[along])
    assert along.isChecked() and buttons[along].isChecked()
    assert "along" in [ld.lane.id for ld in w.lanes.plots]
    # a subsystem group is a menu button listing its lanes; one turned on gets a
    # button of its own and the group shows the count
    lift = bar._group_buttons["Lift"]
    assert lift.isVisible() and lift.text() == "Lift"
    winch = w.lanes.lane_actions["lift_winch"]
    assert winch in lift.menu().actions() and not winch.icon().isNull()
    winch.trigger()
    assert "lift_winch" in w.lanes.visible_ids
    assert lift.text() == "Lift · 1"
    assert bar._lane_buttons["lift_winch"].isVisibleTo(bar)
    # the Robot Preview button is View > Robot Preview
    assert bar.robot_button.defaultAction() is w.robot_action
    on = w.robot_action.isChecked()
    click(bar.robot_button)
    assert w.robot_action.isChecked() != on
    w.robot_action.setChecked(True)
    # persisted
    w.save_view_state()
    saved = view_state.as_list(view_state.store().value(LANES_KEY))
    assert "along" in saved and "lift_winch" in saved
    # narrow: low-priority buttons move into More; shown lanes stay
    w.docks["lanes"].resize(520, 400)
    QTest.qWait(50)
    bar.refit()
    assert bar.more_button.isVisible() and bar.hidden_widgets
    # shown lanes are kept longest: every lane button still in the row is a shown lane
    in_row = [lid for lid, b in bar._lane_buttons.items() if b.isVisible()]
    assert in_row and all(lid in w.lanes.visible_ids for lid in in_row), in_row
    bar._fill_more()
    more = bar.more_menu.actions()
    hidden_actions = [b.defaultAction() for b in bar.hidden_widgets
                      if isinstance(b, QToolButton) and b.defaultAction() is not None]
    assert all(a in more for a in hidden_actions)
    # the toolbar never forces the dock wider than the window
    assert bar.minimumSizeHint().width() <= 200


def test_restored_lanes_check_their_toggles(window):
    w = window
    w.lanes.set_visible_ids(["heading", "speed"])
    assert w.lanes.lane_actions["speed"].isChecked()
    assert not w.lanes.lane_actions["cross"].isChecked()


# ------------------------------------------------------------------ 5. coordinates

def test_coordinates_in_status_bar(window):
    w = window
    _load(w, KEYS[:1])
    label = w.coords_label
    assert label.parent() is not None and w.statusBar().isAncestorOf(label)
    # bottom left, as the planner
    pos = label.mapTo(w, label.rect().topLeft())
    assert pos.x() < w.width() / 3 and pos.y() > w.height() * 0.9
    vb = w.field.vb
    scene = vb.mapViewToScene(QPointF(12.5, -30.25))
    w.field.plot.scene().sigMouseMoved.emit(scene)
    assert re.fullmatch(r"x +-?\d+\.\d\d   y +-?\d+\.\d\d in", label.text()), label.text()
    assert label.text() == "x   12.50   y  -30.25 in"
    # off the field: cleared; the field toolbar has no readout of its own
    w.field.plot.scene().sigMouseMoved.emit(QPointF(-5000, -5000))
    assert label.text() == ""
    assert not any(re.search(r"\bx .* in$", lb.text()) for lb in w.field.toolbar.findChildren(QLabel))
    # a timed message covers it only while it shows
    w.field.plot.scene().sigMouseMoved.emit(scene)
    w.statusBar().showMessage("hello", 50)
    QTest.qWait(150)
    assert label.isVisible()


# ------------------------------------------------------------------ 6. Fit actions

def test_fit_actions_in_view_menu_not_toolbar(window):
    w = window
    view = next(a.menu() for a in w.menuBar().actions() if a.text().replace("&", "") == "View")
    texts = {a.text(): a for a in view.actions()}
    assert texts["Fit Field to Window"].shortcut().toString() == "Ctrl+0"
    assert "Ctrl+9" in [s.toString() for s in texts["Fit to Runs"].shortcuts()]
    for b in w.field.toolbar.findChildren(QAbstractButton):
        assert "fit" not in b.text().lower(), b.text()
    assert not hasattr(w.field, "fit_runs_button")


# ------------------------------------------------------------------ 7. no glyphs

def test_no_text_glyphs_as_icons(window):
    w = window
    _load(w, KEYS)
    findings = w.panels["findings"]
    wait_until(lambda: not findings.checking(), timeout=60)
    texts = []
    for b in w.findChildren(QAbstractButton):
        texts.append(b.text())
    for lb in w.findChildren(QLabel):
        texts.append(lb.text())
    for tree in w.findChildren(QTreeWidget):
        def walk(item):
            for c in range(tree.columnCount()):
                texts.append(item.text(c))
            for i in range(item.childCount()):
                walk(item.child(i))
        for i in range(tree.topLevelItemCount()):
            walk(tree.topLevelItem(i))
    for i in range(w.library.tag_combo.count()):
        texts.append(w.library.tag_combo.itemText(i))
    bad = [t for t in texts if any(g in t for g in GLYPHS) or "&#9679;" in t or "&#9654;" in t]
    assert not bad, bad
    # failing Findings values: error red and bold
    from log_viewer.panels.findings import FAIL

    fails = []
    for i in range(findings.tree.topLevelItemCount()):
        g = findings.tree.topLevelItem(i)
        for j in range(g.childCount()):
            it = g.child(j)
            for c in range(1, 4):
                if it.foreground(c).color().name() == QColor(FAIL).name():
                    fails.append(it.font(c).bold())
    assert fails and all(fails)
