"""The UI polish pass: combo popups fit their text, the field and lanes zoom stay in
bounds, the lanes share the dock's height, runs end in one of three states, subsystem
lanes prepare lazily, state lanes and event ticks, the Notes panel closes cleanly, and
the keyboard shortcuts are unambiguous."""

from __future__ import annotations

import logging
import math

import numpy as np
import pytest
from PyQt6.QtCore import QEvent, Qt
from PyQt6.QtGui import QAction
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication, QComboBox

from log_viewer import index_scan
from log_viewer import lanes as registry
from log_viewer.lanes import Lane, Series
from log_viewer.log_index import LogIndex, RunKey

from .conftest import REAL_LOGS, SUITE, send_mouse, wait_until

KEYS = [RunKey(n, "s0r0") for n in SUITE]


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
    w.close()
    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert not errors, [r.getMessage() for r in errors]


def _load(w, keys):
    w.ctx.selection.set_keys(keys)
    wait_until(lambda: len(w.ctx.runs()) == len(keys) and len(w.lanes.runs) == len(keys))


# ------------------------------------------------------------------ combo popups

def _ink_right(view, row: int) -> int:
    """Rightmost column of text (light pixels) in a popup row, in viewport pixels."""
    img = view.viewport().grab().toImage()
    dpr = img.devicePixelRatio()
    rect = view.visualRect(view.model().index(row, 0))
    y0, y1 = int(rect.top() * dpr), int(rect.bottom() * dpr)
    for x in range(img.width() - 1, -1, -1):
        for y in range(max(y0, 0), min(y1, img.height() - 1) + 1):
            if img.pixelColor(x, y).lightness() > 170:
                return int(math.ceil(x / dpr))
    return 0


def test_combo_popups_fit_their_text(window):
    """Every combo box in the real window: each item's text, rendered in a popup far
    wider than it needs, ends inside the popup it really gets."""
    from log_viewer.widgets.style import popup_width_needed

    w = window
    combos = [c for c in w.findChildren(QComboBox) if c.count()]
    assert len(combos) >= 4  # colour-by, field, speed, tag (and Findings' grouping)
    for combo in combos:
        view = combo.view()
        view.setMinimumWidth(1200)
        combo.showPopup()
        QTest.qWait(30)
        ink = [_ink_right(view, r) for r in range(combo.count())
               if combo.itemText(r)]
        combo.hidePopup()
        view.setMinimumWidth(popup_width_needed(combo))
        combo.showPopup()
        QTest.qWait(30)
        width = view.viewport().width()
        combo.hidePopup()
        for r, right in enumerate(ink):
            assert right + 4 <= width, (combo.itemText(r), right, width)


# ------------------------------------------------------------------ field zoom

def test_clamp_view_rules():
    from log_viewer.widgets.field_view import FIELD_MARGIN, clamp_view

    field = 144.0
    full = field * (1 + 2 * FIELD_MARGIN)
    # zoomed out past the fit: back to the fit, centred
    out = clamp_view((-500, -300, 500, 300), (1000, 600), field)
    assert out is not None
    assert out[3] - out[1] == pytest.approx(full)  # the field's height fills the view
    assert (out[0] + out[2]) / 2 == pytest.approx(0) and (out[1] + out[3]) / 2 == pytest.approx(0)
    # zoomed in and panned past the right edge: pulled back to the edge
    out = clamp_view((60, -10, 100, 10), (400, 200), field)
    assert out[2] == pytest.approx(full / 2) and out[2] - out[0] == pytest.approx(40)
    # inside: untouched
    assert clamp_view((-10, -5, 10, 5), (400, 200), field) is None


def test_field_zoom_out_stops_at_whole_field(window):
    from log_viewer import planner_bridge

    w = window
    f = w.field
    for _ in range(12):
        f.zoom(1 / 1.3)
    (x0, x1), (y0, y1) = f.vb.viewRange()
    half = planner_bridge.FIELD_IMAGE_IN / 2 * 1.03
    # the view is no bigger than "whole field fits" in its tighter direction
    assert min(x1 - x0, y1 - y0) <= 2 * half
    f.zoom(4.0)
    f.vb.translateBy(x=500, y=500)
    QTest.qWait(10)
    (x0, x1), (y0, y1) = f.vb.viewRange()
    assert x1 <= half and y1 <= half and x0 >= -half and y0 >= -half


# ------------------------------------------------------------------ lanes

def test_lanes_time_clamp_and_min_span(window):
    from log_viewer.widgets.lanes_view import MIN_SPAN

    w = window
    _load(w, KEYS)
    ch = w.lanes.chart
    longest = max(r.duration for r in w.ctx.runs())
    assert ch.view == pytest.approx((0.0, longest))
    ch.set_view(-5.0, 50.0)
    assert ch.view == pytest.approx((0.0, longest))  # never past the data
    for _ in range(40):
        ch.zoom_at(ch.plot_left() + 100, 120)  # wheel in, about the pointer
    assert ch.view[1] - ch.view[0] == pytest.approx(MIN_SPAN)
    assert 0.0 <= ch.view[0] and ch.view[1] <= longest
    anchor = ch.t_of(ch.plot_left() + 100)
    ch.zoom_at(ch.plot_left() + 100, -120)  # out: the time under the pointer stays put
    assert ch.t_of(ch.plot_left() + 100) == pytest.approx(anchor, abs=1e-6)
    ch.pan_by_px(-10_000)
    assert ch.view[0] == pytest.approx(0.0)
    for _ in range(40):
        ch.zoom_at(ch.plot_left() + 100, -120)
    assert ch.view == pytest.approx((0.0, longest))
    ch.set_view(1.0, 1.5)
    send_mouse(ch, QEvent.Type.MouseButtonDblClick, ch.plot_left() + 20, 30, Qt.MouseButton.LeftButton)
    assert ch.view == pytest.approx((0.0, longest))


def test_lanes_refit_to_longest_run(window):
    from log_viewer.run_data import runs_from_log

    w = window
    _load(w, KEYS[:1])
    short = w.ctx.runs()[0]
    path = REAL_LOGS / "10242026-169.txt"
    if not path.exists():
        pytest.skip("10242026-169.txt not in tests/logs")
    long_run = runs_from_log(path)[0]
    w.lanes.set_runs([short])
    assert w.lanes.chart.view[1] == pytest.approx(short.duration)
    w.lanes.set_runs([short, long_run])  # a longer run arrives second
    assert w.lanes.chart.view == pytest.approx((0.0, long_run.duration))


def test_lanes_share_the_height(window):
    from log_viewer.widgets.lanes_view import MIN_LANE_H

    w = window
    _load(w, KEYS)
    lv = w.lanes
    assert [ld.lane.id for ld in lv.plots] == ["cross", "heading", "wheels"]
    rects = lv.chart.lane_rects()
    assert len({round(r.height(), 3) for r in rects}) == 1
    assert rects[0].height() >= MIN_LANE_H
    assert not lv.scroll.verticalScrollBar().isVisible()
    # far more lanes than fit: a scrollbar, and no lane under the minimum height
    lv.set_visible_ids([lane.id for lane in registry.all_lanes()
                        if lane.prepare is None][:12])
    QTest.qWait(50)
    assert lv.scroll.verticalScrollBar().isVisible()
    assert min(r.height() for r in lv.chart.lane_rects()) >= MIN_LANE_H - 0.5


def test_lazy_subsystem_prepare(window):
    w = window
    _load(w, KEYS[:1])
    run = w.ctx.runs()[0]
    assert "subsys" not in run.extras  # no subsystem lane shown: nothing parsed
    w.lanes.set_lane_visible("lift_winch", True)
    lane = next(ld for ld in w.lanes.plots if ld.lane.id == "lift_winch")
    assert lane.loading or "subsys" in run.extras
    assert w.lanes.wait_prepared()
    lane = next(ld for ld in w.lanes.plots if ld.lane.id == "lift_winch")
    assert "subsys" in run.extras and not lane.loading and lane.items


def test_state_lane_and_event_ticks(window):
    w = window
    _load(w, KEYS[:1])
    names = ("IDLE", "MOVING", "HOLDING")

    def series(run):
        t = run.t
        y = np.where(t < 1.0, 0.0, np.where(t < 2.0, 1.0, 2.0))
        return [Series("state", t, y, categories=names),
                Series("marks", t[:0], t[:0], events=[(1.25, "something happened")])]

    lane = Lane("test_states", "Test states", "", series, group="Test", visible=False,
                categories=names, ref_lines=())
    registry.register_lane(lane)
    try:
        w.lanes.set_lane_visible("test_states", True)
        ch = w.lanes.chart
        k = next(i for i, ld in enumerate(ch.lanes) if ld.lane.id == "test_states")
        assert ch.lanes[k].names == names
        assert "MOVING" in ch.readout_text(k, 1.5)
        assert "HOLDING" in ch.readout_text(k, 2.2)
        assert ch.tick_values(ch.lanes[k], 100) == [0.0, 1.0, 2.0]
        # hovering the event tick shows its text
        rect = ch.lane_rects()[k]
        x = float(ch.x_of(1.25))
        send_mouse(ch, QEvent.Type.MouseMove, x, rect.center().y())
        assert ch._hover is not None and ch._hover[2] == "something happened"
        ch.repaint()  # draws the label without error
    finally:
        w.lanes.set_lane_visible("test_states", False)
        registry.unregister_lane("test_states")


def test_many_series_get_tones():
    from PyQt6.QtGui import QColor

    from log_viewer.widgets.lanes_view import toned

    base = QColor("#4fd6ff")
    tones = {toned(base, i).name() for i in range(4)}
    assert len(tones) == 4 and toned(base, 0).name() == base.name()


# ------------------------------------------------------------------ run end states

def test_end_state_rules():
    E = index_scan
    assert E.end_state(True, 3.0) == E.END_COMPLETED
    assert E.end_state(False, 14.99) == E.END_TIMEOUT
    assert E.end_state(False, 60.01) == E.END_TIMEOUT
    assert E.end_state(False, 15.51, planned_s=15.51) == E.END_TIMEOUT
    assert E.end_state(False, 9.2) == E.END_CUT
    assert E.end_state(False, 9.2, planned_s=15.5) == E.END_CUT
    assert E.end_state(False, None) == E.END_CUT


@pytest.mark.parametrize("name,end", [
    ("10242026-169.txt", index_scan.END_TIMEOUT),  # auton cut by the 15 s limit
    ("10242026-92.txt", index_scan.END_TIMEOUT),  # skills cut at 60 s
    (SUITE[0], index_scan.END_COMPLETED),
])
def test_detail_scan_end_states(name, end):
    path = REAL_LOGS / name
    if not path.exists():
        pytest.skip(f"{name} not in tests/logs")
    runs = [r for r in index_scan.detail_scan(path)["runs"] if r["analyzable"]]
    assert runs[0]["end"] == end


def test_detail_scan_cut_short(tmp_path):
    lines = ["[00:00:00.000] [INFO] Logger initialized successfully",
             "[00:00:00.100] [LOG] init: trajectory 'demo' loaded size=1500",
             "[00:00:00.200] [LOG] Robot initialized",
             "[00:00:01.000] [LOG] Initial pose: 0.0 0.0 0.0"]
    lines += [f"[00:00:{1 + i // 100:02d}.{(i % 100) * 10:03d}] [LOG] Pose: 0.0 0.0 0.0"
              for i in range(1, 400)]
    path = tmp_path / "cut.txt"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    run = index_scan.detail_scan(path)["runs"][0]
    assert run["planned_s"] == pytest.approx(15.0) and run["end"] == index_scan.END_CUT


# ------------------------------------------------------------------ notes, shortcuts

def test_notes_close_has_no_deleted_timer_error(qapp, log_folder, fresh_cache, caplog):
    from log_viewer.context import ViewerContext
    from log_viewer.main_window import MainWindow

    caplog.set_level(logging.ERROR)
    w = MainWindow(ViewerContext(LogIndex(log_folder)))
    w.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
    w.show()
    wait_until(lambda: len(w.library._run_items) == 3)
    notes = w.panels["notes"]
    notes.set_target(KEYS[0])
    w.docks["notes"].raise_()
    notes.note_edit.setFocus()
    notes.note_edit.setPlainText("typed just before closing")
    w.close()
    QTest.qWait(50)
    QApplication.sendPostedEvents(None, 0)  # the deferred delete
    QTest.qWait(50)
    qapp.aboutToQuit.emit()  # quitting after the window is gone
    bad = [r for r in caplog.records if r.levelno >= logging.ERROR
           or "has been deleted" in r.getMessage()]
    assert not bad, [r.getMessage() for r in bad]


def test_shortcuts_unambiguous_and_robot_toggle(window):
    w = window
    win_ctx = Qt.ShortcutContext.WindowShortcut
    seen: dict = {}
    widget_keys: dict = {}
    for a in w.findChildren(QAction):
        for seq in a.shortcuts():
            key = seq.toString()
            if not key:
                continue
            if a.shortcutContext() in (win_ctx, Qt.ShortcutContext.ApplicationShortcut):
                assert key not in seen or seen[key] is a, f"{key}: {a.text()} and {seen[key].text()}"
                seen[key] = a
            else:
                owners = {id(o) for o in a.associatedObjects()
                          if not o.inherits("QMenu")}
                for other, other_owners in widget_keys.get(key, []):
                    assert other is a or not owners & other_owners, \
                        f"{key}: {a.text()} and {other.text()}"
                widget_keys.setdefault(key, []).append((a, owners))
    for key in widget_keys:  # a focused-view key never also fires window-wide
        assert key not in seen, key
    for key in ("Ctrl+R", "Ctrl+1", "Ctrl+2", "Ctrl+3", "Ctrl+0", "Ctrl+Space", "F5", "Ctrl+I"):
        assert key in seen, key
    for key in ("Space", "Left", "Right", "Shift+Left", "Home", "End", "Esc"):
        assert key in widget_keys, key
    # Ctrl+R hides the robot on the field (and playback shows it anyway)
    _load(w, KEYS[:1])
    body, nose = w.field._robots[KEYS[0]]
    assert body.isVisible()
    w.robot_action.trigger()
    assert not body.isVisible() and not nose.isVisible()
    w.ctx.timeline.play()
    QTest.qWait(40)
    assert body.isVisible()
    w.ctx.timeline.pause()
    QTest.qWait(10)
    assert not body.isVisible()
    w.robot_action.trigger()
    assert body.isVisible()
