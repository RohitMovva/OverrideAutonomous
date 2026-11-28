"""Headless smoke test of the real window: index the suite logs, check three runs of
one route in the Library, move the cursor, and check the field and lanes follow."""

from __future__ import annotations

import logging
import math

import numpy as np
import pytest
from PyQt6.QtCore import QEvent, QPointF, Qt
from PyQt6.QtTest import QTest

from log_viewer.log_index import LogIndex, RunKey

from .conftest import SUITE, send_mouse, wait_until

KEYS = [RunKey(n, "s0r0") for n in SUITE]


@pytest.fixture
def window(qapp, log_folder, fresh_cache, caplog):
    from log_viewer.context import ViewerContext
    from log_viewer.main_window import MainWindow

    caplog.set_level(logging.ERROR)
    ctx = ViewerContext(LogIndex(log_folder))
    w = MainWindow(ctx)
    w.resize(1500, 950)
    w.show()
    wait_until(lambda: not ctx.index.pending() and not w.builder.running, timeout=60)
    wait_until(lambda: len(w.library._run_items) == 3)
    yield w
    w.close()
    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert not errors, [r.getMessage() for r in errors]


def _check_in_library(w, keys):
    for key in keys:
        item = w.library._run_items[key]
        item.setCheckState(Qt.CheckState.Checked)  # what a click on the box does


def test_library_tree(window):
    w = window
    lib = w.library
    assert set(lib._run_items) == set(KEYS)
    root = lib.model.invisibleRootItem()
    assert root.rowCount() == 1
    assert root.child(0).text().startswith("suite/cruise_8ft")
    lib.search.setText("cruise_8ft-2")
    lib._apply_filters()
    visible = []

    def walk(parent):
        for r in range(lib.proxy.rowCount(parent)):
            idx = lib.proxy.index(r, 0, parent)
            if idx.data(lib_role_kind()) == "run":
                visible.append(idx.data(lib_role_key()))
            walk(idx)
    walk(lib.tree.rootIndex())
    assert visible == [KEYS[1]]
    lib.search.setText("")
    lib.completed_box.setChecked(True)
    lib._apply_filters()


def lib_role_kind():
    from log_viewer.widgets.library import ROLE_KIND
    return ROLE_KIND


def lib_role_key():
    from log_viewer.widgets.library import ROLE_KEY
    return ROLE_KEY


def test_select_three_runs_and_follow_cursor(window):
    w = window
    ctx = w.ctx
    _check_in_library(w, KEYS)
    assert ctx.selection.keys() == KEYS
    wait_until(lambda: len(ctx.runs()) == 3 and len(w.field.runs) == 3)
    runs = ctx.runs()
    # distinct colours, consistent across library, field and selection
    colors = {ctx.selection.hex(k) for k in KEYS}
    assert len(colors) == 3
    assert ctx.timeline.duration == pytest.approx(max(r.duration for r in runs))

    ctx.set_cursor(2.0)
    for r in runs:
        body, _nose = w.field._robots[r.key]
        poly = body.polygon()
        cx = sum(poly.at(i).x() for i in range(4)) / 4
        cy = sum(poly.at(i).y() for i in range(4)) / 4
        x, y, _th = r.pose_at(2.0)
        assert (cx, cy) == pytest.approx((x, y), abs=1e-6)
    k = next(i for i, ld in enumerate(w.lanes.plots) if ld.lane.id == "cross")
    lane = w.lanes.plots[k]
    assert len({run.key for run, _s in lane.series}) == 3
    text = w.lanes.chart.readout_text(k, ctx.timeline.time)
    for r in runs:
        assert f"{r.value_at('cross', 2.0):.2f}" in text
    assert w.transport.slider.value() == 200
    # Run panel: one column per run plus sigma and range (same route), at its default width
    w.resizeDocks([w.docks["run"]], [540], Qt.Orientation.Horizontal)
    wait_until(lambda: w.run_panel.header_texts()[3:] == ["σ", "range"], timeout=5)

    # Hover the field on run 1's trace at 1.2 s: the cursor jumps there
    r0 = runs[0]
    i = r0.index_at(1.2)
    scene = w.field.vb.mapViewToScene(QPointF(float(r0["x"][i]), float(r0["y"][i])))
    ctx.set_cursor(1.1)
    w.field.plot.scene().sigMouseMoved.emit(scene)
    assert abs(ctx.timeline.time - 1.2) < 0.1

    # Hover a lane at t = 1.5
    chart = w.lanes.chart
    x = float(chart.x_of(1.5))
    y = chart.lane_rects()[0].center().y()
    send_mouse(chart, QEvent.Type.MouseMove, x, y)
    assert ctx.timeline.time == pytest.approx(1.5, abs=0.03)

    # Unchecking one run removes it everywhere
    w.library._run_items[KEYS[1]].setCheckState(Qt.CheckState.Unchecked)
    wait_until(lambda: len(w.field.runs) == 2)
    assert KEYS[1] not in w.field._robots
    assert len(w.run_panel.header_texts()) == 4


def test_colour_modes_lanes_and_band(window):
    w = window
    _check_in_library(w, KEYS)
    wait_until(lambda: len(w.field.runs) == 3)
    for mode in ("cross", "saturation", "speed", "run"):
        w.field.set_color_mode(mode)
        assert w.field.color_mode == mode
    w.field.markers_box.setChecked(False)
    w.field.markers_box.setChecked(True)
    w.field.fit_runs()
    w.lanes.set_lane_visible("speed", True)
    assert "speed" in [lp.lane.id for lp in w.lanes.plots]
    w.lanes.set_lane_visible("cross", False)
    assert "cross" not in [lp.lane.id for lp in w.lanes.plots]
    w.lanes.band_box.setChecked(False)
    w.lanes.band_box.setChecked(True)
    # the lane toggles (toolbar buttons / group menus) follow what is shown
    assert w.lanes.lane_actions["cross"].text().startswith("Cross-track")
    assert not w.lanes.lane_actions["cross"].isChecked()
    assert w.lanes.lane_actions["speed"].isChecked()


def test_band_stats():
    from log_viewer.lanes import Series
    from log_viewer.widgets.lanes_view import band_stats

    t = np.arange(0, 1.0, 0.01)
    a = Series("a", t, np.zeros_like(t))
    b = Series("a", t, np.full_like(t, 2.0))
    grid, mean, std = band_stats([a, b])
    assert np.nanmax(np.abs(mean - 1.0)) < 1e-12 and np.nanmax(np.abs(std - 1.0)) < 1e-12
    assert math.isnan(mean[-1]) or grid[-1] <= t[-1]


def test_playback_moves_robots(window):
    w = window
    _check_in_library(w, KEYS[:1])
    wait_until(lambda: len(w.field.runs) == 1)
    tl = w.ctx.timeline
    tl.set_speed(4.0)
    tl.play()
    wait_until(lambda: tl.time > 1.0 or not tl.playing, timeout=5)
    tl.pause()
    r = w.field.runs[0]
    body, _ = w.field._robots[r.key]
    poly = body.polygon()
    cx = sum(poly.at(i).x() for i in range(4)) / 4
    assert cx == pytest.approx(r.pose_at(tl.time)[0], abs=1e-6)


def test_extension_points_wired(window, monkeypatch, tmp_path):
    w = window
    # No card here, even on a machine with the real one mounted
    monkeypatch.setenv("LOG_VIEWER_CARD", str(tmp_path / "nocard"))
    assert set(w.panels) == {"events", "findings", "notes"}
    for dock_id in ("events", "findings", "notes", "library", "lanes", "run"):
        assert dock_id in w.docks
    _check_in_library(w, KEYS[:2])
    wait_until(lambda: len(w.ctx.runs()) == 2)
    wait_until(lambda: "suite_cruise_8ft-1" in w.panels["events"].label.text())
    # Panels act through the context
    w.ctx.select_run(KEYS[2], exclusive=True)
    assert w.ctx.selection.keys() == [KEYS[2]]
    assert w.library._run_items[KEYS[2]].checkState() == Qt.CheckState.Checked
    assert w.library._run_items[KEYS[0]].checkState() == Qt.CheckState.Unchecked
    # Import from card with no card: reports instead of opening the dialog
    w.import_action.setEnabled(True)
    w.import_action.trigger()
    assert "Cannot import from the card" in w.statusBar().currentMessage()
    # Subsystem lane module is registered (and empty)
    from log_viewer import lanes

    assert "log_viewer.lanes.subsystems" in lanes.LANE_MODULES


def test_view_state_round_trip(qapp, log_folder, fresh_cache):
    from log_viewer.context import ViewerContext
    from log_viewer.main_window import MainWindow

    w = MainWindow(ViewerContext(LogIndex(log_folder)))
    w.show()
    wait_until(lambda: not w.builder.running and not w.ctx.index.pending(), timeout=60)
    wait_until(lambda: len(w.library._run_items) == 3)
    w.ctx.selection.set_keys(KEYS[:2])
    w.field.set_color_mode("speed")
    w.lanes.set_lane_visible("speed", True)
    w.ctx.timeline.set_speed(2.0)
    w.close()

    w2 = MainWindow(ViewerContext(LogIndex(log_folder)))
    try:
        assert w2.ctx.selection.keys() == KEYS[:2]
        assert w2.field.color_mode == "speed"
        assert "speed" in w2.lanes.visible_ids
        assert w2.ctx.timeline.speed == 2.0
        assert w2.ctx.index.stats["cached"] == 3  # the index cache made it instant
    finally:
        w2.close()
