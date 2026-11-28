"""The 2026-11-11 log lines in the viewer: the Library's run end from COMPSTATE, the
build stamp (shown, searchable), the DRIVECTL / raw-IMU lanes on a synthetic log, the
"not logged by this log's firmware" state on a real one, and the Events categories.

No real log carries those lines yet, so the logs here are ``suite_cruise_8ft-1`` with
them inserted by ``tests/make_synthetic_log.py``."""

from __future__ import annotations

import logging
import shutil
from pathlib import Path

import numpy as np
import pytest
from PyQt6.QtCore import Qt

from log_viewer import index_scan
from log_viewer.log_index import LogIndex, RunKey
from log_viewer.paths import ensure_log_analysis
from log_viewer.widgets.lanes_view import not_logged_text

from .conftest import REAL_LOGS, SUITE, wait_until

ensure_log_analysis()
import make_synthetic_log as synth  # noqa: E402
from log_analysis.parser import parse_log  # noqa: E402

#: synthetic boots, named like imported ones: end -> file name
SYNTH = {"completed": "11112026-1.txt", "disabled": "11112026-2.txt", "log_end": "11112026-3.txt"}
REAL = SUITE[0]
NEW_LANES = ("ctl_demand_l", "ctl_demand_r", "ctl_integral", "ctl_scrub", "ctl_behind",
             "odo_ff_fb_l", "odo_ff_fb_r", "odo_imu_raw", "odo_imu_diff")

pytestmark = pytest.mark.skipif(not (REAL_LOGS / REAL).exists(), reason=f"{REAL} not present")


def make_logs(folder: Path) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    for end, name in SYNTH.items():
        synth.synthesize(REAL_LOGS / REAL, folder / name, end=end)
    shutil.copy2(REAL_LOGS / REAL, folder / REAL)
    return folder


@pytest.fixture
def synth_folder(tmp_path) -> Path:
    return make_logs(tmp_path / "logs")


# ---------------------------------------------------------------- index

@pytest.mark.parametrize("end", sorted(SYNTH))
def test_detail_scan_matches_parser_on_new_lines(synth_folder, end):
    path = synth_folder / SYNTH[end]
    detail = index_scan.detail_scan(path)
    want = [(r.label, len(r.ticks), r.completed, r.end_reason, r.build_stamp, r.build_epoch,
             None if r.end_t is None else round(r.end_t - r.t_start, 3))
            for s in parse_log(path) for r in s.runs]
    got = [(r["label"], r["ticks"], r["completed"], r["end_reason"], r["build"],
            r["build_epoch"], None if r["end_after_s"] is None else round(r["end_after_s"], 3))
           for r in detail["runs"]]
    assert got == want
    assert {"drivectl", "imu_raw", "compstate", "build"} <= set(detail["streams"])


def test_index_end_state_from_compstate(synth_folder, fresh_cache):
    index = LogIndex(synth_folder)
    index.refresh()
    index.scan_details_now()
    ends = {name: index.run(RunKey(name, "s0r0")) for name in SYNTH.values()}
    assert ends[SYNTH["completed"]].end == index_scan.END_COMPLETED
    field = ends[SYNTH["disabled"]]
    assert field.end == index_scan.END_FIELD and field.end_reason == "disabled"
    assert "ended by field control (disabled) at 1.6 s" == field.end_text
    lost = ends[SYNTH["log_end"]]
    assert lost.end == index_scan.END_LOST and lost.end_text.startswith("cut with no state line")
    # an old log keeps the duration-based guess, and has no build
    old = index.run(RunKey(REAL, "s0r0"))
    assert old.end == index_scan.END_COMPLETED and old.end_reason == "completed"
    assert old.build is None and old.build_label == ""
    assert field.build == synth.DEFAULT_STAMP
    assert field.build_label == f"{synth.DEFAULT_STAMP} (build {synth.DEFAULT_EPOCH})"


def test_old_log_end_state_unchanged():
    """No COMPSTATE: exactly the end_state guess the index made before."""
    for name in SUITE + ["10242026-169.txt"]:
        path = REAL_LOGS / name
        if not path.exists():
            continue
        for r in index_scan.detail_scan(path)["runs"]:
            dur = r["t_end"] - r["t_start"]
            assert r["end"] == index_scan.end_state(r["completed"], dur, r["planned_s"])
            assert r["end_reason"] in (None, "completed") and r["build"] is None


# ---------------------------------------------------------------- the window

@pytest.fixture
def window(qapp, synth_folder, fresh_cache, caplog):
    from log_viewer.context import ViewerContext
    from log_viewer.main_window import MainWindow

    caplog.set_level(logging.ERROR)
    ctx = ViewerContext(LogIndex(synth_folder))
    w = MainWindow(ctx)
    w.resize(1500, 950)
    w.show()
    wait_until(lambda: not ctx.index.pending() and not w.builder.running, timeout=60)
    wait_until(lambda: len(w.library._run_items) == 4)
    yield w
    w.close()
    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert not errors, [r.getMessage() for r in errors]


def _visible_runs(lib):
    from log_viewer.widgets.library import ROLE_KEY, ROLE_KIND

    out = []

    def walk(parent):
        for r in range(lib.proxy.rowCount(parent)):
            idx = lib.proxy.index(r, 0, parent)
            if idx.data(ROLE_KIND) == "run":
                out.append(idx.data(ROLE_KEY))
            walk(idx)
    walk(lib.tree.rootIndex())
    return out


def test_library_badge_tooltip_and_build_search(window):
    lib = window.library
    from log_viewer.widgets.library import COL_STATUS, ROLE_END

    item = lib._run_items[RunKey(SYNTH["disabled"], "s0r0")]
    status = item.parent().child(item.row(), COL_STATUS) if item.parent() else None
    if status is None:
        status = lib.model.itemFromIndex(item.index().siblingAtColumn(COL_STATUS))
    assert status.data(ROLE_END) == index_scan.END_FIELD and status.text() == "field"
    assert "ended by field control (disabled) at 1.6 s" in status.toolTip()
    assert f"firmware {synth.DEFAULT_STAMP}" in item.toolTip()
    lost = lib._run_items[RunKey(SYNTH["log_end"], "s0r0")]
    assert lost.parent().child(lost.row(), COL_STATUS).text() == "lost"

    # "which runs had build X": the stamp, part of it, or the epoch
    for query in ("14:03:22", "nov 11 2026", str(synth.DEFAULT_EPOCH)):
        lib.search.setText(query)
        lib._apply_filters()
        assert sorted(k.log for k in _visible_runs(lib)) == sorted(SYNTH.values()), query
    lib.search.setText("")
    lib._apply_filters()
    assert len(_visible_runs(lib)) == 4


def _select(w, name):
    w.library._run_items[RunKey(name, "s0r0")].setCheckState(Qt.CheckState.Checked)


def _lane(w, lane_id):
    return next(ld for ld in w.lanes.plots if ld.lane.id == lane_id)


def test_new_lanes_have_data_on_the_synthetic_log(window):
    w = window
    w.lanes.set_visible_ids(list(NEW_LANES))
    _select(w, SYNTH["completed"])
    wait_until(lambda: len(w.ctx.runs()) == 1 and len(w.lanes.runs) == 1)
    w.lanes.wait_prepared()
    for lane_id in NEW_LANES:
        ld = _lane(w, lane_id)
        assert ld.items and not ld.missing, lane_id
    run = w.ctx.runs()[0]
    assert run.build_stamp == synth.DEFAULT_STAMP and run.end_reason == "completed"
    # demand over the rail is shaded; applied never leaves it
    dem = _lane(w, "ctl_demand_l")
    demand = next(it.series for it in dem.items if it.series.name == "demand")
    assert demand.shade and np.nanmax(np.abs(demand.y)) > 127
    applied = next(it.series for it in dem.items if it.series.name == "applied")
    assert np.nanmax(np.abs(applied.y)) <= 127
    # the plan lag is flat (one sample per tick, no holds in this route)
    behind = _lane(w, "ctl_behind").items[0].series.y
    assert np.nanmax(np.abs(behind)) < 1.5
    # pose and scaled IMU agree to print rounding
    diff = _lane(w, "odo_imu_diff").items[0].series.y
    assert np.nanmax(np.abs(diff)) < 1e-3
    assert "not logged" not in w.lanes.chart.readout_text(
        w.lanes.plots.index(_lane(w, "ctl_demand_l")), 1.0)
    # toggles are not dimmed while a run that logs them is shown
    assert not w.lanes.unavailable.intersection(NEW_LANES)
    # Run panel: the build row
    row = w.run_panel.row("build")
    assert row is not None and row.texts == ["11/11 14:03"]


def test_new_lanes_say_not_logged_on_a_real_log(window):
    w = window
    w.lanes.set_visible_ids(list(NEW_LANES))
    _select(w, REAL)
    wait_until(lambda: len(w.ctx.runs()) == 1 and len(w.lanes.runs) == 1)
    w.lanes.wait_prepared()
    for lane_id in NEW_LANES:
        ld = _lane(w, lane_id)
        assert not ld.items and ld.missing, lane_id
        k = w.lanes.plots.index(ld)
        assert "not logged by this firmware" in w.lanes.chart.readout_text(k, 1.0), lane_id
        # the lane body says why, with what it needs
        assert not_logged_text(ld.lane).startswith("not logged by this log's firmware (needs ")
        assert "firmware from 2026-11-11" in not_logged_text(ld.lane), lane_id
    # the toggles are dimmed, with the reason in the tooltip
    assert set(NEW_LANES) <= w.lanes.unavailable
    act = w.lanes.lane_actions["ctl_demand_l"]
    assert act.font().italic() and "Not logged by the selected runs' firmware" in act.toolTip()
    # a lane whose stream this log has is not marked
    assert "odo_tw_travel" not in w.lanes.unavailable
    assert w.run_panel.row("build").texts == ["–"]
    # a subsystem lane on a log without its stream: the same note, with its stream
    w.lanes.set_visible_ids(["roller_cmd"])
    w.lanes.wait_prepared()
    ld = w.lanes.plots[0]
    assert ld.missing and "not logged by this firmware" in w.lanes.chart.readout_text(0, 1.0)
    assert "(needs ROLLERDBG / ROLLEROPT, firmware from 2026-09-28)" in not_logged_text(ld.lane)
    assert "Needs ROLLERDBG / ROLLEROPT" in w.lanes.lane_actions["roller_cmd"].toolTip()


def test_events_categories_for_new_lines():
    from log_viewer.panels import events_parse as P

    cat = {c.key: c for c in P.CATEGORIES}
    assert P.CATEGORIES[P.classify("LOG", "BUILD epoch=1 stamp=Nov 11 2026 14:03:22")].key == "init"
    key = P.CATEGORIES[P.classify("LOG", synth.compstate_line("disabled"))].key
    assert key == "state" and cat["state"].default and not cat["state"].telemetry
    key = P.CATEGORIES[P.classify("LOG", "DRIVECTL idx=1 row=2 hold=0 ffL=1.00")].key
    assert key == "drivectl" and cat["drivectl"].telemetry and not cat["drivectl"].default
    assert P.CATEGORIES[P.classify(
        "WARNING", "Trajectory following stopped: controller X pressed after 3 samples (4 rows)")
    ].key == "warning"
