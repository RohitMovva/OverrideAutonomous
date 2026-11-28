"""Events panel: classification, action folding, run regions and time mapping, the row
builder (fold, merge), search, and cursor sync both ways in the real window."""

from __future__ import annotations

import logging

import numpy as np
import pytest
from PyQt6.QtCore import Qt

from log_viewer.log_index import LogIndex, RunKey
from log_viewer.panels import events_parse as P
from log_viewer.panels.events_model import (FOLD_EXACT, FOLD_OFF, FOLD_SIMILAR, REGION_PRE,
                                            Source, build_rows, compile_query, search_rows)

from .conftest import REAL_LOGS, SUITE, wait_until

KEYS = [RunKey(n, "s0r0") for n in SUITE]

SYNTHETIC = """\
[00:00:00.000] [INFO] Logger initialized successfully
[00:00:00.029] [LOG] Lift initialized (home = 0.0 deg)
[00:00:00.072] [LOG] RouteSelector: 85 routes on the card in 3 folders
[00:00:00.300] [LOG] Robot initialized
[00:00:05.000] [ERROR] init: drive encoders did NOT tare within timeout; odometry baseline offset is unknown
[00:00:10.000] [LOG] Program type: autonomous
[00:00:10.000] [LOG] Initial pose: -60.923000 -0.000000 -3.141593
[00:00:10.000] [LOG] Pose: -60.9 0.0 -3.14
[00:00:10.000] [LOG] Executing action with 11 parameters
[00:00:10.000] [LOG] Action: 0.000000
[00:00:10.000] [LOG] Action: 3.000000
[00:00:10.000] [LOG] Action: 0.000000
[00:00:10.000] [LOG] Action: 0.000000
[00:00:10.000] [LOG] Action: 0.000000
[00:00:10.000] [LOG] Action: 0.000000
[00:00:10.000] [LOG] Action: 0.000000
[00:00:10.000] [LOG] Action: 1.000000
[00:00:10.000] [LOG] Action: 1.000000
[00:00:10.000] [LOG] Action: 0.000000
[00:00:10.000] [LOG] Action: 0.000000
[00:00:10.010] [LOG] Pose: -60.8 0.0 -3.14
[00:00:10.010] [WARNING] Vertical tracking wheel unusable (read=1 delta=0.938813); using drive encoders
[00:00:10.020] [WARNING] Vertical tracking wheel unusable (read=1 delta=0.980177); using drive encoders
[00:00:10.020] [LOG] Pose: -60.7 0.0 -3.14
[00:00:10.030] [LOG] PID Controller reset
[00:00:10.030] [LOG] PID Controller reset
[00:00:10.030] [LOG] PID Controller reset
[00:00:10.030] [LOG] Lift raise to 250.0 deg from -0.1 deg
[00:00:10.030] [LOG] Intake state -> 1
[00:00:10.030] [LOG] Intake state -> 2
[00:00:10.040] [LOG] Pose: -60.6 0.0 -3.14
[00:00:10.050] [LOG] Trajectory following completed
[00:00:11.000] [LOG] === OPCONTROL START (diagnostic build) === usedHeap=162664
[00:00:11.010] [LOG] DRIVEHEALTH driver BATT mV=10060 mA=6903 pct=0 tempC=32
[00:00:12.000] [LOG] Initial pose: 0.000000 0.000000 0.000000
[00:00:12.010] [LOG] Pose: 0.0 0.0 0.0
garbage without a prefix
"""


@pytest.fixture
def synthetic(tmp_path):
    path = tmp_path / "10242026-999.txt"
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(SYNTHETIC)
    return P.read_log(path)


def cat_key(lines, i):
    return P.CATEGORIES[int(lines.cat[i])].key


# ---------------------------------------------------------------- parsing

@pytest.mark.parametrize("level,msg,expected", [
    ("LOG", "Pose: 1.0 2.0 3.0", "tick"),
    ("LOG", "Left wheel velocities: 1.0 2.0", "tick"),
    ("LOG", "PID Output: -0.4 (P: 0.0, I: 3.7, D: -20.5)", "tick"),
    ("LOG", "LIFTDBG mode=PRIMED state=IDLE", "liftdbg"),
    ("LOG", "ROLLEROPT state=IDLE | A prox=183", "rollerdbg"),
    ("LOG", "CHAINDBG pose=DORMANT state=HOLD", "chaindbg"),
    ("LOG", "DRIVEHEALTH auton L0 port=-14 tempC=40", "health"),
    ("LOG", "DISTREAD front=112 back=-1 left=1706 right=1616", "sensors"),
    ("LOG", "TRACKWHEEL vert=5.7 lat=7.6", "sensors"),
    ("LOG", "hb count=0 usedHeap=162736", "heartbeat"),
    ("LOG", "Lift score macro: descending from 393.3 deg", "lift"),
    ("LOG", "PTO -> INTAKE", "lift"),
    ("LOG", "wait_lift done after 200 ms (SCORE_RELEASE)", "lift"),
    ("LOG", "RollerMech spin: opt=A", "roller"),
    ("LOG", "Intake state -> 1", "intake"),
    ("LOG", "Chainbar -> PIN (-12.0 deg, claw OPEN) from -0.2 deg", "chainbar"),
    ("LOG", "DISTANCE RESET", "reset"),
    ("LOG", "Distance window: 11 readings", "reset"),
    ("LOG", "Robot heading the return: 272 deg", "reset"),
    ("LOG", "init: robot created, usedHeap=7648", "init"),
    ("LOG", "RouteSelector: checkpoint card listed", "init"),
    ("LOG", "Robot initialized", "init"),
    ("LOG", "Executing action with 11 parameters", "action"),
    ("LOG", "Action: 0.000000", "action_raw"),
    ("LOG", "Something nobody logs yet", "other"),
    ("LOG", "PID Controller reset", "pid"),
    ("WARNING", "Lift something odd", "warning"),
    ("ERROR", "wait_lift TIMED OUT after 4000 ms", "error"),
])
def test_classify(level, msg, expected):
    assert P.CATEGORIES[P.classify(level, msg)].key == expected


def test_read_log_folds_actions_and_marks_runs(synthetic):
    L = synthetic
    texts = [L.text(i) for i in range(len(L))]
    head = next(i for i, t in enumerate(texts) if t.startswith("Action: intake"))
    assert cat_key(L, head) == "action"
    assert texts[head] == ("Action: intake off, lift_state=3 close claw, roller=1 enable, "
                           "wait_lift=1 hold   [0 3 0 0 0 0 0 1 1 0 0]")
    assert L.action_count(head) == 11
    assert all(cat_key(L, head + 1 + j) == "action_raw" for j in range(11))
    # raw() restores the original header line
    assert L.raw(head) == "[00:00:10.000] [LOG] Executing action with 11 parameters"
    assert L.raw(head + 2) == "[00:00:10.000] [LOG] Action: 3.000000"
    # runs labelled like log_analysis.parser: s<session>r<run>
    assert set(L.run_spans) == {"s0r0", "s0r1"}
    first, end = L.run_spans["s0r0"]
    assert texts[first].startswith("Initial pose:")
    assert texts[end].startswith("Initial pose: 0.0")
    # the unprefixed line is kept, as RAW at the previous time
    assert L.text(len(L) - 1) == "garbage without a prefix"
    assert P.LEVELS[int(L.level[-1])] == "RAW"
    assert L.t[-1] == pytest.approx(12.010)


def test_run_regions(synthetic):
    L = synthetic
    reg = P.run_regions(L, "s0r0", t_end_abs=10.040)
    a, b = reg["pre"]
    assert a == 0 and L.text(b).startswith("Initial pose")  # boot lines up to the run
    a, b = reg["run"]
    assert float(L.t[b - 1]) == pytest.approx(10.040)  # last line at or before t_end_abs
    a, b = reg["post"]
    assert L.text(a) == "Trajectory following completed"
    assert L.text(b).startswith("Initial pose: 0.0")
    # the second run's "pre" starts after the first run's last tick, not at boot
    reg2 = P.run_regions(L, "s0r1", t_end_abs=12.010)
    assert reg2["pre"][0] == reg["run"][1]
    assert P.run_regions(L, "s3r0", 1.0) is None


def test_describe_action_unknown_values():
    text = P.describe_action([2, 0, 0, 0, 5, 0, -1, 2, 0, -1, 1, 7])
    assert text.startswith("Action: intake outtake, front_reset=5 reset, intake_lift=-1 lower, "
                           "roller=2 enable + force PTO, chainbar=-1 DORMANT, sticks=1 up, slot11=7")
    assert P.describe_action([0, 0, 0]).startswith("Action: intake off   [0 0 0]")
    assert "nan" in P.describe_action([float("nan")])


# ---------------------------------------------------------------- rows

def _source(L, label="s0r0", t0=10.0, t_end=10.040, key=None, color="#4fd6ff"):
    return Source(key=key or RunKey(L.name, label), tag="999", color=color, t0=t0, lines=L,
                  regions=P.run_regions(L, label, t_end))


def _visible(*keys):
    v = np.zeros(len(P.CATEGORIES), dtype=bool)
    for k in keys:
        v[P.CAT_INDEX[k]] = True
    return v


def test_build_rows_filter_fold_and_time(synthetic):
    L = synthetic
    s = _source(L)
    default = _visible(*(c.key for c in P.CATEGORIES if c.default))
    # PID resets are their own category, hidden by default (noise)
    hidden = build_rows([s], default, ("pre", "run"), FOLD_EXACT)
    assert "PID Controller reset" not in [L.text(int(e)) for e in hidden.entry]
    default = _visible(*(c.key for c in P.CATEGORIES if c.default), "pid")
    rows = build_rows([s], default, ("pre", "run"), FOLD_EXACT)
    texts = [L.text(int(e)) for e in rows.entry]
    # telemetry hidden, action raw lines hidden, the action header is one row
    assert not any(t.startswith(("Pose:", "Action: 0", "Action: 3")) for t in texts)
    assert sum(t.startswith("Action: intake") for t in texts) == 1
    # identical lines fold, similar ones do not (exact)
    pid = texts.index("PID Controller reset")
    assert int(rows.count[pid]) == 3
    assert sum("Vertical tracking" in t for t in texts) == 2
    # time since run start; pre rows negative
    assert float(rows.time[texts.index("Logger initialized successfully")]) == pytest.approx(-10.0)
    assert int(rows.region[0]) == REGION_PRE
    assert np.all(np.diff(rows.time) >= 0)
    # similar fold: the two tracking-wheel warnings become one row with the last kept
    sim = build_rows([s], default, ("pre", "run"), FOLD_SIMILAR)
    stexts = [L.text(int(e)) for e in sim.entry]
    i = next(i for i, t in enumerate(stexts) if "Vertical tracking" in t)
    assert int(sim.count[i]) == 2 and "0.980177" in L.text(int(sim.last[i]))
    # ...but only warnings and errors: a state change is not a repeat
    assert [t for t in stexts if t.startswith("Intake state")] == ["Intake state -> 1",
                                                                   "Intake state -> 2"]
    # fold off keeps every line
    off = build_rows([s], default, ("pre", "run"), FOLD_OFF)
    assert len(off) == off.lines_shown == rows.lines_shown
    # run only: nothing before t = 0
    run_only = build_rows([s], default, ("run",))
    assert float(run_only.time.min()) >= 0.0
    # telemetry on: the Pose lines appear
    with_ticks = build_rows([s], _visible("tick"), ("run",))
    assert len(with_ticks) == 4


def test_build_rows_merges_runs_by_time(synthetic):
    L = synthetic
    a = _source(L, color="#4fd6ff")
    b = _source(L, label="s0r1", t0=12.0, t_end=12.010, key=RunKey("other.txt", "s0r1"),
                color="#b57bff")
    rows = build_rows([a, b], _visible("init", "tick", "warning"), ("run",))
    assert set(rows.src.tolist()) == {0, 1}
    assert np.all(np.diff(rows.time) >= 0)
    # at t = 0 both runs' Initial pose lines come first, run order breaking the tie
    assert rows.src[0] == 0 and L.text(int(rows.entry[0])).startswith("Initial pose")


def test_search(synthetic):
    L = synthetic
    s = _source(L)
    rows = build_rows([s], _visible(*(c.key for c in P.CATEGORIES if c.default)), ("pre", "run"))
    plain = compile_query("lift (", regex=False)
    assert plain is not None and not isinstance(plain, str)
    regex = compile_query(r"lift_state=\d|TIMED", regex=True)
    hits = search_rows([s], rows, regex)
    assert [L.text(int(rows.entry[i])) for i in hits][0].startswith("Action: intake off, lift_state=3")
    assert len(search_rows([s], rows, compile_query("vertical", regex=False))) == 2
    assert len(search_rows([s], rows, compile_query("vertical", regex=False, case=True))) == 0
    assert isinstance(compile_query("(", regex=True), str)
    assert compile_query("", regex=True) is None


def test_line_cache(tmp_path):
    path = tmp_path / "a.txt"
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(SYNTHETIC)
    cache = P.LineCache(size=2)
    first = cache.get(path)
    assert cache.get(path) is first and cache.hits == 1
    with open(path, "a", encoding="utf-8", newline="\n") as fh:
        fh.write("[00:00:13.000] [LOG] more\n")
    again = cache.get(path)
    assert again is not first and again.text(len(again) - 1) == "more"


def test_real_log_time_mapping():
    """The run's Initial pose line maps to t_start_abs - t0 and the run rows end at the
    run's last tick, on a real log, so rows line up with the field and lanes."""
    from log_viewer.run_data import runs_from_log

    path = REAL_LOGS / SUITE[0]
    run = runs_from_log(path)[0]
    L = P.read_log(path)
    reg = P.run_regions(L, run.key.label, run.t_end_abs)
    first, end = reg["run"]
    assert L.text(first).startswith("Initial pose")
    assert float(L.t[first]) == run.t_start_abs
    assert float(L.t[end - 1]) == run.t_end_abs
    s = Source(key=run.key, tag=run.tag(), color="#4fd6ff", t0=run.t0, lines=L, regions=reg)
    rows = build_rows([s], _visible("tick"), ("run",), FOLD_OFF)
    pose_rows = [i for i in range(len(rows)) if L.text(int(rows.entry[i])).startswith("Pose:")]
    pose_t = rows.time[pose_rows]
    assert len(pose_t) == len(run.t)
    assert np.allclose(pose_t, run.t, atol=1e-9)


# ---------------------------------------------------------------- the real window

@pytest.fixture
def window(qapp, log_folder, fresh_cache, caplog):
    from log_viewer.context import ViewerContext
    from log_viewer.main_window import MainWindow

    caplog.set_level(logging.ERROR)
    ctx = ViewerContext(LogIndex(log_folder))
    w = MainWindow(ctx)
    w.resize(1500, 950)
    w.show()
    w.docks["events"].raise_()
    wait_until(lambda: not ctx.index.pending() and not w.builder.running, timeout=60)
    wait_until(lambda: len(w.library._run_items) == 3)
    yield w
    w.close()
    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert not errors, [r.getMessage() for r in errors]


def _events(w):
    return w.panels["events"]


def test_window_single_run_cursor_sync(window):
    w = window
    ctx = w.ctx
    ev = _events(w)
    ctx.selection.set_keys(KEYS[:1])
    wait_until(lambda: ev.ready)
    m = ev.model
    assert len(m.rows) > 0
    assert ev.view.isColumnHidden(1)  # one run: no Run column
    assert "suite_cruise_8ft-1" in ev.label.text()
    # cursor -> row: the last row at or before the cursor, highlighted
    for t in (0.0, 0.62, 1.5, ctx.timeline.duration):
        ctx.set_cursor(t)
        row = m.cursor_row
        assert row == int(np.searchsorted(m.rows.time, ctx.timeline.time, side="right")) - 1
        assert m.rows.time[row] <= ctx.timeline.time
        brush = m.data(m.index(row, 4), Qt.ItemDataRole.BackgroundRole)
        assert brush is not None and brush.color().alpha() > 0
    # row -> cursor: arrowing / clicking a run row moves the cursor to its time
    run_rows = np.nonzero(m.rows.time > 0.2)[0]
    target = int(run_rows[0])
    ev.view.setCurrentIndex(m.index(target, 4))
    assert ctx.timeline.time == pytest.approx(float(m.rows.time[target]))
    assert m.cursor_row == target
    # a row before the run (negative time) clamps the cursor to 0 but stays highlighted
    pre = int(np.nonzero(m.rows.time < 0)[0][0])
    ev.view.setCurrentIndex(m.index(pre, 4))
    assert ctx.timeline.time == 0.0
    assert m.cursor_row == pre
    # follow: the cursor row is scrolled into view
    ctx.set_cursor(ctx.timeline.duration)
    wait_until(lambda: ev.view.rowAt(ev.view.viewport().height() // 2) >= 0)
    top = ev.view.rowAt(0)
    bottom = ev.view.rowAt(ev.view.viewport().height() - 1)
    bottom = len(m.rows) - 1 if bottom < 0 else bottom
    assert top <= m.cursor_row <= bottom


def test_window_filters_search_copy_neighbours(window):
    w = window
    ctx = w.ctx
    ev = _events(w)
    ctx.selection.set_keys(KEYS[:1])
    wait_until(lambda: ev.ready)
    n_default = len(ev.model.rows)
    # turn a telemetry stream on and off
    ev.telemetry_actions["tick"].setChecked(True)
    wait_until(lambda: len(ev.model.rows) > n_default + 100)
    ev.telemetry_actions["tick"].setChecked(False)
    wait_until(lambda: len(ev.model.rows) == n_default)
    # search, next / previous, only matches
    ev.search.setText("Vertical tracking")
    wait_until(lambda: ev.match_label.text() != "")
    hits = len(ev._matches)
    assert hits > 0 and "match" in ev.match_label.text()
    ev.find_next(1)
    first = ev.view.currentIndex().row()
    assert "Vertical tracking" in ev.model.message(first)
    assert ctx.timeline.time == pytest.approx(max(0.0, float(ev.model.rows.time[first])))
    assert ev.match_label.text() == f"1 / {hits}"
    ev.find_next(-1)  # wraps to the last match
    assert ev.match_label.text() == f"{hits} / {hits}"
    ev.only_matches.setChecked(True)
    assert len(ev.model.rows) == hits
    ev.only_matches.setChecked(False)
    ev.search.setText("")
    wait_until(lambda: ev.match_label.text() == "")
    assert len(ev.model.rows) == n_default
    # regex error is shown, not raised
    ev.regex_button.setChecked(True)
    ev.search.setText("(")
    wait_until(lambda: "bad regex" in ev.search.toolTip())
    ev.search.setText("")
    ev.regex_button.setChecked(False)
    # copy rows and raw lines
    action_row = next(i for i in range(len(ev.model.rows))
                      if ev.model.message(i).startswith("Action: "))
    ev.view.selectRow(action_row)
    text = ev.copy_rows()
    assert "Action: intake" in text and text.count("\n") == 0
    raw = ev.copy_rows(raw=True)
    assert raw.splitlines()[0].endswith("Executing action with 9 parameters")
    assert len(raw.splitlines()) == 10
    from PyQt6.QtWidgets import QApplication
    assert QApplication.clipboard().text() == raw
    # neighbours: the unfiltered raw lines around the row
    body, target = ev.neighbours_text(action_row)
    lines = body.splitlines()
    assert lines[target].endswith("Executing action with 9 parameters")
    assert any("Pose:" in line for line in lines)
    dlg = ev.show_neighbours(action_row)
    assert dlg is not None and dlg.isVisible()
    dlg.close()


def test_window_three_runs_merge(window):
    w = window
    ctx = w.ctx
    ev = _events(w)
    ctx.selection.set_keys(KEYS)
    wait_until(lambda: ev.ready and len(ev.model.sources) == 3)
    m = ev.model
    assert not ev.view.isColumnHidden(1)
    assert np.all(np.diff(m.rows.time) >= 0)
    assert set(m.rows.src.tolist()) == {0, 1, 2}
    # each row carries its run's colour (tint) and dot
    for si, s in enumerate(m.sources):
        row = int(np.nonzero(m.rows.src == si)[0][3])
        assert s.color == ctx.selection.hex(s.key)
        bg = m.data(m.index(row, 0), Qt.ItemDataRole.BackgroundRole)
        if row != m.cursor_row and row not in m.match_set:
            assert bg.color().rgb() == ctx.selection.color(s.key).rgb()
        assert m.data(m.index(row, 1), Qt.ItemDataRole.DecorationRole) is not None
    # the per-run filter
    ev.runs_menu.actions()[1].setChecked(False)
    wait_until(lambda: len(ev.model.sources) == 2)
    assert KEYS[1] not in {s.key for s in ev.model.sources}
    ev.runs_menu.actions()[1].setChecked(True)
    wait_until(lambda: len(ev.model.sources) == 3)
    # deselecting a run removes it
    ctx.selection.set_keys(KEYS[:2])
    wait_until(lambda: len(ev.model.sources) == 2)


def test_cursor_sync_is_cheap(window):
    """60 Hz playback: a cursor move is a binary search and two repainted rows."""
    import time

    w = window
    ev = _events(w)
    w.ctx.selection.set_keys(KEYS)
    wait_until(lambda: ev.ready)
    ev.telemetry_actions["tick"].setChecked(True)  # thousands of rows
    wait_until(lambda: len(ev.model.rows) > 5000)
    tl = w.ctx.timeline
    assert ev.isVisible() and ev.follow_button.isChecked()
    ev._user_scroll_at = -1e9
    # the panel's own share of a cursor move (the other docks also redraw on the signal)
    start = time.perf_counter()
    n = 600
    for i in range(n):
        ev.on_cursor_changed(tl.duration * i / n)
    per_move_ms = (time.perf_counter() - start) / n * 1000
    print(f"Events cursor move {per_move_ms:.3f} ms over {len(ev.model.rows)} rows")
    assert per_move_ms < 2.0, per_move_ms
    # and it kept following: the last cursor row is in view
    top = ev.view.rowAt(0)
    bottom = ev.view.rowAt(ev.view.viewport().height() - 1)
    assert top <= ev.model.cursor_row <= (bottom if bottom >= 0 else len(ev.model.rows) - 1)
    assert ev.model.cursor_row > len(ev.model.rows) // 2


def test_hand_scroll_pauses_follow(window):
    w = window
    ctx = w.ctx
    ev = _events(w)
    ctx.selection.set_keys(KEYS[:1])
    wait_until(lambda: ev.ready)
    ev.telemetry_actions["tick"].setChecked(True)
    wait_until(lambda: len(ev.model.rows) > 1000)
    sb = ev.view.verticalScrollBar()
    sb.setValue(0)  # the user scrolls to the top
    ctx.set_cursor(ctx.timeline.duration * 0.9)
    assert ev.view.rowAt(0) == 0  # following waits instead of yanking the view
    ev.follow_button.setChecked(False)
    ev.follow_button.setChecked(True)  # re-enabling follow jumps to the cursor
    top = ev.view.rowAt(0)
    assert top > 0 and top <= ev.model.cursor_row
