"""Findings panel and the shared checks (tests/log_analysis/checks.py): registry sanity,
the viewer's per-run results equal what the pytest invariants report on the three
suite_cruise_8ft logs, the disk cache, and the panel in the real window (cells,
grouping, jump-to-failure moving the cursor)."""

from __future__ import annotations

import importlib.util
import inspect
import logging
import os

import pytest
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QColor

from log_viewer import paths
from log_viewer.log_index import LogIndex, RunKey

from .conftest import REAL_LOGS, SUITE, wait_until

paths.ensure_log_analysis()
from log_analysis import checks as C  # noqa: E402
from log_analysis.parser import parse_log, trajectory_runs  # noqa: E402

KEYS = [RunKey(n, "s0r0") for n in SUITE]
TESTS_DIR = paths.REPO / "tests"


def test_registry_sanity():
    ids = list(C.REGISTRY)
    assert len(ids) == len(set(ids)) >= 60
    for chk in C.REGISTRY.values():
        assert chk.group in C.GROUPS, chk.id
        assert chk.data in ("drive", "health", "lift", "roller", "optical", "chainbar"), chk.id
        assert chk.scope == ("run" if chk.data == "drive" else "log"), chk.id
        assert chk.title and len(chk.title) <= 30, chk.id
        assert chk.threshold, chk.id
        params = list(inspect.signature(chk.fn).parameters)
        assert params[:1] == (["move"] if chk.data == "chainbar" else ["name"]), chk.id
        # every check is asserted by the pytest test it names
        file, test = chk.test.split("::")
        assert f"def {test}(" in (paths.REPO / file).read_text(encoding="utf-8"), chk.test
        assert f'"{chk.id}"' in (paths.REPO / file).read_text(encoding="utf-8"), chk.test
    drive = C.checks("drive")
    assert len(drive) == 40
    assert all(c.doc for c in drive)


def test_result_json_round_trip():
    r = C.CheckResult("fail", "m", "rms 1.5 in", 1.5, [C.Span(1.0, 2.0, "s0r0", "x")])
    assert C.CheckResult.from_json(r.to_json()) == r
    assert C.CheckResult("pass", value=float("nan")).to_json()["value"] is None


def _pytest_outcomes(name: str) -> dict[str, str]:
    """Run tests/test_path_following.py's per-log test functions on one log, the way
    pytest would (its own module, its fixture value), and record each outcome."""
    spec = importlib.util.spec_from_file_location("_pf_for_findings", TESTS_DIR / "test_path_following.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    log_runs = (name, mod.get_runs(name))
    out = {}
    for test_name, fn in vars(mod).items():
        # per-log tests take log_runs; the DRIVECTL ones drivectl_runs (the same value)
        params = inspect.signature(fn).parameters if test_name.startswith("test_") else {}
        if "log_runs" not in params and "drivectl_runs" not in params:
            continue
        try:
            fn(log_runs)
            out[test_name] = "pass"
        except pytest.skip.Exception:
            out[test_name] = "skip"
        except AssertionError:
            out[test_name] = "fail"
    return out


@pytest.mark.parametrize("name", SUITE)
def test_viewer_results_match_pytest(name):
    expected = _pytest_outcomes(name)
    assert len(expected) == 39  # every per-log test in the file
    result = C.evaluate_log(REAL_LOGS / name)
    assert list(result["runs"]) == ["s0r0"]  # one run per suite log: per run == per log
    got = result["runs"]["s0r0"]
    for test_name, outcome in expected.items():
        assert got[test_name[5:]]["status"] == outcome, test_name
    # The shared check on the parser's runs is what pytest asserted
    runs = trajectory_runs(parse_log(REAL_LOGS / name))
    r = C.run_check("cross_track_error_bounded", name, runs)
    assert r.status == got["cross_track_error_bounded"]["status"]
    # subsystem checks never error on these logs
    assert all(v["status"] != "error" for v in result["log_checks"].values())


def test_failing_checks_carry_spans_inside_the_run():
    result = C.evaluate_log(REAL_LOGS / SUITE[0])
    runs = trajectory_runs(parse_log(REAL_LOGS / SUITE[0]))
    t0, t1 = runs[0].ticks[0].t, runs[0].ticks[-1].t
    fail = [C.CheckResult.from_json(v) for v in result["runs"]["s0r0"].values()
            if v["status"] == "fail" and v["spans"]]
    assert fail
    for r in fail:
        assert all(t0 - 0.5 <= s.t0 <= s.t1 <= t1 + 0.5 and s.run == "s0r0" for s in r.spans)


def test_findings_cache(tmp_path):
    from log_viewer.panels.findings_engine import FindingsCache, evaluate_file

    log = tmp_path / SUITE[0]
    log.write_bytes((REAL_LOGS / SUITE[0]).read_bytes())
    name, data, err = evaluate_file(str(log))
    assert err is None and name == SUITE[0] and data["timing"]["total_s"] > 0
    cache = FindingsCache(tmp_path / "findings")
    assert cache.get(log) is None
    cache.put(log, data)
    assert FindingsCache(tmp_path / "findings").get(log) == data  # from disk
    st = log.stat()
    os.utime(log, ns=(st.st_atime_ns, st.st_mtime_ns + 10**9))
    assert FindingsCache(tmp_path / "findings").get(log) is None  # changed log: re-check
    assert evaluate_file(str(tmp_path / "missing.txt"))[2]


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
    w.panels["findings"].runner.shutdown()
    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert not errors, [r.getMessage() for r in errors]


def _rows(panel):
    out = {}
    tree = panel.tree
    for g in range(tree.topLevelItemCount()):
        group = tree.topLevelItem(g)
        for i in range(group.childCount()):
            item = group.child(i)
            out[item.data(0, Qt.ItemDataRole.UserRole + 1)] = (group.text(0), item)
    return out


def test_panel_in_window(window):
    from log_viewer.panels.findings import FAIL

    w = window
    ctx = w.ctx
    panel = w.panels["findings"]
    w.docks["findings"].raise_()
    ctx.selection.set_keys(KEYS)
    wait_until(lambda: len(ctx.runs()) == 3)
    wait_until(lambda: not panel.checking(), timeout=60)
    runs = ctx.runs()
    tree = panel.tree
    assert tree.columnCount() == 1 + 3 + 1
    assert [tree.headerItem().text(c) for c in (1, 2, 3)] == [r.tag() for r in runs]
    assert "failed" in panel.summary.text() and "systematic" in panel.summary.text()

    # Cells agree with the shared checks, run by run
    rows = _rows(panel)
    assert set(rows) == set(C.REGISTRY)
    for c, run in enumerate(runs, start=1):
        res = panel.results_for(run)
        for cid, (_g, item) in rows.items():
            # the verdict is colour and weight, never a ✗ / ✓ glyph
            status = res[cid].status
            text = item.text(c)
            assert "✗" not in text and "✓" not in text, (cid, text)
            colour = item.foreground(c).color().name()
            if status == "fail":
                assert colour == QColor(FAIL).name() and item.font(c).bold(), (cid, run.key)
                assert text, cid
            elif status == "pass":
                assert colour != QColor(FAIL).name() and not item.font(c).bold(), cid
            elif status == "skip":
                assert text == "–", cid
            else:
                assert text == "error" and item.font(c).italic(), cid
    # A failure common to all three runs sits under "Systematic"
    systematic = [cid for cid in rows
                  if all(panel.results_for(r)[cid].status == "fail" for r in runs)]
    assert systematic
    assert all(rows[cid][0].startswith("Systematic") for cid in systematic)
    assert all(rows[cid][1].text(4) == "3/3" for cid in systematic)

    # Select a failing cell with spans: Jump moves the cursor to its first span
    run = runs[1]
    res = panel.results_for(run)
    cid = next(cid for cid, r in res.items() if r.status == "fail" and r.spans
               and C.REGISTRY[cid].scope == "run")
    item = rows[cid][1]
    tree.setCurrentItem(item, 2)
    assert "FAIL" in panel.detail.toPlainText()
    assert res[cid].message.split(":")[0] in panel.detail.toPlainText()
    spans = res[cid].spans
    ctx.set_cursor(0.0)
    panel.jump_btn.click()
    assert ctx.timeline.time == pytest.approx(min(max(spans[0].t0 - run.t0, 0), run.duration), abs=1e-6)
    assert ctx.selection.focus == run.key
    if len(spans) > 1:
        panel.next_btn.click()
        assert ctx.timeline.time == pytest.approx(spans[1].t0 - run.t0, abs=1e-6)
        assert panel.span_label.text() == f"span 2 of {len(spans)}"
        panel.prev_btn.click()
        assert ctx.timeline.time == pytest.approx(spans[0].t0 - run.t0, abs=1e-6)
    # Double-click on another run's failing cell jumps too
    other = runs[0]
    ores = panel.results_for(other)
    ocid = next(c for c, r in ores.items() if r.status == "fail" and r.spans
                and C.REGISTRY[c].scope == "run")
    oitem = _rows(panel)[ocid][1]
    tree.setCurrentItem(oitem, 1)
    ctx.set_cursor(0.0)
    tree.itemDoubleClicked.emit(oitem, 1)
    assert ctx.timeline.time == pytest.approx(
        min(max(ores[ocid].spans[0].t0 - other.t0, 0), other.duration), abs=1e-6)

    # Failures only hides passing rows; the subsystem grouping keeps them all
    panel.failures_only.setChecked(True)
    failing = {cid for cid in C.REGISTRY
               if any(panel.results_for(r)[cid].status in ("fail", "error") for r in runs)}
    assert set(_rows(panel)) == failing
    panel.failures_only.setChecked(False)
    panel.grouping.setCurrentIndex(panel.grouping.findData("group"))
    groups = {g.split("  ")[0] for g, _ in _rows(panel).values()}
    assert groups <= set(C.GROUPS) and "Tracking" in groups

    # Results come from the disk cache for a fresh panel; dropping runs clears columns
    ctx.selection.set_keys(KEYS[:1])
    wait_until(lambda: len(ctx.runs()) == 1)
    assert tree.columnCount() == 2
    assert list((ctx.cache_dir / "findings").glob("*.json"))
