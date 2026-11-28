"""Run arrays agree with log_analysis.metrics, and the run cache round-trips."""

from __future__ import annotations

import math
import os

import numpy as np
import pytest

from log_viewer.log_index import RunKey
from log_viewer.paths import ensure_log_analysis
from log_viewer.run_data import RunCache, compute_metrics, runs_from_log

from .conftest import REAL_LOGS, SUITE

ensure_log_analysis()
from log_analysis import metrics as M  # noqa: E402
from log_analysis.parser import parse_log, trajectory_runs  # noqa: E402

LOGS = SUITE + ["10242026-169.txt"]


@pytest.fixture(scope="module", params=LOGS)
def pair(request):
    path = REAL_LOGS / request.param
    if not path.exists():
        pytest.skip(f"{request.param} not in tests/logs")
    runs = trajectory_runs(parse_log(path))
    data = runs_from_log(path)
    assert [d.key for d in data] == [RunKey(path.name, r.label) for r in runs]
    return runs[0], data[0]


def _close(a, b):
    return math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-9)


def test_tracking_errors_match_metrics(pair):
    run, data = pair
    te = M.tracking_errors(run)
    ok = np.isfinite(data["cross"])
    cross = np.abs(data["cross"][ok])
    along = np.abs(data["along"][ok])
    head = np.abs(data["heading_err"][ok])
    assert len(cross) == te["cross_track"]["n"]
    assert _close(cross.mean(), te["cross_track"]["mean"])
    assert _close(cross.max(), te["cross_track"]["max"])
    assert _close(along.max(), te["along_track"]["max"])
    assert _close(np.sqrt((along ** 2).mean()), te["along_track"]["rms"])
    assert _close(head.mean(), te["heading"]["mean"])
    assert _close(data["cross"][ok].mean(), te["cross_track_bias_in"])
    assert _close(data["pos_err"][ok][-1], te["final_position_error_in"])


def test_metrics_dict_matches(pair):
    run, data = pair
    te = M.tracking_errors(run)
    sat = M.saturation(run)
    assert data.metrics == compute_metrics(run) or all(
        (math.isnan(a) and math.isnan(b)) or a == b
        for a, b in zip(data.metrics.values(), compute_metrics(run).values()))
    assert _close(data.metrics["cross_max"], te["cross_track"]["max"])
    assert _close(data.metrics["sat_left_pct"], 100 * sat["left_fraction"])
    sat_ticks = (np.abs(data["vl"]) >= 127) | (np.abs(data["vr"]) >= 127)
    assert np.array_equal(data["saturated"] > 0, sat_ticks)


def test_arrays_shape_and_time(pair):
    run, data = pair
    n = len(run.ticks)
    assert all(len(a) == n for a in data.arrays.values())
    assert data.t[0] == 0.0 and np.all(np.diff(data.t) >= 0)
    assert _close(data.t0, run.ticks[0].t)
    assert np.allclose(data["t_abs"], data.t + data.t0)
    assert data.t_start_abs == run.t_start
    assert data.log_path.name == data.key.log
    assert data.pose_at(0.0) == tuple(float(v) for v in run.ticks[0].pose)
    i = n // 2
    assert data.index_at(data.t[i]) == i
    assert data.value_at("lsp", data.t[i]) == run.ticks[i].left_vel_setpoint


def test_events_relative_times(pair):
    run, data = pair
    t0 = run.ticks[0].t
    assert data.actions == pytest.approx([t - t0 for t in run.actions])
    assert [m for _t, m in data.warnings] == [m for _t, m in run.warnings]
    assert len(data.resets) == len(run.resets)


def test_run_cache_round_trip_and_invalidation(tmp_path):
    src = REAL_LOGS / SUITE[0]
    log = tmp_path / src.name
    log.write_bytes(src.read_bytes())
    os.utime(log, ns=(src.stat().st_atime_ns, src.stat().st_mtime_ns))
    cache = RunCache(tmp_path / "runs")
    first = cache.load_log(log)
    assert cache.hits == {"memory": 0, "disk": 0, "parsed": 1}
    assert cache.load_log(log) is first  # memory
    fresh = RunCache(tmp_path / "runs")
    again = fresh.load_log(log)
    assert fresh.hits["disk"] == 1 and fresh.hits["parsed"] == 0
    a, b = first[0], again[0]
    assert a.key == b.key and a.route == b.route and a.completed == b.completed
    assert sorted(a.arrays) == sorted(b.arrays)
    for k in a.arrays:
        assert np.array_equal(a.arrays[k], b.arrays[k], equal_nan=True), k
    for k, v in a.metrics.items():
        w = b.metrics[k]
        assert (math.isnan(v) and math.isnan(w)) or v == w, k
    assert a.actions == b.actions and a.warnings == b.warnings and a.resets == b.resets
    # Touch the log: the fingerprint changes, the old file is replaced
    st = log.stat()
    os.utime(log, ns=(st.st_atime_ns, st.st_mtime_ns + 5_000_000_000))
    third = RunCache(tmp_path / "runs")
    third.load_log(log)
    assert third.hits["parsed"] == 1
    assert len(list((tmp_path / "runs").glob("*.npz"))) == 1


def test_run_cache_independent_of_folder(tmp_path):
    """Keyed by name + size + mtime: the same log in another folder hits the cache."""
    src = REAL_LOGS / SUITE[1]
    for folder in ("a", "b"):
        (tmp_path / folder).mkdir()
        dst = tmp_path / folder / src.name
        dst.write_bytes(src.read_bytes())
        os.utime(dst, ns=(src.stat().st_atime_ns, src.stat().st_mtime_ns))
    RunCache(tmp_path / "runs").load_log(tmp_path / "a" / src.name)
    other = RunCache(tmp_path / "runs")
    runs = other.load_log(tmp_path / "b" / src.name)
    assert other.hits["disk"] == 1
    assert runs[0].log_path == tmp_path / "b" / src.name
