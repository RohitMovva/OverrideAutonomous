"""The Library index: fast scans agree with the parser, and the on-disk cache is
reused when files are unchanged and invalidated when they change."""

from __future__ import annotations

import os
import shutil

import pytest

from log_viewer import index_scan
from log_viewer.log_index import NO_ROUTE, IndexBuilder, LogIndex, RunKey
from log_viewer.paths import ensure_log_analysis

from .conftest import REAL_LOGS, SUITE, wait_until

ensure_log_analysis()
from log_analysis.parser import parse_log  # noqa: E402

AGREE = SUITE + ["10242026-169.txt", "10242026-92.txt", "07292026.txt"]


@pytest.mark.parametrize("name", AGREE)
def test_detail_scan_matches_parser(name):
    path = REAL_LOGS / name
    if not path.exists():
        pytest.skip(f"{name} not in tests/logs")
    detail = index_scan.detail_scan(path)
    sessions = parse_log(path)
    assert detail["sessions"] == len(sessions)
    want = [(r.label, r.route, len(r.ticks), r.completed, len(r.warnings), len(r.errors))
            for s in sessions for r in s.runs]
    got = [(r["label"], r["route"], r["ticks"], r["completed"], r["warnings"], r["errors"])
           for r in detail["runs"]]
    assert got == want


def test_head_scan_route():
    assert index_scan.head_scan(REAL_LOGS / SUITE[0])["route"] == "suite/cruise_8ft"


@pytest.mark.parametrize("name,day,boot", [
    ("10242026-169.txt", "2026-10-24", 169),
    ("10242026-10b.txt", "2026-10-24", 10),
    ("07292026.txt", "2026-07-29", None),
    ("09112026-legacy1.txt", "2026-09-11", None),
    ("suite_cruise_8ft-2.txt", None, 2),
    ("erie.txt", None, None),
])
def test_parse_name(name, day, boot):
    info = index_scan.parse_name(name)
    assert (info["day"], info["boot"]) == (day, boot)


def test_index_cache_reuse_and_invalidation(log_folder, tmp_path):
    cache = tmp_path / "idx.json"
    idx = LogIndex(log_folder, cache).refresh()
    assert idx.stats == {"cached": 0, "scanned": 3, "dropped": 0}
    assert {e.route_head for e in idx.entries.values()} == {"suite/cruise_8ft"}
    assert set(idx.pending()) == set(SUITE)
    idx.scan_details_now()
    assert idx.pending() == []
    idx.set_run_metrics(RunKey(SUITE[0], "s0r0"), max_cross=1.25)
    idx.save()
    assert cache.read_bytes().count(b"\r\n") == 0

    # Second launch: nothing re-read, detail and run metrics come back
    again = LogIndex(log_folder, cache).refresh()
    assert again.stats == {"cached": 3, "scanned": 0, "dropped": 0}
    assert again.pending() == []
    assert again.run(RunKey(SUITE[0], "s0r0")).metrics["max_cross"] == 1.25

    # A changed file (size + mtime) is re-scanned; a deleted one is dropped
    with open(log_folder / SUITE[1], "a", encoding="utf-8", newline="\n") as fh:
        fh.write("[00:01:00.000] [LOG] appended\n")
    (log_folder / SUITE[2]).unlink()
    third = LogIndex(log_folder, cache).refresh()
    assert third.stats == {"cached": 1, "scanned": 1, "dropped": 1}
    assert third.pending() == [SUITE[1]]


def test_index_cache_keyed_by_name_not_folder(log_folder, tmp_path):
    """The same logs reached by another path (Windows over \\\\wsl.localhost) reuse the cache."""
    cache = tmp_path / "idx.json"
    idx = LogIndex(log_folder, cache).refresh()
    idx.scan_details_now()
    idx.save()
    other = tmp_path / "elsewhere"
    shutil.copytree(log_folder, other, copy_function=shutil.copy2)
    moved = LogIndex(other, cache).refresh()
    assert moved.stats["cached"] == 3 and moved.pending() == []


def test_index_version_mismatch_rebuilds(log_folder, tmp_path):
    cache = tmp_path / "idx.json"
    LogIndex(log_folder, cache).refresh().save()
    cache.write_text(cache.read_text(encoding="utf-8").replace('"version":', '"version":-1,"old":'),
                     encoding="utf-8")
    assert LogIndex(log_folder, cache).refresh().stats["scanned"] == 3


def test_runs_and_routes(log_folder, tmp_path):
    idx = LogIndex(log_folder, tmp_path / "idx.json").refresh()
    assert idx.routes() == ["suite/cruise_8ft"]
    idx.scan_details_now()
    runs = [r for _e, r in idx.iter_runs()]
    assert [r.key for r in runs] == [RunKey(n, "s0r0") for n in SUITE]
    assert all(r.analyzable and r.route == "suite/cruise_8ft" for r in runs)
    assert all(r.duration == pytest.approx(2.64, abs=0.05) for r in runs)
    assert NO_ROUTE not in idx.routes()


def test_builder_process_pool(qapp, log_folder, tmp_path):
    idx = LogIndex(log_folder, tmp_path / "idx.json").refresh()
    builder = IndexBuilder(idx, workers=2)
    done, batches = [], []
    builder.finished.connect(lambda: done.append(True))
    builder.updated.connect(batches.append)
    builder.start()
    wait_until(lambda: done, timeout=60)
    assert idx.pending() == []
    assert sorted(n for b in batches for n in b) == sorted(SUITE)
    assert (tmp_path / "idx.json").is_file()  # saved when finished
    assert LogIndex(log_folder, tmp_path / "idx.json").refresh().pending() == []


def test_log_files_skips_hidden_and_scripts(tmp_path):
    for name in ("a.txt", "b.log", ".imported.json", "splitter.py", "c"):
        (tmp_path / name).write_text("x", encoding="utf-8")
    (tmp_path / "d_split").mkdir()
    assert [p.name for p in index_scan.log_files(tmp_path)] == ["a.txt", "b.log", "c"]


def test_mtime_only_change_invalidates(log_folder, tmp_path):
    cache = tmp_path / "idx.json"
    LogIndex(log_folder, cache).refresh().save()
    p = log_folder / SUITE[0]
    st = p.stat()
    os.utime(p, ns=(st.st_atime_ns, st.st_mtime_ns + 10_000_000_000))
    assert LogIndex(log_folder, cache).refresh().stats["scanned"] == 1
