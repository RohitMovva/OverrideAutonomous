"""Notes and tags: the store (file format, atomic writes, two viewers on one file), the
Notes dock, and the Library's tag display, tag filter, Hide excluded and search."""

from __future__ import annotations

import json
import os
import time

import pytest
from PyQt6.QtCore import Qt

from log_viewer import notes_store
from log_viewer.log_index import LogEntry, LogIndex, RunKey
from log_viewer.notes_store import EXCLUDE, LOG_LABEL, STAR, NotesStore

from .conftest import SUITE, wait_until

KEYS = [RunKey(n, "s0r0") for n in SUITE]


# ---- store -------------------------------------------------------------------------


def test_round_trip_and_format(tmp_path):
    path = tmp_path / "run_notes.json"
    s = NotesStore(path)
    s.set_note(("b.txt", "s0r1"), "clipped the goal\nsecond line")
    s.add_tag([("b.txt", "s0r1")], "field B")
    s.add_tag([("b.txt", "s0r1")], " low   battery ")
    s.add_tag([("a.txt", "s0r0")], "good baseline")
    s.set_note(("a.txt", LOG_LABEL), "new battery")
    s.add_tag([("a.txt", LOG_LABEL)], "field A")

    again = NotesStore(path)
    assert again.get(("b.txt", "s0r1")).text == "clipped the goal\nsecond line"
    assert again.get(("b.txt", "s0r1")).tags == ("field B", "low battery")
    # effective tags include the whole log's
    assert again.tags(("a.txt", "s0r0")) == ("field A", "good baseline")
    assert again.has_text(("a.txt", "s0r0"))  # from the log note
    assert "new battery" in again.search_text(("a.txt", "s0r0"))

    raw = path.read_bytes()
    assert b"\r" not in raw and raw.endswith(b"}\n")
    data = json.loads(raw)
    assert data["format"] == "log-viewer-notes" and data["version"] == 1
    assert list(data["logs"]) == ["a.txt", "b.txt"]
    assert list(data["logs"]["a.txt"]) == ["*", "s0r0"]
    assert data["logs"]["b.txt"]["s0r1"] == {"note": "clipped the goal\nsecond line",
                                             "tags": ["field B", "low battery"]}
    # one key per line: a diff of one tag is one line
    assert '      "tags": [\n' in raw.decode()


def test_stable_ordering_whatever_the_edit_order(tmp_path):
    a, b = NotesStore(tmp_path / "a.json"), NotesStore(tmp_path / "b.json")
    edits = [(("z.txt", "s0r0"), "zeta"), (("a.txt", "s1r0"), "alpha"), (("a.txt", "s0r0"), "x")]
    for key, text in edits:
        a.set_note(key, text)
        a.add_tag([key], "t2")
        a.add_tag([key], "T1")
    for key, text in reversed(edits):
        b.add_tag([key], "T1")
        b.add_tag([key], "t2")
        b.set_note(key, text)
    assert (tmp_path / "a.json").read_text() == (tmp_path / "b.json").read_text()
    # emptying a run removes it from the file
    for key, _ in edits:
        a.set_note(key, "")
        a.set_tags(key, [])
    assert json.loads((tmp_path / "a.json").read_text())["logs"] == {}


def test_tags_are_normalized_and_deduped(tmp_path):
    s = NotesStore(tmp_path / "n.json")
    k = ("x.txt", "s0r0")
    s.add_tag([k], "field B")
    s.add_tag([k], "FIELD   b")  # same tag, existing spelling wins
    assert s.get(k).tags == ("field B",)
    s.add_tag([("y.txt", "s0r0")], "Field b")
    assert s.get(("y.txt", "s0r0")).tags == ("field B",)
    assert notes_store.parse_tags("a, b ,, c d") == ["a", "b", "c d"]
    # star and exclude are exclusive
    s.add_tag([k], STAR)
    s.add_tag([k], EXCLUDE)
    assert s.is_excluded(k) and not s.is_starred(k)
    assert s.toggle_tag(k, STAR) is True
    assert s.is_starred(k) and not s.is_excluded(k)
    assert s.toggle_tag(k, STAR) is False
    assert s.tag_counts()["field B"] == 2


def test_atomic_write_keeps_the_old_file(tmp_path, monkeypatch):
    path = tmp_path / "n.json"
    s = NotesStore(path)
    s.set_note(("a.txt", "s0r0"), "first")
    before = path.read_bytes()
    errors = []
    s.save_error.connect(errors.append)

    def boom(src, dst):
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(notes_store.os, "replace", boom)
    s.set_note(("a.txt", "s0r0"), "second")
    assert path.read_bytes() == before
    assert [p.name for p in tmp_path.iterdir()] == ["n.json"]  # no temp file left
    assert errors and "No space left" in errors[-1] and "No space left" in s.last_error
    assert s.get(("a.txt", "s0r0")).text == "second"  # kept in memory
    monkeypatch.undo()
    s.set_note(("a.txt", "s0r0"), "third")
    assert errors[-1] == "" and json.loads(path.read_text())["logs"]["a.txt"]["s0r0"]["note"] == "third"


def test_two_viewers_on_one_file_keep_each_others_edits(tmp_path):
    path = tmp_path / "n.json"
    wsl, win = NotesStore(path), NotesStore(path)
    wsl.set_note(("a.txt", "s0r0"), "from WSL")
    time.sleep(0.01)
    win.set_note(("b.txt", "s0r0"), "from Windows")  # re-reads first: WSL's edit survives
    wsl.add_tag([("a.txt", "s0r0")], "field B")
    final = NotesStore(path)
    assert final.get(("a.txt", "s0r0")) == notes_store.Note("from WSL", ("field B",))
    assert final.get(("b.txt", "s0r0")).text == "from Windows"
    seen = []
    win.changed.connect(seen.append)
    assert win.reload_if_changed() is True
    assert seen == [None] and win.get(("a.txt", "s0r0")).tags == ("field B",)
    assert win.reload_if_changed() is False


def test_corrupt_file_is_not_overwritten_with_nothing(tmp_path):
    path = tmp_path / "n.json"
    path.write_text("{ not json", encoding="utf-8")
    s = NotesStore(path)
    assert s.keys() == []


def test_location_beside_the_logs_and_env_override(tmp_path, monkeypatch):
    monkeypatch.delenv(notes_store.NOTES_ENV, raising=False)
    assert notes_store.notes_path(tmp_path) == tmp_path / "run_notes.json"
    assert notes_store.store_for(tmp_path) is notes_store.store_for(tmp_path)
    monkeypatch.setenv(notes_store.NOTES_ENV, str(tmp_path / "elsewhere.json"))
    assert notes_store.notes_path(tmp_path) == tmp_path / "elsewhere.json"
    # never picked up as a log by the index
    (tmp_path / "run_notes.json").write_text("{}\n")
    from log_viewer import index_scan
    assert index_scan.log_files(tmp_path) == []


# ---- Library -----------------------------------------------------------------------


@pytest.fixture
def ctx(qapp, log_folder, fresh_cache, monkeypatch):
    from log_viewer.context import ViewerContext

    monkeypatch.delenv(notes_store.NOTES_ENV, raising=False)
    c = ViewerContext(LogIndex(log_folder))
    c.index.refresh()
    c.index.scan_details_now()
    yield c
    c.shutdown()


@pytest.fixture
def library(ctx):
    from log_viewer.widgets.library import LibraryWidget

    lib = LibraryWidget(ctx)
    lib.resize(400, 600)
    lib.show()
    lib.rebuild()
    lib.tree.expandAll()
    yield lib
    lib.close()
    lib.deleteLater()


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


def test_library_shows_and_filters_by_tags(library, ctx):
    from log_viewer.widgets.library import ROLE_BADGES, TAG_NOTED, TAG_STAR, TAG_UNTAGGED

    lib = library
    store = notes_store.store_for_context(ctx)
    assert store.path == ctx.index.folder / "run_notes.json"
    store.add_tag([KEYS[0]], "field B")
    store.add_tag([KEYS[1]], "field B")
    store.add_tag([KEYS[1]], STAR)
    store.add_tag([KEYS[2]], EXCLUDE)
    store.set_note(KEYS[2], "Robot hit the wall at the start")
    # rows update in place, without a rebuild
    badges = lib._run_items[KEYS[1]].data(ROLE_BADGES)
    assert badges == (True, False, False, ("field B", "star"))
    assert lib._run_items[KEYS[2]].data(ROLE_BADGES)[1:3] == (True, True)
    assert "Robot hit the wall" in lib._run_items[KEYS[2]].toolTip()

    labels = [lib.tag_combo.itemText(i) for i in range(lib.tag_combo.count())]
    assert "field B  (2)" in labels and "exclude  (1)" in labels
    lib.set_tag_filter("Field B")
    assert sorted(_visible_runs(lib)) == sorted(KEYS[:2])
    lib.set_tag_filter(TAG_STAR)
    assert _visible_runs(lib) == [KEYS[1]]
    lib.set_tag_filter(TAG_NOTED)
    assert _visible_runs(lib) == [KEYS[2]]
    store.set_note(KEYS[0], "battery 12.4 V")
    assert sorted(_visible_runs(lib)) == sorted([KEYS[0], KEYS[2]])  # refilters live
    lib.set_tag_filter(TAG_UNTAGGED)
    assert _visible_runs(lib) == []
    lib.set_tag_filter("")
    assert len(_visible_runs(lib)) == 3

    lib.excluded_box.setChecked(True)
    assert KEYS[2] not in _visible_runs(lib) and len(_visible_runs(lib)) == 2
    assert "1 excluded hidden" in lib.summary.text()
    store.remove_tag([KEYS[2]], EXCLUDE)
    assert KEYS[2] in _visible_runs(lib)
    state = lib.filter_state()
    assert state["hide_excluded"] is True and state["tag"] == ""

    # a full rebuild keeps all of it
    lib.rebuild()
    assert lib._run_items[KEYS[1]].data(ROLE_BADGES)[0] is True
    lib.grab()  # paint the delegate once (chips, star, struck-through rows)


def test_library_search_hits_tags_and_notes(library, ctx):
    lib = library
    store = notes_store.store_for_context(ctx)
    store.set_note(KEYS[1], "Wheel slipped on the second turn")
    store.add_tag([KEYS[0]], "low battery")
    store.set_note((KEYS[2].log, LOG_LABEL), "Field B, old tiles")
    for text, want in (("slipped", [KEYS[1]]), ("low battery", [KEYS[0]]),
                       ("old tiles", [KEYS[2]]), ("cruise slipped", [KEYS[1]])):
        lib.search.setText(text)
        lib._apply_filters()
        assert _visible_runs(lib) == want, text


def test_library_click_targets_notes(library, ctx):
    store = notes_store.store_for_context(ctx)
    got = []
    store.focus_requested.connect(got.append)
    item = library._run_items[KEYS[1]]
    library._on_clicked(library.proxy.mapFromSource(item.index()))
    assert got == [KEYS[1]]


def test_library_rebuild_stays_fast_with_notes(qapp, tmp_path, fresh_cache, monkeypatch):
    """1,500 logs, every third one with notes: the rebuild is not slowed by notes."""
    from log_viewer.context import ViewerContext
    from log_viewer.widgets.library import LibraryWidget

    monkeypatch.delenv(notes_store.NOTES_ENV, raising=False)
    index = LogIndex(tmp_path)
    for i in range(1500):
        name = f"10{(i % 28) + 1:02d}2026-{i}.txt"
        index.entries[name] = LogEntry(
            name=name, size=1, mtime_ns=1, day=f"2026-10-{(i % 28) + 1:02d}", boot=i, suffix="",
            route_head="skills", detail={"runs": [{
                "label": "s0r0", "route": f"route{i % 12}", "t_start": 0.0, "t_end": 10.0,
                "ticks": 1000, "completed": True, "warnings": 0, "errors": 0,
                "analyzable": True}], "streams": []})
    ctx = ViewerContext(index)
    lib = LibraryWidget(ctx)
    t0 = time.perf_counter()
    lib.rebuild()
    bare = time.perf_counter() - t0
    store = notes_store.store_for(tmp_path)
    store._data = {(n, "s0r0"): notes_store.Note("note", ("field B", "low battery"))
                   for n in list(index.entries)[::3]}
    t0 = time.perf_counter()
    lib.rebuild()
    with_notes = time.perf_counter() - t0
    assert len(lib._run_items) == 1500
    assert with_notes < bare * 1.6 + 0.15, (bare, with_notes)
    lib.excluded_box.setChecked(True)
    lib.set_tag_filter("field b")
    assert len(_visible_runs(lib)) == 500
    ctx.shutdown()
    lib.deleteLater()


# ---- Notes dock --------------------------------------------------------------------


@pytest.fixture
def panel(ctx):
    from log_viewer.panels.base import connect_panel
    from log_viewer.panels.notes import NotesPanel

    p = NotesPanel(ctx)
    connect_panel(p, ctx)
    p.resize(430, 700)
    p.show()
    yield p
    p.close()
    p.deleteLater()


def test_notes_panel_edits_autosave(panel, ctx):
    p = panel
    store = p.store
    assert p.placeholder.isVisible() and not p.editor.isVisible()
    store.focus_requested.emit(KEYS[0])  # a Library click, run not even checked
    assert p.target == KEYS[0] and p.editor.isVisible()
    assert "suite/cruise_8ft" in p.subtitle.text()

    p.note_edit.setPlainText("Started 1 in off the wall")
    assert store.get(KEYS[0]).text == ""  # debounced
    wait_until(lambda: store.get(KEYS[0]).text == "Started 1 in off the wall", timeout=3)
    on_disk = json.loads(store.path.read_text())
    assert on_disk["logs"][KEYS[0].log]["s0r0"]["note"] == "Started 1 in off the wall"

    p.tag_entry.setText("field B, bad start")
    p.tag_entry.returnPressed.emit()
    assert store.get(KEYS[0]).tags == ("bad start", "field B")
    from log_viewer.notes_widgets import Chip

    chips = {c.tag: c for c in p.quick_box.findChildren(Chip)}
    assert chips["field B"].isChecked() and not chips["low battery"].isChecked()
    chips["low battery"].click()
    assert "low battery" in store.get(KEYS[0]).tags
    p.star_button.click()
    assert store.is_starred(KEYS[0]) and p.star_button.isChecked()
    p.exclude_button.click()
    assert store.is_excluded(KEYS[0]) and not store.is_starred(KEYS[0])
    assert not p.star_button.isChecked()
    removable = [c for c in p.tags_box.findChildren(Chip) if c.removable]
    next(c for c in removable if c.tag == "bad start").click()
    assert "bad start" not in store.get(KEYS[0]).tags
    # completion offers tags already used
    assert "field B" in p._tag_model.stringList()

    # unsaved text is flushed when the target changes
    p.note_edit.setPlainText("typed then switched")
    p.log_edit.setPlainText("every run of this boot")
    store.focus_requested.emit(KEYS[1])
    assert store.get(KEYS[0]).text == "typed then switched"
    assert store.log_note(KEYS[0].log).text == "every run of this boot"
    assert p.note_edit.toPlainText() == ""


def test_notes_panel_multi_selection_and_bulk_tag(panel, ctx):
    p = panel
    store = p.store
    store.set_note(KEYS[1], "the good one")
    ctx.selection.set_keys(KEYS)
    assert p.multi.isVisible()
    assert p.multi_rows.count() == 3
    texts = [p.multi_rows.itemAt(i).widget().text() for i in range(3)]
    assert "the good one" in texts[1] and "no notes" in texts[0]
    p.bulk_entry.setText("field A")
    p.bulk_add.click()
    assert all("field A" in store.tags(k) for k in KEYS)
    texts = [p.multi_rows.itemAt(i).widget().text() for i in range(3)]
    assert all("field A" in t for t in texts)
    p.bulk_entry.setText("field A")
    p.bulk_remove.click()
    assert not any("field A" in store.tags(k) for k in KEYS)
    # clicking a row's name edits that run
    p.multi_rows.itemAt(2).widget().linkActivated.emit("2")
    assert p.target == KEYS[2]
    ctx.selection.set_keys(KEYS[:1])
    assert not p.multi.isVisible()


def test_notes_file_written_by_another_viewer_shows_up(panel, ctx):
    p = panel
    store = p.store
    store.focus_requested.emit(KEYS[0])
    other = NotesStore(store.path)
    time.sleep(0.01)
    other.set_note(KEYS[0], "written on Windows")
    p._poll_file()
    assert p.note_edit.toPlainText() == "written on Windows"
