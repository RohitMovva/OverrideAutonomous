"""Import from Card, end to end on a fake card in tmp_path (never /mnt/sdcard).

The dialog is driven headlessly through ``card_import.run_import``: it opens
non-blocking (``QDialog.open``), so the test clicks its buttons and waits for the
worker thread's results on the event loop.
"""

from __future__ import annotations

import errno
import json
import os
import shutil
from pathlib import Path

import pytest
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QAction
from PyQt6.QtWidgets import QMainWindow

from log_viewer import card_import, card_scan, paths
from log_viewer.log_index import LogIndex

from .conftest import REAL_LOGS, wait_until

#: small real logs with one analyzable run each -> boot numbers on the fake card
CARD_LOGS = {501: "09182026-122.txt", 502: "09302026-556.txt", 503: "10242026-78.txt"}


@pytest.fixture
def card(tmp_path, monkeypatch) -> Path:
    c = tmp_path / "card"
    (c / "logs").mkdir(parents=True)
    (c / "routes").mkdir()
    for boot, name in CARD_LOGS.items():
        shutil.copyfile(REAL_LOGS / name, c / "logs" / f"boot_{boot:04d}.txt")
    monkeypatch.setenv(paths.CARD_ENV, str(c))
    return c


@pytest.fixture
def logs(tmp_path) -> Path:
    folder = tmp_path / "logs"
    folder.mkdir()
    return folder


@pytest.fixture
def ctx(qapp, logs, fresh_cache):
    from log_viewer.context import ViewerContext

    c = ViewerContext(LogIndex(logs))
    c.index.refresh()
    c.messages = []
    c.status_message.connect(lambda m, _ms: c.messages.append(m))
    yield c
    dlg = card_import.active_dialog()
    if dlg is not None:
        wait_until(lambda: not dlg.busy(), timeout=20)
        dlg._stop.set()
        dlg.reject()
    c.shutdown()


@pytest.fixture
def break_read(monkeypatch):
    """Make one card file raise EIO, the way a bad FAT cluster chain does (as in
    tests/test_import_logs.py)."""

    def _break(target: Path) -> None:
        real_read_text, real_open = Path.read_text, Path.open

        def fail(self):
            if self == target:
                raise OSError(errno.EIO, "Input/output error", str(self))

        def read_text(self, *args, **kwargs):
            fail(self)
            return real_read_text(self, *args, **kwargs)

        def open_(self, *args, **kwargs):
            fail(self)
            return real_open(self, *args, **kwargs)

        monkeypatch.setattr(Path, "read_text", read_text)
        monkeypatch.setattr(Path, "open", open_)

    return _break


def _open_dialog(ctx):
    card_import.run_import(ctx, None)
    dlg = card_import.active_dialog()
    assert dlg is not None and dlg.isVisible()
    wait_until(lambda: dlg.state != "reading", timeout=20)
    return dlg


def _rows(dlg):
    return [[dlg.table.topLevelItem(i).text(c) for c in range(dlg.table.columnCount())]
            for i in range(dlg.table.topLevelItemCount())]


# ---- card state ------------------------------------------------------------------


def test_card_status_explains_why_not(tmp_path, monkeypatch):
    monkeypatch.delenv(paths.CARD_ENV, raising=False)
    missing = tmp_path / "nope"
    ok, why = card_scan.card_status(missing, windows=False)
    assert not ok and "No SD card" in why
    empty = tmp_path / "empty"
    empty.mkdir()
    ok, why = card_scan.card_status(empty, windows=False)
    assert not ok and "Nothing is mounted" in why
    (empty / "routes").mkdir()
    # No logs/ folder is usable: the firmware then writes boots to the card root
    assert card_scan.card_status(empty, windows=False) == (True, "")
    (empty / "boot_0003.txt").write_text("[00:00:00.000] [LOG] Robot initialized\n", newline="\n")
    import import_logs
    assert [c.path.name for c in import_logs.find_card_logs(empty)] == ["boot_0003.txt"]
    assert card_scan.card_writable(empty)[0]
    (empty / "logs").mkdir()
    assert card_scan.card_status(empty, windows=False) == (True, "")
    # A Windows copy without LOG_VIEWER_CARD cannot see the WSL mount
    ok, why = card_scan.card_status(empty, windows=True)
    assert not ok and paths.CARD_ENV in why
    monkeypatch.setenv(paths.CARD_ENV, str(empty))
    assert card_scan.card_status(empty, windows=True) == (True, "")


def test_card_available_puts_the_reason_on_the_action(qapp, tmp_path, monkeypatch):
    win = QMainWindow()
    action = QAction(card_import.ACTION_TEXT, win)
    win.addAction(action)
    try:
        monkeypatch.setenv(paths.CARD_ENV, str(tmp_path / "nope"))
        assert card_import.card_available() is False
        assert "No SD card" in action.toolTip()
        (tmp_path / "nope" / "logs").mkdir(parents=True)
        assert card_import.card_available() is True
        assert action.toolTip() == card_import.ACTION_TIP
    finally:
        win.deleteLater()


def test_no_card_reports_in_status(ctx, tmp_path, monkeypatch):
    monkeypatch.setenv(paths.CARD_ENV, str(tmp_path / "nope"))
    card_import.run_import(ctx, None)
    assert card_import.active_dialog() is None
    assert ctx.messages and "Cannot import from the card" in ctx.messages[-1]


# ---- the dialog --------------------------------------------------------------------


def test_import_end_to_end(ctx, card, logs):
    dlg = _open_dialog(ctx)
    assert dlg.state == "ready"
    rows = _rows(dlg)
    assert [r[0] for r in rows] == ["boot 501", "boot 502", "boot 503"]
    assert rows[0][3] == "suite/arc_R24" and rows[1][3] == "close_fourpin"
    assert all(r[4] == "1" for r in rows)  # one trajectory run each
    assert "3 new boots" in dlg.headline.text()
    assert "0 already imported" in dlg.subline.text()
    assert not dlg.archive_box.isChecked() and dlg.archive_box.isEnabled()
    assert dlg.import_button.isEnabled() and dlg.import_button.text() == "Import 3 boots"
    # untick one: it stays on the card for next time
    dlg.table.topLevelItem(2).setCheckState(0, Qt.CheckState.Unchecked)
    assert dlg.import_button.text() == "Import 2 boots"

    dlg.import_button.click()
    wait_until(lambda: dlg.state == "done", timeout=30)
    date = card_scan.today_stamp()
    assert sorted(p.name for p in logs.glob("*.txt")) == [f"{date}-501.txt", f"{date}-502.txt"]
    assert (logs / f"{date}-501.txt").read_bytes() == (card / "logs" / "boot_0501.txt").read_bytes()
    registry = json.loads((logs / ".imported.json").read_text())
    assert registry[f"{date}-502.txt"]["source"] == "logs/boot_0502.txt"
    # card untouched (archive was off)
    assert sorted(p.name for p in (card / "logs").iterdir()) == [
        "boot_0501.txt", "boot_0502.txt", "boot_0503.txt"]
    # the index knows the new logs and their runs already (no background pass needed)
    entry = ctx.index.entries[f"{date}-502.txt"]
    assert entry.detail is not None and [r.route for r in entry.runs()] == ["close_fourpin"]
    assert "Imported 2 boots" in dlg.headline.text()
    assert any("Imported 2 boots from the card" in m for m in ctx.messages)
    assert dlg.newest == (f"{date}-502.txt", "s0r0")
    assert dlg.show_button.isVisible()
    dlg.show_button.click()
    assert ctx.selection.keys() == [(f"{date}-502.txt", "s0r0")]
    assert card_import.active_dialog() is None

    # Again: the one left behind is the only new boot
    dlg = _open_dialog(ctx)
    assert [r[0] for r in _rows(dlg)] == ["boot 503"]
    assert "2 already imported" in dlg.subline.text()


def test_nothing_new(ctx, card, logs):
    il = card_scan.import_logs_module()
    il.import_new(card, logs, "11102026")
    dlg = _open_dialog(ctx)
    assert dlg.headline.text() == "Nothing new on the card"
    assert "All 3 logs on the card are already imported" in dlg.message.text()
    assert not dlg.import_button.isEnabled()
    assert dlg.table.topLevelItemCount() == 0


def test_empty_logs_folder(ctx, card):
    for p in (card / "logs").iterdir():
        p.unlink()
    dlg = _open_dialog(ctx)
    assert dlg.headline.text() == "No logs on the card"
    assert not dlg.import_button.isEnabled()


def test_unreadable_file_is_reported_and_the_rest_import(ctx, card, logs, break_read):
    bad = card / "logs" / "boot_0501.txt"
    break_read(bad)
    dlg = _open_dialog(ctx)
    rows = _rows(dlg)
    assert [r[0] for r in rows] == ["boot 502", "boot 503", "boot 501"]
    assert rows[2][6].startswith("unreadable: 0 of ")
    assert "cannot be read" in dlg.message.text()
    assert dlg.import_button.text() == "Import 2 boots"
    dlg.import_button.click()
    wait_until(lambda: dlg.state == "done", timeout=30)
    date = card_scan.today_stamp()
    assert sorted(p.name for p in logs.glob("*.txt")) == [f"{date}-502.txt", f"{date}-503.txt"]
    text = dlg.message.text()
    size = bad.stat().st_size
    assert f"boot_0501.txt: Input/output error (0 of {size:,} B readable)" in text
    assert "fsck.vfat" in text
    assert any("1 unreadable" in m for m in ctx.messages)


def test_cancel_stops_between_files(ctx, card, logs, monkeypatch):
    il = card_scan.import_logs_module()
    real = il.import_new
    dlg = _open_dialog(ctx)
    calls = []

    def first_then_stop(*args, **kwargs):
        out = real(*args, **kwargs)
        calls.append(out)
        dlg._stop.set()  # what "Stop after this file" does, mid-file
        return out

    monkeypatch.setattr(il, "import_new", first_then_stop)
    dlg.import_button.click()
    wait_until(lambda: dlg.state == "done", timeout=30)
    assert len(calls) == 1
    assert dlg.result.cancelled and len(dlg.result.imported) == 1
    assert "(stopped)" in dlg.headline.text()
    assert len(list(logs.glob("*.txt"))) == 1
    # the registry is consistent: the next import lists only the two left
    dlg.reject()
    monkeypatch.setattr(il, "import_new", real)
    dlg = _open_dialog(ctx)
    assert [r[0] for r in _rows(dlg)] == ["boot 502", "boot 503"]


def test_stop_button_and_close_wait_for_the_current_file(ctx, card, monkeypatch):
    import threading

    il = card_scan.import_logs_module()
    real = il.import_new
    gate = threading.Event()

    def slow(*args, **kwargs):
        gate.wait(10)
        return real(*args, **kwargs)

    monkeypatch.setattr(il, "import_new", slow)
    dlg = _open_dialog(ctx)
    dlg.import_button.click()
    assert dlg.state == "importing"
    assert dlg.cancel_button.text() == "Stop after this file"
    dlg.cancel_button.click()
    dlg.reject()  # closing mid-copy is refused until the file is done
    assert dlg.isVisible()
    gate.set()
    wait_until(lambda: dlg.state == "done", timeout=30)
    assert len(dlg.result.imported) == 1 and dlg.result.cancelled


def test_archive_moves_imported_files(ctx, card, logs):
    dlg = _open_dialog(ctx)
    dlg.table.topLevelItem(0).setCheckState(0, Qt.CheckState.Unchecked)
    dlg.archive_box.setChecked(True)
    dlg.import_button.click()
    wait_until(lambda: dlg.state == "done", timeout=30)
    assert sorted(p.name for p in (card / "logs" / "imported").iterdir()) == [
        "boot_0502.txt", "boot_0503.txt"]
    assert sorted(p.name for p in (card / "logs").glob("*.txt")) == ["boot_0501.txt"]
    assert "Moved 2 to logs/imported/" in dlg.subline.text()


@pytest.mark.skipif(os.name == "nt" or (hasattr(os, "geteuid") and os.geteuid() == 0),
                    reason="needs POSIX permissions as a normal user")
def test_read_only_card_disables_archive(ctx, card, logs):
    (card / "logs").chmod(0o555)
    try:
        dlg = _open_dialog(ctx)
        assert not dlg.archive_box.isEnabled() and not dlg.archive_box.isChecked()
        assert "read-only" in dlg.archive_box.toolTip()
        dlg.import_button.click()  # importing still works: it only reads the card
        wait_until(lambda: dlg.state == "done", timeout=30)
        assert len(list(logs.glob("*.txt"))) == 3
    finally:
        (card / "logs").chmod(0o755)


@pytest.mark.skipif(os.name == "nt" or (hasattr(os, "geteuid") and os.geteuid() == 0),
                    reason="needs POSIX permissions as a normal user")
def test_unwritable_log_folder_is_reported(ctx, card, logs):
    logs.chmod(0o555)
    try:
        dlg = _open_dialog(ctx)
        dlg.import_button.click()
        wait_until(lambda: dlg.state == "done", timeout=30)
        assert dlg.result.error.startswith("Stopped at boot_0501.txt")
        assert "Nothing imported" in dlg.headline.text()
        assert dlg.result.error in dlg.message.text()
    finally:
        logs.chmod(0o755)
