"""Import from Card: pull new boot logs off the SD card into the log folder.

The main window owns the "Import from Card" action (File menu and toolbar), enables
it from ``card_available()`` each time the File menu opens or the toolbar refreshes,
and calls ``run_import(ctx, parent)`` when it is triggered.

``run_import`` opens ``card_dialog.CardImportDialog`` (window-modal, non-blocking):
it reads the card in a worker thread and lists the boots that are not imported yet
(boot, size, program, route, runs, length, warnings, from ``import_logs.summarize``)
with the already-imported count. Import copies the ticked boots one at a time with
``tests/import_logs.py``'s ``import_new`` (``card_scan.import_files``) off the UI
thread, with progress and a Stop that lands between files. Unreadable files (a
damaged FAT chain) are reported with their readable byte count, as the CLI does,
and the healthy ones still import. "Move imported boots to logs/imported/ on the
card" is offered unticked, and disabled on a read-only card. Afterwards the index
is refreshed (with the new logs' runs already scanned), the status bar reports the
counts, and Show Newest Run checks the newest run and reveals it in the Library.

The card is ``paths.card_dir()`` (``$LOG_VIEWER_CARD``, default /mnt/sdcard). On
Windows the card is only used when ``$LOG_VIEWER_CARD`` is set; otherwise the action
is disabled and its tooltip says why (``card_scan.card_status``).
"""

from __future__ import annotations

import logging

from . import card_scan, paths

logger = logging.getLogger(__name__)

ACTION_TEXT = "Import from Card"
ACTION_TIP = "Copy new boot logs from the SD card into the log folder"

#: the open dialog (tests drive it; one at a time)
_active = None


def card_status() -> tuple[bool, str]:
    """(usable, reason it is not). Cheap: a few stats on the card."""
    return card_scan.card_status(paths.card_dir())


def card_available() -> bool:
    """Whether the action should be enabled (a card is mounted with a logs/ folder).

    Also puts the reason on the action's tooltip, so a disabled toolbar button says
    why (the window only toggles enabled).
    """
    try:
        ok, why = card_status()
    except Exception:
        logger.exception("card_status failed")
        ok, why = False, "The card could not be checked (see viewer.log)"
    _set_action_tip(ACTION_TIP if ok else f"{ACTION_TEXT}: {why}")
    return ok


def _set_action_tip(tip: str) -> None:
    try:
        from PyQt6.QtGui import QAction  # noqa: PLC0415
        from PyQt6.QtWidgets import QApplication  # noqa: PLC0415

        app = QApplication.instance()
        if app is None:
            return
        for top in app.topLevelWidgets():
            for action in top.findChildren(QAction):
                if action.text() == ACTION_TEXT and action.toolTip() != tip:
                    action.setToolTip(tip)
                    action.setStatusTip(tip)
    except Exception:
        logger.exception("Could not update the import action's tooltip")


def active_dialog():
    """The Import from Card dialog if one is open (tests)."""
    return _active


def run_import(ctx, parent=None) -> None:
    """The user asked to import from the card. ``ctx`` is the ViewerContext,
    ``parent`` the main window (for dialogs)."""
    global _active
    ok, why = card_status()
    if not ok:
        ctx.status(f"Cannot import from the card: {why}", 10000)
        return
    if _active is not None:
        try:
            if _active.isVisible():
                _active.raise_()
                _active.activateWindow()
                return
        except RuntimeError:  # deleted
            pass
    from .card_dialog import CardImportDialog  # noqa: PLC0415

    dialog = CardImportDialog(ctx, paths.card_dir(), parent)
    _active = dialog

    def forget(*_):
        global _active
        if _active is dialog:
            _active = None
    dialog.finished.connect(forget)
    dialog.open()
