"""Extension docks. ``panel_classes()`` lists them for the main window.

Each panel lives in its own module and subclasses ``base.ViewerPanel``. A panel
module that fails to import is logged and skipped, so one broken panel never stops
the viewer.
"""

from __future__ import annotations

import importlib
import logging

logger = logging.getLogger(__name__)

#: (module, class name) of every extension dock, in View-menu order
PANELS = (
    ("log_viewer.panels.events", "EventsPanel"),
    ("log_viewer.panels.findings", "FindingsPanel"),
    ("log_viewer.panels.notes", "NotesPanel"),
)


def panel_classes() -> list[type]:
    out = []
    for module_name, class_name in PANELS:
        try:
            out.append(getattr(importlib.import_module(module_name), class_name))
        except Exception:
            logger.exception("Panel %s.%s failed to load", module_name, class_name)
    return out
