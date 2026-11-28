"""Small helpers the subsystem lane modules share (UI thread: slicing only)."""

from __future__ import annotations

import numpy as np

from . import Series
from .subsystem_data import get


def stream(run, name: str):
    """The run's prepared stream (``subsystem_data.prepare``), or None."""
    return get(run, name)


def one(name, t, y, style="solid", band=True, shade=(), **extra) -> Series | None:
    """A Series, or None when y has no finite value (the run lacks that field).
    ``extra``: any other Series field (``categories``, ``events``, ``shade_color``,
    ``tone``)."""
    if y is None:
        return None
    y = np.asarray(y, dtype=float)
    if not len(y) or not np.isfinite(y).any():
        return None
    return Series(name, np.asarray(t, dtype=float), y, style=style, band=band,
                  shade=list(shade), **extra)


def names(d: dict, field: str, default) -> tuple:
    """The state names a log's codes use for one field (``d["names"]``, the vocabulary
    the parse built for that log: the firmware's, plus any name it met that is not
    listed), else the default vocabulary."""
    got = (d.get("names") or {}).get(field)
    return tuple(got) if got else tuple(default)


def codes_text(vocab) -> str:
    """"0 IDLE, 1 HEIGHT_MOVE, ..." for a lane description."""
    return ", ".join(f"{i} {name}" for i, name in enumerate(vocab))
