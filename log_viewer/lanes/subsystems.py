"""Subsystem lanes: lift, roller / intake, chainbar, drive health, wall sensors and
odometry internals, each group in its own module beside this one.

Every lane is hidden by default and returns no series for a run whose log lacks its
stream (the streams changed over the season; old logs simply lack some). The raw log
is parsed once per log, not once per lane: every lane that needs a subsystem stream
names ``subsystem_data.prepare`` as its ``prepare``, which runs the
``tests/log_analysis`` parsers once (cached on disk per log name + size + mtime),
slices each stream to the run's window and keeps the result in
``run.extras["subsys"]``. ``series(run)`` then only picks arrays out of it.

Module map: ``subsystem_data`` (parse, cache, per-run slicing), ``subsystem_series``
(small Series helpers), ``lift``, ``roller``, ``chainbar``, ``drive_health``,
``walls``, ``odometry``, ``controller`` (each defines ``lanes()``; ``controller`` reads
the DRIVECTL arrays ``RunData`` carries, so it needs no ``prepare``).
"""

from __future__ import annotations

from . import Lane

_MODULES = ("lift", "roller", "chainbar", "drive_health", "walls", "odometry", "controller")
#: the stream every lane of a group reads (``index_scan.STREAMS``), for the "not logged
#: by this log's firmware" note; odometry and controller lanes set their own
_GROUP_STREAMS = {"lift": ("lift",), "roller": ("roller",), "chainbar": ("chainbar",),
                  "drive_health": ("health",), "walls": ("walls",)}


def lanes() -> list[Lane]:
    import importlib  # noqa: PLC0415
    import logging  # noqa: PLC0415

    out: list[Lane] = []
    for name in _MODULES:
        try:
            module = importlib.import_module(f"{__package__}.{name}")
            for lane in module.lanes():
                if not lane.streams and name in _GROUP_STREAMS:
                    lane.streams = _GROUP_STREAMS[name]
                out.append(lane)
        except Exception:  # one broken group never hides the others
            logging.getLogger(__name__).exception("Subsystem lane module %s failed", name)
    return out
