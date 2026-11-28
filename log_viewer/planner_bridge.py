"""The planner's look, borrowed: theme, title bar, field images and tile tint.

The viewer must look like the path planner, so it imports the planner's own modules
from its checkout (``paths.planner_root()``: ``../VexAutonomousPlanner`` or
``$LOG_VIEWER_PLANNER``) instead of copying them.
Everything the viewer needs from the planner goes through this module, so a rename
on the planner side breaks one file here.

The planner's ``src`` has top-level packages named ``gui``, ``utilities`` and
``splines``. Its folder is appended to ``sys.path`` (never prepended), and
``load()`` checks that ``gui`` and ``utilities`` really came from the planner: if
something else of that name was imported first, it fails with a clear message
rather than theming the window from the wrong module.

Re-exported (after ``load()``):

- ``theme``: the planner's ``gui.theme`` module (colours such as ``theme.CYAN``,
  ``theme.BACKGROUND``; ``theme.apply()``; ``theme.style_native_frame(window)``)
- ``title_bar``: ``gui.title_bar`` (``wanted()``, ``install(window)``,
  ``paint_border(window)``)
- ``FIELDS``, ``FIELD_IMAGE_PX``, ``FIELD_IMAGE_IN``: ``utilities.field_scale``
- ``tint_image``: ``utilities.field_tint.tint_image``
- ``field_image_path(name)``, ``icon_path()``
- ``polygons``: ``gui.polygons`` (numpy points to a QPolygonF in one copy)
- ``Section``: ``gui.section.Section`` (the Optimize page's collapsible block)
- ``robot_size()``: (width, length) in inches from the planner's ``config.yaml``
  (``robot.width`` / ``robot.length``), the footprint its canvas draws
"""

from __future__ import annotations

import sys
from pathlib import Path

from . import paths


class PlannerMissing(RuntimeError):
    """The planner checkout (or one of its modules) is not where the viewer expects."""


theme = None
title_bar = None
FIELDS: dict = {}
FIELD_IMAGE_PX = 2000
FIELD_IMAGE_IN = 0.0
tint_image = None
polygons = None
Section = None

#: Robot footprint when the planner's config.yaml cannot be read (its own defaults)
DEFAULT_ROBOT_WIDTH = 16.0
DEFAULT_ROBOT_LENGTH = 15.0


def _check_origin(module_name: str) -> None:
    module = sys.modules.get(module_name)
    if module is None:
        return
    origin = getattr(module, "__file__", None) or next(iter(getattr(module, "__path__", [])), None)
    if origin is None or not Path(origin).resolve().is_relative_to(paths.planner_src().resolve()):
        raise PlannerMissing(
            f"A module named '{module_name}' was imported from {origin}, not from the "
            f"planner ({paths.planner_src()}). The viewer borrows the planner's '{module_name}' "
            "package; rename the clashing module or import log_viewer first."
        )


def load() -> None:
    """Import the planner modules (idempotent). Raises PlannerMissing."""
    global theme, title_bar, FIELDS, FIELD_IMAGE_PX, FIELD_IMAGE_IN, tint_image, polygons, Section
    if theme is not None:
        return
    planner_src = paths.planner_src()
    if not (planner_src / "gui" / "theme.py").is_file():
        raise PlannerMissing(
            f"The path planner was not found at {paths.planner_root()}.\n"
            "The log viewer uses the planner's theme and field images, and expects the "
            "VexAutonomousPlanner checkout beside OverrideAutonomous, or $LOG_VIEWER_PLANNER "
            "pointing at it."
        )
    for name in ("gui", "utilities"):
        _check_origin(name)
    src = str(planner_src)
    if src not in sys.path:
        sys.path.append(src)
    try:
        from gui import theme as _theme  # noqa: PLC0415
        from gui import title_bar as _title_bar  # noqa: PLC0415
        from gui import polygons as _polygons  # noqa: PLC0415
        from gui.section import Section as _Section  # noqa: PLC0415
        from utilities import field_scale, field_tint  # noqa: PLC0415
    except ImportError as exc:  # qdarktheme missing, or the planner moved things
        raise PlannerMissing(
            f"Could not import the planner's theme modules from {planner_src}: {exc}\n"
            "Install the viewer's requirements (tests/requirements.txt) into the venv."
        ) from exc
    for name in ("gui", "utilities"):
        _check_origin(name)
    theme = _theme
    title_bar = _title_bar
    FIELDS = dict(field_scale.FIELDS)
    FIELD_IMAGE_PX = field_scale.FIELD_IMAGE_PX
    FIELD_IMAGE_IN = field_scale.FIELD_IMAGE_IN
    tint_image = field_tint.tint_image
    polygons = _polygons
    Section = _Section


def field_image_path(field_name: str) -> Path:
    """The image for a planner field name ("Override Match" / "Override Skills")."""
    load()
    image = FIELDS.get(field_name, next(iter(FIELDS.values())))
    return paths.planner_assets() / image


def icon_path() -> Path:
    """The team icon the planner uses for its window."""
    for name in ("team_icon.png", "team_icon.ico"):
        path = paths.planner_assets() / name
        if path.is_file():
            return path
    return paths.planner_assets() / "team_icon.png"


def _config_robot_block(text: str) -> dict:
    """``robot:`` scalars of a YAML file, read without a YAML library (the Windows
    copy has none): the top-level ``robot:`` key, then its one-level children."""
    out: dict = {}
    inside = False
    child_indent = None
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip())
        if indent == 0:
            inside = line.strip() == "robot:"
            child_indent = None
            continue
        if not inside:
            continue
        if child_indent is None:
            child_indent = indent
        if indent != child_indent or ":" not in line:
            continue
        key, _, value = line.strip().partition(":")
        out[key.strip()] = value.strip()
    return out


def robot_size() -> tuple[float, float]:
    """(width, length) of the robot in inches, from the planner's config.yaml (the
    footprint its canvas draws: width along the heading, as ``RobotVisualizer``'s
    rect is width wide on its local x, where the front marker points). Falls back
    to 16 x 15 in, the planner's defaults."""
    path = paths.planner_root() / "config.yaml"
    try:
        block = _config_robot_block(path.read_text(encoding="utf-8"))
        width = float(block.get("width", DEFAULT_ROBOT_WIDTH))
        length = float(block.get("length", DEFAULT_ROBOT_LENGTH))
    except (OSError, ValueError):
        return DEFAULT_ROBOT_WIDTH, DEFAULT_ROBOT_LENGTH
    if not (0 < width < 60 and 0 < length < 60):
        return DEFAULT_ROBOT_WIDTH, DEFAULT_ROBOT_LENGTH
    return width, length
