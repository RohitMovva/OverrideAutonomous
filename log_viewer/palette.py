"""Run colours: one per selected run, the same in the tree, field, lanes and tables.

Starts from the theme's cyan and purple and continues with hues chosen to stay
apart on the indigo background (all at least 6:1 against ``theme.BACKGROUND``).
A run keeps its slot while it stays selected; the 9th and later runs reuse the
palette with a dashed field trace (``style_for_slot``).
"""

from __future__ import annotations

from PyQt6.QtGui import QColor

RUN_COLORS = (
    "#4fd6ff",  # cyan (theme.CYAN)
    "#b57bff",  # purple (theme.PURPLE)
    "#ffb84f",  # amber
    "#5cf0a0",  # mint
    "#ff5fae",  # pink
    "#f2f27a",  # lemon
    "#ff8360",  # coral
    "#8fa2ff",  # periwinkle
)

#: Colour of the planned path (Goal:) on the field and of the mean line in lanes
PLANNED = "#e7e5f6"
#: Warning and error markers
WARNING = "#ffd24f"
ERROR = "#ff4f5e"


def color_for_slot(slot: int) -> QColor:
    return QColor(RUN_COLORS[slot % len(RUN_COLORS)])


def hex_for_slot(slot: int) -> str:
    return RUN_COLORS[slot % len(RUN_COLORS)]


def dashed_for_slot(slot: int) -> bool:
    """Past the palette, colours repeat; repeats draw dashed so they stay apart."""
    return slot >= len(RUN_COLORS)


# ------------------------------------------------------------------ lane series hues
# One run in the Lanes dock: every series gets its own hue, as in the planner's Motion
# dock (``motion_panel.SERIES_COLORS``, dark theme): cyan, purple, pink, green, lilac
# and grey are the planner's, the rest continue the same soft family. All read at
# 6:1 or better on ``theme.BACKGROUND``. Several runs: the run colour wins (above)
# and series are told apart by tone and line style.
HUES = {
    "cyan": "#4fd6ff",    # planner velocity, left wheel
    "purple": "#b57bff",  # planner right wheel
    "pink": "#f48fb1",    # planner yaw rate
    "green": "#aed581",   # planner acceleration
    "amber": "#ffcc80",
    "lilac": "#ce93d8",   # planner heading
    "teal": "#4db6ac",    # planner action marker
    "coral": "#ff8a65",
    "grey": "#b0bec5",    # planner distance
}
#: the order a lane's further series take hues in, after its own
HUE_ORDER = ("cyan", "purple", "pink", "green", "amber", "lilac", "teal", "coral", "grey")
#: a lane's own hues, its main series in order (the first is the lane's signature
#: colour: its toggle's dot). Left is cyan and right purple everywhere, as in the
#: planner's Wheels lane.
LANE_HUES = {
    "cross": ("pink",),
    "along": ("amber",),
    "heading": ("lilac",),
    "wheels": ("cyan", "purple"),
    "left_wheel": ("cyan",),
    "right_wheel": ("purple",),
    "voltage": ("cyan", "purple"),
    "pos_err": ("coral",),
    "speed": ("cyan",),
    "health_temp": ("cyan", "teal", "purple", "pink"),
    "health_current": ("cyan", "teal", "purple", "pink"),
    "health_power": ("cyan", "teal", "purple", "pink"),
    "health_volts": ("cyan", "teal", "purple", "pink"),
    "health_eff": ("cyan", "teal", "purple", "pink"),
    "health_batt_v": ("green",),
    "health_batt_a": ("amber",),
    "roller_rpm": ("amber", "coral", "pink"),
    "roller_current": ("amber", "coral", "pink"),
    "roller_prox": ("amber", "teal"),
    "roller_hue": ("amber", "teal"),
    "wall_raw_fb": ("cyan", "purple"),
    "wall_raw_lr": ("green", "amber"),
    "odo_enc_div": ("cyan", "purple"),
    "odo_enc_travel": ("cyan", "purple"),
    "odo_ff_fb_l": ("cyan", "teal"),
    "odo_ff_fb_r": ("purple", "pink"),
    "odo_imu_raw": ("lilac", "teal"),
    "odo_imu_diff": ("coral",),
    "ctl_demand_l": ("cyan", "teal"),
    "ctl_demand_r": ("purple", "pink"),
    "ctl_integral": ("cyan", "purple"),
    "ctl_scrub": ("pink",),
    "ctl_behind": ("amber",),
}
#: the first hue of a lane not listed above, by its group
GROUP_HUES = {
    "Path following": "cyan",
    "Lift": "green",
    "Roller / intake": "amber",
    "Chainbar": "teal",
    "Drive health": "cyan",
    "Wall sensors": "cyan",
    "Odometry internals": "lilac",
    "Drive controller": "coral",
}
#: series names that are a reference for the series before them (setpoint, plan):
#: drawn in that series' hue, dimmer, in their own (dashed) style
REFERENCE_NAMES = frozenset({"setpoint", "target", "planned", "profile", "ramped", "sp"})


def lane_hues(lane_id: str, group: str = "", own=None) -> list[str]:
    """The hues (#rrggbb) a lane's main series take in a single-run view, in order."""
    first = tuple(own) if own else LANE_HUES.get(lane_id) or (GROUP_HUES.get(group, "cyan"),)
    names = list(dict.fromkeys(first))
    names += [h for h in HUE_ORDER if h not in names]
    return [HUES.get(h, h) for h in names]


def lane_signature(lane_id: str, group: str = "", own=None) -> list[str]:
    """The hues a lane's toggle shows as dots (its own main series)."""
    first = tuple(own) if own else LANE_HUES.get(lane_id) or (GROUP_HUES.get(group, "cyan"),)
    return [HUES.get(h, h) for h in first]


def is_reference(name: str) -> bool:
    n = name.strip().lower()
    return n in REFERENCE_NAMES or n.endswith(" sp")


def dimmed(color: QColor, background: str, keep: float = 0.68) -> QColor:
    """``color`` blended toward the background: a reference line in its series' hue."""
    bg = QColor(background)
    out = QColor()
    out.setRgbF(*(keep * a + (1 - keep) * b for a, b in zip(color.getRgbF()[:3], bg.getRgbF()[:3])))
    return out
