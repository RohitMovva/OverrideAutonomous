"""The Lanes dock's toolbar, laid out as the planner's Motion dock
(``gui/motion_panel.py``): back to the start and play / pause, the Robot Preview
toggle, then one flat checkable button per lane with its colour dots (pressed =
shown), then the cursor readout on the right.

The viewer has about 50 lanes to the planner's six, so:

- the path-following lanes and every shown lane are toggle buttons in the row;
- each subsystem group (Lift, Roller / intake, ...) is one compact menu button that
  lists its lanes as checkable entries with their dots, and shows how many are on;
- when the row is too narrow, the lowest-priority buttons move into a "More" menu
  instead of clipping or widening the dock (shown lanes are kept longest).

Every lane is one checkable ``QAction`` (``LanesView.lane_actions``) shared by its
row button, its group menu and the More menu, so all three always agree.
"""

from __future__ import annotations

import logging

from PyQt6.QtCore import QPointF, QRectF, QSize, Qt
from PyQt6.QtGui import QAction, QColor, QIcon, QPainter, QPen, QPixmap, QPolygonF
from PyQt6.QtWidgets import (
    QCheckBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMenu,
    QSizePolicy,
    QStyle,
    QToolButton,
    QWidget,
)

from .. import palette
from ..planner_bridge import theme

logger = logging.getLogger(__name__)

PATH_GROUP = "Path following"
#: shortest the readout gets before buttons move into More
READOUT_MIN = 70
#: longest a lane button's text gets (the full title is in its tooltip)
BUTTON_TEXT_MAX = 150
#: menu buttons: the arrow at the right, centred on the text (the theme's own rule
#: offsets it 6 px down, under the baseline)
MENU_BUTTON_QSS = ("QToolButton { padding: 5px 18px 5px 5px; }"
                   "QToolButton::menu-indicator { subcontrol-origin: padding;"
                   " subcontrol-position: right center; top: 0px; left: 0px; right: 3px;"
                   " width: 14px; height: 14px; }")


def dots_icon(colors, size: int = 12) -> QIcon:
    """The planner's lane icon: one 8 px dot per colour, side by side
    (``MotionPanel._lane_icon``)."""
    colors = list(colors)[:4] or [theme.MUTED]
    dpr = 2.0
    w = 10 * len(colors) + 2
    pm = QPixmap(int(w * dpr), int(size * dpr))
    pm.setDevicePixelRatio(dpr)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    try:
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(Qt.PenStyle.NoPen)
        top = (size - 8) / 2
        for k, c in enumerate(colors):
            p.setBrush(QColor(c))
            p.drawEllipse(QRectF(1 + 10 * k, top, 8, 8))
    finally:
        p.end()
    return QIcon(pm)


def robot_icon() -> QIcon:
    """The field's robot preview in small (the planner's ``MotionPanel._robot_icon``)."""
    dpr = 2.0
    pm = QPixmap(int(16 * dpr), int(16 * dpr))
    pm.setDevicePixelRatio(dpr)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    try:
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        color = QColor(theme.ROBOT)
        fill = QColor(color)
        fill.setAlpha(70)
        p.setPen(QPen(color, 1.4))
        p.setBrush(fill)
        p.drawRect(QRectF(2.5, 2.5, 11, 11))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(color)
        p.drawPolygon(QPolygonF([QPointF(13.5, 8), QPointF(9.5, 5.5), QPointF(9.5, 10.5)]))
    finally:
        p.end()
    return QIcon(pm)


def _divider() -> QFrame:
    d = QFrame()
    d.setFrameShape(QFrame.Shape.VLine)
    d.setFrameShadow(QFrame.Shadow.Sunken)
    return d


class ElidedLabel(QLabel):
    """Takes whatever width it is given, eliding its text, never widening the row
    (the planner's ``motion_panel.ElidedLabel``)."""

    def __init__(self, parent=None):
        super().__init__("", parent)
        self._full = ""
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

    def setText(self, text: str) -> None:
        self._full = text
        self.setToolTip(text)
        self._elide()

    def text(self) -> str:
        return self._full

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._elide()

    def _elide(self) -> None:
        shown = self.fontMetrics().elidedText(self._full, Qt.TextElideMode.ElideRight, self.width())
        super().setText(shown)

    def minimumSizeHint(self) -> QSize:
        return QSize(0, super().minimumSizeHint().height())


class LaneToolbar(QWidget):
    """See the module docstring. ``view`` is the ``LanesView``: its ``lane_actions``
    (lane id -> QAction), ``groups`` ([(group, [lane ids])]) and ``visible_ids``."""

    def __init__(self, view, timeline, parent=None):
        super().__init__(parent)
        self.view = view
        self.timeline = timeline
        self._fitting = False
        lay = QHBoxLayout(self)
        lay.setContentsMargins(6, 2, 6, 0)
        lay.setSpacing(2)
        self._layout = lay
        style = self.style()
        self._play_icon = style.standardIcon(QStyle.StandardPixmap.SP_MediaPlay)
        self._pause_icon = style.standardIcon(QStyle.StandardPixmap.SP_MediaPause)
        self.restart_button = QToolButton()
        self.restart_button.setAutoRaise(True)
        self.restart_button.setIcon(style.standardIcon(QStyle.StandardPixmap.SP_MediaSkipBackward))
        self.restart_button.setToolTip("Back to the start (Home)")
        self.restart_button.clicked.connect(self._guard(lambda *_: timeline.restart()))
        self.play_button = QToolButton()
        self.play_button.setAutoRaise(True)
        self.play_button.setIcon(self._play_icon)
        self.play_button.setToolTip("Play the runs in real time (Space)")
        self.play_button.clicked.connect(self._guard(lambda *_: timeline.toggle()))
        timeline.playing_changed.connect(self._guard(self._on_playing))
        lay.addWidget(self.restart_button)
        lay.addWidget(self.play_button)
        self.robot_button: QToolButton | None = None
        self._robot_divider = _divider()
        lay.addWidget(self._robot_divider)

        # lane buttons, then group menus, then More: rebuilt by refresh()
        self._lane_buttons: dict[str, QToolButton] = {}
        self._group_buttons: dict[str, QToolButton] = {}
        self._row = QHBoxLayout()
        self._row.setContentsMargins(0, 0, 0, 0)
        self._row.setSpacing(2)
        lay.addLayout(self._row)
        self.more_button = QToolButton()
        self.more_button.setText("More")
        self.more_button.setAutoRaise(True)
        self.more_button.setToolTip("Lanes and options the toolbar has no room for")
        self.more_button.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.more_button.setStyleSheet(MENU_BUTTON_QSS)
        self.more_menu = QMenu(self)
        self.more_menu.setToolTipsVisible(True)
        self.more_button.setMenu(self.more_menu)
        self.more_menu.aboutToShow.connect(self._guard(self._fill_more))
        lay.addWidget(self.more_button)
        self._options_divider = _divider()
        lay.addWidget(self._options_divider)
        self.band_box = QCheckBox("Mean ± σ")
        self.band_box.setToolTip("With 2+ runs: the mean (dotted) and ±1 standard deviation "
                                 "band across runs, aligned by time since run start")
        self.band_box.setChecked(True)
        lay.addWidget(self.band_box)
        self.fit_button = QToolButton()
        self.fit_button.setText("Whole run")
        self.fit_button.setAutoRaise(True)
        self.fit_button.setToolTip("Show the whole of the longest run (or double-click a lane)")
        lay.addWidget(self.fit_button)
        self.readout = ElidedLabel()
        self.readout.setStyleSheet(f"color: {theme.MUTED};")
        lay.addWidget(self.readout, 1)
        self._group_menus: dict[str, QMenu] = {}

    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                return fn(*args)
            except Exception:
                logger.exception("Lanes toolbar handler failed")
        return call

    # ---- robot preview
    def add_robot_toggle(self, action: QAction) -> None:
        """A button for View > Robot Preview after play / pause (the window owns the
        action, so the two always agree), icon only as in the planner."""
        if self.robot_button is not None:
            return
        b = QToolButton()
        b.setAutoRaise(True)
        b.setDefaultAction(action)
        b.setIcon(robot_icon())
        b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonIconOnly)
        b.setToolTip(f"Robot Preview ({action.shortcut().toString()}): the robot at the "
                     "cursor on the field")
        self._layout.insertWidget(self._layout.indexOf(self.play_button) + 1, b)
        self.robot_button = b
        self.refit()

    def _on_playing(self, on: bool) -> None:
        self.play_button.setIcon(self._pause_icon if on else self._play_icon)
        self.play_button.setToolTip("Pause (Space)" if on else "Play the runs in real time (Space)")

    # ---- buttons
    def _lane_button(self, lane_id: str) -> QToolButton:
        b = self._lane_buttons.get(lane_id)
        if b is None:
            act = self.view.lane_actions[lane_id]
            b = QToolButton()
            b.setDefaultAction(act)
            b.setAutoRaise(True)
            b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            text = act.iconText()
            fm = b.fontMetrics()
            if fm.horizontalAdvance(text) > BUTTON_TEXT_MAX:
                b.setText(fm.elidedText(text, Qt.TextElideMode.ElideRight, BUTTON_TEXT_MAX))
            self._lane_buttons[lane_id] = b
            self._row.addWidget(b)
            if act.property("missing"):
                b.setStyleSheet(f"QToolButton {{ color: {theme.MUTED}; }}")
        return b

    def _group_button(self, group: str, ids: list[str]) -> QToolButton:
        b = self._group_buttons.get(group)
        if b is None:
            b = QToolButton()
            b.setAutoRaise(True)
            b.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
            b.setStyleSheet(MENU_BUTTON_QSS)
            b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            menu = QMenu(group, self)
            menu.setToolTipsVisible(True)
            for lid in ids:
                menu.addAction(self.view.lane_actions[lid])
            b.setMenu(menu)
            hue = palette.GROUP_HUES.get(group, "grey")
            b.setIcon(dots_icon([palette.HUES.get(hue, hue)]))
            menu.setIcon(b.icon())
            b.setToolTip(f"{group}: {len(ids)} lanes")
            self._group_menus[group] = menu
            self._group_buttons[group] = b
        return b

    def refresh(self) -> None:
        """Rebuild the row for the current lanes and shown set, then fit it."""
        view = self.view
        shown = set(view.visible_ids)
        order: list[QWidget] = []
        wanted: dict[int, int] = {}  # id(widget) -> priority (higher stays longer)
        lane_ids_in_row = []
        for group, ids in view.groups:
            if group == PATH_GROUP:
                lane_ids_in_row += ids
        for group, ids in view.groups:
            if group != PATH_GROUP:
                lane_ids_in_row += [i for i in ids if i in shown]
        for k, lid in enumerate(lane_ids_in_row):
            b = self._lane_button(lid)
            order.append(b)
            wanted[id(b)] = (300 if lid in shown else 100) - k
        for k, (group, ids) in enumerate(g for g in view.groups if g[0] != PATH_GROUP):
            b = self._group_button(group, ids)
            on = sum(1 for i in ids if i in shown)
            b.setText(f"{group} · {on}" if on else group)
            b.setToolTip(f"{group}: {len(ids)} lanes" + (f", {on} shown" if on else ""))
            order.append(b)
            wanted[id(b)] = (250 if on else 200) - k
        # keep the row's widget order: lane buttons first, then the groups
        for w in list(self._lane_buttons.values()) + list(self._group_buttons.values()):
            self._row.removeWidget(w)
            w.hide()
        for w in order:
            self._row.addWidget(w)
        self._order = order
        self._priority = wanted
        self.refit()

    def mark_unavailable(self, lane_ids) -> None:
        """Muted text on the row buttons of lanes no selected run logs (the actions'
        icons, fonts and tooltips are set by ``LanesView._mark_available``)."""
        for lid, b in self._lane_buttons.items():
            want = f"QToolButton {{ color: {theme.MUTED}; }}" if lid in lane_ids else ""
            if b.styleSheet() != want:
                b.setStyleSheet(want)

    # ---- fitting
    def minimumSizeHint(self) -> QSize:
        return QSize(160, super().minimumSizeHint().height())

    def sizeHint(self) -> QSize:
        return QSize(400, super().sizeHint().height())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.refit()

    def showEvent(self, event):
        super().showEvent(event)
        self.refit()

    def _w(self, w: QWidget) -> int:
        return max(w.sizeHint().width(), w.minimumSizeHint().width())

    def refit(self) -> None:
        """Show the highest-priority buttons that fit; the rest go into More."""
        if self._fitting:
            return
        self._fitting = True
        try:
            order = getattr(self, "_order", [])
            sp = self._layout.spacing()
            m = self._layout.contentsMargins()
            fixed = [self.restart_button, self.play_button, self._robot_divider]
            if self.robot_button is not None:
                fixed.append(self.robot_button)
            budget = self.width() - m.left() - m.right() - READOUT_MIN
            budget -= sum(self._w(w) + sp for w in fixed)
            options = [self._options_divider, self.band_box, self.fit_button]
            options_w = sum(self._w(w) + sp for w in options)
            more_w = self._w(self.more_button) + sp
            need = sum(self._w(w) + self._row.spacing() for w in order)
            keep = set()
            show_options = True
            if need + options_w <= budget:
                keep = {id(w) for w in order}
            else:
                # options (band, whole run) go first, then the lowest-priority buttons
                show_options = False
                room = budget - more_w
                for w in sorted(order, key=lambda w: -self._priority.get(id(w), 0)):
                    cost = self._w(w) + self._row.spacing()
                    if cost > room:
                        break
                    keep.add(id(w))
                    room -= cost
            self.hidden_widgets = [w for w in order if id(w) not in keep]
            for w in order:
                w.setVisible(id(w) in keep)
            for w in options:
                w.setVisible(show_options)
            self.more_button.setVisible(bool(self.hidden_widgets) or not show_options)
        finally:
            self._fitting = False

    def _fill_more(self) -> None:
        menu = self.more_menu
        menu.clear()
        for w in getattr(self, "hidden_widgets", []):
            if isinstance(w, QToolButton) and w.defaultAction() is not None:
                menu.addAction(w.defaultAction())
        groups = [g for g, b in self._group_buttons.items() if b in self.hidden_widgets]
        if groups:
            menu.addSeparator()
            for g in groups:
                sub = self._group_menus[g]
                sub.setTitle(self._group_buttons[g].text())
                menu.addMenu(sub)
        if not self.band_box.isVisible():
            menu.addSeparator()
            band = QAction("Mean ± σ band", menu)
            band.setCheckable(True)
            band.setChecked(self.band_box.isChecked())
            band.setToolTip(self.band_box.toolTip())
            band.toggled.connect(self._guard(self.band_box.setChecked))
            menu.addAction(band)
            fit = QAction("Whole run", menu)
            fit.setToolTip(self.fit_button.toolTip())
            fit.triggered.connect(self._guard(lambda *_: self.fit_button.click()))
            menu.addAction(fit)
