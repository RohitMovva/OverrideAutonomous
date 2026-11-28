"""The viewer's shared look for lists and tables, and two small layout helpers.

One visual language for every table in the window (Run, Findings, the Notes list,
Events, the import dialog, Library): plain rows on the panel background, one row
height (``row_height``), quiet headers (muted text over a hairline, no fill), the
theme's selection colour, no grid. ``apply_app_style`` sets the parts a stylesheet
can reach for the whole app; ``apply_table_style(view)`` does the per-view rest.

``fit_combo_popup(combo)`` (and ``fit_all_combo_popups(root)``) make a combo box's
popup as wide as its widest item: under the theme's stylesheet Qt sizes the popup to
the combo itself, which clipped "Override Match".

Colours: ``css_color`` reads a colour the way the theme writes it. Qt reads an
8-digit ``QColor("#rrggbbaa")`` as ``#AARRGGBB``, which turned the theme's faint
purple list hover (``#b57bff1c``) into a loud green row in the Run panel; use
``hover_color()`` / ``selection_color()`` for painted rows. ``apply_app_style`` also
points the palette's Highlight at the theme's selection colour, so a widget that
paints from the palette instead of the stylesheet never shows Fusion's blue.

``PriorityRow`` is a one-line toolbar that hides its least important widgets when it
is too narrow, instead of widening its dock.
"""

from __future__ import annotations

import math

from PyQt6.QtCore import QEvent, QObject, QPointF, QRectF, QSize, Qt, QTimer
from PyQt6.QtGui import (
    QColor,
    QFont,
    QFontMetrics,
    QIcon,
    QPainter,
    QPalette,
    QPen,
    QPixmap,
    QPolygonF,
)
from PyQt6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QComboBox,
    QHBoxLayout,
    QHeaderView,
    QTableView,
    QTreeView,
    QWidget,
)

from ..planner_bridge import theme

#: Popup item text starts this far in (the theme leaves room for a check mark)...
POPUP_INDENT = 34
#: ...and needs this much after it: the selected item's rounded highlight is inset
POPUP_SLACK = 20


def css_color(value: str) -> QColor:
    """A colour as stylesheets and qdarktheme write it: ``#rrggbb``, ``#rrggbbaa`` or
    ``rgba(r, g, b, a)`` (a 0-255, or 0-1 when it has a decimal point)."""
    value = value.strip()
    if value.startswith("#") and len(value) == 9:
        r, g, b, a = (int(value[i:i + 2], 16) for i in (1, 3, 5, 7))
        return QColor(r, g, b, a)
    if value.startswith("rgba(") and value.endswith(")"):
        parts = [x.strip() for x in value[5:-1].split(",")]
        r, g, b = (int(float(x)) for x in parts[:3])
        a = float(parts[3]) if len(parts) > 3 else 255.0
        return QColor(r, g, b, int(round(a * 255)) if "." in parts[3] and a <= 1 else int(a))
    return QColor(value)


def hover_color() -> QColor:
    """The theme's list hover (faint purple), for rows a widget paints itself."""
    return css_color(theme.CUSTOM_COLORS.get("list.hoverBackground", "#b57bff1c"))


def selection_color() -> QColor:
    """The theme's selection fill (PURPLE_DEEP at 40%)."""
    return css_color(theme.SELECTION_FILL)


# ------------------------------------------------------------------ painted marks
# Small shapes the viewer paints instead of text glyphs (★ ✎ × ✓ ●), so marks look
# the same in every font and on Windows, and the app keeps one restrained look.

def paint_dot(p: QPainter, center: QPointF, radius: float, color) -> None:
    p.save()
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QColor(color))
    p.drawEllipse(center, radius, radius)
    p.restore()


def paint_star(p: QPainter, center: QPointF, radius: float, color) -> None:
    """A filled five-pointed star."""
    pts = []
    for k in range(10):
        r = radius if k % 2 == 0 else radius * 0.45
        a = -math.pi / 2 + k * math.pi / 5
        pts.append(QPointF(center.x() + r * math.cos(a), center.y() + r * math.sin(a)))
    p.save()
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QColor(color))
    p.drawPolygon(QPolygonF(pts))
    p.restore()


def paint_note(p: QPainter, rect: QRectF, color) -> None:
    """A note: a small page outline with two text lines."""
    p.save()
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    c = QColor(color)
    p.setPen(QPen(c, 1.1))
    p.setBrush(Qt.BrushStyle.NoBrush)
    p.drawRoundedRect(rect, 1.5, 1.5)
    inset = rect.width() * 0.25
    for f in (0.38, 0.62):
        y = rect.top() + rect.height() * f
        p.drawLine(QPointF(rect.left() + inset, y), QPointF(rect.right() - inset, y))
    p.restore()


def paint_cross(p: QPainter, rect: QRectF, color, width: float = 1.4) -> None:
    p.save()
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    pen = QPen(QColor(color), width)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    p.setPen(pen)
    p.drawLine(rect.topLeft(), rect.bottomRight())
    p.drawLine(rect.topRight(), rect.bottomLeft())
    p.restore()


def paint_check(p: QPainter, rect: QRectF, color, width: float = 1.6) -> None:
    p.save()
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    pen = QPen(QColor(color), width)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    p.setPen(pen)
    w, h = rect.width(), rect.height()
    p.drawPolyline(QPolygonF([QPointF(rect.left(), rect.top() + h * 0.55),
                              QPointF(rect.left() + w * 0.38, rect.bottom()),
                              QPointF(rect.right(), rect.top())]))
    p.restore()


def shape_icon(kind: str, color, size: int = 12) -> QIcon:
    """A small painted icon: "dot", "star", "note", "cross" or "check"."""
    dpr = 2.0  # crisp at scale factor 2 too
    pm = QPixmap(int(size * dpr), int(size * dpr))
    pm.setDevicePixelRatio(dpr)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    try:
        c = QPointF(size / 2, size / 2)
        inner = QRectF(size * 0.25, size * 0.25, size * 0.5, size * 0.5)
        if kind == "dot":
            paint_dot(p, c, size * 0.33, color)
        elif kind == "star":
            paint_star(p, c, size * 0.48, color)
        elif kind == "note":
            paint_note(p, QRectF(size * 0.2, size * 0.1, size * 0.6, size * 0.8), color)
        elif kind == "cross":
            paint_cross(p, inner, color)
        elif kind == "check":
            paint_check(p, QRectF(size * 0.15, size * 0.25, size * 0.7, size * 0.5), color)
    finally:
        p.end()
    return QIcon(pm)


def row_height(fm: QFontMetrics) -> int:
    """The one row height every table in the viewer uses."""
    return fm.height() + 8


def tabular_font(font: QFont) -> QFont:
    """The same font with tabular (fixed-width) digits, so numbers line up in columns."""
    f = QFont(font)
    try:
        f.setFeature(QFont.Tag("tnum"), 1)
    except (AttributeError, TypeError):  # Qt < 6.7: the default digits are tabular anyway
        pass
    return f


def header_qss() -> str:
    """Quiet column headers: muted text over a hairline, no fill, no bold. The
    selectors match qdarktheme's own (``QTreeView > QHeaderView::section``), which
    would otherwise win on specificity."""
    sec = ("QHeaderView::section, QTreeView > QHeaderView::section, "
           "QTableView > QHeaderView::section")
    return (
        f"{sec} {{ background: transparent; color: {theme.MUTED}; border: none;"
        f" border-bottom: 1px solid {theme.BORDER}; padding: 0px 6px; margin: 0px;"
        " font-weight: normal; }"
        "QHeaderView, QTreeView > QHeaderView, QTableView > QHeaderView"
        " { background: transparent; }"
    )


def app_qss() -> str:
    return (
        header_qss()
        + f"QTableView, QTreeView {{ gridline-color: {theme.BORDER}; }}"
        + f"QTableView::item:selected {{ background: {theme.SELECTION_FILL};"
          f" color: {theme.FOREGROUND}; }}"
    )


def apply_app_style(app: QApplication | None = None) -> None:
    """Add the viewer's table look to the app stylesheet (after ``theme.apply``)."""
    app = app or QApplication.instance()
    if app is None:
        return
    marker = "/* log_viewer tables */"
    sheet = app.styleSheet()
    if marker in sheet:
        return
    app.setStyleSheet(sheet + "\n" + marker + "\n" + app_qss())
    # Fusion's palette is still the light default under the theme's stylesheet: its
    # Highlight (blue) and yellow tooltip show wherever a widget paints from the
    # palette. Point them at the theme's colours.
    pal = app.palette()
    for group in (QPalette.ColorGroup.Active, QPalette.ColorGroup.Inactive):
        pal.setColor(group, QPalette.ColorRole.Highlight, QColor(theme.SELECTION_SOLID))
        pal.setColor(group, QPalette.ColorRole.HighlightedText, QColor(theme.FOREGROUND))
    pal.setColor(QPalette.ColorRole.ToolTipBase, QColor(theme.INPUT))
    pal.setColor(QPalette.ColorRole.ToolTipText, QColor(theme.FOREGROUND))
    app.setPalette(pal)


def apply_table_style(view: QAbstractItemView, alternating: bool = False) -> None:
    """Row height, no grid, no alternating stripes, quiet header: every table and tree
    in the viewer calls this so they read as one family."""
    fm = view.fontMetrics()
    h = row_height(fm)
    view.setAlternatingRowColors(alternating)
    view.setFrameShape(view.Shape.NoFrame)
    if isinstance(view, QTableView):
        view.setShowGrid(False)
        vh = view.verticalHeader()
        vh.setSectionResizeMode(QHeaderView.ResizeMode.Fixed)
        vh.setDefaultSectionSize(h)
        vh.setMinimumSectionSize(h)
        view.horizontalHeader().setHighlightSections(False)
        view.horizontalHeader().setFixedHeight(h)
    elif isinstance(view, QTreeView):
        view.setUniformRowHeights(True)
        view.header().setHighlightSections(False)
        view.header().setFixedHeight(h)
        # a tree has no row-height setter: item padding gets it to the same height
        pad = max(0, (h - fm.height()) // 2 - 1)
        view.setStyleSheet(view.styleSheet()
                           + f"QTreeView::item {{ padding-top: {pad}px; padding-bottom: {pad}px; }}")


# ------------------------------------------------------------------ combo popups

def popup_width_needed(combo: QComboBox) -> int:
    """Width the popup needs so every item's text fits: the widest text, the theme's
    indent before it (room for the check indicator) and slack after it for the
    selected item's inset highlight. ``tests/test_polish.py`` renders every popup in
    the real window and checks the text really fits."""
    view = combo.view()
    fm = view.fontMetrics()
    widest = max((fm.horizontalAdvance(combo.itemText(i)) for i in range(combo.count())),
                 default=0)
    icon = combo.iconSize().width() + 4 if any(
        not combo.itemIcon(i).isNull() for i in range(combo.count())) else 0
    frame = 2 * view.frameWidth()
    scroll = 0
    if combo.count() > combo.maxVisibleItems():
        scroll = view.verticalScrollBar().sizeHint().width()
    return widest + icon + POPUP_INDENT + POPUP_SLACK + frame + scroll


class _PopupFitter(QObject):
    """Recomputes a combo's popup width when its items change (deferred)."""

    def __init__(self, combo: QComboBox):
        super().__init__(combo)
        self.combo = combo
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(0)
        self._timer.timeout.connect(self.fit)
        model = combo.model()
        for sig in (model.rowsInserted, model.rowsRemoved, model.modelReset,
                    model.dataChanged, model.layoutChanged):
            sig.connect(self._timer.start)
        combo.installEventFilter(self)
        self.fit()

    def fit(self) -> None:
        try:
            self.combo.view().setMinimumWidth(popup_width_needed(self.combo))
        except RuntimeError:  # the combo is being deleted
            pass

    def eventFilter(self, obj, event):
        if event.type() in (QEvent.Type.FontChange, QEvent.Type.StyleChange, QEvent.Type.Show):
            self._timer.start()
        return False


def fit_combo_popup(combo: QComboBox) -> None:
    """Keep this combo's popup at least as wide as its widest item (idempotent)."""
    if combo.property("_popup_fitted"):
        return
    combo.setProperty("_popup_fitted", True)
    _PopupFitter(combo)


def fit_all_combo_popups(root: QWidget) -> None:
    for combo in root.findChildren(QComboBox):
        fit_combo_popup(combo)


# ------------------------------------------------------------------ priority row

class PriorityRow(QWidget):
    """One line of controls. ``add(widget, priority, stretch)``: when the row is
    narrower than its widgets need, the lowest priority ones are hidden first (higher
    numbers are kept longer); a widget with ``priority=None`` always shows."""

    def __init__(self, parent=None, margins=(6, 2, 6, 2), spacing=4):
        super().__init__(parent)
        self._layout = QHBoxLayout(self)
        self._layout.setContentsMargins(*margins)
        self._layout.setSpacing(spacing)
        self._items: list[tuple[QWidget, int | None]] = []
        self._wanted: dict[int, bool] = {}  # id(widget) -> the caller's own visibility
        self._fitting = False

    def add(self, widget: QWidget, priority: int | None = None, stretch: int = 0) -> QWidget:
        self._layout.addWidget(widget, stretch)
        self._items.append((widget, priority))
        self._wanted[id(widget)] = True
        return widget

    def add_stretch(self, stretch: int = 1) -> None:
        self._layout.addStretch(stretch)

    def add_spacing(self, px: int) -> None:
        self._layout.addSpacing(px)

    def set_wanted(self, widget: QWidget, on: bool) -> None:
        """Show / hide a widget for the caller's own reasons (fitting respects it)."""
        self._wanted[id(widget)] = on
        self._fit()

    def minimumSizeHint(self) -> QSize:
        m = self._layout.contentsMargins()
        need = m.left() + m.right()
        for w, prio in self._items:
            if prio is None and self._wanted.get(id(w), True):
                need += w.minimumSizeHint().width() + self._layout.spacing()
        return QSize(need, super().minimumSizeHint().height())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._fit()

    def showEvent(self, event):
        super().showEvent(event)
        self._fit()

    def _need(self, shown) -> int:
        m = self._layout.contentsMargins()
        total = m.left() + m.right()
        for w in shown:
            hint = w.sizeHint().width() if w.sizePolicy().horizontalStretch() == 0 else 0
            total += max(hint, w.minimumSizeHint().width()) + self._layout.spacing()
        return total

    def _fit(self) -> None:
        if self._fitting:
            return
        self._fitting = True
        try:
            wanted = [(w, p) for w, p in self._items if self._wanted.get(id(w), True)]
            shown = [w for w, _p in wanted]
            order = sorted((p, i) for i, (_w, p) in enumerate(wanted) if p is not None)
            width = self.width()
            hidden = set()
            for _p, i in order:
                if self._need([w for w in shown if id(w) not in hidden]) <= width:
                    break
                hidden.add(id(wanted[i][0]))
            for w, _p in self._items:
                visible = self._wanted.get(id(w), True) and id(w) not in hidden
                if w.isVisibleTo(self) != visible:
                    w.setVisible(visible)
        finally:
            self._fitting = False

    def refit(self) -> None:
        self._fit()


def elide(fm: QFontMetrics, text: str, width: int) -> str:
    return fm.elidedText(text, Qt.TextElideMode.ElideRight, max(0, int(width)))
