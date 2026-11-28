"""Small widgets for the Notes dock: a wrapping flow layout and tag chips."""

from __future__ import annotations

from PyQt6.QtCore import QPoint, QRect, QSize, Qt, pyqtSignal
from PyQt6.QtWidgets import QLayout, QSizePolicy, QToolButton, QWidget

from .planner_bridge import theme
from .widgets.style import shape_icon


class FlowLayout(QLayout):
    """Lays widgets left to right and wraps them, like words (narrow docks)."""

    def __init__(self, parent=None, spacing: int = 4):
        super().__init__(parent)
        self._items = []
        self._spacing = spacing
        self.setContentsMargins(0, 0, 0, 0)

    def addItem(self, item):
        self._items.append(item)

    def count(self):
        return len(self._items)

    def itemAt(self, i):
        return self._items[i] if 0 <= i < len(self._items) else None

    def takeAt(self, i):
        return self._items.pop(i) if 0 <= i < len(self._items) else None

    def expandingDirections(self):
        return Qt.Orientation(0)

    def hasHeightForWidth(self):
        return True

    def heightForWidth(self, width):
        return self._do_layout(QRect(0, 0, width, 0), test=True)

    def setGeometry(self, rect):
        super().setGeometry(rect)
        self._do_layout(rect, test=False)

    def sizeHint(self):
        return self.minimumSize()

    def minimumSize(self):
        size = QSize()
        for item in self._items:
            size = size.expandedTo(item.minimumSize())
        m = self.contentsMargins()
        return size + QSize(m.left() + m.right(), m.top() + m.bottom())

    def clear(self):
        while self._items:
            item = self._items.pop()
            w = item.widget()
            if w is not None:
                w.setParent(None)
                w.deleteLater()

    def _do_layout(self, rect, test):
        m = self.contentsMargins()
        r = rect.adjusted(m.left(), m.top(), -m.right(), -m.bottom())
        x, y, line = r.x(), r.y(), 0
        for item in self._items:
            if item.widget() is not None and item.widget().isHidden():
                continue
            hint = item.sizeHint()
            nx = x + hint.width() + self._spacing
            if nx - self._spacing > r.right() + 1 and line > 0:
                x = r.x()
                y += line + self._spacing
                nx = x + hint.width() + self._spacing
                line = 0
            if not test:
                item.setGeometry(QRect(QPoint(x, y), hint))
            x = nx
            line = max(line, hint.height())
        return y + line - rect.y() + m.bottom()


def chip_style(color: str, filled: bool) -> str:
    bg = color if filled else theme.INPUT
    fg = theme.BACKGROUND if filled else theme.FOREGROUND
    border = color if filled else theme.BORDER
    return (f"QToolButton {{ background: {bg}; color: {fg}; border: 1px solid {border};"
            f" border-radius: 10px; padding: 1px 8px; }}"
            f"QToolButton:hover {{ border-color: {color}; }}"
            f"QToolButton:disabled {{ color: {theme.MUTED}; }}")


class Chip(QToolButton):
    """A rounded tag button. ``checkable`` chips toggle; removable chips end in a small
    painted cross."""

    toggled_tag = pyqtSignal(str, bool)
    remove_tag = pyqtSignal(str)

    def __init__(self, tag: str, color: str = None, checkable: bool = False,
                 removable: bool = False, parent: QWidget | None = None):
        super().__init__(parent)
        self.tag = tag
        self.color = color or theme.PURPLE
        self.removable = removable
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        self.setText(tag)
        if removable:
            self.setIcon(shape_icon("cross", theme.FOREGROUND, 10))
            self.setIconSize(QSize(10, 10))
            self.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            self.setLayoutDirection(Qt.LayoutDirection.RightToLeft)  # the cross after the tag
        if checkable:
            self.setCheckable(True)
            self.toggled.connect(self._restyle)
            self.toggled.connect(lambda on: self.toggled_tag.emit(self.tag, on))
            self.setToolTip(f"Toggle the '{tag}' tag")
        elif removable:
            self.clicked.connect(lambda: self.remove_tag.emit(self.tag))
            self.setToolTip(f"Remove '{tag}'")
        self._restyle()

    def _restyle(self, *_):
        self.setStyleSheet(chip_style(self.color, self.removable or self.isChecked()))

    def set_on(self, on: bool) -> None:
        self.blockSignals(True)
        self.setChecked(on)
        self.blockSignals(False)
        self._restyle()
