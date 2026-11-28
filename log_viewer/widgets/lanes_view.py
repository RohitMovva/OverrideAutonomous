"""Lanes dock: the selected runs' signals as stacked lanes on one time axis, drawn the
way the planner's Motion dock draws its profile (``gui/motion_panel.py``).

- The shown lanes share the dock's height equally; only when they would be shorter
  than ``MIN_LANE_H`` does a vertical scrollbar appear.
- Each lane's title, unit and every run's value at the cursor sit on a pill in the
  lane's top-left corner; one time axis runs along the bottom.
- Time: the wheel zooms about the pointer, a horizontal scroll or a drag pans, a
  double-click shows the whole of the longest run. The view never leaves
  [0, longest run] and never spans less than ``MIN_SPAN``.
- y is not user-scrollable: each lane fits the data inside the current time window
  (a little padding; a lane's fixed ``y_range`` wins; state lanes fit the codes used).
- Hovering a lane moves the shared cursor (unless playing or a button is held).
- With 2+ runs: a mean +- 1 standard deviation band (dotted mean) per series name.
- Colours: one run shown, every series has its own hue (``palette.lane_hues``: left
  cyan, right purple, a setpoint / target in its series' hue, dimmer and dashed) and
  the pill colours each value to match; several runs, the run colour is the primary
  encoding (series apart by tone and line style) and each run's values sit behind a
  dot of its colour.
- The toolbar (``lane_toolbar.LaneToolbar``) is the planner's: play controls, Robot
  Preview, a toggle button per lane with its colour dots, subsystem groups as menus.

What to plot comes from the lane registry (``log_viewer.lanes``): line series, state
(categorical) series drawn as steps with their names, event ticks with a hover
label, shaded spans. Static content is cached in a pixmap; a cursor move repaints
only the cursor, the dots and the pills, so 60 Hz playback stays cheap.

A lane's ``prepare`` runs only while the lane is shown (``prepare_lanes``); turning
one on prepares the loaded runs in a worker thread while the lane reads "loading".
"""

from __future__ import annotations

import logging
import math
import warnings
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field

import numpy as np
from PyQt6.QtCore import QObject, QPointF, QRectF, QSize, Qt, pyqtSignal
from PyQt6.QtGui import (
    QAction,
    QColor,
    QFont,
    QFontMetricsF,
    QPainter,
    QPainterPath,
    QPalette,
    QPen,
    QPixmap,
    QPolygonF,
)
from PyQt6.QtWidgets import (
    QApplication,
    QFrame,
    QScrollArea,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from .. import lanes as lane_registry
from .. import palette, planner_bridge
from ..lanes import Lane, Series
from ..planner_bridge import theme
from ..run_data import RunData
from .lane_toolbar import LaneToolbar, dots_icon
from .style import elide, paint_dot

logger = logging.getLogger(__name__)

_STYLES = {"solid": Qt.PenStyle.SolidLine, "dash": Qt.PenStyle.DashLine, "dot": Qt.PenStyle.DotLine}
GRID_DT = 0.01

#: the least time span the axis zooms in to (s), as the planner's Motion dock
MIN_SPAN = 0.2
#: a lane is never drawn shorter than this; past it the lanes scroll
MIN_LANE_H = 70
LANE_GAP = 4
TOP_PAD = 2
AXIS_H = 18
LABEL_GAP = 6
MIN_MARGIN_LEFT = 22
MARGIN_RIGHT = 10
Y_TICK_SPACING = 22
MIN_Y_TICKS = 3
DRAG_THRESHOLD = 4
#: y padding around the data in view, as a fraction of its span
Y_PAD = 0.08
#: event ticks within this many pixels of the pointer show their label
EVENT_HOVER_PX = 5
SHADE_STRIP_H = 3
#: lightness offsets per series index when a run has many series in one lane
TONE_STEPS = (0.0, 0.17, -0.17, 0.30, -0.28, 0.08, -0.08)

ZOOM_HINT = "double-click: whole run"


def band_stats(series: list[Series], dt: float = GRID_DT):
    """Mean and standard deviation of several runs' series on a common time grid
    (NaN where fewer than two runs have data). Returns (t, mean, std)."""
    t_end = max((float(s.t[-1]) for s in series if len(s.t)), default=0.0)
    grid = np.arange(0.0, t_end + dt / 2, dt)
    stack = np.full((len(series), len(grid)), np.nan)
    for k, s in enumerate(series):
        if len(s.t) < 2:
            continue
        ok = np.isfinite(s.y)
        if ok.sum() < 2:
            continue
        vals = np.interp(grid, s.t[ok], s.y[ok], left=np.nan, right=np.nan)
        stack[k] = vals
    count = np.isfinite(stack).sum(axis=0)
    with np.errstate(invalid="ignore"), warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        mean = np.nanmean(stack, axis=0)
        std = np.nanstd(stack, axis=0)
    mean[count < 2] = np.nan
    std[count < 2] = np.nan
    return grid, mean, std


def nice_step(span: float, count: int) -> float:
    """1/2/2.5/5 step that gives about ``count`` ticks over ``span``."""
    if span <= 0 or count <= 0:
        return 1.0
    raw = span / count
    mag = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 2.5, 5, 10):
        if m * mag >= raw:
            return m * mag
    return 10 * mag


def y_tick_step(span: float, count: int) -> float:
    if span <= 0 or count <= 0:
        return 1.0
    raw = span / count
    mag = 10 ** math.floor(math.log10(raw))
    return min((m * mag for m in (1, 2, 5, 10)), key=lambda step: abs(math.log(step / raw)))


def decimate(px: np.ndarray, ys: np.ndarray, width: float):
    """A min/max pair per pixel column when there are more points than pixels (the
    planner's ``motion_panel.decimate``), so spikes survive zooming out."""
    if len(px) <= 2 * max(width, 1):
        return px, ys
    cols = np.floor(px).astype(int)
    starts = np.concatenate(([0], np.flatnonzero(np.diff(cols)) + 1))
    with np.errstate(invalid="ignore"):
        lo = np.minimum.reduceat(ys, starts)
        hi = np.maximum.reduceat(ys, starts)
    xs = np.repeat(px[starts], 2)
    return xs, np.column_stack((lo, hi)).ravel()


def toned(color: QColor, index: int) -> QColor:
    """The run colour with a lightness step for series ``index`` (0 = the colour)."""
    if index <= 0:
        return QColor(color)
    h, s, l, a = color.getHslF()
    step = TONE_STEPS[index % len(TONE_STEPS)]
    out = QColor()
    out.setHslF(h if h >= 0 else 0.0, s, min(max(l + step, 0.22), 0.92), a)
    return out


def series_colors(lane: Lane, series: list[Series]) -> list[QColor]:
    """One run's colours for a lane's series: each main series the next of the lane's
    hues (``palette.lane_hues``); a reference series (setpoint, target, "L sp") the
    hue of its series ("L"), else of the series before it, dimmed."""
    hues = palette.lane_hues(lane.id, lane.group, lane.colors)
    out: list[QColor] = []
    by_name: dict[str, QColor] = {}
    last = None
    n = 0
    for s in series:
        if last is not None and palette.is_reference(s.name):
            base = s.name[:-3].strip() if s.name.lower().endswith(" sp") else None
            hue = by_name.get(base, last) if base else last
            out.append(palette.dimmed(hue, theme.BACKGROUND))
            continue
        hue = QColor(hues[n % len(hues)])
        n += 1
        by_name[s.name] = hue
        last = hue
        out.append(QColor(hue))
    return out


def stroke_thick(p: QPainter, path: QPainterPath, dpr: float) -> None:
    """Stroke a path with the painter's pen. An antialiased pen wider than one device
    pixel costs ~13 ms per 1,500-point line (Qt's raster stroker); a cosmetic hairline
    ~0.4 ms. So a wide pen is drawn as hairlines side by side, one device pixel apart,
    as many as its width covers: the same weight at a thirtieth of the cost (this is
    what keeps three overlaid runs redrawing in a few ms at 60 Hz playback)."""
    pen = p.pen()
    width = pen.widthF()
    passes = max(1, int(round(width * dpr)))
    if passes == 1 or pen.isCosmetic():
        p.drawPath(path)
        return
    thin = QPen(pen)
    thin.setCosmetic(True)
    thin.setWidthF(1.0)
    p.setPen(thin)
    step = 1.0 / dpr
    start = -(passes - 1) / 2 * step
    for k in range(passes):
        d = start + k * step
        p.translate(d * 0.7, d * 0.7)  # diagonal: thickens both flat and steep stretches
        p.drawPath(path)
        p.translate(-d * 0.7, -d * 0.7)
    p.setPen(pen)


def value_at(s: Series, t: float) -> float:
    """The series' value at t (the sample at or before t), NaN outside it."""
    if not len(s.t) or t < s.t[0] - 1e-9 or t > s.t[-1] + 1e-9:
        return math.nan
    i = int(np.searchsorted(s.t, t, side="right")) - 1
    i = min(max(i, 0), len(s.y) - 1)
    return float(s.y[i])


@dataclass
class _Item:
    run: RunData
    series: Series
    color: QColor
    slot: int  # the run's position in the shown runs (shade strips)
    ref: bool = False  # a reference (setpoint, target) of the series before it


@dataclass
class LaneData:
    """One shown lane and what it currently draws."""

    lane: Lane
    items: list = field(default_factory=list)  # list[_Item]
    bands: list = field(default_factory=list)  # (t, mean, std) per series name
    loading: bool = False
    #: no shown run's log carries the lane's stream (``Lane.streams``): its firmware
    #: does not log it, so the lane says so instead of "no data"
    missing: bool = False
    yr: tuple = (0.0, 1.0)
    names: tuple | None = None  # state names (categorical lane)

    @property
    def series(self):
        """(run, Series) pairs, the shape older code and tests read."""
        return [(it.run, it.series) for it in self.items]


class LaneChart(QWidget):
    """The stacked lanes (inside the dock's scroll area)."""

    view_changed = pyqtSignal()

    def __init__(self, owner: "LanesView"):
        super().__init__(owner)
        self.owner = owner
        self.lanes: list[LaneData] = []
        self.view: tuple[float, float] | None = None
        self.full = (0.0, 1.0)
        self._cache: QPixmap | None = None
        self._margin: float | None = None
        self._press = None
        self._dragging = False
        self._hover = None  # (lane index, x, text, colour)
        self.setMouseTracking(True)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setAttribute(Qt.WidgetAttribute.WA_OpaquePaintEvent)

    # ---- geometry
    def minimumSizeHint(self) -> QSize:
        n = len(self.lanes)
        return QSize(160, TOP_PAD + n * MIN_LANE_H + max(n - 1, 0) * LANE_GAP if n else 40)

    def sizeHint(self) -> QSize:
        return QSize(900, max(self.minimumSizeHint().height(), 240))

    def small_font(self) -> QFont:
        f = QFont(self.font())
        f.setPointSizeF(max(f.pointSizeF() * 0.85, 7.0))
        return f

    def plot_left(self) -> float:
        if self._margin is None:
            self._margin = self._margin_left()
        return self._margin

    def plot_right(self) -> float:
        return max(self.width() - MARGIN_RIGHT, self.plot_left() + 1)

    def lane_rects(self) -> list[QRectF]:
        n = len(self.lanes)
        if not n:
            return []
        left, right = self.plot_left(), self.plot_right()
        h = (self.height() - TOP_PAD - LANE_GAP * (n - 1)) / n
        h = max(h, 10.0)
        return [QRectF(left, TOP_PAD + k * (h + LANE_GAP), right - left, h) for k in range(n)]

    def x_of(self, t):
        v0, v1 = self.view
        left, right = self.plot_left(), self.plot_right()
        return left + (np.asarray(t, dtype=float) - v0) / (v1 - v0) * (right - left)

    def t_of(self, x: float) -> float:
        v0, v1 = self.view
        left, right = self.plot_left(), self.plot_right()
        return v0 + (x - left) / max(right - left, 1.0) * (v1 - v0)

    @staticmethod
    def y_of(value, rect: QRectF, lo: float, hi: float):
        return rect.bottom() - (np.asarray(value, dtype=float) - lo) / (hi - lo) * rect.height()

    # ---- view
    def set_full(self, t1: float, refit: bool) -> None:
        old_full = self.full
        self.full = (0.0, max(float(t1), MIN_SPAN))
        was_whole = self.view is None or (abs(self.view[0] - old_full[0]) < 1e-9
                                          and abs(self.view[1] - old_full[1]) < 1e-9)
        if refit or was_whole:
            self.view = self.full
        else:
            self.set_view(*self.view, emit=False)
        self.view_changed.emit()

    def fit(self) -> None:
        self.view = self.full
        self.invalidate()
        self.view_changed.emit()

    def is_zoomed(self) -> bool:
        return self.view is not None and (self.view[1] - self.view[0]) < (
            self.full[1] - self.full[0]) - 1e-6

    def set_view(self, v0: float, v1: float, emit: bool = True) -> None:
        t0, t1 = self.full
        full = max(t1 - t0, 1e-6)
        span = min(max(v1 - v0, min(MIN_SPAN, full)), full)
        v0 = min(max(v0, t0), t1 - span)
        self.view = (v0, v0 + span)
        self.invalidate()
        if emit:
            self.view_changed.emit()

    def zoom_at(self, x: float, angle_y: float) -> None:
        if self.view is None:
            return
        v0, v1 = self.view
        anchor = self.t_of(x)
        factor = (1 / 1.25) ** (angle_y / 120.0)
        self.set_view(anchor - (anchor - v0) * factor, anchor + (v1 - anchor) * factor)

    def pan_by_px(self, dx: float) -> None:
        if self.view is None:
            return
        v0, v1 = self.view
        shift = dx / max(self.plot_right() - self.plot_left(), 1.0) * (v1 - v0)
        self.set_view(v0 + shift, v1 + shift)

    def follow(self, t: float) -> None:
        """Keep a cursor moved from elsewhere (playback, field, keys) in view."""
        if self.view is None or not self.is_zoomed():
            return
        v0, v1 = self.view
        if not v0 <= t <= v1:
            span = v1 - v0
            self.set_view(t - span * 0.25, t + span * 0.75)

    def invalidate(self) -> None:
        self._cache = None
        self._margin = None
        self._fit_y()
        self.update()

    def resizeEvent(self, event):
        self._cache = None
        self._margin = None
        super().resizeEvent(event)

    # ---- y ranges
    def _fit_y(self) -> None:
        if self.view is None:
            return
        v0, v1 = self.view
        for ld in self.lanes:
            lane = ld.lane
            if ld.names:
                codes = []
                for it in ld.items:
                    y = self._window(it.series, v0, v1)
                    y = y[np.isfinite(y)]
                    if len(y):
                        codes += [float(y.min()), float(y.max())]
                n = len(ld.names)
                lo = max(min(codes), 0.0) if codes else 0.0
                hi = min(max(codes), n - 1.0) if codes else n - 1.0
                if lane.y_range:
                    lo, hi = max(lo, lane.y_range[0] + 0.3), min(hi, lane.y_range[1] - 0.3)
                if hi < lo:
                    lo, hi = 0.0, max(n - 1.0, 0.0)
                ld.yr = (lo - 0.6, hi + 0.6)
                continue
            if lane.y_range:
                ld.yr = tuple(lane.y_range)
                continue
            lo, hi = math.inf, -math.inf
            for it in ld.items:
                y = self._window(it.series, v0, v1)
                if len(y):
                    with warnings.catch_warnings():
                        warnings.simplefilter("ignore", RuntimeWarning)
                        a, b = np.nanmin(y), np.nanmax(y)
                    if math.isfinite(a):
                        lo, hi = min(lo, float(a)), max(hi, float(b))
            if self.owner.show_band:
                for t, mean, std in ld.bands:
                    i0, i1 = np.searchsorted(t, v0), np.searchsorted(t, v1, side="right")
                    m, s = mean[i0:i1], std[i0:i1]
                    ok = np.isfinite(m) & np.isfinite(s)
                    if ok.any():
                        lo = min(lo, float((m - s)[ok].min()))
                        hi = max(hi, float((m + s)[ok].max()))
            if not math.isfinite(lo):
                ld.yr = (-1.0, 1.0)
                continue
            if hi - lo < 1e-9:
                pad = max(abs(lo) * 0.1, 0.5)
                lo, hi = lo - pad, hi + pad
            pad = Y_PAD * (hi - lo)
            ld.yr = (lo - pad, hi + pad)

    @staticmethod
    def _window(s: Series, v0: float, v1: float) -> np.ndarray:
        t = s.t
        if not len(t):
            return s.y[:0]
        i0 = max(int(np.searchsorted(t, v0)) - 1, 0)
        i1 = min(int(np.searchsorted(t, v1, side="right")) + 1, len(t))
        return np.asarray(s.y[i0:i1], dtype=float)

    def tick_values(self, ld: LaneData, height: float) -> list[float]:
        lo, hi = ld.yr
        if ld.names:
            return [float(i) for i in range(math.ceil(lo), math.floor(hi) + 1)]
        count = max(int(height // Y_TICK_SPACING), MIN_Y_TICKS)
        step = y_tick_step(hi - lo, count)
        values = []
        tick = math.ceil(lo / step) * step
        while tick <= hi + 1e-9 and len(values) < 50:
            values.append(0.0 if abs(tick) < step * 1e-9 else tick)
            tick += step
        return values

    def _margin_left(self) -> float:
        fm = QFontMetricsF(self.small_font())
        n = len(self.lanes)
        h = (self.height() - TOP_PAD - LANE_GAP * max(n - 1, 0)) / max(n, 1)
        widths = []
        for ld in self.lanes:
            if ld.names:
                continue
            widths += [fm.horizontalAdvance(f"{v:g}") for v in self.tick_values(ld, h)]
        return max(max(widths, default=0.0) + 2 * LABEL_GAP, MIN_MARGIN_LEFT)

    # ---- painting
    def paintEvent(self, event):
        p = QPainter(self)
        try:
            if not self.lanes or self.view is None:
                p.fillRect(self.rect(), self.palette().color(QPalette.ColorRole.Window))
                p.setPen(QColor(theme.MUTED))
                p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter,
                           "No lanes shown: turn some on in the toolbar above"
                           if not self.lanes else "Select runs in the Library")
                return
            dpr = self.devicePixelRatioF()
            if self._cache is None or self._cache.size() != self.size() * dpr:
                self._cache = QPixmap(self.size() * dpr)
                self._cache.setDevicePixelRatio(dpr)
                cp = QPainter(self._cache)
                try:
                    self._paint_static(cp)
                finally:
                    cp.end()
            p.drawPixmap(0, 0, self._cache)
            self._paint_cursor(p)
        except Exception:
            logger.exception("Lanes paint failed")
        finally:
            p.end()

    def _text(self, alpha: int) -> QColor:
        c = QColor(theme.FOREGROUND)
        c.setAlpha(alpha)
        return c

    def _paint_static(self, p: QPainter) -> None:
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(QRectF(0, 0, self.width(), self.height()),
                   self.palette().color(QPalette.ColorRole.Window))
        small = self.small_font()
        p.setFont(small)
        fm = QFontMetricsF(small)
        base = self.palette().color(QPalette.ColorRole.Base)
        multi = len(self.owner.runs) > 1
        v0, v1 = self.view
        for ld, rect in zip(self.lanes, self.lane_rects()):
            p.fillRect(rect, base)
            if ld.missing and not ld.items and not ld.loading:
                # say why the lane is empty, in the lane itself, with no axis to read
                p.setPen(QColor(theme.MUTED))
                p.drawText(rect.adjusted(8, fm.height() * 1.2, -8, 0),
                           Qt.AlignmentFlag.AlignCenter | Qt.TextFlag.TextWordWrap,
                           not_logged_text(ld.lane))
                continue
            lo, hi = ld.yr
            p.save()
            p.setClipRect(rect)
            self._paint_shades(p, ld, rect, multi)
            # grid and ticks
            ticks = []
            p.setPen(QPen(self._text(24), 1))
            for tick in self.tick_values(ld, rect.height()):
                y = float(self.y_of(tick, rect, lo, hi))
                p.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
                ticks.append((tick, y))
            for ref in ld.lane.ref_lines:
                if lo < ref < hi and not ld.names:
                    y = float(self.y_of(ref, rect, lo, hi))
                    pen = QPen(self._text(70 if ref == 0 else 90), 1)
                    if ref != 0:
                        pen.setStyle(Qt.PenStyle.DashLine)
                    p.setPen(pen)
                    p.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
            # time grid (light), the same steps as the axis
            p.setPen(QPen(self._text(14), 1))
            step = nice_step(v1 - v0, max(int(rect.width() // 80), 1))
            t = math.ceil(v0 / step) * step
            while t <= v1 + 1e-9:
                x = float(self.x_of(t))
                p.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
                t += step
            if self.owner.show_band and not ld.names:
                self._paint_bands(p, ld, rect)
            for it in ld.items:
                self._paint_series(p, ld, it, rect)
            self._paint_events(p, ld, rect)
            p.restore()
            # y labels
            p.setPen(self._text(140))
            if ld.names:
                self._paint_state_names(p, ld, rect, ticks, fm)
            else:
                last_y = None
                for value, y in ticks:  # bottom up; skip labels that would overlap
                    if last_y is not None and last_y - y < fm.height():
                        continue
                    if y < rect.top() + fm.height() * 0.4 or y > rect.bottom() - fm.height() * 0.4:
                        continue
                    last_y = y
                    p.drawText(QRectF(0, y - fm.height() / 2, rect.left() - LABEL_GAP, fm.height()),
                               Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                               f"{value:g}")

    def _paint_state_names(self, p, ld, rect, ticks, fm) -> None:
        """State names inside the plot at the right edge, above their level."""
        last_y = None
        for value, y in ticks:
            if last_y is not None and last_y - y < fm.height() - 1:
                continue
            if y - fm.height() < rect.top() - 2 or y > rect.bottom() + 1:
                continue
            last_y = y
            name = lane_registry.category_name(ld.names, value)
            w = fm.horizontalAdvance(name) + 4
            box = QRectF(rect.right() - w - 4, y - fm.height(), w, fm.height())
            p.drawText(box, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, name)

    def _shade_color(self, it: _Item) -> QColor:
        c = it.series.shade_color
        if c is None:
            return QColor(it.color)
        if c == "neutral":
            return QColor(theme.FOREGROUND)
        return QColor(c)

    def _paint_shades(self, p, ld, rect, multi) -> None:
        for it in ld.items:
            spans = it.series.shade
            if not spans:
                continue
            color = self._shade_color(it)
            if multi:
                color.setAlpha(200)
                h = SHADE_STRIP_H
                y = rect.bottom() - (it.slot + 1) * (h + 1)
            else:
                color.setAlpha(34 if it.series.shade_color != "neutral" else 22)
                y, h = rect.top(), rect.height()
            for a, b in spans:
                x0, x1 = float(self.x_of(a)), float(self.x_of(b))
                if x1 < rect.left() or x0 > rect.right():
                    continue
                x0, x1 = max(x0, rect.left()), min(x1, rect.right())
                p.fillRect(QRectF(x0, y, max(x1 - x0, 1.0), h), color)

    def _paint_bands(self, p, ld, rect) -> None:
        lo, hi = ld.yr
        v0, v1 = self.view
        fill = QColor(theme.FOREGROUND)
        fill.setAlpha(30)
        mean_pen = QPen(QColor(palette.PLANNED), 1.1, Qt.PenStyle.DotLine)
        for t, mean, std in ld.bands:
            i0 = max(int(np.searchsorted(t, v0)) - 1, 0)
            i1 = min(int(np.searchsorted(t, v1, side="right")) + 1, len(t))
            tt, m, s = t[i0:i1], mean[i0:i1], std[i0:i1]
            ok = np.isfinite(m) & np.isfinite(s)
            if ok.sum() < 2:
                continue
            idx = np.flatnonzero(ok)
            breaks = np.flatnonzero(np.diff(idx) > 1) + 1
            px_all = self.x_of(tt)
            for run in np.split(idx, breaks):
                if len(run) < 2:
                    continue
                px = px_all[run]
                up = self.y_of(m[run] + s[run], rect, lo, hi)
                dn = self.y_of(m[run] - s[run], rect, lo, hi)
                pts = np.concatenate((np.column_stack((px, up)), np.column_stack((px[::-1], dn[::-1]))))
                p.setPen(Qt.PenStyle.NoPen)
                p.setBrush(fill)
                p.drawPolygon(planner_bridge.polygons.polygon(pts))
                p.setBrush(Qt.BrushStyle.NoBrush)
            p.setPen(mean_pen)
            self._draw_line(p, tt, m, rect, lo, hi, step=False)

    def _paint_series(self, p, ld, it: _Item, rect) -> None:
        s = it.series
        if not len(s.t) or not len(s.y):
            return
        lo, hi = ld.yr
        v0, v1 = self.view
        i0 = max(int(np.searchsorted(s.t, v0)) - 1, 0)
        i1 = min(int(np.searchsorted(s.t, v1, side="right")) + 1, len(s.t))
        if i1 - i0 < 1:
            return
        pen = QPen(it.color, 1.6 if s.style == "solid" else 1.3,
                   _STYLES.get(s.style, Qt.PenStyle.SolidLine))
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        p.setPen(pen)
        step = bool(lane_registry.lane_categories(ld.lane, s))
        self._draw_line(p, s.t[i0:i1], s.y[i0:i1], rect, lo, hi, step=step)

    def _draw_line(self, p, ts, ys, rect, lo, hi, step: bool) -> None:
        ts = np.asarray(ts, dtype=float)
        ys = np.asarray(ys, dtype=float)
        if not len(ts):
            return
        if step and len(ts) > 1:
            # hold each value until the next sample
            ts = np.repeat(ts, 2)[1:]
            ys = np.repeat(ys, 2)[:-1]
        px = self.x_of(ts)
        px, ys = decimate(px - rect.left(), ys, rect.width())
        px = px + rect.left()
        py = self.y_of(ys, rect, lo, hi)
        finite = np.isfinite(py) & np.isfinite(px)
        if not finite.any():
            return
        idx = np.flatnonzero(finite)
        breaks = np.flatnonzero(np.diff(idx) > 1) + 1
        points = np.column_stack((px, py))
        path = QPainterPath()
        for run in np.split(idx, breaks):
            if len(run) == 1:  # a lone sample: a short dash so it is visible
                x, y = points[run[0]]
                path.moveTo(x - 1.5, y)
                path.lineTo(x + 1.5, y)
                continue
            path.addPolygon(planner_bridge.polygons.polygon(points[run[0]:run[-1] + 1]))
        stroke_thick(p, path, self.devicePixelRatioF())

    def _paint_events(self, p, ld, rect) -> None:
        v0, v1 = self.view
        for it in ld.items:
            events = it.series.events
            if not events:
                continue
            line = QColor(it.color)
            line.setAlpha(90)
            for t, _text in events:
                if not v0 - 1e-9 <= t <= v1 + 1e-9:
                    continue
                x = float(self.x_of(t))
                p.setPen(QPen(line, 1))
                p.drawLine(QPointF(x, rect.top() + 7), QPointF(x, rect.bottom()))
                p.setPen(Qt.PenStyle.NoPen)
                p.setBrush(it.color)
                p.drawPolygon(QPolygonF([QPointF(x - 3.5, rect.top() + 1), QPointF(x + 3.5, rect.top() + 1),
                                         QPointF(x, rect.top() + 7)]))
                p.setBrush(Qt.BrushStyle.NoBrush)

    # ---- overlay: cursor, dots, pills
    def readout_parts(self, k: int, t: float) -> list[tuple]:
        """The pill's pieces for lane k at time t: title, unit, then the values.
        Each piece is ``(text, colour)`` or ``(text, colour, dot colour or None,
        tight)``: a dot is painted before the text, and a tight piece follows the one
        before it with no gap.

        One run: each value in its series' colour ("L 30.1/31.0  R 28.4/29.0", the
        setpoint after the slash in its dimmer hue). Several runs: a dot and the
        values per run, all in the run colour."""
        ld = self.lanes[k]
        lane = ld.lane
        parts: list[tuple] = [(lane.title, self._text(215))]
        if lane.unit and not ld.names:
            parts.append((lane.unit, QColor(theme.MUTED)))
        per_run: dict = {}
        names: list[str] = []
        for it in ld.items:
            s = it.series
            if not len(s.t):
                continue
            if s.name not in names:
                names.append(s.name)
            per_run.setdefault(it.run.key, []).append(
                (it, self._value_text(lane, s, value_at(s, t))))
        labelled = False  # the values carry their series' names
        if len(self.owner.runs) == 1:
            for values in per_run.values():
                primaries = sum(1 for it, _x in values if not it.ref)
                labelled = labelled or primaries > 1
                for it, text in values:
                    if it.ref:
                        parts.append(("/" + text, it.color, None, True))
                    else:
                        label = f"{it.series.name} " if primaries > 1 else ""
                        parts.append((label + text, it.color))
        else:
            many = len(names) > 2
            sel = self.owner.ctx.selection
            for key, values in per_run.items():
                run_color = QColor(sel.color(key))
                # with many series, values group by the first word of their name:
                # "L 30.1/31.0  R 28.4/29.0" (measured / setpoint)
                groups: dict[str, list[str]] = {}
                for it, text in values:
                    groups.setdefault(it.series.name.split(" ")[0] if many else "", []).append(text)
                text = "  ".join((f"{g} " if g else "") + "/".join(v) for g, v in groups.items())
                parts.append((text, run_color, run_color, False))
        if ld.loading:
            parts.append(("loading…", QColor(theme.MUTED)))
        elif not ld.items and ld.missing:
            parts.append(("not logged by this firmware", QColor(theme.MUTED)))
        elif not ld.items:
            parts.append(("no data", QColor(theme.MUTED)))
        elif len(names) == 2 and not labelled:
            parts.append((f"({names[0]} / {names[1]})", QColor(theme.MUTED)))
        return parts

    @staticmethod
    def _value_text(lane: Lane, s: Series, v: float) -> str:
        cats = lane_registry.lane_categories(lane, s)
        if cats:
            return lane_registry.category_name(cats, v)
        if not math.isfinite(v):
            return "–"
        return lane.fmt.format(v)

    def readout_text(self, k: int, t: float) -> str:
        out = ""
        for part in self.readout_parts(k, t):
            tight = len(part) > 3 and part[3]
            out += (part[0] if tight or not out else "  " + part[0])
        return out

    def _paint_cursor(self, p: QPainter) -> None:
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        t = self.owner.ctx.timeline.time
        small = self.small_font()
        p.setFont(small)
        fm = QFontMetricsF(small)
        rects = self.lane_rects()
        x = float(self.x_of(t))
        on_screen = self.plot_left() <= x <= self.plot_right() and bool(self.owner.runs)
        for k, (ld, rect) in enumerate(zip(self.lanes, rects)):
            if on_screen:
                p.setPen(QPen(self._text(200), 1))
                p.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
                lo, hi = ld.yr
                p.setPen(Qt.PenStyle.NoPen)
                for it in ld.items:
                    v = value_at(it.series, t)
                    if v == v:
                        y = float(self.y_of(v, rect, lo, hi))
                        if rect.top() <= y <= rect.bottom():
                            p.setBrush(it.color)
                            p.drawEllipse(QPointF(x, y), 2.6, 2.6)
                p.setBrush(Qt.BrushStyle.NoBrush)
            self._draw_pill(p, rect, self.readout_parts(k, t), fm)
        if self._hover is not None:
            k, hx, text, color = self._hover
            if k < len(rects):
                self._draw_label(p, rects[k], hx, text, color, fm)

    def _draw_pill(self, p, rect: QRectF, parts, fm: QFontMetricsF) -> None:
        """Title and values on a pill (the planner's ``MotionChart._draw_header``);
        a piece may carry a painted dot (a run's colour) or follow the last one tight."""
        gap = 7
        dot_w = round(fm.height() * 0.8)
        x = rect.left() + 4
        box_h = fm.height() + 2
        if rect.top() + 2 + box_h > rect.bottom():
            return
        right = rect.right() - 4
        shown = []  # (text, colour, dot colour, gap before, text width)
        for part in parts:
            text, color = part[0], part[1]
            dot = part[2] if len(part) > 2 else None
            before = 0 if not shown or (len(part) > 3 and part[3]) else gap
            lead = dot_w if dot is not None else 0
            w = fm.horizontalAdvance(text)
            if x + before + lead + w > right:
                room = right - x - before - lead
                if room > fm.horizontalAdvance("…") + 8:
                    shown.append((elide(fm, text, room), color, dot, before, room))
                break
            shown.append((text, color, dot, before, w))
            x += before + lead + w
        if not shown:
            return
        width = sum(b + (dot_w if d is not None else 0) + w for _t, _c, d, b, w in shown)
        box = QRectF(rect.left() + 4, rect.top() + 2, width + 10, box_h)
        pill = QColor(self.palette().color(QPalette.ColorRole.Base))
        pill.setAlpha(215)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(pill)
        p.drawRoundedRect(box, 3, 3)
        p.setBrush(Qt.BrushStyle.NoBrush)
        x = box.left() + 5
        for text, color, dot, before, w in shown:
            x += before
            if dot is not None:
                paint_dot(p, QPointF(x + dot_w * 0.3, box.center().y()), fm.height() * 0.22, dot)
                x += dot_w
            p.setPen(color)
            p.drawText(QPointF(x, box.top() + 1 + fm.ascent()), text)
            x += w

    def _draw_label(self, p, rect, x, text, color, fm) -> None:
        text = text.splitlines()[0] if text else ""
        w = min(fm.horizontalAdvance(text) + 10, rect.width() - 8)
        left = min(max(x + 6, rect.left() + 4), rect.right() - w - 4)
        box = QRectF(left, rect.top() + 4 + fm.height() + 2, w, fm.height() + 2)
        if box.bottom() > rect.bottom():
            box.moveTop(rect.top() + 2)
        bg = QColor(theme.PANEL)
        bg.setAlpha(235)
        p.setPen(QPen(QColor(color), 1))
        p.setBrush(bg)
        p.drawRoundedRect(box, 3, 3)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(self._text(230))
        p.drawText(box.adjusted(5, 0, -5, 0), Qt.AlignmentFlag.AlignVCenter,
                   elide(fm, text, box.width() - 10))

    # ---- interaction
    def lane_at(self, y: float) -> int | None:
        for k, rect in enumerate(self.lane_rects()):
            if rect.top() <= y <= rect.bottom():
                return k
        return None

    def _event_near(self, k: int, x: float):
        best = None
        for it in self.lanes[k].items:
            for t, text in it.series.events:
                d = abs(float(self.x_of(t)) - x)
                if d <= EVENT_HOVER_PX and (best is None or d < best[0]):
                    best = (d, float(self.x_of(t)), text, it.color)
        return best

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton and self.view is not None:
            self._press = (event.position().x(), self.view)
            self._dragging = False
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        try:
            pos = event.position()
            if self._press is not None and event.buttons() & Qt.MouseButton.LeftButton:
                start_x, (v0, v1) = self._press
                if self._dragging or abs(pos.x() - start_x) > DRAG_THRESHOLD:
                    self._dragging = True
                    shift = (pos.x() - start_x) / max(self.plot_right() - self.plot_left(), 1) * (v1 - v0)
                    self.set_view(v0 - shift, v1 - shift)
                    self.setCursor(Qt.CursorShape.ClosedHandCursor)
                return
            hover = None
            k = self.lane_at(pos.y())
            if k is not None and self.view is not None:
                near = self._event_near(k, pos.x())
                if near is not None:
                    hover = (k, near[1], near[2], near[3])
            if hover != self._hover:
                self._hover = hover
                self.update()
            self.owner.hover_x(pos.x(), event.buttons())
        except Exception:
            logger.exception("Lanes mouse move failed")

    def mouseReleaseEvent(self, event):
        try:
            if event.button() == Qt.MouseButton.LeftButton and self._press is not None:
                if not self._dragging and self.view is not None:
                    x = event.position().x()
                    if self.plot_left() <= x <= self.plot_right():
                        self.owner.ctx.set_cursor(self.t_of(x))
                self._press = None
                self._dragging = False
                self.unsetCursor()
        except Exception:
            logger.exception("Lanes mouse release failed")
        super().mouseReleaseEvent(event)

    def mouseDoubleClickEvent(self, event):
        try:
            self.fit()
        except Exception:
            logger.exception("Lanes fit failed")

    def wheelEvent(self, event):
        try:
            if event.modifiers() & Qt.KeyboardModifier.ShiftModifier or self.view is None:
                event.ignore()  # the scroll area scrolls the lanes
                return
            d = event.angleDelta()
            if abs(d.x()) > abs(d.y()):
                self.pan_by_px(-d.x() / 120.0 * 0.1 * (self.plot_right() - self.plot_left()))
            elif d.y():
                self.zoom_at(event.position().x(), d.y())
            event.accept()
        except Exception:
            logger.exception("Lanes wheel failed")

    def leaveEvent(self, event):
        if self._hover is not None:
            self._hover = None
            self.update()
        super().leaveEvent(event)


class TimeAxis(QWidget):
    """The one time axis under the lanes, aligned with the chart's plot area."""

    def __init__(self, chart: LaneChart, parent=None):
        super().__init__(parent)
        self.chart = chart
        self.setFixedHeight(AXIS_H)

    def _offset(self) -> float:
        return float(self.chart.mapTo(self.window(), self.chart.rect().topLeft()).x()
                     - self.mapTo(self.window(), self.rect().topLeft()).x())

    def paintEvent(self, event):
        p = QPainter(self)
        try:
            p.fillRect(self.rect(), self.palette().color(QPalette.ColorRole.Window))
            ch = self.chart
            if ch.view is None or not ch.lanes:
                return
            off = self._offset()
            font = ch.small_font()
            p.setFont(font)
            left, right = ch.plot_left() + off, ch.plot_right() + off
            v0, v1 = ch.view
            step = nice_step(v1 - v0, max(int((right - left) // 80), 1))
            c = QColor(theme.FOREGROUND)
            c.setAlpha(140)
            p.setPen(c)
            t = math.ceil(v0 / step) * step
            decimals = max(0, -int(math.floor(math.log10(step))) if step < 1 else 0)
            while t <= v1 + 1e-9:
                x = float(ch.x_of(t)) + off
                p.drawLine(QPointF(x, 0), QPointF(x, 3))
                p.drawText(QRectF(x - 32, 3, 64, AXIS_H - 3),
                           Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop,
                           f"{t:.{decimals}f} s")
                t += step
        finally:
            p.end()

    def wheelEvent(self, event):
        ch = self.chart
        d = event.angleDelta()
        x = event.position().x() - self._offset()
        if abs(d.x()) > abs(d.y()):
            ch.pan_by_px(-d.x() / 120.0 * 0.1 * (ch.plot_right() - ch.plot_left()))
        elif d.y():
            ch.zoom_at(x, d.y())

    def mouseDoubleClickEvent(self, event):
        self.chart.fit()


def not_logged_text(lane: Lane) -> str:
    """The empty lane's note: "not logged by this log's firmware (needs DRIVECTL,
    firmware from 2026-11-11)"."""
    needs = lane.needs_text
    return "not logged by this log's firmware" + (f" (needs {needs})" if needs else "")


def log_streams(ctx, run) -> set | None:
    """The streams the index found in a run's log (``index_scan.STREAMS`` names), or
    None while the log's detail scan is not in yet."""
    index = getattr(ctx, "index", None)
    entry = index.entries.get(run.key.log) if index is not None else None
    if entry is None or not entry.detail:
        return None
    return set(entry.detail.get("streams") or ())


def lane_missing(ctx, lane: Lane, runs) -> bool:
    """True when the lane names its streams and none of the runs' logs has any of them
    (a log not scanned yet counts as having them)."""
    if not lane.streams or not runs:
        return False
    for run in runs:
        found = log_streams(ctx, run)
        if found is None or found.intersection(lane.streams):
            return False
    return True


class _PrepareBridge(QObject):
    done = pyqtSignal(object)


class LanesView(QWidget):
    def __init__(self, ctx, parent=None):
        super().__init__(parent)
        self.ctx = ctx
        self.runs: list[RunData] = []
        self.visible_ids: list[str] = [l.id for l in lane_registry.all_lanes() if l.visible]
        #: the shown lane ids, read by the loader thread (replaced, never mutated)
        self.shown_ids_snapshot: tuple = tuple(self.visible_ids)
        self.show_band = True
        self._pool: ThreadPoolExecutor | None = None
        self._pending: set = set()  # (hook id, RunKey) being prepared
        self._bridge = _PrepareBridge(self)
        self._bridge.done.connect(self._guard(self._on_prepared))
        self.timings: dict[str, float] = {}

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        # One checkable action per lane, shared by its toolbar button, its group menu
        # and the toolbar's More menu
        self.lane_actions: dict[str, QAction] = {}
        self.groups: list[tuple[str, list[str]]] = []
        for lane in lane_registry.all_lanes():
            self._lane_action(lane)
        bar = LaneToolbar(self, ctx.timeline)
        self.band_box = bar.band_box
        self.band_box.toggled.connect(self._guard(self._on_band))
        self.fit_button = bar.fit_button
        self.fit_button.clicked.connect(self._guard(lambda *_: self.fit_x()))
        self.cursor_label = bar.readout
        self.toolbar = bar
        layout.addWidget(bar)

        self.chart = LaneChart(self)
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.scroll.setWidget(self.chart)
        layout.addWidget(self.scroll, 1)
        self.axis = TimeAxis(self.chart)
        layout.addWidget(self.axis)
        self.chart.view_changed.connect(self._guard(self._on_view_changed))
        self.setMinimumHeight(TOP_PAD + MIN_LANE_H + AXIS_H + 30)
        self._build_lanes()

    def _lane_action(self, lane: Lane) -> QAction:
        """The lane's toggle: its short title, its colour dots, checked = shown."""
        act = QAction(lane.short or lane.title, self)
        act.setCheckable(True)
        act.setChecked(lane.id in self.visible_ids)
        act.setIcon(dots_icon(palette.lane_signature(lane.id, lane.group, lane.colors)))
        unit = "states" if lane.categorical else lane.unit
        title = f"{lane.title} ({unit})" if unit else lane.title
        act.setText(title)  # menus show the full title...
        act.setIconText(lane.short or lane.title)  # ...the toolbar button the short one
        tip = f"{title}: {lane.description}" if lane.description else title
        if lane.needs_text:
            tip += f"\nNeeds {lane.needs_text}."
        act.setToolTip(tip)
        act.setData(tip)  # the tooltip without the "not logged" note (_mark_available)
        act.toggled.connect(self._guard(lambda on, lid=lane.id: self.set_lane_visible(lid, on)))
        self.lane_actions[lane.id] = act
        for group, ids in self.groups:
            if group == lane.group:
                ids.append(lane.id)
                break
        else:
            self.groups.append((lane.group, [lane.id]))
        return act

    def add_robot_toggle(self, action: QAction) -> None:
        """View > Robot Preview as a toolbar button after play / pause (the planner's
        ``MotionPanel.add_robot_toggle``)."""
        self.toolbar.add_robot_toggle(action)

    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                fn(*args)
            except Exception:
                logger.exception("Lanes handler failed")
        return call

    # ---- older names the window and tests use
    @property
    def plots(self) -> list[LaneData]:
        return self.chart.lanes

    # ---- lanes shown
    def set_lane_visible(self, lane_id: str, on: bool) -> None:
        if on and lane_id not in self.visible_ids:
            order = [l.id for l in lane_registry.all_lanes()]
            self.visible_ids.append(lane_id)
            self.visible_ids.sort(key=lambda i: order.index(i) if i in order else 999)
        elif not on and lane_id in self.visible_ids:
            self.visible_ids.remove(lane_id)
        else:
            return
        self._build_lanes()

    def set_visible_ids(self, ids) -> None:
        known = {l.id for l in lane_registry.all_lanes()}
        order = [l.id for l in lane_registry.all_lanes()]
        self.visible_ids = sorted(dict.fromkeys(i for i in ids if i in known), key=order.index)
        self._build_lanes()

    def _on_band(self, on: bool) -> None:
        self.show_band = on
        self._draw_all()

    # ---- building
    def _sync_actions(self) -> None:
        """Lane toggles follow ``visible_ids`` (and lanes registered since start)."""
        for lane in lane_registry.all_lanes():
            if lane.id not in self.lane_actions:
                self._lane_action(lane)
        known = {lane.id for lane in lane_registry.all_lanes()}
        for group, ids in self.groups:
            ids[:] = [i for i in ids if i in known]
        self.groups = [(g, ids) for g, ids in self.groups if ids]
        shown = set(self.visible_ids)
        for lid, act in self.lane_actions.items():
            if act.isChecked() != (lid in shown):
                act.blockSignals(True)
                act.setChecked(lid in shown)
                act.blockSignals(False)
        toolbar = getattr(self, "toolbar", None)
        if toolbar is not None:
            toolbar.refresh()
        self._mark_available()

    def _mark_available(self) -> None:
        """Dim the toggles (buttons and menu entries) of lanes that no selected run's
        firmware logs: muted dots, italic, the reason in the tooltip. They still turn
        on, and then say the same in the lane."""
        self.unavailable = set()
        for lane in lane_registry.all_lanes():
            act = self.lane_actions.get(lane.id)
            if act is None:
                continue
            missing = lane_missing(self.ctx, lane, self.runs)
            if missing:
                self.unavailable.add(lane.id)
            if act.property("missing") == missing:
                continue
            act.setProperty("missing", missing)
            colors = ([theme.MUTED] * max(1, len(palette.lane_signature(
                lane.id, lane.group, lane.colors))) if missing else
                palette.lane_signature(lane.id, lane.group, lane.colors))
            act.setIcon(dots_icon(colors))
            font = act.font()
            font.setItalic(missing)
            act.setFont(font)
            base = act.data() or act.toolTip()
            act.setToolTip(f"{base}\n\nNot logged by the selected runs' firmware "
                           f"(needs {lane.needs_text})." if missing else base)
        toolbar = getattr(self, "toolbar", None)
        if toolbar is not None:
            toolbar.mark_unavailable(self.unavailable)

    def _build_lanes(self) -> None:
        self._sync_actions()
        self.shown_ids_snapshot = tuple(self.visible_ids)
        lanes = [lane_registry.get_lane(i) for i in self.visible_ids]
        self.chart.lanes = [LaneData(lane=l) for l in lanes if l is not None]
        self.chart.updateGeometry()
        self._prepare_shown()
        self._draw_all()

    def set_runs(self, runs: list[RunData]) -> None:
        had = bool(self.runs)
        self.runs = list(runs)
        self._mark_available()
        self._prepare_shown()
        longest = max((r.duration for r in self.runs), default=0.0)
        self.chart.set_full(longest if longest > 0 else 1.0, refit=not had)
        self._draw_all()

    def _draw_all(self) -> None:
        sel = self.ctx.selection
        slots = {r.key: k for k, r in enumerate(self.runs)}
        single = len(self.runs) == 1
        for ld in self.chart.lanes:
            lane = ld.lane
            ld.items = []
            ld.bands = []
            ld.names = tuple(lane.categories) if lane.categories else None
            by_name: dict[str, list[Series]] = {}
            prep = lane.prepare
            ld.missing = lane_missing(self.ctx, lane, self.runs)
            ld.loading = not ld.missing and prep is not None and any(
                not lane_registry.is_prepared(r, prep) for r in self.runs)
            for run in self.runs:
                if prep is not None and not lane_registry.is_prepared(run, prep):
                    continue
                color = sel.color(run.key)
                series = lane_registry.safe_series(lane, run)
                tones = lane.tones or len(series) > 3
                # one run: a hue per series, as the planner; several: the run colour
                own = series_colors(lane, series) if single else None
                for k, s in enumerate(series):
                    s.t = np.asarray(s.t, dtype=float)
                    s.y = np.asarray(s.y, dtype=float)
                    if ld.names is None and s.categories:
                        ld.names = tuple(s.categories)
                    if own is not None:
                        c = own[k]
                    else:
                        c = toned(color, s.tone if s.tone is not None else k) if tones else QColor(color)
                    ld.items.append(_Item(run, s, c, slots[run.key],
                                          ref=single and palette.is_reference(s.name)
                                          and k > 0))
                    if s.band and len(s.t) and not lane_registry.lane_categories(lane, s):
                        by_name.setdefault(s.name, []).append(s)
            if len(self.runs) >= 2:
                for group in by_name.values():
                    if len(group) >= 2:
                        t, mean, std = band_stats(group)
                        if np.isfinite(mean).sum() >= 2:
                            ld.bands.append((t, mean, std))
        self.chart.invalidate()
        self.axis.update()
        self.on_cursor(self.ctx.timeline.time)

    # ---- lazy prepare
    def _prepare_shown(self) -> None:
        """Prepare the loaded runs for the shown lanes that need it, off the UI thread."""
        hooks = lane_registry.prepares_for(self.visible_ids)
        for fn in hooks:
            hid = lane_registry._hook_id(fn)
            for run in self.runs:
                if lane_registry.is_prepared(run, fn) or (hid, run.key) in self._pending:
                    continue
                self._pending.add((hid, run.key))
                if self._pool is None:
                    self._pool = ThreadPoolExecutor(1, thread_name_prefix="lane-prepare")
                bridge = self._bridge

                def work(run=run, fn=fn, hid=hid):
                    lane_registry.run_prepare(run, fn)
                    try:
                        bridge.done.emit((hid, run.key))
                    except RuntimeError:
                        pass  # the view was deleted meanwhile
                self._pool.submit(work)

    def _on_prepared(self, job) -> None:
        self._pending.discard(job)
        if not any(h == job[0] for h, _k in self._pending):
            self._draw_all()

    def shutdown(self) -> None:
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._pool = None

    def wait_prepared(self, timeout: float = 30.0) -> bool:
        """Tests: pump events until no prepare is pending."""
        import time

        from PyQt6.QtTest import QTest

        end = time.time() + timeout
        while self._pending and time.time() < end:
            QTest.qWait(20)
        return not self._pending

    # ---- time view
    def fit_x(self) -> None:
        self.chart.fit()

    def _on_view_changed(self) -> None:
        self.axis.update()
        self._update_label(self.ctx.timeline.time)

    # ---- cursor
    def on_cursor(self, t: float) -> None:
        if self.ctx.timeline.playing:
            self.chart.follow(t)
        self.chart.update()
        self._update_label(t)

    def _update_label(self, t: float) -> None:
        if not self.runs:
            self.cursor_label.setText("")
            return
        text = f"t {t:.2f} s"
        if self.chart.is_zoomed():
            v0, v1 = self.chart.view
            text += f"  ·  {v0:.2f}–{v1:.2f} s  ·  {ZOOM_HINT}"
        self.cursor_label.setText(text)

    def clear_hover(self) -> None:
        if self.chart._hover is not None:
            self.chart._hover = None
            self.chart.update()

    def hover_x(self, x: float, buttons=None) -> None:
        """The pointer is over the lanes at chart x: move the cursor there (not while
        playing or with a button held: the event's buttons when given)."""
        if buttons is None:
            buttons = QApplication.mouseButtons()
        if self.ctx.timeline.playing or buttons != Qt.MouseButton.NoButton:
            return
        ch = self.chart
        if not self.runs or ch.view is None or not ch.plot_left() <= x <= ch.plot_right():
            return
        self.ctx.set_cursor(ch.t_of(x))

    def state(self) -> dict:
        return {"lanes": list(self.visible_ids), "band": self.show_band}

    def set_state(self, state: dict) -> None:
        if state.get("lanes"):
            self.set_visible_ids(state["lanes"])
        self.band_box.setChecked(state.get("band", True) not in (False, "false"))
