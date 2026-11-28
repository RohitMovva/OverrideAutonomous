"""Field view: the tinted Override field with the planned path, each run's trace, a
robot footprint per run at the cursor time, and markers for actions, distance resets
and warnings.

Coordinates. Logs are inches and radians, origin at the field centre, in the
robot's math frame: +x right, +y up the screen, theta counter-clockwise from +x.
The planner draws +y screen-down, and its trajectory export writes ``y * -12``
(``gui_manager._trajectory_rows``), so a route node at planner (x, y) appears in
the log as (x, -y). This view plots log coordinates directly in pyqtgraph's y-up
view and draws the field image unflipped (image row 0 at the top, +FIELD/2), so a
route looks exactly as it does on the planner's canvas.
"""

from __future__ import annotations

import logging
import math

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import QPointF, Qt, pyqtSignal
from PyQt6.QtGui import QBrush, QColor, QImage, QPen, QPixmap, QPolygonF, QTransform
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QGraphicsPixmapItem,
    QGraphicsPolygonItem,
    QLabel,
    QVBoxLayout,
    QWidget,
)

from .. import palette, planner_bridge
from ..planner_bridge import theme
from ..run_data import RunData
from .style import PriorityRow

logger = logging.getLogger(__name__)

#: Robot footprint, inches, as the planner draws it (``RobotVisualizer``): its rect is
#: ``robot.width`` long along the heading (local x, where the front marker points) and
#: ``robot.length`` across. Read from the planner's config.yaml; these are the fallback.
ROBOT_WIDTH, ROBOT_LENGTH = planner_bridge.DEFAULT_ROBOT_WIDTH, planner_bridge.DEFAULT_ROBOT_LENGTH
#: Front marker size as a fraction of the shorter side (``RobotVisualizer.paint``)
NOSE_FRACTION = 0.22
#: Margin around the field at "Fit field" and the furthest zoom-out, as a fraction
FIELD_MARGIN = 0.01
TINT_CACHE_VERSION = 1
HOVER_PX = 12

#: colour-by mode -> (label, array, lo, hi, unit)
COLOR_MODES = {
    "run": ("Run", None, 0, 1, ""),
    "cross": ("Cross-track error", "cross", 0.0, 3.0, "in"),
    "saturation": ("Voltage saturation", "saturated", 0.0, 1.0, ""),
    "speed": ("Speed", "speed", 0.0, 60.0, "in/s"),
}
GRADIENT = ((0.0, theme.CYAN), (0.5, theme.PURPLE), (1.0, theme.CRAWL))
BINS = 12


def _gradient_rgb(u: np.ndarray) -> np.ndarray:
    stops = np.array([s for s, _ in GRADIENT])
    rgb = np.array([[int(c[i:i + 2], 16) for i in (1, 3, 5)] for _, c in GRADIENT], float)
    u = np.clip(u, 0, 1)
    return np.stack([np.interp(u, stops, rgb[:, k]) for k in range(3)], axis=-1)


def gradient_css() -> str:
    stops = ", ".join(f"stop:{s} {c}" for s, c in GRADIENT)
    return f"qlineargradient(x1:0, y1:0, x2:1, y2:0, {stops})"


def footprint(x: float, y: float, th: float, along=ROBOT_WIDTH, across=ROBOT_LENGTH):
    """Corners of the robot rectangle (log frame), front edge first two. ``along`` is
    the side parallel to the heading (the planner's robot.width), ``across`` the
    other (robot.length)."""
    c, s = math.cos(th), math.sin(th)
    ha, hc = along / 2, across / 2
    pts = [(ha, hc), (ha, -hc), (-ha, -hc), (-ha, hc)]
    return [(x + px * c - py * s, y + px * s + py * c) for px, py in pts]


def nose_points(x: float, y: float, th: float, along=ROBOT_WIDTH, across=ROBOT_LENGTH):
    """The planner's front marker: a triangle inside the footprint, its tip at the
    middle of the front edge (``RobotVisualizer.paint``)."""
    c, s = math.cos(th), math.sin(th)
    tip = min(along, across) * NOSE_FRACTION
    ha = along / 2
    pts = [(ha, 0.0), (ha - tip, -tip * 0.8), (ha - tip, tip * 0.8)]
    return [(x + px * c - py * s, y + px * s + py * c) for px, py in pts]


def coords_text(x: float, y: float) -> str:
    """The planner's status-bar position format (``update_coordinate_display``):
    inches from the field centre, in the log's frame (+y up the screen)."""
    return f"x {x:7.2f}   y {y:7.2f} in"


def clamp_view(rect, view_px, field_in, margin=FIELD_MARGIN):
    """The view range the field view may show, as the planner's canvas allows: never
    zoomed out past the whole field fitting the view, never panned past the field's
    edges (an axis the field does not fill stays centred). ``rect`` is (x0, y0, x1,
    y1) in inches, ``view_px`` the view's (width, height) in pixels. Returns the
    clamped (x0, y0, x1, y1), or None when ``rect`` is already allowed."""
    x0, y0, x1, y1 = rect
    w_px, h_px = max(view_px[0], 1.0), max(view_px[1], 1.0)
    full = field_in * (1 + 2 * margin)
    fit = max(full / w_px, full / h_px)  # inches per pixel with the field just fitting
    scale = max((x1 - x0) / w_px, (y1 - y0) / h_px)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    if scale > fit * (1 + 1e-6):
        scale = fit
    span_x, span_y = scale * w_px, scale * h_px
    half = full / 2

    def centre(c, span):
        if span >= full - 1e-9:
            return 0.0
        return min(max(c, -half + span / 2), half - span / 2)

    cx, cy = centre(cx, span_x), centre(cy, span_y)
    out = (cx - span_x / 2, cy - span_y / 2, cx + span_x / 2, cy + span_y / 2)
    if all(abs(a - b) <= 1e-6 * max(1.0, field_in) for a, b in zip(out, rect)):
        return None
    return out


def load_field_pixmap(field_name: str, cache_dir) -> QPixmap:
    """The field image with its tiles tinted to the theme, cached as PNG."""
    path = planner_bridge.field_image_path(field_name)
    strength = theme.FIELD_TILE_STRENGTH
    try:
        mtime = path.stat().st_mtime_ns
    except OSError:
        return QPixmap()
    cached = cache_dir / f"field_{path.stem}_{strength:.2f}_{theme.FIELD_TILE_TINT[1:]}_{mtime}_v{TINT_CACHE_VERSION}.png"
    if cached.is_file():
        pm = QPixmap(str(cached))
        if not pm.isNull():
            return pm
    image = QImage(str(path))
    if image.isNull():
        return QPixmap()
    tinted = planner_bridge.tint_image(image, theme.FIELD_TILE_TINT, strength, theme.FIELD_TILE_GAIN)
    try:
        tinted.save(str(cached))
    except Exception:
        logger.exception("Could not cache the tinted field")
    return QPixmap.fromImage(tinted)


class FieldView(QWidget):
    """Draws ``runs`` (list of RunData, selection order) over the field."""

    hover_point = pyqtSignal(float, float)
    #: the pointer's field position as the planner's status bar writes it
    #: ("x  -45.20   y  -14.30 in"), "" when the pointer leaves the field
    coords_changed = pyqtSignal(str)

    def __init__(self, ctx, parent=None):
        super().__init__(parent)
        self.ctx = ctx
        self.runs: list[RunData] = []
        self.color_mode = "run"
        self.field_choice = "Auto"
        self.show_markers = True
        self._field_name = None
        self._pixmaps: dict[str, QPixmap] = {}
        self._run_items: list = []
        self._robots: dict = {}  # key -> (body polygon item, nose polygon item)
        self._fitted_runs = False
        self.robot_along, self.robot_across = planner_bridge.robot_size()
        self.show_robot = True  # View > Robot Preview (Ctrl+R); playing shows it anyway
        self._clamping = False

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        # One line that never forces the window wider: on a narrow centre the labels
        # and the colour scale hide first (PriorityRow)
        bar = PriorityRow(margins=(8, 4, 8, 4), spacing=8)
        bar.add(QLabel("Colour by"), priority=10)
        self.color_combo = QComboBox()
        for key, (label, *_rest) in COLOR_MODES.items():
            self.color_combo.addItem(label, key)
        self.color_combo.setToolTip("Colour the traces by")
        bar.add(self.color_combo)
        self.scale_low = QLabel()
        self.scale_bar = QLabel()
        self.scale_bar.setFixedSize(70, 10)
        self.scale_bar.setStyleSheet(f"background: {gradient_css()}; border-radius: 3px;")
        self.scale_high = QLabel()
        for w in (self.scale_low, self.scale_bar, self.scale_high):
            bar.add(w, priority=30)
        bar.add_spacing(6)
        bar.add(QLabel("Field"), priority=12)
        self.field_combo = QComboBox()
        self.field_combo.addItem("Auto")
        for name in planner_bridge.FIELDS:
            self.field_combo.addItem(name)
        self.field_combo.setToolTip("Field image (Auto: skills routes on the skills field)")
        bar.add(self.field_combo)
        self.markers_box = QCheckBox("Markers")
        self.markers_box.setChecked(True)
        self.markers_box.setToolTip("Action points (diamonds), distance resets (crosses), "
                                    "warnings and errors (triangles)")
        bar.add(self.markers_box, priority=20)
        # Fit to Runs / Fit Field (Ctrl+9 / Ctrl+0) and the pointer's coordinates live
        # where the planner has them: the View menu and the status bar's left corner
        bar.add_stretch(1)
        self.toolbar = bar
        layout.addWidget(bar)

        self.plot = pg.PlotWidget(background=theme.BACKGROUND)
        self.plot.setAspectLocked(True)
        self.plot.hideAxis("left")
        self.plot.hideAxis("bottom")
        self.plot.setMenuEnabled(False)
        self.plot.hideButtons()
        self.vb = self.plot.getPlotItem().getViewBox()
        self.vb.setDefaultPadding(FIELD_MARGIN)
        layout.addWidget(self.plot, 1)
        # Zoom and pan stay on the field, as on the planner's canvas
        self.vb.sigRangeChanged.connect(self._guard(lambda *_: self._clamp_view()))
        self.vb.sigResized.connect(self._guard(lambda *_: self._clamp_view()))

        self.field_item = QGraphicsPixmapItem()
        self.field_item.setTransformationMode(Qt.TransformationMode.SmoothTransformation)
        self.field_item.setZValue(-100)
        self.vb.addItem(self.field_item, ignoreBounds=True)

        # Overlays redrawn on every cursor move
        self.goal_dots = pg.ScatterPlotItem(size=9, pxMode=True)
        self.goal_dots.setZValue(30)
        self.error_lines = pg.PlotCurveItem(connect="pairs")
        self.error_lines.setZValue(29)
        self.vb.addItem(self.error_lines)
        self.vb.addItem(self.goal_dots)

        self.color_combo.currentIndexChanged.connect(self._guard(self._on_color_mode))
        self.field_combo.currentIndexChanged.connect(self._guard(self._on_field_choice))
        self.markers_box.toggled.connect(self._guard(self._on_markers))
        self.plot.scene().sigMouseMoved.connect(self._guard(self._on_mouse_moved))
        ctx.timeline.playing_changed.connect(self._guard(
            lambda _on: self.on_cursor(self.ctx.timeline.time)))
        self._update_scale_labels()
        self._set_field("Override Match")
        self.fit_field()

    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                fn(*args)
            except Exception:
                logger.exception("Field view handler failed")
        return call

    # ---- field
    def _set_field(self, name: str) -> None:
        if name == self._field_name:
            return
        pm = self._pixmaps.get(name)
        if pm is None:
            pm = load_field_pixmap(name, self.ctx.cache_dir)
            self._pixmaps[name] = pm
        self._field_name = name
        self.field_item.setPixmap(pm)
        if not pm.isNull():
            size = planner_bridge.FIELD_IMAGE_IN
            s = size / pm.width()
            # pixel (0, 0) -> (-size/2, +size/2): image top is field +y (y-up view)
            self.field_item.setTransform(QTransform(s, 0, 0, -s, -size / 2, size / 2))

    def _auto_field(self) -> str:
        if self.field_choice != "Auto":
            return self.field_choice
        names = list(planner_bridge.FIELDS)
        skills = next((n for n in names if "skills" in n.lower()), names[-1])
        match = next((n for n in names if "match" in n.lower()), names[0])
        if any(r.route and "skills" in r.route.lower() for r in self.runs):
            return skills
        return match

    @property
    def field_name(self) -> str:
        return self._field_name

    def _on_field_choice(self, _i) -> None:
        self.field_choice = self.field_combo.currentText()
        self._set_field(self._auto_field())

    def fit_field(self) -> None:
        h = planner_bridge.FIELD_IMAGE_IN / 2
        self.vb.setRange(xRange=(-h, h), yRange=(-h, h), padding=FIELD_MARGIN)
        self._clamp_view()

    def zoom(self, factor: float) -> None:
        """Zoom about the view's centre (Ctrl+= / Ctrl+-), within the field clamp."""
        (x0, x1), (y0, y1) = self.vb.viewRange()
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        hx, hy = (x1 - x0) / 2 / factor, (y1 - y0) / 2 / factor
        self.vb.setRange(xRange=(cx - hx, cx + hx), yRange=(cy - hy, cy + hy), padding=0)
        self._clamp_view()

    def set_robot_visible(self, on: bool) -> None:
        self.show_robot = bool(on)
        self.on_cursor(self.ctx.timeline.time)

    def robot_visible(self) -> bool:
        return self.show_robot or self.ctx.timeline.playing

    def _clamp_view(self) -> None:
        """Keep the view on the field (``clamp_view``)."""
        if self._clamping:
            return
        w, h = self.vb.width(), self.vb.height()
        if w < 2 or h < 2:
            return
        (x0, x1), (y0, y1) = self.vb.viewRange()
        out = clamp_view((x0, y0, x1, y1), (w, h), planner_bridge.FIELD_IMAGE_IN)
        if out is None:
            return
        self._clamping = True
        try:
            self.vb.setRange(xRange=(out[0], out[2]), yRange=(out[1], out[3]), padding=0)
        finally:
            self._clamping = False

    def fit_runs(self) -> None:
        xs, ys = [], []
        for r in self.runs:
            for kx, ky in (("x", "y"), ("gx", "gy")):
                xs.append(r[kx])
                ys.append(r[ky])
        if not xs:
            self.fit_field()
            return
        x = np.concatenate(xs)
        y = np.concatenate(ys)
        ok = np.isfinite(x) & np.isfinite(y)
        if not ok.any():
            self.fit_field()
            return
        pad = max(self.robot_along, self.robot_across)
        self.vb.setRange(xRange=(x[ok].min() - pad, x[ok].max() + pad),
                         yRange=(y[ok].min() - pad, y[ok].max() + pad), padding=0.02)
        self._clamp_view()

    # ---- runs
    def set_runs(self, runs: list[RunData]) -> None:
        self.runs = list(runs)
        self._set_field(self._auto_field())
        self._redraw()
        self.on_cursor(self.ctx.timeline.time)

    def _clear(self) -> None:
        for item in self._run_items:
            self.vb.removeItem(item)
        self._run_items = []
        for body, nose in self._robots.values():
            self.vb.removeItem(body)
            self.vb.removeItem(nose)
        self._robots = {}

    def _add(self, item, z=0):
        item.setZValue(z)
        self.vb.addItem(item)
        self._run_items.append(item)
        return item

    def _redraw(self) -> None:
        self._clear()
        sel = self.ctx.selection
        # Planned path: once per route (runs of one route share their Goal: sequence)
        seen = set()
        for r in self.runs:
            route = r.route or r.key.log
            if route in seen or not r.has("gx"):
                continue
            seen.add(route)
            pen = pg.mkPen(QColor(palette.PLANNED), width=1.6, style=Qt.PenStyle.DashLine)
            pen.setCosmetic(True)
            planned = self._add(pg.PlotCurveItem(r["gx"], r["gy"], pen=pen, connect="finite"), 5)
            planned.setOpacity(0.75)
            start = pg.ScatterPlotItem([r["gx"][0]], [r["gy"][0]], symbol="o", size=10,
                                       pen=pg.mkPen(palette.PLANNED, width=1.5), brush=None)
            self._add(start, 6)
        for r in self.runs:
            self._draw_trace(r, sel.color(r.key), sel.slot(r.key))
        if self.show_markers:
            self._draw_markers()
        for r in self.runs:
            # The planner's RobotVisualizer, in the run's colour: outline 2 px, fill at
            # alpha 40, the front marker a filled triangle inside the front edge
            color = QColor(sel.color(r.key))
            body = QGraphicsPolygonItem()
            pen = QPen(color, 2)
            pen.setCosmetic(True)
            pen.setJoinStyle(Qt.PenJoinStyle.MiterJoin)
            body.setPen(pen)
            fill = QColor(color)
            fill.setAlpha(40)
            body.setBrush(QBrush(fill))
            body.setZValue(40)
            nose = QGraphicsPolygonItem()
            nose.setPen(QPen(Qt.PenStyle.NoPen))
            nose.setBrush(QBrush(color))
            nose.setZValue(41)
            self.vb.addItem(body)
            self.vb.addItem(nose)
            self._robots[r.key] = (body, nose)

    def _draw_trace(self, r: RunData, color: QColor, slot: int) -> None:
        x, y = r["x"], r["y"]
        mode = self.color_mode
        if mode == "run":
            pen = pg.mkPen(color, width=2.2,
                           style=Qt.PenStyle.DashLine if palette.dashed_for_slot(slot) else Qt.PenStyle.SolidLine)
            pen.setCosmetic(True)
            self._add(pg.PlotCurveItem(x, y, pen=pen, connect="finite"), 10)
            return
        _label, key, lo, hi, _unit = COLOR_MODES[mode]
        values = np.abs(r[key]) if r.has(key) else np.zeros(len(x))
        u = (values - lo) / (hi - lo) if hi > lo else values
        # segment i runs from tick i to i+1, coloured by the larger end
        seg = np.fmax(u[:-1], u[1:]) if len(u) > 1 else u[:0]
        seg = np.nan_to_num(seg, nan=0.0)
        if mode == "saturation":
            bins = (seg >= 0.5).astype(int)
            colors = [QColor(color), QColor(theme.CRAWL)]
            colors[0].setAlpha(150)
            widths = [2.0, 3.2]
        else:
            bins = np.clip((seg * BINS).astype(int), 0, BINS - 1)
            rgb = _gradient_rgb((np.arange(BINS) + 0.5) / BINS)
            colors = [QColor(int(c[0]), int(c[1]), int(c[2])) for c in rgb]
            widths = [2.6] * BINS
        for b, (c, w) in enumerate(zip(colors, widths)):
            idx = np.flatnonzero(bins == b)
            if not len(idx):
                continue
            px = np.empty(2 * len(idx))
            py = np.empty(2 * len(idx))
            px[0::2], px[1::2] = x[idx], x[idx + 1]
            py[0::2], py[1::2] = y[idx], y[idx + 1]
            ok = np.isfinite(px) & np.isfinite(py)
            ok = ok[0::2] & ok[1::2]
            ok2 = np.repeat(ok, 2)
            pen = pg.mkPen(c, width=w)
            pen.setCosmetic(True)
            self._add(pg.PlotCurveItem(px[ok2], py[ok2], pen=pen, connect="pairs"), 10 + (b > 0))

    def _draw_markers(self) -> None:
        sel = self.ctx.selection
        spots = {"action": [], "reset": [], "warn": []}
        for r in self.runs:
            color = sel.color(r.key)
            name = r.short_name()
            for t in r.actions:
                i = r.index_at(t)
                spots["action"].append(dict(pos=(r["x"][i], r["y"][i]), brush=QBrush(color),
                                            data=(t, f"{name}\naction at {t:.2f} s")))
            for rs in r.resets:
                i = min(max(int(rs["tick"]), 0), len(r.t) - 1)
                verdict = "applied" if rs.get("applied") else "rejected"
                corr = rs.get("correction_in")
                text = f"{name}\ndistance reset ({rs.get('axis') or '?'}, {verdict})"
                if corr is not None and corr == corr:
                    text += f"\ncorrection {corr:+.2f} in"
                pen = pg.mkPen(color if rs.get("applied") else QColor(theme.MUTED), width=2.5)
                spots["reset"].append(dict(pos=(r["x"][i], r["y"][i]), pen=pen,
                                           data=(rs["t"], f"{text}\nat {rs['t']:.2f} s")))
            for kind, items, c in (("warning", r.warnings, palette.WARNING),
                                   ("error", r.errors, palette.ERROR)):
                for t, msg in items:
                    i = r.index_at(t)
                    spots["warn"].append(dict(pos=(r["x"][i], r["y"][i]), brush=QBrush(QColor(c)),
                                              data=(t, f"{name}\n{kind} at {t:.2f} s\n{msg[:160]}")))

        def tip(x, y, data):
            return data[1] if data else ""

        dark = pg.mkPen(QColor(theme.PANEL), width=1)
        for kind, symbol, size, z in (("action", "d", 9, 20), ("reset", "x", 13, 21),
                                      ("warn", "t", 10, 22)):
            if not spots[kind]:
                continue
            item = pg.ScatterPlotItem(symbol=symbol, size=size, pen=dark, hoverable=True, tip=tip,
                                      hoverSize=size + 4)
            item.addPoints(spots[kind])
            item.sigClicked.connect(self._guard(self._on_marker_clicked))
            self._add(item, z)

    def _on_marker_clicked(self, _item, points, _ev=None) -> None:
        if len(points):
            data = points[0].data()
            if data:
                self.ctx.set_cursor(float(data[0]))

    # ---- cursor
    def on_cursor(self, t: float) -> None:
        gx, gy, lines_x, lines_y = [], [], [], []
        pens = []
        show = self.robot_visible()
        for body, nose in self._robots.values():
            if body.isVisible() != show:
                body.setVisible(show)
                nose.setVisible(show)
        for r in self.runs:
            items = self._robots.get(r.key)
            if items is None or not len(r.t):
                continue
            body, nose = items
            i = r.index_at(t)
            x, y, th = float(r["x"][i]), float(r["y"][i]), float(r["theta"][i])
            if not all(map(math.isfinite, (x, y, th))):
                body.setPolygon(QPolygonF())
                nose.setPolygon(QPolygonF())
                continue
            along, across = self.robot_along, self.robot_across
            body.setPolygon(QPolygonF([QPointF(*c) for c in footprint(x, y, th, along, across)]))
            nose.setPolygon(QPolygonF([QPointF(*c) for c in nose_points(x, y, th, along, across)]))
            past_end = t > r.duration + 1e-6
            body.setOpacity(0.45 if past_end else 1.0)
            nose.setOpacity(0.45 if past_end else 1.0)
            g = (float(r["gx"][i]), float(r["gy"][i]))
            if all(map(math.isfinite, g)):
                gx.append(g[0])
                gy.append(g[1])
                pens.append(pg.mkPen(self.ctx.selection.color(r.key), width=2))
                lines_x += [x, g[0]]
                lines_y += [y, g[1]]
        self.goal_dots.setData(gx, gy, pen=pens, brush=None, symbol="o")
        pen = pg.mkPen(QColor(255, 255, 255, 140), width=1)
        pen.setCosmetic(True)
        self.error_lines.setData(np.array(lines_x, float), np.array(lines_y, float), pen=pen)

    # ---- hover
    def _on_mouse_moved(self, scene_pos) -> None:
        if not self.vb.sceneBoundingRect().contains(scene_pos):
            self.coords_changed.emit("")
            return
        p = self.vb.mapSceneToView(scene_pos)
        self.coords_changed.emit(coords_text(p.x(), p.y()))
        self.hover_point.emit(p.x(), p.y())
        if self.ctx.timeline.playing or QApplication.mouseButtons() != Qt.MouseButton.NoButton:
            return
        t = self.time_near(p.x(), p.y())
        if t is not None:
            self.ctx.set_cursor(t)

    def time_near(self, x: float, y: float, tol_in: float | None = None) -> float | None:
        """The run time of the trace point nearest (x, y) within tolerance (HOVER_PX on
        screen by default). Where a trace passes a spot more than once, the pass
        closest in time to the current cursor wins, so sweeping along a trace does not
        jump to another pass where it crosses itself."""
        if tol_in is None:
            px = self.vb.viewPixelSize()
            tol_in = HOVER_PX * max(px[0], px[1])
        now = self.ctx.timeline.time
        best = None  # (distance, |dt|, t)
        for r in self.runs:
            if not len(r.t):
                continue
            d2 = (r["x"] - x) ** 2 + (r["y"] - y) ** 2
            d2 = np.where(np.isfinite(d2), d2, np.inf)
            i = int(np.argmin(d2))
            if d2[i] > tol_in ** 2:
                continue
            reach = (math.sqrt(d2[i]) + 1.0) ** 2
            near = np.flatnonzero(d2 <= reach)
            passes = np.split(near, np.flatnonzero(np.diff(near) > 1) + 1)
            picks = [int(p[np.argmin(d2[p])]) for p in passes if len(p)]
            pick = min(picks, key=lambda j: abs(r.t[j] - now))
            cand = (math.sqrt(d2[i]), abs(r.t[pick] - now), float(r.t[pick]))
            if best is None or cand[:2] < best[:2]:
                best = cand
        return best[2] if best else None

    # ---- options
    def _on_color_mode(self, _i) -> None:
        self.color_mode = self.color_combo.currentData()
        self._update_scale_labels()
        self._redraw()
        self.on_cursor(self.ctx.timeline.time)

    def set_color_mode(self, mode: str) -> None:
        i = self.color_combo.findData(mode)
        if i >= 0:
            self.color_combo.setCurrentIndex(i)

    def _update_scale_labels(self) -> None:
        label, key, lo, hi, unit = COLOR_MODES[self.color_mode]
        show = self.color_mode not in ("run",)
        for w in (self.scale_low, self.scale_bar, self.scale_high):
            self.toolbar.set_wanted(w, show)
        if self.color_mode == "saturation":
            self.scale_bar.setStyleSheet(f"background: {theme.CRAWL}; border-radius: 3px;")
            self.scale_low.setText("")
            self.scale_high.setText("at ±127")
        else:
            self.scale_bar.setStyleSheet(f"background: {gradient_css()}; border-radius: 3px;")
            self.scale_low.setText(f"{lo:g}")
            self.scale_high.setText(f"{hi:g} {unit}")

    def _on_markers(self, on: bool) -> None:
        self.show_markers = on
        self._redraw()
        self.on_cursor(self.ctx.timeline.time)

    def state(self) -> dict:
        return {"color": self.color_mode, "field": self.field_choice,
                "markers": self.show_markers}

    def set_state(self, state: dict) -> None:
        if state.get("color") in COLOR_MODES:
            self.set_color_mode(state["color"])
        i = self.field_combo.findText(str(state.get("field", "Auto")))
        if i >= 0:
            self.field_combo.setCurrentIndex(i)
        self.markers_box.setChecked(state.get("markers", True) not in (False, "false"))

