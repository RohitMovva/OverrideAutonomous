"""Run panel: the selected runs' metrics side by side, grouped in collapsible sections,
and a compact strip of their values at the cursor.

Rows are ``run_data.METRIC_FIELDS`` (computed with ``log_analysis.metrics``, so they
match ``run_analysis.py``), grouped into ``SECTIONS`` (the planner's ``Section``).
Each run is a right-aligned column of tabular numbers under its colour; in each row
the run that did worst is marked (``WORSE``: which direction is worse per metric).
When every run is the same route, a muted σ and range column follow, for numeric
rows only; with mixed routes a quiet line says why they are not shown.

The layout fits the panel's width: up to three runs show without a horizontal
scrollbar at the default width; beyond that the spread columns go first, then the
labels shorten (full text in the tooltip), then the rows scroll sideways.
"""

from __future__ import annotations

import logging
import math
import statistics
from dataclasses import dataclass

from PyQt6.QtCore import QEvent, QPointF, QRectF, QSize, Qt
from PyQt6.QtGui import QColor, QFontMetricsF, QPainter, QPen
from PyQt6.QtWidgets import (
    QFrame,
    QLabel,
    QScrollArea,
    QSizePolicy,
    QToolTip,
    QVBoxLayout,
    QWidget,
)

from .. import index_scan, palette, planner_bridge, view_state
from ..planner_bridge import theme
from ..run_data import METRIC_FIELDS, RunData
from .style import elide, hover_color, paint_dot, row_height, tabular_font

logger = logging.getLogger(__name__)

#: (title, metric keys, expanded by default)
SECTIONS = (
    ("Tracking", ("cross_mean", "cross_rms", "cross_p95", "cross_max", "cross_bias",
                  "along_rms", "along_max", "along_bias", "final_pos_err"), True),
    ("Heading", ("heading_mean_deg", "heading_max_deg", "final_heading_deg"), True),
    ("Wheels and saturation", ("sat_left_pct", "sat_right_pct", "vel_err_left",
                               "vel_err_right"), True),
    ("Timing", ("duration_s", "ticks", "loop_mean_ms", "loop_overruns", "loop_worst_ms",
                "loop_slip_ms"), True),
    ("Events and resets", ("completed", "build", "resets_applied", "resets_total",
                           "actions", "warnings", "errors", "pose_jumps"), True),
)

#: which way is worse per metric: "high" (bigger is worse), "abs" (further from 0),
#: ("target", x) (further from x); missing = no worst marker (neutral)
WORSE: dict = {
    "cross_mean": "high", "cross_rms": "high", "cross_p95": "high", "cross_max": "high",
    "cross_bias": "abs", "along_rms": "high", "along_max": "high", "along_bias": "abs",
    "final_pos_err": "high", "heading_mean_deg": "high", "heading_max_deg": "high",
    "final_heading_deg": "high", "sat_left_pct": "high", "sat_right_pct": "high",
    "vel_err_left": "high", "vel_err_right": "high", "loop_mean_ms": ("target", 10.0),
    "loop_overruns": "high", "loop_worst_ms": "high", "loop_slip_ms": "high",
    "pose_jumps": "high", "warnings": "high", "errors": "high",
}
#: rows that are not numbers (no spread, no worst marker)
NON_NUMERIC = {"completed", "build"}
END_COLORS = {index_scan.END_COMPLETED: "#5cf0a0", index_scan.END_TIMEOUT: theme.MUTED,
              index_scan.END_CUT: palette.WARNING, index_scan.END_STOPPED: theme.MUTED,
              index_scan.END_FIELD: "#7fc8ff", index_scan.END_LOST: palette.ERROR}
WORST_COLOR = "#ffb84f"
#: the Library's badge words, so the two read the same
END_SHORT = {index_scan.END_COMPLETED: "done", index_scan.END_TIMEOUT: "timeout",
             index_scan.END_CUT: "cut", index_scan.END_STOPPED: "stop",
             index_scan.END_FIELD: "field", index_scan.END_LOST: "lost"}

#: the at-cursor strip: (header, array or arrays, format, scale, priority to keep)
CURSOR_FIELDS = (
    ("x", "x", "{:.1f}", 1.0, 9),
    ("y", "y", "{:.1f}", 1.0, 9),
    ("θ°", "theta", "{:.0f}", 180 / math.pi, 7),
    ("xt", "cross", "{:+.2f}", 1.0, 8),
    ("at", "along", "{:+.2f}", 1.0, 5),
    ("θe°", "heading_err", "{:+.1f}", 180 / math.pi, 6),
    ("V L/R", ("vl", "vr"), "{:.0f}", 1.0, 3),
)
#: shown in a strip row's tooltip besides the columns
CURSOR_TIP = (
    ("left v sp/act (in/s)", ("lsp", "lact"), "{:.1f}"),
    ("right v sp/act (in/s)", ("rsp", "ract"), "{:.1f}"),
)

TAG_MAX_W = 64  # px: widest a run's column title makes its column
LABEL_MIN = 84  # px: shortest a row label gets (full text in its tooltip)
LABEL_SPREAD_MIN = 140  # px: labels keep this much before σ and range are dropped
COL_PAD = 12
SECTION_INDENT = 14  # the planner Section's body indent
DOT_W = 12  # px: a run's painted colour dot and its gap before the tag


def _fmt(fmt: str, v) -> str:
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "–"
    return fmt.format(v)


def worst_index(key: str, values: list) -> int | None:
    """The index of the run that did worst on a metric, or None (neutral metric,
    fewer than two finite values, or all equal)."""
    rule = WORSE.get(key)
    if rule is None:
        return None
    vals = [(i, float(v)) for i, v in enumerate(values)
            if isinstance(v, (int, float)) and math.isfinite(v)]
    if len(vals) < 2:
        return None
    if rule == "high":
        score = [(v, i) for i, v in vals]
    elif rule == "abs":
        score = [(abs(v), i) for i, v in vals]
    else:
        score = [(abs(v - rule[1]), i) for i, v in vals]
    best = max(score)
    if best[0] - min(score)[0] <= 1e-9:
        return None
    return best[1]


@dataclass
class Row:
    key: str
    label: str  # with unit
    texts: list  # per run
    colors: list  # per run: QColor or None
    worst: int | None
    spread: tuple | None  # (sd text, range text) or None
    tip: str


class _Columns:
    """Where the value columns go, shared by the header, every section and the
    title: computed by the panel from the widest values and the width it has."""

    def __init__(self):
        self.n = 0
        self.col_w = 48
        self.spread_w = 44
        self.show_spread = False
        self.label_w = 120
        self.content_w = 0  # minimum width of the rows (sideways scroll below it)

    def value_x(self, right: float, i: int) -> tuple[float, float]:
        """(left, right) of value column i (runs, then sd, range) given the rows' right
        edge."""
        n_spread = 2 if self.show_spread else 0
        cols = [self.col_w] * self.n + [self.spread_w] * n_spread
        x = right - sum(cols[i:])
        return x, x + cols[i]


class MetricRows(QWidget):
    """One section's rows, painted: label, a value per run, then σ and range."""

    def __init__(self, panel: "RunPanel", keys: tuple):
        super().__init__()
        self.panel = panel
        self.keys = keys
        self.rows: list[Row] = []
        self._hover = -1
        self.setMouseTracking(True)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def set_rows(self, rows: list[Row]) -> None:
        self.rows = rows
        self.setFixedHeight(max(len(rows), 1) * self.panel.row_h)
        self.update()

    def sizeHint(self) -> QSize:
        return QSize(self.panel.cols.content_w, max(len(self.rows), 1) * self.panel.row_h)

    def minimumSizeHint(self) -> QSize:
        return QSize(max(self.panel.cols.content_w - SECTION_INDENT, 0),
                     max(len(self.rows), 1) * self.panel.row_h)

    def paintEvent(self, event):
        p = QPainter(self)
        try:
            self.panel.paint_rows(p, self, self.rows, self._hover)
        except Exception:
            logger.exception("Run panel paint failed")
        finally:
            p.end()

    def mouseMoveEvent(self, event):
        row = int(event.position().y() // self.panel.row_h)
        row = row if 0 <= row < len(self.rows) else -1
        if row != self._hover:
            self._hover = row
            self.update()

    def leaveEvent(self, event):
        if self._hover != -1:
            self._hover = -1
            self.update()
        super().leaveEvent(event)

    def event(self, ev):
        if ev.type() == QEvent.Type.ToolTip:
            row = int(ev.pos().y() // self.panel.row_h)
            if 0 <= row < len(self.rows):
                QToolTip.showText(ev.globalPos(), self.rows[row].tip, self)
            else:
                QToolTip.hideText()
            return True
        return super().event(ev)


class ColumnHeader(QWidget):
    """Run tags in their colours over the value columns (and σ / range)."""

    def __init__(self, panel: "RunPanel"):
        super().__init__()
        self.panel = panel
        self.setFixedHeight(panel.row_h)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def paintEvent(self, event):
        p = QPainter(self)
        try:
            self.panel.paint_header(p, self)
        finally:
            p.end()

    def event(self, ev):
        if ev.type() == QEvent.Type.ToolTip:
            tip = self.panel.header_tip(ev.pos().x(), self)
            if tip:
                QToolTip.showText(ev.globalPos(), tip, self)
            else:
                QToolTip.hideText()
            return True
        return super().event(ev)


class CursorStrip(QWidget):
    """The values at the cursor: one compact row per run, no scroll area. Columns
    drop from the least useful when the panel is narrow (all of them in the row's
    tooltip)."""

    def __init__(self, panel: "RunPanel"):
        super().__init__()
        self.panel = panel
        self.t = 0.0
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def refresh(self) -> None:
        n = len(self.panel.runs)
        self.setFixedHeight(self.panel.row_h * (n + 1) + 4 if n else 0)
        self.setVisible(bool(n))
        self.update()

    def _layout(self, fm: QFontMetricsF):
        tag_w = max((fm.horizontalAdvance(t) for t in self.panel.tags), default=0) + DOT_W + 10
        tag_w = max(tag_w, fm.horizontalAdvance("t 00.00 s") + 8)
        widths = []
        for head, keys, fmt, scale, prio in CURSOR_FIELDS:
            sample = "-000.0" if "{:.1f}" in fmt else "+00.00" if "2f" in fmt else "-000"
            if isinstance(keys, tuple):
                sample = "-127/-127"
            widths.append(max(fm.horizontalAdvance(sample), fm.horizontalAdvance(head)) + 16)
        avail = self.width() - 8 - tag_w
        shown = list(range(len(CURSOR_FIELDS)))
        for i in sorted(shown, key=lambda i: CURSOR_FIELDS[i][4]):
            if sum(widths[j] for j in shown) <= avail:
                break
            shown.remove(i)
        return tag_w, widths, shown

    def paintEvent(self, event):
        p = QPainter(self)
        try:
            panel = self.panel
            p.setRenderHint(QPainter.RenderHint.Antialiasing)
            p.setFont(panel.num_font)
            fm = QFontMetricsF(panel.num_font)
            h = panel.row_h
            tag_w, widths, shown = self._layout(fm)
            muted = QColor(theme.MUTED)
            right = self.width() - 4
            xs = []
            x = right
            for i in reversed(shown):
                xs.insert(0, (i, x - widths[i], x))
                x -= widths[i]
            # header
            p.setPen(muted)
            p.drawText(QRectF(4, 0, tag_w, h), Qt.AlignmentFlag.AlignVCenter,
                       f"t {self.t:.2f} s")
            for i, x0, x1 in xs:
                p.drawText(QRectF(x0, 0, x1 - x0 - 4, h),
                           Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight,
                           CURSOR_FIELDS[i][0])
            p.setPen(QPen(QColor(theme.BORDER), 1))
            p.drawLine(QPointF(4, h - 0.5), QPointF(right, h - 0.5))
            for r_i, run in enumerate(panel.runs):
                y = h * (r_i + 1) + 2
                color = QColor(panel.ctx.selection.hex(run.key))
                paint_dot(p, QPointF(4 + DOT_W / 2 - 1, y + h / 2), 3.5, color)
                p.setPen(color)
                p.drawText(QRectF(4 + DOT_W, y, tag_w - DOT_W, h), Qt.AlignmentFlag.AlignVCenter,
                           panel.tags[r_i])
                p.setPen(QColor(theme.FOREGROUND))
                for i, x0, x1 in xs:
                    p.drawText(QRectF(x0, y, x1 - x0 - 4, h),
                               Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight,
                               self.value_text(run, i))
        except Exception:
            logger.exception("Cursor strip paint failed")
        finally:
            p.end()

    def value_text(self, run: RunData, i: int) -> str:
        _head, keys, fmt, scale, _prio = CURSOR_FIELDS[i]
        keys = keys if isinstance(keys, tuple) else (keys,)
        return "/".join(_fmt(fmt, run.value_at(k, self.t) * scale) for k in keys)

    def event(self, ev):
        if ev.type() == QEvent.Type.ToolTip:
            r_i = int(ev.pos().y() // self.panel.row_h) - 1
            runs = self.panel.runs
            if 0 <= r_i < len(runs):
                run = runs[r_i]
                lines = [f"{run.short_name()} at t = {self.t:.2f} s"]
                for i, (head, *_rest) in enumerate(CURSOR_FIELDS):
                    lines.append(f"{head}: {self.value_text(run, i)}")
                for label, keys, fmt in CURSOR_TIP:
                    lines.append(f"{label}: " + " / ".join(
                        _fmt(fmt, run.value_at(k, self.t)) for k in keys))
                QToolTip.showText(ev.globalPos(), "\n".join(lines), self)
            else:
                QToolTip.showText(ev.globalPos(),
                                  "x, y (in), heading θ, cross-track xt and along-track at "
                                  "(in), heading error θe, voltages L/R (±127)", self)
            return True
        return super().event(ev)


class RunPanel(QWidget):
    def __init__(self, ctx, parent=None):
        super().__init__(parent)
        self.ctx = ctx
        self.runs: list[RunData] = []
        self.tags: list[str] = []
        self.cols = _Columns()
        self.num_font = tabular_font(self.font())
        self.row_h = row_height(self.fontMetrics())
        self.same_route = True
        self.timings: dict[str, float] = {}

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(0)
        self.title = QLabel("Select runs in the Library")
        self.title.setStyleSheet(f"color: {theme.MUTED}; padding: 0 8px;")
        self.title.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        layout.addWidget(self.title)
        self.note = QLabel()
        self.note.setStyleSheet(f"color: {theme.MUTED}; font-size: 8pt; padding: 0 8px;")
        self.note.setWordWrap(True)
        self.note.hide()
        layout.addWidget(self.note)
        self.header = ColumnHeader(self)
        layout.addWidget(self.header)

        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        body = QWidget()
        bl = QVBoxLayout(body)
        bl.setContentsMargins(2, 0, 0, 4)
        bl.setSpacing(0)
        self.sections = []
        self.section_rows: list[MetricRows] = []
        collapsed = self._saved_collapsed()
        Section = planner_bridge.Section
        for title, keys, expanded in SECTIONS:
            rows = MetricRows(self, keys)
            sec = Section(title, rows, expanded=expanded and title not in collapsed)
            sec.header.setToolTip("Show or hide this group")
            sec.header.clicked.connect(self._guard(lambda *_: self._save_collapsed()))
            bl.addWidget(sec)
            self.sections.append(sec)
            self.section_rows.append(rows)
        bl.addStretch(1)
        self.scroll.setWidget(body)
        self.body = body
        layout.addWidget(self.scroll, 1)
        self.scroll.verticalScrollBar().rangeChanged.connect(
            self._guard(lambda *_: self.header.update()))
        # the columns follow the rows' real width (it changes with the scrollbar too)
        self.scroll.viewport().installEventFilter(self)

        line = QFrame()
        line.setFrameShape(QFrame.Shape.HLine)
        line.setStyleSheet(f"color: {theme.BORDER};")
        layout.addWidget(line)
        self.strip = CursorStrip(self)
        layout.addWidget(self.strip)
        self.strip.refresh()
        self._relayout()

    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                return fn(*args)
            except Exception:
                logger.exception("Run panel handler failed")
        return call

    def minimumSizeHint(self) -> QSize:
        """Narrow enough to share a small screen, wide enough that up to three runs'
        values are never cut off (more runs scroll sideways)."""
        n = min(max(self.cols.n, 2), 3)
        bar = self.scroll.verticalScrollBar().sizeHint().width()
        return QSize(SECTION_INDENT + 6 + LABEL_MIN + n * self.cols.col_w + bar + 4, 160)

    def sizeHint(self) -> QSize:
        return QSize(420, 600)

    # ---- collapsed sections (remembered)
    @staticmethod
    def _saved_collapsed() -> set:
        try:
            return set(view_state.as_list(view_state.store().value("run/collapsed")))
        except Exception:
            return set()

    def _save_collapsed(self) -> None:
        try:
            s = view_state.store()
            s.setValue("run/collapsed", ",".join(
                sec.header.text() for sec in self.sections if not sec.is_expanded()))
        except Exception:
            logger.exception("Could not save the Run panel sections")

    # ---- data
    def set_runs(self, runs: list[RunData]) -> None:
        self.runs = list(runs)
        sel = self.ctx.selection
        n = len(self.runs)
        tags = [r.tag() for r in self.runs]
        if len(set(tags)) < len(tags):  # same boot number on different days
            tags = [r.tag(with_day=True) for r in self.runs]
        self.tags = tags
        routes = sorted({r.route or "(no route)" for r in self.runs})
        self.same_route = len(routes) <= 1
        if n == 0:
            self.title.setText("Select runs in the Library")
        else:
            self.title.setText(f"{n} run{'s' if n > 1 else ''} · " + ", ".join(routes))
        self.title.setToolTip("\n".join(f"{t}: {r.short_name()} · {r.route or '?'}"
                                        for t, r in zip(tags, self.runs)))
        self._mixed_note = (n >= 2 and not self.same_route)
        spread = n >= 2 and self.same_route
        ends = [self._end_state(r) for r in self.runs]
        for rows_widget in self.section_rows:
            rows = []
            for key in rows_widget.keys:
                if key == "build":
                    # the BUILD line (firmware from 2026-11-11): which binary drove the run
                    texts = [self._build_short(r) for r in self.runs]
                    tip = "Firmware build (BUILD line, link time)\n" + "\n".join(
                        f"{t}: {index_scan.build_label(r.build_stamp, r.build_epoch) or 'not logged (firmware before 2026-11-11)'}"
                        for t, r in zip(tags, self.runs))
                    rows.append(Row(key, "Build", texts, [None] * n, None, None, tip))
                    continue
                label, unit, fmt = METRIC_FIELDS[key]
                text_label = f"{label} ({unit})" if unit else label
                if key == "completed":
                    texts = [END_SHORT.get(e, e) for e in ends]
                    colors = [QColor(END_COLORS.get(e, theme.MUTED)) for e in ends]
                    tip = "Run end\n" + "\n".join(
                        f"{t}: {self._end_detail(r, e)}"
                        for t, r, e in zip(tags, self.runs, ends))
                    rows.append(Row(key, "Run end", texts, colors, None, None, tip))
                    continue
                values = [r.metrics.get(key, math.nan) for r in self.runs]
                texts = [_fmt(fmt, v) for v in values]
                worst = worst_index(key, values) if n >= 2 else None
                sp = None
                if spread and key not in NON_NUMERIC:
                    finite = [float(v) for v in values
                              if isinstance(v, (int, float)) and math.isfinite(v)]
                    if len(finite) >= 2:
                        f = fmt.replace("+", "")
                        sp = (_fmt(f, statistics.pstdev(finite)), _fmt(f, max(finite) - min(finite)))
                    else:
                        sp = ("–", "–")
                tip = [text_label]
                tip += [f"{t}: {x}" + ("   (worst)" if i == worst else "")
                        for i, (t, x) in enumerate(zip(tags, texts))]
                if sp:
                    tip.append(f"σ {sp[0]}, range {sp[1]}")
                if WORSE.get(key) == "abs":
                    tip.append("Worst = furthest from 0")
                elif isinstance(WORSE.get(key), tuple):
                    tip.append(f"Worst = furthest from {WORSE[key][1]:g}")
                rows.append(Row(key, text_label, texts, [None] * n, worst, sp, "\n".join(tip)))
            rows_widget.rows = rows
        self._relayout()
        self.on_cursor(self.ctx.timeline.time)

    def _end_state(self, run: RunData) -> str:
        exact = index_scan.exact_end(run.end_reason)
        if exact is not None:
            return exact
        info = self.ctx.index.run(run.key)
        if info is not None:
            return info.end
        return index_scan.end_state(bool(run.completed), run.t_end_abs - run.t_start_abs)

    @staticmethod
    def _end_detail(run: RunData, end: str) -> str:
        """The badge's meaning, plus the exact end and time when COMPSTATE gives them."""
        tip = index_scan.END_TIPS.get(end, end)
        if run.end_reason and run.end_t is not None:
            after = run.end_t + run.t0 - run.t_start_abs
            tip += f" ({index_scan.end_text(end, run.end_reason, after)})"
        return tip

    @staticmethod
    def _build_short(run: RunData) -> str:
        """"11/11 14:03" from the build stamp ("Nov 11 2026 14:03:22"), "–" if absent."""
        stamp = run.build_stamp
        if not stamp:
            return "–"
        parts = stamp.split()
        months = ("Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct",
                  "Nov", "Dec")
        if len(parts) == 4 and parts[0] in months:
            return f"{months.index(parts[0]) + 1}/{parts[1]} {parts[3][:5]}"
        return stamp

    # ---- layout
    def eventFilter(self, obj, event):
        if event.type() == QEvent.Type.Resize and obj is self.scroll.viewport():
            if event.size().width() != event.oldSize().width():
                self._guard(self._relayout)()
        return False

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._relayout()

    def _relayout(self) -> None:
        fm = QFontMetricsF(self.num_font)
        c = self.cols
        c.n = len(self.runs)
        widest = fm.horizontalAdvance("0000.00")
        for rows_widget in self.section_rows:
            for row in rows_widget.rows:
                for t in row.texts:
                    widest = max(widest, fm.horizontalAdvance(t))
        for t in self.tags:  # a long legacy file name is elided, not given the room
            widest = max(widest, min(fm.horizontalAdvance(t), TAG_MAX_W))
        c.col_w = int(widest + COL_PAD)
        spread_w = fm.horizontalAdvance("range") + COL_PAD
        for rows_widget in self.section_rows:
            for row in rows_widget.rows:
                if row.spread:
                    spread_w = max(spread_w, fm.horizontalAdvance(row.spread[0]) + COL_PAD,
                                   fm.horizontalAdvance(row.spread[1]) + COL_PAD)
        c.spread_w = int(spread_w)
        avail = self.scroll.viewport().width() - SECTION_INDENT - 6
        want_spread = c.n >= 2 and self.same_route
        need = c.n * c.col_w + (2 * c.spread_w if want_spread else 0)
        # the spread columns only when the labels keep room to be read whole
        c.show_spread = want_spread and avail - need >= LABEL_SPREAD_MIN
        values_w = c.n * c.col_w + (2 * c.spread_w if c.show_spread else 0)
        c.label_w = max(avail - values_w, LABEL_MIN)
        if getattr(self, "_mixed_note", False):
            self.note.setText("Mixed routes: no σ / range (they compare runs of one route)")
        elif want_spread and not c.show_spread:
            self.note.setText("Widen the panel for σ and range (also in each row's tooltip)")
        else:
            self.note.setText("")
        self.note.setVisible(bool(self.note.text()))
        c.content_w = SECTION_INDENT + 6 + LABEL_MIN + values_w
        self.body.setMinimumWidth(c.content_w)
        self.updateGeometry()
        for rows_widget in self.section_rows:
            rows_widget.set_rows(rows_widget.rows)
            rows_widget.updateGeometry()
        self.header.update()
        self.strip.refresh()

    def _rows_right(self, widget: QWidget) -> float:
        return widget.width() - 6

    # ---- painting
    def paint_rows(self, p: QPainter, widget: MetricRows, rows: list[Row], hover: int) -> None:
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        h = self.row_h
        right = self._rows_right(widget)
        c = self.cols
        fm_label = QFontMetricsF(widget.font())
        p.setFont(self.num_font)
        label_right = c.value_x(right, 0)[0] - 6 if c.n else right
        sep = QColor(theme.BORDER)
        sep.setAlpha(110)
        hover_fill = hover_color()  # never QColor("#rrggbbaa"): Qt reads that as ARGB
        for i, row in enumerate(rows):
            y = i * h
            if i == hover:
                p.fillRect(QRectF(0, y, widget.width(), h), hover_fill)
            if i:
                p.setPen(QPen(sep, 1))
                p.drawLine(QPointF(0, y + 0.5), QPointF(right, y + 0.5))
            p.setPen(QColor(theme.FOREGROUND))
            p.setFont(widget.font())
            p.drawText(QRectF(0, y, label_right, h), Qt.AlignmentFlag.AlignVCenter,
                       elide(fm_label, row.label, label_right))
            p.setFont(self.num_font)
            for r_i, text in enumerate(row.texts):
                x0, x1 = c.value_x(right, r_i)
                color = row.colors[r_i]
                if row.worst == r_i:
                    color = QColor(WORST_COLOR)
                    p.setPen(Qt.PenStyle.NoPen)
                    p.setBrush(color)
                    fm = QFontMetricsF(self.num_font)
                    tx = x1 - fm.horizontalAdvance(text) - 7
                    p.drawEllipse(QPointF(tx, y + h / 2), 2.2, 2.2)
                    p.setBrush(Qt.BrushStyle.NoBrush)
                p.setPen(color if color is not None else QColor(theme.FOREGROUND))
                p.drawText(QRectF(x0, y, x1 - x0, h),
                           Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight, text)
            if c.show_spread and row.spread:
                p.setPen(QColor(theme.MUTED))
                for k, text in enumerate(row.spread):
                    x0, x1 = c.value_x(right, c.n + k)
                    p.drawText(QRectF(x0, y, x1 - x0, h),
                               Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight, text)

    def _header_right(self, widget: QWidget) -> float:
        # the header sits above the scroll area: line its columns up with the rows'
        rows = self.section_rows[0]
        try:
            pos = rows.mapTo(self, rows.rect().topRight())
            return float(widget.mapFrom(self, pos).x()) - 6 + 1
        except Exception:
            return widget.width() - 6

    def paint_header(self, p: QPainter, widget: QWidget) -> None:
        if not self.runs:
            return
        c = self.cols
        right = self._header_right(widget)
        h = self.row_h
        bold = tabular_font(widget.font())
        bold.setBold(True)
        p.setFont(bold)
        for r_i, tag in enumerate(self.tags):
            x0, x1 = c.value_x(right, r_i)
            p.setPen(QColor(self.ctx.selection.hex(self.runs[r_i].key)))
            tag = QFontMetricsF(bold).elidedText(tag, Qt.TextElideMode.ElideLeft, x1 - x0 - 4)
            p.drawText(QRectF(x0, 0, x1 - x0, h),
                       Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight, tag)
        p.setFont(widget.font())
        if c.show_spread:
            p.setPen(QColor(theme.MUTED))
            for k, text in enumerate(("σ", "range")):
                x0, x1 = c.value_x(right, c.n + k)
                p.drawText(QRectF(x0, 0, x1 - x0, h),
                           Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight, text)
        p.setPen(QPen(QColor(theme.BORDER), 1))
        p.drawLine(QPointF(8, h - 0.5), QPointF(widget.width() - 4, h - 0.5))

    def header_tip(self, x: float, widget: QWidget) -> str:
        c = self.cols
        right = self._header_right(widget)
        for r_i, run in enumerate(self.runs):
            x0, x1 = c.value_x(right, r_i)
            if x0 <= x <= x1:
                return f"{run.short_name()}\nroute {run.route or '?'}"
        if c.show_spread:
            for k, text in enumerate(("Standard deviation across the runs",
                                      "Range across the runs (max − min)")):
                x0, x1 = c.value_x(right, c.n + k)
                if x0 <= x <= x1:
                    return text
        return ""

    # ---- cursor
    def on_cursor(self, t: float) -> None:
        self.strip.t = t
        if self.runs:
            self.strip.update()

    # ---- tests and scripts
    def header_texts(self) -> list[str]:
        """The column titles shown: run tags, then σ and range when shown."""
        return list(self.tags) + (["σ", "range"] if self.cols.show_spread else [])

    def row(self, key: str) -> Row | None:
        for rows_widget in self.section_rows:
            for row in rows_widget.rows:
                if row.key == key:
                    return row
        return None
