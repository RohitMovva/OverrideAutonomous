"""Findings dock: the pytest invariants (``tests/log_analysis/checks.py``) as pass / fail
rows per selected run, each failure linked to the times it happened.

Rows are checks, columns the selected runs in their colours. A cell shows the check's
headline number with the verdict carried by colour and weight, never a glyph: a
failure in bold error red, a pass in plain text, ``–`` (muted) not applicable, ``…``
(muted) still checking, "error" (italic, amber) could not evaluate. A verdict with no
number reads "fail" / "pass". With two or more runs an "in" column counts how many runs
fail the check, and the default grouping splits the rows into failures common to
every run (systematic), failures in only some runs (run-to-run), passes and
not-applicable. "Group by subsystem" groups them as the test files do instead.

Selecting a cell shows the check's own message, the measured value against its
threshold, the firmware location it names, the pytest test that asserts it and the
failing spans; double-click, Jump or a span link moves the cursor to the failure,
Previous / Next step through the spans.

Drive checks are judged per run; health, lift, roller and chainbar checks over the
whole log (as pytest does), so their spans may fall outside the selected run.

Evaluation runs in a spawn process pool (``findings_runner``), cached per log on disk
(``findings_engine``); ``on_cursor_changed`` does nothing.
"""

from __future__ import annotations

import html
import logging
import math

from PyQt6.QtCore import Qt
from PyQt6.QtGui import QBrush, QColor, QFont
from PyQt6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QCheckBox,
    QComboBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSplitter,
    QTextBrowser,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from .. import palette, planner_bridge
from ..paths import ensure_log_analysis
from ..widgets.style import apply_table_style
from .base import ViewerPanel
from .findings_engine import FindingsCache
from .findings_runner import FindingsRunner

ensure_log_analysis()
from log_analysis import checks as C  # noqa: E402

logger = logging.getLogger(__name__)


def muted_colour() -> str:
    return planner_bridge.theme.MUTED if planner_bridge.theme else "#9a96b8"

ROLE_CHECK = Qt.ItemDataRole.UserRole + 1
#: Spans a log-wide check reports this close to a run (s) count as in it.
RUN_MARGIN_S = 0.5

FAIL = palette.ERROR
WARN = palette.WARNING
PASS = "#7fcfa5"


def _theme(name: str, default: str) -> str:
    return getattr(planner_bridge.theme, name, default) if planner_bridge.theme else default


def _fmt_value(v) -> str:
    if v is None or not isinstance(v, (int, float)) or not math.isfinite(v):
        return ""
    a = abs(v)
    if a >= 100 or (a == int(a) and a < 1e6):
        return f"{v:.0f}"
    if a >= 10:
        return f"{v:.1f}"
    return f"{v:.2f}"


def _in_run(span: C.Span, run) -> bool:
    return span.t1 >= run.t_start_abs - RUN_MARGIN_S and span.t0 <= run.t_end_abs + RUN_MARGIN_S


class FindingsPanel(ViewerPanel):
    TITLE = "Findings"
    DOCK_ID = "findings"
    AREA = "right"

    def __init__(self, ctx, parent=None):
        super().__init__(ctx, parent)
        self._runs: list = []
        self._results: dict[str, dict] = {}          # log name -> evaluate_log dict
        self._errors: dict[str, str] = {}            # log name -> message
        self._parsed: dict[tuple[str, str], dict[str, C.CheckResult]] = {}
        self._detail: tuple | None = None            # (check id, run, [spans in run], index)
        self.runner = FindingsRunner(FindingsCache(ctx.cache_dir / "findings"), parent=self)
        self.runner.ready.connect(self._on_ready)
        self.runner.failed.connect(self._on_failed)
        runner = self.runner
        self.destroyed.connect(lambda *_: runner.shutdown())
        app = QApplication.instance()
        if app is not None:
            app.aboutToQuit.connect(runner.shutdown)
        self._build()
        self._rebuild()

    def shutdown(self) -> None:
        """Stop the evaluation pool (the window calls this on close)."""
        self.runner.shutdown()

    # ------------------------------------------------------------ widgets
    def _build(self) -> None:
        muted = _theme("MUTED", "#9a96b8")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(4)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        self.summary.setTextFormat(Qt.TextFormat.RichText)
        layout.addWidget(self.summary)

        bar = QHBoxLayout()
        bar.setSpacing(6)
        self.failures_only = QCheckBox("Failures only")
        self.failures_only.setToolTip("Hide checks that no selected run fails")
        self.failures_only.toggled.connect(lambda _on: self._rebuild())
        self.grouping = QComboBox()
        self.grouping.addItem("Group by pattern", "pattern")
        self.grouping.addItem("Group by subsystem", "group")
        self.grouping.setToolTip("Pattern: failures common to every selected run (systematic) "
                                 "first, then those in only some runs (run-to-run)")
        self.grouping.currentIndexChanged.connect(lambda _i: self._rebuild())
        bar.addWidget(self.failures_only)
        bar.addStretch(1)
        bar.addWidget(self.grouping)
        layout.addLayout(bar)

        split = QSplitter(Qt.Orientation.Vertical)
        self.tree = QTreeWidget()
        self.tree.setRootIsDecorated(True)
        self.tree.setIndentation(12)
        self.tree.setUniformRowHeights(True)
        apply_table_style(self.tree)  # the viewer's one table look (widgets/style.py)
        self.tree.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectItems)
        self.tree.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.tree.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.tree.setTextElideMode(Qt.TextElideMode.ElideRight)
        self.tree.header().setStretchLastSection(False)
        self.tree.header().setMinimumSectionSize(28)
        self.tree.currentItemChanged.connect(lambda *_: self._show_detail())
        self.tree.itemSelectionChanged.connect(self._show_detail)
        self.tree.itemDoubleClicked.connect(self._on_double_click)
        split.addWidget(self.tree)

        box = QWidget()
        bl = QVBoxLayout(box)
        bl.setContentsMargins(0, 4, 0, 0)
        bl.setSpacing(3)
        nav = QHBoxLayout()
        nav.setSpacing(4)
        self.prev_btn = QPushButton("Previous")
        self.jump_btn = QPushButton("Jump to failure")
        self.next_btn = QPushButton("Next")
        for b, tip in ((self.prev_btn, "Previous failing span"), (self.jump_btn,
                       "Move the cursor to this failing span"), (self.next_btn, "Next failing span")):
            b.setToolTip(tip)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.prev_btn.clicked.connect(lambda: self._step(-1))
        self.next_btn.clicked.connect(lambda: self._step(+1))
        self.jump_btn.clicked.connect(lambda: self._step(0))
        self.span_label = QLabel()
        self.span_label.setStyleSheet(f"color: {muted};")
        nav.addWidget(self.prev_btn)
        nav.addWidget(self.jump_btn)
        nav.addWidget(self.next_btn)
        nav.addWidget(self.span_label, 1)
        bl.addLayout(nav)
        self.detail = QTextBrowser()
        self.detail.setOpenLinks(False)
        self.detail.anchorClicked.connect(self._on_anchor)
        bl.addWidget(self.detail, 1)
        split.addWidget(box)
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 1)
        layout.addWidget(split, 1)

    # ------------------------------------------------------------ hooks
    def on_runs_changed(self, runs) -> None:
        self._runs = list(runs)
        for run in self._runs:
            log = run.key.log
            if log in self._results or log in self._errors:
                continue
            hit = self.runner.request(log, run.log_path)
            if hit is not None:
                self._store(log, hit)
        self._rebuild()

    def on_cursor_changed(self, t) -> None:
        pass  # nothing here follows the cursor

    def on_focus_changed(self, key) -> None:
        pass

    # ------------------------------------------------------------ results
    def _store(self, log: str, result: dict) -> None:
        self._results[log] = result
        for k in [k for k in self._parsed if k[0] == log]:
            del self._parsed[k]

    def _on_ready(self, log: str, result) -> None:
        self._store(log, result)
        self._errors.pop(log, None)
        if any(r.key.log == log for r in self._runs):
            self._rebuild()

    def _on_failed(self, log: str, message: str) -> None:
        logger.warning("Findings for %s failed: %s", log, message)
        self._errors[log] = message
        if any(r.key.log == log for r in self._runs):
            self._rebuild()

    def results_for(self, run) -> dict[str, C.CheckResult] | None:
        """check id -> CheckResult for one run, or None while it is being checked."""
        log = run.key.log
        raw = self._results.get(log)
        if raw is None:
            return None
        key = (log, run.key.label)
        if key not in self._parsed:
            out = {cid: C.CheckResult.from_json(d)
                   for cid, d in raw.get("runs", {}).get(run.key.label, {}).items()}
            out.update({cid: C.CheckResult.from_json(d) for cid, d in raw.get("log_checks", {}).items()})
            self._parsed[key] = out
        return self._parsed[key]

    def checking(self) -> bool:
        return any(self._results.get(r.key.log) is None and r.key.log not in self._errors
                   for r in self._runs)

    # ------------------------------------------------------------ table
    def _rebuild(self) -> None:
        keep = self._current()
        runs = self._runs
        n = len(runs)
        per_run = [self.results_for(r) for r in runs]
        tags = [r.tag() for r in runs]
        if len(set(tags)) < len(tags):
            tags = [r.tag(with_day=True) for r in runs]
        multi = n >= 2
        cols = ["Check"] + tags + (["in"] if multi else [])
        self.tree.blockSignals(True)
        self.tree.clear()
        self.tree.setColumnCount(len(cols))
        header = QTreeWidgetItem(cols)
        for c, run in enumerate(runs, start=1):
            header.setForeground(c, QBrush(self.ctx.selection.color(run.key)))
            header.setToolTip(c, f"{run.short_name()}\nroute {run.route or '?'}")
            header.setTextAlignment(c, Qt.AlignmentFlag.AlignCenter)
        if multi:
            header.setToolTip(n + 1, "How many of the selected runs fail this check")
            header.setTextAlignment(n + 1, Qt.AlignmentFlag.AlignCenter)
        self.tree.setHeaderItem(header)
        hv = self.tree.header()
        hv.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        for c in range(1, len(cols)):
            hv.setSectionResizeMode(c, QHeaderView.ResizeMode.ResizeToContents)

        rows = []
        for order, chk in enumerate(C.REGISTRY.values()):
            res = [p.get(chk.id) if p is not None else None for p in per_run]
            statuses = [r.status if r is not None else None for r in res]
            fails = statuses.count("fail")
            judged = sum(1 for s in statuses if s in ("pass", "fail"))
            if fails:
                # one judged run cannot show a pattern either way: its own quiet group
                cat = ("systematic" if multi and fails == judged and judged >= 2 else
                       "single" if multi and judged == 1 else
                       "some" if multi else "fail")
            elif "error" in statuses:
                cat = "error"
            elif "pass" in statuses:
                cat = "pass"
            elif any(s is None for s in statuses) and n:
                cat = "pending"
            else:
                cat = "na"
            rows.append((chk, res, fails, judged, cat, order))
        self._fill_summary(runs, per_run, rows)
        if self.failures_only.isChecked():
            rows = [r for r in rows if r[4] in ("systematic", "some", "single", "fail", "error")]

        mode = self.grouping.currentData()
        groups: list[tuple[str, str, list]] = []
        if mode == "group":
            for g in C.GROUPS:
                members = [r for r in rows if r[0].group == g]
                if members:
                    members.sort(key=lambda r: (-r[2], r[4] in ("na", "pending"), r[5]))
                    k = sum(1 for r in members if r[2])
                    groups.append((f"{g}" + (f"  ·  {k} failing" if k else ""),
                                   FAIL if k else "", members))
        else:
            spec = (("systematic", "Systematic · fail in every run", FAIL),
                    ("some", "Run-to-run · fail in some runs", WARN),
                    ("single", "Judged in one run · fails there", muted_colour()),
                    ("fail", "Fail", FAIL),
                    ("error", "Could not evaluate", WARN),
                    ("pass", "Pass", ""),
                    ("pending", "Checking…", ""),
                    ("na", "Not applicable", ""))
            for cat, title, colour in spec:
                members = [r for r in rows if r[4] == cat]
                if members:
                    members.sort(key=lambda r: (-r[2], C.GROUPS.index(r[0].group)
                                                if r[0].group in C.GROUPS else 99, r[5]))
                    groups.append((f"{title}  ({len(members)})", colour, members))

        bold = QFont()
        bold.setBold(True)
        select = None
        for title, colour, members in groups:
            g_item = QTreeWidgetItem([title])
            g_item.setFont(0, bold)
            g_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
            if colour:
                g_item.setForeground(0, QBrush(QColor(colour)))
            self.tree.addTopLevelItem(g_item)
            g_item.setFirstColumnSpanned(True)
            failing_group = any(r[2] or r[4] == "error" for r in members)
            for chk, res, fails, judged, cat, _order in members:
                item = QTreeWidgetItem([chk.title])
                item.setData(0, ROLE_CHECK, chk.id)
                item.setToolTip(0, f"{chk.title}\nThreshold: {chk.threshold}"
                                   + (f"\nSource: {chk.source}" if chk.source else "")
                                   + f"\n{chk.test}")
                if cat in ("pending", "na"):
                    item.setForeground(0, QBrush(QColor(_theme("MUTED", "#9a96b8"))))
                for c, (run, r) in enumerate(zip(runs, res), start=1):
                    self._fill_cell(item, c, run, chk, r)
                if multi:
                    item.setText(n + 1, f"{fails}/{judged}" if judged else "")
                    item.setTextAlignment(n + 1, Qt.AlignmentFlag.AlignCenter)
                    if fails:
                        item.setForeground(n + 1, QBrush(QColor(FAIL if fails == judged else WARN)))
                g_item.addChild(item)
                if keep and keep[0] == chk.id:
                    select = (item, keep[1])
            g_item.setExpanded(failing_group or mode == "group" and len(groups) == 1)
        self.tree.blockSignals(False)
        if select is not None:
            item, col = select
            item.parent().setExpanded(True)
            self.tree.setCurrentItem(item, min(col, self.tree.columnCount() - 1))
        self._show_detail()

    def _fill_cell(self, item, c, run, chk, r) -> None:
        item.setTextAlignment(c, Qt.AlignmentFlag.AlignCenter)
        muted = QColor(_theme("MUTED", "#9a96b8"))
        # The verdict is colour plus weight (bold = fail, italic = error), never a glyph
        font = QFont(self.tree.font())
        if r is None:
            err = self._errors.get(run.key.log)
            font.setItalic(bool(err))
            item.setFont(c, font)
            item.setText(c, "error" if err else "…")
            item.setForeground(c, QBrush(QColor(WARN) if err else muted))
            item.setToolTip(c, err or "checking…")
            return
        v = _fmt_value(r.value)
        if r.status == "fail":
            font.setBold(True)
            item.setText(c, v or "fail")
            item.setForeground(c, QBrush(QColor(FAIL)))
        elif r.status == "pass":
            item.setText(c, v or "pass")
            item.setForeground(c, QBrush(QColor(_theme("FOREGROUND", "#e7e5f6"))))
        elif r.status == "error":
            font.setItalic(True)
            item.setText(c, "error")
            item.setForeground(c, QBrush(QColor(WARN)))
        else:
            item.setText(c, "–")
            item.setForeground(c, QBrush(muted))
        item.setFont(c, font)
        tip = {"fail": "FAIL", "pass": "pass", "skip": "not applicable", "error": "error"}[r.status]
        lines = [f"{run.tag()}: {tip}"]
        if r.measured:
            lines.append(f"measured: {r.measured}")
        if r.status in ("pass", "fail"):
            lines.append(f"threshold: {chk.threshold}")
        if r.status in ("skip", "error") and r.message:
            lines.append(r.message)
        item.setToolTip(c, "\n".join(lines))

    def _fill_summary(self, runs, per_run, rows) -> None:
        muted = _theme("MUTED", "#9a96b8")
        if not runs:
            self.summary.setText(f"<span style='color:{muted}'>Select runs in the Library to "
                                 "check them against the test invariants.</span>")
            return
        lines = []
        for run, res in zip(runs, per_run):
            # the run's name in its colour stands for it (no dot glyph)
            name = (f"<b style='color:{self.ctx.selection.hex(run.key)}'>"
                    f"{html.escape(run.tag(with_day=True))}</b>")
            err = self._errors.get(run.key.log)
            if res is None:
                text = (f"<span style='color:{WARN}'>could not check: {html.escape(err)}</span>"
                        if err else f"<span style='color:{muted}'>checking…</span>")
                lines.append(f"{name} &nbsp;{text}")
                continue
            judged = [r for r in res.values() if r.status in ("pass", "fail")]
            failed = {cid for cid, r in res.items() if r.status == "fail"}
            colour = FAIL if failed else PASS
            na = sum(1 for r in res.values() if r.status == "skip")
            lines.append(f"{name} &nbsp;<b style='color:{colour}'>{len(failed)} of "
                         f"{len(judged)} failed</b> <span style='color:{muted}'>· {na} n/a</span>")
        if len(runs) >= 2 and all(res is not None for res in per_run):
            common = sum(1 for r in rows if r[4] == "systematic")
            some = sum(1 for r in rows if r[4] == "some")
            routes = sorted({r.route or "(no route)" for r in runs})
            note = (f" <span style='color:{WARN}'>· {len(routes)} different routes</span>"
                    if len(routes) > 1 else "")
            lines.append(f"<span style='color:{muted}'>Across these runs:</span> "
                         f"<span style='color:{FAIL}'>{common} systematic</span>, "
                         f"<span style='color:{WARN}'>{some} run-to-run</span>{note}")
        self.summary.setText("<br>".join(lines))

    # ------------------------------------------------------------ detail
    def _current(self) -> tuple[str, int] | None:
        item = self.tree.currentItem()
        if item is None or item.data(0, ROLE_CHECK) is None:
            return None
        return item.data(0, ROLE_CHECK), max(self.tree.currentColumn(), 0)

    def _target(self):
        """(check, run, result) for the selected cell; the title column picks the focused
        run if it fails, else the first failing run, else the first run."""
        cur = self._current()
        if cur is None or not self._runs:
            return None
        cid, col = cur
        chk = C.REGISTRY.get(cid)
        if chk is None:
            return None
        results = [(run, (self.results_for(run) or {}).get(cid)) for run in self._runs]
        if 1 <= col <= len(self._runs):
            run, r = results[col - 1]
        else:
            failing = [(run, r) for run, r in results if r is not None and r.status == "fail"]
            focus = next(((run, r) for run, r in failing if run.key == self.ctx.selection.focus), None)
            run, r = focus or (failing[0] if failing else results[0])
        return chk, run, r

    def _show_detail(self) -> None:
        muted = _theme("MUTED", "#9a96b8")
        tgt = self._target()
        prev, self._detail = self._detail, None
        if tgt is None:
            self.detail.setHtml(f"<p style='color:{muted}'>Select a check to see its message, "
                                "threshold and where it failed. Double-click a failing cell to "
                                "jump the cursor there.</p>")
            self._update_nav()
            return
        chk, run, r = tgt
        esc = html.escape
        colour = self.ctx.selection.hex(run.key)
        parts = [f"<p><b>{esc(chk.title)}</b><br><span style='color:{colour}'>"
                 f"{esc(run.short_name())}</span> &nbsp;"]
        if r is None:
            parts[0] += f"<span style='color:{muted}'>checking…</span></p>"
            self.detail.setHtml("".join(parts))
            self._update_nav()
            return
        word = {"fail": f"<b style='color:{FAIL}'>FAIL</b>",
                "pass": f"<b style='color:{PASS}'>pass</b>",
                "skip": f"<span style='color:{muted}'>not applicable</span>",
                "error": f"<b style='color:{WARN}'>could not evaluate</b>"}[r.status]
        parts[0] += word + "</p>"
        table = []
        if r.measured:
            table.append(("Measured", esc(r.measured)))
        table.append(("Threshold", esc(chk.threshold)))
        if chk.source:
            table.append(("Source", f"<code>{esc(chk.source)}</code>"))
        table.append(("Judged", "per run" if chk.scope == "run" else
                      "over the whole log (as pytest), not only this run"))
        parts.append("<table cellspacing='0' cellpadding='1'>" + "".join(
            f"<tr><td style='color:{muted}; padding-right:8px' valign='top'>{k}</td><td>{v}</td></tr>"
            for k, v in table) + "</table>")
        if r.message:
            parts.append(f"<p style='white-space:pre-wrap'>{esc(r.message)}</p>")
        inside = [s for s in r.spans if s.run in (None, run.key.label) and _in_run(s, run)]
        outside = [s for s in r.spans if s not in inside]
        same = prev is not None and prev[0] == chk.id and prev[1].key == run.key
        active = prev[3] if same else -1
        if r.status == "fail":
            if inside:
                links = []
                for i, s in enumerate(inside):
                    t0, t1 = s.t0 - run.t0, s.t1 - run.t0
                    when = f"{t0:.2f} s" if t1 - t0 < 0.015 else f"{t0:.2f}–{t1:.2f} s"
                    if i == active:  # the span the cursor is on: bold and underlined
                        when = f"<b><u>{when}</u></b>"
                    links.append(f"<a href='span:{i}' style='color:{_theme('CYAN', '#4fd6ff')}'>"
                                 f"{when}</a>" + (f" <span style='color:{muted}'>{esc(s.note)}</span>"
                                                  if s.note else ""))
                more = " (first %d kept)" % C.MAX_SPANS if len(r.spans) >= C.MAX_SPANS else ""
                parts.append(f"<p><b>Where</b> ({len(inside)} in this run{more}):<br>"
                             + "<br>".join(links) + "</p>")
            elif not outside:
                parts.append(f"<p style='color:{muted}'>Judged over the whole run: no single "
                             "time to jump to.</p>")
            if outside:
                shown = ", ".join(f"log t={s.t0 % 60:.1f} s" + (f" ({esc(s.note)})" if s.note else "")
                                  for s in outside[:8])
                parts.append(f"<p style='color:{muted}'>{len(outside)} outside this run "
                             f"(elsewhere in the log): {shown}"
                             + ("…" if len(outside) > 8 else "") + "</p>")
        if chk.doc:
            parts.append(f"<p style='color:{muted}; white-space:pre-wrap'>{esc(chk.doc)}</p>")
        parts.append(f"<p style='color:{muted}'>pytest: <code>{esc(chk.test)}</code></p>")
        bar = self.detail.verticalScrollBar()
        pos = bar.value() if same else 0
        self.detail.setHtml("".join(parts))
        bar.setValue(pos)
        self._detail = (chk.id, run, inside, active)
        self._update_nav()

    def _update_nav(self) -> None:
        spans = self._detail[2] if self._detail else []
        idx = self._detail[3] if self._detail else -1
        for b in (self.prev_btn, self.jump_btn, self.next_btn):
            b.setEnabled(bool(spans))
        if not spans:
            self.span_label.setText("")
        elif idx < 0:
            self.span_label.setText(f"{len(spans)} span{'s' if len(spans) > 1 else ''}")
        else:
            self.span_label.setText(f"span {idx + 1} of {len(spans)}")

    def _step(self, delta: int) -> None:
        if not self._detail or not self._detail[2]:
            return
        cid, run, spans, idx = self._detail
        if delta == 0:
            idx = max(idx, 0)
        else:
            idx = (idx + delta) % len(spans) if idx >= 0 else (0 if delta > 0 else len(spans) - 1)
        self._detail = (cid, run, spans, idx)
        self._jump(run, spans[idx])
        self._show_detail()

    def _jump(self, run, span: C.Span) -> None:
        t = min(max(span.t0 - run.t0, 0.0), run.duration)
        self.ctx.focus_run(run.key)
        self.ctx.set_cursor(t)

    def jump_to_first_failure(self) -> bool:
        """Jump to the selected cell's first failing span (double-click does this)."""
        if not self._detail or not self._detail[2]:
            return False
        cid, run, spans, _ = self._detail
        self._detail = (cid, run, spans, 0)
        self._jump(run, spans[0])
        self._show_detail()
        return True

    def _on_double_click(self, item, column) -> None:
        if item.data(0, ROLE_CHECK) is None:
            return
        self._show_detail()
        self.jump_to_first_failure()

    def _on_anchor(self, url) -> None:
        text = url.toString()
        if not text.startswith("span:") or not self._detail:
            return
        cid, run, spans, _ = self._detail
        i = int(text.split(":", 1)[1])
        if 0 <= i < len(spans):
            self._detail = (cid, run, spans, i)
            self._jump(run, spans[i])
            self._show_detail()
