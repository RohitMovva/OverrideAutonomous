"""Playback bar under the field: restart, play/pause, scrub slider, time, speed."""

from __future__ import annotations

import logging

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QComboBox, QHBoxLayout, QLabel, QSlider, QStyle, QToolButton, QWidget

from ..planner_bridge import theme
from ..timeline import SPEEDS

logger = logging.getLogger(__name__)

SLIDER_STEPS_PER_S = 100  # 10 ms, one control tick


class TransportBar(QWidget):
    def __init__(self, timeline, parent=None):
        super().__init__(parent)
        self.timeline = timeline
        self.setObjectName("transport")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground)
        self.setStyleSheet(f"#transport {{ background: {theme.PANEL}; }}")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(8, 4, 8, 4)
        layout.setSpacing(8)
        self.restart_button = QToolButton()
        self._icons = {k: self.style().standardIcon(v) for k, v in (
            ("restart", QStyle.StandardPixmap.SP_MediaSkipBackward),
            ("play", QStyle.StandardPixmap.SP_MediaPlay),
            ("pause", QStyle.StandardPixmap.SP_MediaPause))}
        self.restart_button.setIcon(self._icons["restart"])
        self.restart_button.setToolTip("Back to the start")
        self.play_button = QToolButton()
        self.play_button.setIcon(self._icons["play"])
        self.play_button.setToolTip("Play / pause (Space)")
        self.play_button.setMinimumWidth(34)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, 0)
        self.time_label = QLabel("0.00 / 0.00 s")
        self.time_label.setMinimumWidth(110)
        self.time_label.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.speed_combo = QComboBox()
        for s in SPEEDS:
            self.speed_combo.addItem(f"{s:g}x", s)
        self.speed_combo.setCurrentIndex(SPEEDS.index(1.0))
        self.speed_combo.setToolTip("Playback speed")
        for w in (self.restart_button, self.play_button):
            layout.addWidget(w)
        layout.addWidget(self.slider, 1)
        layout.addWidget(self.time_label)
        layout.addWidget(self.speed_combo)

        self._dragging = False
        # clicked(bool) passes ``checked``: a slot taking *args must drop it (handing it
        # to toggle() raised inside the guard, so the button silently did nothing)
        self.restart_button.clicked.connect(self._guard(lambda *_: timeline.restart()))
        self.play_button.clicked.connect(self._guard(lambda *_: timeline.toggle()))
        self.slider.valueChanged.connect(self._guard(self._on_slider))
        self.speed_combo.currentIndexChanged.connect(
            self._guard(lambda _i: timeline.set_speed(self.speed_combo.currentData())))
        timeline.changed.connect(self._guard(self._on_time))
        timeline.duration_changed.connect(self._guard(self._on_duration))
        timeline.playing_changed.connect(self._guard(self._on_playing))
        timeline.speed_changed.connect(self._guard(self._on_speed))

    @staticmethod
    def _guard(fn):
        def call(*args):
            try:
                fn(*args)
            except Exception:
                logger.exception("Transport handler failed")
        return call

    def _on_slider(self, value: int) -> None:
        if self._syncing:
            return
        self.timeline.set_time(value / SLIDER_STEPS_PER_S)

    _syncing = False

    def _on_time(self, t: float) -> None:
        self._syncing = True
        try:
            self.slider.setValue(int(round(t * SLIDER_STEPS_PER_S)))
        finally:
            self._syncing = False
        self.time_label.setText(f"{t:.2f} / {self.timeline.duration:.2f} s")

    def _on_duration(self, d: float) -> None:
        self._syncing = True
        try:
            self.slider.setRange(0, int(round(d * SLIDER_STEPS_PER_S)))
        finally:
            self._syncing = False
        self._on_time(self.timeline.time)

    def _on_playing(self, on: bool) -> None:
        self.play_button.setIcon(self._icons["pause" if on else "play"])
        self.play_button.setToolTip("Pause (Space)" if on else "Play / pause (Space)")

    def _on_speed(self, s: float) -> None:
        i = self.speed_combo.findData(s)
        if i >= 0 and i != self.speed_combo.currentIndex():
            self.speed_combo.setCurrentIndex(i)
