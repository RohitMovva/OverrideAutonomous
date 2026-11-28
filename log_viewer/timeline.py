"""The one cursor every view follows: a time in seconds since run start.

Overlaid runs share it (each run's ``t`` starts at its own first tick), so the
field robots, the lane cursor lines, the readouts and any panel all show the same
moment of every selected run. Hovering a lane or a field trace calls ``set_time``;
playback advances it in real time times ``speed``.

    timeline.changed.connect(lambda t: ...)   # every move
    timeline.set_time(3.2)                     # clamped to [0, duration]
    timeline.play(); timeline.pause(); timeline.toggle()
    timeline.set_speed(2.0)                    # one of SPEEDS (others are allowed)
"""

from __future__ import annotations

from PyQt6.QtCore import QElapsedTimer, QObject, QTimer, pyqtSignal

SPEEDS = (0.1, 0.25, 0.5, 1.0, 2.0, 4.0)


class Timeline(QObject):
    #: the cursor time moved (s since run start)
    changed = pyqtSignal(float)
    #: the span the cursor can cover changed (0, duration)
    duration_changed = pyqtSignal(float)
    playing_changed = pyqtSignal(bool)
    speed_changed = pyqtSignal(float)

    FRAME_MS = 16

    def __init__(self, parent=None):
        super().__init__(parent)
        self._time = 0.0
        self._duration = 0.0
        self._speed = 1.0
        self._timer = QTimer(self)
        self._timer.setInterval(self.FRAME_MS)
        self._timer.timeout.connect(self._tick)
        self._clock = QElapsedTimer()
        self._anchor_time = 0.0
        self.loop = False

    # ---- state
    @property
    def time(self) -> float:
        return self._time

    @property
    def duration(self) -> float:
        return self._duration

    @property
    def speed(self) -> float:
        return self._speed

    @property
    def playing(self) -> bool:
        return self._timer.isActive()

    # ---- control
    def set_duration(self, duration: float) -> None:
        duration = max(0.0, float(duration))
        if duration == self._duration:
            return
        self._duration = duration
        self.duration_changed.emit(duration)
        if self._time > duration:
            self.set_time(duration)

    def set_time(self, t: float) -> None:
        t = min(max(float(t), 0.0), self._duration)
        if self.playing:  # moved by hand while playing: carry on from here
            self._anchor(t)
        if t == self._time:
            return
        self._time = t
        self.changed.emit(t)

    def step(self, dt: float) -> None:
        self.set_time(self._time + dt)

    def set_speed(self, speed: float) -> None:
        speed = float(speed)
        if speed <= 0 or speed == self._speed:
            return
        if self.playing:
            self._anchor(self._time)
        self._speed = speed
        self.speed_changed.emit(speed)

    def play(self) -> None:
        if self.playing or self._duration <= 0:
            return
        if self._time >= self._duration:
            self._time = 0.0
            self.changed.emit(0.0)
        self._anchor(self._time)
        self._timer.start()
        self.playing_changed.emit(True)

    def pause(self) -> None:
        if self.playing:
            self._timer.stop()
            self.playing_changed.emit(False)

    def toggle(self) -> None:
        self.pause() if self.playing else self.play()

    def restart(self) -> None:
        self.set_time(0.0)

    # ---- playback
    def _anchor(self, t: float) -> None:
        self._anchor_time = t
        self._clock.start()

    def _tick(self) -> None:
        t = self._anchor_time + self._clock.elapsed() / 1000.0 * self._speed
        if t >= self._duration:
            if self.loop:
                self._anchor(0.0)
                t = 0.0
            else:
                t = self._duration
                self._timer.stop()
                self._time = t
                self.changed.emit(t)
                self.playing_changed.emit(False)
                return
        self._time = t
        self.changed.emit(t)
