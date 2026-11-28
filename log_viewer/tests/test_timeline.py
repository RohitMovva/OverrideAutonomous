"""The shared cursor: clamping, signals, playback and speed."""

from __future__ import annotations

import pytest

from log_viewer.timeline import Timeline

from .conftest import wait_until


@pytest.fixture
def tl(qapp):
    t = Timeline()
    t.set_duration(2.0)
    return t


def test_set_time_clamps_and_signals(tl):
    seen = []
    tl.changed.connect(seen.append)
    tl.set_time(1.25)
    tl.set_time(1.25)  # no change, no signal
    tl.set_time(9.0)
    tl.set_time(-1.0)
    assert seen == [1.25, 2.0, 0.0]


def test_duration_shrink_pulls_cursor(tl):
    tl.set_time(1.8)
    tl.set_duration(1.0)
    assert tl.time == 1.0


def test_step(tl):
    tl.step(0.3)
    tl.step(0.3)
    assert tl.time == pytest.approx(0.6)


def test_play_advances_and_stops_at_end(tl):
    states = []
    tl.playing_changed.connect(states.append)
    tl.set_speed(4.0)
    tl.play()
    assert tl.playing
    wait_until(lambda: not tl.playing, timeout=5)
    assert tl.time == 2.0
    assert states == [True, False]


def test_play_from_end_restarts(tl):
    tl.set_time(2.0)
    tl.set_speed(4.0)
    tl.play()
    wait_until(lambda: 0.0 < tl.time < 2.0, timeout=3)
    tl.pause()
    assert not tl.playing


def test_speed_scales_playback(tl):
    tl.set_duration(100.0)
    tl.set_speed(4.0)
    import time

    from PyQt6.QtTest import QTest

    start = time.perf_counter()
    tl.play()
    QTest.qWait(250)
    tl.pause()
    elapsed = time.perf_counter() - start
    # 4 s of run time per second of wall time; measured against the time the wait
    # really took, since a busy machine stretches a 250 ms wait
    assert 0.6 * 4 * elapsed < tl.time < 1.2 * 4 * elapsed + 0.2


def test_scrub_while_playing_continues_from_there(tl):
    tl.set_duration(100.0)
    tl.play()
    tl.set_time(50.0)
    from PyQt6.QtTest import QTest

    QTest.qWait(100)
    tl.pause()
    assert 50.0 <= tl.time < 51.0


def test_no_play_without_runs(qapp):
    t = Timeline()
    t.play()
    assert not t.playing
