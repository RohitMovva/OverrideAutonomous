"""Subsystem lanes: each group yields data on a log that carries its stream and [] on
one that does not, series times sit inside the run window, values agree with the
log_analysis parsers and metrics, the per-log cache round-trips, and a multi-boot log
maps each run to its own boot."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from log_viewer import lanes as registry
from log_viewer.lanes import subsystem_data as SD
from log_viewer.lanes import subsystems
from log_viewer.paths import ensure_log_analysis
from log_viewer.run_data import runs_from_log

from .conftest import REAL_LOGS

ensure_log_analysis()
from log_analysis import chainbar_parser, health_parser, lift_parser, roller_parser  # noqa: E402
from log_analysis import metrics as M  # noqa: E402
from log_analysis.parser import parse_log, trajectory_runs  # noqa: E402

#: carries LIFTDBG, ROLLERDBG, ROLLEROPT, CHAINDBG, DRIVEHEALTH (+BATT), DISTREAD,
#: TRACKWHEEL and Left/Right Positions
FULL = "10242026-187.txt"
#: DISTREAD plus applied distance resets
RESETS = "10242026-94.txt"
#: none of the subsystem streams (but feedforward/feedback and IMU heading)
BARE = "square.txt"
#: angler + piston clamp era
OLD_LIFT = "suite_cruise_8ft-1.txt"

GROUP_LANES = {
    "Lift": ["lift_winch", "lift_winch_mv", "lift_state", "lift_mode", "lift_claw",
             "lift_claw_mv", "lift_sensors"],
    "Roller / intake": ["roller_cmd", "roller_state", "roller_rpm", "roller_current",
                        "roller_prox", "roller_hue"],
    "Chainbar": ["chain_angle", "chain_mv", "chain_pose"],
    "Drive health": [f"health_{f}" for f in ("temp", "current", "power", "volts", "eff")]
    + ["health_batt_v", "health_batt_a"],
    "Wall sensors": ["wall_raw_fb", "wall_raw_lr", "wall_err_x", "wall_err_y"],
    "Odometry internals": ["odo_tw_travel", "odo_tw_gap", "odo_tw_speed", "odo_enc_div",
                           "odo_enc_travel", "odo_v", "odo_w"],
}
#: lanes whose stream square.txt lacks
BARE_EMPTY = [lid for g, ids in GROUP_LANES.items() if g != "Odometry internals" for lid in ids] \
    + ["odo_tw_travel", "odo_tw_gap", "odo_tw_speed"]


def _log(name) -> Path:
    path = REAL_LOGS / name
    if not path.exists():
        pytest.skip(f"{name} not in tests/logs")
    return path


def _prepared(name):
    runs = runs_from_log(_log(name))
    for run in runs:
        for lane in subsystems.lanes():
            if lane.prepare:
                lane.prepare(run)
    return runs


@pytest.fixture(scope="module")
def full():
    return _prepared(FULL)[0]


@pytest.fixture(scope="module")
def bare():
    return _prepared(BARE)[0]


def _lane(lane_id):
    lane = registry.get_lane(lane_id)
    assert lane is not None, lane_id
    return lane


def _series(lane_id, run):
    return registry.safe_series(_lane(lane_id), run)


def _at(series, t):
    """Value of a series at exactly sample time t."""
    i = int(np.argmin(np.abs(series.t - t)))
    assert abs(series.t[i] - t) < 1e-6
    return float(series.y[i])


# ------------------------------------------------------------------ registry

def test_registry_ids_unique_and_groups():
    lanes = registry.all_lanes()
    ids = [l.id for l in lanes]
    assert len(ids) == len(set(ids))
    sub = subsystems.lanes()
    assert len(sub) == len({l.id for l in sub})
    for group, lane_ids in GROUP_LANES.items():
        for lid in lane_ids:
            lane = _lane(lid)
            assert lane.group == group
            assert not lane.visible
            assert lane.unit
    # every lane that reads a parsed stream shares the one prepare hook
    hooks = {l.prepare for l in sub if l.prepare is not None}
    assert hooks == {SD.prepare}


@pytest.mark.parametrize("group", list(GROUP_LANES))
def test_group_has_data_on_full_log(full, group):
    for lid in GROUP_LANES[group]:
        if lid in ("odo_v", "odo_w"):
            continue  # RunData arrays, covered by the built-in tests
        assert _series(lid, full), f"{lid} has no data on {FULL}"


def test_bare_log_yields_nothing(bare):
    for lid in BARE_EMPTY:
        assert _series(lid, bare) == [], lid
    # what square.txt does log
    assert _series("odo_ff_fb_l", bare)
    assert _series("odo_heading", bare)


def test_times_inside_run_window(full):
    for lane in subsystems.lanes():
        for s in registry.safe_series(lane, full):
            t = s.t[np.isfinite(s.t)]
            assert len(t), lane.id
            assert t.min() >= -1e-6, (lane.id, s.name, t.min())
            assert t.max() <= full.duration + 0.15, (lane.id, s.name, t.max())
            assert np.all(np.diff(t) >= -1e-9), (lane.id, s.name)
            for a, b in s.shade:
                assert -0.02 <= a <= b <= full.duration + 0.15, (lane.id, s.name, a, b)


# ------------------------------------------------------------------ values vs parsers

def _window(ticks, run):
    return [tk for tk in ticks if run.t_start_abs <= tk.t <= run.t_end_abs]


def test_lift_matches_parser(full):
    session = lift_parser.lift_sessions_with_data(lift_parser.parse_lift_log(full.log_path))[0]
    ticks = _window(session.ticks, full)
    winch = {s.name: s for s in _series("lift_winch", full)}
    sensors = {s.name: s for s in _series("lift_sensors", full)}
    state = _series("lift_state", full)[0]
    assert len(winch["actual"].y[np.isfinite(winch["actual"].y)]) == len(ticks)
    for tk in ticks[:: max(1, len(ticks) // 25)]:
        t = tk.t - full.t0
        assert _at(winch["actual"], t) == pytest.approx(tk.winch_act)
        tgt = _at(winch["target"], t)
        if tk.state == "HEIGHT_MOVE":
            assert tgt == pytest.approx(tk.winch_tgt)
        else:
            assert math.isnan(tgt)
        assert state.categories[int(_at(state, t))] == tk.state
        assert registry.category_name(state.categories, _at(state, t)) == tk.state
        loader = _at(sensors["loader"], t)
        assert math.isnan(loader) if tk.loader >= 9999 else loader == tk.loader
    mv = _series("lift_winch_mv", full)[0]
    assert np.nanmax(np.abs(mv.y)) <= 12000


def test_roller_and_optical_match_parser(full):
    session = roller_parser.roller_sessions_with_data(
        roller_parser.parse_roller_log(full.log_path))[0]
    ticks = _window(session.ticks, full)
    cmd = _series("roller_cmd", full)[0]
    rpm = _series("roller_rpm", full)
    for tk in ticks[:: max(1, len(ticks) // 10)]:
        t = tk.t - full.t0
        assert _at(cmd, t) == tk.cmd
        for i, s in enumerate(rpm):
            v = _at(s, t)
            assert math.isnan(v) if not math.isfinite(tk.rpm[i]) else v == pytest.approx(tk.rpm[i])
    opt = _window(session.optical, full)
    prox = {s.name[0]: s for s in _series("roller_prox", full)}
    for smp in opt[:: max(1, len(opt) // 10)]:
        assert _at(prox["A"], smp.t - full.t0) == smp.sensors["A"].prox
        assert _at(prox["B"], smp.t - full.t0) == smp.sensors["B"].prox
    # lockout spans are roller_parser.lockout_spans, clipped to the run
    for sensor in ("A", "B"):
        want = []
        for t0, dur in roller_parser.lockout_spans(session.optical, sensor):
            a, b = t0, t0 + max(dur, SD.DT_SLOW)
            if b >= full.t_start_abs and a <= full.t_end_abs:
                want.append((max(a, full.t_start_abs) - full.t0, min(b, full.t_end_abs) - full.t0))
        assert prox[sensor].shade == pytest.approx(want)


def test_chainbar_matches_parser(full):
    session = chainbar_parser.chainbar_sessions_with_data(
        chainbar_parser.parse_chainbar_log(full.log_path))[0]
    ticks = _window(session.ticks, full)
    angle = {s.name: s for s in _series("chain_angle", full)}
    for tk in ticks:
        t = tk.t - full.t0
        assert _at(angle["actual"], t) == pytest.approx(tk.act)
        assert _at(angle["target"], t) == pytest.approx(tk.tgt)
    moves = [m for m in chainbar_parser.moves(session.ticks)
             if m.ticks[-1].t >= full.t_start_abs and m.ticks[0].t <= full.t_end_abs]
    assert len(angle["actual"].shade) == len(moves)


def test_health_matches_parser(full):
    session = health_parser.health_sessions_with_data(
        health_parser.parse_health_log(full.log_path))[0]
    ports = session.ports()
    # one lane per quantity, every motor in it: left solid, right dashed, a tone each
    temp = _series("health_temp", full)
    assert [s.style for s in temp] == ["solid", "solid", "dash", "dash"]
    assert [s.tone for s in temp] == [0, 1, 2, 3]
    temp_l = [s for s in temp if s.name.startswith("L")]
    volts_r = [s for s in _series("health_volts", full) if s.name.startswith("R")]
    assert [s.name for s in temp_l] == [f"L{i} (port {ports[('L', i)]})" for i in (0, 1)]
    for side, series in (("L", temp_l), ("R", volts_r)):
        for i, s in enumerate(series):
            samples = _window(session.by_motor(side, i), full)
            for smp in samples[:: max(1, len(samples) // 10)]:
                v = _at(s, smp.t - full.t0)
                want = smp.temp_c if series is temp_l else smp.volts
                assert (math.isnan(v) and math.isnan(want)) or v == pytest.approx(want)
    batt = _series("health_batt_v", full)[0]
    first = _window(session.battery, full)[0]
    assert _at(batt, first.t - full.t0) == pytest.approx(first.volts)


@pytest.fixture(scope="module")
def resets_run():
    runs = _prepared(RESETS)
    real = trajectory_runs(parse_log(_log(RESETS)))
    return runs[0], real[0]


def test_wall_corrections_match_metrics(resets_run):
    run, real = resets_run
    samples = M.wall_samples(real)
    assert samples
    by = {}
    for lid, axis in (("wall_err_x", "x"), ("wall_err_y", "y")):
        for s in _series(lid, run):
            by[(axis, s.name)] = s
    for smp in samples[:: max(1, len(samples) // 200)]:
        s = by[(smp.axis, smp.sensor)]
        assert _at(s, smp.t - run.t0) == pytest.approx(smp.error_in, abs=1e-9)
    n_lane = sum(int(np.isfinite(s.y).sum()) for k, s in by.items() if not k[1].startswith("reset"))
    assert n_lane == len(samples)
    # firmware resets: one stick per applied reset on its axis, 0 -> correction
    applied = [r for r in real.resets if r.applied and r.correction_in is not None]
    sticks = sum(len(s.t) // 3 for k, s in by.items() if k[1] == "reset applied")
    assert applied and sticks == len(applied)
    # ...each with a hover event naming its correction
    events = [e for k, s in by.items() if k[1] == "reset applied" for e in s.events]
    assert len(events) == len(applied)
    assert all("applied" in text and " in" in text for _t, text in events)
    # the route's stops (metrics.stop_windows) are shaded on the first sensor series
    stops = M.stop_windows(real)
    shaded = next(s for k, s in by.items() if k[0] == "x" and not k[1].startswith("reset"))
    assert len(shaded.shade) == len(stops)


def test_tracking_wheel_and_encoders_match_metrics(full):
    real = trajectory_runs(parse_log(full.log_path))[0]
    twa = M.tracking_wheel_agreement(real)
    travel = {s.name: s for s in _series("odo_tw_travel", full)}
    gap = _series("odo_tw_gap", full)[0]
    assert np.nanmax(travel["vertical wheel"].y) is not None
    last = lambda s: float(s.y[np.isfinite(s.y)][-1])  # noqa: E731
    assert last(travel["vertical wheel"]) == pytest.approx(twa["wheel_net_in"])
    assert last(travel["drive encoders"]) == pytest.approx(twa["drive_net_in"])
    assert abs(last(gap)) == pytest.approx(twa["slip_fraction"] * twa["wheel_travel_in"])
    ed = M.encoder_disagreement(real)
    for s in _series("odo_enc_div", full):
        side = ed[s.name]
        # spread at the end = net divergence (offset removed)
        assert last(s) == pytest.approx(side["net_divergence_in"])


def test_old_lift_format(full):
    run = _prepared(OLD_LIFT)[0]
    names = {s.name for s in _series("lift_claw", run)}
    assert "piston" in names
    assert _series("lift_angler", run)
    assert _series("lift_claw_mv", run) == []  # piston era: no claw motor


# ------------------------------------------------------------------ cache + sessions

def test_cache_round_trip_and_idempotent(tmp_path):
    path = _log(OLD_LIFT)
    cache = SD.SubsystemCache(tmp_path / "subsys")
    a_streams, a_meta = cache.load(path)
    assert cache.hits["parsed"] == 1
    fresh = SD.SubsystemCache(tmp_path / "subsys")
    b_streams, b_meta = fresh.load(path)
    assert fresh.hits == {"memory": 0, "disk": 1, "parsed": 0}
    assert a_meta == b_meta
    assert set(a_streams) == set(b_streams)
    for name, cols in a_streams.items():
        assert set(cols) == set(b_streams[name])
        for f, arr in cols.items():
            np.testing.assert_array_equal(arr, b_streams[name][f])
    fresh.load(path)
    assert fresh.hits["memory"] == 1
    run = runs_from_log(path)[0]
    SD.prepare(run)
    first = run.extras["subsys"]
    SD.prepare(run)
    assert run.extras["subsys"] is first


def _synthetic_boot(lines, winch, health_temp):
    """One boot whose clock starts at 0, with a 30-tick run and lift + health lines."""
    lines += ["[00:00:00.000] [INFO] Logger initialized successfully",
              "[00:00:00.100] [LOG] Robot initialized",
              "[00:00:01.000] [LOG] Initial pose: 0.000000 0.000000 0.000000"]
    for i in range(30):
        stamp = f"[00:00:01.{i * 10 + 10:03d}] [LOG]"
        lines += [
            f"{stamp} LIFTDBG mode=PRIMED state=IDLE pto=LIFT own=1 home=1 tower=60 loader=90 "
            f"| WINCH tgt=0.0 act={winch + i:.1f} err=0.0 mv=0 | CLAMP tgt=CLOSED act=0.0 "
            f"mv=-3000 done=1",
            f"{stamp} DRIVEHEALTH auton L0 port=-14 tempC={health_temp} curMA=500 W=5.0 "
            f"eff=50 ovt=0",
            f"{stamp} Pose: {i * 0.1:.6f} 0.000000 0.000000",
            f"{stamp} Goal: {i * 0.1:.6f} 0.000000 0.000000",
            f"{stamp} Left wheel velocities: 10.000000 10.000000",
            f"{stamp} Right wheel velocities: 10.000000 10.000000",
            f"{stamp} Voltages: 50 50",
        ]


def test_multi_boot_log_maps_runs_to_their_boot(tmp_path):
    lines: list[str] = []
    _synthetic_boot(lines, winch=100.0, health_temp=30)
    _synthetic_boot(lines, winch=500.0, health_temp=50)  # same timestamps, next boot
    path = tmp_path / "multi.txt"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    runs = runs_from_log(path)
    assert [r.key.label for r in runs] == ["s0r0", "s1r0"]
    for run, winch, temp in zip(runs, (100.0, 500.0), (30.0, 50.0)):
        SD.prepare(run)
        act = _series("lift_winch", run)[0]
        assert act.y[0] == pytest.approx(winch)
        assert len(act.y) == 30
        assert act.t[0] == pytest.approx(0.0)
        t = _series("health_temp", run)[0]
        assert np.all(t.y == temp)


def test_state_lanes_are_categorical(full):
    for lid in ("lift_state", "lift_mode", "lift_claw", "roller_state", "chain_pose"):
        lane = _lane(lid)
        assert lane.categorical, lid
        for s in _series(lid, full):
            names = registry.lane_categories(lane, s)
            assert names, (lid, s.name)
            codes = s.y[np.isfinite(s.y)]
            assert codes.min() >= 0 and codes.max() < len(names), lid


def test_chainbar_timeouts_are_events(full):
    session = chainbar_parser.chainbar_sessions_with_data(
        chainbar_parser.parse_chainbar_log(full.log_path))[0]
    timed_out = [m for m in chainbar_parser.moves(session.ticks)
                 if m.settle is not None and abs(m.settle.err) > SD.CHAIN_TOLERANCE_DEG
                 and m.ticks[-1].t >= full.t_start_abs and m.ticks[0].t <= full.t_end_abs]
    events = [e for s in _series("chain_mv", full) for e in s.events]
    assert len(events) == len(timed_out)
    for t, text in events:
        assert 0 <= t <= full.duration + 0.15 and "timed out" in text
