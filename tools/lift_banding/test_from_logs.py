"""from_logs.py recovers a known band strength and friction from a synthetic sweep log
written in the firmware's LIFTCTL / CLAWCTL format. Run from the repo root:

    tests/.venv/bin/python -m pytest tools/lift_banding -q
"""
import json
import math
from pathlib import Path

import numpy as np
import pytest

import banding as bd
import from_logs as fl

MODEL = json.loads((Path(__file__).parent / "lift_model.json").read_text())
INSTALLED = Path(__file__).parent / "installed_bands.json"

TRUE_BAND_SCALE = 0.7     # the real bands are 70% of the preset
FRICTION = 4.0            # in*lb at the lift, opposing motion


def _lines(lift, band, groups, loaded: bool, t0: float):
    """One sweep (up then down at Lift::SWEEP_RPM), as firmware log messages."""
    motor = lift.model["motor"]
    out = [(t0, f"CLAWCTL state=IDLE closed={int(loaded)} clamp={40 if loaded else 9999} "
                f"tower=9999 roller=8000 armed=0 lift=0.0")]
    t = t0 + 0.01
    span = 96.0
    step = 6 * fl.SWEEP_RPM * 0.01 / motor["ratio"]     # crank deg per 10 ms tick
    for direction in (1, -1):
        positions = np.arange(4.0, span, step)[::direction]
        for pos in positions:
            theta = lift.theta0 + math.radians(pos)
            tau = lift.gravity_torque(theta, 1.0 if loaded else 0.0)[0]
            for g, one in zip(groups, fl.one_band_torques(lift, np.array([theta]), band, groups)):
                tau += TRUE_BAND_SCALE * g.per_side * one[0]
            tau += direction * FRICTION
            rpm = direction * fl.SWEEP_RPM
            tau_out = tau / (bd.INLB_PER_NM * motor["ratio"])
            mv = fl.NOMINAL_MV * (tau_out / motor["stall_torque_nm"] + rpm / motor["cartridge_rpm"])
            out.append((t, f"LIFTCTL state=SWEEP pos={pos:.1f} tgt=0.0 vel={direction * 24.0:.1f} want=0 "
                           f"mv={mv:.0f} curMA=500 tempC=30 measMv={mv:.0f} rpm={rpm:.1f} "
                           f"torqNm={abs(tau_out):.3f} motDeg={pos * motor['ratio']:.1f}"))
            t += 0.01
    return out, t


@pytest.fixture(scope="module")
def setup():
    lift = bd.Lift(MODEL)
    band, groups = fl.load_installed(INSTALLED, lift)
    return lift, band, groups


@pytest.fixture
def sweep_log(tmp_path, setup):
    lift, band, groups = setup
    msgs = [(0.0, "ROBOT id=robot4")]
    empty, t = _lines(lift, band, groups, False, 1.0)
    loaded, _ = _lines(lift, band, groups, True, t + 2.0)
    msgs += empty + loaded
    path = tmp_path / "sweep.txt"
    path.write_text("\n".join(f"[{_stamp(t)}] [LOG] {m}" for t, m in msgs) + "\n")
    return path


def _stamp(t: float) -> str:
    """hh:mm:ss.mmm from whole milliseconds, so rounding can never step back a second."""
    ms = int(round(t * 1000))
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d}.{ms % 1000:03d}"


def test_fit_recovers_band_strength_and_friction(sweep_log, setup):
    lift, band, groups = setup
    log = fl.liftctl.parse_lift_log(sweep_log)
    assert len(fl.liftctl.sweeps(log.lift)) == 2      # one empty, one carrying a piece
    points, check = fl.sweep_points(log, lift)
    assert {p.loaded for p in points} == {False, True}
    assert check["sensor_deg_per_crank_deg"] == pytest.approx(1.0, abs=0.01)
    curve = fl.static_curve(points)
    assert np.median(np.abs(curve.friction)) == pytest.approx(FRICTION, rel=0.1)
    f = fl.fit(curve, lift, band, groups)
    assert f.band_scale == pytest.approx(TRUE_BAND_SCALE, rel=0.05)
    assert abs(f.offset) < 1.0
    both = fl.fit(curve, lift, band, groups, fit_gravity=True)
    assert both.gravity_scale == pytest.approx(1.0, abs=0.05)
    assert both.band_scale == pytest.approx(TRUE_BAND_SCALE, rel=0.05)


def test_weaker_bands_call_for_more_of_them(sweep_log, setup):
    lift, band, groups = setup
    curve = fl.static_curve(fl.sweep_points(fl.liftctl.parse_lift_log(sweep_log), lift)[0])
    f = fl.fit(curve, lift, band, groups)
    best = fl.recommend(lift, band, groups, f, friction=FRICTION, max_per_side=14)[0]
    installed = groups[0].per_side
    # At 70% strength the 8 bands the CAD layout chose are too few
    assert best["counts"][0] > installed


def test_command_line_runs(sweep_log, tmp_path, capsys):
    assert fl.main([str(sweep_log), "--plot", "--out", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "Recommended:" in out and (tmp_path / "from_logs.png").exists()


def test_a_log_without_sweeps_says_how_to_get_one(tmp_path, capsys):
    path = tmp_path / "none.txt"
    path.write_text("[00:00:00.000] [LOG] ROBOT id=robot4\n")
    assert fl.main([str(path)]) == 1
    assert "Press UP" in capsys.readouterr().out
