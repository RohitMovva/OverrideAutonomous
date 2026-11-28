"""Geometry checks for the lift model: the linkage closes at every angle, and the travel
matches the Onshape up/down exports. Run from the repo root:
    tests/.venv/bin/python -m pytest tools/lift_banding -q
"""
import json
import math
from pathlib import Path

import numpy as np
import pytest

from banding import BANDS, Lift, gent_tension

MODEL = json.loads((Path(__file__).parent / "lift_model.json").read_text())


@pytest.fixture(scope="module")
def lift():
    return Lift(MODEL)


def thetas(lift):
    return np.linspace(lift.theta0, lift.theta_up, 41)


# a pivot as carried by one link must coincide with the same pivot carried by the other
CLOSURES = [
    ("bar1_lower", "mid_lower", "midlink"),
    ("bar1_long", "mid_center", "midlink"),
    ("bar1_long", "mt_lower", "middle_tower"),
    ("bar1_upper", "mt_upper_bar1", "middle_tower"),
    ("bar1_upper", "mid_upper", "midlink"),
    ("bar2_upper", "ee_upper", "end_effector"),
    ("bar2_lower", "ee_lower", "end_effector"),
    ("crank", "rod_crank", "pushrod"),
    ("bar1_lower", "rod_bar", "pushrod"),
]


@pytest.mark.parametrize("link_a,pivot,link_b", CLOSURES)
def test_linkage_closes(lift, link_a, pivot, link_b):
    th = thetas(lift)
    a = lift.place(link_a, lift.pivots[pivot], th)[0]
    b = lift.place(link_b, lift.pivots[pivot], th)[0]
    assert np.abs(a - b).max() < 0.02, f"{pivot} drifts {np.abs(a - b).max():.3f} in"


def test_travel_matches_gltf_exports(lift):
    """Between the exports the middle tower moved (-3.10, +16.73) in and the end effector
    (+0.89, +38.23) in (x forward, z up), measured from the glTF part boxes."""
    ends = np.radians([MODEL["theta_gltf_down_deg"], MODEL["theta_up_deg"]])
    mt = lift.place("middle_tower", lift.pivots["mt_lower"], ends)[0]
    ee = lift.place("end_effector", lift.pivots["ee_upper"], ends)[0]
    assert mt[1] - mt[0] == pytest.approx([-3.10, 16.73], abs=0.03)
    assert ee[1] - ee[0] == pytest.approx([0.89, 38.23], abs=0.03)


def test_gravity_torque_is_energy_derivative(lift):
    th = thetas(lift)
    pe = np.zeros_like(th)
    for b in MODEL["bodies"]:
        pe += b["mass_lb"] * lift.place(b["link"], b["cg_in"], th)[0][:, 1]
    num = np.gradient(pe, th)
    tau = lift.gravity_torque(th, 0.0)
    assert np.abs(num[2:-2] - tau[2:-2]).max() < 0.05 * np.abs(tau).max()


def test_band_tension_monotonic_and_slack():
    lam = np.linspace(0.5, 3.0, 50)
    T = gent_tension(lam, BANDS["64"])
    assert (T[lam <= 1] == 0).all()
    assert (np.diff(T[lam > 1]) > 0).all()
