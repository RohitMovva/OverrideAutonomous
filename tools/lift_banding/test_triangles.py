"""Triangle bands (one band looped over three posts). Run from the repo root:

    tests/.venv/bin/python -m pytest tools/lift_banding -q
"""
import json
import math
from pathlib import Path

import numpy as np
import pytest

import banding as bd
import visualize as vz

MODEL = json.loads((Path(__file__).parent / "lift_model.json").read_text())


@pytest.fixture(scope="module")
def lift():
    return bd.Lift(MODEL)


def theta(lift, k=31):
    return np.linspace(lift.theta0, lift.theta_up, k)


def test_two_post_loop_matches_the_line_physics(lift):
    a, b = bd.post_on_bar(lift, "bar1_lower", 3.0), bd.post_on_bar(lift, "bar1_long", 1.0, 0.5)
    th = theta(lift)
    t_loop, lam_loop = bd.loop_torque(lift, th, [("bar1_lower", a), ("bar1_long", b)], 2, bd.BANDS["64"])
    # the out-and-back formula, written out
    pa, pb = lift.place("bar1_lower", a, th)[0], lift.place("bar1_long", b, th)[0]
    lam = 2 * (2 * np.hypot(*(pa - pb).T) + math.pi * 0.25) / bd.BANDS["64"]["C0"]
    assert lam_loop == pytest.approx(lam)
    assert np.all(np.isfinite(t_loop))


def test_triangle_length_is_the_perimeter(lift):
    posts = [("bar1_long", bd.post_on_bar(lift, "bar1_long", 5.5)),
             ("bar1_long", bd.post_on_bar(lift, "bar1_long", 7.5)),
             ("midlink", lift.pivots["mid_lower"] + [0.0, 4.5])]
    th = theta(lift)
    _, lam = bd.loop_torque(lift, th, posts, 1, bd.BANDS["64"])
    p = [lift.place(link, xy, th)[0] for link, xy in posts]
    perimeter = sum(np.hypot(*(p[i] - p[(i + 1) % 3]).T) for i in range(3))
    assert lam == pytest.approx((perimeter + math.pi * 0.25) / bd.BANDS["64"]["C0"])


def test_a_triangle_on_one_rigid_link_does_nothing(lift):
    posts = [("bar1_long", bd.post_on_bar(lift, "bar1_long", s)) for s in (2.0, 5.0, 8.0)]
    t, lam = bd.loop_torque(lift, theta(lift), posts, 3, bd.BANDS["64"])
    assert np.ptp(lam) == pytest.approx(0.0, abs=1e-9)
    assert np.abs(t).max() == pytest.approx(0.0, abs=1e-6)


def test_layout_files_take_a_posts_list(tmp_path, lift):
    spec = {"band": "64", "groups": [{"posts": [
        {"bar": "bar1_long", "along_in": 5.5}, {"bar": "bar1_long", "along_in": 7.5},
        {"link": "midlink", "xy": list(lift.pivots["mid_lower"] + [0.0, 4.5])}], "wraps": 2, "per_side": 8}]}
    path = tmp_path / "triangle.json"
    path.write_text(json.dumps(spec))
    name, band, groups = bd.load_layout(path, lift)
    assert len(groups) == 1 and len(groups[0].posts) == 3 and groups[0].per_side == 8
    data = vz.build_data(lift, [(name, groups)], K=9)
    texts = [p["text"] for p in data["layouts"][0]["groups"][0]["posts"]]
    assert texts[0] == "5.5 in from the upper tower pivot, on the centre line"
    assert texts[2] == "4.5 in above the midlink lower pivot (lift down)"
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps({"groups": [{"posts": spec["groups"][0]["posts"][:1], "wraps": 1, "per_side": 1}]}))
    with pytest.raises(ValueError):
        bd.load_layout(bad, lift)


def test_the_triangle_search_beats_no_bands(lift):
    opt = bd.Optimizer(lift, K=31, max_wraps=2, max_per_side=10, outboard=True, on_metal=True,
                       exclude_links=bd.STAGE2_LINKS + vz.DRIVE_LINKS + ("chassis",))
    found = opt.best_triangles(top=3)
    assert found
    cost, group = found[0]
    assert len(group.posts) == 3 and len({link for link, _ in group.posts}) >= 2
    t, _ = group.torque(lift, opt.theta)
    assert lift.motor_fraction(opt.tau_loaded + t).max() < 0.5 * lift.motor_fraction(opt.tau_loaded).max()
