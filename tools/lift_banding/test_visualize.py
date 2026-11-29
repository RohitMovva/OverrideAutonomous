"""visualize.py: the page data and the shop-floor post descriptions. Run from the repo root:

    tests/.venv/bin/python -m pytest tools/lift_banding -q
"""
import json
from pathlib import Path

import banding as bd
import visualize as vz

MODEL = json.loads((Path(__file__).parent / "lift_model.json").read_text())


def test_installed_posts_read_as_the_team_describes_them():
    lift = bd.Lift(MODEL)
    assert vz.describe_post(lift, "bar1_lower", bd.post_on_bar(lift, "bar1_lower", 3.0))["text"] == \
        "3.0 in from the lower tower pivot, on the centre line"
    long_bar = vz.describe_post(lift, "bar1_long", bd.post_on_bar(lift, "bar1_long", 1.0, 0.5))["text"]
    assert long_bar.startswith("1.0 in from the upper tower pivot, 0.5 in toward its")
    tower = vz.describe_post(lift, "chassis", lift.pivots["tower_upper"] + [0.0, 2.0])["text"]
    assert tower == "2.0 in above the upper tower pivot (lift down)"


def test_page_embeds_every_layout(tmp_path):
    lift = bd.Lift(MODEL)
    _, groups = vz.layout_from_file(Path(__file__).parent / "installed_bands.json", lift, 1.0)
    data = vz.build_data(lift, [("On the robot now", groups), ("No bands", [])], K=13)
    assert [l["name"] for l in data["layouts"]] == ["On the robot now", "No bands"]
    assert data["layouts"][0]["robust"] >= data["layouts"][0]["worst_loaded"]
    assert data["layouts"][1]["robust"] is None
    page = vz.render(data)
    assert page.startswith("<!doctype html>") and "const DATA = {" in page and "/*__DATA__*/" not in page
    assert vz.render(data, fragment=True).startswith("<title>")
