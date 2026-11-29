"""Band layout viewer: where each band's posts go, and what the lift feels through the travel.

Writes one self-contained HTML page (open it in any browser, no internet needed): the
lift in side view with an angle slider, each layout's posts described in shop terms
(which part, how far from which pivot, which edge), the bands drawn by tension, and the
motor torque over the travel against the motor's stall.

Layouts shown:
  * the one on the robot (installed_bands.json)
  * with the search (default): the best two-post layout and the best triangle (one band
    looped over three posts), every post on a member centre line of the lift's own
    moving parts (no extra metal, no tower), outboard of the bars (gear keep-outs still
    apply), none on the stage-2 bars (no room: README, 2026-11-25) or the drive linkage,
    ranked on how well each tolerates a post 0.5 in off
  * any --layout FILE, in installed_bands.json's format

Every layout also gets a robustness figure: its worst motor load when any one post sits
0.5 in off (forward, back, up or down). A layout whose number jumps there depends on hole
positions you cannot hold on the robot.

Run from the OverrideAutonomous root:

    tests/.venv/bin/python tools/lift_banding/visualize.py            # a few seconds with the search
    tests/.venv/bin/python tools/lift_banding/visualize.py --no-search --layout my_idea.json

Band strengths are the #64 / #32 presets unless --band-scale says otherwise (from_logs.py
measures it). Output: tests/output/lift_banding/banding_viewer.html
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))

import banding as bd  # noqa: E402

#: How each part is named on the page
PART_NAMES = {
    "bar1_lower": "6-bar bottom bar", "bar1_long": "6-bar long bar", "bar1_upper": "6-bar upper bar",
    "bar2_upper": "4-bar top bar", "bar2_lower": "4-bar bottom bar", "chassis": "tower",
    "midlink": "6-bar midlink", "middle_tower": "middle tower", "end_effector": "claw mount",
    "crank": "crank", "pushrod": "push rod",
}
PIVOT_NAMES = {
    "tower_lower": "lower tower pivot", "tower_upper": "upper tower pivot",
    "mid_lower": "midlink lower pivot", "mid_upper": "midlink upper pivot",
    "mt_lower": "middle tower lower pivot", "mt_s2_upper": "middle tower top pivot",
    "mt_s2_lower": "middle tower 4-bar pivot", "ee_lower": "claw mount lower pivot",
}
#: The pivot a post on a non-bar part is measured from
REFERENCE_PIVOT = {"chassis": "tower_upper", "midlink": "mid_lower", "middle_tower": "mt_lower",
                   "end_effector": "ee_lower", "crank": "crank", "pushrod": "rod_crank"}

SHIFT_IN = 0.5   # robustness: one post this far off


def describe_post(lift: bd.Lift, link: str, xy0) -> dict:
    """Shop-floor placement of a post given at the CAD (lift down) pose."""
    xy0 = np.asarray(xy0, float)
    part = PART_NAMES.get(link, link)
    if link in bd.BARS:
        a, b = bd.BARS[link]
        pa = lift.pivots[a]
        u = lift.pivots[b] - pa
        u = u / np.hypot(*u)
        n = np.array([-u[1], u[0]])
        along = float((xy0 - pa) @ u)
        across = float((xy0 - pa) @ n)
        # Which edge +across points to, with the lift down
        edge = ("top" if n[1] > 0 else "bottom") if across >= 0 else ("bottom" if n[1] > 0 else "top")
        side = "on the centre line" if abs(across) < 0.05 else f"{abs(across):.1f} in toward its {edge} edge"
        text = f"{along:.1f} in from the {PIVOT_NAMES.get(a, a)}, {side}"
        return dict(part=part, text=text, link=link, along=round(along, 2), across=round(across, 2))
    ref = REFERENCE_PIVOT.get(link)
    d = xy0 - lift.pivots[ref] if ref else xy0
    fwd = f"{abs(d[0]):.1f} in {'in front of' if d[0] >= 0 else 'behind'}"
    up = f"{abs(d[1]):.1f} in {'above' if d[1] >= 0 else 'below'}"
    where = f"the {PIVOT_NAMES.get(ref, ref)}" if ref else "the CAD origin"
    if abs(d[0]) < 0.05:
        text = f"{up} {where}"
    elif abs(d[1]) < 0.05:
        text = f"{fwd} {where}"
    else:
        text = f"{up} and {fwd} {where}"
    return dict(part=part, text=text + " (lift down)", link=link)


def layout_from_file(path: Path, lift: bd.Lift, band_scale: float) -> tuple[str, list]:
    name, _, groups = bd.load_layout(path, lift, band_scale)
    return name, groups


#: The drive linkage: a band there loads the push-rod pins and sits on the motor side of
#: the drive's play, so it takes no posts
DRIVE_LINKS = ("crank", "pushrod")
#: Search candidates whose worst load (carrying a piece or empty) is under this are
#: ranked by robustness, the rest by worst load
GOOD_ENOUGH = 0.30


def searched_layouts(lift: bd.Lift, band_key: str, band_scale: float, max_per_side: int) -> list:
    """The best two-post and triangle layouts with every post on a member's centre line
    (no extra metal) of the lift's own moving parts, outboard of the bars, none on the
    tower, the stage-2 bars or the drive linkage. Among layouts that keep the motor
    under GOOD_ENOUGH, the one that tolerates a post 0.5 in off best wins: an exact
    optimum that depends on a perfect hole is no use."""
    if band_scale != 1.0:
        bd.BANDS["scaled"] = dict(bd.BANDS[band_key], k=bd.BANDS[band_key]["k"] * band_scale)
        band_key = "scaled"
    theta = np.linspace(lift.theta0, lift.theta_up, 61)
    opt = bd.Optimizer(lift, band=band_key, max_wraps=3, max_per_side=max_per_side, outboard=True,
                       exclude_links=bd.STAGE2_LINKS + DRIVE_LINKS + ("chassis",), on_metal=True)
    lines = opt.all_lines()
    singles, single_cost = opt.best_single(lines, top=25)
    pairs = opt.best_pairs(lines, single_cost, top=6)
    two_post = [[opt.band_group((g.i, g.j), g.wraps, g.per_side) for g in res] for _, res in singles + pairs]
    triangles = [[g] for _, g in opt.best_triangles(top=25)]

    def best(candidates):
        scored = []
        for groups in candidates:
            ev = evaluate(lift, groups, theta)
            worst = max(ev["worst_loaded"], ev["worst_empty"])
            key = (worst > GOOD_ENOUGH, robustness(lift, groups, theta) if worst <= GOOD_ENOUGH else worst, worst)
            scored.append((key, groups))
        scored.sort(key=lambda r: r[0])
        return scored[0][1] if scored else None

    out = []
    for name, cands in (("On the lift, two posts", two_post), ("On the lift, triangle", triangles)):
        groups = best(cands)
        if groups:
            out.append((name, groups))
    return out


def evaluate(lift: bd.Lift, groups: list, theta) -> dict:
    tb = sum((g.torque(lift, theta)[0] for g in groups), np.zeros_like(theta))
    empty = lift.gravity_torque(theta, 0.0) + tb
    loaded = lift.gravity_torque(theta, 1.0) + tb
    return dict(empty=empty, loaded=loaded,
                worst_loaded=float(lift.motor_fraction(loaded).max()),
                worst_empty=float(lift.motor_fraction(empty).max()))


def robustness(lift: bd.Lift, groups: list, theta) -> float:
    """Worst loaded motor fraction with any one post SHIFT_IN off in any direction."""
    worst = 0.0
    shifts = [np.array(v) * SHIFT_IN for v in ((1, 0), (-1, 0), (0, 1), (0, -1))]
    base = [g.torque(lift, theta)[0] for g in groups]
    gravity = lift.gravity_torque(theta, 1.0)
    for gi, g in enumerate(groups):
        others = sum((b for gj, b in enumerate(base) if gj != gi), np.zeros_like(theta))
        for k in range(len(g.posts)):
            for d in shifts:
                posts = [(link, xy + d if m == k else xy) for m, (link, xy) in enumerate(g.posts)]
                tb = others + g.torque(lift, theta, posts)[0]
                worst = max(worst, float(lift.motor_fraction(gravity + tb).max()))
    return worst


def r2(a):
    return [round(float(v), 2) for v in np.ravel(a)]


def build_data(lift: bd.Lift, layouts: list, K: int = 73, band_note: str = "") -> dict:
    theta = np.linspace(lift.theta0, lift.theta_up, K)
    members = []
    for link, segs in bd.SEGMENTS.items():
        for a, b in segs:
            pa, pb = lift.pivot(a, theta), lift.pivot(b, theta)
            members.append(dict(link=link, a=[r2(p) for p in pa], b=[r2(p) for p in pb]))
    pivots = {name: [r2(p) for p in lift.pivot(name, theta)] for name in bd.PIVOT_LINK}
    keepouts = [dict(c=[r2(p) for p in lift.pivot(k["centre"], theta)], r=k["radius_in"])
                for k in lift.model.get("keepouts", [])]
    unbanded = evaluate(lift, [], theta)
    m = lift.model["motor"]
    stall = m["stall_torque_nm"] * bd.INLB_PER_NM * m["ratio"] * m["count"]
    out_layouts = []
    for name, groups in layouts:
        ev = evaluate(lift, groups, theta)
        gdata, lams = [], []
        for g in groups:
            tq, lam = g.torque(lift, theta)
            lams.append(lam)
            tension = bd.gent_tension(lam, g.band) * g.wraps * g.per_side  # lbf per side
            gdata.append(dict(
                per_side=g.per_side, wraps=g.wraps, band=g.band["label"],
                posts=[dict(describe_post(lift, link, xy), pos=[r2(p) for p in lift.place(link, xy, theta)[0]])
                       for link, xy in g.posts],
                stretch=r2(lam), tension=r2(tension), torque=r2(tq)))
        lam_all = np.concatenate(lams) if lams else np.array([1.0])
        out_layouts.append(dict(
            name=name, groups=gdata, loaded=r2(ev["loaded"]), empty=r2(ev["empty"]),
            worst_loaded=round(100 * ev["worst_loaded"], 1), worst_empty=round(100 * ev["worst_empty"], 1),
            robust=round(100 * robustness(lift, groups, theta), 1) if groups else None,
            stretch=[round(float(lam_all.min()), 2), round(float(lam_all.max()), 2)]))
    return dict(theta_deg=r2(np.degrees(theta)), sensor_deg=r2(np.degrees(theta - lift.theta0)),
                members=members, pivots=pivots, keepouts=keepouts, stall=round(stall, 1),
                unbanded_loaded=r2(unbanded["loaded"]), unbanded_empty=r2(unbanded["empty"]),
                payload_lb=lift.model["payload_lb"], layouts=out_layouts, band_note=band_note)


def render(data: dict, fragment: bool = False) -> str:
    page = (HERE / "viewer_template.html").read_text(encoding="utf-8")
    page = page.replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":")))
    if fragment:
        return page
    return '<!doctype html>\n<html lang="en"><head><meta charset="utf-8">' \
           '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover"></head>' \
           f'<body>\n{page}\n</body></html>\n'


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--model", default=str(HERE / "lift_model.json"))
    ap.add_argument("--installed", default=str(HERE / "installed_bands.json"))
    ap.add_argument("--layout", action="append", default=[], help="another layout file (installed_bands.json format)")
    ap.add_argument("--no-search", action="store_true", help="skip the optimizer search (fast)")
    ap.add_argument("--band", default="64", choices=[k for k in bd.BANDS if k in ("64", "32")])
    ap.add_argument("--band-scale", type=float, default=1.0,
                    help="measured band strength / preset (from_logs.py prints it)")
    ap.add_argument("--max-per-side", type=int, default=10)
    ap.add_argument("--fragment", action="store_true", help="page body only (for publishing)")
    ap.add_argument("--out", default=str(REPO / "tests" / "output" / "lift_banding" / "banding_viewer.html"))
    a = ap.parse_args(argv)

    lift = bd.Lift(json.loads(Path(a.model).read_text()))
    layouts = []
    name, groups = layout_from_file(Path(a.installed), lift, a.band_scale)
    layouts.append(("On the robot now", groups))
    for path in a.layout:
        layouts.append(layout_from_file(Path(path), lift, a.band_scale))
    if not a.no_search:
        print("searching layouts...")
        layouts += searched_layouts(lift, a.band, a.band_scale, a.max_per_side)
    note = (f"Band strength: {bd.BANDS[a.band]['label']} preset"
            + (f" x {a.band_scale:.2f} (measured)" if a.band_scale != 1.0 else ", not yet measured on your bands"))
    data = build_data(lift, layouts, band_note=note)
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(render(data, a.fragment), encoding="utf-8")
    for lay in data["layouts"]:
        print(f"{lay['name']:<20} worst {lay['worst_loaded']:5.1f}% of stall carrying a piece "
              f"({lay['worst_empty']:.1f}% empty), {lay['robust']}% with a post 0.5 in off")
    print(f"viewer: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
