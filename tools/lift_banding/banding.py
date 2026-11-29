"""Rubber-band layout optimizer for the 6-bar + 4-bar lift.

Port of the model in https://github.com/pgupta9204/optimal-dr4b (js/physics.js,
js/optimizer.js), adapted to this lift's geometry, which is read from
lift_model.json (pivots and masses taken from the Onshape assembly).

Physics (virtual work, everything per unit of the lift angle theta):
  motor torque needed  tau(theta) = sum_i m_i dz_i/dtheta + sum_bands T(lambda) * dL/dtheta
  gravity term uses each rigid body's CG; the payload rides on the end effector.
  band: lambda = n (P + pi D) / C0,  P = 2 * post distance (out and back), n = wraps
        T = k (lambda - 1/lambda^2) * Jm / (Jm - I),  I = lambda^2 + 2/lambda - 3   (Gent, per strand)
        torque of one band = n * T * dP/dtheta; bands go on both sides of the robot.
Bands help where they shorten as the lift rises (dP/dtheta < 0).

Objective (the reference's "balanced" metric): 0.6 RMS + 0.4 max of tau over the travel,
divided by the RMS of the unbanded gravity torque, evaluated with
design_payload_fraction of the payload. The motor drives both ways, so a flat curve
near zero is the goal.

Run:  tests/.venv/bin/python tools/lift_banding/banding.py [--band 64] [--plot]
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
INLB_PER_NM = 1 / 0.112984829

#: Band presets from optimal-dr4b physics.js (C0 = relaxed loop circumference, in;
#: k in lbf; Jm = Gent limit). Not calibrated against our bands.
BANDS = {
    "64": dict(C0=7.0, k=0.5, Jm=40.0, label='#64 (3.5" x 1/4")'),
    "32": dict(C0=6.0, k=0.25, Jm=40.0, label='#32 (3" x 1/8")'),
}

# --------------------------------------------------------------------------- kinematics

#: Links: how each one moves with theta. rot = rotation per unit theta, about `centre`
#: (a pivot name, taken at the CAD pose); `carry` = the link whose translation it rides on.
LINKS = {
    "chassis":      dict(rot=0),
    "bar1_lower":   dict(rot=+1, centre="tower_lower"),
    "bar1_long":    dict(rot=+1, centre="tower_upper"),
    "crank":        dict(rot=+1, centre="crank"),
    "midlink":      dict(rot=0, follows=("tower_lower", "mid_lower")),
    "pushrod":      dict(rot=0, follows=("tower_lower", "rod_bar")),
    "bar1_upper":   dict(rot=+1, centre="mid_upper", carry="midlink"),
    "middle_tower": dict(rot=0, follows=("tower_upper", "mt_lower")),
    "bar2_upper":   dict(rot=-1, centre="mt_s2_upper", carry="middle_tower"),
    "bar2_lower":   dict(rot=-1, centre="mt_s2_lower", carry="middle_tower"),
    "end_effector": dict(rot=0, follows=("mt_s2_upper", "ee_upper", -1), carry="middle_tower"),
}

#: Straight members used for the band interference check (pivot to pivot, per link).
SEGMENTS = {
    "chassis":      [("tower_lower", "tower_upper"), ("crank", "tower_lower")],
    "bar1_lower":   [("tower_lower", "mid_lower")],
    "bar1_long":    [("tower_upper", "mt_lower")],
    "bar1_upper":   [("mid_upper", "mt_upper_bar1")],
    "midlink":      [("mid_lower", "mid_upper")],
    "middle_tower": [("mt_lower", "mt_s2_upper")],
    "bar2_upper":   [("mt_s2_upper", "ee_upper")],
    "bar2_lower":   [("mt_s2_lower", "ee_lower")],
    "end_effector": [("ee_lower", "ee_upper")],
    "crank":        [("crank", "rod_crank")],
    "pushrod":      [("rod_crank", "rod_bar")],
}

#: Which link each pivot point belongs to, for placing it at any theta.
PIVOT_LINK = {
    "tower_lower": "chassis", "tower_upper": "chassis", "crank": "chassis",
    "mid_lower": "midlink", "mid_center": "midlink", "mid_upper": "midlink",
    "rod_crank": "pushrod", "rod_bar": "pushrod",
    "mt_lower": "middle_tower", "mt_upper_bar1": "middle_tower",
    "mt_s2_lower": "middle_tower", "mt_s2_upper": "middle_tower",
    "ee_lower": "end_effector", "ee_upper": "end_effector",
}


def rot(phi):
    """Rotation matrices for an array of angles: shape (..., 2, 2)."""
    c, s = np.cos(phi), np.sin(phi)
    return np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], -2)


@dataclass
class Lift:
    model: dict
    pivots: dict = field(init=False)
    theta0: float = field(init=False)

    def __post_init__(self):
        self.pivots = {k: np.array(v, float) for k, v in self.model["pivots"].items()}
        self.theta0 = math.radians(self.model["theta_down_deg"])
        self.theta_up = math.radians(self.model["theta_up_deg"])

    # A link's motion from the CAD pose: world(x) = R(phi) (x - c) + c + t
    def motion(self, link, theta):
        theta = np.atleast_1d(np.asarray(theta, float))
        d = theta - self.theta0
        spec = LINKS[link]
        t = np.zeros(theta.shape + (2,))
        if "carry" in spec:
            _, _, t = self.motion(spec["carry"], theta)
        if "follows" in spec:  # translation of a point swung about another point
            a, b, *sgn = spec["follows"]
            sgn = sgn[0] if sgn else 1
            r = self.pivots[b] - self.pivots[a]
            t = t + np.einsum("kij,j->ki", rot(sgn * d), r) - r
        phi = spec["rot"] * d
        c = self.pivots[spec["centre"]] if "centre" in spec else np.zeros(2)
        return phi, c, t

    def place(self, link, pts, theta):
        """World positions of points (given at the CAD pose) on `link`: shape (N, K, 2)."""
        pts = np.atleast_2d(np.asarray(pts, float))
        phi, c, t = self.motion(link, theta)
        R = rot(phi)  # (K,2,2)
        return np.einsum("kij,nj->nki", R, pts - c) + c + t[None]

    def place_d(self, link, pts, theta, h=1e-5):
        """Positions and d(position)/dtheta."""
        p = self.place(link, pts, theta)
        dp = (self.place(link, pts, np.asarray(theta) + h) - self.place(link, pts, np.asarray(theta) - h)) / (2 * h)
        return p, dp

    def pivot(self, name, theta):
        return self.place(PIVOT_LINK[name], self.pivots[name], theta)[0]

    # ------------------------------------------------------------------ gravity
    def gravity_torque(self, theta, payload_fraction):
        """Motor-side torque (in*lb at theta) to hold the lift against gravity."""
        tau = np.zeros(np.shape(np.atleast_1d(theta)))
        for b in self.model["bodies"]:
            _, dp = self.place_d(b["link"], b["cg_in"], theta)
            tau += b["mass_lb"] * dp[0, :, 1]
        _, dp = self.place_d("end_effector", self.pivots["ee_upper"], theta)
        tau += payload_fraction * self.model["payload_lb"] * dp[0, :, 1]
        return tau

    def motor_fraction(self, tau):
        m = self.model["motor"]
        stall = m["stall_torque_nm"] * INLB_PER_NM * m["count"] * m["ratio"]
        return np.abs(tau) / stall


# --------------------------------------------------------------------------- bands

def gent_tension(lam, band):
    lam = np.asarray(lam, float)
    I = lam**2 + 2 / lam - 3
    T = band["k"] * (lam - 1 / lam**2) * band["Jm"] / np.maximum(band["Jm"] - I, 0.02 * band["Jm"])
    return np.where(lam > 1, T, 0.0)


@dataclass
class Posts:
    link: list
    xy0: np.ndarray       # (N,2) position at the CAD pose
    desc: list            # human-readable placement
    pos: np.ndarray = None   # (N,K,2)
    dpos: np.ndarray = None


#: Links of the second stage, which the 2026-11-25 3D check found no room for posts on
STAGE2_LINKS = ("bar2_upper", "bar2_lower", "end_effector")

#: Bars a post can sit on: link -> (the pivot distances are measured from, the far pivot)
BARS = {"bar1_lower": ("tower_lower", "mid_lower"), "bar1_long": ("tower_upper", "mt_lower"),
        "bar1_upper": ("mid_upper", "mt_upper_bar1"), "bar2_upper": ("mt_s2_upper", "ee_upper"),
        "bar2_lower": ("mt_s2_lower", "ee_lower")}


def post_on_bar(lift: Lift, link: str, along_in: float, across_in: float = 0.0) -> np.ndarray:
    """A post on a bar at the CAD (down) pose: along_in from the bar's first pivot in BARS
    toward the other, across_in to its left (the same placement candidate_posts names)."""
    a, b = BARS[link]
    u = lift.pivots[b] - lift.pivots[a]
    u = u / np.hypot(*u)
    return lift.pivots[a] + along_in * u + across_in * np.array([-u[1], u[0]])


def loop_torque(lift: Lift, theta, posts, wraps: int, band: dict, sides: int = 2, post_d: float = 0.25):
    """Torque at the lift (in*lb, + = the motor lifts) of ONE band per side looped over
    `posts` [(link, xy at the CAD pose)], and its stretch ratio, over theta.

    Two posts: the band runs out and back (length 2 x the gap). Three posts: a triangle
    (length = the perimeter, in the given order), with the tension the same all round,
    i.e. the band slides over the posts. Either way the loop turns once around in total,
    adding pi x the post diameter. Same physics as Optimizer.all_lines / best_triangles."""
    placed = [lift.place_d(link, xy, theta) for link, xy in posts]
    n = len(placed)
    P = dP = 0.0
    for k in range(n if n > 2 else 1):
        (pa, da), (pb, db) = placed[k], placed[(k + 1) % n]
        diff, ddiff = pa[0] - pb[0], da[0] - db[0]
        dist = np.hypot(diff[:, 0], diff[:, 1])
        P = P + dist
        dP = dP + (diff * ddiff).sum(-1) / np.maximum(dist, 1e-9)
    if n == 2:
        P, dP = 2 * P, 2 * dP
    lam = wraps * (P + math.pi * post_d) / band["C0"]
    return sides * wraps * gent_tension(lam, band) * dP, lam


def line_torque(lift: Lift, theta, link_a: str, xy_a, link_b: str, xy_b, wraps: int,
                band: dict, sides: int = 2, post_d: float = 0.25):
    """loop_torque for a two-post band."""
    return loop_torque(lift, theta, [(link_a, xy_a), (link_b, xy_b)], wraps, band, sides, post_d)


@dataclass
class BandGroup:
    """per_side identical bands, each looped `wraps` times over 2 or 3 posts."""
    posts: list          # [(link, xy at the CAD pose)]
    wraps: int
    per_side: int
    band: dict

    def one(self, lift: Lift, theta, posts=None):
        """(torque of one band per side, stretch) over theta."""
        return loop_torque(lift, theta, self.posts if posts is None else posts, self.wraps, self.band)

    def torque(self, lift: Lift, theta, posts=None):
        t1, lam = self.one(lift, theta, posts)
        return self.per_side * t1, lam


def post_xy(lift: Lift, spec: dict):
    """(link, xy) of a post in a layout file: {"bar", "along_in", "across_in"} on a bar of
    BARS, or {"link", "xy": [x, z]} anywhere on a link at the CAD (down) pose."""
    if "bar" in spec:
        return spec["bar"], post_on_bar(lift, spec["bar"], spec["along_in"], spec.get("across_in", 0.0))
    return spec["link"], np.asarray(spec["xy"], float)


def load_layout(path, lift: Lift, band_scale: float = 1.0):
    """(name, band, [BandGroup]) from a layout file (installed_bands.json's format; a group
    gives its posts as "a" and "b", or as a "posts" list of 2 or 3). band_scale multiplies
    the preset band's strength (from_logs.py measures it)."""
    spec = json.loads(Path(path).read_text())
    band = dict(BANDS[spec.get("band", "64")])
    band["k"] *= band_scale
    groups = []
    for g in spec["groups"]:
        posts = [post_xy(lift, p) for p in (g["posts"] if "posts" in g else [g["a"], g["b"]])]
        if len(posts) not in (2, 3):
            raise ValueError(f"{path}: a band group needs 2 or 3 posts, not {len(posts)}")
        groups.append(BandGroup(posts, int(g["wraps"]), int(g["per_side"]), band))
    return spec.get("name", Path(path).stem.replace("_", " ")), band, groups


def candidate_posts(lift: Lift, grid=0.5, bar_offsets=(-0.5, 0.0, 0.5), pivot_clear=0.75, regions=None):
    """Band posts on a 0.5 in hole grid: along each bar (with offsets across it) and in a
    box on each translating link. Positions are at the CAD (down) pose."""
    P = lift.pivots
    links, pts, desc = [], [], []

    def add(link, xy, text):
        own = [P[a] for seg in SEGMENTS.get(link, []) for a in seg]
        if any(np.hypot(*(xy - q)) < pivot_clear for q in own):
            return
        links.append(link); pts.append(xy); desc.append(text)

    for link, (a, b) in BARS.items():
        u = P[b] - P[a]; L = np.hypot(*u); u /= L; n = np.array([-u[1], u[0]])
        for s in np.arange(grid, L - grid / 2, grid):
            for off in bar_offsets:
                add(link, P[a] + s * u + off * n, f"{s:.1f} in from {a}, {off:+.1f} in across")
    regions = regions or {
        # tower upright: around the tower pivots' x, from 6 in below the lower pivot to 2 in above the upper
        "chassis": (P["tower_lower"][0] + np.array([-0.5, 0, 0.5]), np.arange(P["tower_lower"][1] - 6, P["tower_upper"][1] + 2.01, grid)),
        "midlink": (P["mid_lower"][0] + np.array([-0.5, 0, 0.5]), np.arange(P["mid_lower"][1] - 0.5, P["mid_upper"][1] + 0.51, grid)),
        "middle_tower": (P["mt_lower"][0] + np.array([-0.5, 0, 0.5]), np.arange(P["mt_lower"][1] - 0.5, P["mt_s2_upper"][1] + 0.51, grid)),
    }
    for link, (xs, zs) in regions.items():
        for x in xs:
            for z in zs:
                add(link, np.array([x, z]), f"x={x:.2f}, z={z:.2f} (CAD, lift down)")
    return Posts(links, np.array(pts), desc)


def member_posts(lift: Lift, grid=0.5, pivot_clear=0.75):
    """Band posts only where there is metal: on the centre line of every member in
    SEGMENTS (bars, midlink, middle tower, tower upright), every `grid` inches, clear of
    the pivots. Bars are measured from their BARS pivot, so placements read the same as
    candidate_posts'."""
    P = lift.pivots
    links, pts, desc, seen = [], [], [], set()
    for link, segs in SEGMENTS.items():
        for a, b in segs:
            if link in BARS:
                a, b = BARS[link]
            u = P[b] - P[a]; L = np.hypot(*u); u = u / L
            for s in np.arange(grid, L - grid / 2, grid):
                xy = P[a] + s * u
                key = (link, round(float(xy[0]), 3), round(float(xy[1]), 3))
                if key in seen:
                    continue
                own = [P[q] for seg in SEGMENTS.get(link, []) for q in seg]
                if any(np.hypot(*(xy - q)) < pivot_clear for q in own):
                    continue
                seen.add(key)
                links.append(link); pts.append(xy)
                desc.append(f"{s:.1f} in from {a}, +0.0 in across" if link in BARS else
                            f"x={xy[0]:.2f}, z={xy[1]:.2f} (CAD, lift down)")
    return Posts(links, np.array(pts), desc)


def segments_cross(p1, p2, q1, q2, end_excl=0.15):
    """Strict crossing of segment p1p2 with q1q2, arrays (..., 2). Ignores touching within
    end_excl inches of the band's posts."""
    r = p2 - p1; s = q2 - q1
    den = r[..., 0] * s[..., 1] - r[..., 1] * s[..., 0]
    qp = q1 - p1
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (qp[..., 0] * s[..., 1] - qp[..., 1] * s[..., 0]) / den
        u = (qp[..., 0] * r[..., 1] - qp[..., 1] * r[..., 0]) / den
    lr = np.hypot(r[..., 0], r[..., 1])
    eps = end_excl / np.maximum(lr, 1e-9)
    return (np.abs(den) > 1e-12) & (t > eps) & (t < 1 - eps) & (u > 0) & (u < 1)


@dataclass
class Group:
    i: int
    j: int
    wraps: int
    per_side: int = 0
    tau1: np.ndarray = None   # torque of one band (both sides counted), (K,)
    lam: np.ndarray = None


class Optimizer:
    def __init__(self, lift: Lift, band="64", K=61, post_d=0.25, lam_max=3.0, lam_min=1.05,
                 max_wraps=3, max_per_side=8, sides=2, bar_offsets=(-0.5, 0.0, 0.5),
                 outboard=False, exclude_links=(), on_metal=False):
        """outboard: the bands run outside the bars, so a band crossing a member in the
        side view is no collision; only the gear keep-outs are checked. exclude_links:
        links that take no posts (e.g. the stage-2 bars, which the 2026-11-25 3D check
        found no room on). on_metal: posts only on member centre lines (member_posts),
        never in open space beside them."""
        self.lift, self.band, self.post_d = lift, BANDS[band], post_d
        self.lam_max, self.lam_min, self.max_wraps, self.max_per_side, self.sides = lam_max, lam_min, max_wraps, max_per_side, sides
        self.theta = np.linspace(lift.theta0, lift.theta_up, K)
        frac = lift.model["design_payload_fraction"]
        self.tau_g = lift.gravity_torque(self.theta, frac)
        self.tau_empty = lift.gravity_torque(self.theta, 0.0)
        self.tau_loaded = lift.gravity_torque(self.theta, 1.0)
        self.scale = np.sqrt(np.mean(self.tau_g**2))
        self.posts = member_posts(lift) if on_metal else candidate_posts(lift, bar_offsets=bar_offsets)
        if exclude_links:
            keep = [l not in exclude_links for l in self.posts.link]
            self.posts = Posts([l for l, k in zip(self.posts.link, keep) if k], self.posts.xy0[np.array(keep)],
                               [d for d, k in zip(self.posts.desc, keep) if k])
        pos, dpos = [], []
        for idx, (link, xy) in enumerate(zip(self.posts.link, self.posts.xy0)):
            p, dp = lift.place_d(link, xy, self.theta)
            pos.append(p[0]); dpos.append(dp[0])
        self.posts.pos, self.posts.dpos = np.array(pos), np.array(dpos)
        # members for the interference check: (link, endpoints (K,2) x 2)
        self.members = [] if outboard else [(link, lift.pivot(a, self.theta), lift.pivot(b, self.theta))
                                            for link, segs in SEGMENTS.items() for a, b in segs]
        # keep-out circles (gears): drop posts inside them; bands through them are rejected in crosses()
        self.keepouts = [(lift.pivot(k["centre"], self.theta), k["radius_in"]) for k in lift.model.get("keepouts", [])]
        inside = np.zeros(len(self.posts.link), bool)
        for c, r in self.keepouts:
            inside |= (np.hypot(*(self.posts.pos - c[None]).transpose(2, 0, 1)) < r).any(1)
        if inside.any():
            keep = ~inside
            self.posts = Posts([l for l, k in zip(self.posts.link, keep) if k], self.posts.xy0[keep],
                               [d for d, k in zip(self.posts.desc, keep) if k], self.posts.pos[keep], self.posts.dpos[keep])

    def cost(self, tau):
        """Balanced metric over the last axis."""
        return (0.6 * np.sqrt(np.mean(tau**2, -1)) + 0.4 * np.max(np.abs(tau), -1)) / self.scale

    def crosses(self, i, j):
        li, lj = self.posts.link[i], self.posts.link[j]
        a, b = self.posts.pos[i], self.posts.pos[j]
        for c, r in self.keepouts:  # distance from the gear centre to the band segment
            ab = b - a
            t = np.clip(((c - a) * ab).sum(-1) / np.maximum((ab * ab).sum(-1), 1e-12), 0, 1)
            if (np.hypot(*(a + t[:, None] * ab - c).T) < r).any():
                return True
        return any(segments_cross(a, b, q1, q2).any() for link, q1, q2 in self.members if link not in (li, lj))

    def edges_clear(self, idx) -> bool:
        """Every edge of a band loop over the posts idx avoids the keep-outs and members."""
        idx = list(idx)
        edges = [(idx[0], idx[1])] if len(idx) == 2 else list(zip(idx, idx[1:] + idx[:1]))
        return not any(self.crosses(i, j) for i, j in edges)

    def band_group(self, idx, wraps, per_side) -> BandGroup:
        return BandGroup([(self.posts.link[i], self.posts.xy0[i]) for i in idx], int(wraps), int(per_side),
                         self.band)

    # -------------------------------------------------------------- triangles
    def best_triangles(self, top=10, per_count=40):
        """Single triangle groups: every three posts on at least two links, every wrap
        count and band count; scored like the lines. Returns [(cost, BandGroup)] best
        first. The search is over N^3 / 6 triangles, so it wants a small post set
        (on_metal: ~60 posts, ~30k triangles)."""
        N = len(self.posts.link)
        if N > 120:
            raise ValueError(f"{N} posts is too many for the triangle search; use on_metal=True")
        link = np.array(self.posts.link)
        tri = np.array([t for t in itertools.combinations(range(N), 3) if len(set(link[list(t)])) >= 2])
        if not len(tri):
            return []
        P = dP = 0.0
        for a, b in ((0, 1), (1, 2), (2, 0)):
            diff = self.posts.pos[tri[:, a]] - self.posts.pos[tri[:, b]]
            ddiff = self.posts.dpos[tri[:, a]] - self.posts.dpos[tri[:, b]]
            dist = np.hypot(diff[..., 0], diff[..., 1])
            P = P + dist
            dP = dP + (diff * ddiff).sum(-1) / np.maximum(dist, 1e-9)
        found = []
        for n in range(1, self.max_wraps + 1):
            lam = n * (P + math.pi * self.post_d) / self.band["C0"]
            ok = np.flatnonzero((lam.max(1) <= self.lam_max) & (lam.min(1) >= self.lam_min))
            if not len(ok):
                continue
            tau1 = self.sides * n * gent_tension(lam[ok], self.band) * dP[ok]
            for m in range(1, self.max_per_side + 1):
                c = self.cost(self.tau_g[None] + m * tau1)
                for k in np.argsort(c)[:per_count]:
                    found.append((float(c[k]), tuple(int(v) for v in tri[ok[k]]), n, m))
        found.sort()
        out, seen = [], set()
        for c, idx, n, m in found:
            if (idx, n) in seen:
                continue
            seen.add((idx, n))
            if not self.edges_clear(idx):
                continue
            out.append((c, self.band_group(idx, n, m)))
            if len(out) >= top:
                break
        return out

    # -------------------------------------------------------------- single line groups
    def all_lines(self):
        """Every post pair on different links, every wrap count: one-band torque and stretch."""
        N = len(self.posts.link)
        link = np.array(self.posts.link)
        I, J = np.triu_indices(N, 1)
        keep = link[I] != link[J]
        I, J = I[keep], J[keep]
        diff = self.posts.pos[I] - self.posts.pos[J]
        ddiff = self.posts.dpos[I] - self.posts.dpos[J]
        dist = np.hypot(diff[..., 0], diff[..., 1])
        ddist = (diff * ddiff).sum(-1) / np.maximum(dist, 1e-9)
        P, dP = 2 * dist, 2 * ddist
        out = []
        for n in range(1, self.max_wraps + 1):
            lam = n * (P + math.pi * self.post_d) / self.band["C0"]
            ok = (lam.max(1) <= self.lam_max) & (lam.min(1) >= self.lam_min)
            tau1 = self.sides * n * gent_tension(lam[ok], self.band) * dP[ok]
            out.append((I[ok], J[ok], np.full(ok.sum(), n), tau1, lam[ok]))
        I = np.concatenate([o[0] for o in out]); J = np.concatenate([o[1] for o in out])
        W = np.concatenate([o[2] for o in out]); T = np.concatenate([o[3] for o in out]); L = np.concatenate([o[4] for o in out])
        return I, J, W, T, L

    def best_single(self, lines, top=10):
        I, J, W, T, L = lines
        best_c = np.full(len(I), np.inf); best_m = np.zeros(len(I), int)
        for m in range(1, self.max_per_side + 1):
            c = self.cost(self.tau_g[None] + m * T)
            better = c < best_c
            best_c[better], best_m[better] = c[better], m
        res = []
        for k in np.argsort(best_c):
            if self.crosses(I[k], J[k]):
                continue
            res.append((best_c[k], [Group(I[k], J[k], W[k], best_m[k], T[k], L[k])]))
            if len(res) >= top:
                break
        return res, best_c

    def best_pairs(self, lines, single_cost, seeds=40, top=10, shortlist=3000):
        """Two line groups: for each of the best few single groups, least-squares the band
        counts against every other group, then score the best rounded candidates exactly."""
        I, J, W, T, L = lines
        order = [k for k in np.argsort(single_cost)[:2000] if not self.crosses(I[k], J[k])][:seeds]
        results = []
        g = self.tau_g
        for a in order:
            ta = T[a]
            # minimise |g + m1 ta + m2 tb|^2 over (m1, m2), for all b at once
            A11 = ta @ ta; A12 = T @ ta; A22 = np.einsum("bk,bk->b", T, T)
            r1 = -(g @ ta); r2 = -(T @ g)
            det = A11 * A22 - A12**2
            with np.errstate(divide="ignore", invalid="ignore"):
                m1 = (r1 * A22 - A12 * r2) / det; m2 = (A11 * r2 - A12 * r1) / det
            ok = np.isfinite(m1) & (m1 > 0.5) & (m2 > 0.5)
            cand = np.flatnonzero(ok)
            if not len(cand):
                continue
            resid = np.linalg.norm(g[None] + m1[cand, None] * ta + m2[cand, None] * T[cand], axis=1)
            cand = cand[np.argsort(resid)[:shortlist]]
            for b in cand:
                if b == a:
                    continue
                best = None
                for x in range(max(1, int(m1[b]) - 1), int(m1[b]) + 3):
                    for y in range(max(1, int(m2[b]) - 1), int(m2[b]) + 3):
                        if x + y > self.max_per_side:
                            continue
                        c = float(self.cost(g + x * ta + y * T[b]))
                        if best is None or c < best[0]:
                            best = (c, x, y)
                if best and (not results or best[0] < results[-1][0] or len(results) < top):
                    if self.crosses(I[b], J[b]):
                        continue
                    results.append((best[0], [Group(I[a], J[a], W[a], best[1], T[a], L[a]),
                                              Group(I[b], J[b], W[b], best[2], T[b], L[b])]))
                    results.sort(key=lambda r: r[0])
                    # keep distinct layouts only
                    seen, uniq = set(), []
                    for r in results:
                        key = tuple(sorted((min(gr.i, gr.j), max(gr.i, gr.j), gr.wraps) for gr in r[1]))
                        if key not in seen:
                            seen.add(key); uniq.append(r)
                    results = uniq[:top]
        return results

    def band_torque(self, groups):
        return sum(gr.per_side * gr.tau1 for gr in groups)

    def describe(self, groups):
        lines = []
        for gr in groups:
            pi, pj = self.posts, self.posts
            lines.append(
                f"  {gr.per_side} x {self.band['label']} per side, {gr.wraps} wrap(s), stretch {gr.lam.min():.2f}-{gr.lam.max():.2f}x\n"
                f"      post A: {pi.link[gr.i]:13} {pi.desc[gr.i]}   [CAD x={pi.xy0[gr.i][0]:.2f} z={pi.xy0[gr.i][1]:.2f}]\n"
                f"      post B: {pj.link[gr.j]:13} {pj.desc[gr.j]}   [CAD x={pj.xy0[gr.j][0]:.2f} z={pj.xy0[gr.j][1]:.2f}]")
        return "\n".join(lines)

    def summary(self, groups):
        tb = self.band_torque(groups) if groups else 0.0
        out = {}
        for name, g in (("empty", self.tau_empty), ("loaded", self.tau_loaded)):
            tau = g + tb
            frac = self.lift.motor_fraction(tau)
            out[name] = dict(max_tau=float(np.max(np.abs(tau))), max_motor=float(frac.max()),
                             tau_bottom=float(tau[0]), tau_top=float(tau[-1]))
        return out


def plot(opt: Optimizer, layouts, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    deg = np.degrees(opt.theta)
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(13, 5))
    ax.plot(deg, opt.tau_g, "k--", label="gravity only (design payload)")
    for (c, groups), col in zip(layouts, ["#0090c8", "#8b45f0", "#e07a00"]):
        tb = opt.band_torque(groups)
        n = sum(g.per_side for g in groups)
        ax.plot(deg, opt.tau_empty + tb, color=col, alpha=0.6, lw=1)
        ax.plot(deg, opt.tau_loaded + tb, color=col, lw=2, label=f"{len(groups)} group(s), {n}/side, cost {c:.3f} (thin: empty)")
    stall = opt.lift.model["motor"]["stall_torque_nm"] * INLB_PER_NM * opt.lift.model["motor"]["ratio"]
    for s in (1, -1):
        ax.axhline(s * stall, color="r", lw=0.8, ls=":")
    ax.axhline(0, color="grey", lw=0.5)
    ax.set_xlabel("stage-1 angle theta (deg)"); ax.set_ylabel("torque at the lift pivot (in*lb), + = motor lifts")
    ax.set_title("Net torque the motor must supply (red: motor stall at 4:1)"); ax.legend(fontsize=8)
    # geometry sketch at down / mid / up with the best layout's bands
    best = layouts[0][1]
    for k, alpha in ((0, 0.35), (len(opt.theta) // 2, 0.6), (len(opt.theta) - 1, 1.0)):
        for link, q1, q2 in opt.members:
            ax2.plot([q1[k, 0], q2[k, 0]], [q1[k, 1], q2[k, 1]], color="0.3", alpha=alpha, lw=1.5)
        for gr, col in zip(best, ["#0090c8", "#8b45f0"]):
            a, b = opt.posts.pos[gr.i][k], opt.posts.pos[gr.j][k]
            ax2.plot([a[0], b[0]], [a[1], b[1]], color=col, alpha=alpha, lw=2.5)
            ax2.plot(*np.array([a, b]).T, "o", color=col, alpha=alpha, ms=4)
    ax2.set_aspect("equal"); ax2.set_title("best layout at down / mid / up (side view, x forward)")
    ax2.set_xlabel("x (in)"); ax2.set_ylabel("z (in)")
    fig.tight_layout(); fig.savefig(path, dpi=130)
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--model", default=str(HERE / "lift_model.json"))
    ap.add_argument("--band", default="64", choices=BANDS)
    ap.add_argument("--payload", type=float, help="override payload_lb")
    ap.add_argument("--max-per-side", type=int, default=8)
    ap.add_argument("--lam-max", type=float, default=3.0, help="max band stretch ratio")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--outboard", action="store_true",
                    help="bands run outside the bars: skip the side-view member crossing check")
    ap.add_argument("--no-stage2", action="store_true", help="no posts on the stage-2 bars or the end effector")
    ap.add_argument("--on-metal", action="store_true", help="posts only on member centre lines, not beside them")
    ap.add_argument("--triangles", action="store_true", help="also search triangle bands (needs --on-metal)")
    ap.add_argument("--out", default=str(HERE.parent.parent / "tests" / "output" / "lift_banding"))
    a = ap.parse_args(argv)
    model = json.loads(Path(a.model).read_text())
    if a.payload is not None:
        model["payload_lb"] = a.payload
    lift = Lift(model)
    opt = Optimizer(lift, band=a.band, max_per_side=a.max_per_side, lam_max=a.lam_max, outboard=a.outboard,
                    exclude_links=STAGE2_LINKS if a.no_stage2 else (), on_metal=a.on_metal)
    print(f"Lift travel {model['theta_down_deg']:.1f} .. {model['theta_up_deg']:.1f} deg, "
          f"moving mass {sum(b['mass_lb'] for b in model['bodies']):.2f} lb + payload {model['payload_lb']:.2f} lb, "
          f"{len(opt.posts.link)} candidate posts")
    s0 = opt.summary([])
    print(f"Unbanded: max torque {s0['loaded']['max_tau']:.1f} in*lb loaded = {100*s0['loaded']['max_motor']:.0f}% of motor stall "
          f"(empty {100*s0['empty']['max_motor']:.0f}%)")
    lines = opt.all_lines()
    singles, single_cost = opt.best_single(lines)
    pairs = opt.best_pairs(lines, single_cost)
    report = []
    for title, res in (("One band group", singles[:3]), ("Two band groups", pairs[:3])):
        print(f"\n== {title} ==")
        for c, groups in res:
            s = opt.summary(groups)
            print(f"cost {c:.3f}: loaded max {s['loaded']['max_tau']:.1f} in*lb ({100*s['loaded']['max_motor']:.0f}% stall), "
                  f"empty max {s['empty']['max_tau']:.1f} ({100*s['empty']['max_motor']:.0f}%); "
                  f"bottom/top loaded {s['loaded']['tau_bottom']:+.1f}/{s['loaded']['tau_top']:+.1f}")
            print(opt.describe(groups))
            report.append((c, groups))
    if a.triangles:
        print("\n== Triangle (one band looped over three posts) ==")
        for c, g in opt.best_triangles(top=3):
            t, lam = g.torque(lift, opt.theta)
            worst = max(lift.motor_fraction(opt.tau_loaded + t).max(), lift.motor_fraction(opt.tau_empty + t).max())
            print(f"cost {c:.3f}: {g.per_side} x {opt.band['label']} per side, {g.wraps} wrap(s), "
                  f"stretch {lam.min():.2f}-{lam.max():.2f}x, worst {100 * worst:.0f}% of stall")
            for link, xy in g.posts:
                print(f"      post: {link:13} [CAD x={xy[0]:.2f} z={xy[1]:.2f}]")
    if a.plot:
        out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
        best = sorted(report, key=lambda r: r[0])
        layouts = [singles[0], best[0]] if best[0] is not singles[0] else [singles[0]]
        p = plot(opt, layouts, out / f"banding_{a.band}.png")
        print(f"\nplot: {p}")


if __name__ == "__main__":
    main()
