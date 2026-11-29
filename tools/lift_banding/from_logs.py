"""Calibrate the lift banding model from robot logs and recommend bands.

Input: robot4 logs with lift sweeps (driver UP: Lift::sweep runs the lift slowly up and
down its travel under velocity control and logs LIFTCTL every tick). For each sample:

  torque at the lift (in*lb, + = the motor lifts) = ratio * stall * (V / 12 V - rpm / free rpm)

the V5 motor's linear DC model on its own applied voltage (measMv) and speed (rpm), signed
so it can cross zero, as a well-banded lift must. Each angle is crossed rising and falling
at the same speed: the mean of the two is the static load (gravity + bands) and half the
difference is friction. CLAWCTL says whether the claw held a piece.

Then the static load is fitted to the CAD model (banding.Lift) with the bands in
installed_bands.json:

  measured = a * gravity(theta, payload) + b * installed bands(theta) + c

b calibrates the band strength (the #64 / #32 presets are the reference tool's, never
measured), c soaks up a constant offset; a (gravity scale) is fitted only with
--fit-gravity, since gravity and band curves can look alike over the travel. With the
calibrated model it recommends a band count on the installed posts and, with --relayout,
re-runs the full layout search with the calibrated band.

Run from the OverrideAutonomous root (log names resolve against tests/logs/):

    tests/.venv/bin/python tools/lift_banding/from_logs.py 11302026-4.txt [more logs] --plot
    tests/.venv/bin/python tools/lift_banding/from_logs.py LOG --relayout --max-per-side 10

Sweep once with the claw empty and once holding a piece if you can: two payloads make
the fit much better at telling gravity from bands.
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "tests"))

import banding as bd  # noqa: E402
from log_analysis import liftctl  # noqa: E402

LOG_DIR = REPO / "tests" / "logs"
NOMINAL_MV = 12000.0


def _header_int(rel: str, name: str, default: int) -> int:
    try:
        m = re.search(rf"\b{name}\s*=\s*(-?\d+)", (REPO / rel).read_text(encoding="utf-8"))
    except OSError:
        return default
    return int(m.group(1)) if m else default


#: Claw::CLAMP_MM: a closed claw with the clamp sensor under this holds a piece
CLAMP_MM = _header_int("include/hardware/claw.hpp", "CLAMP_MM", 60)
#: Lift::SWEEP_RPM: samples well under it are the pauses at the ends of a sweep
SWEEP_RPM = _header_int("include/hardware/lift.hpp", "SWEEP_RPM", 16)


@dataclass
class Point:
    theta: float      # rad, the model's stage-1 angle
    torque: float     # in*lb at the lift, + = the motor lifts
    direction: int    # +1 rising, -1 falling
    loaded: bool
    torque_nm_motor: float  # the motor's own estimate (unsigned on some firmware), for a cross-check


def motor_torque_at_lift(meas_mv, rpm, motor: dict) -> np.ndarray:
    """Linear DC-motor torque at the lift (in*lb) from applied voltage and cartridge speed."""
    tau_out = motor["stall_torque_nm"] * (np.asarray(meas_mv) / NOMINAL_MV - np.asarray(rpm) / motor["cartridge_rpm"])
    return tau_out * bd.INLB_PER_NM * motor["ratio"] * motor["count"]


def _loaded_at(claw: list, t: float, override: str | None) -> bool:
    if override is not None:
        return override == "loaded"
    before = [c for c in claw if c.t <= t]
    if not before:
        return False
    c = before[-1]
    return c.closed and 0 < c.clamp_mm < CLAMP_MM


def sweep_points(log: liftctl.LiftLog, lift: bd.Lift, payload: str | None = None,
                 theta_offset_deg: float = 0.0) -> tuple[list[Point], dict]:
    """Moving SWEEP samples as model points, and a sensor cross-check."""
    motor = lift.model["motor"]
    pts, sensor, crank = [], [], []
    for sweep in liftctl.sweeps(log.lift):
        for s in sweep:
            if not (math.isfinite(s.meas_mv) and math.isfinite(s.rpm)) or abs(s.rpm) < 0.6 * SWEEP_RPM:
                continue  # an end pause, or a line from before the motor fields
            theta = lift.theta0 + math.radians(s.pos + theta_offset_deg)
            tau = float(motor_torque_at_lift(s.meas_mv, s.rpm, motor))
            pts.append(Point(theta, tau, 1 if s.rpm > 0 else -1, _loaded_at(log.claw, s.t, payload),
                             s.torque_nm))
            if math.isfinite(s.motor_deg):
                sensor.append(s.pos)
                crank.append(s.motor_deg / motor["ratio"])
    check = {}
    if len(sensor) > 10 and np.ptp(crank) > 10:
        slope, _ = np.polyfit(crank, sensor, 1)
        check["sensor_deg_per_crank_deg"] = float(slope)
    return pts, check


@dataclass
class StaticCurve:
    theta: np.ndarray     # bin centres, rad
    torque: np.ndarray    # static load (mean of rising and falling)
    friction: np.ndarray  # half their difference
    loaded: np.ndarray    # bool per bin


def static_curve(points: list[Point], bin_deg: float = 3.0) -> StaticCurve:
    """Bin by angle; keep bins crossed both ways, per payload."""
    th, tq, fr, ld = [], [], [], []
    for loaded in (False, True):
        sel = [p for p in points if p.loaded == loaded]
        if not sel:
            continue
        edges = np.arange(min(p.theta for p in sel), max(p.theta for p in sel) + math.radians(bin_deg),
                          math.radians(bin_deg))
        for lo, hi in zip(edges, edges[1:]):
            up = [p.torque for p in sel if lo <= p.theta < hi and p.direction > 0]
            down = [p.torque for p in sel if lo <= p.theta < hi and p.direction < 0]
            if up and down:
                u, d = float(np.median(up)), float(np.median(down))
                th.append((lo + hi) / 2); tq.append((u + d) / 2); fr.append((u - d) / 2); ld.append(loaded)
    return StaticCurve(np.array(th), np.array(tq), np.array(fr), np.array(ld, bool))


def load_installed(path: Path, lift: bd.Lift) -> tuple[dict, list]:
    """(band preset, [(link_a, xy_a, link_b, xy_b, wraps, per_side)]) from installed_bands.json."""
    spec = json.loads(path.read_text())
    groups = []
    for g in spec["groups"]:
        a, b = g["a"], g["b"]
        groups.append((a["bar"], bd.post_on_bar(lift, a["bar"], a["along_in"], a.get("across_in", 0.0)),
                       b["bar"], bd.post_on_bar(lift, b["bar"], b["along_in"], b.get("across_in", 0.0)),
                       int(g["wraps"]), int(g["per_side"])))
    return bd.BANDS[spec.get("band", "64")], groups


def one_band_torques(lift: bd.Lift, theta, band: dict, groups: list) -> list[np.ndarray]:
    """Per installed group: the torque of ONE band per side (preset band constants)."""
    return [bd.line_torque(lift, theta, la, xa, lb, xb, w, band)[0] for la, xa, lb, xb, w, _ in groups]


@dataclass
class Fit:
    gravity_scale: float   # a
    band_scale: float      # b: measured band strength / preset
    offset: float          # c, in*lb
    rms: float             # residual, in*lb
    n: int


def fit(curve: StaticCurve, lift: bd.Lift, band: dict, groups: list, fit_gravity: bool = False) -> Fit:
    """Least squares of the static curve on the model (see the module docstring)."""
    g = np.where(curve.loaded, lift.gravity_torque(curve.theta, 1.0), lift.gravity_torque(curve.theta, 0.0))
    installed = sum(n * t for (*_, n), t in zip(groups, one_band_torques(lift, curve.theta, band, groups))) \
        if groups else np.zeros_like(curve.theta)
    cols, y = [], curve.torque.copy()
    if fit_gravity:
        cols.append(g)
    else:
        y = y - g
    has_bands = np.any(np.abs(installed) > 1e-9)
    if has_bands:
        cols.append(installed)
    cols.append(np.ones_like(y))
    A = np.stack(cols, 1)
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    k = 0
    a = coef[k] if fit_gravity else 1.0
    k += fit_gravity
    b = coef[k] if has_bands else 1.0
    k += has_bands
    c = coef[k]
    resid = y - A @ coef
    return Fit(float(a), float(b), float(c), float(np.sqrt(np.mean(resid**2))), len(y))


def recommend(lift: bd.Lift, band: dict, groups: list, f: Fit, friction: float,
              max_per_side: int = 10, K: int = 61) -> list[dict]:
    """Every count per installed group (0..max_per_side each), scored like the optimizer
    (0.6 RMS + 0.4 max at the design payload, relative to unbanded gravity), best first."""
    theta = np.linspace(lift.theta0, lift.theta_up, K)
    frac = lift.model["design_payload_fraction"]
    g = {p: f.gravity_scale * lift.gravity_torque(theta, p) + f.offset for p in (0.0, frac, 1.0)}
    ones = [f.band_scale * t for t in one_band_torques(lift, theta, band, groups)]
    scale = np.sqrt(np.mean((f.gravity_scale * lift.gravity_torque(theta, frac))**2))
    out = []
    for counts in itertools.product(range(max_per_side + 1), repeat=len(groups)):
        tb = sum(n * t for n, t in zip(counts, ones)) if groups else 0.0
        design = g[frac] + tb
        cost = (0.6 * np.sqrt(np.mean(design**2)) + 0.4 * np.max(np.abs(design))) / scale
        worst = {name: float(lift.motor_fraction(np.abs(g[p] + tb) + abs(friction)).max())
                 for name, p in (("empty", 0.0), ("loaded", 1.0))}
        out.append(dict(counts=counts, cost=float(cost), empty=worst["empty"], loaded=worst["loaded"],
                        bottom=float((g[1.0] + tb)[0]), top=float((g[1.0] + tb)[-1])))
    out.sort(key=lambda r: r["cost"])
    return out


def resolve(name: str) -> Path:
    p = Path(name)
    return p if p.exists() else LOG_DIR / name


def plot(path: Path, curve: StaticCurve, points, lift, band, groups, f: Fit, best: dict):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    theta = np.linspace(lift.theta0, lift.theta_up, 121)
    deg = np.degrees(theta)
    ones = [f.band_scale * t for t in one_band_torques(lift, theta, band, groups)]
    now = sum(n * t for (*_, n), t in zip(groups, ones)) if groups else 0.0
    rec = sum(n * t for n, t in zip(best["counts"], ones)) if groups else 0.0
    fig, ax = plt.subplots(figsize=(10, 5.5))
    for loaded, col, label in ((False, "#0090c8", "empty"), (True, "#8b45f0", "carrying a piece")):
        sel = curve.loaded == loaded
        if not sel.any():
            continue
        g = f.gravity_scale * lift.gravity_torque(theta, 1.0 if loaded else 0.0) + f.offset
        ax.errorbar(np.degrees(curve.theta[sel]), curve.torque[sel], yerr=np.abs(curve.friction[sel]),
                    fmt="o", ms=3, color=col, alpha=0.7, label=f"measured static load, {label} (bars: friction)")
        ax.plot(deg, g + now, color=col, lw=1.5, label=f"fitted model, installed bands, {label}")
        ax.plot(deg, g + rec, color=col, lw=2.5, ls="--", label=f"recommended {best['counts']} per side, {label}")
    stall = lift.model["motor"]["stall_torque_nm"] * bd.INLB_PER_NM * lift.model["motor"]["ratio"]
    for s in (1, -1):
        ax.axhline(s * stall, color="r", lw=0.8, ls=":")
    ax.axhline(0, color="grey", lw=0.5)
    ax.set_xlabel("stage-1 angle theta (deg)")
    ax.set_ylabel("torque at the lift (in*lb), + = motor lifts")
    ax.set_title(f"Lift banding from logs: bands {f.band_scale:.2f}x the {band['label']} preset, "
                 f"friction ~{np.median(np.abs(curve.friction)):.1f} in*lb (red: stall)")
    ax.legend(fontsize=7)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=130)
    return path


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("logs", nargs="+", help="log files or names in tests/logs/")
    ap.add_argument("--model", default=str(HERE / "lift_model.json"))
    ap.add_argument("--installed", default=str(HERE / "installed_bands.json"))
    ap.add_argument("--payload", choices=("empty", "loaded"), help="override the CLAWCTL piece detection")
    ap.add_argument("--theta-offset", type=float, default=0.0,
                    help="deg added to the sensor angle (if the bottom is not the CAD down pose)")
    ap.add_argument("--bin", type=float, default=3.0, help="angle bin, deg")
    ap.add_argument("--fit-gravity", action="store_true", help="also fit a gravity scale")
    ap.add_argument("--max-per-side", type=int, default=10)
    ap.add_argument("--relayout", action="store_true", help="also search new post layouts with the calibrated band")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--out", default=str(REPO / "tests" / "output" / "lift_banding"))
    a = ap.parse_args(argv)

    lift = bd.Lift(json.loads(Path(a.model).read_text()))
    band, groups = load_installed(Path(a.installed), lift)
    points, checks = [], []
    for name in a.logs:
        log = liftctl.parse_lift_log(resolve(name))
        if log.robot != "robot4":
            print(f"{name}: robot '{log.robot}', not robot4; skipped")
            continue
        pts, check = sweep_points(log, lift, a.payload, a.theta_offset)
        print(f"{name}: {len(liftctl.sweeps(log.lift))} sweep(s), {len(pts)} moving samples "
              f"({sum(p.loaded for p in pts)} carrying a piece)")
        points += pts
        if check:
            checks.append(check["sensor_deg_per_crank_deg"])
    if not points:
        print("No sweep samples. Press UP in driver control (Lift::sweep), on firmware that logs "
              "LIFTCTL measMv/rpm, and import that log.")
        return 1
    if checks:
        print(f"Rotation sensor: {np.mean(checks):.3f} deg per crank degree (the model assumes 1.000; "
              "far off means the sensor is not where the model puts it)")
    curve = static_curve(points, a.bin)
    if len(curve.theta) < 5:
        print(f"Only {len(curve.theta)} angle bins were crossed both ways; sweep the full travel.")
        return 1
    friction = float(np.median(np.abs(curve.friction)))
    f = fit(curve, lift, band, groups, a.fit_gravity)
    est = [p.torque_nm_motor for p in points if math.isfinite(p.torque_nm_motor)]
    print(f"\nStatic load over {f.n} bins, friction ~{friction:.1f} in*lb at the lift "
          f"({100 * float(lift.motor_fraction(friction)):.0f}% of stall)")
    print(f"Fit: bands {f.band_scale:.2f} x the {band['label']} preset, gravity {f.gravity_scale:.2f} x CAD"
          f"{'' if a.fit_gravity else ' (fixed)'}, offset {f.offset:+.1f} in*lb, residual RMS {f.rms:.1f} in*lb")
    if est:
        model_nm = np.abs([p.torque for p in points]) / (bd.INLB_PER_NM * lift.model["motor"]["ratio"])
        print(f"Motor's own torque estimate vs the voltage model: median |estimate| {np.median(np.abs(est)):.2f} Nm, "
              f"model {np.median(model_nm):.2f} Nm")
    if f.band_scale < 0.2 or f.band_scale > 5:
        print("WARNING: the band scale is far from 1. Check installed_bands.json against the robot "
              "(count, wraps, holes) before trusting the recommendation.")

    rec = recommend(lift, band, groups, f, friction, a.max_per_side)
    now = tuple(n for *_, n in groups)
    current = next(r for r in rec if r["counts"] == now) if groups else None
    print(f"\nBands per side on the installed posts (worst case includes friction):")
    print(f"  {'per side':>10}  {'cost':>6}  {'empty':>6}  {'loaded':>7}  bottom/top loaded (in*lb)")
    shown = rec[:5] + ([current] if current and current not in rec[:5] else [])
    for r in shown:
        tag = "  <- installed" if r["counts"] == now else ""
        print(f"  {str(r['counts']):>10}  {r['cost']:6.3f}  {100 * r['empty']:5.0f}%  {100 * r['loaded']:6.0f}%  "
              f"{r['bottom']:+.1f} / {r['top']:+.1f}{tag}")
    best = rec[0]
    print(f"Recommended: {best['counts']} per side (installed {now}).")
    if any(c >= a.max_per_side for c in best["counts"]):
        print(f"  That is the --max-per-side limit ({a.max_per_side}): more may be better still. Raise it, "
              "or, if that many bands will not fit, try --relayout for posts with more leverage.")

    if a.relayout:
        cal = dict(band, k=band["k"] * f.band_scale, label=band["label"] + " (calibrated)")
        bd.BANDS["calibrated"] = cal
        model = json.loads(Path(a.model).read_text())
        for body in model["bodies"]:
            body["mass_lb"] *= f.gravity_scale
        model["payload_lb"] *= f.gravity_scale
        opt = bd.Optimizer(bd.Lift(model), band="calibrated", max_per_side=a.max_per_side)
        lines = opt.all_lines()
        singles, single_cost = opt.best_single(lines, top=3)
        pairs = opt.best_pairs(lines, single_cost, top=3)
        print("\n== Full re-layout with the calibrated band (2D interference check only; see README) ==")
        for title, res in (("One band group", singles[:3]), ("Two band groups", pairs[:3])):
            print(f"-- {title}")
            for c, layout in res:
                s = opt.summary(layout)
                print(f"cost {c:.3f}: loaded max {100 * s['loaded']['max_motor']:.0f}% stall, "
                      f"empty {100 * s['empty']['max_motor']:.0f}%")
                print(opt.describe(layout))
    if a.plot:
        p = plot(Path(a.out) / "from_logs.png", curve, points, lift, band, groups, f, best)
        print(f"\nplot: {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
