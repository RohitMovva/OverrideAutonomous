"""Lens (intrinsic) calibration from a recording or snapshots of a ChArUco board.

Wave the printed board under the camera for ~30-60 s while recording (capture.cmd
--lens <name> --label calib). Cover the whole frame, especially the corners and edges,
tilt the board up to ~45 degrees, and keep it within the focus range (0.5 m and beyond
for the planned focus). Then, in WSL:

    tests/.venv/bin/python camera/calibrate.py <recording folder | video | snapshot folder> \\
        --board poster [--square-in 2.003] [--lens wide120] [--model rational]

Writes camera/calibration/<lens>.yaml (camera matrix, distortion, error, coverage) and a
report PNG next to the input. Re-run for each lens; the mount does not affect this.

Models: `rational` (default, 8 coefficients) handles the wide lenses; `standard`
(5 coefficients) suits the low-distortion LN069 and stock lens; `fisheye` is the
equidistant model, worth trying if `rational` leaves the frame corners poorly fitted.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml

CAMERA_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(CAMERA_DIR))
import printables  # noqa: E402

CAL_DIR = CAMERA_DIR / "calibration"
#: Corners a view needs to be used (an edge-on or mostly hidden board is noise).
MIN_CORNERS = 12
#: Coverage grid over the image for view selection and the report.
GRID = (16, 10)
#: A view whose RMS error is this many times the median is dropped and the fit re-run.
OUTLIER_FACTOR = 3.0


@dataclass
class View:
    source: str              # frame index or file name
    corners: np.ndarray      # (N, 1, 2) image points
    ids: np.ndarray          # (N, 1) ChArUco corner ids


def board_for(name: str, square_in: float | None):
    layout = printables.load_layout()
    spec = dict(layout["charuco_boards"][name])
    if square_in is not None:
        # keep the printed marker/square ratio, scale both to the measured square
        spec["marker_in"] = float(spec["marker_in"]) * square_in / float(spec["square_in"])
        spec["square_in"] = square_in
    layout["charuco_boards"][name] = spec
    return printables.charuco_board(layout, name), spec


def iter_frames(path: Path, every: int):
    """(label, grey image) from a recording folder, a video file or a folder of images."""
    if path.is_dir() and (path / "video.mkv").exists():
        path = path / "video.mkv"
    if path.is_dir():
        for p in sorted(path.iterdir()):
            if p.suffix.lower() in (".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"):
                img = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
                if img is not None:
                    yield p.name, img
        return
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise SystemExit(f"cannot open {path}")
    i = 0
    while True:
        ok = cap.grab()
        if not ok:
            break
        if i % every == 0:
            ok, frame = cap.retrieve()
            if ok:
                yield str(i), frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        i += 1


def detect_views(frames, board) -> tuple[list[View], tuple[int, int]]:
    detector = cv2.aruco.CharucoDetector(board)
    views, size = [], None
    for label, img in frames:
        size = (img.shape[1], img.shape[0])
        corners, ids, _, _ = detector.detectBoard(img)
        if ids is not None and len(ids) >= MIN_CORNERS:
            views.append(View(label, corners, ids))
    if size is None:
        raise SystemExit("no frames read")
    return views, size


def cells(view: View, size) -> set[tuple[int, int]]:
    pts = view.corners.reshape(-1, 2)
    gx = np.clip((pts[:, 0] / size[0] * GRID[0]).astype(int), 0, GRID[0] - 1)
    gy = np.clip((pts[:, 1] / size[1] * GRID[1]).astype(int), 0, GRID[1] - 1)
    return set(zip(gx.tolist(), gy.tolist()))


def select_views(views: list[View], size, max_views: int) -> list[View]:
    """Greedy: each pick adds the most not-yet-covered grid cells; ties go to more corners.
    Once coverage stops growing, fill with the views covering the most cells overall."""
    remaining = list(range(len(views)))
    view_cells = [cells(v, size) for v in views]
    covered: set = set()
    chosen: list[int] = []
    while remaining and len(chosen) < max_views:
        best = max(remaining, key=lambda i: (len(view_cells[i] - covered), len(views[i].ids)))
        if not view_cells[best] - covered:
            break
        chosen.append(best)
        covered |= view_cells[best]
        remaining.remove(best)
    # Spread the fill evenly through the recording rather than taking the largest views,
    # so the extra views bring different tilts as well as more corners.
    if remaining and len(chosen) < max_views:
        step = max(1, len(remaining) // (max_views - len(chosen)))
        chosen += remaining[::step][: max_views - len(chosen)]
    return [views[i] for i in sorted(chosen)]


def calibrate(views: list[View], board, size, model: str) -> dict:
    obj, img = [], []
    for v in views:
        o, i = board.matchImagePoints(v.corners, v.ids)
        obj.append(o.astype(np.float32))
        img.append(i.astype(np.float32))
    if model == "fisheye":
        K = np.zeros((3, 3))
        D = np.zeros((4, 1))
        flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
        rms, K, D, rvecs, tvecs = cv2.fisheye.calibrate(
            [o.reshape(-1, 1, 3).astype(np.float64) for o in obj],
            [i.reshape(-1, 1, 2).astype(np.float64) for i in img], size, K, D, flags=flags,
            criteria=(cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-9))
    else:
        flags = cv2.CALIB_RATIONAL_MODEL if model == "rational" else 0
        rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj, img, size, None, None, flags=flags)
    per_view = []
    for o, i, r, t in zip(obj, img, rvecs, tvecs):
        if model == "fisheye":
            proj, _ = cv2.fisheye.projectPoints(o.reshape(-1, 1, 3).astype(np.float64), r, t, K, D)
        else:
            proj, _ = cv2.projectPoints(o, r, t, K, D)
        per_view.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, axis=1)))))
    return {"rms": float(rms), "K": K, "D": D.reshape(-1), "per_view": per_view, "rvecs": rvecs, "tvecs": tvecs}


def calibrate_robust(views: list[View], board, size, model: str) -> tuple[dict, list[View]]:
    result = calibrate(views, board, size, model)
    med = float(np.median(result["per_view"]))
    keep = [v for v, e in zip(views, result["per_view"]) if e <= OUTLIER_FACTOR * max(med, 0.05)]
    if len(keep) < len(views) and len(keep) >= 8:
        result = calibrate(keep, board, size, model)
        views = keep
    return result, views


def coverage(views: list[View], size) -> np.ndarray:
    grid = np.zeros((GRID[1], GRID[0]), int)
    for v in views:
        for gx, gy in cells(v, size):
            grid[gy, gx] += 1
    return grid


def fov_deg(K: np.ndarray, D: np.ndarray, size, model: str) -> tuple[float, float]:
    """Horizontal / vertical field of view through the image-edge midpoints."""
    w, h = size
    pts = np.array([[[0, h / 2]], [[w - 1, h / 2]], [[w / 2, 0]], [[w / 2, h - 1]]], np.float64)
    und = cv2.fisheye.undistortPoints(pts, K, D) if model == "fisheye" else cv2.undistortPoints(pts, K, D)
    x = und.reshape(-1, 2)
    hfov = np.degrees(np.arctan(abs(x[0, 0])) + np.arctan(abs(x[1, 0])))
    vfov = np.degrees(np.arctan(abs(x[2, 1])) + np.arctan(abs(x[3, 1])))
    return float(hfov), float(vfov)


def write_report(path: Path, grid: np.ndarray, result: dict, size, title: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 4.2), gridspec_kw={"width_ratios": [1.6, 1]})
    im = a.imshow(grid, cmap="Blues", extent=(0, size[0], size[1], 0), vmin=0)
    a.set_title("views touching each part of the frame (0 = not calibrated there)")
    for (gy, gx), n in np.ndenumerate(grid):
        a.text((gx + 0.5) * size[0] / GRID[0], (gy + 0.5) * size[1] / GRID[1], str(n), ha="center", va="center",
               fontsize=7, color="black" if n < grid.max() * 0.6 else "white")
    fig.colorbar(im, ax=a, fraction=0.03)
    b.bar(range(len(result["per_view"])), result["per_view"], color="#0090c8")
    b.axhline(result["rms"], color="#8b45f0", lw=1, label=f"overall RMS {result['rms']:.3f} px")
    b.set_xlabel("view")
    b.set_ylabel("RMS reprojection error (px)")
    b.legend()
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def verdict(rms: float, cov_frac: float, edge_frac: float) -> list[str]:
    notes = []
    notes.append(("GOOD" if rms < 0.5 else "OK" if rms < 1.0 else "POOR") + f": RMS {rms:.3f} px "
                 "(< 0.5 good; > 1 means blur, a non-flat board or the wrong model)")
    notes.append(("GOOD" if cov_frac >= 0.9 else "THIN") + f": {cov_frac:.0%} of the frame has board corners")
    notes.append(("GOOD" if edge_frac >= 0.8 else "THIN") + f": {edge_frac:.0%} of the frame border cells covered "
                 "(the field walls are at the image edges; record more with the board in the corners)")
    return notes


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input", type=Path, help="recording folder, video file or folder of snapshots")
    ap.add_argument("--board", default="poster", help="board name in field_layout.yaml (letter, poster)")
    ap.add_argument("--square-in", type=float, default=None, help="measured square size, inches")
    ap.add_argument("--lens", default=None, help="lens label (default: from the recording's meta.json)")
    ap.add_argument("--model", choices=("rational", "standard", "fisheye"), default="rational")
    ap.add_argument("--every", type=int, default=5, help="use every Nth video frame")
    ap.add_argument("--max-views", type=int, default=60)
    ap.add_argument("--out", type=Path, default=None, help="calibration YAML (default camera/calibration/<lens>.yaml)")
    args = ap.parse_args(argv)

    meta_path = (args.input if args.input.is_dir() else args.input.parent) / "meta.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    lens = args.lens or meta.get("settings", {}).get("lens") or "unknown"

    board, spec = board_for(args.board, args.square_in)
    views, size = detect_views(iter_frames(args.input, args.every), board)
    print(f"{len(views)} usable views at {size[0]}x{size[1]}")
    if len(views) < 10:
        raise SystemExit("fewer than 10 usable board views: record more, closer, and keep the board in focus")
    chosen = select_views(views, size, args.max_views)
    result, used = calibrate_robust(chosen, board, size, args.model)
    grid = coverage(used, size)
    cov_frac = float((grid > 0).mean())
    border = np.concatenate([grid[0], grid[-1], grid[1:-1, 0], grid[1:-1, -1]])
    edge_frac = float((border > 0).mean())
    hfov, vfov = fov_deg(result["K"], result["D"], size, args.model)

    out = args.out or CAL_DIR / f"{lens}.yaml"
    out.parent.mkdir(parents=True, exist_ok=True)
    doc = {
        "lens": lens,
        "model": args.model,
        "image_size": list(size),
        "camera_matrix": np.round(result["K"], 6).tolist(),
        "distortion": np.round(result["D"], 9).tolist(),
        "rms_px": round(result["rms"], 4),
        "views_used": len(used),
        "frame_coverage": round(cov_frac, 3),
        "border_coverage": round(edge_frac, 3),
        "fov_deg": {"horizontal": round(hfov, 1), "vertical": round(vfov, 1)},
        "board": {"name": args.board, "square_in": spec["square_in"], "marker_in": spec["marker_in"]},
        "source": str(args.input),
        "made": dt.datetime.now().isoformat(timespec="seconds"),
    }
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    report = (args.input if args.input.is_dir() else args.input.parent) / f"calibration_{lens}.png"
    write_report(report, grid, result, size, f"{lens} ({args.model}), {len(used)} views")

    K = result["K"]
    print(f"fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  cy {K[1, 2]:.1f}  "
          f"FOV {hfov:.1f} x {vfov:.1f} deg")
    for line in verdict(result["rms"], cov_frac, edge_frac):
        print(line)
    print(f"wrote {out}\nreport {report}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
