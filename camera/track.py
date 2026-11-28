"""Overhead-camera tracker: robot position and heading in field inches from a recording.

    tests/.venv/bin/python camera/track.py <survey folder> --survey [--report]
    tests/.venv/bin/python camera/track.py <recording folder> --pose-from <survey folder>
        [--calib camera/calibration/<lens>.yaml] [--every 1] [--report]

Writes into the recording folder:
    track.csv    frame, t_ns, t_unix, x_in, y_in, theta_rad, tags, side_ratio  (LOG frame)
    track.json   camera pose over the field, floor-tag fit, detection rate, stillness jitter
    track.png    (--report) field map, camera footprint, track, detection and jitter panels
    camera_pose.json   (--survey) the camera pose, for --pose-from

Frames. `field_layout.yaml` is in the planner frame (inches, origin at the field centre,
+x right, +y DOWN the screen); internally z points down into the floor so the frame is
right-handed and the camera sits at negative z. Outputs are in the robot LOG frame
(+y UP the screen, theta counter-clockwise from +x; see log_viewer/widgets/field_view.py),
so a track overlays a run's Pose lines directly.

Method. Floor tags (on boards laid on the tiles, face at the layout's height_in) fix
the camera pose: median corners over sampled frames, a PnP fit on the tag centres, then
each tag's quarter-turn (a tag laid down rotated is found and reported) and a fit on
every corner. The tags are down only for a short survey recording at the start of a
session (--survey writes camera_pose.json); runs reuse it (--pose-from), so the field
is clear while the robot drives. Without --pose-from a recording must show 4+ floor tags.
Robot tags are then located by casting each detected corner's ray onto the plane at the
tag's measured height, so the result does not depend on the tag size at all; the size on
that plane is kept as a check on the height. Sub-pixel corners sit slightly inside the
black square (synthetic test: side ratio 0.992, height estimate 0.46 in low), which
leaves the centre alone but makes the size check good only for height errors of ~1 in+.
With both robot tags seen, heading comes from the line between them (a long baseline).
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml

CAMERA_DIR = Path(__file__).resolve().parent
LAYOUT_PATH = CAMERA_DIR / "field_layout.yaml"
APRILTAG_DICT = cv2.aruco.DICT_APRILTAG_36h11

#: Frames sampled (spread over the recording) to fix the camera pose from the floor tags.
POSE_SAMPLES = 60
#: A floor tag whose fitted corners land further than this from where the layout says is
#: dropped from the camera fit and reported (mis-taped, wrong id, or moved).
FLOOR_OUTLIER_IN = 1.5
#: Stillness for the jitter statistic: frames within this distance and turn of a stretch's
#: first frame, for at least STILL_WINDOW_S (the tracker's own noise is ~0.02 in).
STILL_RADIUS_IN = 0.3
STILL_TURN_DEG = 1.0
STILL_WINDOW_S = 0.5
#: Field tile side, inches (VexAutonomousPlanner utilities/field_scale.py, measured 2026-10-09).
TILE_IN = 23.6875


# ---------------------------------------------------------------- calibration and layout

@dataclass
class Calibration:
    K: np.ndarray
    D: np.ndarray
    model: str
    size: tuple[int, int]

    @classmethod
    def load(cls, path: Path) -> "Calibration":
        doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        return cls(np.array(doc["camera_matrix"], float), np.array(doc["distortion"], float),
                   doc.get("model", "standard"), tuple(doc["image_size"]))

    def normalise(self, px: np.ndarray) -> np.ndarray:
        """Pixel points (N, 2) -> ideal normalised image coordinates (N, 2)."""
        pts = np.asarray(px, np.float64).reshape(-1, 1, 2)
        crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-10)
        if self.model == "fisheye":
            out = cv2.fisheye.undistortPoints(pts, self.K, self.D, criteria=crit)
        else:
            out = cv2.undistortPoints(pts, self.K, self.D, None, None, None, crit)
        return out.reshape(-1, 2)

    @property
    def focal(self) -> float:
        return float(self.K[0, 0])


@dataclass
class RobotTag:
    id: int
    offset: np.ndarray     # tag centre in the robot frame: (forward, left), inches
    height: float          # tag face above the field tiles, inches
    yaw: float             # radians: robot forward = tag "up" turned counter-clockwise by this


@dataclass
class Layout:
    floor: dict[int, tuple[float, float]]   # id -> centre (planner frame)
    floor_size: float
    robot: dict[int, RobotTag]
    robot_size: float
    floor_height: dict[int, float] = field(default_factory=dict)   # id -> tag face above the tiles, in

    def floor_z(self, tag_id: int) -> float:
        """Planner z of a floor tag's face (z points down, so above the tiles is negative)."""
        return -self.floor_height.get(tag_id, 0.0)

    @classmethod
    def load(cls, path: Path = LAYOUT_PATH, robot_height: float | None = None) -> "Layout":
        doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        fl, rb = doc["floor_tags"], doc["robot_tags"]
        robot = {}
        for t in rb["tags"]:
            h = t.get("height_in") if robot_height is None else robot_height
            if h is None:
                raise SystemExit(f"robot tag {t['id']}: height_in is not set in {path} (or pass --robot-height)")
            off = t.get("offset_in") or [0.0, 0.0]
            robot[t["id"]] = RobotTag(t["id"], np.array(off, float), float(h), math.radians(t.get("yaw_deg", 0.0)))
        base_h = float(fl.get("height_in") or 0.0)
        return cls({t["id"]: (float(t["x_in"]), float(t["y_in"])) for t in fl["tags"]},
                   float(fl.get("measured_size_in") or fl["size_in"]), robot,
                   float(rb.get("measured_size_in") or rb["size_in"]),
                   {t["id"]: float(t.get("height_in", base_h)) for t in fl["tags"]})


#: Corner offsets of a tag laid "page top toward planner-up", in OpenCV's corner order
#: (top-left, top-right, bottom-right, bottom-left of the tag image), planner frame.
UNIT_CORNERS = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float) / 2


def floor_corners(centre, size: float, quarter_turns: int = 0, z: float = 0.0) -> np.ndarray:
    """Planner-frame corners (4, 3) of a floor tag whose face is at planner z;
    quarter_turns rolls the corner order to match a tag laid down rotated by that many
    quarter turns."""
    c = np.asarray(centre, float) + size * np.roll(UNIT_CORNERS, -quarter_turns, axis=0)
    return np.column_stack([c, np.full(4, z)])


# ---------------------------------------------------------------- detection

def make_detector() -> cv2.aruco.ArucoDetector:
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.cornerRefinementWinSize = 4
    p.cornerRefinementMaxIterations = 50
    p.cornerRefinementMinAccuracy = 0.01
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(APRILTAG_DICT), p)


def detect(detector, grey: np.ndarray) -> dict[int, np.ndarray]:
    corners, ids, _ = detector.detectMarkers(grey)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2).astype(np.float64) for i, c in zip(ids.ravel(), corners)}


# ---------------------------------------------------------------- camera pose from the floor

@dataclass
class CameraPose:
    R: np.ndarray            # planner frame -> camera
    t: np.ndarray
    tag_turns: dict[int, int]
    tag_error_in: dict[int, float]   # mean corner error on the floor, per tag used
    rejected: dict[int, float]       # tags dropped as outliers, with their error
    rms_px: float

    def to_json(self) -> dict:
        return {"R": self.R.tolist(), "t": np.asarray(self.t).ravel().tolist(),
                "tag_turns": {str(k): v for k, v in self.tag_turns.items()},
                "tag_error_in": {str(k): v for k, v in self.tag_error_in.items()},
                "rejected": {str(k): v for k, v in self.rejected.items()}, "rms_px": self.rms_px}

    @classmethod
    def from_json(cls, d: dict) -> "CameraPose":
        return cls(np.array(d["R"], float), np.array(d["t"], float),
                   {int(k): int(v) for k, v in d["tag_turns"].items()},
                   {int(k): float(v) for k, v in d["tag_error_in"].items()},
                   {int(k): float(v) for k, v in d["rejected"].items()}, float(d["rms_px"]))

    @property
    def centre(self) -> np.ndarray:
        return (-self.R.T @ self.t).ravel()

    def rays(self, norm: np.ndarray) -> np.ndarray:
        """Normalised image points (N, 2) -> ray directions in the planner frame (N, 3)."""
        d = np.column_stack([norm, np.ones(len(norm))])
        return d @ self.R  # (R^T d^T)^T

    def to_plane(self, norm: np.ndarray, z: float) -> np.ndarray:
        """Intersect rays with the horizontal plane at planner z (floor 0, above it negative)."""
        d = self.rays(norm)
        c = self.centre
        s = (z - c[2]) / d[:, 2]
        return (c + d * s[:, None])[:, :2]


def _pnp(obj: np.ndarray, img: np.ndarray, rvec=None, tvec=None):
    I3 = np.eye(3)
    if rvec is None:
        ok, rvec, tvec = cv2.solvePnP(obj, img, I3, None, flags=cv2.SOLVEPNP_SQPNP)
    else:
        ok, rvec, tvec = cv2.solvePnP(obj, img, I3, None, rvec, tvec, True, cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("PnP failed")
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, I3, None, rvec, tvec)
    return rvec, tvec


def solve_camera(floor_norm: dict[int, np.ndarray], layout: Layout, focal: float) -> CameraPose:
    """floor_norm: id -> normalised corners (4, 2) (already a median over frames)."""
    ids = [i for i in floor_norm if i in layout.floor]
    if len(ids) < 4:
        raise SystemExit(f"only {len(ids)} floor tags seen ({sorted(ids)}); the camera pose needs 4+ "
                         "spread across the view (a run with the tags picked up needs --pose-from <survey>)")
    # 1. centres only (independent of how each tag was rotated when laid down)
    obj = np.array([[*layout.floor[i], layout.floor_z(i)] for i in ids])
    img = np.array([floor_norm[i].mean(axis=0) for i in ids])
    rvec, tvec = _pnp(obj, img)
    # 2. each tag's quarter turn
    turns = {}
    for i in ids:
        errs = []
        for q in range(4):
            proj, _ = cv2.projectPoints(floor_corners(layout.floor[i], layout.floor_size, q, layout.floor_z(i)),
                                        rvec, tvec, np.eye(3), None)
            errs.append(np.linalg.norm(proj.reshape(4, 2) - floor_norm[i], axis=1).mean())
        turns[i] = int(np.argmin(errs))
    # 3. every corner, dropping tags that do not fit
    used, rejected = list(ids), {}
    while True:
        obj = np.vstack([floor_corners(layout.floor[i], layout.floor_size, turns[i], layout.floor_z(i))
                         for i in used])
        img = np.vstack([floor_norm[i] for i in used])
        rvec, tvec = _pnp(obj, img, rvec, tvec)
        pose = CameraPose(cv2.Rodrigues(rvec)[0], tvec.ravel(), turns, {}, rejected, 0.0)
        errs = {}
        for i in used:
            on_floor = pose.to_plane(floor_norm[i], layout.floor_z(i))
            expect = floor_corners(layout.floor[i], layout.floor_size, turns[i])[:, :2]
            errs[i] = float(np.linalg.norm(on_floor - expect, axis=1).mean())
        worst = max(errs, key=errs.get)
        if errs[worst] <= FLOOR_OUTLIER_IN or len(used) <= 4:
            break
        rejected[worst] = errs[worst]
        used.remove(worst)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, np.eye(3), None)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1)))) * focal
    return CameraPose(pose.R, pose.t, {i: turns[i] for i in ids}, errs, rejected, rms)


def footprint(pose: CameraPose, cal: Calibration, z: float, n: int = 40) -> np.ndarray:
    """The image border cast onto the plane at planner z, as a polygon (planner frame)."""
    w, h = cal.size
    edge = np.concatenate([
        np.column_stack([np.linspace(0, w - 1, n), np.zeros(n)]),
        np.column_stack([np.full(n, w - 1), np.linspace(0, h - 1, n)]),
        np.column_stack([np.linspace(w - 1, 0, n), np.full(n, h - 1)]),
        np.column_stack([np.zeros(n), np.linspace(h - 1, 0, n)]),
    ])
    return pose.to_plane(cal.normalise(edge), z)


# ---------------------------------------------------------------- robot pose

def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


@dataclass
class TagFix:
    id: int
    centre: np.ndarray   # log frame
    up: float            # direction of the tag's "up" edge, log frame (rad)
    side: float          # mean side length on the tag plane (in)


def locate_tag(pose: CameraPose, norm: np.ndarray, tag: RobotTag) -> TagFix:
    q = pose.to_plane(norm, -tag.height)              # planner frame, (4, 2)
    q[:, 1] = -q[:, 1]                                # -> log frame (y up)
    up_vec = (q[0] + q[1]) / 2 - (q[3] + q[2]) / 2    # bottom edge -> top edge
    side = float(np.mean(np.linalg.norm(q - np.roll(q, -1, axis=0), axis=1)))
    return TagFix(tag.id, q.mean(axis=0), math.atan2(up_vec[1], up_vec[0]), side)


def robot_pose(fixes: list[TagFix], layout: Layout) -> tuple[float, float, float]:
    tags = layout.robot
    if len(fixes) >= 2:
        a, b = fixes[0], fixes[1]
        base_robot = tags[b.id].offset - tags[a.id].offset
        if np.linalg.norm(base_robot) > 4.0:
            base_field = b.centre - a.centre
            theta = wrap(math.atan2(base_field[1], base_field[0]) - math.atan2(base_robot[1], base_robot[0]))
        else:
            theta = math.atan2(sum(math.sin(f.up + tags[f.id].yaw) for f in fixes),
                               sum(math.cos(f.up + tags[f.id].yaw) for f in fixes))
    else:
        theta = wrap(fixes[0].up + tags[fixes[0].id].yaw)
    centres = [f.centre - rot(theta) @ tags[f.id].offset for f in fixes]
    x, y = np.mean(centres, axis=0)
    return float(x), float(y), float(theta)


# ---------------------------------------------------------------- recording I/O

def iter_video(path: Path, every: int = 1):
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise SystemExit(f"cannot open {path}")
    i = 0
    while True:
        if not cap.grab():
            break
        if i % every == 0:
            ok, frame = cap.retrieve()
            if ok:
                yield i, frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        i += 1


def frame_times(folder: Path) -> dict[int, tuple[int, float]]:
    p = folder / "frames.csv"
    if not p.exists():
        return {}
    with open(p, encoding="utf-8") as f:
        return {int(r["frame"]): (int(r["t_ns"]), float(r["t_unix"])) for r in csv.DictReader(f)}


# ---------------------------------------------------------------- the pipeline

@dataclass
class TrackResult:
    pose: CameraPose
    rows: list[dict] = field(default_factory=list)
    frames_seen: int = 0
    summary: dict = field(default_factory=dict)


def track_frames(frames, cal: Calibration, layout: Layout, pose: CameraPose | None = None,
                 times: dict | None = None, fps: float = 50.0) -> TrackResult:
    """frames: iterable of (index, grey), consumed once. Fixes the camera pose from the
    floor tags (unless given), then locates the robot in every frame."""
    detector = make_detector()
    detections = [(i, detect(detector, g)) for i, g in frames]
    if pose is None:
        pose = pose_from_detections(detections, cal, layout)
    times = times or {}
    res = TrackResult(pose, frames_seen=len(detections))
    for i, det in detections:
        fixes = [locate_tag(pose, cal.normalise(c), layout.robot[t]) for t, c in det.items() if t in layout.robot]
        t_ns, t_unix = times.get(i, (round(i * 1e9 / fps), float("nan")))
        if not fixes:
            continue
        x, y, th = robot_pose(fixes, layout)
        res.rows.append({"frame": i, "t_ns": t_ns, "t_unix": t_unix, "x_in": x, "y_in": y, "theta_rad": th,
                         "tags": "+".join(str(f.id) for f in fixes),
                         "side_ratio": float(np.mean([f.side for f in fixes])) / layout.robot_size})
    res.summary = summarise(res, cal, layout)
    return res


def pose_from_detections(detections, cal: Calibration, layout: Layout) -> CameraPose:
    step = max(1, len(detections) // POSE_SAMPLES)
    per_tag: dict[int, list[np.ndarray]] = {}
    for _, det in detections[::step]:
        for t, c in det.items():
            if t in layout.floor:
                per_tag.setdefault(t, []).append(c)
    median_norm = {t: cal.normalise(np.median(np.stack(cs), axis=0)) for t, cs in per_tag.items()}
    return solve_camera(median_norm, layout, cal.focal)


def still_segments(t: np.ndarray, x: np.ndarray, y: np.ndarray, th: np.ndarray) -> list[slice]:
    """Runs of frames that stay within STILL_RADIUS_IN and STILL_TURN_DEG of the run's
    first frame for at least STILL_WINDOW_S."""
    segs, i, n = [], 0, len(t)
    while i < n:
        j = i + 1
        while (j < n and math.hypot(x[j] - x[i], y[j] - y[i]) <= STILL_RADIUS_IN
               and abs(math.degrees(th[j] - th[i])) <= STILL_TURN_DEG):
            j += 1
        if t[j - 1] - t[i] >= STILL_WINDOW_S:
            segs.append(slice(i, j))
            i = j
        else:
            i += 1
    return segs


def still_jitter(rows: list[dict]) -> dict:
    """Standard deviation of x, y, theta about each still stretch's own mean, pooled."""
    if len(rows) < 10:
        return {"still_frames": 0}
    t = np.array([r["t_ns"] for r in rows]) / 1e9
    x = np.array([r["x_in"] for r in rows])
    y = np.array([r["y_in"] for r in rows])
    th = np.unwrap([r["theta_rad"] for r in rows])
    segs = still_segments(t, x, y, th)
    n = sum(sg.stop - sg.start for sg in segs)
    if n < 10:
        return {"still_frames": n}
    dx = np.concatenate([x[sg] - x[sg].mean() for sg in segs])
    dy = np.concatenate([y[sg] - y[sg].mean() for sg in segs])
    dth = np.concatenate([th[sg] - th[sg].mean() for sg in segs])
    return {"still_frames": n, "still_stretches": len(segs), "x_std_in": float(np.std(dx)),
            "y_std_in": float(np.std(dy)), "theta_std_deg": float(np.degrees(np.std(dth)))}


def summarise(res: TrackResult, cal: Calibration, layout: Layout) -> dict:
    p = res.pose
    c = p.centre
    axis = p.R.T @ np.array([0, 0, 1.0])  # optical axis in the planner frame
    ratios = [r["side_ratio"] for r in res.rows]
    out = {
        "camera": {
            "x_in": float(c[0]), "y_in_log": float(-c[1]), "height_above_floor_in": float(-c[2]),
            "tilt_from_vertical_deg": float(math.degrees(math.acos(min(1.0, abs(axis[2]))))),
            "floor_fit_rms_px": p.rms_px,
            "floor_tag_error_in": {str(k): round(v, 3) for k, v in p.tag_error_in.items()},
            "floor_tags_rejected": {str(k): round(v, 2) for k, v in p.rejected.items()},
            "floor_tags_rotated": {str(k): q * 90 for k, q in p.tag_turns.items() if q},
        },
        "frames": res.frames_seen,
        "robot_frames": len(res.rows),
        "robot_detection_rate": len(res.rows) / res.frames_seen if res.frames_seen else 0.0,
        "two_tag_frames": sum(1 for r in res.rows if "+" in r["tags"]),
        "jitter_when_still": still_jitter(res.rows),
    }
    if ratios:
        r = float(np.median(ratios))
        h_cam = -c[2]
        heights = {t.id: t.height for t in layout.robot.values()}
        h_assumed = float(np.mean(list(heights.values())))
        # apparent size scales with (camera height - assumed) / (camera height - true)
        out["tag_side_ratio_median"] = r
        out["tag_height_estimate_in"] = float(h_cam - (h_cam - h_assumed) / r)
        out["tag_height_in_layout"] = h_assumed
    return out


def write_outputs(res: TrackResult, folder: Path) -> None:
    with open(folder / "track.csv", "w", newline="\n", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["frame", "t_ns", "t_unix", "x_in", "y_in", "theta_rad", "tags",
                                          "side_ratio"], lineterminator="\n")
        w.writeheader()
        for r in res.rows:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) and k not in ("t_unix",) else
                            f"{v:.6f}" if k == "t_unix" else v) for k, v in r.items()})
    (folder / "track.json").write_text(json.dumps(res.summary, indent=2) + "\n", encoding="utf-8", newline="\n")


def write_report(res: TrackResult, cal: Calibration, layout: Layout, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cyan, purple = "#0090c8", "#8b45f0"
    fig = plt.figure(figsize=(15, 7.5))
    ax = fig.add_axes((0.04, 0.08, 0.44, 0.84))
    ax.set_title("field (log frame, +y up): camera view, floor tags, robot track")
    half = 3 * TILE_IN
    ax.add_patch(plt.Rectangle((-half, -half), 2 * half, 2 * half, fill=False, color="0.3"))
    for k in np.arange(-2, 3) * TILE_IN:
        ax.plot([k, k], [-half, half], color="0.85", lw=0.6)
        ax.plot([-half, half], [k, k], color="0.85", lw=0.6)
    heights = [t.height for t in layout.robot.values()]
    reach = 80.0
    for z, style, label in [(0.0, "--", "view at the floor"), (-float(np.mean(heights)), "-", "view at tag height")]:
        fp = footprint(res.pose, cal, z)
        ax.plot(fp[:, 0], -fp[:, 1], style, color=purple, lw=1, label=label)
        reach = max(reach, float(np.abs(fp).max()) + 4)
    for t, (x, y) in layout.floor.items():
        err = res.pose.tag_error_in.get(t)
        col = "0.5" if err is None else ("tab:red" if t in res.pose.rejected else "black")
        ax.add_patch(plt.Rectangle((x - layout.floor_size / 2, -y - layout.floor_size / 2), layout.floor_size,
                                   layout.floor_size, fill=False, color=col, lw=0.8))
        ax.text(x, -y, str(t), ha="center", va="center", fontsize=7, color=col)
        if err is not None:
            ax.text(x, -y - layout.floor_size / 2 - 1, f"{err:.2f} in", ha="center", va="top", fontsize=6, color=col)
    if res.rows:
        xs = np.array([r["x_in"] for r in res.rows])
        ys = np.array([r["y_in"] for r in res.rows])
        sc = ax.scatter(xs, ys, c=np.array([r["t_ns"] for r in res.rows]) / 1e9, s=3, cmap="viridis")
        fig.colorbar(sc, cax=fig.add_axes((0.49, 0.2, 0.01, 0.6)), label="time (s)")
    ax.set_xlim(-reach, reach)
    ax.set_ylim(-reach, reach)
    ax.set_aspect("equal")
    ax.legend(loc="lower left", fontsize=8)

    s = res.summary
    cam = s["camera"]
    j = s.get("jitter_when_still", {})
    lines = [
        f"camera at x {cam['x_in']:.1f}, y {cam['y_in_log']:.1f} in, {cam['height_above_floor_in']:.1f} in above "
        f"the floor, tilted {cam['tilt_from_vertical_deg']:.1f} deg",
        f"floor-tag fit {cam['floor_fit_rms_px']:.2f} px RMS; rejected {cam['floor_tags_rejected'] or 'none'}; "
        f"rotated {cam['floor_tags_rotated'] or 'none'}",
        f"camera pose from: {cam.get('pose_from', 'this recording')}",
        f"robot seen in {s['robot_frames']} / {s['frames']} frames ({s['robot_detection_rate']:.0%}), "
        f"both tags in {s['two_tag_frames']}",
    ]
    if "x_std_in" in j:
        lines.append(f"still jitter: x {j['x_std_in']:.3f} in, y {j['y_std_in']:.3f} in, "
                     f"heading {j['theta_std_deg']:.2f} deg ({j['still_frames']} frames)")
    if "tag_height_estimate_in" in s:
        lines.append(f"tag height: layout {s['tag_height_in_layout']:.2f} in, size says "
                     f"{s['tag_height_estimate_in']:.2f} in (side ratio {s['tag_side_ratio_median']:.4f};")
        lines.append("  corners detect ~0.8 % small, so only a gap of 1 in or more means a wrong height)")
    fig.text(0.57, 0.92, "\n".join(lines), va="top", fontsize=9, family="monospace")
    if res.rows:
        t = np.array([r["t_ns"] for r in res.rows]) / 1e9
        a2 = fig.add_axes((0.6, 0.1, 0.33, 0.45))
        a2.plot(t, np.degrees(np.unwrap([r["theta_rad"] for r in res.rows])), color=cyan, lw=1)
        a2.set_xlabel("time (s)")
        a2.set_ylabel("heading (deg)", color=cyan)
        a3 = a2.twinx()
        a3.plot(t, [r["side_ratio"] for r in res.rows], color=purple, lw=0.8)
        a3.set_ylabel("tag size / expected", color=purple)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def save_pose(pose: CameraPose, path: Path, cal: Calibration, calib_path: Path, layout: Layout) -> None:
    doc = {"pose": pose.to_json(), "image_size": list(cal.size), "calibration": str(calib_path),
           "floor_tags": {str(k): [*v, layout.floor_height.get(k, 0.0)] for k, v in layout.floor.items()},
           "made": dt.datetime.now().isoformat(timespec="seconds")}
    path.write_text(json.dumps(doc, indent=2), encoding="utf-8")


def load_pose(path: Path, cal: Calibration) -> CameraPose:
    """A survey's camera pose (the folder or its camera_pose.json); refuses another image size."""
    path = Path(path)
    if path.is_dir():
        path = path / "camera_pose.json"
    if not path.exists():
        raise SystemExit(f"{path} not found: run track.py <survey folder> --survey first")
    doc = json.loads(path.read_text(encoding="utf-8"))
    if tuple(doc["image_size"]) != tuple(cal.size):
        raise SystemExit(f"survey image size {doc['image_size']} differs from the calibration {list(cal.size)}")
    return CameraPose.from_json(doc["pose"])


def find_calibration(folder: Path) -> Path:
    meta = folder / "meta.json"
    lens = json.loads(meta.read_text(encoding="utf-8")).get("settings", {}).get("lens") if meta.exists() else None
    if lens:
        p = CAMERA_DIR / "calibration" / f"{lens}.yaml"
        if p.exists():
            return p
    raise SystemExit(f"no calibration for lens {lens!r}: run calibrate.py or pass --calib")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", type=Path, help="folder with video.mkv (and frames.csv, meta.json)")
    ap.add_argument("--calib", type=Path, default=None)
    ap.add_argument("--layout", type=Path, default=LAYOUT_PATH)
    ap.add_argument("--robot-height", type=float, default=None, help="override every robot tag's height_in")
    ap.add_argument("--every", type=int, default=1, help="use every Nth frame")
    ap.add_argument("--report", action="store_true", help="also write track.png")
    ap.add_argument("--survey", action="store_true",
                    help="floor tags down, no robot needed: fix the camera pose and write camera_pose.json")
    ap.add_argument("--pose-from", type=Path, default=None,
                    help="survey folder (or its camera_pose.json) whose camera pose to reuse")
    args = ap.parse_args(argv)

    folder = args.recording
    calib_path = args.calib or find_calibration(folder)
    cal = Calibration.load(calib_path)
    # a survey needs no robot tag heights; give them a placeholder so the layout loads
    layout = Layout.load(args.layout, args.robot_height if not args.survey else (args.robot_height or 0.0))
    pose = load_pose(args.pose_from, cal) if args.pose_from else None

    def checked(frames):
        # streamed: a minute of 1920x1200 is ~7 GB of frames, only the detections are kept
        for i, grey in frames:
            if (grey.shape[1], grey.shape[0]) != cal.size:
                raise SystemExit(f"video is {grey.shape[1]}x{grey.shape[0]}, calibration is {cal.size}")
            yield i, grey

    res = track_frames(checked(iter_video(folder / "video.mkv", args.every)), cal, layout, pose=pose,
                       times=frame_times(folder))
    if args.survey:
        save_pose(res.pose, folder / "camera_pose.json", cal, calib_path, layout)
        if args.report:
            write_report(res, cal, layout, folder / "track.png")
        print(json.dumps(res.summary["camera"], indent=2))
        print(f"camera pose -> {folder / 'camera_pose.json'}  (use: --pose-from {folder})")
        return 0
    res.summary["camera"]["pose_from"] = str(args.pose_from) if args.pose_from else "this recording"
    write_outputs(res, folder)
    if args.report:
        write_report(res, cal, layout, folder / "track.png")
    print(json.dumps(res.summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
