"""Lens calibration (camera/calibrate.py) and the capture helpers (camera/capture.py).

The calibration test photographs the printed ChArUco board through a synthetic camera
with a known matrix and distortion (rendered by ray-casting every pixel onto the board
plane), then checks camera/calibrate.py recovers that camera. A sign error in the board
geometry, a broken view selector or the wrong model would all show up as a wrong focal
length or a large error.
"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

CAMERA = Path(__file__).resolve().parents[1] / "camera"
sys.path.insert(0, str(CAMERA))
import calibrate as CAL  # noqa: E402
import capture as CAP  # noqa: E402
import printables as P  # noqa: E402

SIZE = (960, 600)
K_TRUE = np.array([[420.0, 0, 482.0], [0, 420.0, 297.0], [0, 0, 1]])
#: Barrel distortion strong enough to matter (~13 % at the frame corner) but physically
#: valid: every pixel maps back to a ray. A stronger k1 with a negative k3 puts the
#: frame corners outside the lens's image circle and the synthetic image means nothing.
D_TRUE = np.array([-0.22, 0.05, 0.0005, -0.0003, 0.0])
PX_PER_MM = 6.0


def undistort(pts, K, D) -> np.ndarray:
    """Normalised ideal coordinates, iterated to convergence (the default 5 iterations
    is not enough at the frame corners of a strongly distorted lens)."""
    crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-10)
    return cv2.undistortPoints(pts, K, D, None, None, None, crit).reshape(-1, 2)


def rodrigues(rx, ry, rz):
    return cv2.Rodrigues(np.array([rx, ry, rz], float))[0]


def render_view(board, board_img, R, centre_mm, rng) -> np.ndarray:
    """Image of the board plane seen by (K_TRUE, D_TRUE); board centred at centre_mm (camera frame)."""
    w_mm = board_img.shape[1] / PX_PER_MM
    h_mm = board_img.shape[0] / PX_PER_MM
    t = np.asarray(centre_mm, float) - R @ np.array([w_mm / 2, h_mm / 2, 0])
    u, v = np.meshgrid(np.arange(SIZE[0], dtype=np.float64), np.arange(SIZE[1], dtype=np.float64))
    pts = np.stack([u.ravel(), v.ravel()], axis=1).reshape(-1, 1, 2)
    xy = undistort(pts, K_TRUE, D_TRUE)
    d = np.column_stack([xy, np.ones(len(xy))])
    n = R[:, 2]
    s = (n @ t) / (d @ n)
    q = (d * s[:, None] - t) @ R  # R^T (p - t), row-vector form
    map_x = (q[:, 0] * PX_PER_MM).reshape(SIZE[1], SIZE[0]).astype(np.float32)
    map_y = (q[:, 1] * PX_PER_MM).reshape(SIZE[1], SIZE[0]).astype(np.float32)
    img = cv2.remap(board_img, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=150)
    img = cv2.GaussianBlur(img, (0, 0), 0.7).astype(np.float32) + rng.normal(0, 1.5, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


@pytest.fixture(scope="module")
def synthetic_views():
    layout = P.load_layout()
    board = P.charuco_board(layout, "letter")
    cols, rows = board.getChessboardSize()
    sq_mm = float(layout["charuco_boards"]["letter"]["square_in"]) * 25.4
    board_img = board.generateImage((round(cols * sq_mm * PX_PER_MM), round(rows * sq_mm * PX_PER_MM)), marginSize=0)
    rng = np.random.default_rng(7)
    frames = []
    # Board centres spread over the whole frame, out past the corners (a real calibration
    # must reach the frame edges too), at 300-420 mm, tilted up to ~35 deg.
    grid = [(a, b) for a in (-1.0, -0.6, -0.2, 0.2, 0.6, 1.0) for b in (-1.0, -0.35, 0.35, 1.0)]
    for i, (fx, fy) in enumerate(grid * 2):
        z = rng.uniform(300, 420)
        R = rodrigues(*rng.uniform(-0.6, 0.6, 2), rng.uniform(-0.4, 0.4))
        centre = (fx * z * 0.95, fy * z * 0.6, z)
        frames.append((str(i), render_view(board, board_img, R, centre, rng)))
    return board, frames


def holdout_worst_px(K, D) -> float:
    """What the tracker does on the field: fit a pose to a planar target seen through the
    calibrated camera, anywhere in the frame (corners included), and measure the worst
    reprojection residual against the true camera's image of it."""
    obj = np.array([[x, y, 0] for x in np.linspace(0, 150, 6) for y in np.linspace(0, 150, 6)], np.float64)
    worst = 0.0
    for fx in np.linspace(-1.05, 1.05, 7):
        for fy in np.linspace(-1.05, 1.05, 5):
            z = 380
            R = rodrigues(0.3 * fx, 0.3 * fy, 0.2)
            t = np.array([fx * z * 0.95, fy * z * 0.6, z]) - R @ np.array([75, 75, 0])
            img, _ = cv2.projectPoints(obj, cv2.Rodrigues(R)[0], t, K_TRUE, D_TRUE)
            img = img.reshape(-1, 2)
            inside = (img[:, 0] >= 0) & (img[:, 0] < SIZE[0]) & (img[:, 1] >= 0) & (img[:, 1] < SIZE[1])
            if inside.sum() < 8:
                continue
            _, rv, tv = cv2.solvePnP(obj[inside], img[inside], K, D)
            proj, _ = cv2.projectPoints(obj[inside], rv, tv, K, D)
            worst = max(worst, float(np.linalg.norm(proj.reshape(-1, 2) - img[inside], axis=1).max()))
    return worst


@pytest.mark.parametrize("model,limit_px", [("standard", 0.5), ("rational", 1.0)])
def test_calibration_recovers_known_camera(synthetic_views, model, limit_px):
    board, frames = synthetic_views
    views, size = CAL.detect_views(frames, board)
    assert size == SIZE
    assert len(views) >= 30, "synthetic board views not detected"
    chosen = CAL.select_views(views, size, max_views=48)
    result, used = CAL.calibrate_robust(chosen, board, size, model)
    assert result["rms"] < 0.4
    assert result["K"][0, 0] == pytest.approx(K_TRUE[0, 0], rel=0.01)
    assert (CAL.coverage(used, size) > 0).mean() > 0.75
    # The principal point trades off against pose and tangential terms, so it is not
    # checked on its own; held-out pose fits are what the tracker depends on.
    # 2026-11-23: standard 0.20 px, rational 0.42 px at 81 % frame coverage.
    assert holdout_worst_px(result["K"], result["D"]) < limit_px


def test_fov_of_known_camera():
    h, v = CAL.fov_deg(K_TRUE, np.zeros(5), SIZE, "standard")
    assert h == pytest.approx(2 * np.degrees(np.arctan(480 / 420)), abs=0.3)
    assert v == pytest.approx(2 * np.degrees(np.arctan(300 / 420)), abs=0.3)


def test_view_selection_prefers_new_coverage():
    size = (1600, 1000)

    def view(x0, y0):
        g = np.array([[x0 + dx, y0 + dy] for dx in (0, 50, 100) for dy in (0, 50, 100)], np.float32)
        return CAL.View(f"{x0},{y0}", g.reshape(-1, 1, 2), np.arange(9).reshape(-1, 1))

    views = [view(100, 100)] * 5 + [view(1400, 800)]
    picked = CAL.select_views(views, size, max_views=2)
    assert {v.source for v in picked} == {"100,100", "1400,800"}


# ---------------------------------------------------------------- capture helpers

@pytest.mark.parametrize("shape", ["yuyv3d", "flat", "bgr", "grey", "nv12"])
def test_to_grey_keeps_the_luma_plane(shape):
    w, h = 8, 4
    y = np.arange(w * h, dtype=np.uint8).reshape(h, w)
    yuyv = np.stack([y, np.full_like(y, 128)], axis=2)
    frame = {"yuyv3d": yuyv, "flat": yuyv.reshape(1, -1), "grey": y,
             "bgr": cv2.cvtColor(y, cv2.COLOR_GRAY2BGR),
             "nv12": np.concatenate([y.ravel(), np.full(w * h // 2, 128, np.uint8)]).reshape(1, -1)}[shape]
    assert np.array_equal(CAP.to_grey(frame, w, h), y)


@pytest.mark.parametrize("shape", ["row", "column", "flat"])
def test_to_grey_decodes_mjpeg(shape):
    """MJPG with CONVERT_RGB off arrives as the JPEG bytes (DirectShow: one row)."""
    w, h = 64, 48
    y = np.tile(np.linspace(0, 255, w, dtype=np.uint8), (h, 1))
    ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(y, cv2.COLOR_GRAY2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert ok
    buf = {"row": jpg.reshape(1, -1), "column": jpg.reshape(-1, 1), "flat": jpg.reshape(-1)}[shape]
    grey = CAP.to_grey(buf, w, h)
    assert grey.shape == (h, w)
    assert np.abs(grey.astype(int) - y).max() <= 4


def test_fourcc_name():
    assert CAP.fourcc_name(cv2.VideoWriter_fourcc(*"MJPG")) == "MJPG"
    assert CAP.fourcc_name(cv2.VideoWriter_fourcc(*"YUY2")) == "YUY2"


def test_fake_camera_shows_robot_and_floor_tags():
    src = CAP.FakeSource(CAP.Settings())
    src.fps = 1e9  # no real-time pacing in the test
    frame = src.read()
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(CAP.APRILTAG_DICT))
    _, ids, _ = det.detectMarkers(frame)
    layout = P.load_layout()
    expected = {layout["robot_tags"]["tags"][0]["id"]} | {t["id"] for t in layout["floor_tags"]["tags"]}
    assert ids is not None and set(ids.ravel().tolist()) == expected


def test_ffmpeg_command_is_grey_x264():
    cmd = CAP.ffmpeg_command("ffmpeg", 1920, 1200, 50, Path("v.mkv"), 18)
    assert cmd[cmd.index("-s") + 1] == "1920x1200"
    assert cmd[cmd.index("-c:v") + 1] == "libx264"
    assert cmd[cmd.index("-crf") + 1] == "18"
    assert cmd.count("gray") == 2  # input and output pixel format


def test_fake_recording_round_trip(tmp_path):
    """Needs imageio-ffmpeg (installed by capture.cmd on Windows); skipped in the tests venv."""
    pytest.importorskip("imageio_ffmpeg")
    assert CAP.main(["--fake", "--record", "--seconds", "1.5", "--no-preview", "--label", "t",
                     "--out", str(tmp_path)]) == 0
    (folder,) = tmp_path.iterdir()
    import json
    meta = json.loads((folder / "meta.json").read_text())
    lines = (folder / "frames.csv").read_text().splitlines()
    assert meta["frames_written"] == len(lines) - 1 >= 60
    cap = cv2.VideoCapture(str(folder / "video.mkv"))
    n = 0
    while cap.grab():
        n += 1
    assert n == meta["frames_written"]
