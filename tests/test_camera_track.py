"""Overhead-camera tracker (camera/track.py) against synthetic scenes with known truth.

camera/synth.py ray-casts a slightly tilted, distorted camera 72 in above the floor,
the four floor tags at their layout positions on 1/4 in boards (one laid down a quarter
turn off) and the robot's top plate with both tags at 16.35 in. The tracker must find
the camera, report the turned tag, and recover the robot's pose in the LOG frame (+y up,
theta CCW); a survey's saved pose must track a run with the floor tags picked up.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

CAMERA = Path(__file__).resolve().parents[1] / "camera"
sys.path.insert(0, str(CAMERA))
import synth  # noqa: E402
import track as T  # noqa: E402

SIZE = (1200, 1200)
K = np.array([[560.0, 0, 603.0], [0, 560.0, 596.0], [0, 0, 1]])
D = np.array([-0.12, 0.02, 0.0003, -0.0002, 0.0])
CAM_CENTRE = np.array([2.0, -3.0, -72.0])   # planner frame: 72 in above the floor
TAG_HEIGHT = 16.35
TURNED_TAG = 11
BOARD_IN = 0.25
N_FRAMES = 65


def layout() -> T.Layout:
    L = T.Layout.load(robot_height=TAG_HEIGHT)
    L.robot[0].offset = np.array([5.0, 0.0])
    L.robot[1].offset = np.array([-5.0, 0.0])
    L.floor_height = {i: BOARD_IN for i in L.floor}
    return L


def camera_R() -> np.ndarray:
    def rx(a):
        return cv2.Rodrigues(np.array([a, 0, 0.0]))[0]

    def ry(a):
        return cv2.Rodrigues(np.array([0, a, 0.0]))[0]

    def rz(a):
        return cv2.Rodrigues(np.array([0, 0, a]))[0]

    return rz(math.radians(4)) @ rx(math.radians(2)) @ ry(math.radians(-1.5))


def truth(k: int) -> tuple[float, float, float]:
    """Robot path in the log frame: a sweep across the view, still for frames 20-49
    (0.6 s at 50 fps, longer than the 0.5 s stillness window)."""
    t = min(k, 20) if k < 50 else k - 30
    return 38 * math.sin(0.11 * t), 22 * math.sin(0.17 * t + 0.4), 0.9 * math.sin(0.08 * t) + 0.3


@pytest.fixture(scope="module")
def tracked():
    L = layout()
    scene = synth.Scene(K, D, SIZE, camera_R(), CAM_CENTRE, L, floor_quarter_turns={TURNED_TAG: 1})
    rng = np.random.default_rng(3)
    frames = [(k, scene.render(*truth(k), rng=rng)) for k in range(N_FRAMES)]
    cal = T.Calibration(K, D, "standard", SIZE)
    return T.track_frames(iter(frames), cal, L), L


def test_camera_pose_from_floor_tags(tracked):
    res, _ = tracked
    assert np.allclose(res.pose.centre, CAM_CENTRE, atol=0.15), res.pose.centre
    assert np.allclose(res.pose.R, camera_R(), atol=2e-3)
    assert res.pose.tag_turns[TURNED_TAG] == 1, "a floor tag laid a quarter turn off must be found"
    assert not res.pose.rejected
    # Four tags near the image edges (~35 px across) fit worse than the old 3x3 grid's
    # nine (0.1 in): 2026-11-25, 0.05-0.14 in per tag, camera centre within 0.1 in.
    assert max(res.pose.tag_error_in.values()) < 0.2


def test_robot_pose_matches_truth(tracked):
    res, _ = tracked
    assert len(res.rows) == N_FRAMES
    err_xy = [math.hypot(r["x_in"] - truth(r["frame"])[0], r["y_in"] - truth(r["frame"])[1]) for r in res.rows]
    err_th = [abs(T.wrap(r["theta_rad"] - truth(r["frame"])[2])) for r in res.rows]
    assert max(err_xy) < 0.12, f"position error up to {max(err_xy):.3f} in"
    assert math.degrees(max(err_th)) < 0.3, f"heading error up to {math.degrees(max(err_th)):.2f} deg"
    assert all(set(r["tags"].split("+")) == {"0", "1"} for r in res.rows)


def test_tag_size_confirms_height(tracked):
    res, _ = tracked
    assert res.summary["tag_side_ratio_median"] == pytest.approx(1.0, abs=0.01)
    assert res.summary["tag_height_estimate_in"] == pytest.approx(TAG_HEIGHT, abs=0.5)


def test_stillness_jitter_is_small(tracked):
    j = tracked[0].summary["jitter_when_still"]
    assert j["still_frames"] >= 10
    assert j["x_std_in"] < 0.05 and j["y_std_in"] < 0.05 and j["theta_std_deg"] < 0.2


def test_single_tag_heading_uses_tag_orientation():
    L = layout()
    fix = T.TagFix(1, np.array([10.0, 20.0]), up=math.radians(30), side=5.0)
    x, y, th = T.robot_pose([fix], L)
    assert math.degrees(th) == pytest.approx(30)
    # tag 1 sits 5 in behind the centre, so the centre is 5 in ahead of it along the heading
    assert (x, y) == pytest.approx((10 + 5 * math.cos(th), 20 + 5 * math.sin(th)))


def test_wrong_height_shows_in_tag_size():
    """Tracking with the height 2 in too low puts the tag plane further from the camera,
    so the tag measures larger: a size ratio above 1, and a height estimate near the truth."""
    L_true = layout()
    scene = synth.Scene(K, D, SIZE, camera_R(), CAM_CENTRE, L_true)
    frames = [(k, scene.render(*truth(k))) for k in range(0, N_FRAMES, 6)]
    L_wrong = layout()
    for t in L_wrong.robot.values():
        t.height = TAG_HEIGHT - 2.0
    res = T.track_frames(iter(frames), T.Calibration(K, D, "standard", SIZE), L_wrong)
    assert res.summary["tag_side_ratio_median"] > 1.02
    assert res.summary["tag_height_estimate_in"] == pytest.approx(TAG_HEIGHT, abs=0.5)


def test_layout_floor_tags_on_seam_crossings():
    """The four removable floor tags sit on mid-edge seam crossings (multiples of a tile)."""
    L = T.Layout.load(robot_height=TAG_HEIGHT)
    assert len(L.floor) == 4
    for x, y in L.floor.values():
        assert (x / T.TILE_IN) == pytest.approx(round(x / T.TILE_IN)) and abs(round(x / T.TILE_IN)) <= 2
        assert (y / T.TILE_IN) == pytest.approx(round(y / T.TILE_IN)) and abs(round(y / T.TILE_IN)) <= 2


def test_survey_pose_tracks_a_run_without_floor_tags(tracked, tmp_path):
    """Survey (tags down) -> camera_pose.json -> a run with the tags picked up."""
    res, L = tracked
    cal = T.Calibration(K, D, "standard", SIZE)
    T.save_pose(res.pose, tmp_path / "camera_pose.json", cal, Path("cal.yaml"), L)
    pose = T.load_pose(tmp_path, cal)
    assert np.allclose(pose.R, res.pose.R) and np.allclose(pose.t, res.pose.t)
    assert pose.tag_turns == res.pose.tag_turns

    bare = layout()
    bare.floor, bare.floor_height = {}, {}
    scene = synth.Scene(K, D, SIZE, camera_R(), CAM_CENTRE, bare)
    frames = [(k, scene.render(*truth(k))) for k in range(0, N_FRAMES, 5)]
    with pytest.raises(SystemExit, match="pose-from"):
        T.track_frames(iter(frames), cal, L)
    run = T.track_frames(iter(frames), cal, L, pose=pose)
    assert len(run.rows) == len(frames)
    err = max(math.hypot(r["x_in"] - truth(r["frame"])[0], r["y_in"] - truth(r["frame"])[1]) for r in run.rows)
    assert err < 0.12


def test_board_height_matters():
    """Ignoring the boards' thickness moves the camera: the height_in setting is used."""
    L = layout()
    scene = synth.Scene(K, D, SIZE, camera_R(), CAM_CENTRE, L)
    frames = [(k, scene.render(*truth(k))) for k in range(0, 12, 3)]
    flat = layout()
    flat.floor_height = {}
    cal = T.Calibration(K, D, "standard", SIZE)
    good = T.track_frames(iter(frames), cal, L).pose.centre
    bad = T.track_frames(iter(frames), cal, flat).pose.centre
    assert abs(good[2] - CAM_CENTRE[2]) < 0.1
    assert abs(bad[2] - CAM_CENTRE[2]) > BOARD_IN / 2
