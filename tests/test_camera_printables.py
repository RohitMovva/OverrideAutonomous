"""The overhead-camera printables must be detectable and printed to scale.

Renders every page of camera/printables.py (the figures that go into the PDFs) and runs
the same OpenCV detectors the tracker will use: each tag page must decode to its own id
with a black square of the size the layout promises, and each ChArUco board must show
every marker and every inner corner (a board that overruns its page loses a row).
"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import matplotlib.pyplot as plt
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "camera"))
import printables as P  # noqa: E402

DPI = 100
LAYOUT = P.load_layout()


def render(fig) -> np.ndarray:
    fig.set_dpi(DPI)
    fig.canvas.draw()
    img = cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba()), cv2.COLOR_RGBA2GRAY)
    plt.close(fig)
    return img


def tag_pages():
    for kind, pages in (("robot", P.robot_tag_pages), ("floor", P.floor_tag_pages)):
        size = float(LAYOUT[f"{kind}_tags"]["size_in"])
        for tag_id, fig in pages(LAYOUT):
            yield pytest.param(tag_id, size, fig, id=f"{kind}-{tag_id}")


@pytest.mark.parametrize("tag_id,size_in,fig", list(tag_pages()))
def test_tag_page_decodes_to_its_id_at_true_size(tag_id, size_in, fig):
    img = render(fig)
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(P.APRILTAG_DICT))
    corners, ids, _ = detector.detectMarkers(img)
    assert ids is not None and ids.ravel().tolist() == [tag_id], f"page for tag {tag_id} decoded as {ids}"
    c = corners[0][0]
    side_in = np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]) / DPI
    assert side_in == pytest.approx(size_in, rel=0.01), "tag drawn at the wrong scale (camera/printables.py draw_tag)"


def test_tag_ids_are_unique():
    ids = [t["id"] for t in LAYOUT["robot_tags"]["tags"]] + [t["id"] for t in LAYOUT["floor_tags"]["tags"]]
    assert len(ids) == len(set(ids)), "robot and floor tag ids overlap in camera/field_layout.yaml"


@pytest.mark.parametrize("name", list(LAYOUT["charuco_boards"]))
def test_charuco_board_fully_detected(name):
    board = P.charuco_board(LAYOUT, name)
    img = render(P.charuco_page(LAYOUT, name))
    char_corners, char_ids, _, marker_ids = cv2.aruco.CharucoDetector(board).detectBoard(img)
    cols, rows = board.getChessboardSize()
    assert marker_ids is not None and len(marker_ids) == len(board.getIds()), "markers missing (board off the page?)"
    assert char_ids is not None and len(char_ids) == (cols - 1) * (rows - 1)
    square_in = float(LAYOUT["charuco_boards"][name]["square_in"])
    spacing_in = np.linalg.norm(char_corners[0][0] - char_corners[1][0]) / DPI
    assert spacing_in == pytest.approx(square_in, rel=0.01)


# ---------------------------------------------------------------- 3D-printed tag plates

import tag_plates as TP  # noqa: E402


def _rects_face_view(rects, half_mm=80.0, ppm=4):
    """Rasterise model-space black rects as seen from the printed face (x mirrored)."""
    tris = []
    for x0, y0, x1, y1 in rects:
        a, b, c, d = (x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)
        tris += [(a, b, c), (a, c, d)]
    return TP.face_view(np.array(tris, float), half_mm, ppm)


@pytest.mark.parametrize("tag_id", [0, 1, 10, 13])
def test_plate_pattern_reads_from_the_printed_face(tag_id):
    """black_rects is mirrored for face-down printing: from the face it decodes as its own
    id, upright, at the true size; seen from the back (unmirrored) it must not."""
    rects = TP.black_rects(tag_id, 127.0)
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(TP.APRILTAG_DICT))
    corners, ids, _ = det.detectMarkers(_rects_face_view(rects))
    assert ids is not None and ids.ravel().tolist() == [tag_id]
    c = corners[0].reshape(4, 2)
    assert c[0, 0] < c[:, 0].mean() and c[0, 1] < c[:, 1].mean(), "corner 0 must be top-left from the face"
    side = np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]) / 4
    assert side == pytest.approx(127.0, abs=0.5)
    back = [[-x1, y0, -x0, y1] for x0, y0, x1, y1 in rects]
    _, ids_back, _ = det.detectMarkers(_rects_face_view(back))
    assert ids_back is None or tag_id not in ids_back.ravel().tolist()
