"""Synthetic overhead-camera images with a known camera and robot pose (for tests).

Ray-casts every pixel of a camera with given intrinsics/distortion and pose over the
field: rays that hit the robot's top plate (an 18 in square at the tag height, with the
robot tags drawn on it) show the plate, the rest show the floor with the floor tags.
Frames follow track.py's conventions: layout in the planner frame (+y down, z down into
the floor), robot pose given in the LOG frame (+y up, theta counter-clockwise).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

import track as T

APRILTAG_DICT = cv2.aruco.DICT_APRILTAG_36h11
# Texture densities chosen so a 5 in tag's cells (0.625 in) are whole pixels.
FLOOR_PPI = 16.0      # floor texture, pixels per inch
PLATE_PPI = 48.0      # robot plate texture, pixels per inch
PLATE_IN = 18.0
FLOOR_EXTENT = 80.0   # floor texture covers +/- this many inches


def tag_image(tag_id: int, black_px: int) -> np.ndarray:
    """Tag with a one-cell white border, black square black_px wide."""
    d = cv2.aruco.getPredefinedDictionary(APRILTAG_DICT)
    img = cv2.aruco.generateImageMarker(d, tag_id, black_px)
    cell = black_px // 8
    return cv2.copyMakeBorder(img, cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)


def paste_rotated(dst: np.ndarray, img: np.ndarray, cx: float, cy: float, angle_deg: float) -> None:
    """Paste img centred at (cx, cy), rotated counter-clockwise as seen on screen."""
    h, w = img.shape
    if angle_deg % 360 == 0 and float(cx - w / 2).is_integer() and float(cy - h / 2).is_integer():
        x0, y0 = int(cx - w / 2), int(cy - h / 2)
        dst[y0:y0 + h, x0:x0 + w] = img
        return
    big = int(math.ceil(math.hypot(w, h))) + 2
    pad = cv2.copyMakeBorder(img, (big - h) // 2, big - h - (big - h) // 2, (big - w) // 2,
                             big - w - (big - w) // 2, cv2.BORDER_CONSTANT, value=0)
    mask = cv2.copyMakeBorder(np.full_like(img, 255), (big - h) // 2, big - h - (big - h) // 2, (big - w) // 2,
                              big - w - (big - w) // 2, cv2.BORDER_CONSTANT, value=0)
    M = cv2.getRotationMatrix2D((big / 2, big / 2), angle_deg, 1.0)
    rimg = cv2.warpAffine(pad, M, (big, big), flags=cv2.INTER_LINEAR)
    rmask = cv2.warpAffine(mask, M, (big, big), flags=cv2.INTER_NEAREST)
    x0, y0 = int(round(cx - big / 2)), int(round(cy - big / 2))
    region = dst[y0:y0 + big, x0:x0 + big]
    m = rmask[:region.shape[0], :region.shape[1]] > 127
    region[m] = rimg[:region.shape[0], :region.shape[1]][m]


@dataclass
class Scene:
    K: np.ndarray
    D: np.ndarray
    size: tuple[int, int]
    R: np.ndarray            # planner frame -> camera
    centre: np.ndarray       # camera centre, planner frame (z negative = above the floor)
    layout: "T.Layout"
    floor_quarter_turns: dict | None = None   # id -> quarter turns a tag was laid down rotated

    def __post_init__(self):
        w, h = self.size
        u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
        cal = T.Calibration(self.K, self.D, "standard", self.size)
        norm = cal.normalise(np.column_stack([u.ravel(), v.ravel()]))
        d = np.column_stack([norm, np.ones(len(norm))]) @ self.R
        self.rays = d
        self.floor_tex = self._floor_texture()
        self.plate_tex = self._plate_texture()
        # the floor texture lies on the plane of the floor-tag faces (boards: all one height)
        heights = set(self.layout.floor_height.get(i, 0.0) for i in self.layout.floor) or {0.0}
        assert len(heights) == 1, "synth renders every floor tag at one height"
        s = (-heights.pop() - self.centre[2]) / d[:, 2]
        p = self.centre + d * s[:, None]
        # texture pixel i spans [i, i+1) in texture units, so its centre is at i + 0.5
        self.floor_map = (((p[:, 0] + FLOOR_EXTENT) * FLOOR_PPI - 0.5).reshape(h, w).astype(np.float32),
                          ((p[:, 1] + FLOOR_EXTENT) * FLOOR_PPI - 0.5).reshape(h, w).astype(np.float32))

    def _floor_texture(self) -> np.ndarray:
        n = int(2 * FLOOR_EXTENT * FLOOR_PPI)
        tex = np.full((n, n), 110, np.uint8)
        L = self.layout
        black = int(round(L.floor_size * FLOOR_PPI))
        for t, (x, y) in L.floor.items():
            q = (self.floor_quarter_turns or {}).get(t, 0)
            img = np.rot90(tag_image(t, black), -q).copy()  # laid down turned clockwise by q quarters
            paste_rotated(tex, img, (x + FLOOR_EXTENT) * FLOOR_PPI, (y + FLOOR_EXTENT) * FLOOR_PPI, 0.0)
        return tex

    def _plate_texture(self) -> np.ndarray:
        """Plate seen from above, forward up: column = robot right, row = robot backward."""
        n = int(PLATE_IN * PLATE_PPI)
        tex = np.full((n, n), 55, np.uint8)
        L = self.layout
        black = int(round(L.robot_size * PLATE_PPI))
        for tag in L.robot.values():
            f, left = tag.offset
            cx, cy = (-left + PLATE_IN / 2) * PLATE_PPI, (-f + PLATE_IN / 2) * PLATE_PPI
            # tag top turned counter-clockwise from forward by -yaw, so forward = top + yaw
            paste_rotated(tex, tag_image(tag.id, black), cx, cy, -math.degrees(tag.yaw))
        return tex

    def render(self, x_log: float, y_log: float, theta: float, noise: float = 1.5,
               rng: np.random.Generator | None = None) -> np.ndarray:
        w, h = self.size
        img = cv2.remap(self.floor_tex, *self.floor_map, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                        borderValue=90)
        height = next(iter(self.layout.robot.values())).height
        d = self.rays
        s = (-height - self.centre[2]) / d[:, 2]
        p = self.centre[:2] + d[:, :2] * s[:, None]           # planner frame
        rel = np.column_stack([p[:, 0] - x_log, -p[:, 1] - y_log])
        c, sn = math.cos(theta), math.sin(theta)
        fwd = rel[:, 0] * c + rel[:, 1] * sn
        left = -rel[:, 0] * sn + rel[:, 1] * c
        on = (np.abs(fwd) <= PLATE_IN / 2) & (np.abs(left) <= PLATE_IN / 2)
        mx = ((-left + PLATE_IN / 2) * PLATE_PPI - 0.5).reshape(h, w).astype(np.float32)
        my = ((-fwd + PLATE_IN / 2) * PLATE_PPI - 0.5).reshape(h, w).astype(np.float32)
        plate = cv2.remap(self.plate_tex, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=55)
        img[on.reshape(h, w)] = plate[on.reshape(h, w)]
        img = cv2.GaussianBlur(img, (0, 0), 0.6).astype(np.float32)
        if noise:
            img += (rng or np.random.default_rng(0)).normal(0, noise, img.shape)
        return np.clip(img, 0, 255).astype(np.uint8)
