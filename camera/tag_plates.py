"""Two-colour 3D-printed AprilTag plates (floor survey boards and robot tags).

    tests/.venv/bin/python camera/tag_plates.py [--only floor|robot] [-D flange_edge='"left"' ...]

Renders camera/mount/tag_plate.scad once per tag and part into camera/mount/tag_plates/
(gitignored): <kind>_tag<id>_white.stl and <kind>_tag<id>_black.stl. Every black part is
then checked from its STL: the triangles' footprint, seen from the printed face (the
model is mirrored for face-down printing), must decode as the right tag, the right way
up, with the black square the layout's size. Needs OpenSCAD: `openscad` on PATH or
$OPENSCAD.

-D passes OpenSCAD settings to every plate of the kinds being made, e.g. the robot
flange: -D flange_edge='"left"' -D flange_offset=20 (see the [Robot plate] section of
the .scad). Floor plate thickness goes in field_layout.yaml floor_tags.height_in
(measure the print).
"""

from __future__ import annotations

import argparse
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

CAMERA_DIR = Path(__file__).resolve().parent
SCAD = CAMERA_DIR / "mount" / "tag_plate.scad"
OUT = CAMERA_DIR / "mount" / "tag_plates"
APRILTAG_DICT = cv2.aruco.DICT_APRILTAG_36h11
#: Raster used to decode a black part's footprint, pixels per mm.
CHECK_PX_PER_MM = 4


def tag_bits(tag_id: int) -> np.ndarray:
    """8x8 cells of a tag36h11 marker, row 0 = the tag's top, True = white."""
    d = cv2.aruco.getPredefinedDictionary(APRILTAG_DICT)
    return cv2.aruco.generateImageMarker(d, tag_id, 8) > 127


def black_rects(tag_id: int, size_mm: float) -> list[list[float]]:
    """Black cells as [x0, y0, x1, y1] (mm, tag centred, y up = tag top), merged along
    each row, MIRRORED in x for face-down printing: as seen from the face, the cell in
    row r, column c is at x = (c - 3.5) * cell; in the model it is at -x."""
    cell = size_mm / 8
    bits = tag_bits(tag_id)
    out = []
    for r in range(8):
        c = 0
        while c < 8:
            if bits[r, c]:
                c += 1
                continue
            start = c
            while c < 8 and not bits[r, c]:
                c += 1
            x0, x1 = (start - 4) * cell, (c - 4) * cell          # face view
            y1 = (4 - r) * cell
            out.append([round(-x1, 4), round(y1 - cell, 4), round(-x0, 4), round(y1, 4)])
    return out


def read_stl(path: Path) -> np.ndarray:
    """Triangles (N, 3, 3) from an ASCII or binary STL."""
    data = path.read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        v = [list(map(float, ln.split()[1:4])) for ln in data.decode().splitlines() if ln.strip().startswith("vertex")]
        return np.array(v, float).reshape(-1, 3, 3)
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return rec["v"].reshape(-1, 3, 3).astype(float)


def face_view(tris: np.ndarray, half_mm: float, px_per_mm: float = CHECK_PX_PER_MM) -> np.ndarray:
    """The black part as seen from the printed face: white image, black where any
    triangle touching z = 0 covers it. Image x = -model x, image row = -model y."""
    n = int(round(2 * half_mm * px_per_mm))
    img = np.full((n, n), 255, np.uint8)
    face = tris[np.all(np.abs(tris[:, :, 2]) < 1e-6, axis=1)]
    for t in face:
        pts = np.column_stack([(-t[:, 0] + half_mm) * px_per_mm, (-t[:, 1] + half_mm) * px_per_mm])
        cv2.fillPoly(img, [np.round(pts * 16).astype(np.int32)], 0, lineType=cv2.LINE_8, shift=4)
    return img


def check_black_part(path: Path, tag_id: int, size_mm: float, half_mm: float) -> str:
    """Decode the black part from its face; raise if the id, orientation or size is wrong."""
    tris = read_stl(path)
    img = face_view(tris, half_mm)
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(APRILTAG_DICT))
    corners, ids, _ = det.detectMarkers(img)
    if ids is None or tag_id not in ids.ravel():
        raise SystemExit(f"{path.name}: tag {tag_id} does not decode from the face (got {ids})")
    c = corners[list(ids.ravel()).index(tag_id)].reshape(4, 2)
    # corner 0 is the tag's top-left: it must be up and to the left as seen from the face
    centre = c.mean(axis=0)
    if not (c[0, 0] < centre[0] and c[0, 1] < centre[1]):
        raise SystemExit(f"{path.name}: tag {tag_id} decodes rotated or mirrored")
    side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)])) / CHECK_PX_PER_MM
    zs = tris[:, :, 2]
    xy = tris[:, :, :2]
    in_square = np.all(np.abs(xy) <= size_mm / 2 + 0.05, axis=2).all(axis=1)   # cells are welded 0.002 mm
    sq = tris[in_square]
    span = float(sq[:, :, 0].max() - sq[:, :, 0].min()) if len(sq) else 0.0
    if abs(span - size_mm) > 0.01:
        raise SystemExit(f"{path.name}: black square spans {span:.3f} mm, expected {size_mm:.3f}")
    return (f"decodes as {tag_id} upright from the face, black square {span:.2f} mm "
            f"(detector side {side:.1f} mm), inlay {zs.max():.2f} mm deep")


def find_openscad() -> str:
    exe = os.environ.get("OPENSCAD") or shutil.which("openscad")
    if not exe:
        raise SystemExit("OpenSCAD not found: install it or set $OPENSCAD to its path")
    return exe


def scad_value(v) -> str:
    if isinstance(v, str):
        return '"' + v + '"'
    return repr(v).replace("'", '"')


def render(exe: str, out: Path, defines: dict, extra: list[str]) -> None:
    cmd = [exe, "-o", str(out)]
    for k, v in defines.items():
        cmd += ["-D", f"{k}={scad_value(v)}"]
    for d in extra:
        cmd += ["-D", d]
    cmd.append(str(SCAD))
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0 or not out.exists():
        raise SystemExit(f"OpenSCAD failed for {out.name}:\n{r.stderr[-2000:]}")
    warn = [ln for ln in r.stderr.splitlines() if "WARNING" in ln or "ERROR" in ln]
    if warn:
        raise SystemExit(f"OpenSCAD warnings for {out.name}:\n" + "\n".join(warn))


def plates(layout: dict, only: str | None):
    """(kind, tag id, black square mm) for every plate to make."""
    for kind, key in (("floor", "floor_tags"), ("robot", "robot_tags")):
        if only and only != kind:
            continue
        size_mm = float(layout[key]["size_in"]) * 25.4
        for t in layout[key]["tags"]:
            yield kind, int(t["id"]), size_mm


def main(argv: list[str] | None = None) -> int:
    import yaml
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", choices=["floor", "robot"])
    ap.add_argument("-D", dest="defines", action="append", default=[], help="OpenSCAD setting, e.g. flange_offset=20")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)
    layout = yaml.safe_load((CAMERA_DIR / "field_layout.yaml").read_text(encoding="utf-8"))
    exe = find_openscad()
    args.out.mkdir(parents=True, exist_ok=True)
    for kind, tag_id, size_mm in plates(layout, args.only):
        base = {"kind": kind, "label": str(tag_id), "rects": black_rects(tag_id, size_mm), "tag_size": size_mm}
        for part in ("white", "black"):
            path = args.out / f"{kind}_tag{tag_id}_{part}.stl"
            render(exe, path, {**base, "part": part}, args.defines)
        verdict = check_black_part(args.out / f"{kind}_tag{tag_id}_black.stl", tag_id, size_mm, 100.0)
        print(f"{kind} tag {tag_id}: {verdict}")
    print(f"STLs in {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
