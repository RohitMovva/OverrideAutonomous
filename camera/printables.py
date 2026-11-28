"""Generate the printable PDFs for the overhead-camera ground-truth rig.

Reads camera/field_layout.yaml and writes to camera/printables/:

  robot_tags.pdf      one AprilTag per Letter page (ids from robot_tags)
  floor_tags.pdf      one AprilTag per Letter page, with seam-alignment ticks (survey boards)
  charuco_letter.pdf  lens calibration board on Letter
  charuco_poster.pdf  larger lens calibration board (print at a copy shop)

Every page carries a 4 in and a 100 mm scale bar: print at 100 % ("Actual size"),
then measure the bars and the tag's black square before trusting the print.

Usage (from the OverrideAutonomous root):
    tests/.venv/bin/python camera/printables.py [--out DIR]

tests/test_camera_printables.py renders every page and runs the OpenCV detectors on it.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

CAMERA_DIR = Path(__file__).resolve().parent
LAYOUT_PATH = CAMERA_DIR / "field_layout.yaml"
DEFAULT_OUT = CAMERA_DIR / "printables"

APRILTAG_DICT = cv2.aruco.DICT_APRILTAG_36h11
CHARUCO_DICT = cv2.aruco.DICT_5X5_250

LETTER = (8.5, 11.0)
#: White margin from the tag's black square to the cut line. One tag cell (size/8)
#: is the minimum quiet zone; 1 in leaves room for the alignment ticks.
CUT_MARGIN_IN = 1.0
TICK_LEN_IN = 0.3
#: Raster resolution for the ChArUco boards; square and marker sizes in the layout are
#: chosen so every marker bit is a whole number of pixels at this density.
CHARUCO_DPI = 300
GREY = "0.6"


def load_layout(path: Path = LAYOUT_PATH) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def tag_bits(tag_id: int):
    """8x8 cell grid of a tag36h11 marker, black border included (0 = black)."""
    d = cv2.aruco.getPredefinedDictionary(APRILTAG_DICT)
    return cv2.aruco.generateImageMarker(d, tag_id, 8) > 127


def new_page(size_in):
    fig = plt.figure(figsize=size_in)
    ax = fig.add_axes((0, 0, 1, 1))
    ax.set_xlim(0, size_in[0])
    ax.set_ylim(size_in[1], 0)  # y down, inches from the top-left corner
    ax.set_aspect("equal")
    ax.axis("off")
    return fig, ax


def draw_tag(ax, tag_id: int, x0: float, y0: float, size: float) -> None:
    """Vector tag: a black square, then white runs merged along each row."""
    cell = size / 8
    ax.add_patch(Rectangle((x0, y0), size, size, facecolor="black", edgecolor="none"))
    bits = tag_bits(tag_id)
    for r in range(8):
        c = 0
        while c < 8:
            if bits[r, c]:
                start = c
                while c < 8 and bits[r, c]:
                    c += 1
                ax.add_patch(Rectangle((x0 + start * cell, y0 + r * cell), (c - start) * cell, cell,
                                       facecolor="white", edgecolor="none", antialiased=False))
            else:
                c += 1


def draw_scale_bars(ax, x0: float, y0: float) -> None:
    for i, (length_in, label) in enumerate([(4.0, "4 in"), (100 / 25.4, "100 mm")]):
        y = y0 + i * 0.45
        ax.add_patch(Rectangle((x0, y), length_in, 0.08, facecolor="black", edgecolor="none"))
        for xe in (x0, x0 + length_in):
            ax.plot([xe, xe], [y - 0.08, y + 0.16], color="black", lw=0.6)
        ax.text(x0 + length_in + 0.15, y + 0.06, f"must measure exactly {label}", va="center", fontsize=8)


def tag_page(tag_id: int, size_in: float, title: str, lines: list[str], ticks: bool):
    fig, ax = new_page(LETTER)
    x0 = (LETTER[0] - size_in) / 2
    y0 = 1.6
    cut = (x0 - CUT_MARGIN_IN, y0 - CUT_MARGIN_IN, size_in + 2 * CUT_MARGIN_IN)
    ax.text(LETTER[0] / 2, 0.35, title, ha="center", va="center", fontsize=13, weight="bold")
    draw_tag(ax, tag_id, x0, y0, size_in)
    ax.add_patch(Rectangle(cut[:2], cut[2], cut[2], fill=False, edgecolor=GREY, lw=0.6, ls=(0, (4, 3))))
    if ticks:
        cx, cy = x0 + size_in / 2, y0 + size_in / 2
        left, top, right, bottom = cut[0], cut[1], cut[0] + cut[2], cut[1] + cut[2]
        for xa, ya, xb, yb in [(cx, top, cx, top + TICK_LEN_IN), (cx, bottom, cx, bottom - TICK_LEN_IN),
                               (left, cy, left + TICK_LEN_IN, cy), (right, cy, right - TICK_LEN_IN, cy)]:
            ax.plot([xa, xb], [ya, yb], color="black", lw=0.8)
    ty = cut[1] + cut[2] + 0.35
    for i, line in enumerate(lines):
        ax.text(0.75, ty + i * 0.3, line, fontsize=9, va="top")
    draw_scale_bars(ax, 0.75, LETTER[1] - 1.1)
    return fig


def robot_tag_pages(layout: dict):
    """Yield (tag id, figure) for each robot tag."""
    spec = layout["robot_tags"]
    size = float(spec["size_in"])
    for tag in spec["tags"]:
        yield tag["id"], tag_page(tag["id"], size, f"ROBOT tag {tag['id']} ({tag['where']})", [
            f"{layout['tag_family']}  id {tag['id']}   black square {size:.3f} in ({size * 25.4:.1f} mm)",
            "Print at 100 % / Actual size. Cut on the dashed line; keep the white border.",
            "Glue flat to rigid board, matte (no lamination glare). Mount on the rigid robot top,",
            "away from the lift. Measure the black square, its centre offset and its height.",
        ], ticks=False)


def floor_tag_pages(layout: dict):
    """Yield (tag id, figure) for each floor tag."""
    spec = layout["floor_tags"]
    size = float(spec["size_in"])
    for tag in spec["tags"]:
        x, y = tag["x_in"], tag["y_in"]
        where = tag.get("where", "")
        yield tag["id"], tag_page(tag["id"], size, f"FLOOR tag {tag['id']}  {where}  (x {x:+g}, y {y:+g} in)", [
            f"{layout['tag_family']}  id {tag['id']}   black square {size:.3f} in ({size * 25.4:.1f} mm)",
            "Print at 100 % / Actual size. Glue flat to a rigid board; cut on the dashed line.",
            f"Survey only: lay it on the seam crossing one tile in from the middle of the {where or 'wall'}",
            "(ticks on the seams, page top toward the planner's top wall), record ~5 s, pick it up.",
        ], ticks=True)


def charuco_board(layout: dict, name: str):
    spec = layout["charuco_boards"][name]
    cols, rows = spec["squares"]
    return cv2.aruco.CharucoBoard((cols, rows), float(spec["square_in"]) * 25.4, float(spec["marker_in"]) * 25.4,
                                  cv2.aruco.getPredefinedDictionary(CHARUCO_DICT))


def charuco_page(layout: dict, name: str):
    spec = layout["charuco_boards"][name]
    cols, rows = spec["squares"]
    sq, mk = float(spec["square_in"]), float(spec["marker_in"])
    page = tuple(spec["page_in"])
    bit_px = mk * CHARUCO_DPI / 7  # 5x5 data + 1-bit border each side
    assert abs(bit_px - round(bit_px)) < 1e-9 and abs(sq * CHARUCO_DPI - round(sq * CHARUCO_DPI)) < 1e-9, \
        "pick square/marker sizes that land on whole pixels at CHARUCO_DPI"
    board = charuco_board(layout, name)
    w_px, h_px = round(cols * sq * CHARUCO_DPI), round(rows * sq * CHARUCO_DPI)
    img = board.generateImage((w_px, h_px), marginSize=0, borderBits=1)
    x0, y0 = (page[0] - cols * sq) / 2, 0.75
    assert x0 >= 0.5 and y0 + rows * sq + 1.6 <= page[1], f"{name} board does not fit its page with margins"
    fig, ax = new_page(page)
    ax.imshow(img, cmap="gray", vmin=0, vmax=255, interpolation="none",
              extent=(x0, x0 + cols * sq, y0 + rows * sq, y0))
    ax.text(page[0] / 2, 0.35, f"ChArUco lens calibration board ({name})", ha="center", va="center",
            fontsize=12, weight="bold")
    note = (f"{cols} x {rows} squares of {sq:g} in, markers {mk:g} in, OpenCV DICT_5X5_250. "
            "Print at 100 %, mount dead flat (foam board), measure one square.")
    ax.text(x0, y0 + rows * sq + 0.25, note, fontsize=8, va="top")
    draw_scale_bars(ax, x0, y0 + rows * sq + 0.7)
    return fig


def write_pdf(path: Path, figures) -> Path:
    with PdfPages(path) as pdf:
        for fig in figures:
            pdf.savefig(fig)
            plt.close(fig)
    return path


def make_all(out: Path = DEFAULT_OUT, layout: dict | None = None) -> list[Path]:
    layout = layout or load_layout()
    out.mkdir(parents=True, exist_ok=True)
    return [
        write_pdf(out / "robot_tags.pdf", (f for _, f in robot_tag_pages(layout))),
        write_pdf(out / "floor_tags.pdf", (f for _, f in floor_tag_pages(layout))),
        *(write_pdf(out / f"charuco_{name}.pdf", [charuco_page(layout, name)]) for name in layout["charuco_boards"]),
    ]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()
    for p in make_all(args.out):
        print(p)


if __name__ == "__main__":
    main()
