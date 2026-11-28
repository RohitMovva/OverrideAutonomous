# Overhead-camera ground truth

Ceiling cameras over the garage practice field track AprilTags on the robot, giving a
position and heading that do not depend on the robot's own sensors. The aim is to compare
it with odometry in the robot logs (skills5 bottom-goal drift, vertical wheel under-read,
IMU scale). Practice field only.

Status (2026-11-25): first camera is an ELP-USBGS1200P01-SH120 (AR0234 global shutter,
USB 2.0, MJPEG, ~126° lens; the Arducam B0495 was out of stock). Its lens calibration
decides whether one centre camera covers the field or two are needed.

## Contents

| Path | What |
|---|---|
| `field_layout.yaml` | Tag ids, sizes, floor-tag positions and board height (planner frame: inches, origin at field centre, +y down; tiles 23.6875 in), ChArUco board specs. Fill in measured values after printing and mounting. |
| `printables.py` | Writes the PDFs below into `printables/` (gitignored). |
| `tag_plates.py` + `mount/tag_plate.scad` | Two-colour 3D-printed tag plates (floor survey boards, robot tags on a C-channel flange): STLs into `mount/tag_plates/` (gitignored), each checked to decode from its printed face. |
| `mount/ceiling_camera_mount.scad` | Parametric ceiling mount (OpenSCAD; `part = ceiling / face / assembly`). STLs alongside are gitignored. |
| `capture.py` + `capture.cmd` | Windows preview and recorder (below). |
| `calibrate.py` | Lens calibration from a ChArUco recording; writes `calibration/<lens>.yaml`. |
| `track.py` | Robot position and heading (log frame) from a recording: `track.csv`, `track.json`, `track.png`. |
| `synth.py` | Ray-cast synthetic camera images with known truth (tests). |

Tests: `tests/test_camera_printables.py` (every page decodes at true size),
`tests/test_camera_calibration.py` (recovers a synthetic camera; capture helpers; the
recording round trip runs only where imageio-ffmpeg is installed) and
`tests/test_camera_track.py` (camera pose, a floor tag laid a quarter turn off, board
height, robot pose against synthetic truth, a survey pose reused for a run without floor tags).

## Capture (Windows)

Double-click `capture.cmd` (open it from `\\wsl.localhost\...\OverrideAutonomous\camera`), or run
it in a terminal with options. The first run makes uv fetch OpenCV, numpy, PyYAML and
ffmpeg. The default stream is MJPEG at 1920x1200, 60 fps (the ELP is USB 2, so
uncompressed only fits at a few fps); frames are decoded straight to grey. `--fourcc YUY2`
is for a USB 3 camera. `--list` shows what each camera grants in both formats; the
console warns if the size, format or frame rate differs from what was asked. At start it
probes the stream (raw frame layout, JPEG or not, measured fps), since drivers can
mislabel the format; the default is Media Foundation (`--backend msmf`), which gets the
ELP's MJPEG at 63 fps and hands it over as NV12; DirectShow (`--backend dshow`) stays on
uncompressed YUY2 at 4.9 fps with the ELP.

```
capture.cmd --list                          which device index is the camera
capture.cmd --lens elp126                   preview: focus score, brightness, tags seen
capture.cmd --lens elp126 --label skills5   then press r to record, r again to stop
capture.cmd --fake                          no camera: synthetic robot tag (pipeline check)
```

Keys: `r` record, `s` snapshot, `[` `]` exposure, `-` `=` gain, `p` driver dialog, `q` quit.
Recordings go to `%USERPROFILE%\Videos\robot_camera\<date-time>_<label>\` as greyscale
H.264 (`video.mkv`, ~11 MB/s worst case), `frames.csv` (host time of every frame) and
`meta.json` (settings, stream format, dropped and corrupt frames, frame-interval stats). Exposure starts at ~1 ms
(`-10`, DirectShow log2 seconds); raise the light before the gain. Focus: turn the M12
lens until the focus score peaks with a tag on the field, then lock it.

## Lens calibration

Per lens, once (the mount does not matter). Record ~60 s of the ChArUco board
(`--label calib`): cover the whole frame, **especially the corners and edges**, tilt it up
to ~45 degrees, keep it 0.5 m or more from the lens. Then in WSL:

```bash
tests/.venv/bin/python camera/calibrate.py /mnt/c/Users/<you>/Videos/robot_camera/<folder> \
    --board poster --square-in <measured> --model rational     # standard for the stock / LN069 lens
```

It prints the RMS error (< 0.5 px good), frame and border coverage, and the measured
field of view, writes `camera/calibration/<lens>.yaml` and saves a coverage report PNG
next to the recording. Thin border coverage is the usual problem: the walls are at the
image edges, so record more there and re-run.

## Tracking

The floor tags are removable boards, down only for a survey: driving over paper tags
would wear them out, and every other seam crossing has a goal or game piece on it. The
four tags sit on the mid-edge crossings (one tile in from the middle of each wall),
which are clear in both the Match and Skills layouts.

1. Start of a session (and after anything bumps the camera): lay the four boards on
   their crossings (ticks on the seams, page top toward the planner's top wall), record
   ~5 s (`--label survey`), pick them up.
2. Fix the camera pose from it (writes `camera_pose.json` in the survey folder):
   ```bash
   tests/.venv/bin/python camera/track.py /mnt/c/Users/<you>/Videos/robot_camera/<survey> --survey --report
   ```
   Check the floor-tag errors it prints (a few hundredths of an inch to ~0.15 in is good;
   over 1.5 in a tag is dropped as misplaced).
3. Track each run with that pose:
   ```bash
   tests/.venv/bin/python camera/track.py /mnt/c/Users/<you>/Videos/robot_camera/<run> --pose-from \
       /mnt/c/Users/<you>/Videos/robot_camera/<survey> --report
   ```

Set `floor_tags.height_in` to the board thickness (the tag face above the tiles): leaving it
at 0 puts the camera height off by about the thickness. Needs `calibration/<lens>.yaml` for the lens in the
recording's `meta.json` (or `--calib`) and the robot tags' `offset_in`, `height_in` and
`yaw_deg` filled in `field_layout.yaml` (or `--robot-height` for a first look). A
recording that shows 4+ floor tags can still be tracked on its own (no `--pose-from`).
Writes, next to the video:

- `track.csv`: per frame `x_in`, `y_in`, `theta_rad` in the **log frame** (+y up the
  screen, theta counter-clockwise, as in the robot's Pose lines), the tags used, and
  `side_ratio` (tag size at the layout height / true size).
- `track.json`: camera position and tilt, where the pose came from, each floor tag's fit
  error (a tag far off is dropped and listed; one laid down rotated is found and listed), detection rate, and
  position/heading jitter while the robot sits still.
- `track.png` (`--report`): the field with the camera's view at floor and tag height, floor
  tags with their errors, the track, heading and tag size over time.

Synthetic check (2026-11-23, 1200x1200 camera 72 in above the floor, through the H.264
round trip, nine floor tags): robot position error 0.009 in mean / 0.033 in max, heading
0.05 / 0.14 deg, camera position within 0.01 in. With the four mid-edge survey tags on
1/4 in boards (2026-11-25): floor tags fit to 0.06-0.14 in, camera within 0.1 in, a run
tracked from the saved survey pose 0.06 in max. Real numbers will be worse (blur, lighting, calibration);
the lens test measures them.

## Printables

```bash
tests/.venv/bin/python camera/printables.py
```

| File | Print | Then |
|---|---|---|
| `robot_tags.pdf` | Letter, 100 % / Actual size | Glue to rigid board (matte), mount on the rigid robot top away from the lift. Measure the black square, offset from the tracking centre and height above the tiles into `field_layout.yaml`. |
| `floor_tags.pdf` | Letter, 100 % (4 pages) | Glue each flat to a rigid board (foam board, thin plywood or plastic); measure the board thickness into `floor_tags.height_in`. Laid down only for the survey (above). |
| `charuco_letter.pdf` | Letter, 100 % | Glue flat to foam board. Quick lens calibration. |
| `charuco_poster.pdf` | 18 x 24 in at a copy shop, mounted on foam board | Better lens calibration for the wide lens (board fills more of the frame). |

### Printed tag plates (AMS, two colours)

```bash
OPENSCAD=/path/to/openscad tests/.venv/bin/python camera/tag_plates.py            # all six
tests/.venv/bin/python camera/tag_plates.py --only robot -D 'flange_edge="left"' -D flange_offset=20
```

Writes `mount/tag_plates/<floor|robot>_tag<id>_{white,black}.stl` and checks each black
part decodes as its id, upright, from the printed face, with a 127.00 mm black square.
In Bambu Studio import a tag's two STLs together ("load as a single object with multiple
parts"), black PLA for the black part, white for the body (matte if you have it). Print
**face down on the textured PEI plate**, no supports: the model is mirrored so it reads
correctly turned over, and the colour swaps are only in the first 0.6 mm.

- Floor plates: 180 mm square, 3 mm; notches at each edge's middle sit on the seams, the
  arrow points to the planner's top wall, the id is under the tag. Measure the printed
  thickness into `floor_tags.height_in`.
- Robot plates: 162 mm square, 4 mm, with a 2 in flange hanging 1.5 in down from one edge
  (four #8-32 holes on the 0.5 in grid) and two ribs. Bolt a vertical C-channel to the
  flange's outer face (the plate reaches away from it) or between the ribs (the plate
  overhangs past it; the channel's top must stop under the plate). `flange_edge` /
  `flange_offset` move the flange; then measure offset, height and yaw as for paper.

Check every print: the 4 in and 100 mm bars must measure exactly; the tag's black square
should be 5.000 in. Printers scale slightly, so the measured value is what goes in the YAML.

## Mount

Render STLs with OpenSCAD (`openscad -D 'part="ceiling"' -o ceiling.stl ceiling_camera_mount.scad`,
same for `face`). PETG. It hangs 65 mm below the ceiling; the open garage door clears the ceiling by
6 in and the file refuses to render past 3.5 in. Verify `plug_height`, `cam_back_cover` and
`lens_length` against the real parts before the final print.
