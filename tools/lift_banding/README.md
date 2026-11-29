# Lift banding optimizer

Finds rubber-band post locations and band counts for the new robot's lift: a 6-bar
first stage, a middle tower, and a 4-bar second stage geared 1:1 to the first. One
100 rpm motor drives the crank through 12:48. The model is a Python port of
[optimal-dr4b](https://github.com/pgupta9204/optimal-dr4b)'s physics: virtual-work
gravity torque, Gent-law band tension, and the "balanced" flatness objective. It is
generalised so that a band can join any two links.

```bash
tests/.venv/bin/python tools/lift_banding/banding.py --plot      # report + tests/output/lift_banding/banding_64.png
tests/.venv/bin/python tools/lift_banding/banding.py --band 32 --payload 1.0
tests/.venv/bin/python -m pytest tools/lift_banding -q           # linkage closure + travel checks
```

## Layout viewer (`visualize.py`)

```bash
tests/.venv/bin/python tools/lift_banding/visualize.py     # → tests/output/lift_banding/banding_viewer.html (opens offline)
tests/.venv/bin/python tools/lift_banding/visualize.py --layout idea.json --band-scale 0.8
```

The viewer shows the lift in side view with an angle slider. Each layout is a tab:
- the bands on the robot (`installed_bands.json`);
- any `--layout` files;
- the best two-post layout;
- the best triangle (one band looped over three posts).

For each layout it shows:
- the posts in shop terms (which part, how far from which pivot, which edge);
- the torque over the travel;
- the worst load carrying a piece and empty;
- the worst load with any one post 0.5 in off, which separates sturdy layouts from ones
  that need a perfect hole.

The search only puts posts on member centre lines (`--on-metal` in `banding.py`), so
nothing needs extra metal. Posts go on the lift's moving parts only: not the tower, not
the stage-2 bars (no room, 2026-11-25), and not the push rod or crank. Among layouts that
keep the motor under 30% of stall, the most robust wins.

Layout files give a group's posts as `"a"`/`"b"`, or as a `"posts"` list of two or three:
each `{"bar", "along_in", "across_in"}`, or `{"link", "xy": [x, z]}` at the CAD
(lift down) pose.

A triangle assumes the band slides round its posts with even tension. Put smooth spacers
or bushings on the corners. A band that grips a rough standoff acts more like separate
two-post bands.

## From robot logs (`from_logs.py`)

Calibrates the model against the lift as built, then recommends bands.

1. Check `installed_bands.json` against the robot: the count, the wraps, and both post
   holes. It starts as the 2026-11-25 CAD layout.
2. In driver control, press **UP**. `Lift::sweep` runs the lift slowly up and down its
   travel twice under the motor's velocity control (L1/L2 stop it). Do one sweep with
   the claw empty and one holding a piece.
3. Import the log (`tests/import_logs.py`), then:

```bash
tests/.venv/bin/python tools/lift_banding/from_logs.py <log> --plot   # tests/output/lift_banding/from_logs.png
tests/.venv/bin/python tools/lift_banding/from_logs.py <log> --relayout --max-per-side 12
```

**How it works.** Every LIFTCTL tick in a sweep carries the motor's applied voltage and
speed. The V5 DC-motor model (stall torque × (V/12 V − rpm/100 rpm) × 4) turns these into
signed torque at the lift. Each angle is crossed rising and falling at the same speed, so
the mean of the two passes is the static load and half the difference is friction.

That static load is fitted as `gravity (CAD) + b × installed bands + c`. Here `b` is the
real band strength relative to the preset. `--fit-gravity` also fits a scale on the CAD
masses, and works better with both an empty and a loaded sweep.

With the calibrated band, the tool:
- scores every band count on the installed posts, using the optimizer's cost and the
  worst % of stall including friction;
- with `--relayout`, reruns the full post search.

**Cross-checks it prints:**
- **Rotation sensor:** degrees per crank degree, which should be 1.00. The model puts the
  sensor where stage 1 meets the middle tower.
- **Torque:** the motor's own torque estimate against the voltage model.

**Limits:**
- The sweep stops `SWEEP_MARGIN_DEG` short of `Lift::MAX_ANGLE_DEG`, which is still a
  placeholder (100°) while the CAD travel is 108.2°. Set it from the robot so the sweep
  covers the top.
- Inertia is ignored. At 24°/s it is small, but sweep slowly.

## Model (`lift_model.json`)

Read from the Onshape assembly on 2026-11-23 through the REST API. Pivots come from
revolute-mate origins. Masses come from Onshape part masses, summed per rigid body
(parts joined by fastened mates). The travel comes from the document's
`1069A_lift_down.gltf` / `1069Aliftup.gltf` exports.

| | |
|---|---|
| Stage 1 | tower pivots 2.5 in apart; lower bars 4.5 in; long bar 10.5 in; upper bars 6.0 in, 3.0 in apart |
| Stage 2 | 13.5 in bars, 2.5 in apart, angle = 180 deg - theta (60T gear pair) |
| Travel | theta -44.4 deg (down, CAD pose) to 64.6 deg (up); the glTF down export is at -43.6 deg |
| Moving mass | 6.13 lb (end effector 2.42, middle tower 2.11) |
| Payload | 0.72 lb pin + cup, **estimated** from CAD volume; weigh a real one |

If the CAD changes, re-read the pivots and masses. The extraction was a one-off
script that grouped parts by mate connectivity.

## Limitations

- The band constants are the reference tool's #64/#32 presets, not measured on our
  bands. Band **counts** scale with them; post **locations** are much less sensitive.
  Check the count on the robot (the lift should float at mid-travel when carrying half
  a payload).
- The optimizer only checks interference in 2D (bar centrelines and the 60T gear
  `keepouts`). Its top pick, bands across the stage-2 bars, does NOT fit the robot once
  posts carry 1 in washers. On 2026-11-25 a separate 3D check, run against the glTF
  exports' part boxes over the whole travel, chose the layout that is in the CAD:
  8 #64 bands per side, double-wrapped, from the stage-1 lower bar (3.0 in from its
  tower pivot) to the long bar (1.0 in from its pivot, 0.5 in off centre), mounted
  outboard of the bars. It needs at most 32% of motor stall carrying a piece. The 3D
  check is not part of this tool yet.
- Friction and dynamics are ignored. This is a static balance only.
