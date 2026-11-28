# Log viewer

A desktop viewer for the robot's SD-card logs (`tests/logs/`): pick runs in a
Library, overlay them on the field, and scrub one shared cursor through the field,
the plot lanes, the metrics, the raw log lines and the failing checks. It looks like
the path planner because it imports the planner's own theme, title bar, collapsible
sections and field images from the `VexAutonomousPlanner` checkout beside this repo,
and its numbers come from the same `tests/log_analysis/` code as `run_analysis.py`
and the pytest invariants.

## Run

### WSL

From the `OverrideAutonomous/` root:

```bash
tests/.venv/bin/python -m log_viewer                  # tests/logs
tests/.venv/bin/python -m log_viewer --logs DIR       # another folder
tests/.venv/bin/python -m log_viewer --frame native   # or custom: force the window frame
```

Requirements (in `tests/requirements.txt`, installed in `tests/.venv`): PyQt6, numpy,
pyqtgraph 0.14.0, pyqtdarktheme-fork 2.3.6 (the planner's theme needs it), and the
VexAutonomousPlanner checkout beside this repo. No YAML library: the robot size is read
from the planner's `config.yaml` by a small parser in `planner_bridge.py`.

### Windows

The "Log Viewer" Start-menu and desktop shortcuts run `log_viewer/windows/launcher.pyw`
from this WSL repo (over `\\wsl.localhost`) with the Windows Python. Create or remove
them from WSL at the `OverrideAutonomous/` root:

```bash
/mnt/c/Users/<you>/AppData/Local/Python/pythoncore-3.14-64/python.exe \
    "$(wslpath -w log_viewer/windows/install.py)"            # add --remove to delete them
```

`--remove` leaves `%LOCALAPPDATA%\LogViewer`; delete that folder by hand to drop the
copied code, venv and cache too. Each launch (see the launcher's docstring):

1. mirrors, only what changed (robocopy `/MIR`), to `%LOCALAPPDATA%\LogViewer\app`:
   `log_viewer/` (without `.cache/` and `tests/`), `tests/log_analysis/`,
   `tests/import_logs.py`, the firmware files `tests/log_analysis` reads relative to
   itself (`include/config.hpp`, `include/utilities/math/units.hpp`, `src/main.cpp`,
   `include/hardware/chainbar.hpp`), and from the WSL planner checkout `src/gui/`,
   `src/utilities/`, `assets/` (without `demo_images`) and `config.yaml` into
   `app\planner`;
2. keeps a uv venv (`%LOCALAPPDATA%\LogViewer\venv`) on exactly the versions WSL's
   `tests/.venv` has for the launcher's `ROOTS` (pyqt6, numpy, pyqtgraph,
   pyqtdarktheme-fork) and their dependencies, on WSL's Python minor version;
   `tests/requirements.txt` is the fallback when WSL's venv cannot be read;
3. starts `pythonw -m log_viewer` from the copy with the logs read live from
   `\\wsl.localhost\...\tests\logs` (never copied), the cache in
   `%LOCALAPPDATA%\LogViewer\cache` and the card at its real WSL mount point (from
   `/etc/sdcard.conf`'s `MOUNT_POINT`, default `/mnt/wsl/sdcard`) through `\\wsl.localhost`;
4. if that version exits with an error within 12 s, says so and starts the last one
   that did start (`last_good`).

Logs: `%LOCALAPPDATA%\LogViewer\launcher.log` (launches, copy and install times),
`viewer_start.log` (the viewer's stderr) and `cache\viewer.log` (the app's own log).
A new third-party import in `log_viewer/` or `tests/log_analysis/` must be added to
`ROOTS`, to `tests/requirements.txt` and to `tests/.venv`; a new file read relative to
the code must be added to the launcher's mirror (`mirror_plan` / `file_plan`).

### Startup and background work

First launch indexes the log folder: the window opens at once with every log under its
route (from each file's first 20 KB; over `\\wsl.localhost` the heads that miss a
0.3 s budget are read by a thread pool after the window shows) and a spawn process
pool fills in the runs (about 8-14 s for 1,460 logs on Windows over
`\\wsl.localhost`). Both are cached, so later launches only list the folder. A run is
parsed the first time it is opened (~0.2 s per MB) and its arrays cached; reopening is
instant. After the index passes, a low-priority process pool (`metrics_scan.py`,
`os.nice(10)` on Linux, `BELOW_NORMAL_PRIORITY_CLASS` on Windows, at most 2 workers)
fills the Library's "Max xt" for every run, newest logs first (about 70 s for 700 logs
on Windows), and caches it in the index. Closing the window stops every pool; no worker
process outlives it.

## Tour

The field is the centre; the Library docks left, the Run, Findings and Notes docks
tab on the right, Lanes and Events tab at the bottom. Docks move, float and close;
the layout, shown lanes, field options, Library filters, expanded rows, selected runs
and playback speed are remembered (Qt per-user settings, "Team 1069A / Log Viewer").
View > Reset Layout puts the docks back.

### Library

Every log as route -> day -> boot -> run. Checking a run selects it (several runs of a
route overlay everywhere, each in its own colour, stable while selected); clicking a
run focuses it (the Notes dock edits the focused run); double-clicking shows it alone;
a boot with several runs has its own checkbox. Columns: the run-end badge, duration,
**Max xt** (worst cross-track error in inches, the Run panel's "Cross-track max",
filled in the background) and warnings / errors. The badge says how the run ended.
Firmware from 2026-11-11 logs a `COMPSTATE` line on every competition-mode change, and
then the badge is exact: **done** (the firmware logged "Trajectory following
completed"), **field** (field control or the switch disabled the robot, or went to
driver control, before the route finished; the tooltip says which and when, "ended by
field control (disabled) at 9.8 s"), **stop** (the driver pressed X) or **lost** (the log
ends mid-run with no state line: power loss, a crash or an unflushed log). Older logs
have no state lines, so it is a guess from the duration: **done**, **time** (ran to the
15 s / 60 s limit or the route's planned length without completing) or **cut** (stopped
before both). The same firmware logs its build stamp (`BUILD`, the link time): a run's
tooltip shows it ("firmware Nov 11 2026 14:03:22 (build 1794405802)") and the search
matches it, so "which runs had build X" is one search (`14:03:22`, `nov 11 2026` or the
build number). Filters: search (routes, logs, runs, tags, note text and build stamp),
Completed, Warnings, Empty boots (boots with no trajectory run), a date range, a Tag
filter and Hide excluded. Run rows show a star, a note marker and tag chips from the
Notes dock; excluded runs are struck through. Clear unchecks everything.

### Field

The theme-tinted Override field (Auto picks the skills field for skills routes) with
each run's planned path and trace, a robot footprint per run at the cursor (size from
the planner's `config.yaml` `robot.width` / `robot.length`), and markers for actions
(diamonds), distance resets (crosses) and warnings. Colour by run, cross-track error,
voltage saturation or speed. Hovering a trace moves the cursor. The wheel zooms about
the pointer, never further out than the whole field nor past its edges; View > Fit
Field to Window (Ctrl+0) and Fit to Runs (Ctrl+9, Z) refit it. Robot Preview (Ctrl+R)
toggles the footprints (always shown while playing). The playback bar below has
restart, play, a scrub slider and speed (0.1x to 4x). The pointer's field position
shows in the status bar's left corner, as in the planner (`x  -44.89   y  -14.22 in`,
in the log frame described next).

Coordinates: logs are inches/radians in the robot's math frame (origin at the field
centre, +y up the screen, theta CCW). The planner draws +y down and exports `y * -12`,
so a route node at planner (x, y) logs as (x, -y). The field view plots log coordinates
in a y-up view with the image unflipped, so routes look as in the planner.

### Lanes

The selected runs' signals as stacked lanes on one time axis, drawn like the planner's
Motion dock. The lanes share the dock's height (a scrollbar only below 70 px a lane).
The wheel zooms time about the pointer, a horizontal scroll or a drag pans, a
double-click or Whole run shows the whole of the longest run; each lane fits y to the
data in view. Hovering moves the cursor; each lane's pill shows every run's value at
the cursor. With 2+ runs, Mean ± σ draws the mean (dotted) and ±1 standard deviation
band per series.

The toolbar (`widgets/lane_toolbar.py`) follows the Motion dock: back to start, play,
Robot Preview, then one toggle button per lane with its colour dot (pressed = shown).
Every path-following lane and any lane currently shown has a button; each subsystem
group is a menu button listing its lanes, with a count when some are on ("Lift · 1").
When the dock is narrow the lowest-priority items move into More.

Colours: with one run shown each series has its own hue (left cyan, right purple; a
setpoint or target is its series' hue dimmed and dashed), from the tables in
`palette.py`, and the pill colours each value to match. With two or more runs the run
colour is the encoding and series differ by tone and line style.

The Lanes button picks the lanes, grouped: Path following (cross-track, along-track
and heading error, wheel velocity (both sides, and each side alone), voltage, position
error, speed; cross-track, heading and wheel velocity shown by default) and the subsystem groups, all hidden by default: Lift, Roller /
intake, Chainbar, Drive health, Wall sensors, Odometry internals, Drive controller. Subsystem lanes read
streams `RunData` does not carry (LIFTDBG, ROLLERDBG / ROLLEROPT, CHAINDBG,
DRIVEHEALTH, TRACKWHEEL...); turning one on parses those logs once in a worker (the
lane reads "loading" meanwhile) and caches the result.

Drive controller (firmware from 2026-11-11, the `DRIVECTL` line; all off by default):
Left / Right demand vs applied (the voltage applied, solid, against the controller's
demand before desaturation, dashed, with the ±127 rail as dashed reference lines and the
spans where the demand went over it shaded), Integral term (`kI × integral` per wheel,
with the clamp ±5·kI as reference lines: sitting on it is wind-up), Scrub feedforward,
and Samples behind plan (elapsed 10 ms ticks minus how far the sample index advanced:
flat = on the plan's clock, a ramp = a hold or lag; `wait_lift` hold ticks shaded).
Odometry internals gains Raw IMU vs pose heading (heading change since the run start,
unwrapped, deg CCW: pose theta against the raw `TRACKWHEEL imu=` rotation negated and
scaled by the run's `imuScale`) and Pose − IMU heading (their difference, ~0), and its
Left / Right wheel feedforward / feedback lanes are filled from `DRIVECTL`.

A lane whose stream a log does not carry says so instead of "no data": "not logged by
this log's firmware (needs DRIVECTL, firmware from 2026-11-11)" in the lane (the pill
reads "not logged by this firmware"), and the lane's toggle and menu entry are dimmed
(muted dots, italic, the reason in the tooltip) while no selected run's log has it; they
still turn on. Every subsystem lane names its stream the same way (LIFTDBG, ROLLERDBG /
ROLLEROPT, CHAINDBG, DRIVEHEALTH, DISTREAD, TRACKWHEEL, with the date each first appears
in `tests/logs`), from the streams the index found in each log (`Lane.streams`,
`index_scan.STREAM_SINCE`). State lanes (lift state and mode, claw target, roller state,
chainbar pose) draw steps with the state names as y labels and in the readout; event
series draw a vertical tick with a hover label; shaded spans mark e.g. saturation or
route stops (with several runs, one thin strip per run).

### Run

The selected runs' metrics side by side (from `log_analysis.metrics`, so they match
`run_analysis.py`), in collapsible sections: Tracking, Heading, Wheels and saturation,
Timing, Events and resets (with the run end, exact from `COMPSTATE` when logged, and the
firmware Build, "11/11 14:03", full stamp in the tooltip; "–" before 2026-11-11). The run that did worst is marked in each row; when every
run is the same route a σ and range column follow. A strip shows each run's values at
the cursor.

### Events

What the robot said, in time order: the selected runs' raw log lines (each run's
window, optionally the lines before and after it), classified into categories, merged
across runs by time since run start and tinted with the run colour. `BUILD` lines are
Init / route, `COMPSTATE` lines their own Comp state category (shown by default: they
say why a run ended), `DRIVECTL` is per-tick telemetry. Per-tick telemetry
is hidden by default; the Categories menu and the Errors / Warnings / Actions chips
turn streams on and off, Runs hides a run. An action dump is one row with its decoded
slots; identical consecutive lines fold into one row with a count. The row nearest the
cursor is highlighted and followed (Follow; scrolling by hand pauses it); clicking or
arrowing to a row moves the cursor. Search (Ctrl+F with the dock focused; Enter /
Shift+Enter for next / previous, regex and case options).

### Findings

The log invariants as pass / fail rows per selected run: rows are checks, columns the
runs; a cell shows the check's headline number, bold red when it fails and plain when
it passes (`–` not applicable, italic amber `error` could not evaluate, `…` checking).
With 2+ runs an "in" column counts the failing runs and the rows group into failures
common to every run (systematic), failures in only some runs (run-to-run), failures
judged in only one run, passes and not applicable;
"Group by subsystem" groups them as the test files do. Selecting a cell shows the
check's message, measured value against its threshold, the firmware location it names,
the pytest test that asserts it and the failing spans; double-click, Jump to failure or
a span link moves the cursor there, Previous / Next step through the spans. Drive checks are
judged per run; health, lift, roller and chainbar checks over the whole log, as pytest
does, so their spans may fall outside the selected run.

The checks are `tests/log_analysis/checks.py`, the same functions the pytest files
call, so the viewer and pytest cannot disagree. They run in a spawn process pool (two
workers, shut down after 20 s idle) and are cached per log.

### Notes

A note and tags for the focused run (the one last clicked in the Library, checked or
not) and a note for its whole boot; Star and Exclude are quick toggles, common tags
are offered as chips. With several runs selected, a list shows each one's tags and
note, and a tag can be added to or removed from all of them. Edits autosave after a
short pause (and on focus out, run switch and quit).

Notes live in `run_notes.json` **in the log folder** (`tests/logs/run_notes.json`), or
where `$LOG_VIEWER_NOTES` points: not in the cache, so clearing it keeps them, and the
WSL and Windows runs share one file. It is keyed by log file name + run label, written
atomically with sorted keys (small git diffs), and re-read before each write so two
viewers editing different runs do not lose each other's notes. `tests/logs/` is
gitignored, so commit it once with `git add -f tests/logs/run_notes.json`; later
changes are then tracked as usual.

### Import from Card

File > Import from Card (Ctrl+I, also on the toolbar) is enabled when the card is
mounted. The dialog reads the card in a worker thread and lists the boots not yet
imported (boot, size, program, route, runs, length, warnings) with the
already-imported count. Import copies the ticked boots one at a time with
`tests/import_logs.py`'s `import_new` (same names, hash dedupe and legacy splitting as
the CLI), with progress and a Stop that lands between files. Unreadable files (a
damaged FAT chain) are reported with their readable byte count and the healthy ones
still import. "Move imported boots to logs/imported/ on the card" is offered unticked
(disabled on a read-only card). Afterwards the index is refreshed and Show newest run
checks the newest run. The card is `$LOG_VIEWER_CARD` (default `/mnt/sdcard`); on
Windows the launcher sets it, and without it the action is disabled with a tooltip
saying why.

## Keyboard shortcuts (the path planner's, where the action is the same)

| keys | action |
|---|---|
| Ctrl+1 … Ctrl+6 | show / hide Library, Run, Lanes, Events, Findings, Notes |
| Ctrl+R | Robot Preview on the field (always shown while playing) |
| Ctrl+0 / Ctrl+9 (or Z) | fit the field / fit the selected runs |
| Ctrl+= (or Ctrl++) / Ctrl+- | zoom the field in / out |
| Ctrl+Space | play / pause, from anywhere |
| Space | play / pause, with the field or lanes focused |
| Left / Right, Shift+Left / Shift+Right | step one tick / ten ticks (field or lanes focused) |
| Home / End | cursor to the start / end (field or lanes focused) |
| Esc | clear the hover label and focus |
| Ctrl+O, Ctrl+F | search the Library (Ctrl+F in the Events dock searches its lines) |
| F5 / Ctrl+I | rescan logs / import from the card |
| Ctrl+Q | quit |

## Locations and environment variables

Every location comes from `paths.py`, each with an environment variable, so the code
can run from a copy (the Windows launcher) while the logs stay in WSL:

| variable | what | default |
|---|---|---|
| `LOG_VIEWER_LOG_DIR` | robot logs (`--logs` sets it) | `<repo>/tests/logs` |
| `LOG_VIEWER_ANALYSIS` | folder containing the `log_analysis` package and `import_logs.py` | `<repo>/tests` |
| `LOG_VIEWER_PLANNER` | VexAutonomousPlanner checkout (`src/`, `assets/`, `config.yaml`) | `<repo>/../VexAutonomousPlanner` |
| `LOG_VIEWER_CACHE` | caches and `viewer.log` | `log_viewer/.cache` (gitignored) |
| `LOG_VIEWER_VIEW_STATE` | INI file for the window layout | Qt per-user settings ("Team 1069A/Log Viewer") |
| `LOG_VIEWER_CARD` | SD card mount point (Import from Card) | `/mnt/sdcard` |

Outside `paths.py`: `LOG_VIEWER_NOTES` (`notes_store.py`) moves `run_notes.json`; the
planner's `PATH_PLANNER_FRAME=native|custom` (or `--frame`) forces the window frame and
`PATH_PLANNER_CURSOR_SIZE` sets the WSLg cursor size (default 16).

## Caches

All under the cache folder (`log_viewer/.cache/`, on Windows
`%LOCALAPPDATA%\LogViewer\cache`). Every entry is keyed by the log's file *name + size
+ mtime*, never its path, so a cache stays valid however the folder is reached, and a
changed log is simply re-read.

| file | what | invalidated by |
|---|---|---|
| `index.json` | the Library index: heads, runs, how each ended, Max xt | `INDEX_VERSION` (`log_index.py`) |
| `runs/<log>-<fp>.npz` | parsed runs (`RunData` arrays) | `RUN_CACHE_VERSION` (`run_data.py`) |
| `subsystems/<log>-<fp>.npz` | subsystem streams for the subsystem lanes | `SUBSYS_CACHE_VERSION` (`lanes/subsystem_data.py`) |
| `findings/<log>-<fp>.json` | check results per log | `checks.CHECKS_VERSION` + `ENGINE_VERSION` (`panels/findings_engine.py`) |
| `field_<image>_<strength>_<tint>_<mtime>_v<N>.png` | the theme-tinted field image | `TINT_CACHE_VERSION` (`widgets/field_view.py`), theme tint, image mtime |
| `viewer.log` | the app's log (INFO) | - |

File > Clear Run Cache empties `runs/`. To clear everything, close the viewer and
delete the cache folder; it is rebuilt on the next launch (`run_notes.json` is not in
it). Bump the version constant when what a cache stores changes.

## Package layout

| module | what |
|---|---|
| `__main__.py`, `app.py` | entry point (`--logs`, `--frame`): logging, planner theme, app-wide style, QApplication, window. Nothing runs at import (spawned workers re-import `__main__` as `__mp_main__`) |
| `paths.py` | every location + env overrides (stdlib only) |
| `planner_bridge.py` | the planner's `gui.theme`, `gui.title_bar`, `gui.polygons`, `gui.section.Section`, `utilities.field_scale`, `utilities.field_tint`, the team icon and `robot_size()` from its `config.yaml` |
| `context.py` | `ViewerContext`: what panels, lanes and actions may use |
| `index_scan.py` | stdlib-only head / detail scans of one log (worker processes), run-end states |
| `log_index.py` | `LogIndex` (cached two-tier index), `RunKey`, `RunInfo`, `IndexBuilder` (process pool), `HeadScanner` (thread pool), `MetricsFiller` (Max xt pool) |
| `metrics_scan.py` | worker for the Max xt pass (low priority) |
| `run_data.py` | `RunData` (numpy arrays per tick + events + metrics), `RunCache` (npz on disk) |
| `selection.py` | `Selection` (checked runs, colours, focus), `RunLoader` (worker threads) |
| `timeline.py` | `Timeline`: the one shared cursor, playback, speed |
| `palette.py` | run colours (8, from the theme's cyan and purple) |
| `view_state.py` | QSettings store |
| `main_window.py` | docks, menus, shortcuts, wiring, layout persistence, shutdown |
| `notes_store.py` | `run_notes.json`: per-run notes and tags, shared by Notes, Library and import |
| `notes_widgets.py` | flow layout and tag chips for the Notes dock |
| `card_import.py` | Import from Card action (`card_available`, `run_import`) |
| `card_scan.py` | Qt-free card preview and one-file-at-a-time import over `tests/import_logs.py` |
| `card_dialog.py` | the Import from Card dialog |
| `widgets/library.py` | Library dock (tree, filters, badges, notes chips) |
| `widgets/field_view.py` | field, traces, footprints, markers, colour-by, tint cache |
| `widgets/lanes_view.py` | Lanes dock (QPainter chart, the planner's Motion dock layout) |
| `widgets/run_panel.py` | Run dock (metrics in sections, worst run marked, values at cursor) |
| `widgets/transport.py` | playback bar |
| `widgets/style.py` | app-wide QSS and table look, combo popup widths, `PriorityRow` toolbars |
| `lanes/__init__.py` | lane registry: `Lane`, `Series`, `LANE_MODULES`, prepare hooks, `spans()` |
| `lanes/path_following.py` | the built-in lanes from `RunData` arrays |
| `lanes/subsystems.py` | loads the subsystem lane modules below |
| `lanes/subsystem_data.py` | parse a log's subsystem streams once, cache, slice per run (`prepare`) |
| `lanes/subsystem_series.py` | small `Series` helpers |
| `lanes/lift.py`, `roller.py`, `chainbar.py`, `drive_health.py`, `walls.py`, `odometry.py`, `controller.py` | the subsystem lane groups (`controller`: DRIVECTL, from `RunData` arrays) |
| `panels/__init__.py` | `PANELS`: the extension docks, in View-menu order |
| `panels/base.py` | `ViewerPanel` base class and its hooks |
| `panels/events.py`, `events_parse.py`, `events_model.py`, `events_flow.py` | Events dock, Qt-free line reader / classifier, row builder + table model, chip layout |
| `panels/findings.py`, `findings_engine.py`, `findings_runner.py` | Findings dock, Qt-free evaluation + disk cache, process-pool runner |
| `panels/notes.py` | Notes dock |
| `windows/launcher.pyw`, `windows/install.py` | Windows launcher and shortcut installer (stdlib only) |
| `tests/` | pytest suite |

## Extending

### Data every extension sees

- `RunKey(log, label)`: a run's identity (`"10242026-169.txt"`, `"s0r0"`).
- `RunData` (`run_data.py`): `run.key`, `run.route`, `run.completed`,
  `run.log_path` (raw log), `run.t0` (log time of `t = 0`, the first tick),
  `run.t_start_abs` / `run.t_end_abs` (the run's window in log time; a raw line
  stamped `t_abs` sits at cursor time `t_abs - run.t0`), arrays `run.t`,
  `run["x"]`, `run["cross"]`... (listed in the module docstring), events
  `run.actions`, `run.resets`, `run.warnings`, `run.errors` (cursor-time based),
  `run.metrics`, `run.extras` (scratch dict), helpers `index_at(t)`,
  `value_at(name, t)`, `pose_at(t)`.
- `ViewerContext` (`context.py`): `ctx.runs()`, `ctx.selection` (`keys()`,
  `color(key)`, `hex(key)`, `focus`; signals `runs_changed`, `focus_changed`),
  `ctx.timeline` (`time`, `duration`; signal `changed`), `ctx.index`,
  `ctx.log_path(key)`, `ctx.cache_dir`; actions `ctx.set_cursor(t)`,
  `ctx.select_run(key, exclusive=False)`, `ctx.deselect_run(key)`,
  `ctx.focus_run(key)`, `ctx.status(msg, ms)`, `ctx.refresh_index()`.

### Add a lane

Return `Lane`s from a module's `lanes()`: a new subsystem group is a module beside
`lanes/lift.py` added to `_MODULES` in `lanes/subsystems.py`; a new top-level module
goes in `LANE_MODULES` (`lanes/__init__.py`). Nothing in the Lanes dock changes.

```python
Lane(id, title, unit, series, group="Lift", visible=False,
     y_range=None, ref_lines=(0.0,), prepare=None, fmt="{:.2f}", description="",
     categories=None, tones=False, streams=(), needs="")
Series(name, t, y, style="solid"|"dash"|"dot", band=True, shade=(), events=(),
       categories=None, shade_color=None, tone=None)
```

`Lane(..., streams=("drivectl",), needs="")`: the `index_scan.STREAMS` the lane reads;
when no shown run's log has one it says "not logged by this log's firmware (needs ...)"
(from `index_scan.STREAM_SINCE`, or `needs=`) and its toggle is dimmed. A new stream
gets a marker in `STREAMS` and a `STREAM_SINCE` entry (bump `INDEX_VERSION`).

`series(run) -> list[Series]` runs on the UI thread on every selection change (slice
arrays only; return `[]` for no data). `prepare(run)` runs once per run in a worker
thread, only while a lane naming it is shown: parse the raw log there and keep results
in `run.extras`. A subsystem stream belongs in `lanes/subsystem_data.py` (one parse
per log, cached; bump `SUBSYS_CACHE_VERSION`) with `subsystem_data.prepare` as the
lane's `prepare`. Times are on `run.t`'s axis (a series may use its own sample times);
`lanes.spans(t, mask)` builds `shade` spans; `categories` makes a state lane; `events`
draws ticks; `tones` gives each series a lightness step of the run colour. Lane ids are
stored in the saved layout, so keep them stable.

### Add a panel

Subclass `panels.base.ViewerPanel` in a module under `panels/` and add
`(module, class name)` to `PANELS` in `panels/__init__.py`. Set `TITLE`, `DOCK_ID`
(stable: saved layouts refer to it) and `AREA` (`"left"`, `"right"`, `"bottom"`; the
dock starts tabbed behind that area's built-in dock). The window builds it as
`Cls(ctx)` and calls three hooks on the UI thread (exceptions caught and logged):

```python
def on_runs_changed(self, runs: list[RunData]) -> None
def on_cursor_changed(self, t: float) -> None      # up to 60 Hz while playing
def on_focus_changed(self, key: RunKey | None) -> None
```

An optional `shutdown()` is called on close: stop timers and pools there. Slow work
goes to a worker (Findings uses a spawn pool; a module a spawned worker imports must
not import Qt at import time). Files go under `self.ctx.cache_dir` with
`newline="\n"`. A panel module that fails to import is logged and skipped.

### Add a check

Checks live in `tests/log_analysis/checks.py` (standard library only). Register a
function with the `@check(id, title, group, data=..., threshold=..., source=...,
unit=...)` decorator; `id` is the pytest test name without `test_`, `data` is `drive`
(`fn(name, runs, labels=None)`, judged per run) or `health` / `lift` / `roller` /
`optical` / `chainbar` (judged over the log), and it returns a `CheckResult` (`_ok`,
`_fail` with `Span`s in log time, `_skip`). Then add the thin wrapper to the test file
for its `data` (`_TEST_FILES`: `test_path_following.py`, `test_health.py`,
`test_lift.py`, `test_roller.py`, `test_chainbar.py`):

```python
def test_my_check(log_runs):
    """checks.my_check"""
    _check("my_check", log_runs)
```

The Findings dock picks it up from `REGISTRY`. Bump `CHECKS_VERSION` whenever a check,
its message or its spans change, so cached viewer results are dropped. A check that
reads a firmware file must also be mirrored by the Windows launcher (`FIRMWARE_FILES`).

## Tests

Headless, about 35 s, never touch the real cache or Qt settings (`tests/conftest.py`
points them at temporary ones). From the `OverrideAutonomous/` root:

```bash
QT_QPA_PLATFORM=offscreen tests/.venv/bin/python -m pytest log_viewer/tests tests/test_import_logs.py -q
```

The launcher's pure logic is tested on Linux (`tests/test_windows_launcher.py`); the
Windows run itself is checked from Windows (run the launcher with Windows Python and
read `launcher.log`, `viewer_start.log` and `cache\viewer.log`). Offscreen Qt on
Windows has no fonts unless `QT_QPA_FONTDIR=C:\Windows\Fonts` is set.
