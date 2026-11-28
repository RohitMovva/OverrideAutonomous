"""The 2026-11-11 log lines (BUILD, COMPSTATE, DRIVECTL, TRACKWHEEL imu=) end to end.

No real log has them until the firmware is built and flashed, so these run on a real log
with the lines inserted by tests/make_synthetic_log.py, and guard the format: the
firmware's format strings are read out of the C++ source and must be the generator's and
the parser's, and a line rendered from them must parse.

Run:  tests/.venv/bin/python -m pytest tests/test_drivectl.py -q
"""
from __future__ import annotations

import math
import re
from pathlib import Path

import pytest

import make_synthetic_log as synth
from log_analysis import checks, metrics
from log_analysis.parser import end_summary, parse_log, trajectory_runs

REPO = Path(__file__).resolve().parents[1]
LOG_DIR = Path(__file__).parent / "logs"
SRC_LOG = "suite_cruise_8ft-1.txt"        # short single run with TRACKWHEEL lines
HOLD_LOG = "10242026-73.txt"              # one run with three wait_lift holds
NEW_CHECKS = ("drivectl_terms_add_up", "drivectl_demand_matches_voltages",
              "sample_index_steps_one_per_tick", "raw_imu_matches_pose_heading")

pytestmark = pytest.mark.skipif(not (LOG_DIR / SRC_LOG).exists(), reason=f"{SRC_LOG} not present")


# ---------------------------------------------------------------- format strings


def _format(text: str, head: str) -> str:
    """The C format string (adjacent literals joined) that starts with ``head``: the
    first such literal with a conversion in it, so a quoted mention in a comment is
    passed over."""
    for m in re.finditer(r'"' + re.escape(head) + r'(?:[^"\\]|\\.)*"\s*(?:"(?:[^"\\]|\\.)*"\s*)*',
                         text):
        fmt = "".join(re.findall(r'"((?:[^"\\]|\\.)*)"', m.group(0)))
        if "%" in fmt:
            return fmt
    raise AssertionError(f"no format string starting {head!r}")


def _cpp(rel: str) -> str:
    return (REPO / rel).read_text(encoding="utf-8")


def _comment_text(rel: str) -> str:
    """parser.py's comment lines with the '#' stripped, so literals there can be read."""
    return "\n".join(line.strip()[1:] for line in _cpp(rel).splitlines()
                     if line.strip().startswith("#"))


FIRMWARE_FORMATS = {
    "BUILD": ("include/utilities/build_stamp.hpp", "BUILD ", synth.BUILD_FMT),
    "COMPSTATE": ("src/main.cpp", "COMPSTATE ", synth.COMPSTATE_FMT),
    "DRIVECTL": ("src/hardware/robot.cpp", "DRIVECTL ", synth.DRIVECTL_FMT),
}


@pytest.mark.parametrize("kind", sorted(FIRMWARE_FORMATS))
def test_generator_and_parser_comment_use_the_firmware_format(kind):
    path, head, generator_fmt = FIRMWARE_FORMATS[kind]
    cpp = _format(_cpp(path), head)
    assert cpp == generator_fmt, f"{path} format changed: update make_synthetic_log.py and parser.py"
    assert _format(_comment_text("tests/log_analysis/parser.py"), head) == cpp, \
        "the format comment beside parser.py's patterns is stale"


def test_trackwheel_imu_field_matches_firmware():
    cpp = _format(_cpp("src/navigation/odometry.cpp"), "TRACKWHEEL ")
    assert cpp.endswith(synth.TRACKWHEEL_IMU_SUFFIX)
    assert _format(_comment_text("tests/log_analysis/parser.py"), "TRACKWHEEL ") == cpp


def _render(fmt: str, values: tuple) -> str:
    # Python's % takes the firmware's printf conversions used here (%d %u %f %.2f %s)
    return fmt % values


def test_line_rendered_from_the_cpp_formats_parses(tmp_path):
    """A log written with the firmware's own format strings parses into every field."""
    build = _render(_format(_cpp("include/utilities/build_stamp.hpp"), "BUILD "),
                    (1794405802, "Nov  1 2026 09:05:07"))
    comp = _format(_cpp("src/main.cpp"), "COMPSTATE ")
    drive = _format(_cpp("src/hardware/robot.cpp"), "DRIVECTL ")
    track = _format(_cpp("src/navigation/odometry.cpp"), "TRACKWHEEL ")
    lines = [
        f"[00:00:00.001] [LOG] {build}",
        "[00:00:00.100] [LOG] Robot initialized",
        "[00:00:01.000] [LOG] " + _render(comp, ("autonomous", 6, 1, 1, 0, 0)),
        "[00:00:01.000] [LOG] Build config: wheelBase=11.350 imuScale=1.005643",
        f"[00:00:01.000] [LOG] {build}",
        "[00:00:01.000] [LOG] Initial pose: 0.000000 0.000000 0.000000",
        "[00:00:01.010] [LOG] " + _render(track, (1.0, 2.0, 0.1, 0.0, 0.1, 1, 1, -12.5)),
        "[00:00:01.010] [LOG] Pose: 0.100000 0.000000 0.000000",
        "[00:00:01.010] [LOG] " + _render(drive, (3, 5, 1, 30.5, -31.25, 1.5, -2.0, 0.25, -0.5,
                                                  12.0, 200.0, -145.25, 0)),
        "[00:00:01.010] [LOG] Voltages: 127 -127",
        "[00:00:01.020] [LOG] " + _render(comp, ("disabled", 7, 1, 1, 1, 0)),
    ]
    log = tmp_path / "rendered.txt"
    log.write_text("\n".join(lines) + "\n", encoding="utf-8")
    sessions = parse_log(log)
    s = sessions[0]
    assert (s.build_epoch, s.build_stamp) == (1794405802, "Nov  1 2026 09:05:07")
    assert [c.mode for c in s.comp_states] == ["autonomous", "disabled"]
    assert s.comp_states[1].fields == {"status": 7, "connected": 1, "auton": 1, "disabled": 1,
                                       "field": 0}
    run = s.runs[0]
    assert run.build_stamp == "Nov  1 2026 09:05:07" and run.build_config["imuScale"] == 1.005643
    tk = run.ticks[0]
    assert (tk.sample_index, tk.sample_row, tk.hold, tk.ctl_override) == (3, 5, 1, 0)
    assert (tk.ff_left, tk.ff_right, tk.fb_left, tk.fb_right) == (30.5, -31.25, 1.5, -2.0)
    assert (tk.int_left, tk.int_right, tk.ang_ff) == (0.25, -0.5, 12.0)
    assert (tk.demand_left, tk.demand_right) == (200.0, -145.25)
    assert tk.imu_rotation == -12.5 and tk.tracking_wheel["vok"] == 1
    assert (tk.voltage_left, tk.voltage_right) == (127, -127)
    assert run.end_reason == "disabled" and run.end_t == pytest.approx(1.02)


def test_generator_lines_match_parser_patterns(tmp_path):
    """Every line the generator inserts is read by the parser (none is silently dropped)."""
    out = tmp_path / "s.txt"
    info = synth.synthesize(SRC_LOG, out)
    text = out.read_text(encoding="utf-8")
    n_drivectl = text.count("] DRIVECTL ")
    assert n_drivectl == info["ticks"] > 100
    runs = trajectory_runs(parse_log(out))
    assert sum(tk.sample_index is not None for r in runs for tk in r.ticks) == n_drivectl
    assert sum(tk.imu_rotation is not None for r in runs for tk in r.ticks) == len(runs[0].ticks)


# ---------------------------------------------------------------- parser

@pytest.fixture(scope="module")
def synthetic(tmp_path_factory):
    d = tmp_path_factory.mktemp("synth")
    paths = {}
    for end in ("completed", "disabled", "log_end"):
        paths[end] = d / f"synth_{end}.txt"
        synth.synthesize(SRC_LOG, paths[end], end=end)
    if (LOG_DIR / HOLD_LOG).exists():
        paths["hold"] = d / "synth_hold.txt"
        synth.synthesize(HOLD_LOG, paths["hold"], end="completed")
    paths["nan_imu"] = d / "synth_nan_imu.txt"
    synth.synthesize(SRC_LOG, paths["nan_imu"], imu_nan_every=7)
    return paths


def test_build_stamp_on_session_and_run(synthetic):
    s = parse_log(synthetic["completed"])[-1]
    assert s.build_stamp == synth.DEFAULT_STAMP and s.build_epoch == synth.DEFAULT_EPOCH
    assert all(r.build_stamp == synth.DEFAULT_STAMP for r in s.runs)


@pytest.mark.parametrize("end, reason, text", [
    ("completed", "completed", "completed at"),
    ("disabled", "disabled", "ended by disable at"),
    ("log_end", "log_end", "log ends with no state line"),
])
def test_run_end_reason(synthetic, end, reason, text):
    run = parse_log(synthetic[end])[-1].runs[-1]
    assert run.end_reason == reason
    assert text in end_summary(run)
    if reason != "completed":
        # the cut is 60% of the way through a ~2.7 s run
        assert 1.0 < run.end_t - run.t_start < 2.5


def test_old_log_parses_as_before():
    """An old log gains no new values: no stamp, no states, no DRIVECTL fields, and the
    end of an unfinished run stays unknown."""
    sessions = parse_log(LOG_DIR / SRC_LOG)
    s = sessions[-1]
    assert s.build_stamp is None and s.comp_states == []
    run = s.runs[-1]
    assert run.completed and run.end_reason == "completed"
    assert all(tk.sample_index is None and tk.demand_left is None and tk.imu_rotation is None
               and tk.ff_left is None for tk in run.ticks)
    assert end_summary(type(run)(t_start=0.0)) == "end unknown (firmware before COMPSTATE)"


def test_drivectl_fills_feedforward_and_feedback(synthetic):
    run = trajectory_runs(parse_log(synthetic["completed"]))[0]
    tk = [t for t in run.ticks if t.sample_index is not None][20]
    assert None not in (tk.ff_left, tk.ff_right, tk.fb_left, tk.fb_right, tk.int_left,
                        tk.ang_ff, tk.demand_left, tk.demand_right)
    names = dict(tk.numeric_fields())
    for f in ("ff_left", "fb_right", "int_left", "ang_ff", "demand_right"):
        assert f in names
    assert "imu_rotation" not in names   # nan by design on a failed read


def test_failed_imu_reads_are_not_control_nans(synthetic):
    runs = trajectory_runs(parse_log(synthetic["nan_imu"]))
    assert any(tk.imu_rotation is not None and math.isnan(tk.imu_rotation) for tk in runs[0].ticks)
    assert checks.run_check("no_nan_in_control_pipeline", "nan_imu", runs).status == "pass"
    r = checks.run_check("raw_imu_matches_pose_heading", "nan_imu", runs)
    assert r.status == "pass", r.message


def test_lift_waits_and_hold_ticks(synthetic):
    if "hold" not in synthetic:
        pytest.skip(f"{HOLD_LOG} not present")
    run = trajectory_runs(parse_log(synthetic["hold"]))[0]
    assert len(run.lift_waits) == 3
    holds = [tk for tk in run.ticks if tk.hold]
    assert holds and all(any(a <= tk.t and (b is None or tk.t <= b) for a, b in run.lift_waits)
                         for tk in holds)
    rep = metrics.sample_index_report(run)
    assert rep["hold_ticks"] == len(holds) and rep["behind_samples"] >= len(holds)


# ---------------------------------------------------------------- checks

@pytest.mark.parametrize("key", ["completed", "disabled", "log_end", "hold"])
@pytest.mark.parametrize("check_id", NEW_CHECKS)
def test_new_checks_pass_on_the_synthetic_log(synthetic, key, check_id):
    if key not in synthetic:
        pytest.skip(f"{HOLD_LOG} not present")
    runs = trajectory_runs(parse_log(synthetic[key]))
    r = checks.run_check(check_id, key, runs)
    assert r.status == "pass", r.message


@pytest.mark.parametrize("check_id", NEW_CHECKS)
def test_new_checks_skip_on_an_old_log(check_id):
    runs = trajectory_runs(parse_log(LOG_DIR / SRC_LOG))
    assert checks.run_check(check_id, SRC_LOG, runs).status == "skip"


def _corrupt(src: Path, dst: Path, fn) -> list:
    lines = src.read_text(encoding="utf-8").splitlines()
    lines = fn(lines)
    dst.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return trajectory_runs(parse_log(dst))


def _nth(lines, needle, n):
    return [i for i, line in enumerate(lines) if needle in line][n]


def test_terms_check_catches_a_logging_mistake(synthetic, tmp_path):
    def bump(lines):
        i = _nth(lines, "] DRIVECTL ", 50)
        lines[i] = re.sub(r"aff=(\S+)", lambda m: f"aff={float(m.group(1)) + 0.5:.2f}", lines[i])
        return lines
    runs = _corrupt(synthetic["completed"], tmp_path / "bad.txt", bump)
    r = checks.run_check("drivectl_terms_add_up", "bad", runs)
    assert r.status == "fail" and r.spans


def test_voltage_check_catches_a_desaturation_change(synthetic, tmp_path):
    def bump(lines):
        i = _nth(lines, "] Voltages: ", 80)
        a, b = re.search(r"Voltages: (-?\d+) (-?\d+)", lines[i]).groups()
        lines[i] = lines[i].replace(f"Voltages: {a} {b}", f"Voltages: {int(a) - 9} {b}")
        return lines
    runs = _corrupt(synthetic["completed"], tmp_path / "bad.txt", bump)
    assert checks.run_check("drivectl_demand_matches_voltages", "bad", runs).status == "fail"


def test_index_check_catches_a_skipped_sample(synthetic, tmp_path):
    runs = _corrupt(synthetic["completed"], tmp_path / "bad.txt",
                    lambda lines: [ln for k, ln in enumerate(lines)
                                   if k != _nth(lines, "] DRIVECTL ", 60)])
    r = checks.run_check("sample_index_steps_one_per_tick", "bad", runs)
    assert r.status == "fail" and "step" in r.message


def test_imu_check_catches_a_heading_mismatch(synthetic, tmp_path):
    def shift(lines):
        start = _nth(lines, "imu=", 150)
        for k in range(start, len(lines)):
            lines[k] = re.sub(r"imu=(\S+)", lambda m: f"imu={float(m.group(1)) + 1.0:f}", lines[k])
        return lines
    runs = _corrupt(synthetic["completed"], tmp_path / "bad.txt", shift)
    r = checks.run_check("raw_imu_matches_pose_heading", "bad", runs)
    assert r.status == "fail" and r.value == pytest.approx(math.radians(1.0) * 1.0, rel=0.02)


def test_desaturate_matches_firmware_cases():
    """metrics.desaturate against hand-worked calculateVoltages cases."""
    assert metrics.desaturate(50.4, 80.9) == (50, 80)
    assert metrics.desaturate(-50.4, -80.9) == (-50, -80)
    assert metrics.desaturate(200.0, 200.0) == (127, 127)
    # turn kept first: differential 40 survives, forward clamped into 87 headroom
    assert metrics.desaturate(160.0, 240.0) == (87 - 40, 127)
    assert metrics.desaturate(-300.0, 300.0) == (-127, 127)
