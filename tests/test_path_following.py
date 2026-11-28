"""Path-following health checks over real robot logs in tests/logs/.

Each test encodes an invariant a healthy path follower should satisfy.
A FAILURE is evidence of a specific weakness in the control stack; the
assertion message names the code location responsible.

Each check's metric call, threshold and message live in log_analysis/checks.py, which
the log viewer's Findings panel also runs, so the two always agree. The docstring of
each check function there states the invariant.

Run:  pytest tests/test_path_following.py -v
"""

from __future__ import annotations

from pathlib import Path

import pytest

from log_analysis import checks
from log_analysis.parser import parse_log, trajectory_runs

LOG_DIR = Path(__file__).parent / "logs"
LOG_FILES = ["09122026-3.txt", "square.txt", "init.txt", "pikes.log", "erie.txt",
             "state.txt", "league_night_2.txt", "default.log",
             "initial_tuning.txt", "07132026.txt", "07132026-2.txt", "07132026-3.txt", "07132026-4.txt", "07132026-5.txt", "07132026-6.txt", "07132026-7.txt", "07132026-8.txt"]
# Logs from the path-following test suite (VexAutonomousPlanner/suite/manifest.yaml) are
# copied in as suite_<route>-<n>.txt and picked up automatically.
LOG_FILES += sorted(p.name for p in LOG_DIR.glob("suite_*.txt"))
# Boots that ran routes from the planner's traction_ab/ folder (the traction A/B and the
# tracking-wheel offset spins), picked up without copying them to suite_ names.
LOG_FILES += sorted(p.name for p in LOG_DIR.glob("[01]*.txt")
                    if b"trajectory 'traction_ab/" in p.read_bytes())

_cache: dict[str, list] = {}


def get_runs(name: str):
    if name not in _cache:
        path = LOG_DIR / name
        if not path.exists():
            pytest.skip(f"{name} not present")
        _cache[name] = trajectory_runs(parse_log(path))
    runs = _cache[name]
    if not runs:
        pytest.skip(f"{name}: no trajectory runs with control ticks")
    return runs


@pytest.fixture(params=LOG_FILES, ids=lambda n: n)
def log_runs(request):
    return request.param, get_runs(request.param)


def _assert(result: checks.CheckResult) -> None:
    """pytest's outcome for a shared check: skip with its reason, or assert its message."""
    if result.status == "skip":
        pytest.skip(result.message)
    assert result.passed, result.message


def _check(check_id: str, log_runs) -> None:
    name, runs = log_runs
    _assert(checks.run_check(check_id, name, runs))


def test_no_nan_in_control_pipeline(log_runs):
    """checks.no_nan_in_control_pipeline"""
    _check("no_nan_in_control_pipeline", log_runs)


def test_loop_period_holds_10ms(log_runs):
    """checks.loop_period_holds_10ms"""
    _check("loop_period_holds_10ms", log_runs)


def test_no_mid_run_odometry_stalls(log_runs):
    """checks.no_mid_run_odometry_stalls"""
    _check("no_mid_run_odometry_stalls", log_runs)


def test_cross_track_error_bounded(log_runs):
    """checks.cross_track_error_bounded"""
    _check("cross_track_error_bounded", log_runs)


def test_final_pose_error_bounded(log_runs):
    """checks.final_pose_error_bounded"""
    _check("final_pose_error_bounded", log_runs)


def test_heading_error_bounded(log_runs):
    """checks.heading_error_bounded"""
    _check("heading_error_bounded", log_runs)


def test_wheel_velocity_tracking(log_runs):
    """checks.wheel_velocity_tracking"""
    _check("wheel_velocity_tracking", log_runs)


def test_no_impossible_measured_velocities(log_runs):
    """checks.no_impossible_measured_velocities"""
    _check("no_impossible_measured_velocities", log_runs)


def test_voltage_saturation_low(log_runs):
    """checks.voltage_saturation_low"""
    _check("voltage_saturation_low", log_runs)


def test_no_creep_when_stopped(log_runs):
    """checks.no_creep_when_stopped"""
    _check("no_creep_when_stopped", log_runs)


def test_no_unexplained_pose_jumps(log_runs):
    """checks.no_unexplained_pose_jumps"""
    _check("no_unexplained_pose_jumps", log_runs)


def test_effective_track_width_consistent(log_runs):
    """checks.effective_track_width_consistent"""
    _check("effective_track_width_consistent", log_runs)


def test_dead_reckoned_actual_wheels_match_goal(log_runs):
    """checks.dead_reckoned_actual_wheels_match_goal"""
    _check("dead_reckoned_actual_wheels_match_goal", log_runs)


def test_commanded_wheel_path_is_delivered(log_runs):
    """checks.commanded_wheel_path_is_delivered"""
    _check("commanded_wheel_path_is_delivered", log_runs)


def test_commanded_rotation_is_delivered(log_runs):
    """checks.commanded_rotation_is_delivered"""
    _check("commanded_rotation_is_delivered", log_runs)


def test_cross_track_error_not_one_sided(log_runs):
    """checks.cross_track_error_not_one_sided"""
    _check("cross_track_error_not_one_sided", log_runs)


def test_no_unintended_reverse_driving(log_runs):
    """checks.no_unintended_reverse_driving"""
    _check("no_unintended_reverse_driving", log_runs)


def test_encoder_consistency(log_runs):
    """checks.encoder_consistency"""
    _check("encoder_consistency", log_runs)


def test_encoder_columns_are_integral(log_runs):
    """checks.encoder_columns_are_integral"""
    _check("encoder_columns_are_integral", log_runs)


def test_tracking_wheels_read_every_tick(log_runs):
    """checks.tracking_wheels_read_every_tick"""
    _check("tracking_wheels_read_every_tick", log_runs)


def test_vertical_tracking_wheel_direction(log_runs):
    """checks.vertical_tracking_wheel_direction"""
    _check("vertical_tracking_wheel_direction", log_runs)


def test_drive_slip_against_tracking_wheel(log_runs):
    """checks.drive_slip_against_tracking_wheel"""
    _check("drive_slip_against_tracking_wheel", log_runs)


def test_pose_follows_vertical_wheel(log_runs):
    """checks.pose_follows_vertical_wheel"""
    _check("pose_follows_vertical_wheel", log_runs)


def test_tracking_wheel_offsets_match_config(log_runs):
    """checks.tracking_wheel_offsets_match_config"""
    _check("tracking_wheel_offsets_match_config", log_runs)


def test_spin_pivot_same_both_ways(log_runs):
    """checks.spin_pivot_same_both_ways"""
    _check("spin_pivot_same_both_ways", log_runs)


def test_spin_commands_no_creep(log_runs):
    """checks.spin_commands_no_creep"""
    _check("spin_commands_no_creep", log_runs)


def test_spin_delivers_planned_rate(log_runs):
    """checks.spin_delivers_planned_rate"""
    _check("spin_delivers_planned_rate", log_runs)


def test_distance_integral_drift_bounded(log_runs):
    """checks.distance_integral_drift_bounded"""
    _check("distance_integral_drift_bounded", log_runs)


def test_mp_ramsete_agreement(log_runs):
    """checks.mp_ramsete_agreement"""
    _check("mp_ramsete_agreement", log_runs)


def test_turning_gain_matches_straight_gain(log_runs):
    """checks.turning_gain_matches_straight_gain"""
    _check("turning_gain_matches_straight_gain", log_runs)


def test_steady_state_velocity_gain_near_unity(log_runs):
    """checks.steady_state_velocity_gain_near_unity"""
    _check("steady_state_velocity_gain_near_unity", log_runs)


def test_drivetrain_sides_symmetric(log_runs):
    """checks.drivetrain_sides_symmetric"""
    _check("drivetrain_sides_symmetric", log_runs)


def test_wheel_setpoints_feasible(log_runs):
    """checks.wheel_setpoints_feasible"""
    _check("wheel_setpoints_feasible", log_runs)


def test_saturation_cost_bounded(log_runs):
    """checks.saturation_cost_bounded"""
    _check("saturation_cost_bounded", log_runs)


def test_distance_resets_are_small_corrections(log_runs):
    """checks.distance_resets_are_small_corrections"""
    _check("distance_resets_are_small_corrections", log_runs)


def _distread_logs() -> list[str]:
    """Imported logs carrying the per-tick DISTREAD line (firmware from 2026-09-30 on).

    Only <MMDDYYYY>-<boot>.txt names dated 2026-09-30 or later are opened, and only
    their first 256 KB: the line is logged from the first control tick.
    """
    out = []
    for p in sorted(LOG_DIR.glob("*-*.txt")):
        stem = p.stem.split("-")[0]
        if len(stem) != 8 or not stem.isdigit():
            continue
        if (stem[4:], stem[:2], stem[2:4]) < ("2026", "09", "30"):
            continue
        with open(p, "rb") as fh:
            if b"DISTREAD" in fh.read(256 * 1024):
                out.append(p.name)
    return out


@pytest.mark.parametrize("name", _distread_logs() or ["(no DISTREAD logs)"])
def test_offline_wall_math_matches_firmware(name):
    """checks.offline_wall_math_matches_firmware"""
    runs = get_runs(name)
    _assert(checks.run_check("offline_wall_math_matches_firmware", name, runs))


def _drivectl_logs() -> list[str]:
    """Imported boot logs carrying the per-tick DRIVECTL line (firmware from 2026-11-11 on),
    so the DRIVECTL / raw-IMU checks below also judge competition-route boots, not only
    the suite. Same scan as _distread_logs: dated names only, first 256 KB."""
    out = []
    for p in sorted(LOG_DIR.glob("*-*.txt")):
        stem = p.stem.split("-")[0]
        if len(stem) != 8 or not stem.isdigit():
            continue
        if (stem[4:], stem[:2], stem[2:4]) < ("2026", "11", "11"):
            continue
        with open(p, "rb") as fh:
            if b"DRIVECTL" in fh.read(256 * 1024):
                out.append(p.name)
    return out


# LOG_FILES (every one of which predates DRIVECTL today, so these skip) plus any newer
# boot that logs it.
DRIVECTL_LOG_FILES = LOG_FILES + [n for n in _drivectl_logs() if n not in LOG_FILES]


@pytest.fixture(params=DRIVECTL_LOG_FILES, ids=lambda n: n)
def drivectl_runs(request):
    return request.param, get_runs(request.param)


def test_drivectl_terms_add_up(drivectl_runs):
    """checks.drivectl_terms_add_up"""
    _check("drivectl_terms_add_up", drivectl_runs)


def test_drivectl_demand_matches_voltages(drivectl_runs):
    """checks.drivectl_demand_matches_voltages"""
    _check("drivectl_demand_matches_voltages", drivectl_runs)


def test_sample_index_steps_one_per_tick(drivectl_runs):
    """checks.sample_index_steps_one_per_tick"""
    _check("sample_index_steps_one_per_tick", drivectl_runs)


def test_raw_imu_matches_pose_heading(drivectl_runs):
    """checks.raw_imu_matches_pose_heading"""
    _check("raw_imu_matches_pose_heading", drivectl_runs)
