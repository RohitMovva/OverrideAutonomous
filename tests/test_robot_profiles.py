"""Each log is judged against the robot that wrote it (log_analysis/robot_config.py).

The 2026-11-28 rebuild ("robot4") logs "ROBOT id=robot4" at boot; logs without the line
are the old robot's ("planes"), judged by frozen copies of its config.hpp and main.cpp in
log_analysis/legacy/planes/. Run from the repo root:

    tests/.venv/bin/python -m pytest tests/test_robot_profiles.py -q
"""

import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))

from log_analysis import metrics, robot_config as rc  # noqa: E402
from log_analysis.health_parser import parse_health_log  # noqa: E402
from log_analysis.parser import parse_log  # noqa: E402

REPO = Path(__file__).resolve().parents[1]


def test_both_robots_have_a_profile():
    assert rc.DEFAULT_ROBOT == "planes"
    assert rc.CURRENT_ROBOT == "robot4"
    assert set(rc.PROFILES) == {"planes", "robot4"}
    assert rc.profile(None) is rc.PROFILES["planes"]
    assert rc.profile("robot4") is rc.PROFILES["robot4"]


def test_the_old_robot_profile_is_its_tagged_sources():
    old = rc.PROFILES["planes"]
    assert old.drive_ports == {"L": [-14, -16], "R": [12, 15]}
    assert set(old.reset_sensors) == {"front", "left", "right"}
    assert old.reset_sensors["front"] == (0.0, 4.75, 5.75)
    assert old.lateral_wheel_offset == pytest.approx(4.12)
    assert old.odom_motors is None  # every motor, as the old analysis read them


def test_the_current_profile_is_parsed_from_the_current_sources():
    new = rc.PROFILES["robot4"]
    main = (REPO / "src" / "main.cpp").read_text()
    for name, side in (("left_mg", "L"), ("right_mg", "R")):
        body = re.search(rf"pros::MotorGroup\s+{name}\s*\(\s*\{{([^}}]*)\}}", main).group(1)
        assert new.drive_ports[side] == [int(p) for p in re.findall(r"-?\d+", body)]
        assert len(new.drive_ports[side]) == 3   # 11W, 5.5W, 11W
    assert set(new.reset_sensors) == {"back", "left", "right"}
    assert new.reset_sensors["back"][0] == 180.0
    assert new.odom_motors == {"L": [0, 2], "R": [0, 2]}  # the 5.5W (index 1) left out
    assert new.lateral_wheel_offset == 0.0 and new.vertical_wheel_offset == 0.0


@pytest.mark.parametrize("name", rc.SHARED_DRIVE_MODEL)
def test_shared_drive_model_constants_still_agree(name):
    """The module-level constants are the current robot's, used for every log. When the
    new robot is re-tuned and one of these changes, this fails: route that constant's
    consumers through robot_config.profile(run.robot) instead, then drop it from
    SHARED_DRIVE_MODEL."""
    old, new = rc.PROFILES["planes"].constants, rc.PROFILES["robot4"].constants
    assert old.get(name) == pytest.approx(new.get(name)), (
        f"{name}: planes {old.get(name)} vs robot4 {new.get(name)}")


def _write_log(path: Path, robot_line: bool):
    lines = [
        "[00:00:00.000] [INFO] Logger initialized successfully",
        "[00:00:00.002] [LOG] BUILD epoch=1 stamp=Nov 28 2026 12:00:00",
    ]
    if robot_line:
        lines.append("[00:00:00.002] [LOG] ROBOT id=robot4")
    lines += [
        "[00:00:00.100] [LOG] Robot initialized",
        "[00:00:00.200] [LOG] DRIVEHEALTH driver L0 port=-12 tempC=30 curMA=100 W=1.0 eff=50 ovt=0",
        "[00:00:01.000] [LOG] Initial pose: 0.0 0.0 0.0",
        "[00:00:01.010] [LOG] Pose: 0.0 0.0 0.0",
    ]
    path.write_text("\n".join(lines) + "\n")


@pytest.mark.parametrize("robot_line, expected", [(True, "robot4"), (False, "planes")])
def test_parsers_tag_each_log_with_its_robot(tmp_path, robot_line, expected):
    log = tmp_path / "boot.txt"
    _write_log(log, robot_line)
    sessions = parse_log(log)
    assert sessions[0].robot == expected
    assert sessions[0].runs[0].robot == expected
    assert parse_health_log(log)[0].robot == expected


def test_wall_geometry_follows_the_robot():
    pose = (0.0, 0.0, 0.0)   # facing +x: back sensor faces the -x wall
    assert metrics.wall_estimate(pose, "back", 30.0, robot="robot4") is not None
    assert metrics.wall_estimate(pose, "back", 30.0, robot="planes") is None   # no back sensor
    assert metrics.wall_estimate(pose, "front", 30.0, robot="planes") is not None


def test_new_robot_encoder_agreement_ignores_the_5_5w_motors():
    class Tick:
        def __init__(self, left, right):
            self.left_positions, self.right_positions = left, right

    class FakeRun:
        robot = "robot4"
        # The 11W motors agree; the 5.5W (index 1) counts in its own units
        ticks = [Tick([i * 10.0, i * 3.0, i * 10.0], [i * 10.0, i * 3.0, i * 10.0]) for i in range(50)]

    ed = metrics.encoder_disagreement(FakeRun())
    for side in ("left", "right"):
        assert ed[side]["motors"] == 2
        assert ed[side].get("net_divergence_ticks", 0.0) == pytest.approx(0.0)


def test_robot_line_format_matches_the_firmware():
    """main.cpp logs "ROBOT id=%s" with Config::ROBOT_ID; the parsers read it with
    robot_config.ROBOT_LINE_RE and the id must have a profile."""
    main = (REPO / "src" / "main.cpp").read_text()
    fmt = re.search(r'logger->log\("(ROBOT [^"]*)"', main).group(1)
    config = (REPO / "include" / "config.hpp").read_text()
    robot_id = re.search(r'ROBOT_ID\s*=\s*"(\w+)"', config).group(1)
    line = fmt.replace("%s", robot_id)
    m = rc.ROBOT_LINE_RE.match(line)
    assert m and m.group(1) == robot_id and robot_id in rc.PROFILES
