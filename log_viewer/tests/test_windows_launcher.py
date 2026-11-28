"""The Windows launcher's pure logic (log_viewer/windows/launcher.pyw), on Linux: what is
mirrored and left out, the pins taken from WSL's venv, the environment the viewer gets,
path translation. Plus the slow-share startup path of the index (one listing, a head
budget, the background head scanner). The launcher itself is checked from Windows."""

from __future__ import annotations

import importlib.machinery
import importlib.util
import os
from pathlib import Path, PureWindowsPath

import pytest

from log_viewer import index_scan, paths
from log_viewer.log_index import HeadScanner, LogIndex

from .conftest import SUITE, wait_until

WINDOWS = paths.PACKAGE / "windows"
REPO = PureWindowsPath(r"\\wsl.localhost\Ubuntu\home\tihor\Projects\Robotics\OverrideAutonomous")


def _load(name, file):
    loader = importlib.machinery.SourceFileLoader(name, str(file))
    spec = importlib.util.spec_from_loader(name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def launcher():
    return _load("lv_launcher_test", WINDOWS / "launcher.pyw")


def test_launcher_is_standard_library_only():
    import ast

    tree = ast.parse((WINDOWS / "launcher.pyw").read_text(encoding="utf-8"))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(a.name.split(".")[0] for a in node.names)
        elif isinstance(node, ast.ImportFrom):
            names.add((node.module or "").split(".")[0])
    import sys

    assert names <= set(sys.stdlib_module_names) | {"__future__"}, names


def test_distro_and_unc_paths(launcher):
    assert launcher.wsl_distro(REPO) == "Ubuntu"
    assert launcher.wsl_distro(r"\\wsl$\Debian\home\x") == "Debian"
    assert launcher.wsl_distro("/home/x") == "Ubuntu"
    assert launcher.unc_path("/mnt/wsl/sdcard", "Ubuntu") == r"\\wsl.localhost\Ubuntu\mnt\wsl\sdcard"
    assert launcher.unc_path("/", "Ubuntu") == r"\\wsl.localhost\Ubuntu"


def test_card_mount_point_from_sdcard_conf(launcher):
    conf = '# comment\nUSB_HARDWARE_ID="05e3:0749"\n\nMOUNT_POINT="/mnt/wsl/card2"\nCOMPAT_LINK="/mnt/sdcard"\n'
    assert launcher.card_mount_point(conf) == "/mnt/wsl/card2"
    assert launcher.card_mount_point(None) == "/mnt/wsl/sdcard"  # no conf: the default
    assert launcher.card_mount_point("MOUNT_POINT=relative\n") == "/mnt/wsl/sdcard"


def test_mirror_plan_copies_code_not_caches_tests_or_logs(launcher):
    repo, planner, app = Path("/r/OA"), Path("/r/VAP"), Path("/app")
    plan = {str(src.relative_to(src.anchor)): (dst, set(x)) for src, dst, x in
            launcher.mirror_plan(repo, planner, app)}
    assert plan["r/OA/log_viewer"] == (app / "log_viewer", {".cache", "tests", "__pycache__", ".pytest_cache"})
    assert plan["r/OA/tests/log_analysis"][0] == app / "tests" / "log_analysis"
    assert plan["r/VAP/src/gui"][0] == app / "planner" / "src" / "gui"
    assert plan["r/VAP/src/utilities"][0] == app / "planner" / "src" / "utilities"
    assert plan["r/VAP/assets"] == (app / "planner" / "assets", {"demo_images"})
    # Never the logs, the venvs or the whole tests folder
    assert not any("logs" in k or ".venv" in k or k.endswith("OA/tests") for k in plan)


def test_firmware_files_land_where_robot_config_looks(launcher):
    """robot_config.py reads parents[2]/include/... and parents[2]/src/main.cpp."""
    repo, app = Path("/r/OA"), Path("/app")
    files = dict(launcher.file_plan(repo, app))
    robot_config = app / "tests" / "log_analysis" / "robot_config.py"
    root = robot_config.parents[1].parent
    assert files[repo / "include" / "config.hpp"] == root / "include" / "config.hpp"
    assert files[repo / "include/utilities/math/units.hpp"] == root / "include/utilities/math/units.hpp"
    assert files[repo / "src" / "main.cpp"] == root / "src" / "main.cpp"
    assert files[repo / "tests" / "import_logs.py"] == app / "tests" / "import_logs.py"
    # planner_bridge.robot_size() reads <planner root>/config.yaml (LOG_VIEWER_PLANNER)
    assert files[Path("/r/VexAutonomousPlanner/config.yaml")] == app / "planner" / "config.yaml"
    assert files[repo / "include/hardware/chainbar.hpp"] == root / "include/hardware/chainbar.hpp"
    # ...and those are every firmware file log_analysis reads (a source location in a
    # message or docstring is text, not a read: only parents[...] paths are)
    import re

    read = set()
    for py in (paths.REPO / "tests" / "log_analysis").glob("*.py"):
        text = py.read_text(encoding="utf-8")
        if "parents[2]" in text:
            read |= set(re.findall(r'"(\w+\.(?:hpp|cpp))"', text))
    assert read == {Path(f).name for f in launcher.FIRMWARE_FILES}, read
    for f in launcher.FIRMWARE_FILES:
        assert (paths.REPO / f).is_file(), f


def test_robocopy_command(launcher):
    cmd = launcher.robocopy_command(Path("a"), Path("b"), (".cache", "tests"))
    assert cmd[:4] == ["robocopy", "a", "b", "/MIR"]
    assert cmd[cmd.index("/XD") + 1: cmd.index("/XF")] == [".cache", "tests"]


def _dist(site, folder, name, requires=(), extra_lines=()):
    d = site / f"{folder}.dist-info"
    d.mkdir(parents=True)
    lines = ["Metadata-Version: 2.1", f"Name: {name}", *[f"Requires-Dist: {r}" for r in requires],
             *extra_lines, "", "Requires-Dist: body-text-is-not-a-header"]
    (d / "METADATA").write_text("\n".join(lines), encoding="utf-8")


def test_pins_are_the_viewers_packages_at_wsl_versions(launcher, tmp_path):
    site = tmp_path / "tests" / ".venv" / "lib" / "python3.14" / "site-packages"
    _dist(site, "pyqt6-6.12.0", "PyQt6", ["PyQt6-sip (>=13.13, <14)", "PyQt6-Qt6 (>=6.12.0, <6.13.0)"])
    _dist(site, "pyqt6_qt6-6.12.0", "PyQt6-Qt6")
    _dist(site, "pyqt6_sip-13.13.0", "PyQt6_sip")
    _dist(site, "numpy-2.5.1", "numpy")
    _dist(site, "pyqtgraph-0.14.0", "pyqtgraph", ["numpy>=1.25.0", "colorama"])
    _dist(site, "colorama-0.4.6", "colorama")
    _dist(site, "pyqtdarktheme_fork-2.3.6", "PyQtDarkTheme-fork", ["darkdetect (>=0.7)"])
    _dist(site, "darkdetect-0.8.0", "darkdetect",
          ["pyobjc-framework-Cocoa ; (platform_system == \"Darwin\") and extra == 'macos-listener'"])
    _dist(site, "pytest-9.1.1", "pytest", ["pluggy", "iniconfig"])
    _dist(site, "pluggy-1.6.0", "pluggy")
    _dist(site, "matplotlib-3.11.1", "matplotlib", ["numpy"])
    _dist(site, "pip-25.1.1", "pip")
    pins = launcher.wsl_pins(tmp_path)
    assert pins == ["colorama==0.4.6", "darkdetect==0.8.0", "numpy==2.5.1", "pyqt6==6.12.0",
                    "pyqt6_qt6==6.12.0", "pyqt6_sip==13.13.0", "pyqtdarktheme_fork==2.3.6",
                    "pyqtgraph==0.14.0"]
    assert launcher.wsl_pins(tmp_path / "missing") == []  # -> tests/requirements.txt


def test_real_wsl_venv_pins_every_root(launcher):
    if not (paths.REPO / "tests" / ".venv").is_dir():
        pytest.skip("no tests/.venv")
    names = {launcher.normalize(p.split("==")[0]) for p in launcher.wsl_pins(paths.REPO)}
    assert {launcher.normalize(r) for r in launcher.ROOTS} <= names
    assert not names & {"pytest", "matplotlib", "pip"}


def test_fallback_requirements_keep_only_the_viewers_lines(launcher):
    text = "pytest\nmatplotlib\nnumpy\n# viewer\npyqt6\npyqtgraph==0.14.0\npyqtdarktheme-fork==2.3.6  # x\n"
    assert launcher.fallback_requirements(text) == [
        "numpy", "pyqt6", "pyqtgraph==0.14.0", "pyqtdarktheme-fork==2.3.6"]


def test_python_version_from_pyvenv_cfg(launcher, tmp_path):
    (tmp_path / "tests" / ".venv").mkdir(parents=True)
    (tmp_path / "tests" / ".venv" / "pyvenv.cfg").write_text("home = /usr/bin\nversion = 3.15.1\n")
    assert launcher.wsl_python_version(tmp_path) == "3.15"
    assert launcher.wsl_python_version(tmp_path / "none") == launcher.DEFAULT_PYTHON


def test_install_stamp(launcher, tmp_path):
    req, stamp = tmp_path / "r.lock", tmp_path / "stamp"
    req.write_text("numpy==2.5.1\n")
    assert launcher.needs_install(req, stamp)
    stamp.write_text(launcher.requirements_hash(req))
    assert not launcher.needs_install(req, stamp)
    req.write_text("numpy==2.5.2\n")
    assert launcher.needs_install(req, stamp)


def test_viewer_environment(launcher):
    app = PureWindowsPath(r"C:\Users\x\AppData\Local\LogViewer\app")
    base = {"PATH": "p", "LOG_VIEWER_VIEW_STATE": "stale.ini", "PYTHONPATH": "x"}
    env = launcher.viewer_environment(app, REPO, base=base, card=r"\\wsl.localhost\Ubuntu\mnt\wsl\sdcard")
    assert env["LOG_VIEWER_LOG_DIR"] == str(REPO / "tests" / "logs")  # live from WSL
    assert env["LOG_VIEWER_ANALYSIS"] == str(app / "tests")  # the copy, beside include/
    assert env["LOG_VIEWER_PLANNER"] == str(app / "planner")
    assert env["LOG_VIEWER_CACHE"] == str(launcher.CACHE)
    assert env["LOG_VIEWER_CARD"] == r"\\wsl.localhost\Ubuntu\mnt\wsl\sdcard"
    assert env["PATH_PLANNER_WSL_DISTRO"] == "Ubuntu"
    assert "LOG_VIEWER_VIEW_STATE" not in env and "PYTHONPATH" not in env
    assert env["PATH"] == "p"
    assert set(paths.ALL_ENV) - {"LOG_VIEWER_VIEW_STATE"} <= set(env)


def test_installer_shortcut_runs_the_launcher():
    install = _load("lv_install_test", WINDOWS / "install.py")
    fields = install.shortcut_fields(Path("icon.ico"))
    assert fields["ARGS"] == f'"{WINDOWS / "launcher.pyw"}"'
    assert fields["ICON"] == "icon.ico"
    assert install.NAME == "Log Viewer"
    assert (install.launcher.planner_repo(install.launcher.REPO) / "assets" / "team_icon.ico").is_file()


def test_launcher_and_installer_write_unix_line_endings():
    """Every text file the launcher writes passes newline="\\n" (Windows would write CRLF)."""
    import re

    for name in ("launcher.pyw", "install.py"):
        for line in (WINDOWS / name).read_text(encoding="utf-8").splitlines():
            writes = ".write_text(" in line or re.search(r"\.open\([^)]*\"[wa]\"", line)
            if writes:
                assert 'newline="\\n"' in line, (name, line)


# ---- the index over a slow share
def test_list_logs_is_one_listing_with_sizes(tmp_path):
    for name in ("a.txt", "b.log", ".imported.json", "splitter.py", "c"):
        (tmp_path / name).write_text("xy", encoding="utf-8")
    (tmp_path / "d_split").mkdir()
    listed = index_scan.list_logs(tmp_path)
    assert [n for n, _s, _m in listed] == ["a.txt", "b.log", "c"]
    st = (tmp_path / "a.txt").stat()
    assert listed[0] == ("a.txt", 2, st.st_mtime_ns)
    assert index_scan.list_logs(tmp_path / "missing") == []


def test_head_budget_leaves_heads_for_the_background(qapp, log_folder, tmp_path):
    idx = LogIndex(log_folder, tmp_path / "idx.json").refresh(head_budget_s=-1.0)
    assert len(idx.entries) == 3 and sorted(idx.heads_pending) == sorted(SUITE)
    assert all(e.route_head is None for e in idx.entries.values())
    idx.save()  # entries without a head are not cached as if complete
    assert LogIndex(log_folder, tmp_path / "idx.json").refresh().stats["scanned"] == 3

    batches, done = [], []
    scanner = HeadScanner(idx)
    scanner.updated.connect(batches.append)
    scanner.finished.connect(lambda: done.append(True))
    scanner.start()
    wait_until(lambda: done, timeout=30)
    assert idx.heads_pending == []
    assert {e.route_head for e in idx.entries.values()} == {"suite/cruise_8ft"}
    assert sorted(n for b in batches for n in b) == sorted(SUITE)


def test_window_reads_heads_in_the_background_then_details(qapp, log_folder, fresh_cache, monkeypatch):
    from log_viewer import main_window
    from log_viewer.context import ViewerContext

    monkeypatch.setattr(main_window, "HEAD_BUDGET_S", -1.0)  # as over \\wsl.localhost
    w = main_window.MainWindow(ViewerContext(LogIndex(log_folder)), restore=False)
    try:
        assert len(w.ctx.index.entries) == 3  # listed at once, before any head is read
        wait_until(lambda: not w.heads.running and not w.builder.running
                   and not w.ctx.index.pending(), timeout=60)
        assert w.ctx.index.heads_pending == []
        assert {e.route_head for e in w.ctx.index.entries.values()} == {"suite/cruise_8ft"}
        wait_until(lambda: len(w.library._run_items) == 3)
    finally:
        w.close()


def test_spawned_child_imports_cleanly_without_stdout(tmp_path):
    """The index's spawn pool re-imports log_viewer.__main__ as __mp_main__; under
    pythonw there is no stdout or stderr, and nothing may run at import."""
    import subprocess
    import sys

    code = ("import sys, runpy; sys.stdout = sys.stderr = None; "
            "runpy.run_module('log_viewer', run_name='__mp_main__'); "
            "import log_viewer.index_scan; assert 'PyQt6' not in sys.modules; "
            "open(sys.argv[1], 'w').write('ok')")
    flag = tmp_path / "ok"
    env = {k: v for k, v in os.environ.items() if k != "QT_QPA_PLATFORM"}
    result = subprocess.run([sys.executable, "-c", code, str(flag)], cwd=str(paths.REPO), env=env,
                            capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr
    assert flag.read_text() == "ok"
