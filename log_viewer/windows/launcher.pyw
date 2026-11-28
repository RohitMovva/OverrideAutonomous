"""Start the log viewer on Windows from the code in WSL, updated on every launch.

The Start menu / desktop shortcut (log_viewer/windows/install.py) runs this file with
the Windows Python, straight from the WSL repo (\\\\wsl.localhost\\<distro>\\...), so
the launcher updates itself too. It follows the path planner's launcher
(VexAutonomousPlanner/tools/windows/launcher.pyw) but stands alone. Each launch:

1. copies what the viewer runs from WSL to %LOCALAPPDATA%\\LogViewer\\app, only what
   changed (robocopy /MIR; see ``mirror_plan``):

   - ``log_viewer/`` without its cache and tests;
   - ``tests/log_analysis/`` and ``tests/import_logs.py`` (the parsers and metrics,
     and the card import);
   - the firmware sources ``tests/log_analysis`` reads relative to its own files
     (``include/config.hpp``, ``include/utilities/math/units.hpp`` and
     ``src/main.cpp`` for ``robot_config.py``, ``include/hardware/chainbar.hpp`` for
     the chainbar checks in ``checks.py``), at the same relative place, or the robot
     constants silently fall back to defaults and the chainbar checks error;
   - from the planner checkout beside this repo, ``src/gui`` and ``src/utilities``
     (theme, title bar, section, polygons, field scale and tint), ``assets/`` (field
     images, team icon) and ``config.yaml`` (the robot's width and length for the
     field footprint, ``planner_bridge.robot_size``) into ``app\\planner``. These
     come from the WSL planner repo, not the planner's own Windows copy
     (%LOCALAPPDATA%\\PathPlanner\\app): that copy only exists once the planner has
     been launched on Windows and is only as new as its last launch, while WSL is
     what both apps are developed and tested in;

2. keeps a Windows virtual environment (%LOCALAPPDATA%\\LogViewer\\venv, made with uv)
   on exactly the versions WSL's tests/.venv has for the packages the viewer imports
   (``ROOTS`` and their dependencies, read from the dist-info folders), not the
   tests' pytest or matplotlib. Reinstalls only when those versions change;
   tests/requirements.txt is the fallback when WSL's venv cannot be read;

3. starts the viewer from the copy (``pythonw -m log_viewer``) with the logs read
   live from WSL (\\\\wsl.localhost\\...\\tests\\logs, never copied), the cache on the
   local disk (%LOCALAPPDATA%\\LogViewer\\cache) and the SD card at its WSL mount
   seen through \\\\wsl.localhost (``card_mount_point``);

4. if that version exits with an error within STARTUP_SECONDS, says so and starts the
   last version that did start (%LOCALAPPDATA%\\LogViewer\\last_good) instead. A
   version that starts becomes the new last good one.

What happened is written to %LOCALAPPDATA%\\LogViewer\\launcher.log, and the viewer's
own error output to viewer_start.log beside it (its log is cache\\viewer.log).

Standard library only: it runs before any environment exists.
"""

from __future__ import annotations

import ctypes
import datetime
import hashlib
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path, PurePosixPath

REPO = Path(__file__).resolve().parents[2]  # OverrideAutonomous, in WSL
HOME = Path(os.environ.get("LOCALAPPDATA", Path.home())) / "LogViewer"
APP = HOME / "app"
LAST_GOOD = HOME / "last_good"
VENV = HOME / "venv"
CACHE = HOME / "cache"
LOG = HOME / "launcher.log"
START_ERRORS = HOME / "viewer_start.log"
REQUIREMENTS_STAMP = VENV / "requirements.sha256"
PINS = HOME / "requirements.lock"  # WSL's versions, written each launch

#: What the viewer imports (pyqtdarktheme-fork through the planner's theme). Their
#: dependencies are pinned too; everything else in tests/.venv is not the viewer's.
ROOTS = ("pyqt6", "numpy", "pyqtgraph", "pyqtdarktheme-fork")
DEFAULT_PYTHON = "3.14"
# A version that is still running (or exited cleanly) this long after starting has
# started; one that exits with an error sooner has not
STARTUP_SECONDS = 12
EXCLUDE_FILES = ("*.pyc",)
CACHE_DIRS = ("__pycache__", ".pytest_cache")
#: Files tests/log_analysis reads relative to itself (parents[2] of tests/log_analysis):
#: robot_config.py the first three, checks.py chainbar.hpp
FIRMWARE_FILES = ("include/config.hpp", "include/utilities/math/units.hpp", "src/main.cpp",
                  "include/hardware/chainbar.hpp")
DEFAULT_CARD = "/mnt/wsl/sdcard"  # MOUNT_POINT in VexAutonomousPlanner/tools/sdcard
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)


def log(message: str) -> None:
    HOME.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now().isoformat(timespec="seconds")
    with LOG.open("a", encoding="utf-8", newline="\n") as f:
        f.write(f"{stamp}  {message}\n")


def message_box(text: str, error: bool = False) -> None:
    flags = 0x10 if error else 0x30  # MB_ICONERROR / MB_ICONWARNING
    try:
        ctypes.windll.user32.MessageBoxW(0, text, "Log Viewer", flags)
    except Exception:
        pass


# ---- paths
_UNC = re.compile(r"^[\\/]{2}(?:wsl\.localhost|wsl\$)[\\/]([^\\/]+)", re.IGNORECASE)


def wsl_distro(repo=REPO) -> str:
    """The distro name in \\\\wsl.localhost\\<distro>\\..."""
    m = _UNC.match(str(repo))
    return m.group(1) if m else "Ubuntu"


def unc_path(linux_path: str, distro: str) -> str:
    """/mnt/wsl/sdcard -> \\\\wsl.localhost\\<distro>\\mnt\\wsl\\sdcard"""
    parts = [p for p in PurePosixPath(linux_path).parts if p != "/"]
    return "\\\\wsl.localhost\\" + "\\".join([distro, *parts])


def card_mount_point(conf_text: str | None) -> str:
    """The card's real mount point in WSL, from /etc/sdcard.conf's MOUNT_POINT.

    Not /mnt/sdcard: that is a symlink (COMPAT_LINK), and Windows cannot follow a WSL
    symlink through \\\\wsl.localhost. The mount itself lives under /mnt/wsl, which is
    shared across WSL's mount namespaces, so it shows through \\\\wsl.localhost (the
    Windows planner reads the card the same way)."""
    for line in (conf_text or "").splitlines():
        m = re.match(r"""^\s*MOUNT_POINT\s*=\s*["']?([^"'\s#]+)""", line)
        if m and m.group(1).startswith("/"):
            return m.group(1)
    return DEFAULT_CARD


def card_dir(distro: str) -> str:
    try:
        text = Path(unc_path("/etc/sdcard.conf", distro)).read_text(encoding="utf-8")
    except OSError:
        text = None
    return unc_path(card_mount_point(text), distro)


def planner_repo(repo=REPO) -> Path:
    return Path(repo).parent / "VexAutonomousPlanner"


# ---- copying
def mirror_plan(repo: Path, planner: Path, app: Path) -> list:
    """(source folder, destination folder, excluded folder names) for robocopy."""
    return [
        (repo / "log_viewer", app / "log_viewer", (".cache", "tests", *CACHE_DIRS)),
        (repo / "tests" / "log_analysis", app / "tests" / "log_analysis", CACHE_DIRS),
        (planner / "src" / "gui", app / "planner" / "src" / "gui", CACHE_DIRS),
        (planner / "src" / "utilities", app / "planner" / "src" / "utilities", CACHE_DIRS),
        (planner / "assets", app / "planner" / "assets", ("demo_images",)),
    ]


def file_plan(repo: Path, app: Path, planner: Path | None = None) -> list:
    """(source, destination) of the single files copied beside the folders."""
    planner = planner or planner_repo(repo)
    files = [repo / "tests" / "import_logs.py"] + [repo / f for f in FIRMWARE_FILES]
    return ([(src, app / src.relative_to(repo)) for src in files]
            + [(planner / "config.yaml", app / "planner" / "config.yaml")])


def robocopy_command(source: Path, dest: Path, exclude_dirs=CACHE_DIRS) -> list:
    """Mirror source into dest, copying only what changed."""
    return [
        "robocopy", str(source), str(dest), "/MIR",
        "/XD", *exclude_dirs, "/XF", *EXCLUDE_FILES,
        "/R:1", "/W:1", "/NJH", "/NJS", "/NP", "/NFL", "/NDL",
    ]


def mirror(source: Path, dest: Path, exclude_dirs=CACHE_DIRS) -> bool:
    """True when anything was copied or removed."""
    result = subprocess.run(robocopy_command(source, dest, exclude_dirs), capture_output=True,
                            text=True, creationflags=NO_WINDOW)
    if result.returncode >= 8:  # robocopy: 0-7 are kinds of success
        raise RuntimeError(f"Copying {source} failed (robocopy {result.returncode}):\n{result.stdout[-800:]}")
    return result.returncode & 3 != 0  # 1: files copied, 2: extra files removed


def same_file(src: Path, dst: Path) -> bool:
    try:
        a, b = src.stat(), dst.stat()
    except OSError:
        return False
    return a.st_size == b.st_size and a.st_mtime_ns == b.st_mtime_ns


def copy_code(repo: Path, app: Path, planner: Path | None = None) -> int:
    """Bring app up to date with WSL; the number of parts that changed."""
    planner = planner or planner_repo(repo)
    changed = 0
    for source, dest, excludes in mirror_plan(repo, planner, app):
        changed += mirror(source, dest, excludes)
    for src, dst in file_plan(repo, app, planner):
        if not src.is_file():
            continue  # robot_size() falls back to the planner's defaults
        if not same_file(src, dst):
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            changed += 1
    return changed


# ---- packages
def normalize(name: str) -> str:
    """PEP 503: "PyQt6_sip" -> "pyqt6-sip"."""
    return re.sub(r"[-_.]+", "-", name).lower()


def site_packages(repo: Path) -> list:
    return sorted((Path(repo) / "tests" / ".venv" / "lib").glob("python*/site-packages"))


def read_dist_infos(site: Path) -> dict:
    """normalized name -> (folder name, version, [required names]) for every dist-info
    folder. Requirements that only apply to an extra are left out."""
    out = {}
    for info in sorted(Path(site).glob("*.dist-info")):
        folder_name, _, version = info.name[: -len(".dist-info")].rpartition("-")
        if not folder_name or not version:
            continue
        requires = []
        try:
            text = (info / "METADATA").read_text(encoding="utf-8", errors="replace")
        except OSError:
            text = ""
        for line in text.splitlines():
            if not line.strip():
                break  # headers end at the first blank line
            if line.startswith("Requires-Dist:"):
                spec = line.split(":", 1)[1]
                requirement, _, marker = spec.partition(";")
                if "extra" in marker:
                    continue
                m = re.match(r"\s*([A-Za-z0-9][A-Za-z0-9._-]*)", requirement)
                if m:
                    requires.append(normalize(m.group(1)))
        out[normalize(folder_name)] = (folder_name, version, requires)
    return out


def closure_pins(infos: dict, roots=ROOTS) -> list:
    """name==version for the roots and everything they need, as WSL has them.
    A dependency WSL does not have is left to the installer."""
    seen, todo = set(), [normalize(r) for r in roots]
    while todo:
        name = todo.pop()
        if name in seen or name not in infos:
            continue
        seen.add(name)
        todo.extend(infos[name][2])
    return [f"{infos[n][0]}=={infos[n][1]}" for n in sorted(seen)]


def wsl_pins(repo: Path = REPO) -> list:
    """The viewer's packages at WSL's tests/.venv versions; [] when it cannot be read."""
    infos = {}
    for site in site_packages(repo):
        infos.update(read_dist_infos(site))
    pins = closure_pins(infos)
    have = {normalize(p.split("==")[0]) for p in pins}
    return pins if all(normalize(r) in have for r in ROOTS) else []


def fallback_requirements(text: str, roots=ROOTS) -> list:
    """tests/requirements.txt lines for the viewer's own packages only."""
    wanted = {normalize(r) for r in roots}
    out = []
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        m = re.match(r"([A-Za-z0-9][A-Za-z0-9._-]*)", line)
        if m and normalize(m.group(1)) in wanted:
            out.append(line)
    return out


def wsl_python_version(repo: Path = REPO) -> str:
    """major.minor of WSL's tests/.venv (pyvenv.cfg), so Windows runs the same Python."""
    try:
        text = (Path(repo) / "tests" / ".venv" / "pyvenv.cfg").read_text(encoding="utf-8")
    except OSError:
        return DEFAULT_PYTHON
    m = re.search(r"^version(?:_info)?\s*=\s*(\d+)\.(\d+)", text, re.MULTILINE)
    return f"{m.group(1)}.{m.group(2)}" if m else DEFAULT_PYTHON


def requirements_file(repo: Path = REPO) -> Path:
    """What to install: WSL's exact versions when readable, else requirements.txt's."""
    try:
        lines = wsl_pins(repo)
    except OSError:
        lines = []
    if not lines:
        log("WSL's venv could not be read: installing from tests/requirements.txt")
        try:
            lines = fallback_requirements((repo / "tests" / "requirements.txt").read_text(encoding="utf-8"))
        except OSError:
            lines = list(ROOTS)
    HOME.mkdir(parents=True, exist_ok=True)
    PINS.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return PINS


def find_uv() -> str:
    found = shutil.which("uv")
    if found:
        return found
    local = Path.home() / ".local" / "bin" / "uv.exe"
    if local.exists():
        return str(local)
    raise RuntimeError("uv was not found (https://docs.astral.sh/uv/ installs it)")


def requirements_hash(requirements: Path) -> str:
    return hashlib.sha256(requirements.read_bytes()).hexdigest()


def needs_install(requirements: Path, stamp: Path = REQUIREMENTS_STAMP) -> bool:
    return not stamp.exists() or stamp.read_text().strip() != requirements_hash(requirements)


def venv_python(windowed: bool = True, venv: Path = VENV) -> Path:
    return venv / "Scripts" / ("pythonw.exe" if windowed else "python.exe")


def ensure_environment(repo: Path = REPO) -> None:
    requirements = requirements_file(repo)
    uv = None
    if not venv_python(False).exists():
        uv = find_uv()
        version = wsl_python_version(repo)
        log(f"Creating the environment at {VENV} (Python {version})")
        # A half-deleted environment (its python.exe gone) is replaced
        shutil.rmtree(VENV, ignore_errors=True)
        result = subprocess.run([uv, "venv", str(VENV), "--clear", "--python", version],
                                capture_output=True, text=True, creationflags=NO_WINDOW)
        if result.returncode != 0:
            raise RuntimeError(f"uv venv failed ({result.returncode}): {result.stderr.strip()[-800:]}")
    if needs_install(requirements):
        uv = uv or find_uv()
        log(f"Packages changed: installing {requirements.read_text(encoding='utf-8').split()}")
        result = subprocess.run(
            # Bytecode now, in parallel: otherwise the first start compiles numpy and
            # pyqtgraph one module at a time before the window shows
            [uv, "pip", "install", "--compile-bytecode", "-r", str(requirements),
             "--python", str(venv_python(False))],
            capture_output=True, text=True, creationflags=NO_WINDOW,
        )
        if result.returncode != 0:
            # A viewer already open holds its packages: keep the old ones this time
            log(f"Install failed, keeping the current packages:\n{result.stderr[-1500:]}")
            return
        REQUIREMENTS_STAMP.write_text(requirements_hash(requirements), newline="\n")


# ---- running
def viewer_environment(app: Path, repo: Path = REPO, base: dict | None = None,
                       card: str | None = None) -> dict:
    """The viewer's locations (log_viewer/paths.py): code from app, logs live from WSL,
    the cache local."""
    distro = wsl_distro(repo)
    env = dict(os.environ if base is None else base)
    env.update({
        "LOG_VIEWER_LOG_DIR": str(repo / "tests" / "logs"),
        "LOG_VIEWER_ANALYSIS": str(app / "tests"),
        "LOG_VIEWER_PLANNER": str(app / "planner"),
        "LOG_VIEWER_CACHE": str(CACHE),
        "LOG_VIEWER_CARD": card if card is not None else card_dir(distro),
        "PATH_PLANNER_WSL_DISTRO": distro,
    })
    # The window layout stays in Qt's per-user settings (the registry), not a file
    env.pop("LOG_VIEWER_VIEW_STATE", None)
    env.pop("PYTHONPATH", None)
    return env


def start(app: Path, append: bool = False) -> bool:
    """Start the viewer from app; False when it exits with an error while starting.
    ``append`` keeps the failed version's output above the last good one's."""
    errors = START_ERRORS.open("a" if append else "w", encoding="utf-8", newline="\n")
    if append:
        errors.write(f"\n---- {app.name} ----\n")
        errors.flush()
    process = subprocess.Popen(
        [str(venv_python()), "-m", "log_viewer"], cwd=str(app), env=viewer_environment(app),
        stdout=subprocess.DEVNULL, stderr=errors, creationflags=NO_WINDOW,
    )
    deadline = time.monotonic() + STARTUP_SECONDS
    while time.monotonic() < deadline:
        code = process.poll()
        if code is not None:
            log(f"Viewer from {app.name} exited with {code} while starting")
            return code == 0
        time.sleep(0.25)
    log(f"Viewer from {app.name} started (pid {process.pid})")
    return True


def error_tail(lines: int = 12) -> str:
    try:
        text = START_ERRORS.read_text(encoding="utf-8", errors="replace").strip().splitlines()
        return "\n".join(text[-lines:])
    except OSError:
        return ""


def runnable(app: Path) -> bool:
    return (app / "log_viewer" / "__main__.py").exists()


def main() -> int:
    log(f"Launching from {REPO}")
    t0 = time.perf_counter()
    try:
        changed = copy_code(REPO, APP)
        t1 = time.perf_counter()
        ensure_environment(REPO)
        log(f"Updated in {time.perf_counter() - t0:.1f} s ({changed} parts changed, copy "
            f"{t1 - t0:.1f} s, environment {time.perf_counter() - t1:.1f} s)")
    except Exception as exc:
        log(f"Update failed: {exc}")
        if not runnable(APP):
            message_box(f"The log viewer could not be set up:\n\n{exc}\n\nSee {LOG}", error=True)
            return 1
        message_box(f"The log viewer could not be updated from WSL, so the copy from the last "
                    f"launch opens instead.\n\n{exc}")

    if start(APP):
        try:
            mirror(APP, LAST_GOOD, CACHE_DIRS)
        except Exception as exc:
            log(f"Could not keep this version as the last good one: {exc}")
        return 0

    tail = error_tail()
    if runnable(LAST_GOOD):
        # Said while the last good version starts, not before: the box waits for a click
        notice = threading.Thread(target=message_box, daemon=True, args=(
            "The latest log viewer code did not start, so the last version that did opens "
            f"instead.\n\nIts error:\n{tail}\n\nFull output: {START_ERRORS}",))
        notice.start()
        ok = start(LAST_GOOD, append=True)
        notice.join()
        if ok:
            return 0
    message_box(f"The log viewer did not start.\n\n{tail}\n\nFull output: {START_ERRORS}", error=True)
    return 1


if __name__ == "__main__":
    sys.exit(main())
