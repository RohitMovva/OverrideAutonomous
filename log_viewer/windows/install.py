"""Add "Log Viewer" to the Windows Start menu and desktop (run once, with Windows
Python). The shortcuts run log_viewer/windows/launcher.pyw from the WSL repo, which
updates the viewer from WSL on every launch (see its docstring).

From WSL, at the OverrideAutonomous root:
    /mnt/c/Users/<you>/AppData/Local/Python/pythoncore-3.14-64/python.exe \\
        "$(wslpath -w log_viewer/windows/install.py)"
or from Windows:
    py \\\\wsl.localhost\\Ubuntu\\home\\...\\OverrideAutonomous\\log_viewer\\windows\\install.py

--remove deletes the shortcuts again (and leaves %LOCALAPPDATA%\\LogViewer; delete that
folder by hand to remove the copied code, venv and cache too).

The icon is the team icon from the planner checkout beside this repo
(VexAutonomousPlanner/assets/team_icon.ico), copied to %LOCALAPPDATA%\\LogViewer so
the shortcut shows it before WSL has started.
"""

from __future__ import annotations

import importlib.machinery
import importlib.util
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAUNCHER = HERE / "launcher.pyw"
NAME = "Log Viewer"


def _load_launcher():
    """launcher.pyw (HOME and the paths), loaded by file: .pyw is not importable by
    name on Linux, and this keeps sys.path untouched."""
    loader = importlib.machinery.SourceFileLoader("log_viewer_launcher", str(LAUNCHER))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


launcher = _load_launcher()


def pythonw() -> Path:
    """The windowed Python beside the one running this (no console window)."""
    exe = Path(sys.executable)
    candidate = exe.with_name("pythonw.exe")
    return candidate if candidate.exists() else exe


def folders() -> list:
    """Start menu Programs and the (possibly OneDrive-redirected) Desktop."""
    out = subprocess.run(
        ["powershell", "-NoProfile", "-Command",
         "[Environment]::GetFolderPath('Programs'); [Environment]::GetFolderPath('Desktop')"],
        capture_output=True, text=True, check=True,
    ).stdout.splitlines()  # one per line: "Start Menu" has a space in it
    return [Path(p.strip()) for p in out if p.strip()]


def shortcut_fields(icon: Path) -> dict:
    """What each shortcut holds (environment variables for the PowerShell below)."""
    return {
        "TARGET": str(pythonw()), "ARGS": f'"{LAUNCHER}"',
        "WORKDIR": str(launcher.HOME), "ICON": str(icon),
    }


def create_shortcut(path: Path, icon: Path) -> None:
    ps = (
        "$s = (New-Object -ComObject WScript.Shell).CreateShortcut($env:LNK);"
        "$s.TargetPath = $env:TARGET; $s.Arguments = $env:ARGS;"
        "$s.WorkingDirectory = $env:WORKDIR; $s.IconLocation = $env:ICON;"
        "$s.Description = 'VEX robot log viewer (team 1069A), updated from WSL on launch';"
        "$s.Save()"
    )
    env = {**os.environ, "LNK": str(path), **shortcut_fields(icon)}
    subprocess.run(["powershell", "-NoProfile", "-Command", ps], env=env, check=True)


def main() -> int:
    if sys.platform != "win32":
        print("Run this with Windows Python (see the top of the file).")
        return 1
    places = [folder / f"{NAME}.lnk" for folder in folders()]
    if "--remove" in sys.argv:
        for lnk in places:
            if lnk.exists():
                lnk.unlink()
                print(f"Removed {lnk}")
        return 0
    launcher.HOME.mkdir(parents=True, exist_ok=True)
    icon = launcher.HOME / "team_icon.ico"
    shutil.copy2(launcher.planner_repo(launcher.REPO) / "assets" / "team_icon.ico", icon)
    for lnk in places:
        create_shortcut(lnk, icon)
        print(f"Created {lnk}")
    print(f"They run {LAUNCHER} with {pythonw()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
