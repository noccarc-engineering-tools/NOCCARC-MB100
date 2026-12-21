"""Clickable Windows installer payload (bundled as NOCCARC-MB100-Setup.exe).

Extracts the onedir app into %LOCALAPPDATA%\\NOCCARC\\NOCCARC-MB100 and
creates Desktop + Start Menu shortcuts.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
import zipfile
import tkinter as tk
from tkinter import messagebox


APP_NAME = "NOCCARC-MB100"
ZIP_NAME = "app_payload.zip"


def _bundle_dir() -> str:
    if getattr(sys, "frozen", False):
        return getattr(sys, "_MEIPASS", os.path.dirname(sys.executable))
    return os.path.dirname(os.path.abspath(__file__))


def _shell_desktop() -> str:
    """Desktop folder as Windows reports it (follows OneDrive redirection)."""
    try:
        import ctypes
        from ctypes import wintypes

        buf = ctypes.create_unicode_buffer(wintypes.MAX_PATH)
        # CSIDL_DESKTOPDIRECTORY = 0x10, SHGFP_TYPE_CURRENT = 0
        if ctypes.windll.shell32.SHGetFolderPathW(None, 0x10, None, 0, buf) == 0:
            return buf.value
    except Exception:
        pass
    return ""


def _app_running() -> bool:
    try:
        out = subprocess.run(
            ["tasklist", "/FI", "IMAGENAME eq %s.exe" % APP_NAME, "/NH"],
            capture_output=True,
            text=True,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        ).stdout
    except Exception:
        return False
    return (APP_NAME + ".exe").lower() in out.lower()


def _desktop_dir() -> str:
    shell = _shell_desktop()
    if shell and os.path.isdir(shell):
        return shell
    home = os.path.expanduser("~")
    candidates = [
        os.path.join(home, "OneDrive - Noccarc Robotics", "Desktop"),
        os.path.join(home, "OneDrive", "Desktop"),
        os.path.join(home, "Desktop"),
    ]
    for path in candidates:
        if os.path.isdir(path):
            return path
    return candidates[-1]


def _start_menu_dir() -> str:
    base = os.environ.get("APPDATA") or os.path.expanduser("~")
    return os.path.join(base, "Microsoft", "Windows", "Start Menu", "Programs", "NOCCARC")


def _create_shortcut(lnk_path: str, target: str, workdir: str) -> None:
    script = """
$s = (New-Object -ComObject WScript.Shell).CreateShortcut($env:NOC_LNK)
$s.TargetPath = $env:NOC_EXE
$s.WorkingDirectory = $env:NOC_WD
$s.Description = 'NOCCARC-MB100 Drive Link + Studio'
$s.IconLocation = ($env:NOC_EXE + ',0')
$s.Save()
"""
    env = os.environ.copy()
    env["NOC_LNK"] = lnk_path
    env["NOC_EXE"] = target
    env["NOC_WD"] = workdir
    subprocess.run(
        [
            "powershell",
            "-NoProfile",
            "-ExecutionPolicy",
            "Bypass",
            "-Command",
            script,
        ],
        check=False,
        env=env,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
    )


def install() -> str:
    root = tk.Tk()
    root.withdraw()
    zip_path = os.path.join(_bundle_dir(), ZIP_NAME)
    if not os.path.isfile(zip_path):
        messagebox.showerror(APP_NAME, "Installer payload missing:\n%s" % zip_path)
        root.destroy()
        sys.exit(1)

    local = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    dest = os.path.join(local, "NOCCARC", APP_NAME)
    if not messagebox.askokcancel(
        APP_NAME + " Setup",
        "Install %s to:\n%s\n\nDesktop and Start Menu shortcuts will be created."
        % (APP_NAME, dest),
    ):
        root.destroy()
        sys.exit(0)

    # A running copy locks its files; the old rmtree(ignore_errors) hid that.
    while _app_running():
        if not messagebox.askretrycancel(
            APP_NAME + " Setup",
            "%s is open.\n\nClose it (save any capture first), then click Retry." % APP_NAME,
        ):
            root.destroy()
            sys.exit(0)

    try:
        if os.path.isdir(dest):
            shutil.rmtree(dest)
        os.makedirs(dest, exist_ok=True)

        with tempfile.TemporaryDirectory() as tmp:
            with zipfile.ZipFile(zip_path, "r") as zf:
                zf.extractall(tmp)
            inner = os.path.join(tmp, APP_NAME)
            src = inner if os.path.isdir(inner) else tmp
            for name in os.listdir(src):
                s = os.path.join(src, name)
                d = os.path.join(dest, name)
                if os.path.isdir(s):
                    shutil.copytree(s, d, dirs_exist_ok=True)
                else:
                    shutil.copy2(s, d)

        exe = os.path.join(dest, APP_NAME + ".exe")
        if not os.path.isfile(exe):
            raise RuntimeError("exe not found after extract:\n%s" % exe)

        desktop = _desktop_dir()
        os.makedirs(desktop, exist_ok=True)
        desktop_lnk = os.path.join(desktop, APP_NAME + ".lnk")
        _create_shortcut(desktop_lnk, exe, dest)

        sm = _start_menu_dir()
        os.makedirs(sm, exist_ok=True)
        start_lnk = os.path.join(sm, APP_NAME + ".lnk")
        _create_shortcut(start_lnk, exe, dest)
    except Exception as exc:
        messagebox.showerror(APP_NAME, "Install failed:\n%s" % exc)
        root.destroy()
        sys.exit(1)

    missing = [p for p in (desktop_lnk, start_lnk) if not os.path.isfile(p)]
    note = ""
    if missing:
        note = "\n\nShortcut not created:\n%s\nStart the app from:\n%s" % ("\n".join(missing), exe)
    if messagebox.askyesno(APP_NAME, "Installed.%s\n\nLaunch %s now?" % (note, APP_NAME)):
        # Setup is itself a PyInstaller onefile: don't hand its temp paths to the app.
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("_PYI") and k not in ("TCL_LIBRARY", "TK_LIBRARY", "_MEIPASS2")}
        env["PYINSTALLER_RESET_ENVIRONMENT"] = "1"
        subprocess.Popen([exe], cwd=dest, env=env, close_fds=True)
    root.destroy()
    return dest


if __name__ == "__main__":
    install()
