# -*- mode: python ; coding: utf-8 -*-
# PyInstaller spec: Drive Link + Studio (NOCCARC-MB100)
# Run through build_windows.ps1 / build_linux.sh.
# Works in both layouts:
#   NOCCARC-MB100 repo: scripts/<this spec>, src/six_step_sim.py, src/st_foc_monitor/
#   Lab repo:             sim/packaging/<this spec>, sim/six_step_sim.py, tools/st_foc_monitor/

import glob
import os
import sys

from PyInstaller.utils.hooks import collect_data_files, collect_dynamic_libs, collect_submodules, copy_metadata

SPECDIR = os.path.dirname(os.path.abspath(SPEC))
_ROOT = os.path.normpath(os.path.join(SPECDIR, ".."))
if os.path.isfile(os.path.join(_ROOT, "src", "six_step_sim.py")):
    SIM_DIR = os.path.join(_ROOT, "src")
    MONITOR = os.path.join(SIM_DIR, "st_foc_monitor")
else:
    SIM_DIR = _ROOT
    MONITOR = os.path.normpath(os.path.join(SIM_DIR, "..", "tools", "st_foc_monitor"))
ASSETS = os.path.join(SIM_DIR, "assets")

datas = []
if os.path.isdir(ASSETS):
    datas.append((ASSETS, "assets"))
if os.path.isdir(MONITOR):
    datas.append((MONITOR, "st_foc_monitor"))

# pyocd finds probes (stlink, cmsisdap, ...) and RTOS plugins through package
# entry points. Without its dist-info the frozen app sees no probe at all.
datas += copy_metadata("pyocd")
datas += collect_data_files("pyocd")

# swd_txn.py / uart_tx.py load native/<name>.dll (Windows) or .so (Linux)
# beside their own __file__. Frozen into the archive, __file__ sits in
# _internal/, so ship native/ there too. The st_foc_monitor/native copy above
# covers the source-path import. build_linux.sh compiles the .so files first.
NATIVE_EXT = "*.dll" if sys.platform == "win32" else "*.so"
NATIVE_LIBS = glob.glob(os.path.join(MONITOR, "native", NATIVE_EXT))
if not NATIVE_LIBS:
    raise SystemExit("No native %s in %s - build them first." % (NATIVE_EXT, MONITOR))
binaries = [(path, "native") for path in NATIVE_LIBS]

# Studio over ST-LINK. Both packages open their library by file path, so the
# analysis can't see it: cmsis_pack_manager (pyocd targets) and libusb_package
# (finds the ST-LINK on USB). They must keep their package folder.
for package in ("cmsis_pack_manager", "libusb_package"):
    libs = collect_dynamic_libs(package)
    if not libs:
        raise SystemExit("No native library in %s - reinstall it." % package)
    binaries += libs

hiddenimports = [
    "serial",
    "serial.tools.list_ports",
    "PIL",
    "PIL.Image",
    "PIL.ImageDraw",
    "PIL.ImageGrab",
    "PIL.ImageTk",
    # Studio / Drive Link share (loaded dynamically from st_foc_monitor)
    "studio_page",
    "analytics",
    "drive_link_share",
    "elf_symbols",
    "studio_export",
    "studio_rt",
    "swd_mem",
    "targets",
    "link",
    "metrics",
    "swd_txn",
    "uart_tx",
    "elftools",
    "elftools.elf.elffile",
]
# Entry-point targets are named only as strings, so analysis can't see them.
hiddenimports += collect_submodules("pyocd.probe")
hiddenimports += collect_submodules("pyocd.rtos")
hiddenimports += collect_submodules("usb.backend")
hiddenimports += collect_submodules("cmsis_pack_manager")
hiddenimports += collect_submodules("libusb_package")

a = Analysis(
    [os.path.join(SIM_DIR, "six_step_sim.py")],
    pathex=[SIM_DIR, MONITOR],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=["matplotlib", "pandas", "scipy", "notebook", "IPython"],
    noarchive=False,
    optimize=0,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="NOCCARC-MB100",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    # Windows .ico preferred; PNG logo is still shipped under assets/ for the UI.
    icon=(
        os.path.join(ASSETS, "noccarc_logo.ico")
        if os.path.isfile(os.path.join(ASSETS, "noccarc_logo.ico"))
        else None
    ),
)
coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=False,
    upx_exclude=[],
    name="NOCCARC-MB100",
)
