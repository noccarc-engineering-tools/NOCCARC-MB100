#!/usr/bin/env bash
# Build NOCCARC-MB100 for Linux (PyInstaller onedir).
# One-time on Ubuntu/Debian:
#   sudo apt install build-essential python3-venv python3-tk libpython3-dev
set -euo pipefail
PACKAGING="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$PACKAGING/.." && pwd)"
if [[ -f "$ROOT/src/six_step_sim.py" ]]; then
  # NOCCARC-MB100 repo: scripts/ beside src/, one requirements.txt
  REPO="$ROOT"
  NATIVE="$REPO/src/st_foc_monitor/native"
  REQUIREMENTS=("$REPO/requirements.txt")
else
  # Lab repo: sim/packaging/, sim/ and tools/st_foc_monitor/
  REPO="$(cd "$ROOT/.." && pwd)"
  NATIVE="$REPO/tools/st_foc_monitor/native"
  REQUIREMENTS=("$ROOT/requirements.txt" "$REPO/tools/st_foc_monitor/requirements.txt")
fi
DIST="$PACKAGING/dist"
WORK="$PACKAGING/build"
# Build venv outside the repo. Ubuntu 23.04+ blocks system-wide pip (PEP 668).
VENV="${XDG_CACHE_HOME:-$HOME/.cache}/noccarc-build-venv"
CC="${CC:-gcc}"

cd "$REPO"
echo "Repo: $REPO"

missing=""
command -v "$CC" >/dev/null 2>&1 || missing="$missing build-essential"
python3 -c "import venv, ensurepip" >/dev/null 2>&1 || missing="$missing python3-venv"
python3 -c "import tkinter" >/dev/null 2>&1 || missing="$missing python3-tk"
# PyInstaller needs the shared Python library. Debian/Ubuntu ship it separately.
python3 -c 'import ctypes, sysconfig
name = sysconfig.get_config_var("INSTSONAME") or ""
if ".so" in name: ctypes.CDLL(name)' >/dev/null 2>&1 || missing="$missing libpython3-dev"
if [[ -n "$missing" ]]; then
  echo "Missing:$missing" >&2
  echo "Run: sudo apt install$missing" >&2
  exit 1
fi

echo "Compiling native helpers ($CC)..."
"$CC" -O2 -fPIC -shared -Wall -Wextra -o "$NATIVE/swd_txn_pace.so" "$NATIVE/swd_txn.c" -lpthread
"$CC" -O2 -fPIC -shared -Wall -Wextra -o "$NATIVE/uart_tx.so" "$NATIVE/uart_tx.c"

if [[ ! -x "$VENV/bin/python" ]]; then
  echo "Creating build venv: $VENV"
  python3 -m venv "$VENV"
fi
PY="$VENV/bin/python"
"$PY" -m pip install -q --upgrade pip
for req in "${REQUIREMENTS[@]}"; do
  "$PY" -m pip install -q -r "$req"
done
"$PY" -m pip install -q "pyinstaller>=6.0"

echo "Building..."
"$PY" -m PyInstaller --noconfirm --clean \
  --distpath "$DIST" \
  --workpath "$WORK" \
  "$PACKAGING/NOCCARC-MB100.spec"

APP="$DIST/NOCCARC-MB100"
if [[ ! -f "$APP/NOCCARC-MB100" ]]; then
  echo "Build failed: binary not found in $APP" >&2
  exit 1
fi
for lib in swd_txn_pace.so uart_tx.so; do
  if [[ ! -f "$APP/_internal/native/$lib" ]]; then
    echo "Build failed: $lib missing from $APP/_internal/native" >&2
    exit 1
  fi
done
chmod +x "$APP/NOCCARC-MB100" || true
# make_setup_linux.sh reads this; the tracked copy may hold a Windows path.
echo "$APP" > "$PACKAGING/last_dist.txt"
echo ""
echo "OK: $APP"
echo "Next: bash sim/packaging/make_setup_linux.sh"
