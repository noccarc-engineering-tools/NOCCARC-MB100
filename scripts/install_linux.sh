#!/usr/bin/env bash
# Install NOCCARC-MB100 for the current user and create Desktop + applications menu shortcuts.
set -euo pipefail
PACKAGING="$(cd "$(dirname "$0")" && pwd)"
DIST_DIR="${1:-$PACKAGING/dist/NOCCARC-MB100}"
BIN="$DIST_DIR/NOCCARC-MB100"

if [[ ! -f "$BIN" ]]; then
  echo "Built app not found: $BIN" >&2
  echo "Run: bash sim/packaging/build_linux.sh" >&2
  exit 1
fi

INSTALL_ROOT="${XDG_DATA_HOME:-$HOME/.local/share}/noccarc/NOCCARC-MB100"
echo "Installing to $INSTALL_ROOT ..."
rm -rf "$INSTALL_ROOT"
mkdir -p "$INSTALL_ROOT"
cp -a "$DIST_DIR"/. "$INSTALL_ROOT"/
chmod +x "$INSTALL_ROOT/NOCCARC-MB100" || true

ICON="$INSTALL_ROOT/assets/noccarc_logo.png"
EXEC="$INSTALL_ROOT/NOCCARC-MB100"

write_desktop() {
  local path="$1"
  mkdir -p "$(dirname "$path")"
  cat > "$path" << EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=NOCCARC-MB100
Comment=Drive Link + Studio motor monitor
Exec=$EXEC
Path=$INSTALL_ROOT
Icon=$ICON
Terminal=false
Categories=Development;Electronics;
StartupNotify=true
EOF
  chmod +x "$path"
}

DESKTOP="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
if [[ -z "$DESKTOP" || "$DESKTOP" == "$HOME" ]]; then
  DESKTOP="$HOME/Desktop"
fi
mkdir -p "$DESKTOP"
write_desktop "$DESKTOP/NOCCARC-MB100.desktop"
echo "Desktop shortcut: $DESKTOP/NOCCARC-MB100.desktop"

APPS="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
write_desktop "$APPS/noccarc-mb100.desktop"
echo "Applications menu: $APPS/noccarc-mb100.desktop"

# Mark trusted on GNOME (ignore failure on other DEs)
if command -v gio >/dev/null 2>&1; then
  gio set "$DESKTOP/NOCCARC-MB100.desktop" metadata::trusted true 2>/dev/null || true
fi

echo ""
echo "Install complete. Launch from Desktop: NOCCARC-MB100"
