#!/usr/bin/env bash
# Build a single clickable/self-extracting installer: NOCCARC-MB100-Setup.run
# Requires a successful build_linux.sh first.
#
# After the build, the new Setup.run replaces the asset on the GitHub release
# tagged "installer-linux" (one file only, never committed to git history).
# Usage: make_setup_linux.sh [DIST_DIR] [--repo owner/name] [--skip-publish]
# Repo comes from --repo, else release_repo.txt beside this script,
# else ../config/release_repo.txt (NOCCARC-MB100 repo layout).
set -euo pipefail
PACKAGING="$(cd "$(dirname "$0")" && pwd)"
DIST_DIR=""
REPO=""
SKIP_PUBLISH=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-publish) SKIP_PUBLISH=1; shift ;;
    --repo) REPO="${2:-}"; shift 2 ;;
    *) DIST_DIR="$1"; shift ;;
  esac
done
if [[ -z "$DIST_DIR" && -f "$PACKAGING/last_dist.txt" ]]; then
  DIST_DIR="$(tr -d '\r\n' < "$PACKAGING/last_dist.txt")"
fi
# The tracked last_dist.txt may hold a Windows path; fall back to the local dist.
if [[ -z "$DIST_DIR" || ! -d "$DIST_DIR" ]]; then
  DIST_DIR="$PACKAGING/dist/NOCCARC-MB100"
fi
BIN="$DIST_DIR/NOCCARC-MB100"
if [[ ! -f "$BIN" ]]; then
  echo "App not found: $BIN — run build_linux.sh first." >&2
  exit 1
fi

STAGE="${XDG_CACHE_HOME:-$HOME/.cache}/noccarc-setup-stage"
rm -rf "$STAGE"
mkdir -p "$STAGE/payload"
cp -a "$DIST_DIR"/. "$STAGE/payload/"

# Self-extracting installer header + tar.gz payload
HEADER="$STAGE/header.sh"
PAYLOAD_TGZ="$STAGE/payload.tar.gz"
OUT="$PACKAGING/NOCCARC-MB100-Setup.run"

tar -C "$STAGE" -czf "$PAYLOAD_TGZ" payload

cat > "$HEADER" << 'EOF'
#!/usr/bin/env bash
# NOCCARC-MB100 clickable/self-extracting installer
set -euo pipefail
APP=NOCCARC-MB100
SELF="$(readlink -f "$0")"

# Started from the file manager (no terminal): reopen in one, so the
# confirm and sudo prompts can be answered. Run as: bash NOCCARC-MB100-Setup.run
IN_TERM=0
if [[ "${1:-}" == "--in-terminal" ]]; then
  IN_TERM=1
elif [[ ! -t 0 ]]; then
  if command -v gnome-terminal >/dev/null 2>&1; then
    exec gnome-terminal -- bash "$SELF" --in-terminal
  elif command -v konsole >/dev/null 2>&1; then
    exec konsole -e bash "$SELF" --in-terminal
  elif command -v xfce4-terminal >/dev/null 2>&1; then
    exec xfce4-terminal -x bash "$SELF" --in-terminal
  elif command -v x-terminal-emulator >/dev/null 2>&1; then
    exec x-terminal-emulator -e bash "$SELF" --in-terminal
  elif command -v xterm >/dev/null 2>&1; then
    exec xterm -e bash "$SELF" --in-terminal
  fi
fi
pause_end() {
  if [[ "$IN_TERM" -eq 1 ]]; then
    read -r -p "Press Enter to close." _ || true
  fi
}

INSTALL_ROOT="${XDG_DATA_HOME:-$HOME/.local/share}/noccarc/$APP"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"; pause_end' EXIT

ARCHIVE_LINE=$(awk '/^__ARCHIVE_BELOW__/ {print NR + 1; exit 0}' "$SELF")
tail -n +"$ARCHIVE_LINE" "$SELF" | tar -xz -C "$TMP"

SRC="$TMP/payload"
if [[ ! -f "$SRC/NOCCARC-MB100" ]]; then
  echo "Payload missing NOCCARC-MB100 binary" >&2
  exit 1
fi

echo "Install $APP to:"
echo "  $INSTALL_ROOT"
read -r -p "Continue? [Y/n] " ans || true
ans=${ans:-Y}
if [[ ! "$ans" =~ ^[Yy]$ ]]; then
  echo "Cancelled."
  exit 0
fi

rm -rf "$INSTALL_ROOT"
mkdir -p "$INSTALL_ROOT"
cp -a "$SRC"/. "$INSTALL_ROOT"/
chmod +x "$INSTALL_ROOT/NOCCARC-MB100" || true

EXEC="$INSTALL_ROOT/NOCCARC-MB100"
ICON="$INSTALL_ROOT/assets/noccarc_logo.png"
write_desktop() {
  local path="$1"
  mkdir -p "$(dirname "$path")"
  cat > "$path" << EOD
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
EOD
  chmod +x "$path"
}

DESKTOP="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
if [[ -z "$DESKTOP" || "$DESKTOP" == "$HOME" ]]; then
  DESKTOP="$HOME/Desktop"
fi
mkdir -p "$DESKTOP"
write_desktop "$DESKTOP/NOCCARC-MB100.desktop"
APPS="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
write_desktop "$APPS/noccarc-mb100.desktop"
if command -v gio >/dev/null 2>&1; then
  gio set "$DESKTOP/NOCCARC-MB100.desktop" metadata::trusted true 2>/dev/null || true
fi

# ST-LINK USB access without sudo (pyocd). IDs from pyocd probe/stlink/usb.py.
UDEV_RULE=/etc/udev/rules.d/49-noccarc-stlink.rules
UDEV_TMP="$TMP/49-noccarc-stlink.rules"
{
  echo "# ST-LINK V2 / V2-1 / V3 for NOCCARC-MB100 Studio (pyocd)"
  for pid in 3748 374a 374b 374e 374f 3752 3753 3754 3755 3757; do
    echo "SUBSYSTEM==\"usb\", ATTR{idVendor}==\"0483\", ATTR{idProduct}==\"$pid\", MODE=\"0660\", TAG+=\"uaccess\""
  done
} > "$UDEV_TMP"

NEED_RELOGIN=0
if [[ -t 0 ]] && command -v sudo >/dev/null 2>&1; then
  if [[ ! -f "$UDEV_RULE" ]] || ! cmp -s "$UDEV_TMP" "$UDEV_RULE"; then
    read -r -p "Allow ST-LINK USB access for Studio (needs sudo)? [Y/n] " ans || true
    ans=${ans:-Y}
    if [[ "$ans" =~ ^[Yy]$ ]]; then
      sudo install -m 0644 "$UDEV_TMP" "$UDEV_RULE" \
        && sudo udevadm control --reload-rules \
        && sudo udevadm trigger \
        && echo "ST-LINK rule installed. Replug the ST-LINK." \
        || echo "ST-LINK rule not installed."
    fi
  fi
  # UART (/dev/ttyACM*, /dev/ttyUSB*) needs the dialout group.
  if getent group dialout >/dev/null 2>&1 && ! id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; then
    read -r -p "Add $USER to 'dialout' for UART port access (needs sudo)? [Y/n] " ans || true
    ans=${ans:-Y}
    if [[ "$ans" =~ ^[Yy]$ ]]; then
      sudo usermod -aG dialout "$USER" && NEED_RELOGIN=1 || echo "dialout not changed."
    fi
  fi
else
  echo "Run this installer from a terminal once to set up ST-LINK and UART access,"
  echo "or ask IT to run: sudo usermod -aG dialout \$USER and install an ST-LINK udev rule."
fi

echo ""
echo "Installed. Launch from Desktop: NOCCARC-MB100"
if [[ "$NEED_RELOGIN" -eq 1 ]]; then
  echo "Log out and back in once so UART port access takes effect."
fi
exit 0
__ARCHIVE_BELOW__
EOF

cat "$HEADER" "$PAYLOAD_TGZ" > "$OUT"
chmod +x "$OUT"
echo "$DIST_DIR" > "$PACKAGING/last_dist.txt"
echo "$OUT" > "$PACKAGING/last_setup.txt"
echo ""
echo "Clickable installer ready:"
echo "  $OUT"
echo "Double-click or run: ./NOCCARC-MB100-Setup.run"

# ---------------------------------------------------------------------------
# Publish: replace the single installer asset on the "installer-linux" release.
# A publish problem never deletes the local file; it prints NOT PUBLISHED.
# ---------------------------------------------------------------------------
TAG="installer-linux"
ASSET="NOCCARC-MB100-Setup.run"

not_published() {
  echo ""
  echo "WARNING: NOT PUBLISHED: $1" >&2
  echo "  The team still has the previous installer. Local file: $OUT"
  exit 0
}

if [[ "$SKIP_PUBLISH" -eq 1 ]]; then
  echo ""
  echo "Publish skipped (--skip-publish)."
  exit 0
fi

REPO_FILE="$PACKAGING/release_repo.txt"
[[ -f "$REPO_FILE" ]] || REPO_FILE="$PACKAGING/../config/release_repo.txt"
if [[ -z "$REPO" && -f "$REPO_FILE" ]]; then
  REPO="$(tr -d '\r\n' < "$REPO_FILE")"
fi
[[ -n "$REPO" ]] || not_published "no repo set. Put owner/name in sim/packaging/release_repo.txt or pass --repo."
command -v gh >/dev/null 2>&1 || not_published "GitHub CLI (gh) is not installed."
gh auth status >/dev/null 2>&1 || not_published "gh is not logged in. Run: gh auth login"

HASH="$(sha256sum "$OUT" | cut -d' ' -f1)"
SIZE_MB="$(du -m "$OUT" | cut -f1)"
STAMP="$(TZ=IST-5:30 date '+%d-%m-%Y %H:%M') IST"
COMMIT="$(git -C "$PACKAGING" rev-parse --short HEAD 2>/dev/null || echo unknown)"
if [[ -n "$(git -C "$PACKAGING" status --porcelain 2>/dev/null || true)" ]]; then
  COMMIT="$COMMIT + local changes"
fi

NOTES="$STAGE/release_notes.txt"
cat > "$NOTES" << EON
Latest NOCCARC-MB100 Linux installer (Drive Link + Studio).
Download $ASSET, then: chmod +x $ASSET && ./$ASSET
Each new build replaces this file.

Built: $STAMP
Source commit: $COMMIT
Size: $SIZE_MB MB
SHA-256: $HASH
EON

echo ""
echo "Publishing to $REPO (release '$TAG')..."
if gh release view "$TAG" --repo "$REPO" >/dev/null 2>&1; then
  gh release upload "$TAG" "$OUT" --repo "$REPO" --clobber \
    && gh release edit "$TAG" --repo "$REPO" --notes-file "$NOTES" \
    || not_published "gh upload failed. Check repo name and write access for $REPO."
else
  gh release create "$TAG" "$OUT" --repo "$REPO" \
    --title "NOCCARC-MB100 Linux Installer" --notes-file "$NOTES" --latest=false \
    || not_published "gh release create failed. Check repo name and write access for $REPO."
fi

echo "Published. Old installer replaced."
echo "  Download: https://github.com/$REPO/releases/download/$TAG/$ASSET"
echo "  SHA-256:  $HASH"
