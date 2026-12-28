# NOCCARC-MB100 (Drive Link + Studio) — install

No Python or admin rights needed. The installer replaces any older version.

## Install

### Windows 10/11

1. Download **NOCCARC-MB100-Setup.exe**:
   `https://github.com/noccarc-engineering-tools/NOCCARC-MB100/releases/download/installer/NOCCARC-MB100-Setup.exe`
2. Double-click it → **OK** → **Yes** to launch.

If Windows shows "Windows protected your PC", click **More info → Run anyway**. The installer isn't code-signed yet.

If NOCCARC-MB100 is open, setup asks you to close it first (save any capture), then **Retry**.

### Linux (Ubuntu 22.04+ / Debian 12, x86-64)

1. Download **NOCCARC-MB100-Setup.run**:
   `https://github.com/noccarc-engineering-tools/NOCCARC-MB100/releases/download/installer-linux/NOCCARC-MB100-Setup.run`
2. Open a terminal and paste:

   ```bash
   bash ~/Downloads/NOCCARC-MB100-Setup.run
   ```

   Press **Enter** at each question. Give your password when it asks for ST-LINK and UART access (one time per PC). If it says so, log out and back in once.

No `chmod` needed this way. From the file manager it also works: right-click → Properties → allow executing → **Run as a Program**; it opens a terminal for the questions.

### What gets installed

| | Windows | Linux |
|---|---|---|
| App folder | `%LOCALAPPDATA%\NOCCARC\NOCCARC-MB100\` | `~/.local/share/noccarc/NOCCARC-MB100/` |
| Shortcuts | Desktop + Start Menu → NOCCARC | Desktop + applications menu |
| Studio saved settings | `%LOCALAPPDATA%\MTB100\` | `~/MTB100/` |
| USB / UART access | — | `/etc/udev/rules.d/49-noccarc-stlink.rules`, `dialout` group |

### Before first bench use

- **Windows, Studio over ST-LINK:** needs the ST-LINK USB driver (ST package STSW-LINK009). It's already there if STM32CubeProgrammer, CubeIDE or CubeMonitor is installed on the PC.
- **UART (Drive Link):** ST-LINK V2-1/V3 virtual COM port and USB-serial adapters work with the built-in Windows 10/11 and Linux drivers.

## Uninstall

- **Windows:** delete `%LOCALAPPDATA%\NOCCARC\NOCCARC-MB100`, the Desktop shortcut and the Start Menu folder `NOCCARC`.
- **Linux:**

  ```bash
  rm -rf ~/.local/share/noccarc/NOCCARC-MB100 ~/.local/share/applications/noccarc-mb100.desktop ~/Desktop/NOCCARC-MB100.desktop
  sudo rm -f /etc/udev/rules.d/49-noccarc-stlink.rules
  ```

## Troubleshooting

| Problem | Fix |
|---|---|
| Windows: "Install failed … Access is denied" | Close NOCCARC-MB100 (check Task Manager), run setup again. |
| Studio: no ST-LINK found | Windows: install the ST-LINK driver (above). Linux: replug the ST-LINK after install; run the installer from a terminal if you skipped the access question. |
| Linux: COM port "Permission denied" | Log out and back in after install (the `dialout` group applies on next login). |
| Linux: Desktop icon shows "Untrusted" | Right-click it → **Allow Launching**. |

---

## For maintainers: build and publish

Each build replaces the one installer file on its GitHub release (`installer` for Windows, `installer-linux` for Linux). The installers are never committed to git. Release notes carry the build time (IST), source commit and SHA-256. The repo name is in `config/release_repo.txt`.

One time on each build PC: `gh auth login`.

### Windows (PowerShell, from the repo root)

```powershell
powershell -ExecutionPolicy Bypass -File scripts/build_windows.ps1
powershell -ExecutionPolicy Bypass -File scripts/make_setup_windows.ps1
```

- Output: `scripts/NOCCARC-MB100-Setup.exe`, then uploaded.
- Test build without upload: add `-SkipPublish` to the second command.
- Build staging is `%LOCALAPPDATA%\NOCCARC\pyi-stage\` to avoid OneDrive long-path errors.

### Linux (from the repo root)

One time: `sudo apt install build-essential python3-venv python3-tk libpython3-dev gh`

```bash
bash scripts/build_linux.sh
bash scripts/make_setup_linux.sh
```

- Output: `scripts/NOCCARC-MB100-Setup.run`, then uploaded.
- Test build without upload: `bash scripts/make_setup_linux.sh --skip-publish`
- `build_linux.sh` compiles `native/swd_txn_pace.so` and `native/uart_tx.so` from the same C source as the Windows DLLs, and builds in `~/.cache/noccarc-build-venv` (Ubuntu 23.04+ blocks system pip).

If an upload can't run (not logged in, wrong repo, no write access) the script prints `NOT PUBLISHED`, keeps the local file, and the team keeps the previous installer.

### Install a local build without the Setup file

`install_windows.ps1` / `install_linux.sh` copy the last built folder and create the shortcuts.
