# EngineeringTool — NOCCARC-MB100 Drive Link + Studio

Bench tool for the MB100 blower driver:

- **Drive Link:** UART speed commands, rpm/current graphs, CSV logging.
- **Studio:** live variable read/write over ST-LINK SWD, using the firmware ELF.

## Just want to use it

Download the installer. No Python needed. Install steps for Windows and Linux are in [scripts/README.md](scripts/README.md).

- Windows: [NOCCARC-MB100-Setup.exe](https://github.com/noccarc-engineering-tools/EngineeringTool/releases/download/installer/NOCCARC-MB100-Setup.exe)
- Linux: [NOCCARC-MB100-Setup.run](https://github.com/noccarc-engineering-tools/EngineeringTool/releases/download/installer-linux/NOCCARC-MB100-Setup.run)

## Run from source

Needs Python 3.12 or 3.13. On Linux, also `sudo apt install python3-tk`.

```bash
git clone https://github.com/noccarc-engineering-tools/EngineeringTool.git
cd EngineeringTool
python -m pip install -r requirements.txt
python src/six_step_sim.py
```

On Linux, build the two native helpers once with `bash scripts/build_linux.sh`. It builds the app too, or you can run only the two `gcc` lines in that script.

## Tests

No board needed:

```bash
python -m unittest discover -s tests -v
```

## Layout

| Path | What |
|---|---|
| `src/six_step_sim.py` | Main app: Drive Link window, Studio and Graph Analyser tabs |
| `src/st_foc_monitor/` | Studio, ASPEP/UART link, metrics, ELF symbols, SWD access |
| `src/st_foc_monitor/native/` | C helpers: `swd_txn` (SWD transaction thread) and `uart_tx` (header→payload gap). DLLs ship for Windows; Linux builds `.so` files |
| `config/` | Shared project settings: `release_repo.txt` sets where installers are published. Per-user settings are described in [config/README.md](config/README.md) |
| `scripts/` | Installer build and auto-publish scripts (Windows `.exe`, Linux `.run`), plus install and build steps |
| `tests/` | Unit tests for the link, metrics and native helpers |

## Access and credentials

- Access follows your role in the `noccarc-engineering-tools` org. **Read** lets you clone and install. **Write** lets you push branches, open pull requests and publish installers.
- Use your own GitHub login. The repo holds no token, password or personal path. Git asks you to sign in on your first clone or push: Git Credential Manager on Windows, or `gh auth login` on Linux.
- Publishing an installer needs Write access and `gh auth login`. Without them the build still works locally and prints `NOT PUBLISHED`.

## Your own setup stays yours

- Editor and AI-assistant settings (`.vscode/`, `.cursor/`, `.claude/`, `CLAUDE.md`) are git-ignored. Keep your own locally. None of them is needed to build, test or run the tool.
- Optional per-user settings are environment variables on your PC (see [config/README.md](config/README.md)). Nothing per-user is stored in the repo.

## Contributing

1. Branch from `main`: `git switch -c <your-name>/<change>`
2. Run the tests, then check on the bench: UART command, Studio connect, capture save.
3. Push the branch and open a pull request.
