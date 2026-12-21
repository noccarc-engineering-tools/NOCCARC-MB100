# Configuration

## Shared (in this folder, same for everyone)

| File | Purpose |
|---|---|
| `release_repo.txt` | GitHub repo (`owner/name`) that the installer scripts publish to. Change it only if the repo moves. |

## Per user (on your own PC, never committed)

Set these only if you use the feature. On Windows, open Start, search for "environment variables" and choose "Edit environment variables for your account". On Linux, add the line to `~/.profile`.

| Environment variable | Used for | Example |
|---|---|---|
| `NOCCARC_GRAPH_ANALYSER` | Folder that contains `embed_analyser.py`, for the Graph Analyser tab (Windows only). It's a separate tool and isn't in this repo. | `D:\Tools\GraphAnalyser` |
| `NOCCARC_GRAPH_PYTHON` | Python used to start the analyser, if your default Python isn't the right one. | `C:\Python313\pythonw.exe` |

The app stores Studio's saved settings in `%LOCALAPPDATA%\MTB100\` on Windows and `~/MTB100/` on Linux.

GitHub credentials come from your own login (Git Credential Manager, or `gh auth login`). They're never read from or written to this repo.
