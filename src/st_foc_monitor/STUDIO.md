# Studio page (STM Studio–style)

**Primary UI:** `sim/six_step_sim.py` → top nav **Studio**  
(same modules; also available as a tab in `tools/st_foc_monitor/app.py`)

## Install

```text
pip install -r tools/st_foc_monitor/requirements.txt
```

## Use

1. Close STM Studio / CubeIDE debug so the ST-Link is free.
2. Run `python sim/six_step_sim.py` → click **Studio**.
3. **Browse** the firmware `.elf` (debug build with symbols) → **Load**.
4. Filter names. ELF **Class** column: **Monitor** (read) or **Write** (RAM).
5. **Import as** Monitor or Write → **Add**. Write only allowed on RAM symbols.
6. **Data analytics**: pick a MCU source → Python filter (moving average, low-pass, Kalman, regression, …) → **Create derived**. Auto-named watch (e.g. `rpm__moving_average`) plots on the same graph.
7. Pick **MCU**: `STSPIN G4` | `STM32F405` | `STM32H743` | `STM32H753`.
8. **Refresh** probe → **Connect SWD** → **Run** (5–1000 Hz UI; max 12 traces).
9. **Snapshot** → folder with three files (same idea as Drive Link):
   - `measurement_data.csv`
   - `snapshot_metadata.json`
   - `graph_snapshot.png`
10. **Continuous capture** checkbox → Run logs long capture at **target 1 kHz**:
    - `measurement_data.csv`
    - `measurement_data.jsonl`
    - `capture_metadata.json` (includes achieved_hz)
11. **Write** only on Write-class MCU watches (confirm). Derived / Monitor are read-only.

### Realtime scheduling (Windows)

When continuous capture is on, or Hz ≥ 200:

- Process → `HIGH_PRIORITY_CLASS`
- Capture thread → `THREAD_PRIORITY_TIME_CRITICAL`
- Paced 1 ms loop (sleep + short spin) for SWD read + CSV/JSONL write
- UI graph updates ~50 Hz so logging is not blocked by Tk

Priority is restored when capture stops. This improves scheduling; USB/ST-Link latency still limits hard 1 kHz. Check `achieved_hz` in `capture_metadata.json`.

## MCU targets

| UI label | pyOCD id | Typical use |
|---|---|---|
| STSPIN G4 | `stm32g431cb` → fallback `cortex_m` | EVLSERVO1 / STSPIN32G4 |
| STM32F405 | `cortex_m` (stock pyocd has no f405rg) | F405 boards |
| STM32H743 | `stm32h743xx` | H743 |
| STM32H753 | `stm32h743xx` (closest builtin) | H753 |

Connect tries each id until one opens. Status shows the id that worked.

## Boundaries

| Rule | Value |
|---|---|
| Max watches | 12 |
| Sample rate | 5–50 Hz |
| Address map | Per selected MCU (see `targets.py`) |
| Write | RAM windows only, confirm dialog |
| Missing deps | Clear status; FOC UART tab still works |
| Probe busy | Error, no crash |

UART **Drive Link** / FOC monitor and Studio SWD can both be open; do not share the ST-Link with STM Studio at the same time.
