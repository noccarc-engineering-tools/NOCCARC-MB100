"""MCU targets for the Studio SWD workbench.

Labels shown in the UI map to pyOCD target IDs available in a stock pyocd
install. Missing device packs fall back to cortex_m (memory map still gated).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Sequence, Tuple


@dataclass(frozen=True)
class MemWindow:
    lo: int
    hi: int
    kind: str  # flash | ram
    name: str


@dataclass(frozen=True)
class McuTarget:
    label: str
    pyocd_id: str
    windows: Tuple[MemWindow, ...]
    alt_ids: Tuple[str, ...] = ()


# Inclusive of typical package sizes; windows are used only as a safety gate.
# pyocd 0.47 builtins: stm32h743xx exists; stm32f405rg / g431cb / h753 often need packs.
TARGETS: Tuple[McuTarget, ...] = (
    McuTarget(
        label="STSPIN G4",
        pyocd_id="stm32g431cb",
        alt_ids=("cortex_m",),
        windows=(
            MemWindow(0x08000000, 0x08100000, "flash", "flash"),
            MemWindow(0x20000000, 0x20040000, "ram", "sram"),
            MemWindow(0x10000000, 0x10010000, "ram", "ccm"),
        ),
    ),
    McuTarget(
        label="STM32F405",
        # No builtin f405 in stock pyocd; cortex_m + our RAM/flash gates.
        pyocd_id="cortex_m",
        alt_ids=("stm32f405rg", "stm32f429xi"),
        windows=(
            MemWindow(0x08000000, 0x08100000, "flash", "flash"),
            MemWindow(0x20000000, 0x20020000, "ram", "sram"),
            MemWindow(0x10000000, 0x10010000, "ram", "ccm"),
        ),
    ),
    McuTarget(
        label="STM32H743",
        pyocd_id="stm32h743xx",
        alt_ids=("stm32h743xi", "cortex_m"),
        windows=(
            MemWindow(0x08000000, 0x08200000, "flash", "flash"),
            MemWindow(0x20000000, 0x20020000, "ram", "dtcm"),
            MemWindow(0x24000000, 0x24080000, "ram", "axi_sram"),
            MemWindow(0x30000000, 0x30048000, "ram", "sram123"),
            MemWindow(0x38000000, 0x38010000, "ram", "sram4"),
        ),
    ),
    McuTarget(
        label="STM32H753",
        # Closest builtin family target; packs may add stm32h753*.
        pyocd_id="stm32h743xx",
        alt_ids=("stm32h753xi", "stm32h753xx", "cortex_m"),
        windows=(
            MemWindow(0x08000000, 0x08200000, "flash", "flash"),
            MemWindow(0x20000000, 0x20020000, "ram", "dtcm"),
            MemWindow(0x24000000, 0x24080000, "ram", "axi_sram"),
            MemWindow(0x30000000, 0x30048000, "ram", "sram123"),
            MemWindow(0x38000000, 0x38010000, "ram", "sram4"),
        ),
    ),
)

# Union map for ELF catalog (any of the above families).
CATALOG_WINDOWS: Tuple[MemWindow, ...] = (
    MemWindow(0x08000000, 0x08200000, "flash", "flash"),
    MemWindow(0x20000000, 0x20040000, "ram", "sram_dtcm"),
    MemWindow(0x10000000, 0x10010000, "ram", "ccm"),
    MemWindow(0x24000000, 0x24080000, "ram", "axi_sram"),
    MemWindow(0x30000000, 0x30048000, "ram", "sram123"),
    MemWindow(0x38000000, 0x38010000, "ram", "sram4"),
)

LABELS: List[str] = [t.label for t in TARGETS]
DEFAULT_LABEL = "STSPIN G4"


def by_label(label: str) -> McuTarget:
    text = (label or "").strip()
    for target in TARGETS:
        if target.label == text or target.pyocd_id == text:
            return target
    for target in TARGETS:
        if text.lower() == target.pyocd_id.lower():
            return target
        if text.lower() in (a.lower() for a in target.alt_ids):
            return target
    return TARGETS[0]


def connect_ids(target: McuTarget) -> List[str]:
    """Ordered pyOCD ids to try for this MCU."""
    out = []
    for name in (target.pyocd_id,) + target.alt_ids:
        if name and name not in out:
            out.append(name)
    if "cortex_m" not in out:
        out.append("cortex_m")
    return out


def section_of(addr: int, windows: Sequence[MemWindow] = CATALOG_WINDOWS) -> str:
    for win in windows:
        if win.lo <= addr < win.hi:
            return "flash" if win.kind == "flash" else "ram"
    return "other"


def address_allowed(
    addr: int,
    size: int,
    write: bool,
    target: McuTarget,
) -> Tuple[bool, str]:
    if size <= 0 or size > 64:
        return False, "invalid size"
    end = addr + size
    for win in target.windows:
        if win.lo <= addr and end <= win.hi:
            if win.kind == "flash" and write:
                return False, "flash is read-only here"
            return True, win.name
    return False, "address outside %s map" % target.label
