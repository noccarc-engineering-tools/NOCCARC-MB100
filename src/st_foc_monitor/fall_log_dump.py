"""Read the Hall FOC fall log (stsping4-foc 1.123, mb_fall.c) over SWD and save it as CSV.

Close Drive Link first: only one program can hold the ST-Link.

  python fall_log_dump.py --elf <path to stsping4-foc.elf> --out fall.csv
  python fall_log_dump.py --elf <...> --trigger --out steady.csv   # 200 ms at the present speed

Prints the fall summary and two checks from the plan:
  step 2  shaft response to Iq (rpm/ms per A) from the 50k-20k rpm part of a fall
  step 3  observer error against the Hall average at a steady speed (--trigger)

Hall edge counters (stsping4-foc 1.124, mb_hall_diag.c), for speed dips:
  python fall_log_dump.py --elf <...> --hall-clear      # zero, then run the motor
  python fall_log_dump.py --elf <...> --hall            # print counters and last 16 events

Host PWM command trace (1.124, speed_input.c), for falls that are slow on PWM:
  python fall_log_dump.py --elf <...> --si-clear        # zero, then do the 60k -> 1k fall
  python fall_log_dump.py --elf <...> --si              # what the command and FOC did
"""
from __future__ import annotations

import argparse
import csv
import os
import struct
import sys
import time

from swd_mem import SwdError, SwdSession

# Board constants (stsping4-foc parameters_conversion.h / power_stage_parameters.h).
RPM_PER_UNIT = 6.0                     # U_RPM 60 / SPEED_UNIT 10
DIGIT_PER_A = 198.0                    # CURRENT_CONV_FACTOR: 65536 x 0.0005 x 20 / 3.3
VOLT_PER_DIGIT = 3.3 / (65535.0 * 0.04)

ROW_FMT = "<10hHBB"                    # MB_FallRow_t, 24 bytes
ROW_FIELDS = ("shaft", "ref", "target", "iq_ref", "iq_meas", "iq_ff",
              "obs", "edge", "id_ref", "id_meas", "vbus_d", "state", "flags")
SUM_FMT = "<HHhhhhhHHHBBBB"           # MB_FallSum_t, 24 bytes
SUM_FIELDS = ("arm_count", "fall_ms", "shaft_start", "target", "shaft_min", "obs_min",
              "iq_peak", "vbus_max_d", "glitch_count", "guard_ms", "end_cause", "state",
              "taper_en", "angle_en")
STATE = {0: "IDLE", 1: "BRAKE", 2: "LAND"}
END = {0: "normal", 1: "reverse", 2: "new command", 3: "timeout", 4: "cleared"}
FLAGS = ((0x01, "edge"), (0x02, "glitch"), (0x04, "pi_hold"), (0x08, "angle"),
         (0x10, "guard"), (0x20, "bound"))
SYMBOLS = ("g_mbFallLog", "g_mbFallLogCount", "g_mbFallLogFrozen", "g_mbFallLogTrigger", "g_mbFallSum")
HALL_SYMBOLS = ("g_mbHallDiag", "g_mbHallDiagClear")
HALL_HEAD_FMT = "<8I"                   # MB_HallDiag_t counters, 32 bytes
HALL_HEAD = ("edges", "missed", "dir_flips", "rejected", "bad_state",
             "lat_max_ticks", "lat_last_ticks", "event_count")
HALL_EV_FMT = "<IIhBB"                  # MB_HallEvent_t, 12 bytes
HALL_EVENTS = 16
HALL_KIND = {1: "direction flip (FIFO emptied)", 2: "capture refused (< MinPeriod)",
             3: "missed capture (CC1OF)", 4: "bad Hall state"}
TIM_HZ = 170e6
SI_SYMBOLS = ("g_siDiag", "g_siDiagClear")
SI_HEAD = ("captures", "invalid", "loss_events", "off_events", "foc_stops", "foc_starts",
           "target_events", "event_count")
SI_EV_FMT = "<IhHBBH"                   # SI_DiagEvent_t, 12 bytes
SI_EVENTS = 32
SI_KIND = {1: "target moved >=200 rpm", 2: "PWM LOST (100 ms no capture)", 3: "duty < 4.5 % (stop)",
           4: "invalid capture", 5: "FOC STOPPED (target 0)", 6: "FOC started"}
MCI_STATE = {0: "IDLE", 2: "ALIGNMENT", 4: "START", 6: "RUN", 8: "STOP", 10: "FAULT_NOW",
             11: "FAULT_OVER", 12: "ICLWAIT", 16: "CHARGE_BOOT_CAP", 17: "OFFSET_CALIB",
             19: "SWITCH_OVER", 20: "WAIT_STOP_MOTOR"}
SI_TIM_HZ = 170e6 / 52.0
CHUNK = 64                              # swd_mem reads at most 64 bytes


def find_symbols(elf_path: str, names: tuple = SYMBOLS) -> dict:
    try:
        from elftools.elf.elffile import ELFFile
        from elftools.elf.sections import SymbolTableSection
    except ImportError:
        sys.exit("pyelftools is not installed. Run: pip install pyelftools")
    found = {}
    with open(elf_path, "rb") as handle:
        elf = ELFFile(handle)
        for section in elf.iter_sections():
            if not isinstance(section, SymbolTableSection):
                continue
            for sym in section.iter_symbols():
                if sym.name in names:
                    found[sym.name] = (int(sym["st_value"]), int(sym["st_size"]))
    missing = [name for name in names if name not in found]
    if missing:
        sys.exit("Not in this .elf (is it the right version?): " + ", ".join(missing))
    return found


def read_block(swd: SwdSession, addr: int, size: int) -> bytes:
    out = bytearray()
    while len(out) < size:
        step = min(CHUNK, size - len(out))
        out += swd.read_memory(addr + len(out), step)
    return bytes(out)


def response_per_amp(rows: list) -> float | None:
    """rpm/ms per A from BRAKE rows between 50k and 20k rpm. Model: decel = a x (|Iq| + drag)."""
    picks = []
    span = 5
    for i in range(len(rows) - span):
        r0, r1 = rows[i], rows[i + span]
        if r0["state"] != 1 or r1["state"] != 1:
            continue
        n0 = r0["shaft"] * RPM_PER_UNIT
        n1 = r1["shaft"] * RPM_PER_UNIT
        if not (20000.0 <= n1 and n0 <= 50000.0):
            continue
        iq = -sum(rows[k]["iq_meas"] for k in range(i, i + span)) / span / DIGIT_PER_A
        if iq < 2.0:
            continue
        drag_a = 1.9 * ((n0 + n1) / 2.0 / 60000.0) ** 2
        decel = (n0 - n1) / span
        picks.append(decel / (iq + drag_a))
    if not picks:
        return None
    picks.sort()
    return picks[len(picks) // 2]


def hall_report(elf: str, probe: str | None, clear: bool) -> int:
    syms = find_symbols(elf, HALL_SYMBOLS)
    swd = SwdSession()
    try:
        swd.connect(unique_id=probe)
        if clear:
            swd.write_memory(syms["g_mbHallDiagClear"][0], b"\x01\x00\x00\x00")
            print("Hall counters cleared at the next Hall edge (motor must be turning).")
            return 0
        size = struct.calcsize(HALL_HEAD_FMT) + HALL_EVENTS * struct.calcsize(HALL_EV_FMT)
        raw = read_block(swd, syms["g_mbHallDiag"][0], size)
    except SwdError as exc:
        print("SWD error:", exc)
        return 1
    finally:
        swd.disconnect()
    head = dict(zip(HALL_HEAD, struct.unpack_from(HALL_HEAD_FMT, raw, 0)))
    edges = max(head["edges"], 1)
    print("Hall edges: %d" % head["edges"])
    for key, text in (("missed", "missed captures (CC1OF)"), ("dir_flips", "direction flips"),
                      ("rejected", "captures refused"), ("bad_state", "bad Hall states")):
        print("  %-26s %6d   (1 per %s edges)" % (text, head[key],
              ("%d" % (edges // head[key])) if head[key] else "-"))
    print("  interrupt latency: last %.2f us, max %.2f us"
          % (head["lat_last_ticks"] / TIM_HZ * 1e6, head["lat_max_ticks"] / TIM_HZ * 1e6))
    n = min(head["event_count"], HALL_EVENTS)
    if n:
        print("Last %d unusual edges (oldest first):" % n)
        base = struct.calcsize(HALL_HEAD_FMT)
        evsize = struct.calcsize(HALL_EV_FMT)
        first = head["event_count"] - n
        for k in range(first, head["event_count"]):
            tick, cap, spd, prev, state = struct.unpack_from(HALL_EV_FMT, raw, base + (k % HALL_EVENTS) * evsize)
            print("  t=%8d ms  %-30s  Hall %d -> %d  period %8.1f us  speed before %6.0f rpm"
                  % (tick, HALL_KIND.get(prev >> 4, "?"), prev & 0x0F, state,
                     cap / TIM_HZ * 1e6, spd * RPM_PER_UNIT))
    return 0


def si_report(elf: str, probe: str | None, clear: bool) -> int:
    syms = find_symbols(elf, SI_SYMBOLS)
    swd = SwdSession()
    try:
        swd.connect(unique_id=probe)
        if clear:
            swd.write_memory(syms["g_siDiagClear"][0], b"\x01\x00\x00\x00")
            print("Command trace cleared. Do the fall, then run --si.")
            return 0
        size = 32 + SI_EVENTS * struct.calcsize(SI_EV_FMT)
        raw = read_block(swd, syms["g_siDiag"][0], size)
    except SwdError as exc:
        print("SWD error:", exc)
        return 1
    finally:
        swd.disconnect()
    head = dict(zip(SI_HEAD, struct.unpack_from("<8I", raw, 0)))
    print("Captures %(captures)d  invalid %(invalid)d  PWM lost %(loss_events)d  duty<4.5%% %(off_events)d" % head)
    print("FOC stops %(foc_stops)d  FOC starts %(foc_starts)d  target moves >=200 rpm %(target_events)d" % head)
    n = min(head["event_count"], SI_EVENTS)
    if n:
        print("Last %d events (oldest first):" % n)
        evsize = struct.calcsize(SI_EV_FMT)
        first = head["event_count"] - n
        t0 = None
        for k in range(first, head["event_count"]):
            tick, tgt, duty, kind, state, period = struct.unpack_from(SI_EV_FMT, raw, 32 + (k % SI_EVENTS) * evsize)
            t0 = tick if t0 is None else t0
            freq = ("%5.0f Hz" % (SI_TIM_HZ / period)) if period else "   - Hz"
            extra = ("  MCI %s" % MCI_STATE.get(state, str(state))) if kind in (5, 6) else ""
            print("  +%6d ms  %-30s target %6.0f rpm  duty %6.2f %%  %s%s"
                  % (tick - t0, SI_KIND.get(kind, "?"), tgt * RPM_PER_UNIT, duty / 100.0, freq, extra))
    if head["foc_stops"]:
        print("FOC was stopped on a 0 target: the motor coasted, then restarted. That is the slow middle of the fall.")
    elif head["target_events"] > 2:
        print("The host command moved in several steps: the drive followed a changing command.")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--elf", required=True, help="stsping4-foc .elf built from the flashed source")
    ap.add_argument("--out", default="fall_log.csv", help="CSV file to write")
    ap.add_argument("--trigger", action="store_true", help="log 200 ms now, without a fall")
    ap.add_argument("--probe", default=None, help="ST-Link unique id when several are connected")
    ap.add_argument("--hall", action="store_true", help="print the Hall edge counters (1.124+)")
    ap.add_argument("--hall-clear", action="store_true", help="zero the Hall edge counters")
    ap.add_argument("--si", action="store_true", help="print the host PWM command trace (1.124+)")
    ap.add_argument("--si-clear", action="store_true", help="zero the host PWM command trace")
    args = ap.parse_args()
    if args.si or args.si_clear:
        return si_report(args.elf, args.probe, args.si_clear)
    if args.hall or args.hall_clear:
        return hall_report(args.elf, args.probe, args.hall_clear)

    syms = find_symbols(args.elf)
    swd = SwdSession()
    try:
        swd.connect(unique_id=args.probe)
        if args.trigger:
            swd.write_memory(syms["g_mbFallLogTrigger"][0], b"\x01")
            time.sleep(0.35)
        count = struct.unpack("<H", swd.read_memory(syms["g_mbFallLogCount"][0], 2))[0]
        frozen = swd.read_memory(syms["g_mbFallLogFrozen"][0], 1)[0]
        log_addr, log_size = syms["g_mbFallLog"]
        row_size = struct.calcsize(ROW_FMT)
        count = min(count, log_size // row_size)
        raw = read_block(swd, log_addr, count * row_size) if count else b""
        summ = dict(zip(SUM_FIELDS, struct.unpack(SUM_FMT, read_block(swd, syms["g_mbFallSum"][0], 24))))
    except SwdError as exc:
        print("SWD error:", exc)
        return 1
    finally:
        swd.disconnect()

    rows = [dict(zip(ROW_FIELDS, struct.unpack_from(ROW_FMT, raw, i * row_size))) for i in range(count)]
    with open(args.out, "w", newline="") as handle:
        w = csv.writer(handle)
        w.writerow(["ms", "shaft_rpm", "observer_rpm", "edge_rpm", "ref_rpm", "target_rpm",
                    "iq_ref_A", "iq_meas_A", "iq_ff_A", "id_ref_A", "id_meas_A", "vbus_V",
                    "state", "flags"])
        for i, r in enumerate(rows):
            w.writerow([
                i,
                round(r["shaft"] * RPM_PER_UNIT), round(r["obs"] * RPM_PER_UNIT), round(r["edge"] * RPM_PER_UNIT),
                round(r["ref"] * RPM_PER_UNIT), round(r["target"] * RPM_PER_UNIT),
                round(r["iq_ref"] / DIGIT_PER_A, 2), round(r["iq_meas"] / DIGIT_PER_A, 2),
                round(r["iq_ff"] / DIGIT_PER_A, 2), round(r["id_ref"] / DIGIT_PER_A, 2),
                round(r["id_meas"] / DIGIT_PER_A, 2), round(r["vbus_d"] * VOLT_PER_DIGIT, 2),
                STATE.get(r["state"], r["state"]),
                "|".join(name for bit, name in FLAGS if r["flags"] & bit),
            ])

    print("Rows: %d (%s). Saved %s" % (count, "frozen" if frozen else "still logging", os.path.abspath(args.out)))
    print("Taper %s, angle step %s" % ("ON" if summ["taper_en"] else "off", "ON" if summ["angle_en"] else "off"))
    if summ["arm_count"]:
        print("Falls since power-up: %d" % summ["arm_count"])
        print("Last fall: %d -> %d rpm, %d ms, end: %s" % (
            summ["shaft_start"] * RPM_PER_UNIT, summ["target"] * RPM_PER_UNIT, summ["fall_ms"],
            END.get(summ["end_cause"], summ["end_cause"])))
        print("Lowest speed: Hall %d rpm, observer %d rpm" % (
            summ["shaft_min"] * RPM_PER_UNIT, summ["obs_min"] * RPM_PER_UNIT))
        print("Iq peak %.1f A, bus peak %.2f V, bus guard %d ms, refused edges %d" % (
            summ["iq_peak"] / DIGIT_PER_A, summ["vbus_max_d"] * VOLT_PER_DIGIT,
            summ["guard_ms"], summ["glitch_count"]))
        a = response_per_amp(rows)
        if a is not None:
            print("Step 2: shaft response %.1f rpm/ms per A (firmware uses 69)" % a)
    if args.trigger and rows:
        errs = [abs(r["obs"] - r["shaft"]) / abs(r["shaft"]) for r in rows if abs(r["shaft"]) * RPM_PER_UNIT > 3000]
        if errs:
            errs.sort()
            print("Step 3: observer vs Hall average: median %.1f %%, worst %.1f %% (gate < 2 %%)" % (
                100 * errs[len(errs) // 2], 100 * errs[-1]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
