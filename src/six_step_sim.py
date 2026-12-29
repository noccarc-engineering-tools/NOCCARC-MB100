"""MTB100 six-step model, from Macawi additional documentation 2024-06-17.

Star connected, one pole pair. Winding axes:
    U (phase A) at 0 deg, V (phase B) at 120 deg, W (phase C) at 240 deg.
    180 deg is opposite U. It is not a winding.

180 deg six-step. All three windings carry current. The pattern alternates:
    two windings supply I each, the third returns 2I
    one winding supplies 2I, the other two return I each
The bus current is 2I in every step.

Every x and y is calculated:

    x = (2/3) * (iU*cos(0) + iV*cos(120) + iW*cos(240))
    y = (2/3) * (iU*sin(0) + iV*sin(120) + iW*sin(240))
    magnitude = hypot(x, y)
    angle = atan2(y, x)

Torque uses the same flux as the back-EMF, so a later FOC run can use
the same ampere. Speed is the result of that torque, not a slider.

    python sim/six_step_sim.py
    python sim/six_step_sim.py --check
"""

import collections
import importlib.util
import json
import math
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox


def _frozen():
    return bool(getattr(sys, "frozen", False))


def _fall_csv(sample):
    """Fall columns from the UART poll. Blank when this image has none."""
    parts = []
    for key in (
        "fall_target_rpm", "fall_i_cmd_ma", "fall_v_mv", "fall_shunt_ma",
        "fall_chart", "fall_brake", "fall_allow", "fall_on", "fall_hold", "fall_pulse",
        "fall_speed_rpm", "fall_ref_rpm", "fall_chart_target_rpm",
        "fall_chart_mv", "fall_bemf_mv", "fall_floor_mv", "fall_ceil_mv", "fall_vbus_mv",
        "fall_duty", "fall_p_mv", "fall_i_out_mv",
        "fall_want_rev", "fall_at_short", "fall_sync", "fall_rise", "fall_pair",
        "fall_blank", "fall_hall", "fall_step",
    ):
        value = sample.get(key)
        parts.append("" if value is None else str(int(value)))
    return ",".join(parts)


def _bundle_dir():
    """PyInstaller extract dir (_MEIPASS) or this script's folder."""
    if _frozen():
        return getattr(sys, "_MEIPASS", os.path.dirname(sys.executable))
    return os.path.dirname(os.path.abspath(__file__))


def _st_foc_monitor_dir():
    """Studio/ASPEP modules: source tree or bundled beside the installed app."""
    if _frozen():
        here = os.path.dirname(sys.executable)
        candidates = (
            os.path.join(_bundle_dir(), "st_foc_monitor"),
            os.path.join(here, "st_foc_monitor"),
            os.path.join(here, "_internal", "st_foc_monitor"),
        )
        for folder in candidates:
            if os.path.isdir(folder):
                return folder
    here = os.path.dirname(os.path.abspath(__file__))
    # NOCCARC-MB100 repo: src/st_foc_monitor beside this file.
    # Lab repo: sim/ and tools/st_foc_monitor side by side.
    beside = os.path.join(here, "st_foc_monitor")
    if os.path.isfile(os.path.join(beside, "link.py")):
        return beside
    return os.path.normpath(os.path.join(here, "..", "tools", "st_foc_monitor"))


def _load_st_modules():
    """ASPEP link and the 300 ms monitor math, shared with the ST firmware."""
    folder = _st_foc_monitor_dir()

    def load(name, filename):
        spec = importlib.util.spec_from_file_location(name, os.path.join(folder, filename))
        if spec is None or spec.loader is None:
            raise ImportError(filename)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    return load("st_foc_link", "link.py"), load("st_foc_metrics", "metrics.py")


def _load_studio_page():
    """STM Studio–style ELF/SWD page (same modules as tools/st_foc_monitor)."""
    folder = _st_foc_monitor_dir()
    if folder not in sys.path:
        sys.path.insert(0, folder)
    import studio_page as studio_mod
    return studio_mod


def _studio_memory_dir():
    root = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    folder = os.path.join(root, "MTB100")
    os.makedirs(folder, exist_ok=True)
    return folder

# Same CRC8 as drvCrc8[] in motor1_drive.c.
CRC8 = (
    0x00, 0x31, 0x62, 0x53, 0xC4, 0xF5, 0xA6, 0x97, 0xB9, 0x88, 0xDB, 0xEA, 0x7D, 0x4C, 0x1F, 0x2E,
    0x43, 0x72, 0x21, 0x10, 0x87, 0xB6, 0xE5, 0xD4, 0xFA, 0xCB, 0x98, 0xA9, 0x3E, 0x0F, 0x5C, 0x6D,
    0x86, 0xB7, 0xE4, 0xD5, 0x42, 0x73, 0x20, 0x11, 0x3F, 0x0E, 0x5D, 0x6C, 0xFB, 0xCA, 0x99, 0xA8,
    0xC5, 0xF4, 0xA7, 0x96, 0x01, 0x30, 0x63, 0x52, 0x7C, 0x4D, 0x1E, 0x2F, 0xB8, 0x89, 0xDA, 0xEB,
    0x3D, 0x0C, 0x5F, 0x6E, 0xF9, 0xC8, 0x9B, 0xAA, 0x84, 0xB5, 0xE6, 0xD7, 0x40, 0x71, 0x22, 0x13,
    0x7E, 0x4F, 0x1C, 0x2D, 0xBA, 0x8B, 0xD8, 0xE9, 0xC7, 0xF6, 0xA5, 0x94, 0x03, 0x32, 0x61, 0x50,
    0xBB, 0x8A, 0xD9, 0xE8, 0x7F, 0x4E, 0x1D, 0x2C, 0x02, 0x33, 0x60, 0x51, 0xC6, 0xF7, 0xA4, 0x95,
    0xF8, 0xC9, 0x9A, 0xAB, 0x3C, 0x0D, 0x5E, 0x6F, 0x41, 0x70, 0x23, 0x12, 0x85, 0xB4, 0xE7, 0xD6,
    0x7A, 0x4B, 0x18, 0x29, 0xBE, 0x8F, 0xDC, 0xED, 0xC3, 0xF2, 0xA1, 0x90, 0x07, 0x36, 0x65, 0x54,
    0x39, 0x08, 0x5B, 0x6A, 0xFD, 0xCC, 0x9F, 0xAE, 0x80, 0xB1, 0xE2, 0xD3, 0x44, 0x75, 0x26, 0x17,
    0xFC, 0xCD, 0x9E, 0xAF, 0x38, 0x09, 0x5A, 0x6B, 0x45, 0x74, 0x27, 0x16, 0x81, 0xB0, 0xE3, 0xD2,
    0xBF, 0x8E, 0xDD, 0xEC, 0x7B, 0x4A, 0x19, 0x28, 0x06, 0x37, 0x64, 0x55, 0xC2, 0xF3, 0xA0, 0x91,
    0x47, 0x76, 0x25, 0x14, 0x83, 0xB2, 0xE1, 0xD0, 0xFE, 0xCF, 0x9C, 0xAD, 0x3A, 0x0B, 0x58, 0x69,
    0x04, 0x35, 0x66, 0x57, 0xC0, 0xF1, 0xA2, 0x93, 0xBD, 0x8C, 0xDF, 0xEE, 0x79, 0x48, 0x1B, 0x2A,
    0xC1, 0xF0, 0xA3, 0x92, 0x05, 0x34, 0x67, 0x56, 0x78, 0x49, 0x1A, 0x2B, 0xBC, 0x8D, 0xDE, 0xEF,
    0x82, 0xB3, 0xE0, 0xD1, 0x46, 0x77, 0x24, 0x15, 0x3B, 0x0A, 0x59, 0x68, 0xFF, 0xCE, 0x9D, 0xAC,
)
BAUD = 223214
BENCH_SOF = 0x26
# V310_Driver_Board_V002 asks for 230400. Its 8 MHz clock lands at 228571.
# 230400 is inside that error. The MB100 link stays at 223214.
TIS310_BAUD = 230400
STATUS_SOF = 0x23


def crc8(data):
    crc = 0
    for byte in data:
        crc = CRC8[(byte ^ crc) & 0xFF]
    return crc & 0xFF


def command_frame(opcode, rpm):
    rpm = int(rpm) & 0xFFFFFFFF
    frame = [0x24, opcode & 0xFF,
             (rpm >> 24) & 0xFF, (rpm >> 16) & 0xFF, (rpm >> 8) & 0xFF, rpm & 0xFF]
    frame.append(crc8(frame[1:6]))
    frame.append(0x40)
    return bytes(frame)


# TI MCU drivingMode (UART cmd 3). Board default is Hall FOC (B1 boot).
DAC_FULL = 4096.0
RPM_FULL = 100000.0
DRIVE_MODE_LABELS = ("Six-step", "Hall FOC", "FAST")
DRIVE_MODE_CODE = {"Six-step": 3, "Hall FOC": 1, "FAST": 2}
ST_MODE_LABELS = ("—", "Six-step", "Hall FOC", "Sensorless")
ST_MODE_CODE = {"—": 0, "Six-step": 1, "Hall FOC": 2, "Sensorless": 3}
ST_MODE_NAME = {0: "none", 1: "Six-step", 2: "Hall FOC", 3: "Sensorless"}
ST_TRANSITION = {
    0: "holding",
    1: "switching",
    2: "done",
    3: "refused",
    4: "timed out",
    5: "armed",
    6: "observer did not lock",
    7: "stopped, turned backward",
    8: "stopping",
    9: "re-init",
}
# The Macawi driver (Panoramix) runs FOC only. It has no mode command.
MACAWI_MODE_LABELS = ("FOC",)
# Panoramix V6 section 6.10, request 'C': 'U' takes the speed from UART
# commands, 'A' from its analog input. The driver powers up in 'A'.
MACAWI_SOURCE_LABELS = ("UART (Python)", "DAC in (0-5 V)")
MACAWI_SOURCE_CODE = {"UART (Python)": "U", "DAC in (0-5 V)": "A"}
MACAWI_SOURCE_NAME = {"U": "UART (Python)", "A": "DAC in (0-5 V)"}
# Section 7.1: 0 to 5 V DC is 0 to about 100,000 rpm.
MACAWI_ANALOG_V = 5.0
MACAWI_ANALOG_RPM = 100000.0
# Section 6.4: the driver stops the motor after 500 ms without a request. A
# lost echo is sent again after 200 ms. With an echo every 100 ms the window may
# also stand still for almost 400 ms. A window that really hangs still stops the motor.
MACAWI_KEEP_MS = 100
# Section 6.13: status interval in ms, then the tags. Temperature, current and faults
# every 10 ms is the normal request.
MACAWI_STATUS = b"S000A#!>="
# While Studio logs dl.rpm the driver is asked for 3 ms. The message is 26 bytes or
# 2.26 ms at 115200. With the temperature it is 2.52 ms, too close to 3 ms, so the
# temperature is read by its own request once a second.
MACAWI_FAST_MS = 3
MACAWI_FAST_STATUS = b"S%04X#>=" % MACAWI_FAST_MS
MACAWI_FAST_BYTES = 26
MACAWI_TEMP_S = 1.0
# The board is asked for its mode once a second. Older than this is not shown as real.
ST_MODE_STALE_S = 5.0
ST_SOURCE_LABELS = ("Python", "PWM input", "Test duty")
ST_SOURCE_CODE = {"Python": 0, "PWM input": 1, "Test duty": 2}


def mode_frame(mode):
    """cmd 3: byte2 = drivingMode 1..3, rest zero."""
    return command_frame(3, (int(mode) & 0xFF) << 24)


def rpm_to_dac(rpm):
    if rpm <= 0:
        return 0
    return max(0, min(4096, int(round(float(rpm) * DAC_FULL / RPM_FULL))))


# Panoramix V6 respiratory-blower UART. 115200 8N1.
# Frame: payload, CRC-8 as two ASCII hex digits, ETB 0x17.
# CRC-8 poly 0x97, init 0, no reflection, no final XOR.
# The PDF example is payload "T!" -> CRC 0x75 -> 54 21 37 35 17.
MACAWI_BAUD = 115200
MACAWI_ETB = 0x17
MACAWI_TAG_SIZE = {"$": 1, "#": 4, "=": 6, "!": 2, ">": 4, "<": 4, "?": 4}
MACAWI_ERR = {
    0x00: "ok", 0x01: "EPERM", 0x02: "ENOENT", 0x05: "EIO", 0x07: "E2BIG",
    0x10: "EBUSY", 0x16: "EINVAL", 0x3D: "ENODATA", 0x4D: "EBADMSG",
    0x58: "ENOSYS", 0xFF: "unknown",
}


def autoscale_y(values):
    """Fit rpm samples on the vertical axis with a little room around them."""
    lo = min(values)
    hi = max(values)
    span = hi - lo
    if span < 1000.0:
        mid = (lo + hi) / 2.0
        lo = mid - 500.0
        hi = mid + 500.0
        span = 1000.0
    pad = span * 0.12
    lo -= pad
    hi += pad
    if min(values) >= 0.0 and lo < 0.0:
        lo = 0.0
    if hi <= lo:
        hi = lo + 1.0
    return lo, hi


def autoscale_amp(values):
    """Fit a current trace. Amperes are bipolar, so the axis is allowed below zero."""
    lo = min(values)
    hi = max(values)
    span = hi - lo
    if span < 0.2:
        mid = (lo + hi) / 2.0
        lo = mid - 0.1
        hi = mid + 0.1
        span = 0.2
    pad = span * 0.12
    lo -= pad
    hi += pad
    if hi <= lo:
        hi = lo + 0.2
    return lo, hi


def macawi_event_text(word):
    """Short reason from the Panoramix event word. Empty when nothing is wrong."""
    power_off = (word >> 3) & 1
    blocked = (word >> 2) & 1
    heat = (word >> 4) & 3
    volts = (word >> 6) & 3
    hall = (word >> 8) & 0x3F
    winding = (word >> 16) & 7
    if power_off:
        return "power pin off"
    if volts == 3:
        return "voltage too low"
    if volts == 2:
        return "voltage low"
    if hall:
        high = [name for name, bit in (("1", 1), ("2", 2), ("3", 4)) if hall & bit]
        low = [name for name, bit in (("1", 8), ("2", 16), ("3", 32)) if hall & bit]
        if len(high) == 3:
            text = "Hall stuck high"
        elif high:
            text = "Hall " + ",".join(high) + " stuck high"
        elif len(low) == 3:
            text = "Hall stuck low"
        else:
            text = "Hall " + ",".join(low) + " stuck low"
        if blocked:
            text += ", blocked"
        return text
    if winding:
        return "winding fault"
    if blocked:
        return "rotor blocked"
    if heat >= 2:
        return "motor hot"
    if (word & 3) == 2:
        return "self-test failed"
    return ""


def crc8_c2(data):
    crc = 0
    for byte in data:
        crc ^= byte & 0xFF
        for _bit in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x97) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def panoramix_frame(payload):
    crc = crc8_c2(payload)
    return bytes(payload) + ("%02X" % crc).encode("ascii") + bytes([MACAWI_ETB])


class MacawiClock:
    """Host time of each status message. The driver sends no time of its own.

    The driver sends at a fixed interval, but a USB adapter can hold several messages
    and deliver them together. The quickest arrivals show the real grid.
    """

    MEASURE_S = 0.5
    WINDOW_S = 3.0
    RECENT_S = 0.15

    def __init__(self, step_s, wire_s):
        self.asked = step_s
        self.step = None
        self.exact = True
        self.wire = wire_s
        self.count = 0
        self.missed = 0
        self.first = self.last = 0.0
        self._index = 0
        self._low = collections.deque()
        self._recent = collections.deque()

    def measured_ms(self):
        return 1000.0 * (self.last - self.first) / (self.count - 1) if self.count > 1 else None

    def time_of(self, arrived):
        """Time the message was sent, or None while the interval is still measured."""
        if self.count == 0:
            self.first = arrived
        self.count += 1
        self.last = arrived
        mean = (arrived - self.first) / max(1, self.count - 1)
        if self.step is None:
            if arrived - self.first < self.MEASURE_S:
                return None
            # The driver may not follow the interval it was asked for.
            self.exact = abs(mean / self.asked - 1.0) < 0.05
            self.step = self.asked if self.exact else mean
        elif not self.exact:
            self._index *= self.step / mean
            self.step = mean
        self._index += 1
        base = arrived - self.wire - self._index * self.step
        while self._low and self._low[-1][1] >= base:
            self._low.pop()
        self._low.append((arrived, base))
        while arrived - self._low[0][0] > self.WINDOW_S:
            self._low.popleft()
        offset = self._low[0][1]
        self._recent.append((arrived, base - offset))
        while arrived - self._recent[0][0] > self.RECENT_S:
            self._recent.popleft()
        if arrived - self._recent[0][0] > 0.6 * self.RECENT_S:
            behind = min(item[1] for item in self._recent)
            if behind > 0.7 * self.step:
                # Every recent message is late by whole steps: the driver left some out.
                skipped = max(1, int(round(behind / self.step)))
                self._index += skipped
                self.missed += skipped
                self._recent.clear()
        return offset + self._index * self.step


class MacawiFastLog:
    """Reads the port on its own thread while Studio logs the Macawi rpm.

    The window reads on a 10 ms timer and shows only the newest status. The bytes go
    to it as before through take(). Each rpm goes to the log from here.
    """

    def __init__(self, port, on_rows):
        self.port = port
        self.on_rows = on_rows
        self.error = None
        self.clock = MacawiClock(MACAWI_FAST_MS / 1000.0, MACAWI_FAST_BYTES * 10.0 / MACAWI_BAUD)
        self._buf = bytearray()
        self._chunks = collections.deque()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="MacawiFastLog", daemon=True)
        self._thread.start()

    def _run(self):
        try:
            while not self._stop.is_set():
                waiting = self.port.in_waiting
                if waiting:
                    data = self.port.read(waiting)
                    arrived = time.time()
                    self._chunks.append(data)
                    self._decode(data, arrived)
                time.sleep(0.002)
        except Exception as exc:
            self.error = exc

    def _decode(self, data, arrived):
        self._buf.extend(data)
        rows = []
        while True:
            end = self._buf.find(bytes([MACAWI_ETB]))
            if end < 0:
                if len(self._buf) > 256:
                    self._buf.clear()
                break
            payload = panoramix_check(bytes(self._buf[:end]))
            del self._buf[:end + 1]
            if not payload or panoramix_fields(payload[0])[1] != 1:
                continue
            tags = parse_panoramix_status(payload)
            if "=" not in tags or "!" in tags:
                # "!" is only in the 10 ms status from before the change.
                continue
            try:
                rpm = hex_signed(tags["="], 24)
            except ValueError:
                continue
            sent = self.clock.time_of(arrived)
            if sent is not None:
                rows.append((sent, rpm))
        if rows:
            self.on_rows(rows)

    def take(self):
        """Bytes for the window, in order. A port error shows up here as before."""
        data = bytearray()
        while self._chunks:
            data += self._chunks.popleft()
        if not data and self.error is not None:
            raise self.error
        return bytes(data)

    def stop(self):
        self._stop.set()
        if self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)


def send_on_end_byte(port, byte):
    """Ask a USB adapter to pass data on as soon as this byte arrives.

    An FTDI adapter otherwise holds short messages for its latency time, 16 ms by
    default. The event character is a Windows port setting. Other drivers ignore it.
    """
    handle = getattr(port, "_port_handle", None)
    if sys.platform != "win32" or handle is None:
        return False
    try:
        import ctypes
        from serial import win32

        dcb = win32.DCB()
        if not win32.GetCommState(handle, ctypes.byref(dcb)):
            return False
        dcb.EvtChar = bytes([byte])
        if not win32.SetCommState(handle, ctypes.byref(dcb)):
            return False
        return bool(win32.SetCommMask(handle, win32.EV_ERR | 0x0002))  # 0x0002: EV_RXFLAG
    except Exception:
        return False


def macawi_source_payload(code):
    """Request 'C': one mode byte, 'U' for UART or 'A' for the analog input."""
    if code not in MACAWI_SOURCE_NAME:
        raise ValueError("Macawi input is U or A")
    return b"C" + code.encode("ascii")


def macawi_input_volts(rpm):
    """Voltage on the analog speed input that asks for this rpm."""
    return max(0.0, min(MACAWI_ANALOG_V, float(rpm) * MACAWI_ANALOG_V / MACAWI_ANALOG_RPM))


def hex_signed(raw, bits):
    value = int(raw.decode("ascii"), 16)
    if value & (1 << (bits - 1)):
        value -= 1 << bits
    return value


def flag_rise(prev_flag, flag):
    """True on the sample where newCommand steps up to 400."""
    return flag == 400 and prev_flag != 400


def flag_clock_sample(clock, time_ms, rpm, cmd, new_command):
    """Advance one bench sample. The clock starts only on a step to 400.

    A frame with no newCommand word does not start the clock. A value other
    than 400, including the old response-time count, does not start it.
    clock holds flag, t0, rpm0, t1, rpm1, ms, delta, and done.
    Returns True on the sample that starts the clock.
    """
    if clock.get("done") or cmd is None or new_command is None:
        return False
    if clock.get("t0") is None:
        started = flag_rise(clock.get("flag"), new_command)
        clock["flag"] = new_command
        if not started:
            return False
        clock["t0"] = time_ms
        clock["rpm0"] = rpm
        return True
    clock["flag"] = new_command
    if time_ms < clock["t0"]:
        return False
    falling = cmd < clock["rpm0"]
    if not response_hit(cmd, rpm, falling):
        return False
    clock["t1"] = time_ms
    clock["rpm1"] = rpm
    clock["ms"] = time_ms - clock["t0"]
    clock["delta"] = rpm - clock["rpm0"]
    clock["done"] = True
    return False


def target_clock_sample(clock, time_ms, rpm, target):
    """Start rise and fall on the sample where the target rpm changes.

    The first target is only the baseline. A later different target starts
    the clock at that sample. Rise uses 5 percent, fall uses 15. A target
    of 0 is reached when the speed is within 500 rpm.
    Returns True on the sample that starts the clock.
    """
    if target is None:
        return False
    target = int(round(float(target)))
    prev = clock.get("target")
    if prev is None:
        clock["target"] = target
        return False
    if target != prev:
        clock["target"] = target
        clock["t0"] = time_ms
        clock["rpm0"] = rpm
        clock["done"] = False
        clock["t1"] = None
        clock["rpm1"] = None
        clock["ms"] = None
        clock["delta"] = None
        return True
    if clock.get("done") or clock.get("t0") is None or time_ms < clock["t0"]:
        return False
    cmd = clock["target"]
    falling = cmd < clock["rpm0"]
    if cmd == 0:
        hit = abs(rpm) <= 500
    else:
        hit = response_hit(cmd, rpm, falling)
    if not hit:
        return False
    clock["t1"] = time_ms
    clock["rpm1"] = rpm
    clock["ms"] = time_ms - clock["t0"]
    clock["delta"] = rpm - clock["rpm0"]
    clock["done"] = True
    return False


def response_hit(cmd, rpm, falling=False):
    """Rise is inside 5 percent. A fall is inside 15 percent.

    A fall goes past the target and comes back. The wider band takes the
    time when the speed first arrives near the target.
    """
    band = 0.15 if falling else 0.05
    return abs(rpm - cmd) <= abs(cmd) * band


def sample_at(points, t_ms, snap):
    """RPM at a timestamp. Snap uses a real sample. Free placement interpolates.

    The time and the rpm come from the acquired samples. A later zoom does
    not enter this calculation. Returns (time_ms, rpm, interpolated) or None.
    """
    if not points:
        return None
    if t_ms <= points[0][0]:
        return points[0][0], points[0][1], (not snap) and t_ms != points[0][0]
    if t_ms >= points[-1][0]:
        last = points[-1]
        return last[0], last[1], (not snap) and t_ms != last[0]
    lo = 0
    hi = len(points) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if points[mid][0] <= t_ms:
            lo = mid
        else:
            hi = mid
    t0, y0 = points[lo]
    t1, y1 = points[hi]
    if snap:
        if abs(t_ms - t0) <= abs(t1 - t_ms):
            return t0, y0, False
        return t1, y1, False
    if t1 == t0:
        return t0, y0, False
    frac = (t_ms - t0) / float(t1 - t0)
    if frac == 0.0:
        return t0, y0, False
    if frac == 1.0:
        return t1, y1, False
    return t_ms, y0 + (y1 - y0) * frac, True


def characterize(points, t0, cmd, rpm0, t_end=None, horizon_ms=8000):
    """10–90 rise, overshoot, and settling from timestamped samples.

    A missing crossing stays None. The result is separate from the
    response time already shown on the graph.
    """
    if t0 is None or cmd is None or rpm0 is None:
        return {"status": "Insufficient Data"}
    end = t0 + horizon_ms
    if t_end is not None:
        end = min(end, t_end)
    series = [p for p in points if t0 <= p[0] <= end]
    if len(series) < 2:
        return {"status": "Insufficient Data"}
    span = cmd - rpm0
    if abs(span) < 1.0:
        return {"status": "Insufficient Data"}
    rising = span > 0

    def crossed(level):
        prev_t, prev_y = series[0]
        for t_ms, rpm in series[1:]:
            if rising and prev_y < level <= rpm:
                frac = 0.0 if rpm == prev_y else (level - prev_y) / float(rpm - prev_y)
                return prev_t + (t_ms - prev_t) * frac
            if (not rising) and prev_y > level >= rpm:
                frac = 0.0 if rpm == prev_y else (prev_y - level) / float(prev_y - rpm)
                return prev_t + (t_ms - prev_t) * frac
            prev_t, prev_y = t_ms, rpm
        return None

    t10 = crossed(rpm0 + 0.10 * span)
    t90 = crossed(rpm0 + 0.90 * span)
    rise = None if t10 is None or t90 is None else t90 - t10
    rpms = [rpm for _t, rpm in series]
    peak = max(rpms) if rising else min(rpms)
    over = ((peak - cmd) if rising else (cmd - peak)) / abs(span) * 100.0
    if over < 0.0:
        over = 0.0
    band = max(abs(span) * 0.05, 1.0)
    # Last sample outside the band; settle starts on the next sample. O(n).
    last_out = -1
    for index, (_t_ms, rpm) in enumerate(series):
        if abs(rpm - cmd) > band:
            last_out = index
    settle = None
    if last_out + 1 < len(series):
        settle = series[last_out + 1][0] - t0
    final = series[-1][1]
    return {
        "status": "ok",
        "rise_10_90_ms": rise,
        "overshoot_pct": over,
        "settling_ms": settle,
        "max_rpm": max(rpms),
        "min_rpm": min(rpms),
        "final_rpm": final,
        "steady_error_rpm": final - cmd,
        "samples": len(series),
    }


BENCH_FRAME_LEN = 16


def parse_bench(frame):
    """MCU bench frame. 13 bytes is the running image. 16 bytes adds response time."""
    if not frame or frame[0] != BENCH_SOF:
        return None
    if len(frame) == 13 and frame[12] == 0x40 and crc8(frame[1:11]) == frame[11]:
        return {
            "ms": int.from_bytes(frame[1:5], "big"),
            "rpm": int.from_bytes(frame[5:9], "big"),
            "temp": int.from_bytes(frame[9:11], "big", signed=True) / 10.0,
            "new_command": None,
            "response_ms": None,
            "reached": None,
        }
    if len(frame) == 16 and frame[15] == 0x40 and crc8(frame[1:14]) == frame[14]:
        return {
            "ms": int.from_bytes(frame[1:5], "big"),
            "rpm": int.from_bytes(frame[5:9], "big"),
            "temp": int.from_bytes(frame[9:11], "big", signed=True) / 10.0,
            "new_command": int.from_bytes(frame[11:13], "big"),
            "response_ms": None,
            "reached": frame[13],
        }
    return None


def parse_status(frame):
    """V310 10-byte status. 0x23, rpm, slow id, slow int16, CRC8, 0x40."""
    if len(frame) != 10 or frame[0] != STATUS_SOF or frame[9] != 0x40:
        return None
    if crc8(frame[1:8]) != frame[8]:
        return None
    return {
        "rpm": int.from_bytes(frame[1:5], "big"),
        "slow_id": frame[5],
        "slow": int.from_bytes(frame[6:8], "big", signed=True),
    }


def parse_panoramix_status(payload):
    start = 0
    if len(payload) >= 2 and payload[0] == payload[1] == ord("$"):
        start = 1
    elif payload and chr(payload[0]) not in MACAWI_TAG_SIZE:
        start = 1
    index = start
    tags = {}
    while index < len(payload):
        tag = chr(payload[index])
        size = MACAWI_TAG_SIZE.get(tag)
        if size is None:
            break
        if tag == "#" and index + 9 <= len(payload):
            later = chr(payload[index + 5])
            end = index + 9
            if later not in MACAWI_TAG_SIZE and (end == len(payload) or chr(payload[end]) in MACAWI_TAG_SIZE):
                size = 8
        if index + 1 + size > len(payload):
            break
        tags[tag] = payload[index + 1:index + 1 + size]
        index += 1 + size
    return tags


def panoramix_fields(byte):
    """Retransmit bit, packet type, message id. Type 1 is status, 2 request, 3 response."""
    return (byte >> 7) & 1, (byte >> 5) & 3, byte & 0x1F


def panoramix_check(frame):
    """Bytes between ETB marks. Returns the packet when the CRC and the shape match."""
    if len(frame) < 3 or len(frame) > 255:
        return None
    crc_text = frame[-2:]
    payload = frame[:-2]
    if any(byte < 0x20 for byte in payload):
        return None
    try:
        text = crc_text.decode("ascii")
        crc_value = int(text, 16)
    except ValueError:
        return None
    if crc8_c2(payload) != crc_value:
        return None
    return payload


def panoramix_error(payload):
    if len(payload) < 3:
        return None
    try:
        return int(payload[1:3].decode("ascii"), 16)
    except ValueError:
        return None


# Document values. Comma decimals in the PDF are written here as dots.
VDC_V = 24.0
NOMINAL_BUS_A = 2.0
RPM_BEMF = 3000.0
VLL_RMS_AT_3000 = 0.525
R_PHASE_PHASE_OHM = 0.600
L_PHASE_PHASE_MH = 0.113
KT_DATASHEET_NM_PER_A = 2.62e-3
POLE_PAIRS = 1
RPM_MAX = 100000.0
ACCEL_RPM = 50000.0
ACCEL_SEC = 0.1

# Y connection: line-to-line resistance and inductance are two phases in series.
R_PHASE_OHM = R_PHASE_PHASE_OHM / 2.0
L_PHASE_H = (L_PHASE_PHASE_MH * 1.0e-3) / 2.0

# 0.525 Vrms phase-phase -> phase peak / Hz.
# Vphase_peak = Vll_rms / sqrt(3) * sqrt(2); divide by 50 Hz.
KE_V_PER_HZ = VLL_RMS_AT_3000 / math.sqrt(3.0) * math.sqrt(2.0) / (RPM_BEMF / 60.0)
LAMBDA_WB = KE_V_PER_HZ / (2.0 * math.pi)
# FOC torque per amp of the current vector: T = 1.5 * pole_pairs * lambda * iq
KT_MODEL_NM_PER_A = 1.5 * POLE_PAIRS * LAMBDA_WB

# Inertia for which the firmware speed gain, 0.08 A/Hz, is a 10 Hz loop.
# 10 Hz is the current bandwidth divided by 20. Using 2 A of bus current
# as if it were torque current made the rotor about 30 times too light,
# and the speed loop hunted.
J_KGM2 = (0.08 * KT_MODEL_NM_PER_A) / (2.0 * math.pi * 10.0)

# BOOSTXL-DRV8323RS shunt and the gain the firmware scale uses.
# Full scale 47.142857 A = 3.3 V / (10 V/V * 0.007 ohm).
R_SENSE_OHM = 0.007
CSA_GAIN_FW = 10.0

# PK Precision reading on the 24 V supply, not the phase rms.
# 60 000 rpm is 2.7 A with the +20° offset in place. The other points are
# the measured supply current. Phase rms is a result of the windings.
SUPPLY_A_TABLE = (
    (0.0, 0.0),
    (10000.0, 0.10),
    (20000.0, 0.20),
    (30000.0, 0.40),
    (40000.0, 0.70),
    (50000.0, 1.60),
    (60000.0, 2.70),
)
# Iron loss at 60 000 rpm. It draws supply current and does not make torque.
CORE_W_AT_60K = 8.0
K_AERO = 1.0


def supply_a_table(rpm):
    x = abs(rpm)
    rows = SUPPLY_A_TABLE
    if x >= rows[-1][0]:
        r0, a0 = rows[-2]
        r1, a1 = rows[-1]
        return a1 + (a1 - a0) * (x - r1) / (r1 - r0)
    for index in range(1, len(rows)):
        r0, a0 = rows[index - 1]
        r1, a1 = rows[index]
        if x <= r1:
            return a0 + (a1 - a0) * (x - r0) / (r1 - r0)
    return 0.0


def aero_torque(rpm, scale):
    """Fan torque. It depends on speed only, not on the drive angle."""
    omega = abs(rpm) * TWO_PI / 60.0
    if omega < 1.0:
        return 0.0
    core = ACTIVE.get("core_w", CORE_W_AT_60K) * (abs(rpm) / 60000.0) ** 2
    power = supply_a_table(rpm) * VDC_V - core
    if power <= 0.0:
        return 0.0
    # P = Kt·iq·ω + 1.5·Rs·iq² when the +20° offset keeps the current on the torque axis.
    copper = 1.5 * R_PHASE_OHM
    bemf = KT_MODEL_NM_PER_A * omega
    iq = (-bemf + math.sqrt(bemf * bemf + 4.0 * copper * power)) / (2.0 * copper)
    return max(0.0, scale) * KT_MODEL_NM_PER_A * iq

# Values the bench changes while tuning. The window writes these live.
# Current Kp and Ki match setupControllers(): Kp = L·2π·BW, Ki = 0.25·(R/L)·Ts.
BW_HZ = 200.0
TS_CURRENT_S = 1.0 / 30000.0
KP_I_DEFAULT = L_PHASE_H * (2.0 * math.pi * BW_HZ)
KI_I_DEFAULT = 0.25 * (R_PHASE_OHM / L_PHASE_H) * TS_CURRENT_S
DEFAULTS = {
    "vdc": VDC_V,
    "rs": R_PHASE_OHM,
    "l_h": L_PHASE_H,
    "flux": KE_V_PER_HZ,
    "poles": float(POLE_PAIRS),
    "inertia": J_KGM2,
    "i_max": 10.0,
    "oc_a": 15.0,
    "kp_spd": 0.08,
    "ki_spd": 0.001047,
    "bw_hz": BW_HZ,
    "kp_i": KP_I_DEFAULT,
    "ki_i": KI_I_DEFAULT,
    "accel": 18800.0,
    "speed_cmd": 0.0,
    "rpm_min": 500.0,
    "hall_offset": 20.0,
    "hall_delta": 10.0,
    "flow_slpm": 300.0,
    "flow_rpm": 60000.0,
    "k_aero": K_AERO,
    "core_w": CORE_W_AT_60K,
    "vs_pu": 0.66,
    "speed_div": 10.0,
    "pwm_khz": 60.0,
    "isr_ticks": 2.0,
    "hall_lead_us": 0.0,
    "id_ref": 0.0,
}
ACTIVE = dict(DEFAULTS)

WINDING_DEG = (0.0, 120.0, 240.0)

# Multipliers of I. Bus current is 2I. Field angle is calculated, not stored.
STEPS = (
    ("U supplies, V and W return", (2.0, -1.0, -1.0)),
    ("U and V supply, W returns", (1.0, 1.0, -2.0)),
    ("V supplies, U and W return", (-1.0, 2.0, -1.0)),
    ("V and W supply, U returns", (-2.0, 1.0, 1.0)),
    ("W supplies, U and V return", (-1.0, -1.0, 2.0)),
    ("U and W supply, V returns", (1.0, -2.0, 1.0)),
)


def wrap_deg(deg):
    deg = deg % 360.0
    if deg > 180.0:
        deg -= 360.0
    return deg


def stator_terms(i_u, i_v, i_w):
    """Cosine and sine contribution of each winding, then x and y."""
    currents = (i_u, i_v, i_w)
    terms = []
    sum_cos = 0.0
    sum_sin = 0.0
    for amps, deg in zip(currents, WINDING_DEG):
        c = math.cos(math.radians(deg))
        s = math.sin(math.radians(deg))
        terms.append((deg, amps, c, s, amps * c, amps * s))
        sum_cos += amps * c
        sum_sin += amps * s
    if abs(sum_cos) < 1.0e-9:
        sum_cos = 0.0
    if abs(sum_sin) < 1.0e-9:
        sum_sin = 0.0
    x = (2.0 / 3.0) * sum_cos
    y = (2.0 / 3.0) * sum_sin
    magnitude = math.hypot(x, y)
    angle = math.degrees(math.atan2(y, x)) % 360.0
    return terms, x, y, magnitude, angle


def foc_phase_currents(theta_deg, id_a, iq_a):
    """Inverse Park. theta is the rotor angle. Returns one row per winding."""
    rows = []
    for offset in (0.0, -120.0, -240.0):
        ang = theta_deg + offset
        c = math.cos(math.radians(ang))
        s = math.sin(math.radians(ang))
        rows.append((ang % 360.0, c, s, id_a * c - iq_a * s, id_a * c, -iq_a * s))
    return rows


def park(x, y, theta_deg):
    """Forward Park. theta is the rotor angle."""
    c = math.cos(math.radians(theta_deg))
    s = math.sin(math.radians(theta_deg))
    id_a = x * c + y * s
    iq_a = -x * s + y * c
    return id_a, iq_a


def currents_for(index, amps):
    mult = STEPS[index][1]
    return tuple(m * amps for m in mult)


def sector_index(rotor_deg):
    """Hall sector: hold the field about 90 deg ahead of the rotor north."""
    return int(math.floor((rotor_deg + 120.0) / 60.0)) % 6


def field_angle(index):
    _terms, _x, _y, _mag, angle = stator_terms(*currents_for(index, 1.0))
    return angle


def lambda_wb():
    return ACTIVE["flux"] / (2.0 * math.pi)


def available_amps(omega, lead_deg):
    """Current I the DC bus can still push through 3*R plus back-EMF."""
    sin_lead = max(0.0, math.sin(math.radians(lead_deg)))
    e_peak = lambda_wb() * max(omega, 0.0)
    v_bemf = 1.5 * e_peak * sin_lead
    headroom = ACTIVE["vdc"] - v_bemf
    if headroom <= 0.0:
        return 0.0
    rs = ACTIVE["rs"] if ACTIVE["rs"] > 1.0e-4 else 1.0e-4
    return headroom / (3.0 * rs)


def plant_step(rotor_deg, omega, i_cmd, dt):
    index = sector_index(rotor_deg)
    angle = field_angle(index)
    lead = wrap_deg(angle - rotor_deg)
    limit = min(ACTIVE["i_max"], available_amps(omega, lead))
    i_act = min(limit, max(-limit, i_cmd))
    _terms, _x, _y, mag, _angle = stator_terms(*currents_for(index, i_act))
    torque = 1.5 * ACTIVE["poles"] * lambda_wb() * mag * math.sin(math.radians(lead))
    t_load = ACTIVE["k_aero"] * omega * abs(omega)
    inertia = ACTIVE["inertia"] if ACTIVE["inertia"] > 1.0e-9 else 1.0e-9
    alpha = (torque - t_load) / inertia
    omega += alpha * dt
    rotor_deg = (rotor_deg + math.degrees(omega * dt)) % 360.0
    return rotor_deg, omega, i_act, torque, alpha


def print_check():
    print("Ke %.8f V/Hz   lambda %.8f Wb" % (KE_V_PER_HZ, LAMBDA_WB))
    print("Kt model %.4f mNm/A   Kt sheet %.2f mNm/A" % (
        KT_MODEL_NM_PER_A * 1.0e3, KT_DATASHEET_NM_PER_A * 1.0e3))
    print("Rphase %.3f ohm   Lphase %.2f uH   J %.3e kg m^2" % (
        R_PHASE_OHM, L_PHASE_H * 1.0e6, J_KGM2))
    print("step  pattern                         iU    iV    iW       x       y     mag   angle")
    for n, (name, _m) in enumerate(STEPS):
        terms, x, y, mag, ang = stator_terms(*currents_for(n, 1.0))
        iu, iv, iw = currents_for(n, 1.0)
        print("%4d  %-32s %5.1f %5.1f %5.1f  %7.3f %7.3f %7.3f %7.1f" % (
            n + 1, name, iu, iv, iw, x, y, mag, ang))
        for deg, amps, c, s, ic, isin in terms:
            print("        %3.0f deg  i=%5.2f  cos=%7.4f  sin=%7.4f  i cos=%7.3f  i sin=%7.3f" % (
                deg, amps, c, s, ic, isin))
    rotor = 0.0
    omega = 0.0
    for _ in range(500):
        rotor, omega, _i, _t, _a = plant_step(rotor, omega, 1.0, 0.0001)
    rpm = omega * 60.0 / (2.0 * math.pi)
    print("after 0.05 s at I=1 A, rpm = %.0f" % rpm)


# Hall FOC lesson. Frame trim is hallAngleOffset_deg = +20 deg only.
# The 10 deg Hall delta is the direction shift inside HALL_run, not part of that +20.

TWO_PI = 2.0 * math.pi
DT = 1.0 / 30000.0
ONE_OVER_THREE = 1.0 / 3.0
ONE_OVER_SQRT3 = 1.0 / math.sqrt(3.0)
SQRT3_OVER_2 = math.sqrt(3.0) / 2.0
# The Hall parts are fixed on the rotor. Reverse Hall subtracts the
# direction angle, the offset is added after that, and +30° is the middle
# of the sector. The sensor position is the mounting that makes those
# three meet the rotor when the offset is the firmware +20°.
HALL_HALF_RAD = math.pi / 6.0
HALL_ALIGN_SHIFT_RAD = math.radians(-10.0 + 20.0 + 30.0)
HALL_FOC_ON_HZ = 6.0
HALL_FOC_OFF_HZ = 4.0
HALL_SPEED_FAST_ON_HZ = 90.0
HALL_SPEED_FAST_OFF_HZ = 110.0
START_CURRENT_A = 1.0
# MTB100 hallAngleBuf. Index 0 repeats state 6.
HALL_TABLE = (2.06236, -1.10406, 3.06368, -2.14075, 0.97932, -0.05694, 2.06236)
HALL_ENTRY = (
    (4, 0.97932),
    (6, 2.06236),
    (2, 3.06368),
    (3, 4.142435),
    (1, 5.179125),
    (5, 6.226245),
)


def wrap_rad(angle):
    x = angle % TWO_PI
    if x > math.pi:
        x -= TWO_PI
    if x <= -math.pi:
        x += TWO_PI
    return x


def hall_state(theta):
    x = theta % TWO_PI
    if x < 0.0:
        x += TWO_PI
    state = 5
    for name, edge in HALL_ENTRY:
        if x >= edge:
            state = name
    return state


def sat(value, lo, hi):
    return min(hi, max(lo, value))


def series_pi(ref, fback, kp, ki, ui, lo, hi):
    up = kp * (ref - fback)
    ui_next = sat(ui + ki * up, lo, hi)
    return sat(up + ui_next, lo, hi), ui_next


class FocLesson:
    """Clarke, then Park, then the DRV8323. Step walks that order. Play runs it."""

    def __init__(self, root):
        self.root = root
        self.playing = False
        self.mon_next = 0.0
        self.view = "clarke"
        self.need_sample = True
        self.job = None
        self.fields = {}
        self.estimator = tk.StringVar(value="HALL")
        self._zero_plant()
        self._build()
        self.refresh()

    def _zero_plant(self):
        self.id = 0.0
        self.iq = 0.0
        self.id_flux = 0.0
        self.iq_flux = 0.0
        self.theta = 0.0
        self.theta_foc = 0.0
        self.rpm = 0.0
        self.speed_int = 0.0
        self.ui_d = 0.0
        self.ui_q = 0.0
        self.ui_spd = 0.0
        self.iq_ref = 0.0
        self.vd = 0.0
        self.vq = 0.0
        self.tick = 0
        self.iu = self.iv = self.iw = 0.0
        self.ialpha = self.ibeta = 0.0
        self.id_m = self.iq_m = 0.0
        self.duty = [0.5, 0.5, 0.5]
        self.idc = 0.0
        self.hall = 3
        self.hall_prev = -1
        self.hall_run = 0.0
        self.hall_corr = 0.0
        self.hall_edge = 0.0
        self.hall_span = math.pi / 3.0
        self.cross_time = None
        self.hall_period = 0.0
        self.hall_since = 0.0
        self.tooth0 = 0.0
        self.tooth1 = 0.0
        self.tooth_hist = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.tooth_i = 0
        self.speed_rev = 0.0
        self.tooth_state = -1
        self.speed_hz = 0.0
        self.speed_cap = 0.0
        self.hall_foc = False
        self.hall_fast = True
        self.open_hz = 0.0
        self.angle_gen = math.pi / 2.0
        self.edge_deg = 0.0
        self.frame_deg = 20.0
        self.fault = False
        self.hist = []
        self.t_ms = 0.0

    def _build(self):
        bar = tk.Frame(self.root, bg="#111827", height=64)
        bar.pack(fill=tk.X)
        bar.pack_propagate(False)
        self.supply_v = tk.Label(bar, bg="#111827", fg="white", font=("Segoe UI", 16, "bold"))
        self.supply_i = tk.Label(bar, bg="#111827", fg="white", font=("Segoe UI", 16, "bold"))
        self.supply_rpm = tk.Label(bar, bg="#111827", fg="#93c5fd", font=("Segoe UI", 16, "bold"))
        self.supply_flow = tk.Label(bar, bg="#111827", fg="#86efac", font=("Segoe UI", 16, "bold"))
        self.supply_mode = tk.Label(bar, bg="#111827", fg="#fde68a", font=("Segoe UI", 14))
        for widget in (self.supply_v, self.supply_i, self.supply_rpm, self.supply_flow, self.supply_mode):
            widget.pack(side=tk.LEFT, padx=18, pady=14)

        phases = tk.Frame(self.root, bg="#18181b")
        phases.pack(fill=tk.X)
        self.iu_lbl = tk.Label(phases, bg="#18181b", fg="#60a5fa", font=("Segoe UI", 18, "bold"), cursor="hand2")
        self.iv_lbl = tk.Label(phases, bg="#18181b", fg="#fb923c", font=("Segoe UI", 18, "bold"), cursor="hand2")
        self.iw_lbl = tk.Label(phases, bg="#18181b", fg="#c4b5fd", font=("Segoe UI", 18, "bold"), cursor="hand2")
        self.id_lbl = tk.Label(phases, bg="#18181b", fg="#fde68a", font=("Segoe UI", 18, "bold"))
        self.iq_lbl = tk.Label(phases, bg="#18181b", fg="#86efac", font=("Segoe UI", 18, "bold"))
        for widget in (self.iu_lbl, self.iv_lbl, self.iw_lbl):
            widget.bind("<Button-1>", lambda _e: self._select("signals"))
        for widget in (self.iu_lbl, self.iv_lbl, self.iw_lbl):
            widget.pack(side=tk.LEFT, padx=22, pady=8)
        for widget in (self.id_lbl, self.iq_lbl):
            widget.pack(side=tk.LEFT, padx=22, pady=8)

        body = tk.Frame(self.root, bg="#eef2f6")
        body.pack(fill=tk.BOTH, expand=True)

        sheet = tk.Frame(body, bg="white", width=372, highlightthickness=1, highlightbackground="#dbe3ee")
        sheet.pack(side=tk.RIGHT, fill=tk.Y)
        sheet.pack_propagate(False)
        self._build_parameters(sheet)

        left = tk.Frame(body, bg="#f4f4f5")
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=12, pady=10)

        chain = tk.Frame(left, bg="#f4f4f5")
        chain.pack(fill=tk.X)
        self.block_btns = {}
        for key, title in (("clarke", "Clarke"), ("park", "Park"), ("drv", "DRV8323RS"), ("signals", "Signals")):
            btn = tk.Button(
                chain, text=title, width=14, height=2, font=("Segoe UI", 13, "bold"),
                command=lambda name=key: self._select(name),
            )
            btn.pack(side=tk.LEFT, padx=(0, 8))
            self.block_btns[key] = btn

        controls = tk.Frame(left, bg="#f4f4f5")
        controls.pack(fill=tk.X, pady=(8, 6))
        self.step_btn = tk.Button(controls, text="Step", width=10, command=self.on_step)
        self.step_btn.pack(side=tk.LEFT)
        self.play_btn = tk.Button(controls, text="Play", width=10, command=self.on_play)
        self.play_btn.pack(side=tk.LEFT, padx=6)
        tk.Button(controls, text="Reset", width=10, command=self.on_reset).pack(side=tk.LEFT)
        self.stage_lbl = tk.Label(controls, bg="#f4f4f5", fg="#111", font=("Segoe UI", 11))
        self.stage_lbl.pack(side=tk.LEFT, padx=12)

        view = tk.Frame(left, bg="#f4f4f5")
        view.pack(fill=tk.BOTH, expand=True)
        self.detail = tk.Text(
            view, bg="white", fg="#111", font=("Consolas", 12),
            relief=tk.FLAT, padx=12, pady=10, wrap=tk.WORD,
        )
        self.detail.pack(fill=tk.BOTH, expand=True)
        self.detail.configure(state=tk.DISABLED)
        self.sig = tk.Canvas(view, bg="white", highlightthickness=0)
        self.sig.bind("<Configure>", self._on_sig_resize)

    def _build_parameters(self, sheet):
        head = tk.Frame(sheet, bg="white")
        head.pack(fill=tk.X)
        tk.Label(head, text="SETTABLE PARAMETERS", bg="white", fg="#64748b",
                 font=("Segoe UI", 9, "bold")).pack(anchor="w", padx=14, pady=(12, 0))
        tk.Label(head, text="Speed command", bg="white", fg="#0f172a",
                 font=("Segoe UI", 12, "bold")).pack(anchor="w", padx=14, pady=(8, 0))
        speed = tk.Frame(head, bg="white")
        speed.pack(fill=tk.X, padx=14, pady=(4, 2))
        self.fields["speed_cmd"] = tk.StringVar(value="0")
        ent = tk.Entry(speed, textvariable=self.fields["speed_cmd"], font=("Consolas", 22),
                       justify="right", relief=tk.FLAT, bg="#f8fafc", width=8,
                       highlightthickness=1, highlightbackground="#93c5fd", highlightcolor="#2563eb")
        ent.pack(side=tk.LEFT, ipady=4)
        tk.Label(speed, text="rpm", bg="white", fg="#334155", font=("Segoe UI", 14)).pack(side=tk.LEFT, padx=8)
        ent.bind("<Return>", lambda _e: self.refresh())
        ent.bind("<FocusOut>", lambda _e: self.refresh())
        tk.Label(head, bg="white", fg="#64748b", justify=tk.LEFT, font=("Segoe UI", 9),
                 text="Press Enter, then Play. Below the run-above speed the blower stays off.").pack(
            anchor="w", padx=14, pady=(0, 6))
        self._param(head, "hall_offset", "Angle offset", "°")
        self._param(head, "hall_delta", "Direction angle", "°")
        tk.Label(head, bg="white", fg="#64748b", justify=tk.LEFT, font=("Segoe UI", 8),
                 text="Direction is added on a positive speed\nand subtracted on a negative speed.").pack(
            anchor="w", padx=14, pady=(0, 8))
        tk.Frame(sheet, bg="#e2e8f0", height=1).pack(fill=tk.X)

        holder = tk.Frame(sheet, bg="white")
        holder.pack(fill=tk.BOTH, expand=True)
        canvas = tk.Canvas(holder, bg="white", highlightthickness=0, width=348)
        scroll = tk.Scrollbar(holder, orient=tk.VERTICAL, command=canvas.yview)
        canvas.configure(yscrollcommand=scroll.set)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        inner = tk.Frame(canvas, bg="white")
        window = canvas.create_window((0, 0), window=inner, anchor="nw")
        inner.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(window, width=e.width))

        groups = (
            ("Speed", (
                ("rpm_min", "Run above", "rpm"),
                ("accel", "Ramp", "Hz/s"),
            )),
            ("Speed regulator", (
                ("kp_spd", "Proportional Kp", "A/Hz"),
                ("ki_spd", "Integral Ki", ""),
                ("speed_div", "Loop divider", ""),
                ("i_max", "Iq limit", "A"),
            )),
            ("Current regulator", (
                ("bw_hz", "Bandwidth", "Hz"),
                ("kp_i", "Proportional Kp", ""),
                ("ki_i", "Integral Ki", ""),
                ("id_ref", "Id command", "A"),
                ("oc_a", "Over-current trip", "A"),
            )),
            ("Hall", (
                ("hall_lead_us", "Lead", "µs"),
            )),
            ("Motor", (
                ("rs", "Resistance Rs", "ohm"),
                ("l_h", "Inductance L", "H"),
                ("flux", "Flux", "V/Hz"),
                ("poles", "Pole pairs", ""),
                ("inertia", "Inertia", "kg·m²"),
                ("core_w", "Core loss at 60k", "W"),
            )),
            ("Inverter", (
                ("vdc", "Supply", "V"),
                ("vs_pu", "Voltage limit", "pu"),
                ("pwm_khz", "PWM frequency", "kHz"),
                ("isr_ticks", "PWM periods per calc", ""),
            )),
            ("Flow", (
                ("flow_slpm", "Full-speed flow", "SLPM"),
                ("flow_rpm", "Flow rated speed", "rpm"),
                ("k_aero", "Load scale", ""),
            )),
        )
        for title, rows in groups:
            self._section(inner, title)
            for key, label, unit in rows:
                self._param(inner, key, label, unit)

        self._section(inner, "Angle source")
        tk.Radiobutton(inner, text="Hall FOC", variable=self.estimator, value="HALL",
                       bg="white", activebackground="white", anchor="w",
                       font=("Segoe UI", 10), command=self.refresh).pack(fill=tk.X, padx=8)
        tk.Radiobutton(inner, text="Sensorless FAST", variable=self.estimator, value="FAST",
                       bg="white", activebackground="white", anchor="w",
                       font=("Segoe UI", 10), command=self.refresh).pack(fill=tk.X, padx=8)
        tk.Label(inner, bg="white", fg="#64748b", justify=tk.LEFT, font=("Segoe UI", 8),
                 text="Hall FOC uses the angle offset.\nSensorless leaves that offset off.").pack(
            anchor="w", padx=14, pady=(2, 6))

        self._section(inner, "DRV8323RS")
        self.pwm_mode = tk.StringVar(value="6")
        self.dead_ns = tk.StringVar(value="100")
        self.vds_v = tk.StringVar(value="1.700")
        self.csa_gain = tk.StringVar(value="10")
        self.ocp_mode = tk.StringVar(value="auto retry")
        self._menu(inner, "PWM mode", self.pwm_mode, ("6", "3", "1"))
        self._menu(inner, "Dead time", self.dead_ns, ("50", "100", "200", "400"))
        self._menu(inner, "VDS trip", self.vds_v, ("0.060", "0.750", "1.500", "1.700", "1.880"))
        self._menu(inner, "CSA gain", self.csa_gain, ("5", "10", "20", "40"))
        self._menu(inner, "OCP mode", self.ocp_mode, ("latched", "auto retry", "report only", "disabled"))

        actions = tk.Frame(inner, bg="white")
        actions.pack(fill=tk.X, padx=12, pady=12)
        tk.Button(actions, text="Gains from bandwidth", command=self._gains_from_bw).pack(fill=tk.X)
        tk.Button(actions, text="Firmware defaults", command=self._restore).pack(fill=tk.X, pady=(6, 0))

        def wheel(event):
            canvas.yview_scroll(-1 if event.delta > 0 else 1, "units")
            return "break"

        def bind_wheel(widget):
            widget.bind("<MouseWheel>", wheel)
            for child in widget.winfo_children():
                bind_wheel(child)

        inner.bind("<Map>", lambda _e: bind_wheel(inner))
        bind_wheel(inner)
        canvas.bind("<MouseWheel>", wheel)

    def _section(self, parent, title):
        bar = tk.Frame(parent, bg="white")
        bar.pack(fill=tk.X, pady=(12, 2))
        tk.Frame(bar, bg="#2563eb", width=3, height=14).pack(side=tk.LEFT, padx=(12, 6))
        tk.Label(bar, text=title, bg="white", fg="#1e3a8a",
                 font=("Segoe UI", 10, "bold")).pack(side=tk.LEFT)

    def _param(self, parent, key, label, unit):
        row = tk.Frame(parent, bg="white")
        row.pack(fill=tk.X, padx=8, pady=1)
        tk.Label(row, text=label, bg="white", fg="#334155", anchor="w",
                 font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=(4, 6))
        var = tk.StringVar(value=("%.6g" % DEFAULTS[key]))
        ent = tk.Entry(row, textvariable=var, width=10, justify="right", font=("Consolas", 11),
                       relief=tk.FLAT, bg="#f8fafc", highlightthickness=1,
                       highlightbackground="#cbd5e1", highlightcolor="#2563eb")
        ent.pack(side=tk.RIGHT, padx=(0, 4), pady=1)
        if unit:
            tk.Label(row, text=unit, bg="white", fg="#64748b", font=("Segoe UI", 9)).pack(side=tk.RIGHT)
        ent.bind("<Return>", lambda _e: self.refresh())
        ent.bind("<FocusOut>", lambda _e: self.refresh())
        self.fields[key] = var

    def _angle_field(self, parent, key, label, default):
        tk.Label(parent, text=label, bg="#f4f4f5", fg="#111",
                 font=("Segoe UI", 10, "bold")).pack(anchor="w", padx=4)
        var = tk.StringVar(value=default)
        ent = tk.Entry(parent, textvariable=var, width=12, font=("Consolas", 14))
        ent.pack(anchor="w", padx=4, pady=(0, 4))
        ent.bind("<Return>", lambda _e: self.refresh())
        ent.bind("<FocusOut>", lambda _e: self.refresh())
        self.fields[key] = var

    def _menu(self, parent, label, var, choices):
        row = tk.Frame(parent, bg="white")
        row.pack(fill=tk.X, padx=8, pady=1)
        tk.Label(row, text=label, bg="white", fg="#334155", anchor="w",
                 font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=(4, 6))
        menu = tk.OptionMenu(row, var, *choices, command=lambda _v: self.refresh())
        menu.configure(bg="#f8fafc", font=("Segoe UI", 9), relief=tk.FLAT, highlightthickness=1,
                       highlightbackground="#cbd5e1")
        menu.pack(side=tk.RIGHT, padx=(0, 4))

    def _select(self, name):
        self.view = name
        self.refresh()

    def _push(self):
        for key, var in self.fields.items():
            try:
                ACTIVE[key] = float(var.get())
            except ValueError:
                pass

    def _gains_from_bw(self):
        self._push()
        l_h = ACTIVE["l_h"] if ACTIVE["l_h"] > 1.0e-8 else 1.0e-8
        rs = ACTIVE["rs"] if ACTIVE["rs"] > 1.0e-4 else 1.0e-4
        bw = max(1.0, ACTIVE["bw_hz"])
        self.fields["kp_i"].set("%.6g" % (l_h * TWO_PI * bw))
        self.fields["ki_i"].set("%.6g" % (0.25 * (rs / l_h) * DT))
        self.fields["kp_spd"].set("0.08")
        self.fields["ki_spd"].set("%.6g" % ((TWO_PI * bw) * (10.0 / 30000.0) / 400.0))
        self.fields["hall_offset"].set("20")
        self.refresh()

    def _restore(self):
        for key, var in self.fields.items():
            var.set("%.6g" % DEFAULTS[key])
        ACTIVE.update(DEFAULTS)
        self.estimator.set("HALL")
        self.pwm_mode.set("6")
        self.dead_ns.set("100")
        self.vds_v.set("1.700")
        self.csa_gain.set("10")
        self.ocp_mode.set("auto retry")
        self.on_reset()

    def _note_tooth(self, dt, theta_prev, we, state):
        """Hall speed from the tooth time, the same job as the capture timer."""
        if state == self.tooth_state:
            return
        self.tooth_state = state
        moved = wrap_rad(self.theta - theta_prev)
        if moved < 0.0:
            moved = 0.0
        threshold = wrap_rad(HALL_TABLE[state] + HALL_ALIGN_SHIFT_RAD)
        since = wrap_rad(self.theta - threshold)
        if since < 0.0 or since > moved + 1.0e-4:
            since = 0.0
        now = self.t_ms * 0.001 + dt
        t_cross = now - (since / we if we > 1.0e-6 else 0.0)
        if self.cross_time is not None:
            tooth = t_cross - self.cross_time
            if tooth > 1.0e-6:
                self.tooth1 = self.tooth0
                self.tooth0 = tooth
                self.hall_period = tooth
                self.speed_cap = 1.0 / (6.0 * tooth)
                self.tooth_hist[self.tooth_i % 6] = tooth
                self.tooth_i += 1
                if self.tooth_i >= 6:
                    # One electrical turn. Unequal teeth cancel.
                    self.speed_rev = 1.0 / sum(self.tooth_hist)
        self.cross_time = t_cross
        cap = abs(self.speed_cap)
        judge = self.speed_rev if self.tooth_i >= 6 else cap
        if judge < HALL_SPEED_FAST_ON_HZ:
            self.hall_fast = True
        elif judge > HALL_SPEED_FAST_OFF_HZ:
            self.hall_fast = False
        if self.hall_fast and self.tooth0 > 1.0e-6 and self.tooth1 > 1.0e-6:
            # Two sectors are one third of a revolution.
            self.speed_hz = 1.0 / (3.0 * (self.tooth0 + self.tooth1))
        elif self.tooth_i >= 6:
            self.speed_hz = self.speed_rev
        else:
            self.speed_hz = cap
        if (not self.hall_foc) and self.speed_hz > HALL_FOC_ON_HZ:
            self.hall_foc = True
            self.hall_prev = -1
            self.ui_spd = 0.5 * START_CURRENT_A
        elif self.hall_foc and self.speed_hz < HALL_FOC_OFF_HZ:
            self.hall_foc = False

    def _hall_angle(self, dt, offset_rad, delta_rad, theta_prev, we):
        """Table at the edge, then 33 µs steps at the full-turn Hall speed."""
        sector = math.pi / 3.0
        state = self.hall
        if state < 1 or state > 6:
            state = 1
        # Reverse Hall reads the table minus the direction angle.
        angle_hall = wrap_rad(HALL_TABLE[state] - delta_rad)
        self._note_tooth(dt, theta_prev, we, state)
        self.edge_deg = math.degrees(angle_hall)
        if not self.hall_foc:
            # Open-loop angle until the Hall speed is above 6 Hz.
            # It starts at 8 Hz and does not run more than 10 Hz ahead of the shaft.
            if self.speed_hz < 2.0:
                target = 8.0
            else:
                target = self.speed_int
                if target > self.speed_hz + 10.0:
                    target = self.speed_hz + 10.0
            if self.open_hz < target:
                self.open_hz += 10.0 * dt
            elif self.open_hz > target:
                self.open_hz -= 10.0 * dt
            self.angle_gen = wrap_rad(self.angle_gen + self.open_hz * TWO_PI * dt)
            self.hall_run = self.angle_gen
            self.hall_prev = state
            return self.angle_gen
        # Offset, then +30° to the middle of the sector. The capture time
        # moves that angle forward by however much of this 33 µs has
        # already passed, so the sector does not start a whole sample late.
        edge = wrap_rad(angle_hall + offset_rad + HALL_HALF_RAD)
        moved = wrap_rad(self.theta - theta_prev)
        if moved < 0.0:
            moved = 0.0
        threshold = wrap_rad(HALL_TABLE[state] + HALL_ALIGN_SHIFT_RAD)
        since = wrap_rad(self.theta - threshold)
        if since < 0.0 or since > moved + 1.0e-4:
            since = 0.0
        if self.speed_rev > 1.0:
            step = self.speed_rev * TWO_PI * dt
        elif self.tooth0 > 1.0e-6:
            step = sector / self.tooth0 * dt
        else:
            step = abs(we) * dt
        if state != self.hall_prev:
            if self.speed_rev > 1.0 and we > 1.0:
                advance = self.speed_rev * TWO_PI * (since / we)
            else:
                advance = since
            if advance < 0.0:
                advance = 0.0
            elif advance > sector:
                advance = sector
            captured = wrap_rad(edge + advance)
            self.hall_run = captured
            self.hall_corr = 0.0
            self.hall_edge = edge
            self.hall_prev = state
            return self.hall_run
        travel = wrap_rad(self.hall_run - self.hall_edge)
        if (step > 0.0 and travel >= sector) or (step < 0.0 and travel <= -sector):
            step = 0.0
        self.hall_run = wrap_rad(self.hall_run + step)
        return self.hall_run

    def _isr(self):
        p = ACTIVE
        cmd = p["speed_cmd"]
        if cmd < p["rpm_min"]:
            cmd = 0.0
        ref_hz = cmd / 60.0
        pwm = p["pwm_khz"] if p["pwm_khz"] > 1.0 else 1.0
        ticks = p["isr_ticks"] if p["isr_ticks"] >= 1.0 else 1.0
        dt = ticks / (pwm * 1000.0)
        ramp = max(0.0, p["accel"]) * dt
        if self.speed_int < ref_hz:
            self.speed_int = min(ref_hz, self.speed_int + ramp)
        else:
            self.speed_int = max(ref_hz, self.speed_int - ramp)

        we = self.rpm * TWO_PI / 60.0
        theta_prev = self.theta
        self.theta = wrap_rad(self.theta + we * dt)
        self.hall = hall_state(self.theta - HALL_ALIGN_SHIFT_RAD)
        delta = math.radians(p["hall_delta"])
        frame = math.radians(p["hall_offset"])
        self.frame_deg = p["hall_offset"]
        if self.estimator.get() == "HALL":
            lead = we * p["hall_lead_us"] * 1.0e-6
            self.theta_foc = wrap_rad(
                self._hall_angle(dt, frame, delta, theta_prev, we) + lead)
        else:
            self.theta_foc = self.theta

        # The winding currents are what the previous 33 µs of PWM produced.
        # The shunt and the CSA turn that into the amps Clarke sees.
        gain = 10.0
        try:
            gain = float(self.csa_gain.get())
        except (ValueError, AttributeError):
            gain = CSA_GAIN_FW
        if gain < 1.0:
            gain = CSA_GAIN_FW
        sense = CSA_GAIN_FW / gain
        iu_m = self.iu * sense
        iv_m = self.iv * sense
        iw_m = self.iw * sense
        self.ialpha = (2.0 * iu_m - iv_m - iw_m) * ONE_OVER_THREE
        self.ibeta = (iv_m - iw_m) * ONE_OVER_SQRT3

        sin_h = math.sin(self.theta_foc)
        cos_h = math.cos(self.theta_foc)
        self.id_m = self.ialpha * cos_h + self.ibeta * sin_h
        self.iq_m = self.ibeta * cos_h - self.ialpha * sin_h
        sin_r = math.sin(self.theta)
        cos_r = math.cos(self.theta)
        self.id_flux = self.ialpha * cos_r + self.ibeta * sin_r
        self.iq_flux = self.ibeta * cos_r - self.ialpha * sin_r

        vs = max(0.05, p["vs_pu"]) * p["vdc"]
        self.tick += 1
        every = int(p["speed_div"]) if p["speed_div"] >= 1.0 else 1
        hall_run = self.estimator.get() == "HALL"
        if hall_run and not self.hall_foc:
            # Open loop until the shaft is above 6 Hz. Start current is 1 A.
            self.iq_ref = START_CURRENT_A
        elif self.tick >= every:
            self.tick = 0
            if hall_run:
                measured = self.speed_hz
            else:
                measured = abs(we) / TWO_PI
            out, self.ui_spd = series_pi(
                self.speed_int, measured, p["kp_spd"], p["ki_spd"], self.ui_spd, -p["i_max"], p["i_max"])
            self.iq_ref = out

        kp_i = p["kp_i"]
        ki_i = p["ki_i"]
        # Id takes the voltage circle first. Iq gets what is left.
        vd, self.ui_d = series_pi(p["id_ref"], self.id_m, kp_i, ki_i, self.ui_d, -vs, vs)
        room = math.sqrt(max(0.0, vs * vs - vd * vd))
        vq, self.ui_q = series_pi(self.iq_ref, self.iq_m, kp_i, ki_i, self.ui_q, -room, room)
        self.vd = vd
        self.vq = vq

        valpha = vd * cos_h - vq * sin_h
        vbeta = vq * cos_h + vd * sin_h
        inv = 1.0 / p["vdc"]
        va = valpha * inv
        vb = (-0.5 * valpha + SQRT3_OVER_2 * vbeta) * inv
        vc = (-0.5 * valpha - SQRT3_OVER_2 * vbeta) * inv
        vmax = max(va, vb, vc)
        vmin = min(va, vb, vc)
        vcom = 0.5 * (vmax + vmin)
        self.duty = [sat(0.5 + (va - vcom), 0.0, 1.0),
                     sat(0.5 + (vb - vcom), 0.0, 1.0),
                     sat(0.5 + (vc - vcom), 0.0, 1.0)]

        if math.hypot(self.id_m, self.iq_m) >= p["oc_a"]:
            self.fault = True
            self.iu = self.iv = self.iw = 0.0
            self.id = self.iq = 0.0
            self.id_flux = self.iq_flux = 0.0
            self.playing = False
            return

        # This sample's PWM is then applied for the next 33 µs.
        # Phase voltage is the duty above 50 percent, times the bus.
        lam = p["flux"] / TWO_PI
        l_d = p["l_h"] if p["l_h"] > 1.0e-8 else 1.0e-8
        vu = (self.duty[0] - 0.5) * p["vdc"]
        vv = (self.duty[1] - 0.5) * p["vdc"]
        vw = (self.duty[2] - 0.5) * p["vdc"]
        # Bus current is what PK Precision reads on the supply.
        # Phase rms above is the winding current, a different number.
        self.idc = (vu * self.iu + vv * self.iv + vw * self.iw) / p["vdc"]
        self.idc += p["core_w"] * (abs(self.rpm) / 60000.0) ** 2 / p["vdc"]
        e_alpha = -we * lam * math.sin(self.theta)
        e_beta = we * lam * math.cos(self.theta)
        eu = e_alpha
        ev = -0.5 * e_alpha + SQRT3_OVER_2 * e_beta
        ew = -0.5 * e_alpha - SQRT3_OVER_2 * e_beta
        rs = p["rs"]
        self.iu += (vu - rs * self.iu - eu) / l_d * dt
        self.iv += (vv - rs * self.iv - ev) / l_d * dt
        self.iw += (vw - rs * self.iw - ew) / l_d * dt
        mean_i = (self.iu + self.iv + self.iw) / 3.0
        self.iu -= mean_i
        self.iv -= mean_i
        self.iw -= mean_i

        sin_t = math.sin(self.theta)
        cos_t = math.cos(self.theta)
        i_alpha = (2.0 * self.iu - self.iv - self.iw) * ONE_OVER_THREE
        i_beta = (self.iv - self.iw) * ONE_OVER_SQRT3
        self.id = i_alpha * cos_t + i_beta * sin_t
        self.iq = i_beta * cos_t - i_alpha * sin_t
        te = 1.5 * p["poles"] * lam * self.iq
        t_load = aero_torque(self.rpm, p["k_aero"])
        inertia = p["inertia"] if p["inertia"] > 1.0e-9 else 1.0e-9
        self.rpm = sat(self.rpm + ((te - t_load) / inertia) * (60.0 / TWO_PI) * dt, 0.0, 100000.0)
        self.fault = False
        self.t_ms += dt * 1000.0
        self.hist.append((self.t_ms, iu_m, iv_m, iw_m))
        if len(self.hist) > 2400:
            self.hist = self.hist[-1800:]

    def on_step(self):
        self.playing = False
        self.play_btn.configure(text="Play")
        if self.job is not None:
            self.root.after_cancel(self.job)
            self.job = None
        self._push()
        if self.need_sample:
            self._isr()
            self.need_sample = False
            self.view = "clarke"
        elif self.view == "clarke":
            self.view = "park"
        elif self.view == "park":
            self.view = "drv"
        elif self.view == "drv":
            self.view = "signals"
        else:
            self._isr()
            self.view = "clarke"
        self.refresh()

    def on_play(self):
        self._push()
        self.playing = not self.playing
        self.play_btn.configure(text="Pause" if self.playing else "Play")
        if self.playing:
            self._schedule()
        elif self.job is not None:
            self.root.after_cancel(self.job)
            self.job = None

    def _schedule(self):
        self.job = self.root.after(40, self._tick)

    def _tick(self):
        self.job = None
        if not self.playing:
            return
        self._push()
        for _ in range(200):
            if self.fault:
                break
            self._isr()
        self.need_sample = False
        self._present(False)
        if self.playing:
            self._schedule()
        else:
            self.play_btn.configure(text="Play")

    def on_reset(self):
        self.playing = False
        self.play_btn.configure(text="Play")
        if self.job is not None:
            self.root.after_cancel(self.job)
            self.job = None
        self._zero_plant()
        self.need_sample = True
        self.view = "clarke"
        self.refresh()

    def _write(self, text):
        self.detail.configure(state=tk.NORMAL)
        self.detail.delete("1.0", tk.END)
        self.detail.insert(tk.END, text)
        self.detail.configure(state=tk.DISABLED)

    def _clarke_text(self):
        return (
            "CLARKE    shunt voltage, then Iα and Iβ\n"
            "\n"
            "Each 33 µs the PWM of the previous step has already set Iu, Iv, Iw.\n"
            "I = Vshunt / (0.007 ohm · CSA gain). Gain 10 V/V is the firmware scale.\n"
            "\n"
            "Iα = (2·Iu − Iv − Iw) / 3\n"
            "   = (2·%8.3f − %8.3f − %8.3f) / 3\n"
            "   = %8.3f A\n"
            "\n"
            "Iβ = (Iv − Iw) / √3\n"
            "   = (%8.3f − %8.3f) / √3\n"
            "   = %8.3f A\n"
            "\n"
            "Same scale factors as CLARKE_run with three sensors:\n"
            "alpha_sf = 1/3,  beta_sf = 1/√3.\n"
        ) % (self.iu, self.iv, self.iw, self.ialpha, self.iv, self.iw, self.ibeta)

    def _present(self, force):
        now = time.monotonic()
        if (not force) and (now < self.mon_next):
            return
        self.mon_next = now + 0.25
        self.refresh()

    def _scope_window(self):
        if len(self.hist) < 2:
            return [], 5.0
        rpm = abs(self.rpm)
        span = (2.0 * 60000.0 / rpm) if rpm > 1500.0 else 20.0
        span = max(2.0, min(40.0, span))
        t_end = self.hist[-1][0]
        crosses = []
        prev = self.hist[0][1]
        for sample in self.hist[1:]:
            if prev <= 0.0 < sample[1]:
                crosses.append(sample[0])
            prev = sample[1]
        start = t_end - span
        for mark in crosses:
            if mark + span <= t_end + 0.02:
                start = mark
        return [sample for sample in self.hist if start <= sample[0] <= start + span], span

    def _park_text(self):
        theta = math.degrees(self.theta_foc)
        rotor = math.degrees(self.theta)
        error = math.degrees(wrap_rad(self.theta_foc - self.theta))
        cth = math.cos(self.theta_foc)
        sth = math.sin(self.theta_foc)
        if self.estimator.get() == "HALL":
            how = (
                "Shunt current, then Clarke, then Park. Id and Iq are that Park result.\n"
                "Hall state %d. Below 6 Hz the Iq command is the 1 A start current.\n"
                "Above that, the table loses the direction %+.1f°, the offset %+.1f° is added, then +30°.\n"
                "Each Hall edge places the angle on that tooth, including the part of the 33 µs sample already passed.\n"
                "Until the next edge the angle steps at the full-turn Hall speed.\n"
                "Speed error = ramp Hz − Hall Hz. Below 90 Hz that Hall speed is the last two teeth. Above 110 Hz it is one full turn of six teeth.\n"
            ) % (self.hall, ACTIVE["hall_delta"], self.frame_deg)
        else:
            how = (
                "Sensorless FAST.\n"
                "Park θ is the estimator angle. The Hall offset is left off this path.\n"
            )
        return (
            "PARK\n"
            "\n"
            "Angle error = Park θ − rotor θ = %+.1f °\n"
            "Park θ = %+.1f °      rotor θ = %+.1f °\n"
            "\n"
            "%s"
            "cos θ = %8.4f     sin θ = %8.4f\n"
            "\n"
            "Id = Iα·cosθ + Iβ·sinθ = %8.3f A\n"
            "Iq = Iβ·cosθ − Iα·sinθ = %8.3f A\n"
            "\n"
            "Same shunt currents on the rotor angle:\n"
            "Id rotor = %8.3f A     Iq rotor = %8.3f A\n"
            "\n"
            "Speed error = %.2f Hz. Iq command = %+.2f A.\n"
            "Speed Kp %.3f A/Hz, Ki %.6f, limit ±%.1f A.\n"
            "These numbers refresh 4 times a second.\n"
        ) % (
            error, theta, rotor, how, cth, sth,
            self.id_m, self.iq_m, self.id_flux, self.iq_flux,
            (self.speed_int - (self.speed_hz if self.estimator.get() == "HALL" else abs(self.rpm) / 60.0)),
            self.iq_ref, ACTIVE["kp_spd"], ACTIVE["ki_spd"], ACTIVE["i_max"],
        )

    def _drv_words(self):
        mode = {"6": 0, "3": 1, "1": 2}[self.pwm_mode.get()]
        reg02 = (1 << 7) | (mode << 5)
        vds_code = {
            "0.060": 0, "0.750": 9, "1.500": 13, "1.700": 14, "1.880": 15,
        }[self.vds_v.get()]
        dead_code = {"50": 0, "100": 1, "200": 2, "400": 3}[self.dead_ns.get()]
        ocp_code = {"latched": 0, "auto retry": 1, "report only": 2, "disabled": 3}[self.ocp_mode.get()]
        reg05 = vds_code | (1 << 4) | (ocp_code << 6) | (dead_code << 8)
        gain_code = {"5": 0, "10": 1, "20": 2, "40": 3}[self.csa_gain.get()]
        reg06 = 3 | (gain_code << 6) | (1 << 9)
        return reg02, 1023, 2047, reg05, reg06

    def _drv_text(self):
        bits = (self.hall & 1, (self.hall >> 1) & 1, (self.hall >> 2) & 1)
        reg02, reg03, reg04, reg05, reg06 = self._drv_words()
        gain = float(self.csa_gain.get())
        full_scale = 47.14285714 * (10.0 / gain)
        low = "chip complement of the high side" if self.pwm_mode.get() != "6" else "its own MCU PWM, the complement of the high side"
        calc_us = ACTIVE["isr_ticks"] * 1000.0 / max(ACTIVE["pwm_khz"], 1.0)
        return (
            "DRV8323RS on BOOSTXL. Phases U, V, W.\n"
            "The blower image in hal.c is 6 PWM. Change the menus to match another DRV setting.\n"
            "\n"
            "Control 2   %4d    PWM mode %s inputs, OTW report on\n"
            "Control 3   %4d    HS source 1.00 A, HS sink 2.00 A, unlocked\n"
            "Control 4   %4d    LS source 1.00 A, LS sink 2.00 A, TDRIVE 4000 ns\n"
            "Control 5   %4d    VDS %s V, dead time %s ns, OCP %s, deglitch 4 us\n"
            "Control 6   %4d    CSA %s V/V, SEN 1.00 V, VREF divider on\n"
            "\n"
            "CSA full scale %.2f A. Firmware trip is the phase current, %.1f A.\n"
            "In %s-PWM the low side is %s.\n"
            "\n"
            "Hall state %d    U=%d  V=%d  W=%d\n"
            "U GPIO14    V GPIO25    W GPIO26    state = U + 2·V + 4·W\n"
            "\n"
            "Phase current right now\n"
            "  Iu  %+.3f A\n"
            "  Iv  %+.3f A\n"
            "  Iw  %+.3f A\n"
            "\n"
            "High-side duty after inverse Park and SVGEN\n"
            "  U  %5.1f %%    V  %5.1f %%    W  %5.1f %%\n"
            "\n"
            "PWM %.0f kHz, calculation every %.1f µs (%g PWM periods).\n"
            "%s"
        ) % (
            reg02, self.pwm_mode.get(),
            reg03, reg04,
            reg05, self.vds_v.get(), self.dead_ns.get(), self.ocp_mode.get(),
            reg06, self.csa_gain.get(),
            full_scale, ACTIVE["oc_a"],
            self.pwm_mode.get(), low,
            self.hall, bits[0], bits[1], bits[2],
            self.iu, self.iv, self.iw,
            self.duty[0] * 100.0, self.duty[1] * 100.0, self.duty[2] * 100.0,
            ACTIVE["pwm_khz"], calc_us, ACTIVE["isr_ticks"],
            "TRIP — a phase current reached the over-current limit." if self.fault else "No trip.",
        )

    def _on_sig_resize(self, event):
        if self.view == "signals" and event.width > 40 and event.height > 40:
            self._draw_signals(event.width, event.height)

    def _draw_signals(self, w=None, h=None):
        c = self.sig
        if w is None:
            w = c.winfo_width()
        if h is None:
            h = c.winfo_height()
        if w < 40 or h < 40:
            return
        c.delete("all")
        samples, span = self._scope_window()
        rms = [0.0, 0.0, 0.0]
        if samples:
            n = float(len(samples))
            rms[0] = math.sqrt(sum(s[1] * s[1] for s in samples) / n)
            rms[1] = math.sqrt(sum(s[2] * s[2] for s in samples) / n)
            rms[2] = math.sqrt(sum(s[3] * s[3] for s in samples) / n)
        colors = ("#2563eb", "#ea580c", "#7c3aed")
        names = ("Iu", "Iv", "Iw")
        c.create_text(16, 16, anchor="w", fill="#111", font=("Segoe UI", 12, "bold"),
                      text="Phase current    Iu %.2f   Iv %.2f   Iw %.2f Arms    two cycles, milliseconds" % (rms[0], rms[1], rms[2]))
        if len(samples) < 2:
            c.create_text(w / 2, h / 2, fill="#71717a", font=("Segoe UI", 13),
                          text="Press Play. Each phase draws on its own axis.")
            return
        peak = 0.2
        for sample in samples:
            peak = max(peak, abs(sample[1]), abs(sample[2]), abs(sample[3]))
        scale = 40.0
        for step in (0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 40.0):
            if peak <= step:
                scale = step
                break
        t0 = samples[0][0]
        left, right = 64, w - 20
        top = 42
        band = (h - top - 28) / 3.0
        for i in range(3):
            y0 = top + i * band
            y1 = y0 + band - 10
            mid = (y0 + y1) / 2.0
            c.create_rectangle(left, y0, right, y1, outline="#e4e4e7", fill="#fafafa")
            c.create_line(left, mid, right, mid, fill="#d4d4d8")
            c.create_text(8, mid, anchor="w", fill=colors[i], font=("Segoe UI", 12, "bold"), text=names[i])
            c.create_text(left + 4, y0 + 4, anchor="nw", fill="#71717a", font=("Segoe UI", 8),
                          text="+%.1f A" % scale)
            c.create_text(left + 4, y1 - 4, anchor="sw", fill="#71717a", font=("Segoe UI", 8),
                          text="−%.1f A" % scale)
            pts = []
            for sample in samples:
                x = left + (right - left) * ((sample[0] - t0) / span)
                y = mid - (sample[i + 1] / scale) * ((y1 - y0) * 0.45)
                pts.extend((x, y))
            c.create_line(*pts, fill=colors[i], width=2)
        c.create_text(left, h - 8, anchor="sw", fill="#52525b", font=("Segoe UI", 9), text="0 ms")
        c.create_text((left + right) / 2, h - 8, anchor="s", fill="#52525b", font=("Segoe UI", 9),
                      text="%.1f ms" % (span / 2.0))
        c.create_text(right, h - 8, anchor="se", fill="#52525b", font=("Segoe UI", 9),
                      text="%.1f ms" % span)

    def refresh(self):
        self._push()
        flow = ACTIVE["flow_slpm"] * max(self.rpm, 0.0) / max(ACTIVE["flow_rpm"], 1.0)
        mode = "Hall FOC" if self.estimator.get() == "HALL" else "Sensorless FAST"
        samples, _span = self._scope_window()
        if samples:
            n = float(len(samples))
            iu_rms = math.sqrt(sum(s[1] * s[1] for s in samples) / n)
            iv_rms = math.sqrt(sum(s[2] * s[2] for s in samples) / n)
            iw_rms = math.sqrt(sum(s[3] * s[3] for s in samples) / n)
        else:
            iu_rms = iv_rms = iw_rms = 0.0
        self.supply_v.configure(text="Supply  %.1f V" % ACTIVE["vdc"])
        self.supply_i.configure(text="Bus  %.2f A" % self.idc)
        self.supply_rpm.configure(text="%.0f rpm" % self.rpm)
        self.supply_flow.configure(text="%.0f SLPM" % flow)
        self.supply_mode.configure(text=mode)
        names = {"clarke": "1  Clarke", "park": "2  Park", "drv": "3  DRV8323RS", "signals": "4  Phase current"}
        self.stage_lbl.configure(text=names[self.view] + ("    running" if self.playing else "    stepped"))
        self.iu_lbl.configure(text="Iu  %.2f Arms" % iu_rms)
        self.iv_lbl.configure(text="Iv  %.2f Arms" % iv_rms)
        self.iw_lbl.configure(text="Iw  %.2f Arms" % iw_rms)
        self.id_lbl.configure(text="Id  %+.2f A" % self.id_m)
        self.iq_lbl.configure(text="Iq  %+.2f A" % self.iq_m)
        for key, btn in self.block_btns.items():
            if key == self.view:
                btn.configure(bg="#1d4ed8", fg="white", activebackground="#1d4ed8", activeforeground="white")
            else:
                btn.configure(bg="white", fg="#111", activebackground="white", activeforeground="#111")
        if self.view == "signals":
            self.detail.pack_forget()
            self.sig.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
            self._draw_signals()
        else:
            self.sig.pack_forget()
            self.detail.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
            text = {"clarke": self._clarke_text, "park": self._park_text, "drv": self._drv_text}[self.view]()
            self._write(text)


class DriveLink:
    """UART page. TI blower frame, or the Macawi Panoramix frame."""

    def __init__(self, parent, tk_root, on_simulation=None):
        self.root = tk_root
        self.page = parent
        self.on_simulation = on_simulation
        self.port = None
        self.buf = bytearray()
        self.points = []
        self.flag_points = []
        self.frozen_flag_points = []
        self.rpm = 0
        self.temp_c = 0.0
        self.fault_310 = False
        self.duty_310 = None
        self.current_ma = 0
        self.current_a = 0.0
        self.log_lines = []
        self.log_box = None
        self.log_win = None
        self.have_speed = False
        self.time_ms = 0
        self.origin = None
        self.mon_next = 0.0
        self.job = None
        self.tx_job = None
        self.keep_job = None
        self.req_wait_job = None
        self.req_queue = []
        self.req_wait_id = None
        self.req_payload = None
        self.req_tries = 0
        self.speed_tag_next = 0.0
        self.link_ok = False
        self.link_note = ""
        self.uart_mode = False
        self.link_kind = ""
        self.tx_queue = []
        self.macawi_run = False
        self.connected = False
        self._mode_sent = None
        self.resp_cmd = None
        self.resp_t0 = None
        self.resp_t1 = None
        self.resp_rpm0 = None
        self.resp_rpm1 = None
        self.resp_delta = None
        self.resp_ms = None
        self.resp_wait = False
        self.resp_seen_reset = False
        self.resp_base = None
        self.resp_flag = None
        self.resp_target_clock = {"target": None, "t0": None, "done": False}
        self.new_cmd = None
        self.new_cmd_seen_ms = None
        self.new_cmd_seen_wall = None
        self.frozen = False
        self.was_follow = True
        self.t_min = None
        self.t_max = None
        self.y_min = 0.0
        self.y_max = None
        self.follow_span = 10000.0
        self.cursor_a = None
        self.cursor_b = None
        self.snap_to_sample = tk.BooleanVar(value=False)
        self.time_unit = tk.StringVar(value="ms")
        self.x_major = None
        self.x_minor = None
        self.y_major = None
        self.y_minor = None
        self._geom = None
        self._drag = None
        self.history = []
        self.snap_dir = self._load_snap_dir()
        self.draw_next = 0.0
        self.draw_job = None
        self.plot_dirty = False
        self.st_shown_t = 0.0
        self.st_mods = None
        self.st_board = None
        self.st_job = None
        self.st_history = []
        self.snap_logging = False
        self.snap_rows = []
        # Folder and row count of a saved log that still waits for the edge log.
        self.snap_edge_wait = None
        self.st_board_info = None
        # Firmware 1.140 and later: fault word, counters, first and last fault.
        self.st_fault_record = None
        self.st_avg = {}
        self.st_run = None
        self.st_sent_speed = None
        self.st_sent_ramp = None
        self.st_sent_ramp_ms = None
        self.st_motor_running = False  # after first RUN; later steps use SPEED only
        self.st_gap_s = None
        self.st_prev_t = None
        self.st_fault_text = "none"
        self._st_drain_kick = None
        self.graph_var = tk.StringVar(value="rpm")
        self.frozen_history = []
        self.st_ramp_rpm = tk.StringVar(value="20000")
        self.st_ramp_ms = tk.StringVar(value="2000")
        self.st_source = tk.StringVar(value="Python")
        # Speed source the board last reported. None until the first drive reply.
        self.st_board_source = None
        self.st_test_duty = tk.StringVar(value="10.0")
        self.macawi_source = tk.StringVar(value=MACAWI_SOURCE_LABELS[0])
        # Input the Macawi driver last reported, "U" or "A". None before its reply.
        self.macawi_active = None
        self._macawi_fast_reset()
        # The driver has accepted our status tags. It loses them in a restart.
        self.macawi_tags_ok = False
        self._ti_mode = None
        self.st_offset = tk.StringVar(value="0")

        parent.configure(bg="#f4f4f5")

        def tool_button(bar, text, command, width):
            button = tk.Button(
                bar, text=text, width=width, command=command,
                font=("Segoe UI", 9), relief=tk.FLAT, bd=0,
                bg="#e4e4e7", activebackground="#d4d4d8", padx=4, pady=1)
            button.pack(side=tk.LEFT, padx=1, pady=3)
            return button

        def bar_gap(bar):
            tk.Frame(bar, width=1, bg="#d4d4d8").pack(side=tk.LEFT, fill=tk.Y, padx=8, pady=6)

        command = tk.Frame(parent, bg="#f8fafc", height=36)
        command.pack(fill=tk.X)
        command.pack_propagate(False)
        tk.Label(command, text="Driver", bg="#f8fafc", fg="#475569", font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(8, 2))
        self.protocol = tk.StringVar(value="TI MCU")
        protocol_menu = tk.OptionMenu(command, self.protocol, "TI MCU", "TIS 310", "Macawi", "ST Hall FOC")
        protocol_menu.configure(width=12, font=("Segoe UI", 9), relief=tk.FLAT, bg="#f8fafc")
        protocol_menu.pack(side=tk.LEFT)
        tk.Label(command, text="Mode", bg="#f8fafc", fg="#475569", font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(8, 2))
        self.drive_mode = tk.StringVar(value="Hall FOC")
        self._st_mode_chosen = False
        # Mode the board reports. The menu follows it; None is not read yet.
        self.st_active_mode = None
        self._st_mode_seen = None
        self._st_mode_want = 0
        self._st_mode_req = 0
        self._st_mode_note = ""
        self._st_mode_at = 0.0
        self.mode_menu = tk.OptionMenu(command, self.drive_mode, *DRIVE_MODE_LABELS,
                                       command=self._on_mode_pick)
        self.mode_menu.configure(width=10, font=("Segoe UI", 9), relief=tk.FLAT, bg="#f8fafc")
        self.mode_menu.pack(side=tk.LEFT)
        tk.Label(command, text="Graph", bg="#f8fafc", fg="#475569", font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(8, 2))
        graph_menu = tk.OptionMenu(
            command, self.graph_var,
            "rpm", "Ia Ib Ic", "Ia", "Ib", "Ic", "Id Iq",
            command=self._on_graph)
        graph_menu.configure(width=9, font=("Segoe UI", 9), relief=tk.FLAT, bg="#f8fafc")
        graph_menu.pack(side=tk.LEFT)
        tk.Label(command, text="COM", bg="#f8fafc", fg="#475569", font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(8, 2))
        self.port_var = tk.StringVar(value="")
        self.port_menu = tk.OptionMenu(command, self.port_var, "")
        self.port_menu.configure(width=12, font=("Segoe UI", 9), relief=tk.FLAT, bg="#f8fafc")
        self.port_menu.pack(side=tk.LEFT)
        tool_button(command, "Refresh", self._list_ports, 7)
        self.connect_btn = tool_button(command, "Connect", self._toggle, 10)
        bar_gap(command)
        tk.Label(command, text="rpm", bg="#f8fafc", fg="#475569", font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(0, 2))
        self.speed_var = tk.StringVar(value="0")
        tk.Entry(command, textvariable=self.speed_var, width=7, font=("Consolas", 11),
                 relief=tk.FLAT).pack(side=tk.LEFT, padx=2, pady=6)
        tool_button(command, "Set", self._start, 5)
        tool_button(command, "Stop", self._stop, 5)
        tool_button(command, "Ack", self._st_fault, 5)
        tool_button(command, "Log", self._open_log, 5)
        bar_gap(command)
        if self.on_simulation is not None:
            tool_button(command, "Simulation", self.on_simulation, 10)

        self.rpm_lbl = tk.Label(command, bg="#f8fafc", fg="#1d4ed8", font=("Segoe UI", 10, "bold"),
                                text="0 rpm", width=10, anchor="e")
        self.temp_lbl = tk.Label(command, bg="#f8fafc", fg="#15803d", font=("Segoe UI", 10, "bold"),
                                 text="— °C", width=8, anchor="e")
        self.amp_lbl = tk.Label(command, bg="#f8fafc", fg="#b45309", font=("Segoe UI", 10, "bold"),
                                text="— A", width=10, anchor="e")
        self.resp_lbl = tk.Label(command, bg="#f8fafc", fg="#111827", font=("Segoe UI", 10, "bold"),
                                 text="Response  —", width=24, anchor="w")
        self.time_lbl = tk.Label(command, bg="#f8fafc", fg="#334155", font=("Segoe UI", 9),
                                 text="0 ms", width=12, anchor="e")
        self.status_lbl = tk.Label(command, bg="#f8fafc", fg="#92400e", font=("Segoe UI", 9),
                                   text="Not connected", width=28, anchor="w")
        for widget in (self.status_lbl, self.time_lbl, self.resp_lbl, self.amp_lbl, self.temp_lbl, self.rpm_lbl):
            widget.pack(side=tk.RIGHT, padx=8)

        tools = tk.Frame(parent, bg="#f4f4f5", height=34)
        tools.pack(fill=tk.X)
        tools.pack_propagate(False)
        self.freeze_btn = tool_button(tools, "Freeze", self._freeze, 7)
        tool_button(tools, "Resume", self._resume, 7)
        bar_gap(tools)
        tool_button(tools, "X in", lambda: self._zoom(0.5, "x"), 4)
        tool_button(tools, "X out", lambda: self._zoom(2.0, "x"), 5)
        tool_button(tools, "Y in", lambda: self._zoom(0.5, "y"), 4)
        tool_button(tools, "Y out", lambda: self._zoom(2.0, "y"), 5)
        tool_button(tools, "Reset", self._reset_view, 5)
        tool_button(tools, "Fit", self._fit_view, 4)
        bar_gap(tools)
        tool_button(tools, "Clear", self._clear_cursors, 5)
        tk.Checkbutton(tools, text="Snap", variable=self.snap_to_sample, bg="#f4f4f5",
                       font=("Segoe UI", 9), command=self._redraw_measure).pack(side=tk.LEFT, padx=2)
        tk.Label(tools, text="unit", bg="#f4f4f5", fg="#475569", font=("Segoe UI", 9)).pack(side=tk.LEFT)
        unit = tk.OptionMenu(tools, self.time_unit, "us", "ms", "s")
        unit.configure(width=3, font=("Segoe UI", 9), relief=tk.FLAT, bg="#f4f4f5")
        unit.pack(side=tk.LEFT)
        bar_gap(tools)
        self.gx_major = tk.StringVar()
        self.gx_minor = tk.StringVar()
        self.gy_major = tk.StringVar()
        self.gy_minor = tk.StringVar()
        for label, var in (("X maj", self.gx_major), ("X min", self.gx_minor),
                           ("Y maj", self.gy_major), ("Y min", self.gy_minor)):
            tk.Label(tools, text=label, bg="#f4f4f5", fg="#64748b", font=("Segoe UI", 8)).pack(side=tk.LEFT, padx=(4, 1))
            tk.Entry(tools, textvariable=var, width=5, font=("Consolas", 9), relief=tk.FLAT).pack(side=tk.LEFT, pady=6)
        tool_button(tools, "Grid", self._apply_grid, 5)
        tool_button(tools, "Auto", self._auto_grid, 5)
        bar_gap(tools)
        tool_button(tools, "Folder", self._choose_folder, 6)
        self.snap_btn = tool_button(tools, "Snapshot", self._capture, 8)

        measure = tk.Frame(parent, bg="#f8fafc", height=22)
        measure.pack(fill=tk.X)
        measure.pack_propagate(False)
        self.cursor_lbl = tk.Label(measure, bg="#f8fafc", fg="#111827", font=("Consolas", 9),
                                    text="A  —    B  —    Δt  —    Δrpm  —", anchor="w")
        self.cursor_lbl.pack(side=tk.LEFT, padx=8)
        self.metric_lbl = tk.Label(measure, bg="#f8fafc", fg="#7c2d12", font=("Consolas", 9),
                                    text="", anchor="w")
        self.metric_lbl.pack(side=tk.LEFT, padx=8)
        self.cmd_lbl = tk.Label(measure, bg="#f8fafc", fg="#64748b", font=("Segoe UI", 10, "bold"),
                                text="New cmd —", anchor="e")
        self.cmd_lbl.pack(side=tk.RIGHT, padx=12)

        self.st_panel = tk.Frame(parent, bg="#f8fafc")
        self._build_st_panel(self.st_panel)
        self.macawi_panel = tk.Frame(parent, bg="#f8fafc")
        self._build_macawi_panel(self.macawi_panel)
        self.plot = tk.Canvas(parent, bg="white", highlightthickness=0)
        self.plot.pack(fill=tk.BOTH, expand=True)
        self.protocol.trace_add("write", self._on_protocol)
        self.plot.bind("<Configure>", self._on_plot_resize)
        self.root.bind("<Map>", self._on_page_shown, add="+")
        self.plot.bind("<Button-1>", self._on_press)
        self.plot.bind("<B1-Motion>", self._on_drag)
        self.plot.bind("<ButtonRelease-1>", self._on_release)
        self.plot.bind("<Button-3>", self._on_right_press)
        self.plot.bind("<B3-Motion>", self._on_right_drag)
        self.plot.bind("<ButtonRelease-3>", self._on_right_release)
        self.plot.bind("<MouseWheel>", self._on_wheel)
        self._list_ports()

    def _build_st_panel(self, panel):
        note = tk.Frame(panel, bg="#f8fafc")
        note.pack(fill=tk.X, padx=8, pady=(4, 0))
        tk.Label(
            note,
            text="ST powers up in Hall FOC. Hall FOC and sensorless can be changed at rest or while it runs. Six-step is entered and left only at rest; the board stops the motor first.",
            bg="#f8fafc", fg="#64748b", font=("Segoe UI", 8), anchor="w",
        ).pack(side=tk.LEFT)

        monitors = tk.Frame(panel, bg="#f8fafc")
        monitors.pack(fill=tk.X, padx=8, pady=2)
        self.st_lbl = {}
        tk.Label(monitors, text="Mode on the board", bg="#f8fafc", fg="#64748b",
                 font=("Segoe UI", 8)).pack(side=tk.LEFT, padx=(8, 2))
        self.st_mode_lbl = tk.Label(monitors, text="—", bg="#f8fafc", fg="#64748b",
                                    font=("Segoe UI", 11, "bold"), width=32, anchor="w")
        self.st_mode_lbl.pack(side=tk.LEFT)
        for key, title in (
            ("vbus", "Bus V"),
            ("power", "Power W"),
            ("speed_ref", "Speed ref"),
            ("id", "Id A"),
            ("iq", "Iq A"),
            ("gap", "Sample gap ms"),
            ("fault", "Fault"),
        ):
            tk.Label(monitors, text=title, bg="#f8fafc", fg="#64748b", font=("Segoe UI", 8)).pack(side=tk.LEFT, padx=(8, 2))
            width = 22 if key == "fault" else 8
            label = tk.Label(monitors, text="—", bg="#f8fafc", fg="#111827", font=("Consolas", 10), width=width, anchor="w")
            label.pack(side=tk.LEFT)
            self.st_lbl[key] = label

        perf = tk.Frame(panel, bg="#f8fafc")
        perf.pack(fill=tk.X, padx=8)
        tk.Button(perf, text="Mark run", command=self._st_mark, font=("Segoe UI", 8), relief=tk.FLAT,
                  bg="#e4e4e7").pack(side=tk.LEFT, padx=2)
        tk.Button(perf, text="End run", command=self._st_end, font=("Segoe UI", 8), relief=tk.FLAT,
                  bg="#e4e4e7").pack(side=tk.LEFT, padx=2)
        self.st_perf = {}
        for key, title in (
            ("electrical_w", "Electrical"),
            ("copper_w", "Copper"),
            ("electromagnetic_w", "Electromagnetic"),
            ("w_per_1000_rpm", "W/1000 rpm"),
            ("temperature_c", "Temp"),
            ("temperature_rise_c", "Rise"),
        ):
            tk.Label(perf, text=title, bg="#f8fafc", fg="#64748b", font=("Segoe UI", 8)).pack(side=tk.LEFT, padx=(8, 2))
            label = tk.Label(perf, text="—", bg="#f8fafc", fg="#111827", font=("Consolas", 10), width=8, anchor="w")
            label.pack(side=tk.LEFT)
            self.st_perf[key] = label

        sets = tk.Frame(panel, bg="#f8fafc")
        sets.pack(fill=tk.X, padx=8, pady=2)
        tk.Label(sets, text="Ramp rpm", bg="#f8fafc", fg="#475569", font=("Segoe UI", 8)).pack(side=tk.LEFT)
        tk.Entry(sets, textvariable=self.st_ramp_rpm, width=8, font=("Consolas", 10), relief=tk.FLAT).pack(side=tk.LEFT, padx=2)
        tk.Label(sets, text="ms", bg="#f8fafc", fg="#475569", font=("Segoe UI", 8)).pack(side=tk.LEFT)
        tk.Entry(sets, textvariable=self.st_ramp_ms, width=6, font=("Consolas", 10), relief=tk.FLAT).pack(side=tk.LEFT, padx=2)
        tk.Button(sets, text="Send ramp", command=self._st_ramp, font=("Segoe UI", 8), relief=tk.FLAT,
                  bg="#e4e4e7").pack(side=tk.LEFT, padx=2)
        tk.Button(sets, text="Clear fault", command=self._st_fault, font=("Segoe UI", 8), relief=tk.FLAT,
                  bg="#e4e4e7").pack(side=tk.LEFT, padx=8)

        drive = tk.Frame(panel, bg="#f8fafc")
        drive.pack(fill=tk.X, padx=8, pady=(0, 2))
        tk.Label(drive, text="Speed from", bg="#f8fafc", fg="#475569", font=("Segoe UI", 8)).pack(side=tk.LEFT)
        tk.OptionMenu(drive, self.st_source, *ST_SOURCE_LABELS, command=self._st_set_source).pack(side=tk.LEFT, padx=2)
        tk.Label(drive, text="Test duty %", bg="#f8fafc", fg="#475569", font=("Segoe UI", 8)).pack(side=tk.LEFT, padx=(8, 0))
        tk.Entry(drive, textvariable=self.st_test_duty, width=6, font=("Consolas", 10), relief=tk.FLAT).pack(side=tk.LEFT, padx=2)
        tk.Button(drive, text="Send duty", command=self._st_send_duty, font=("Segoe UI", 8), relief=tk.FLAT,
                  bg="#e4e4e7").pack(side=tk.LEFT, padx=2)
        tk.Label(drive, text="Six-step offset", bg="#f8fafc", fg="#475569", font=("Segoe UI", 8)).pack(side=tk.LEFT, padx=(8, 0))
        tk.Spinbox(drive, from_=0, to=5, textvariable=self.st_offset, width=3, font=("Consolas", 10)).pack(side=tk.LEFT, padx=2)
        tk.Button(drive, text="Set", command=self._st_send_offset, font=("Segoe UI", 8), relief=tk.FLAT,
                  bg="#e4e4e7").pack(side=tk.LEFT, padx=2)
        self.st_drive_lbl = tk.Label(drive, text="—", bg="#f8fafc", fg="#111827", font=("Consolas", 9), anchor="w")
        self.st_drive_lbl.pack(side=tk.LEFT, padx=(8, 0))

    def _build_macawi_panel(self, panel):
        tk.Label(panel, text="Speed from", bg="#f8fafc", fg="#475569",
                 font=("Segoe UI", 8)).pack(side=tk.LEFT, padx=(8, 0))
        tk.OptionMenu(panel, self.macawi_source, *MACAWI_SOURCE_LABELS,
                      command=self._macawi_set_source).pack(side=tk.LEFT, padx=2)
        self.macawi_lbl = tk.Label(panel, text="", bg="#f8fafc", fg="#111827",
                                   font=("Segoe UI", 9), anchor="w")
        self.macawi_lbl.pack(side=tk.LEFT, padx=(8, 0))
        self._show_macawi_source()

    def _show_macawi_source(self, note=""):
        """What the driver itself reported, not only what was picked here."""
        if self.macawi_active is None:
            text = "Driver input: not reported yet"
        else:
            text = "Driver input: %s" % MACAWI_SOURCE_NAME[self.macawi_active]
        if self.macawi_active == "A":
            text += "    5 V = 100,000 rpm. The rpm box is not used."
        if note:
            text += "    " + note
        self.macawi_lbl.configure(text=text)

    def _macawi_analog(self):
        return MACAWI_SOURCE_CODE.get(self.macawi_source.get()) == "A"

    def _macawi_set_source(self, _value=None):
        code = MACAWI_SOURCE_CODE.get(self.macawi_source.get(), "U")
        if not self.connected or self.link_kind != "Macawi":
            self._show_macawi_source("Connect to apply")
            return
        self._macawi_request_source(code)

    def _macawi_request_source(self, code):
        # A speed or an older input choice still in the queue must not follow this one.
        self.req_queue = [item for item in self.req_queue
                          if (item[0][0] & 0x7F) not in (ord("C"), ord("R"), ord("Z"))]
        self._macawi_enqueue(macawi_source_payload(code))
        if code == "U" and self.macawi_active == "A":
            # The driver may still hold the last UART speed. Start from 0 rpm.
            self._macawi_enqueue(b"R000000")

    def _macawi_fast_reset(self):
        # Thread that reads the port during a Studio log, or None.
        self.macawi_fast = None
        # Status request the driver last took. It keeps it until the next one or a restart.
        self.macawi_status = None
        self.macawi_fast_no = False
        self.macawi_status_next = 0.0
        self.macawi_temp_next = 0.0

    def _macawi_fast_wanted(self):
        try:
            return bool(self._drive_link_share_mod().rpm_series_wanted())
        except Exception:
            return False

    def _macawi_fast_update(self):
        """3 ms status while Studio logs dl.rpm, 10 ms at all other times."""
        wanted = self._macawi_fast_wanted()
        if not wanted:
            self.macawi_fast_no = False
        want = wanted and not self.macawi_fast_no
        if want and self.macawi_fast is None and self.macawi_tags_ok:
            share = self._drive_link_share_mod()
            share.note_rpm_series("Macawi", MACAWI_FAST_MS)
            self.macawi_fast = MacawiFastLog(self.port, share.add_rpm_series)
        elif not want and self.macawi_fast is not None:
            self._macawi_fast_stop()
        ask = MACAWI_FAST_STATUS if self.macawi_fast is not None else MACAWI_STATUS
        now = time.monotonic()
        if self.macawi_status is None or not self.connected:
            return
        if self.macawi_status != ask:
            waiting = [item[0] for item in self.req_queue]
            if self.req_payload is not None:
                waiting.append(self.req_payload)
            if now >= self.macawi_status_next and not any((item[0] & 0x7F) == ord("S") for item in waiting):
                self.macawi_status_next = now + 1.0
                self._macawi_enqueue(ask)
        elif self.macawi_fast is not None:
            clock = self.macawi_fast.clock
            self._drive_link_share_mod().note_rpm_series(
                "Macawi", MACAWI_FAST_MS, clock.measured_ms(), clock.missed)
            if now >= self.macawi_temp_next:
                self.macawi_temp_next = now + MACAWI_TEMP_S
                self._macawi_enqueue(b"T!")

    def _macawi_fast_stop(self):
        fast, self.macawi_fast = self.macawi_fast, None
        if fast is None:
            return
        fast.stop()
        self.macawi_status_next = 0.0
        # Replies the thread has already read must not be lost.
        try:
            rest = fast.take()
        except Exception:
            rest = b""
        if rest:
            self._feed_macawi(rest)

    def _macawi_fast_refused(self, note):
        self.macawi_fast_no = True
        self._log("%d ms status not possible: %s. The log uses the 10 ms rpm." % (MACAWI_FAST_MS, note))

    def _macawi_restarted(self):
        """The driver powered up again: analog input, no tags. Set it up as before, at 0 rpm."""
        self.macawi_tags_ok = False
        self.macawi_active = "A"
        self._log("driver restarted")
        self._macawi_request_source(MACAWI_SOURCE_CODE.get(self.macawi_source.get(), "U"))
        self.macawi_status = None
        self._macawi_enqueue(MACAWI_FAST_STATUS if self.macawi_fast is not None else MACAWI_STATUS)
        self._show_macawi_source("Driver restarted")

    def _macawi_source_reply(self, code):
        """The driver is on this input now."""
        self.macawi_active = code
        self.uart_mode = code == "U"
        self.link_note = "input %s" % MACAWI_SOURCE_NAME[code]
        if self.uart_mode:
            self.macawi_run = True
        else:
            self.macawi_run = False
            if self.keep_job is not None:
                self.root.after_cancel(self.keep_job)
                self.keep_job = None
            # No command from here any more, so no command line and no timing.
            self.resp_cmd = None
            self.resp_ms = None
            self.resp_delta = None
            self.resp_wait = False
            self.resp_lbl.configure(text="Response  \u2014", fg="#111827")
            try:
                self._drive_link_share_mod().forget("speed_ref", "speed_wired")
            except Exception:
                pass
        if not any((item[0][0] & 0x7F) == ord("C") for item in self.req_queue):
            self.macawi_source.set(MACAWI_SOURCE_NAME[code])
        self._show_macawi_source()

    def _refresh_mode_menu(self):
        driver = self.protocol.get()
        if driver == "ST Hall FOC":
            labels = ST_MODE_LABELS
        elif driver == "Macawi":
            labels = MACAWI_MODE_LABELS
            if self.drive_mode.get() in DRIVE_MODE_LABELS:
                self._ti_mode = self.drive_mode.get()
        else:
            labels = DRIVE_MODE_LABELS
            if self.drive_mode.get() in MACAWI_MODE_LABELS and self._ti_mode:
                self.drive_mode.set(self._ti_mode)
        menu = self.mode_menu["menu"]
        menu.delete(0, "end")
        for label in labels:
            menu.add_command(label=label, command=lambda value=label: self._choose_mode(value))
        if self.drive_mode.get() not in labels:
            self.drive_mode.set(labels[0])

    def _choose_mode(self, label):
        self.drive_mode.set(label)
        self._on_mode_pick()

    def _on_protocol(self, *_args):
        if self.protocol.get() == "ST Hall FOC" and not self._st_mode_chosen:
            self.drive_mode.set("—")
        self._refresh_mode_menu()
        show = self.protocol.get() == "ST Hall FOC"
        if show:
            self.st_panel.pack(fill=tk.X, before=self.plot)
        else:
            self.st_panel.pack_forget()
        if self.protocol.get() == "Macawi":
            self.macawi_panel.pack(fill=tk.X, before=self.plot)
        else:
            self.macawi_panel.pack_forget()
        if not self.connected:
            return
        if show and self.link_kind != "ST":
            self.status_lbl.configure(text="Disconnect, then connect for ST Hall FOC")
        elif (not show) and self.link_kind == "ST":
            self.status_lbl.configure(text="Disconnect, then connect for this driver")

    def _ensure_st(self):
        if self.st_mods is None:
            self.st_mods = _load_st_modules()
        _link_mod, metrics_mod = self.st_mods
        if not self.st_avg:
            self.st_avg = {
                name: metrics_mod.MovingAverage()
                for name in ("temp", "vbus", "power", "rpm", "speed_ref", "id", "iq")
            }
        if self.st_run is None:
            self.st_run = metrics_mod.Performance()
        return self.st_mods

    def _st_mark(self):
        try:
            self._ensure_st()
        except ImportError as exc:
            self.status_lbl.configure(text=str(exc))
            return
        self.st_run.begin(time.monotonic())
        self._show_st_performance(None)

    def _st_end(self):
        if self.st_run is None:
            return
        self.st_run.end(time.monotonic())
        self._show_st_performance(self.st_run.frozen)

    def _st_ramp(self):
        if not self.connected or self.link_kind != "ST" or self.st_board is None:
            self.status_lbl.configure(text="Connect ST Hall FOC first")
            return
        try:
            rpm = int(float(self.st_ramp_rpm.get()))
            duration = int(float(self.st_ramp_ms.get()))
        except ValueError:
            self.status_lbl.configure(text="Ramp needs rpm and milliseconds")
            return
        if duration < 0 or duration > 65535:
            self.status_lbl.configure(text="Duration is 0 to 65535 ms")
            return
        if rpm != 0 and self._st_rpm_blocked():
            return
        self.st_sent_ramp = rpm
        self.st_sent_ramp_ms = duration
        self._st_use_python()
        self.st_board.send(("ramp", rpm, duration))
        self._arm_response(rpm)

    def _show_fault_record(self, record):
        """Name a new fault once in the status bar. The snapshot saves the whole record."""
        before = self.st_fault_record
        self.st_fault_record = record
        keys = ("latched", "active", "events")
        if before is None or any(before[k] != record[k] for k in keys):
            text = self._ensure_st()[0].fault_summary(record)
            if text:
                self.status_lbl.configure(text=text)

    def _st_fault(self):
        if not self.connected or self.link_kind != "ST" or self.st_board is None:
            self.status_lbl.configure(text="Connect ST Hall FOC first")
            return
        self.st_board.send(("fault",))
        self.status_lbl.configure(text="Fault ack sent")

    def _st_ready(self):
        if not self.connected or self.link_kind != "ST" or self.st_board is None:
            self.status_lbl.configure(text="Connect ST Hall FOC first")
            return False
        return True

    def _st_set_source(self, _value=None):
        if not self._st_ready():
            return
        code = ST_SOURCE_CODE.get(self.st_source.get(), 0)
        self.st_board.send(("source", code))
        self.status_lbl.configure(text="Speed source %s sent" % self.st_source.get())
        self._draw()

    def _st_send_duty(self):
        if not self._st_ready():
            return
        try:
            percent = float(self.st_test_duty.get())
        except ValueError:
            self.status_lbl.configure(text="Test duty is 0 to 100 %")
            return
        if percent < 0.0 or percent > 100.0:
            self.status_lbl.configure(text="Test duty is 0 to 100 %")
            return
        # Send duty is useless while Speed from is still Python.
        self.st_source.set("Test duty")
        self.st_board.send(("source", ST_SOURCE_CODE["Test duty"]))
        self.st_board.send(("test_duty", int(round(percent * 100.0))))
        self.status_lbl.configure(text="Test duty %.2f %% sent (Speed from Test duty)" % percent)

    def _st_send_offset(self):
        if not self._st_ready():
            return
        try:
            offset = int(self.st_offset.get())
        except ValueError:
            offset = -1
        if offset < 0 or offset > 5:
            self.status_lbl.configure(text="Six-step offset is 0 to 5")
            return
        self.st_board.send(("offset", offset))
        self.status_lbl.configure(text="Six-step offset %d sent" % offset)

    def _st_rpm_blocked(self):
        """The rpm box works only while Speed from is Python. Stop always works."""
        source = self.st_source.get()
        if source == "Python":
            return False
        self._set_status("Not sent: Speed from is %s. Pick Python." % source)
        return True

    def _st_use_python(self):
        """Put the board on the Python source before a speed goes out.

        The board starts on PWM input after every reset and then stops a motor
        that Python starts. True when the source had to be sent.
        """
        if self.st_source.get() != "Python" or self.st_board_source == 0:
            return False
        self.st_board.send(("source", ST_SOURCE_CODE["Python"]))
        return True

    def _show_st_drive(self, report):
        self.st_board_source = report["source"]
        text = "Board input: %s %.1f%%→%d rpm%s | 6-step %s, duty %.1f%%%s, Hall %d step %d, limit %d" % (
            report["source_name"],
            report["si_duty_pct"],
            report["si_target_rpm"],
            "" if report["present"] or report["source"] != 1 else " (no signal)",
            report["ss_status_name"],
            report["ss_duty_pct"],
            " sync" if report["sync"] else "",
            report["hall"],
            report["step"],
            report["limit_count"],
        )
        # Red: the board does not use the input picked here, e.g. after its restart.
        same = report["source"] == ST_SOURCE_CODE.get(self.st_source.get())
        self.st_drive_lbl.configure(text=text, fg="#111827" if same else "#b91c1c")
        # Six-step stops are not MCSDK faults. Put them on the main status line.
        ss = report.get("ss_status")
        if ss in (4, 5, 6, 7, 8):
            self.status_lbl.configure(
                text="Six-step stopped: %s (Fault stays none)" % report["ss_status_name"]
            )
        if report.get("status") == 1 and report.get("cmd") in (1, 4):
            what = "Source" if report["cmd"] == 1 else "Offset (only at rest)"
            self.status_lbl.configure(text="%s refused by the board" % what)

    def _list_ports(self):
        serial, list_ports = _serial_modules()
        menu = self.port_menu["menu"]
        menu.delete(0, "end")
        names = []
        if list_ports is not None:
            names = [item.device for item in list_ports.comports()]
        if not names:
            names = [""]
        for name in names:
            menu.add_command(label=name or "(no port)", command=lambda value=name: self.port_var.set(value))
        if self.port_var.get() not in names:
            self.port_var.set(names[0])

    def _toggle(self):
        if self.connected:
            self._close()
        else:
            self._open()

    def _open(self):
        serial, _ports = _serial_modules()
        name = self.port_var.get().strip()
        if serial is None:
            self.status_lbl.configure(text="Python serial module is not installed")
            return
        if not name:
            self.status_lbl.configure(text="Choose a COM port")
            return
        if self.protocol.get() == "ST Hall FOC":
            self._open_st(name)
            return
        if self._macawi():
            baud = MACAWI_BAUD
        elif self._tis310():
            baud = TIS310_BAUD
        else:
            baud = BAUD
        try:
            self.port = serial.Serial(name, baud, timeout=0)
        except Exception as exc:
            self.status_lbl.configure(text=str(exc))
            self.port = None
            return
        self.connected = True
        self.buf.clear()
        self.points.clear()
        self.flag_points.clear()
        self.st_history.clear()
        self.origin = time.monotonic()
        if self._macawi():
            self.link_kind = "Macawi"
        elif self._tis310():
            self.link_kind = "TIS310"
        else:
            self.link_kind = "TI"
        self._reset_drive_share()
        self.connect_btn.configure(text="Disconnect")
        if self._macawi():
            self.uart_mode = False
            self.macawi_run = False
            self.req_queue.clear()
            self.req_wait_id = None
            self.req_payload = None
            self.req_tries = 0
            self.link_ok = False
            self.link_note = "connected"
            self.status_lbl.configure(text="Macawi  connected")
            self._send(bytes([MACAWI_ETB]))
            self.macawi_active = None
            self.macawi_tags_ok = False
            self._show_macawi_source()
            self._macawi_set_source()
            self._macawi_fast_reset()
            send_on_end_byte(self.port, MACAWI_ETB)
            self._macawi_enqueue(MACAWI_STATUS)
        elif self._tis310():
            self.status_lbl.configure(text="TIS 310  230400  " + name)
        else:
            mode = self.drive_mode.get()
            self.status_lbl.configure(
                text="TI MCU  223214  %s  %s" % (name, mode))
        self._poll()

    def _open_st(self, name):
        try:
            link_mod, _metrics = self._ensure_st()
        except ImportError as exc:
            self.status_lbl.configure(text=str(exc))
            return
        if link_mod.serial is None:
            self.status_lbl.configure(text="Python serial module is not installed")
            return
        for trace in self.st_avg.values():
            trace.samples.clear()
            trace.t0 = None
        self.st_history.clear()
        self.st_prev_t = None
        self.st_gap_s = None
        self.st_fault_text = "none"
        self.points.clear()
        self.flag_points.clear()
        self.origin = time.monotonic()
        self._reset_drive_share()
        self.st_board = link_mod.BoardLink(on_sample=self._st_sample_to_studio(), **self._st_series_to_studio())
        self.st_board_source = None
        self._forget_st_mode()
        self.connected = True
        self.link_kind = "ST"
        self.st_motor_running = False
        self.connect_btn.configure(text="Disconnect")
        self.status_lbl.configure(text="ST Hall FOC  connecting")
        self.st_board.connect(name)
        try:
            share = self._drive_link_share_mod()
            share.clear_write_wake()
            share.on_write_wake(self._kick_st_drain)
        except Exception:
            pass
        code = self._st_mode_code()
        if self._st_mode_chosen and code != 0:
            self._ask_st_mode(code)
        self._st_pump()

    def _st(self):
        if self.connected and self.link_kind:
            return self.link_kind == "ST"
        return self.protocol.get() == "ST Hall FOC"

    def _st_pump(self):
        self.st_job = None
        board = self.st_board
        if board is None:
            return
        try:
            self._drain_studio_drive_writes()
            # Only what waits now. If samples come faster than the window draws,
            # an open loop here never ends and the window freezes.
            for _event in range(board.events.qsize()):
                try:
                    kind, payload = board.events.get_nowait()
                except queue.Empty:
                    break
                if kind == "status":
                    if payload != "idle":
                        self.status_lbl.configure(text="ST  " + str(payload))
                elif kind == "sample":
                    self._on_st_sample(payload)
                elif kind == "mode":
                    self._show_st_mode(payload)
                elif kind == "mode_failed":
                    self._st_mode_failed(payload)
                elif kind == "source_failed":
                    self.status_lbl.configure(text="Speed input NOT set: %s. Pick it again." % payload["error"])
                elif kind == "drive":
                    self._show_st_drive(payload)
                elif kind == "board_info":
                    self.st_board_info = payload
                    self.st_fault_record = None
                elif kind == "fault_record":
                    self._show_fault_record(payload)
                elif kind == "edge_log":
                    self._finish_capture(payload)
                elif kind == "armed":
                    # Board accepted speed/run — further Studio steps use SPEED (no START).
                    if isinstance(payload, dict) and payload.get("kind") in ("speed", "ramp"):
                        self.st_motor_running = True
                        try:
                            cmd = payload.get("cmd")
                            if cmd is not None:
                                self._drive_link_share_mod().note_wired(float(cmd))
                        except Exception:
                            pass
        except Exception as exc:
            self.status_lbl.configure(text="ST  %s" % exc)
        if self.st_active_mode and time.monotonic() - self._st_mode_at > ST_MODE_STALE_S:
            self._st_mode_lost()
        if self.st_board is not None:
            # UI/telemetry only — speed_cmd wakes via _kick_st_drain (no wait for this).
            self.st_job = self.root.after(20, self._st_pump)

    def _kick_st_drain(self):
        """Wake when Studio queues speed_cmd. Debounced; never blocks Tk on UART."""
        if self.st_board is None or not self.connected:
            return
        # One pending after(0) is enough — coalesce; do not flood the UI loop.
        if self._st_drain_kick is not None:
            return
        try:
            self._st_drain_kick = self.root.after(0, self._st_drain_kick_run)
        except Exception:
            self._st_drain_kick = None

    def _st_drain_kick_run(self):
        self._st_drain_kick = None
        self._drain_studio_drive_writes()

    def _st_meas_rpm(self):
        """Latest ASPEP rpm (raw), or None."""
        try:
            if self.st_history:
                return float(self.st_history[-1].get("rpm"))
        except (TypeError, ValueError, AttributeError):
            pass
        return None

    def _st_send_rpm(self, rpm):
        """Queue only (worker does UART). SPEED while spinning; RUN if idle/stalled.

        Mid automation steps were ignored when we marked running after queueing RUN
        but the board never started (SPEED alone does not leave IDLE).
        """
        if self.st_board is None:
            return
        rpm = int(rpm)
        self.st_sent_speed = rpm
        meas = self._st_meas_rpm()
        # Re-start only from a stalled shaft when commanding UP.
        # Do NOT inject RUN on a fall to rpm_min (that added fall delay / re-START).
        need_run = self._st_use_python() or not self.st_motor_running
        if (
            self.st_motor_running
            and meas is not None
            and abs(meas) < 400.0
            and abs(rpm) >= 1500
            and abs(rpm) > abs(meas) + 800.0
        ):
            need_run = True
        if need_run:
            self.st_board.send(("run", rpm))
            self.st_motor_running = True
        else:
            self.st_board.send(("speed", rpm))
        self._arm_response(rpm)

    def _st_sample_to_studio(self):
        """Writes each ST sample to the shared values from the serial thread. No Tk in here.

        The window used to write them on its 20 ms timer. Two samples in one tick
        left only the last one, and the Studio log lost about one rpm in five.
        """
        try:
            share = self._drive_link_share_mod()
        except Exception:
            return None

        def write(sample):
            try:
                mode = self.st_active_mode
                share.publish(dict(sample, mode=mode) if mode else sample)
            except Exception:
                # A log value must never stop the motor link.
                pass

        return write

    def _st_series_to_studio(self):
        """The board's 2 ms rpm stream, only for a Studio log that has dl.rpm in it."""
        try:
            share = self._drive_link_share_mod()
            return {"on_series": share.add_rpm_series, "series_wanted": share.rpm_series_wanted}
        except Exception:
            return {}

    def _publish_drive_share(self, sample):
        """Copy ASPEP poll into Studio's Drive Link mirror (no second UART)."""
        try:
            folder = _st_foc_monitor_dir()
            if folder not in sys.path:
                sys.path.insert(0, folder)
            import drive_link_share

            drive_link_share.publish(sample)
        except Exception:
            pass

    def _reset_drive_share(self):
        try:
            self._drive_link_share_mod().reset()
        except Exception:
            pass

    def _publish_uart_share(self, **fields):
        """TI and Macawi values for Studio. A value the driver does not send is left out."""
        sample = {"rpm": self.rpm, "temp": self.temp_c}
        if self.resp_cmd is not None:
            sample["speed_ref"] = self.resp_cmd
        sample.update(fields)
        self._publish_drive_share(sample)

    def _drive_link_share_mod(self):
        folder = _st_foc_monitor_dir()
        if folder not in sys.path:
            sys.path.insert(0, folder)
        import drive_link_share

        return drive_link_share

    def _drain_studio_drive_writes(self):
        """Apply Studio Write / automation commands queued for this UART owner."""
        if not self.connected:
            return
        try:
            share = self._drive_link_share_mod()
            items = share.drain_writes()
        except Exception:
            return
        for key, value in items:
            if key == "speed_cmd":
                self._apply_studio_speed_cmd(value)

    def _apply_studio_speed_cmd(self, rpm):
        """Studio dl.speed_cmd — non-blocking (automation drains on Tk thread)."""
        try:
            rpm = int(round(float(rpm)))
        except (TypeError, ValueError):
            return
        if getattr(self, "_studio_last_rpm", None) == rpm:
            return
        self._studio_last_rpm = rpm
        try:
            self.speed_var.set(str(rpm))
        except Exception:
            pass
        if self._st():
            if self.st_board is None:
                return
            if rpm < -120000 or rpm > 120000:
                self._set_status("Studio speed_cmd out of range")
                return
            if rpm == 0:
                self.st_board.send(("stop",))
                self.st_motor_running = False
                self.st_sent_speed = 0
                self._arm_response(0)
                self._set_status("Studio ST stop")
                return
            if self._st_rpm_blocked():
                # The same rpm must go out later, once Python is picked.
                self._studio_last_rpm = None
                return
            meas = self._st_meas_rpm()
            force_run = (
                meas is not None
                and abs(meas) < 400.0
                and abs(rpm) >= 1500
                and abs(rpm) > abs(meas) + 800.0
            )
            was_running = bool(self.st_motor_running and not force_run)
            self._st_send_rpm(rpm)
            self._set_status(
                "Studio ST %s %d rpm" % ("speed" if was_running else "run", rpm)
            )
            return
        if self._macawi():
            if rpm < 0 or rpm > 150000:
                self._set_status("Studio speed_cmd out of range")
                return
            self._send_rpm(rpm)
            return
        if self._tis310():
            if rpm < 500 and rpm != 0:
                self._set_status("Studio TIS speed_cmd needs >=500 or 0")
                return
            if rpm == 0:
                self._send(command_frame(2, 0), flush=False)
                self._arm_response(0)
            else:
                if self._send(command_frame(1, rpm), flush=False):
                    self._arm_response(rpm)
            return
        # V310 / default UART frame path
        if rpm < 500 and rpm != 0:
            self._set_status("Studio speed_cmd needs >=500 or 0")
            return
        if rpm == 0:
            if self._send(command_frame(2, 0), flush=False):
                self._arm_response(0)
            return
        # Mode only when dropdown changed — never sleep on Tk (Studio path).
        if getattr(self, "_mode_sent", None) != self._mode_code():
            if not self._send_mode():
                return
            self._mode_sent = self._mode_code()
        if self._send(command_frame(1, rpm), flush=False):
            self._arm_response(rpm)
            self._set_status("Studio rpm_set %d" % rpm)

    def _on_st_sample(self, sample):
        now_t = sample["t"]
        if self.st_prev_t is not None:
            self.st_gap_s = now_t - self.st_prev_t
        self.st_prev_t = now_t
        time_ms = self._host_ms()
        raw_rpm = sample["rpm"]
        self.time_ms = time_ms
        self.rpm = raw_rpm
        self.temp_c = sample["temp"]
        self.st_fault_text = sample.get("fault", "none")
        # Board idle/fault while we thought we were running — next cmd must RUN again.
        try:
            if self.st_motor_running and abs(float(raw_rpm)) < 200.0:
                fault = str(sample.get("fault") or "none").lower()
                if fault not in ("none", "", "0"):
                    self.st_motor_running = False
        except (TypeError, ValueError):
            pass
        self._show_new_cmd(sample.get("new_command"), time_ms)
        self._note_target(time_ms, raw_rpm, self._sample_target(sample))
        self._paint_new_cmd()
        self._push_point(time_ms, raw_rpm)
        self._push_flag(time_ms, sample.get("new_command"))
        stored = dict(sample)
        stored["time_ms"] = time_ms
        self.st_history.append(stored)
        if self.snap_logging:
            self.snap_rows.append(dict(stored))
        cutoff = time_ms - 30000
        while self.st_history and self.st_history[0]["time_ms"] < cutoff:
            del self.st_history[0]
        for name in ("temp", "vbus", "power", "rpm", "speed_ref", "id", "iq"):
            self.st_avg[name].add(now_t, sample[name])
        if self.st_run is not None:
            self.st_run.add(sample)
        # Behind another page these numbers need no more than 4 updates a second.
        if not self._page_hidden() or not 0.0 <= now_t - self.st_shown_t < 0.25:
            self.st_shown_t = now_t
            self._show_st_monitors(now_t)
            if self.st_run is not None and self.st_run.active:
                self._show_st_performance(self.st_run.current(now_t))
        self._refresh()

    def _show_st_monitors(self, now_t):
        def mean(name, spec):
            trace = self.st_avg[name]
            if not trace.ready(now_t):
                return "—"
            return format(trace.mean(), spec)

        self.rpm_lbl.configure(text=mean("rpm", ".0f") + " rpm")
        self.temp_lbl.configure(text=mean("temp", ".1f") + " °C")
        power = mean("power", ".2f")
        self.amp_lbl.configure(text=("— W" if power == "—" else power + " W"))
        self.time_lbl.configure(text="PC  %d ms" % self.time_ms)
        self.st_lbl["vbus"].configure(text=mean("vbus", ".1f"))
        self.st_lbl["power"].configure(text=power)
        self.st_lbl["speed_ref"].configure(text=mean("speed_ref", ".0f"))
        self.st_lbl["id"].configure(text=mean("id", ".2f"))
        self.st_lbl["iq"].configure(text=mean("iq", ".2f"))
        self.st_lbl["gap"].configure(text="—" if self.st_gap_s is None else "%.0f" % (self.st_gap_s * 1000.0))
        fault = self.st_fault_text if self.st_fault_text else "—"
        self.st_lbl["fault"].configure(text=fault, fg=("#b91c1c" if fault not in ("—", "none") else "#111827"))
        self._show_response()

    def _st_monitor_block(self):
        if not self.st_avg or self.st_prev_t is None:
            return None
        block = {}
        for name in ("temp", "vbus", "power", "rpm", "speed_ref"):
            trace = self.st_avg[name]
            block[name] = trace.mean() if trace.ready(self.st_prev_t) else None
        return block

    def _show_st_performance(self, block):
        for key, label in self.st_perf.items():
            value = None if block is None else block.get(key)
            if value is None:
                label.configure(text="—")
            elif key.endswith("_w") or key == "w_per_1000_rpm":
                label.configure(text="%.3f" % value)
            else:
                label.configure(text="%.2f" % value)

    def _on_graph(self, *_args):
        self.y_max = None
        self.y_major = None
        self.y_minor = None
        self.gy_major.set("")
        self.gy_minor.set("")
        self._draw()

    def _is_amp_graph(self):
        return self.graph_var.get() != "rpm"

    def _plot_history(self):
        if self.frozen:
            return self.frozen_history
        return self.st_history

    def _ramp_target_series(self):
        """Command on the same poll time as measured rpm.

        Python uses the final ramp rpm. PWM input and test duty use
        g_si_target_rpm from the capture.
        """
        if not self._st():
            return []
        source = self.st_source.get()
        if source == "Python":
            key = "ramp_rpm"
        elif source in ("PWM input", "Test duty"):
            key = "si_target_rpm"
        else:
            return []
        series = []
        for item in self._plot_history():
            t_ms = item.get("time_ms")
            rpm = item.get(key)
            if t_ms is None or rpm is None:
                continue
            series.append((t_ms, rpm))
        return series

    def _plot_traces(self):
        """Series for the one plot. X is always time in ms. Current Y is amperes."""
        name = self.graph_var.get()
        history = self._plot_history()
        if name == "rpm" or not history:
            if name != "rpm":
                return []
            traces = [(self._series(), "#2563eb", "rpm")]
            target = self._ramp_target_series()
            if len(target) >= 2:
                traces.append((target, "#0f766e", "target"))
            return traces

        def series(key, color, label):
            return ([(item["time_ms"], item[key]) for item in history], color, label)

        if name == "Ia Ib Ic":
            return [
                series("ia", "#dc2626", "Ia"),
                series("ib", "#16a34a", "Ib"),
                series("ic", "#2563eb", "Ic"),
            ]
        if name == "Ia":
            return [series("ia", "#dc2626", "Ia")]
        if name == "Ib":
            return [series("ib", "#16a34a", "Ib")]
        if name == "Ic":
            return [series("ic", "#2563eb", "Ic")]
        if name == "Id Iq":
            return [series("id", "#2563eb", "Id"), series("iq", "#c2410c", "Iq")]
        return [(self._series(), "#2563eb", "rpm")]

    def _plot_points(self, traces=None):
        if traces is None:
            traces = self._plot_traces()
        return [point for points, _color, _name in traces for point in points]

    def _cursor_points(self):
        traces = self._plot_traces()
        if not traces:
            return []
        return traces[0][0]

    def _y_text(self, value):
        if self._is_amp_graph():
            return "%+.2f" % value
        return "%.0f" % value

    def _amp_step(self, span, divisions):
        raw = max(float(span), 1e-6) / float(divisions)
        mag = 10 ** math.floor(math.log10(raw))
        step = 10 * mag
        for factor in (1, 2, 5, 10):
            if raw <= factor * mag:
                step = factor * mag
                break
        return step

    def _macawi(self):
        if self.connected and self.link_kind:
            return self.link_kind == "Macawi"
        return self.protocol.get() == "Macawi"

    def _tis310(self):
        if self.connected and self.link_kind:
            return self.link_kind == "TIS310"
        return self.protocol.get() == "TIS 310"

    def _mode_code(self):
        return DRIVE_MODE_CODE.get(self.drive_mode.get(), 3)

    def _real_mode_name(self):
        if self._st():
            return ST_MODE_NAME[self.st_active_mode] if self.st_active_mode else "not read"
        return self.drive_mode.get()

    def _st_mode_code(self):
        if not self._st_mode_chosen:
            return 0
        return ST_MODE_CODE.get(self.drive_mode.get(), 0)

    def _ask_st_mode(self, code):
        self._st_mode_req += 1
        self._st_mode_want = code
        self._st_mode_note = ""
        self.st_board.send(("mode", code, self._st_mode_req))
        self._paint_st_mode()

    def _forget_st_mode(self):
        self.st_active_mode = None
        self._st_mode_seen = None
        self._st_mode_want = 0
        self._st_mode_note = ""
        self._paint_st_mode()

    def _paint_st_mode(self):
        """The label shows only what the board reports, plus a change on its way."""
        now = ST_MODE_NAME[self.st_active_mode] if self.st_active_mode else "—"
        want = self._st_mode_want
        if want and want != self.st_active_mode:
            self.st_mode_lbl.configure(text="%s → %s ..." % (now, ST_MODE_NAME[want]), fg="#b45309")
        elif self._st_mode_note:
            self.st_mode_lbl.configure(text="%s  (%s)" % (now, self._st_mode_note), fg="#b91c1c")
        else:
            self.st_mode_lbl.configure(text=now, fg="#15803d" if self.st_active_mode else "#64748b")

    def _st_mode_lost(self):
        """No answer for some seconds: an old mode must not stay on screen as the real one."""
        self.st_active_mode = None
        self._st_mode_seen = None
        self._st_mode_note = "board does not answer"
        try:
            self._drive_link_share_mod().note_mode("")
            self._drive_link_share_mod().forget("mode")
        except Exception:
            pass
        self._st_menu_follows_board()
        self._paint_st_mode()

    def _st_menu_follows_board(self):
        if self.protocol.get() == "ST Hall FOC":
            self.drive_mode.set(ST_MODE_NAME[self.st_active_mode] if self.st_active_mode else "—")

    def _st_mode_failed(self, report):
        if report.get("request") != self._st_mode_req or not self._st_mode_want:
            return
        name = ST_MODE_NAME.get(self._st_mode_want, "—")
        self._st_mode_want = 0
        self._st_mode_chosen = False
        self._st_mode_note = "%s not set" % name
        self._st_menu_follows_board()
        self._paint_st_mode()
        self.status_lbl.configure(text="%s NOT set: %s. Pick it again." % (name, report.get("error")))

    def _show_st_mode(self, report):
        """The board's own answer, once a second. The menu and the label follow it."""
        code = report.get("active")
        code = code if code in (1, 2, 3) else None
        busy = report.get("transition") in (1, 8, 9)
        before = self.st_active_mode
        self.st_active_mode = code
        self._st_mode_at = time.monotonic()
        try:
            self._drive_link_share_mod().note_mode(ST_MODE_NAME[code] if code else "")
        except Exception:
            pass
        want = self._st_mode_want
        answered = bool(want) and report.get("request") == self._st_mode_req
        refused = False
        if answered and (code == want or not busy):
            # Done, or the board has given up and stays in its old mode.
            self._st_mode_want = 0
            refused = code != want
            self._st_mode_note = "%s refused" % ST_MODE_NAME[want] if refused else ""
        if refused or (not self._st_mode_want and before is not None and code != before and code != want):
            # A later connect must not send a mode the board does not run.
            self._st_mode_chosen = False
            if not refused:
                self._st_mode_note = "changed by the board"
        if self._st_mode_note == "board does not answer":
            self._st_mode_note = ""
        if not self._st_mode_want:
            self._st_menu_follows_board()
        self._paint_st_mode()
        seen = (code, report.get("transition"))
        if not (answered or busy or seen != self._st_mode_seen):
            return
        first = self._st_mode_seen is None
        self._st_mode_seen = seen
        if refused:
            self.status_lbl.configure(text="%s refused, still %s. %s" % (
                ST_MODE_NAME[want], ST_MODE_NAME.get(code, "—"),
                "Lower the speed, pick again." if report.get("transition") == 4 else
                "Board: " + ST_TRANSITION.get(report.get("transition"), "—")))
            return
        if not (answered or want or first) and code != before:
            self.status_lbl.configure(text="Board changed to %s by itself (restart?)" % ST_MODE_NAME.get(code, "—"))
            return
        active = ST_MODE_NAME.get(report.get("active"), "—")
        transition = ST_TRANSITION.get(report.get("transition"), "—")
        if report.get("transition") == 3:
            text = "Start refused while the mode is changing. Mode %s." % active
        elif report.get("transition") == 8:
            text = "Stopping for the six-step change, %d ms" % report.get("wait_ms", 0)
        elif report.get("transition") == 9:
            text = "At rest, swapping the timer setup"
        elif report.get("transition") == 6:
            text = "Observer has not locked yet. Speed commands are still accepted."
        elif report.get("transition") == 5 and report.get("active") == 3:
            text = "Sensorless is armed. Starting does not use the Hall sensors."
        elif report.get("transition") == 4:
            text = "Mode stayed %s. Angles did not agree in 500 ms." % active
        elif report.get("transition") == 1 and report.get("active") == 3 and self._st_mode_want != 2:
            text = "Sensorless start, observer not locked yet, %d ms" % report.get("wait_ms", 0)
        else:
            text = "Mode %s, %s, %d ms" % (active, transition, report.get("wait_ms", 0))
        self.status_lbl.configure(text=text)

    def _on_mode_pick(self, _value=None):
        if self._st():
            code = ST_MODE_CODE.get(self.drive_mode.get(), 0)
            if code == 0:
                self._st_mode_chosen = False
                self._st_menu_follows_board() if self.connected else None
                self.status_lbl.configure(text="Mode 0 — no switch sent")
                return
            self._st_mode_chosen = True
            if not self.connected or self.st_board is None:
                self.status_lbl.configure(text="Connect ST Hall FOC to apply the mode")
                return
            self._ask_st_mode(code)
            self.status_lbl.configure(text="Asked for %s, waiting for the board" % ST_MODE_NAME[code])
            return
        if self._macawi():
            self.status_lbl.configure(text="Macawi runs FOC only")
            return
        if self._tis310():
            self.status_lbl.configure(text="Mode is TI MCU only")
            return
        if not self.connected:
            self.status_lbl.configure(
                text="%s selected — connect to apply" % self.drive_mode.get())
            return
        self._send_mode()

    def _send_mode(self):
        code = self._mode_code()
        if not self._send(mode_frame(code)):
            return False
        self._mode_sent = code
        self._log("mode_set %d (%s)" % (code, self.drive_mode.get()))
        self.status_lbl.configure(
            text="Mode %d sent — motor stopped, set rpm next" % code)
        return True

    def _cancel_jobs(self):
        self.macawi_run = False
        self.tx_queue.clear()
        self.req_queue.clear()
        self.req_wait_id = None
        self.req_payload = None
        for attr in ("job", "tx_job", "keep_job", "req_wait_job", "draw_job", "st_job"):
            job = getattr(self, attr)
            if job is not None:
                self.root.after_cancel(job)
                setattr(self, attr, None)
        self.plot_dirty = False

    def _close(self):
        board = self.st_board
        self.st_board = None
        self.connected = False
        self.link_kind = ""
        self.st_motor_running = False
        self._studio_last_rpm = None
        self._cancel_jobs()
        if board is not None:
            board.disconnect()
        if self.macawi_fast is not None:
            self.macawi_fast.stop()
        if self.port is not None:
            try:
                if self.macawi_status == MACAWI_FAST_STATUS:
                    # The driver keeps the interval after we leave.
                    self.port.write(panoramix_frame(MACAWI_STATUS))
            except Exception:
                pass
            self._macawi_fast_reset()
            try:
                self.port.close()
            except Exception:
                pass
            self.port = None
        try:
            share = self._drive_link_share_mod()
            share.clear_write_wake()
            share.mark_disconnected()
        except Exception:
            pass
        self.connect_btn.configure(text="Connect")
        self._forget_st_mode()
        self.uart_mode = False
        self.macawi_active = None
        self._show_macawi_source()
        self.status_lbl.configure(text="Not connected")

    def _start(self):
        try:
            rpm = int(float(self.speed_var.get()))
        except (ValueError, OverflowError):
            self.status_lbl.configure(text="Speed is not a number")
            return
        if self._st():
            if not self.connected or self.st_board is None:
                self.status_lbl.configure(text="Connect the COM port first")
                return
            if rpm < -120000 or rpm > 120000:
                self.status_lbl.configure(text="ST speed is -120000 to 120000 rpm")
                return
            if rpm == 0:
                self.st_board.send(("stop",))
                self.st_motor_running = False
                self.st_sent_speed = 0
                self._arm_response(0)
                self.status_lbl.configure(text="ST stop")
                return
            if self._st_rpm_blocked():
                return
            meas = self._st_meas_rpm()
            force_run = (
                meas is not None
                and abs(meas) < 400.0
                and abs(rpm) >= 1500
                and abs(rpm) > abs(meas) + 800.0
            )
            was_running = bool(self.st_motor_running and not force_run)
            self._st_send_rpm(rpm)
            self.status_lbl.configure(
                text="ST %s %d rpm" % ("speed" if was_running else "run", rpm)
            )
            return
        if self._macawi():
            if not self.connected:
                self.status_lbl.configure(text="Connect the COM port first")
                return
            if rpm < 0 or rpm > 150000:
                self.status_lbl.configure(text="Macawi speed is 0 to 150000 rpm")
                return
            self._send_rpm(rpm)
            return
        if self._tis310():
            if not self.connected:
                self.status_lbl.configure(text="Connect the COM port first")
                return
            if rpm < 500:
                self.status_lbl.configure(text="Set sends rpm_set at 500 rpm or above")
                return
            if self._send(command_frame(1, rpm)):
                self._arm_response(rpm)
            return
        if rpm < 500:
            self.status_lbl.configure(text="Set sends rpm_set at 500 rpm or above")
            return
        if not self.connected:
            self.status_lbl.configure(text="Connect the COM port first")
            return
        # Mode only when the dropdown changed; re-sending mode stops the motor.
        if getattr(self, "_mode_sent", None) != self._mode_code():
            if not self._send_mode():
                return
            self._mode_sent = self._mode_code()
            time.sleep(0.05)
        if self._send(command_frame(1, rpm)):
            dac = rpm_to_dac(rpm)
            if self._mode_code() == 3:
                self.status_lbl.configure(
                    text="rpm_set %d  dac=%d  six duty=%.4f" % (
                        rpm, dac, dac / DAC_FULL))
            else:
                self.status_lbl.configure(
                    text="rpm_set %d  dac=%d  foc≈%.0f rpm" % (
                        rpm, dac, dac * RPM_FULL / DAC_FULL))
            self._arm_response(rpm)

    def _stop(self):
        if self._st():
            if not self.connected or self.st_board is None:
                self.status_lbl.configure(text="Connect the COM port first")
                return
            self.st_board.send(("stop",))
            self.st_motor_running = False
            self.st_sent_speed = 0
            self._arm_response(0)
            return
        if self._macawi():
            if not self.connected:
                self.status_lbl.configure(text="Connect the COM port first")
                return
            if self._macawi_analog():
                # R and Z are refused on the analog input. Take the speed back first.
                self.macawi_source.set(MACAWI_SOURCE_LABELS[0])
                self._macawi_request_source("U")
            self._send_rpm(0)
            return
        if self._tis310():
            if not self.connected:
                self.status_lbl.configure(text="Connect the COM port first")
                return
            if self._send(command_frame(2, 0)):
                self._arm_response(0)
            return
        if not self.connected:
            self.status_lbl.configure(text="Connect the COM port first")
            return
        if self._send(command_frame(2, 0)):
            self._arm_response(0)

    def _send_rpm(self, rpm):
        if self._macawi_analog():
            self._show_macawi_source("%d rpm needs %.2f V on the input." % (rpm, macawi_input_volts(rpm)))
            return
        self._macawi_enqueue(b"R" + ("%06X" % int(rpm)).encode("ascii"), rpm)

    def _set_status(self, text):
        if self.status_lbl.cget("text") != text:
            self.status_lbl.configure(text=text)

    def _log(self, line):
        text = time.strftime("%H:%M:%S") + "  " + line
        self.log_lines.append(text)
        if len(self.log_lines) > 500:
            self.log_lines = self.log_lines[-400:]
        box = self.log_box
        if box is None:
            return
        try:
            box.configure(state="normal")
            box.insert("end", text + "\n")
            box.see("end")
            box.configure(state="disabled")
        except tk.TclError:
            self.log_box = None
            self.log_win = None

    def _open_log(self):
        if self.log_win is not None:
            try:
                self.log_win.lift()
                return
            except tk.TclError:
                self.log_win = None
                self.log_box = None
        win = tk.Toplevel(self.root)
        win.title("NOCCARC-MB100 log")
        win.geometry("720x360")
        win.configure(bg="#f8fafc")
        box = tk.Text(win, font=("Consolas", 9), bg="#0f172a", fg="#e2e8f0",
                      wrap="none", state="disabled")
        scroll = tk.Scrollbar(win, command=box.yview)
        box.configure(yscrollcommand=scroll.set)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        box.configure(state="normal")
        if self.log_lines:
            box.insert("end", "\n".join(self.log_lines) + "\n")
        box.configure(state="disabled")
        box.see("end")

        def close():
            self.log_box = None
            self.log_win = None
            win.destroy()

        win.protocol("WM_DELETE_WINDOW", close)
        self.log_win = win
        self.log_box = box

    def _macawi_enqueue(self, payload, rpm=None):
        payload = bytes(payload)
        item = (payload, rpm)
        head = payload[0] & 0x7F
        if head in (ord("C"), ord("Z")):
            self.req_queue.insert(0, item)
        elif head == ord("R"):
            # Only the newest speed counts. An older one behind it would win.
            self.req_queue = [old for old in self.req_queue if (old[0][0] & 0x7F) != head]
            index = 0
            while index < len(self.req_queue) and (self.req_queue[index][0][0] & 0x7F) in (ord("C"), ord("Z")):
                index += 1
            self.req_queue.insert(index, item)
        elif head != ord("E"):
            index = 0
            while index < len(self.req_queue) and (self.req_queue[index][0][0] & 0x7F) != ord("E"):
                index += 1
            self.req_queue.insert(index, item)
        else:
            self.req_queue.append(item)
        self._macawi_schedule()

    def _macawi_schedule(self):
        if not self.connected or self.req_wait_id is not None or not self.req_queue:
            return
        if self.tx_job is None:
            self.tx_job = self.root.after(20, self._macawi_write_head)

    def _macawi_kick(self):
        if not self.connected or self.req_wait_id is not None or not self.req_queue:
            return
        if self.tx_job is not None:
            self.root.after_cancel(self.tx_job)
            self.tx_job = None
        self._macawi_write_head()

    def _macawi_write_head(self):
        self.tx_job = None
        if not self.connected or self.req_wait_id is not None or not self.req_queue:
            return
        payload, rpm = self.req_queue.pop(0)
        if (payload[0] & 0x80) == 0:
            self.req_tries = 0
        self.req_payload = payload
        self.req_wait_id = payload[0] & 0x1F
        if not self._send(panoramix_frame(payload)):
            self.req_wait_id = None
            self.req_payload = None
            return
        shown = bytes([payload[0] & 0x7F]) + payload[1:]
        if shown[:1] != b"E":
            note = ""
            if shown[:1] == b"R" and len(shown) >= 7:
                try:
                    note = "  %d rpm" % int(shown[1:7], 16)
                except ValueError:
                    note = ""
            self._log("TX  " + shown.decode("ascii", "replace") + note)
        if rpm is not None:
            self._arm_response(rpm)
        self.req_wait_job = self.root.after(200, self._macawi_timeout)

    def _ensure_speed_tag(self):
        now = time.monotonic()
        if now < self.speed_tag_next:
            return
        def letter(item):
            return item[0][0] & 0x7F
        if any(letter(item) in (ord("S"), ord("T")) for item in self.req_queue):
            return
        if self.req_payload is not None and (self.req_payload[0] & 0x7F) in (ord("S"), ord("T")):
            return
        self.speed_tag_next = now + 1.0
        self._macawi_enqueue(b"T=")

    def _macawi_timeout(self):
        self.req_wait_job = None
        if not self.connected or self.req_payload is None:
            return
        payload = self.req_payload
        tries = self.req_tries
        self.req_wait_id = None
        self.req_payload = None
        newer = any((item[0][0] & 0x7F) == (payload[0] & 0x7F) for item in self.req_queue)
        if newer and (payload[0] & 0x7F) in (ord("C"), ord("R")):
            # A newer speed or input choice is waiting. Do not repeat the old one.
            self.req_tries = 0
            self._macawi_schedule()
            return
        if tries < 2:
            retry = bytes([payload[0] | 0x80]) + payload[1:]
            self.req_tries = tries + 1
            self.req_queue.insert(0, (retry, None))
            self._macawi_schedule()
            return
        self.req_tries = 0
        letter = chr(payload[0] & 0x7F)
        if bytes([payload[0] & 0x7F]) + payload[1:] == MACAWI_FAST_STATUS:
            self._macawi_fast_refused("no reply")
        self.link_note = "no reply %s" % letter
        self._log("no reply " + letter)
        self._set_status("Macawi  no " + letter)
        if letter == "C" and not any((item[0][0] & 0x7F) == ord("C") for item in self.req_queue):
            # The change did not happen. Show the input the driver last reported.
            if self.macawi_active is not None:
                self.macawi_source.set(MACAWI_SOURCE_NAME[self.macawi_active])
            self._show_macawi_source("No reply to the input change")
        self._macawi_schedule()

    def _macawi_response(self, payload):
        _retransmit, kind, msg_id = panoramix_fields(payload[0])
        if kind != 3:
            return False
        if self.req_wait_id is None or msg_id != self.req_wait_id:
            return False
        if self.req_wait_job is not None:
            self.root.after_cancel(self.req_wait_job)
            self.req_wait_job = None
        asked = self.req_payload or b" "
        asked = bytes([asked[0] & 0x7F]) + asked[1:]
        self.req_wait_id = None
        self.req_payload = None
        letter = chr(payload[0] & 0x7F)
        code = panoramix_error(payload)
        if letter == "s":
            # On an error the driver may still have taken a part of it (section 6.13.2).
            self.macawi_status = asked
            if code != 0 and asked == MACAWI_FAST_STATUS:
                self._macawi_fast_refused(MACAWI_ERR.get(code, "error"))
        if letter == "t" and payload[1:2] == b"!":
            try:
                self.temp_c = hex_signed(payload[2:4], 8) + 50.0
            except ValueError:
                pass
            self._macawi_schedule()
            return True
        if letter == "e":
            self.link_ok = True
            self.link_note = "link"
        elif letter == "c" and len(payload) >= 4 and code == 0:
            mode = chr(payload[3])
            if mode in MACAWI_SOURCE_NAME:
                self._macawi_source_reply(mode)
                if self.uart_mode:
                    self.req_queue.insert(0, (b"ZA", None))
                    self._keep_alive()
        elif letter == "z" and len(payload) >= 4 and code == 0:
            self.link_note = "state %s" % chr(payload[3])
        elif letter == "t" and len(payload) >= 8 and payload[1:2] == b"=":
            try:
                self.rpm = hex_signed(payload[2:8], 24)
                self.have_speed = True
            except ValueError:
                self._log("RX  bad speed " + payload.decode("ascii", "replace"))
            else:
                self._log("speed %d" % self.rpm)
                self._note_response(self._host_ms(), self.rpm)
                self._push_point(self._host_ms(), self.rpm)
                self.rpm_lbl.configure(text="%d rpm" % self.rpm)
                self._refresh()
        elif letter == "s" and code == 0:
            self.link_note = "status ok"
            self.macawi_tags_ok = True
        elif letter == "r" and code == 0:
            self.link_note = "rpm ok"
        elif code not in (None, 0):
            mode = chr(payload[3]) if letter == "c" and len(payload) >= 4 else ""
            if mode in MACAWI_SOURCE_NAME:
                # Section 6.10.2: on an error the driver names the input it chose.
                self._macawi_source_reply(mode)
                if self.uart_mode:
                    self._keep_alive()
            elif letter in ("r", "z") and code == 0x01:
                # EPERM: the driver is not on UART, for example after a power cycle.
                self._macawi_source_reply("A")
            self.link_note = "%s %s" % (letter, MACAWI_ERR.get(code, "%02X" % code))
            self._set_status("Macawi  " + self.link_note)
        if letter != "e":
            self._log("RX  " + payload.decode("ascii", "replace") + "  " + self.link_note)
        self._macawi_schedule()
        return True

    def _keep_alive(self):
        if self.keep_job is not None:
            self.root.after_cancel(self.keep_job)
        self.keep_job = self.root.after(MACAWI_KEEP_MS, self._keep_tick)

    def _keep_tick(self):
        self.keep_job = None
        if not self.connected or not self.macawi_run:
            return
        echo_id = ord("E") & 0x1F
        echo_waiting = self.req_wait_id == echo_id or any((item[0][0] & 0x7F) == ord("E") for item in self.req_queue)
        user_waiting = any((item[0][0] & 0x7F) != ord("E") for item in self.req_queue)
        if not echo_waiting and not user_waiting:
            self._macawi_enqueue(b"E")
        self.keep_job = self.root.after(MACAWI_KEEP_MS, self._keep_tick)

    def _host_ms(self):
        if self.origin is None:
            self.origin = time.monotonic()
        return int((time.monotonic() - self.origin) * 1000.0)

    def _arm_response(self, rpm):
        self.resp_cmd = rpm
        if not self._st():
            # Called when the speed has gone out. ST reports it from its own link.
            try:
                self._drive_link_share_mod().note_wired(rpm)
            except Exception:
                pass
        now = self._host_ms()
        if self._st():
            self.time_ms = now
            self.resp_t0 = None
        elif self._macawi() or self._tis310():
            self.time_ms = now
            self.resp_t0 = now
        else:
            self.resp_t0 = None
        self.resp_rpm0 = self.rpm
        self.resp_t1 = None
        self.resp_rpm1 = None
        self.resp_delta = None
        self.resp_ms = None
        self.resp_wait = True
        self.resp_seen_reset = False
        self.resp_base = None
        if self._st():
            self.resp_lbl.configure(text="Response  waiting for target", fg="#111827")
        else:
            self.resp_lbl.configure(text="Response  timing", fg="#111827")
        if self.history and "t_end" not in self.history[-1]:
            self.history[-1]["t_end"] = self.time_ms

    def _note_response(self, time_ms, rpm):
        if not self.resp_wait or self.resp_cmd is None:
            return
        if self.resp_t0 is None:
            self.resp_t0 = time_ms
            self.resp_rpm0 = rpm
            return
        if time_ms < self.resp_t0:
            return
        falling = self.resp_cmd < self.resp_rpm0
        if response_hit(self.resp_cmd, rpm, falling):
            self.resp_t1 = time_ms
            self.resp_rpm1 = rpm
            self.resp_ms = time_ms - self.resp_t0
            start = self.rpm if self.resp_rpm0 is None else self.resp_rpm0
            self.resp_delta = rpm - start
            self.resp_wait = False
            self._show_response()

    def _show_response(self):
        if self.resp_ms is None or self.resp_delta is None:
            return
        kind = "Fall" if (self.resp_rpm0 is not None and self.resp_cmd < self.resp_rpm0) else "Rise"
        self.resp_lbl.configure(
            text="%s  %d ms    Δ %+d rpm" % (kind, self.resp_ms, self.resp_delta),
            fg="#c2410c")
        if self._remember_step():
            self._update_metrics()

    def _send(self, frame, flush=True):
        if self.port is None:
            self.status_lbl.configure(text="Connect the COM port first")
            return False
        try:
            self.port.write(frame)
            if flush:
                self.port.flush()
        except Exception as exc:
            self.status_lbl.configure(text=str(exc))
            self._close()
            return False
        return True

    def _poll(self):
        self.job = None
        if not self.connected or self.port is None:
            return
        try:
            self._drain_studio_drive_writes()
            if self.link_kind == "Macawi":
                self._macawi_fast_update()
            if self.macawi_fast is not None:
                data = self.macawi_fast.take()
            else:
                waiting = self.port.in_waiting
                data = self.port.read(waiting) if waiting else b""
            if data:
                try:
                    if self._macawi():
                        self._feed_macawi(data)
                    elif self._tis310():
                        self._feed_310(data)
                    else:
                        self._feed(data)
                except Exception as exc:
                    self.status_lbl.configure(text="Graph  %s" % exc)
        except Exception as exc:
            self.status_lbl.configure(text=str(exc))
            self._close()
            return
        self.job = self.root.after(10, self._poll)

    def _rpm_at(self, t_ms):
        found = self.rpm
        for sample_ms, rpm in self.points:
            if sample_ms > t_ms:
                break
            found = rpm
        return found

    def _show_new_cmd(self, value, time_ms):
        """Remember the UART newCommand word. 400 is the duty-change pulse."""
        if value is None:
            return
        if flag_rise(self.new_cmd, value):
            self.new_cmd_seen_ms = time_ms
            self.new_cmd_seen_wall = time.monotonic()
        self.new_cmd = value

    def _paint_new_cmd(self):
        if not hasattr(self, "cmd_lbl"):
            return
        value = self.new_cmd
        recent = (
            self.new_cmd_seen_wall is not None
            and (time.monotonic() - self.new_cmd_seen_wall) < 1.0
        )
        if value == 400 or recent:
            text = "New cmd 400"
            fg = "#c2410c"
        elif value is None:
            text = "New cmd —"
            fg = "#64748b"
        else:
            text = "New cmd %d" % value
            fg = "#64748b"
        self.cmd_lbl.configure(text=text, fg=fg)

    def _sample_target(self, sample):
        """The target line on the rpm graph. Python is the ramp. PWM is the capture."""
        source = self.st_source.get()
        if source == "Python":
            return sample.get("ramp_rpm")
        if source in ("PWM input", "Test duty"):
            return sample.get("si_target_rpm")
        return None

    def _note_target(self, time_ms, rpm, target):
        """Rise and fall start on the sample where the target rpm changes."""
        clock = self.resp_target_clock
        was_done = bool(clock.get("done"))
        started = target_clock_sample(clock, time_ms, rpm, target)
        if started:
            self.resp_cmd = clock["target"]
            self.resp_t0 = clock["t0"]
            self.resp_rpm0 = clock["rpm0"]
            self.resp_t1 = None
            self.resp_rpm1 = None
            self.resp_delta = None
            self.resp_ms = None
            self.resp_wait = True
            kind = "Fall" if self.resp_cmd < rpm else "Rise"
            self.resp_lbl.configure(text="%s  from target" % kind, fg="#111827")
            return
        if not clock.get("done") or was_done:
            return
        self.resp_t1 = clock["t1"]
        self.resp_rpm1 = clock["rpm1"]
        self.resp_ms = clock["ms"]
        self.resp_delta = clock["delta"]
        self.resp_wait = False
        self._show_response()

    def _note_flag(self, time_ms, rpm, new_command):
        """STM FOC only. Rise and fall start when newCommand steps to 400."""
        if new_command is None:
            return
        if not self.resp_wait or self.resp_cmd is None:
            self.resp_flag = new_command
            return
        clock = {
            "flag": self.resp_flag,
            "t0": self.resp_t0,
            "rpm0": self.resp_rpm0,
            "done": False,
        }
        started = flag_clock_sample(clock, time_ms, rpm, self.resp_cmd, new_command)
        self.resp_flag = clock.get("flag")
        if started:
            self.resp_t0 = clock["t0"]
            self.resp_rpm0 = clock["rpm0"]
            kind = "Fall" if self.resp_cmd < rpm else "Rise"
            self.resp_lbl.configure(text="%s  from flag" % kind, fg="#111827")
            return
        if not clock.get("done"):
            return
        self.resp_t1 = clock["t1"]
        self.resp_rpm1 = clock["rpm1"]
        self.resp_ms = clock["ms"]
        self.resp_delta = clock["delta"]
        self.resp_wait = False
        self._show_response()

    def _note_mcu(self, time_ms, rpm, response_ms, reached):
        """TI MCU clock. Rise uses 5 percent, fall uses 15."""
        if not self.resp_wait or self.resp_cmd is None:
            return
        if reached is None:
            if not self.resp_seen_reset:
                self.resp_seen_reset = True
                self.resp_t0 = time_ms
                self.resp_rpm0 = rpm
                return
        elif not self.resp_seen_reset:
            if self.resp_base is None:
                self.resp_base = response_ms
                return
            if reached == 0 or response_ms < self.resp_base:
                self.resp_seen_reset = True
                self.resp_t0 = time_ms
                self.resp_rpm0 = rpm
            else:
                self.resp_base = response_ms
                return
        if self.resp_t0 is None or time_ms < self.resp_t0:
            return
        falling = self.resp_cmd < self.resp_rpm0
        if not response_hit(self.resp_cmd, rpm, falling):
            return
        self.resp_t1 = time_ms
        self.resp_rpm1 = rpm
        self.resp_ms = time_ms - self.resp_t0
        self.resp_delta = rpm - self.resp_rpm0
        self.resp_wait = False
        self._show_response()

    def _feed(self, data):
        self.buf.extend(data)
        got = False
        while self.buf:
            sof = self.buf.find(bytes([BENCH_SOF]))
            if sof < 0:
                self.buf.clear()
                break
            if sof:
                del self.buf[:sof]
            if len(self.buf) < 13:
                break
            parsed = None
            used = 0
            if len(self.buf) >= 16:
                parsed = parse_bench(bytes(self.buf[:16]))
                if parsed is not None:
                    used = 16
            if parsed is None and self.buf[12] == 0x40:
                parsed = parse_bench(bytes(self.buf[:13]))
                if parsed is not None:
                    used = 13
            if parsed is None:
                if len(self.buf) < 16:
                    break
                del self.buf[:1]
                continue
            del self.buf[:used]
            time_ms = parsed["ms"]
            rpm = parsed["rpm"]
            self.time_ms = time_ms
            self.rpm = rpm
            self.temp_c = parsed["temp"]
            self._show_new_cmd(parsed.get("new_command"), time_ms)
            self._note_mcu(time_ms, rpm, parsed["response_ms"], parsed["reached"])
            self._push_point(time_ms, rpm)
            self._publish_uart_share()
            got = True
        if got:
            self._paint_new_cmd()
            self._refresh()
            now = time.monotonic()
            if now >= self.mon_next:
                self.mon_next = now + 0.25
                self.rpm_lbl.configure(text="%d rpm" % self.rpm)
                self.temp_lbl.configure(text="%.1f °C" % self.temp_c)
                self.amp_lbl.configure(text="— A")
                self.time_lbl.configure(text="MCU  %d ms" % self.time_ms)
                self._show_response()

    def _feed_310(self, data):
        self.buf.extend(data)
        got = False
        while self.buf:
            sof = self.buf.find(bytes([STATUS_SOF]))
            if sof < 0:
                self.buf.clear()
                break
            if sof:
                del self.buf[:sof]
            if len(self.buf) < 10:
                break
            parsed = parse_status(bytes(self.buf[:10]))
            if parsed is None:
                del self.buf[:1]
                continue
            del self.buf[:10]
            time_ms = self._host_ms()
            rpm = parsed["rpm"]
            self.time_ms = time_ms
            self.rpm = rpm
            if parsed["slow_id"] == 1:
                self.temp_c = parsed["slow"] / 10.0
            elif parsed["slow_id"] == 2:
                self.fault_310 = parsed["slow"] != 0
            elif parsed["slow_id"] == 3:
                self.duty_310 = parsed["slow"]
            self._note_response(time_ms, rpm)
            self._push_point(time_ms, rpm)
            self._publish_uart_share(faults=1 if self.fault_310 else 0)
            got = True
        if got:
            self._refresh()
            now = time.monotonic()
            if now >= self.mon_next:
                self.mon_next = now + 0.25
                self.rpm_lbl.configure(text="%d rpm" % self.rpm)
                self.temp_lbl.configure(text="%.1f °C" % self.temp_c)
                duty = "—" if self.duty_310 is None else "%d" % self.duty_310
                self.amp_lbl.configure(text="%s  %s" % (duty, "fault" if self.fault_310 else "ok"))
                self.time_lbl.configure(text="PC  %d ms" % self.time_ms)
                self._show_response()

    def _feed_macawi(self, data):
        self.buf.extend(data)
        got = False
        heard = False
        status = None
        while True:
            end = self.buf.find(bytes([MACAWI_ETB]))
            if end < 0:
                if len(self.buf) > 256:
                    self.buf.clear()
                    self._log("frame too long")
                    self._set_status("Macawi  long frame")
                break
            frame = bytes(self.buf[:end])
            del self.buf[:end + 1]
            heard = True
            payload = panoramix_check(frame)
            if payload is None:
                if len(frame) >= 3:
                    self._log("CRC reject")
                    self._set_status("Macawi  CRC")
                continue
            if self.macawi_status == MACAWI_FAST_STATUS and payload and panoramix_fields(payload[0])[1] == 1:
                # Three times more messages than the window needs. It shows the newest.
                status = payload
                continue
            if self._on_macawi(payload):
                got = True
        if status is not None and self._on_macawi(status):
            got = True
        if heard:
            self._macawi_kick()
        if got:
            self._refresh()

    def _on_macawi(self, payload):
        if not payload:
            return False
        _retransmit, kind, _msg_id = panoramix_fields(payload[0])
        if kind == 3:
            self._macawi_response(payload)
            return False
        if kind != 1:
            return False
        tags = parse_panoramix_status(payload)
        if "=" not in tags and "$" not in tags:
            return False
        time_ms = self._host_ms()
        speed_here = "=" in tags
        if speed_here:
            try:
                self.rpm = hex_signed(tags["="], 24)
                self.have_speed = True
            except ValueError:
                speed_here = False
                self._log("RX  bad speed tag")
        elif self.macawi_tags_ok and "$" in tags:
            self._macawi_restarted()
        else:
            self._ensure_speed_tag()
        if "!" in tags:
            try:
                self.temp_c = hex_signed(tags["!"], 8) + 50.0
            except ValueError:
                pass
        if ">" in tags:
            try:
                # Panoramix tag '>' is peak current for the last rotation, in mA.
                self.current_ma = hex_signed(tags[">"], 16)
                self.current_a = self.current_ma / 1000.0
            except ValueError:
                pass
        self.time_ms = time_ms
        if speed_here:
            self._note_response(time_ms, self.rpm)
            self._push_point(time_ms, self.rpm)
            fields = {"current": self.current_a}
            if "#" in tags:
                try:
                    fields["faults"] = int(tags["#"].decode("ascii"), 16)
                except ValueError:
                    pass
            self._publish_uart_share(**fields)
        now = time.monotonic()
        if now >= self.mon_next:
            self.mon_next = now + 0.25
            self.rpm_lbl.configure(text="%d rpm" % self.rpm)
            self.temp_lbl.configure(text="%.1f °C" % self.temp_c)
            self.amp_lbl.configure(text="%.2f A" % self.current_a)
            self.time_lbl.configure(text="PC  %d ms" % self.time_ms)
            state = tags.get("$", b"?").decode("ascii", "replace")
            fault = ""
            if "#" in tags:
                try:
                    fault = macawi_event_text(int(tags["#"].decode("ascii"), 16))
                except ValueError:
                    fault = ""
            self._set_status("Macawi  " + (fault or state))
            key = (state, tags.get("#", b""), tags.get("=", b""), fault)
            if key != getattr(self, "log_key", None):
                self.log_key = key
                self._log("status " + payload.decode("ascii", "replace") + ("  " + fault if fault else ""))
            self._show_response()
        if speed_here and now >= getattr(self, "speed_log_next", 0.0):
            self.speed_log_next = now + 1.0
            self._log("speed %d" % self.rpm)
        return speed_here or "$" in tags or "!" in tags

    def _series(self):
        if self.frozen:
            return self.frozen_points
        return self.points

    def _push_point(self, time_ms, rpm):
        self.points.append((time_ms, rpm))
        if len(self.points) > 12000:
            del self.points[:-11000]

    def _push_flag(self, time_ms, value):
        """Same sample time as rpm. A missing word is not drawn as zero."""
        if value is None:
            return
        self.flag_points.append((time_ms, int(value)))
        if len(self.flag_points) > 12000:
            del self.flag_points[:-11000]

    def _flag_series(self):
        if self.frozen:
            return self.frozen_flag_points
        return self.flag_points

    def _page_hidden(self):
        """Another page is in front, or the window is minimised."""
        return not self.plot.winfo_viewable()

    def _on_page_shown(self, _event=None):
        """Draw what came in while the page was hidden."""
        if self.plot_dirty and self.draw_job is None:
            self.draw_job = self.root.after(1, self._page_shown_draw)

    def _page_shown_draw(self):
        if self.st_board is not None and self.st_prev_t is not None:
            self._show_st_monitors(self.st_prev_t)
        self._flush_draw()

    def _flush_draw(self):
        self.draw_job = None
        if self.frozen or not self.plot_dirty or self._page_hidden():
            return
        self.plot_dirty = False
        self.draw_next = time.monotonic() + 0.04
        self._draw()

    def _refresh(self, force=False):
        """Redraw at most ~25 Hz. Metrics stay on step complete, not every frame."""
        if self.frozen:
            return
        if self._page_hidden():
            self.plot_dirty = True
            return
        now = time.monotonic()
        if force or now >= self.draw_next:
            self.plot_dirty = False
            self.draw_next = now + 0.04
            if self.draw_job is not None:
                self.root.after_cancel(self.draw_job)
                self.draw_job = None
            self._draw()
            return
        self.plot_dirty = True
        if self.draw_job is None:
            delay_ms = max(1, int((self.draw_next - now) * 1000.0))
            self.draw_job = self.root.after(delay_ms, self._flush_draw)

    def _limits(self, traces=None):
        series = self._plot_points(traces)
        if len(series) < 2:
            return None
        amp = self._is_amp_graph()

        def fit(samples):
            if amp:
                return autoscale_amp(samples)
            return autoscale_y(samples)

        if not self.frozen:
            t1 = max(point[0] for point in series)
            t0 = t1 - max(10000.0, self.follow_span)
            samples = [point[1] for point in series if t0 <= point[0] <= t1]
            if len(samples) < 2:
                samples = [series[-2][1], series[-1][1]]
            if (not amp) and self.resp_cmd is not None:
                samples.append(self.resp_cmd)
            if self.y_max is not None and self.y_max > self.y_min:
                y0, y1 = self.y_min, self.y_max
            else:
                y0, y1 = fit(samples)
            return t0, t1, y0, y1
        if self.t_min is None:
            t1 = max(point[0] for point in series)
            t0 = t1 - max(10000.0, self.follow_span)
        else:
            t0 = self.t_min
            t1 = self.t_max
        if t1 <= t0:
            t1 = t0 + 1.0
        if self.y_max is None:
            window = [p[1] for p in series if t0 <= p[0] <= t1] or [series[-1][1]]
            y0, y1 = fit(window)
        else:
            y0 = self.y_min
            y1 = self.y_max
            if y1 <= y0:
                y1 = y0 + 1.0
        return t0, t1, y0, y1

    def _lock_view(self):
        limits = self._limits()
        if limits is None:
            return
        self.t_min, self.t_max, self.y_min, self.y_max = limits

    def _lock_y(self):
        if self.y_max is not None and self.y_max > self.y_min:
            return
        limits = self._limits()
        if limits is None:
            return
        _t0, _t1, y0, y1 = limits
        self.y_min = y0
        self.y_max = y1

    def _scroll_y(self, fraction):
        self._lock_y()
        if self.y_max is None:
            return
        span = self.y_max - self.y_min
        if span <= 0.0:
            return
        self.y_min += span * fraction
        self.y_max += span * fraction
        self._draw()

    def _freeze(self):
        if self.frozen:
            return
        self.was_follow = self.t_min is None
        self.frozen_points = list(self.points)
        self.frozen_flag_points = list(self.flag_points)
        self.frozen_history = [dict(item) for item in self.st_history]
        self._lock_view()
        self.frozen = True
        self.freeze_btn.configure(text="Frozen")

    def _resume(self):
        if not self.frozen:
            self._draw()
            return
        self.frozen = False
        self.freeze_btn.configure(text="Freeze")
        if self.was_follow:
            self.t_min = None
            self.t_max = None
            self.y_min = 0.0
            self.y_max = None
        self._draw()
        self._update_metrics()

    def _zoom(self, factor, axis):
        if axis == "x" and not self.frozen:
            self.follow_span = min(120000.0, max(10000.0, self.follow_span * factor))
            self._draw()
            return
        if self.frozen:
            self._lock_view()
        else:
            self._lock_y()
        if axis == "x":
            if self.t_min is None:
                return
            center = (self.t_min + self.t_max) / 2.0
            self.t_min = center - (center - self.t_min) * factor
            self.t_max = center + (self.t_max - center) * factor
        else:
            if self.y_max is None:
                return
            center = (self.y_min + self.y_max) / 2.0
            self.y_min = center - (center - self.y_min) * factor
            self.y_max = center + (self.y_max - center) * factor
        self._draw()

    def _reset_view(self):
        self.follow_span = 10000.0
        self.t_min = None
        self.t_max = None
        self.y_min = 0.0
        self.y_max = None
        self.was_follow = True
        if self.frozen:
            self.frozen = False
            self.freeze_btn.configure(text="Freeze")
        self._draw()

    def _fit_view(self):
        series = self._plot_points()
        if len(series) < 2:
            return
        if not self.frozen:
            span = series[-1][0] - series[0][0]
            self.follow_span = min(120000.0, max(10000.0, span))
            self.t_min = None
            self.t_max = None
            self.y_max = None
            self._draw()
            return
        ts = [p[0] for p in series]
        rs = [p[1] for p in series]
        pad_t = max(1.0, (max(ts) - min(ts)) * 0.02)
        pad_y = max(1.0, (max(rs) - min(rs)) * 0.05)
        self.t_min = min(ts) - pad_t
        self.t_max = max(ts) + pad_t
        self.y_min = min(rs) - pad_y
        self.y_max = max(rs) + pad_y
        self._draw()

    def _clear_cursors(self):
        self.cursor_a = None
        self.cursor_b = None
        self._show_measure()
        self._draw()

    def _auto_grid(self):
        self.x_major = self.x_minor = self.y_major = self.y_minor = None
        self.gx_major.set("")
        self.gx_minor.set("")
        self.gy_major.set("")
        self.gy_minor.set("")
        self._draw()

    def _unit_to_ms(self, value):
        unit = self.time_unit.get()
        if unit == "us":
            return value / 1000.0
        if unit == "s":
            return value * 1000.0
        return value

    def _apply_grid(self):
        try:
            def step(text, as_ms):
                text = text.strip()
                if not text:
                    return None
                value = float(text)
                if value <= 0:
                    return None
                return self._unit_to_ms(value) if as_ms else value
            self.x_major = step(self.gx_major.get(), True)
            self.x_minor = step(self.gx_minor.get(), True)
            self.y_major = step(self.gy_major.get(), False)
            self.y_minor = step(self.gy_minor.get(), False)
        except ValueError:
            self.status_lbl.configure(text="Grid interval is not a number")
            return
        self._draw()

    def _t_text(self, t_ms):
        unit = self.time_unit.get()
        if unit == "us":
            return "%.0f" % (t_ms * 1000.0)
        if unit == "s":
            return "%.3f" % (t_ms / 1000.0)
        if abs(t_ms) >= 100:
            return "%.0f" % t_ms
        return "%.2f" % t_ms

    def _fmt_dt(self, ms):
        if ms is None:
            return "—"
        if abs(ms) < 1.0:
            return "%.0f µs" % (ms * 1000.0)
        if abs(ms) < 1000.0:
            return "%.3f ms" % ms
        return "%.3f s" % (ms / 1000.0)

    def _px_to_t(self, x):
        left, right, _top, _bottom, t0, t1, _y0, _y1 = self._geom
        if right == left:
            return t0
        return t0 + (x - left) / float(right - left) * (t1 - t0)

    def _px_to_rpm(self, y):
        _left, _right, top, bottom, _t0, _t1, y0, y1 = self._geom
        if bottom == top:
            return y0
        return y1 - (y - top) / float(bottom - top) * (y1 - y0)

    def _show_measure(self, traces=None):
        if traces is None:
            traces = self._plot_traces()
        snap = self.snap_to_sample.get()
        amp = self._is_amp_graph()
        unit = "A" if amp else "rpm"

        def reading(points, t_ms):
            if t_ms is None or not points:
                return None
            return sample_at(points, t_ms, snap)

        def one(tag, t_ms):
            if t_ms is None or not traces:
                return "%s  —" % tag
            first = reading(traces[0][0], t_ms)
            if first is None:
                return "%s  —" % tag
            mark = "~" if first[2] else ""
            if len(traces) == 1:
                return "%s  %s%s  %s%s %s" % (
                    tag, mark, self._t_text(first[0]), mark, self._y_text(first[1]), unit)
            parts = ["%s  %s%s" % (tag, mark, self._t_text(first[0]))]
            for points, _color, name in traces:
                got = reading(points, t_ms)
                if got is None:
                    continue
                parts.append("%s %s%s" % (name, "~" if got[2] else "", self._y_text(got[1])))
            return "  ".join(parts)

        left = reading(traces[0][0], self.cursor_a) if traces else None
        right = reading(traces[0][0], self.cursor_b) if traces else None
        if left and right:
            bits = []
            for points, _color, name in traces:
                start = reading(points, self.cursor_a)
                end = reading(points, self.cursor_b)
                if start is None or end is None:
                    continue
                label = ("ΔA" if amp else "Δrpm") if len(traces) == 1 else ("Δ" + name)
                bits.append("%s  %s" % (label, self._y_text(abs(end[1] - start[1]))))
            delta = "    Δt  %s    %s" % (self._fmt_dt(abs(right[0] - left[0])), "  ".join(bits))
        else:
            delta = "    Δt  —    ΔA  —" if amp else "    Δt  —    Δrpm  —"
        mode = "snap" if snap else "free"
        self.cursor_lbl.configure(text="%s    %s%s    %s" % (
            one("A", self.cursor_a), one("B", self.cursor_b), delta, mode))

    def _redraw_measure(self):
        if self.snap_to_sample.get():
            series = self._cursor_points()
            for name in ("cursor_a", "cursor_b"):
                t_ms = getattr(self, name)
                if t_ms is None:
                    continue
                got = sample_at(series, t_ms, True)
                if got is not None:
                    setattr(self, name, got[0])
        self._show_measure()
        self._draw()

    def _on_press(self, event):
        if self._geom is None:
            return
        t_ms = self._px_to_t(event.x)
        left, right, top, bottom, t0, t1, _y0, _y1 = self._geom
        span = max(t1 - t0, 1.0)
        tol = 8.0 / max(right - left, 1) * span
        self._drag = None
        if self.cursor_a is not None and abs(t_ms - self.cursor_a) <= tol:
            self._drag = "a"
        elif self.cursor_b is not None and abs(t_ms - self.cursor_b) <= tol:
            self._drag = "b"
        elif self.cursor_a is None:
            self.cursor_a = t_ms
        elif self.cursor_b is None:
            self.cursor_b = t_ms
        else:
            if not self.frozen:
                return
            self._drag = "pan"
            self._pan_x = event.x
            self._pan_y = event.y
            self._lock_view()
        self._redraw_measure()

    def _on_drag(self, event):
        if self._geom is None or self._drag is None:
            return
        if self._drag in ("a", "b"):
            t_ms = self._px_to_t(event.x)
            if self.snap_to_sample.get():
                got = sample_at(self._cursor_points(), t_ms, True)
                if got is not None:
                    t_ms = got[0]
            if self._drag == "a":
                self.cursor_a = t_ms
            else:
                self.cursor_b = t_ms
            self._show_measure()
            self._draw()
            return
        if self._drag != "pan":
            return
        left, right, top, bottom, t0, t1, y0, y1 = self._geom
        if right == left or bottom == top:
            return
        dt = -(event.x - self._pan_x) / float(right - left) * (t1 - t0)
        dy = (event.y - self._pan_y) / float(bottom - top) * (y1 - y0)
        self.t_min = t0 + dt
        self.t_max = t1 + dt
        self.y_min = y0 + dy
        self.y_max = y1 + dy
        self._pan_x = event.x
        self._pan_y = event.y
        self._draw()

    def _on_release(self, _event):
        self._drag = None

    def _on_right_press(self, event):
        self._right_pan = True
        self._pan_x = event.x
        self._pan_y = event.y
        self._lock_y()
        if self.frozen:
            self._lock_view()

    def _on_right_drag(self, event):
        if not getattr(self, "_right_pan", False) or self._geom is None or self.y_max is None:
            return
        left, right, top, bottom, t0, t1, y0, y1 = self._geom
        if bottom == top:
            return
        dy = (event.y - self._pan_y) / float(bottom - top) * (y1 - y0)
        self.y_min = y0 + dy
        self.y_max = y1 + dy
        self._pan_y = event.y
        if self.frozen and self.t_min is not None and right != left:
            dt = -(event.x - self._pan_x) / float(right - left) * (t1 - t0)
            self.t_min = t0 + dt
            self.t_max = t1 + dt
            self._pan_x = event.x
        self._draw()

    def _on_right_release(self, _event):
        self._right_pan = False

    def _on_wheel(self, event):
        if self._geom is None:
            return
        shift = bool(event.state & 0x0001)
        ctrl = bool(event.state & 0x0004)
        on_yaxis = event.x < self._geom[0]
        if ctrl or on_yaxis:
            self._scroll_y(-0.15 if event.delta > 0 else 0.15)
            return
        if shift:
            factor = 0.8 if event.delta > 0 else 1.25
            if self.frozen:
                self._lock_view()
            else:
                self._lock_y()
            if self.y_max is None:
                return
            rpm = self._px_to_rpm(event.y)
            self.y_min = rpm - (rpm - self.y_min) * factor
            self.y_max = rpm + (self.y_max - rpm) * factor
            self._draw()
            return
        if not self.frozen:
            factor = 0.8 if event.delta > 0 else 1.25
            self.follow_span = min(120000.0, max(10000.0, self.follow_span * factor))
            self._draw()
            return
        self._lock_view()
        factor = 0.8 if event.delta > 0 else 1.25
        t_ms = self._px_to_t(event.x)
        self.t_min = t_ms - (t_ms - self.t_min) * factor
        self.t_max = t_ms + (self.t_max - t_ms) * factor
        self._draw()

    def _remember_step(self):
        if self.resp_t0 is None or self.resp_ms is None or self.resp_cmd is None:
            return False
        key = (self.resp_t0, self.resp_cmd, self.resp_ms)
        if self.history and self.history[-1].get("key") == key:
            return False
        self.history.append({
            "key": key,
            "t0": self.resp_t0,
            "t1": self.resp_t1,
            "cmd": self.resp_cmd,
            "rpm0": self.resp_rpm0,
            "rpm1": self.resp_rpm1,
            "response_ms": self.resp_ms,
            "delta_rpm": self.resp_delta,
        })
        return True

    def _update_metrics(self):
        if not self.history:
            return
        last = self.history[-1]
        stats = characterize(
            self.points, last["t0"], last["cmd"], last["rpm0"], last.get("t_end"))
        last["metrics"] = stats
        if stats.get("status") != "ok":
            self.metric_lbl.configure(text=stats.get("status", ""))
            return
        rise = stats["rise_10_90_ms"]
        settle = stats["settling_ms"]
        rise_s = "—" if rise is None else "%.1f ms" % rise
        settle_s = "—" if settle is None else "%.0f ms" % settle
        self.metric_lbl.configure(
            text="10–90  %s    overshoot  %.1f%%    settle  %s    steps  %d" % (
                rise_s, stats["overshoot_pct"], settle_s, len(self.history)))

    def _snap_memory(self):
        root = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
        folder = os.path.join(root, "MTB100")
        os.makedirs(folder, exist_ok=True)
        return os.path.join(folder, "snapshot_dir.txt")

    def _load_snap_dir(self):
        try:
            with open(self._snap_memory(), encoding="utf-8") as handle:
                folder = handle.read().strip()
        except OSError:
            return None
        if folder and os.path.isdir(folder):
            return folder
        return None

    def _choose_folder(self):
        dest = filedialog.askdirectory(
            title="Snapshot folder", initialdir=self.snap_dir or os.getcwd())
        if not dest:
            return None
        self.snap_dir = dest
        with open(self._snap_memory(), "w", encoding="utf-8") as handle:
            handle.write(dest)
        return dest

    def _capture(self):
        if self.snap_edge_wait is not None:
            self.status_lbl.configure(text="Still reading the edge log")
            return
        dest = self.snap_dir if self.snap_dir and os.path.isdir(self.snap_dir) else None
        if dest is None:
            dest = self._choose_folder()
            if not dest:
                return
        if not self.snap_logging:
            self.snap_rows = []
            self.snap_logging = True
            if self.st_board is not None:
                self.st_board.send(("edge_clear",))
            self.snap_btn.configure(text="Logging", bg="#fde68a")
            self.status_lbl.configure(text="Logging. Click Snapshot again to save.")
            return
        self.snap_logging = False
        self.snap_btn.configure(text="Snapshot", bg="#e4e4e7")
        rows = self.snap_rows
        self.snap_rows = []
        if not rows:
            self.status_lbl.configure(text="Log is empty")
            return
        folder = self._write_snapshot(dest, rows)
        if folder is None:
            self.status_lbl.configure(text="Snapshot could not see the window")
            return
        token = object()
        self.snap_edge_wait = (folder, len(rows), token)
        if self.st_board is None or not self.connected:
            self._finish_capture({"error": "board not connected"})
            return
        self.status_lbl.configure(text="Log saved. Reading the edge log")
        self.st_board.send(("edge_read",))
        self.root.after(8000, lambda: self._edge_timeout(token))

    def _edge_timeout(self, token):
        if self.snap_edge_wait is not None and self.snap_edge_wait[2] is token:
            self._finish_capture({"error": "no edge log within 8 s"})

    def _finish_capture(self, log):
        """Add the edge log to the folder that _write_snapshot already saved."""
        if self.snap_edge_wait is None:
            return
        folder, count, _token = self.snap_edge_wait
        self.snap_edge_wait = None
        note = log.get("error")
        try:
            path = os.path.join(folder, "snapshot_metadata.json")
            with open(path, "r", encoding="utf-8") as handle:
                meta = json.load(handle)
            if note is None:
                meta["edge_log"] = dict(log["info"], captures=[
                    {k: v for k, v in slot.items() if k != "rows"} for slot in log["slots"]])
                link = self._ensure_st()[0]
                with open(os.path.join(folder, "hall_edge_log.csv"), "w", encoding="utf-8") as handle:
                    for line in link.edge_csv_lines(log):
                        handle.write(line + "\n")
                note = "%d edge captures, %d speed jumps, firmware %s" % (
                    len(log["slots"]), log["info"]["speed_jumps"], log["info"]["firmware_version"])
            else:
                meta["edge_log"] = {"error": note}
                note = "Edge log: " + note
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(meta, handle, indent=2)
        except (OSError, ValueError, KeyError, ImportError) as exc:
            note = "Edge log not saved: %s" % exc
        self.status_lbl.configure(text="Log saved, %d rows" % count)
        messagebox.showinfo("Snapshot", "Log saved.\n%d rows\n%s\n%s" % (count, note, folder))

    def _write_snapshot(self, dest, log_rows=None):
        self._draw()
        self.root.update_idletasks()
        self.root.update()
        series = self._series()
        limits = self._limits()
        if limits is None:
            t0 = t1 = y0 = y1 = None
            visible = []
        else:
            t0, t1, y0, y1 = limits
            visible = [p for p in series if t0 <= p[0] <= t1]
        image = self._grab_page()
        if log_rows is None and image is None and len(visible) < 2:
            return None
        rpm_name = int(self.resp_cmd if self.resp_cmd else self.rpm)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        st_snap = log_rows is not None or (
            bool(self.st_history) and (self.link_kind == "ST" or self.protocol.get() == "ST Hall FOC"))
        prefix = "ST_FOC_Snapshot" if st_snap else "FOC_Snapshot"
        base = "%s_%dRPM_%s" % (prefix, rpm_name, stamp)
        folder = os.path.join(dest, base)
        suffix = 2
        while os.path.exists(folder):
            folder = os.path.join(dest, "%s_%d" % (base, suffix))
            suffix += 1
        os.makedirs(folder)
        with open(os.path.join(folder, "measurement_data.csv"), "w", encoding="utf-8") as handle:
            if st_snap:
                handle.write(
                    "time_ms,rpm,id_a,iq_a,ia_a,ib_a,ic_a,fault,"
                    "fall_target_rpm,fall_i_cmd_ma,fall_v_mv,fall_shunt_ma,"
                    "fall_chart,fall_brake,fall_allow,fall_on,fall_hold,fall_pulse,"
                    "fall_speed_rpm,fall_ref_rpm,fall_chart_target_rpm,"
                    "fall_chart_mv,fall_bemf_mv,fall_floor_mv,fall_ceil_mv,fall_vbus_mv,"
                    "fall_duty,fall_p_mv,fall_i_out_mv,"
                    "fall_want_rev,fall_at_short,fall_sync,fall_rise,fall_pair,"
                    "fall_blank,fall_hall,fall_step,"
                    "speed_ref_rpm,mcu_ms,mc_state\n"
                )
                for sample in (log_rows if log_rows is not None else self.st_history):
                    if log_rows is None and t0 is not None and not (t0 <= sample["time_ms"] <= t1):
                        continue
                    handle.write(
                        "%.3f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,\"%s\",%s,%s\n" % (
                            sample["time_ms"], sample["rpm"], sample["id"], sample["iq"],
                            sample["ia"], sample["ib"], sample["ic"],
                            sample.get("fault", "").replace('"', '""'),
                            _fall_csv(sample),
                            ",".join(
                                "" if sample.get(key) is None else str(int(sample[key]))
                                for key in ("speed_ref", "mcu_ms", "mc_state")),
                        )
                    )
            else:
                handle.write("time_ms,rpm\n")
                for t_ms, rpm in visible:
                    handle.write("%.3f,%d\n" % (t_ms, rpm))
        snap = self.snap_to_sample.get()
        a = sample_at(series, self.cursor_a, snap) if self.cursor_a is not None else None
        b = sample_at(series, self.cursor_b, snap) if self.cursor_b is not None else None
        meta = {
            "captured": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "screen_capture": image is not None,
            "commanded_rpm": self.resp_cmd,
            "measured_rpm": self.rpm,
            "response_ms": self.resp_ms,
            "response_delta_rpm": self.resp_delta,
            "response_label": self.resp_lbl.cget("text"),
            "cursor_label": self.cursor_lbl.cget("text"),
            "metric_label": self.metric_lbl.cget("text"),
            "rpm_label": self.rpm_lbl.cget("text"),
            "time_label": self.time_lbl.cget("text"),
            "cursor_a_ms": None if a is None else a[0],
            "cursor_a_rpm": None if a is None else a[1],
            "cursor_a_interpolated": None if a is None else a[2],
            "cursor_b_ms": None if b is None else b[0],
            "cursor_b_rpm": None if b is None else b[1],
            "cursor_b_interpolated": None if b is None else b[2],
            "delta_time_ms": None if a is None or b is None else abs(b[0] - a[0]),
            "delta_rpm": None if a is None or b is None else abs(b[1] - a[1]),
            "time_range_ms": None if t0 is None else [t0, t1],
            "rpm_range": None if y0 is None else [y0, y1],
            "time_unit": self.time_unit.get(),
            "measurement_mode": "snap" if snap else "free",
            "frozen": self.frozen,
            "port": self.port_var.get() or None,
            "driver": self.protocol.get(),
            "firmware_version": (self.st_board_info or {}).get("firmware_version"),
            "firmware_build": (self.st_board_info or {}).get("firmware_build"),
            "fault_record": self.st_fault_record,
            "driving_mode": self._real_mode_name(),
            "driving_mode_read_from_board": self._st() and self.st_active_mode is not None,
            "graph": self.graph_var.get(),
            "y_unit": "A" if self._is_amp_graph() else "rpm",
            "driving_mode_code": (
                None if self._macawi() else self.st_active_mode if self._st() else self._mode_code()),
            "speed_source": MACAWI_SOURCE_NAME.get(self.macawi_active) if self._macawi() else None,
            "monitor_300ms": self._st_monitor_block(),
            "performance": None if self.st_run is None else self.st_run.current(time.monotonic()),
            "setpoints": {
                "speed_ref_rpm": self.st_sent_speed,
                "ramp_target_rpm": self.st_sent_ramp,
                "ramp_duration_ms": self.st_sent_ramp_ms,
                "mode": self._real_mode_name(),
            },
            "x_major_ms": self.x_major,
            "x_minor_ms": self.x_minor,
            "y_major_rpm": self.y_major,
            "y_minor_rpm": self.y_minor,
            "steps": [
                {k: v for k, v in item.items() if k != "key"}
                for item in self.history
            ],
        }
        with open(os.path.join(folder, "snapshot_metadata.json"), "w", encoding="utf-8") as handle:
            json.dump(meta, handle, indent=2)
        path = os.path.join(folder, "graph_snapshot.png")
        if image is not None:
            image.save(path)
        else:
            self._write_png(path, visible, t0, t1, y0, y1, a, b)
        return folder

    def _grab_page(self):
        """Pixels of the Drive Link page, including the current zoom and grid."""
        try:
            from PIL import ImageGrab
        except ImportError:
            return None
        page = self.page
        self.root.lift()
        page.update_idletasks()
        self.root.update()
        if not page.winfo_viewable():
            return None
        x = page.winfo_rootx()
        y = page.winfo_rooty()
        w = page.winfo_width()
        h = page.winfo_height()
        if w < 40 or h < 40:
            return None
        image = ImageGrab.grab(bbox=(x, y, x + w, y + h))
        if image.size[0] < 40 or image.size[1] < 40:
            return None
        return image

    def _write_png(self, path, visible, t0, t1, y0, y1, a, b):
        try:
            from PIL import Image, ImageDraw
        except ImportError:
            return
        width, height = 1200, 700
        image = Image.new("RGB", (width, height), "white")
        draw = ImageDraw.Draw(image)
        left, right, top, bottom = 80, width - 30, 40, height - 50
        draw.rectangle((left, top, right, bottom), outline="#d4d4d8")
        span_t = max(t1 - t0, 1.0)
        span_y = max(y1 - y0, 1.0)

        def xy(t_ms, rpm):
            x = left + (right - left) * ((t_ms - t0) / span_t)
            y = bottom - (bottom - top) * ((rpm - y0) / span_y)
            return x, y

        amp = self._is_amp_graph()
        traces = self._plot_traces() or [([point for point in visible], "#2563eb", "rpm")]
        for points, color, _name in traces:
            window = [point for point in points if t0 <= point[0] <= t1]
            if len(window) >= 2:
                draw.line([xy(t_ms, value) for t_ms, value in window], fill=color, width=2)
        for reading, color, tag in ((a, "#1d4ed8", "A"), (b, "#15803d", "B")):
            if reading is None:
                continue
            x, _y = xy(reading[0], y0)
            draw.line((x, top, x, bottom), fill=color, width=2)
            draw.text((x + 4, top + 4), "%s  %s" % (tag, self._t_text(reading[0])), fill=color)
        if a is not None and b is not None:
            draw.text((left, 12), "Δt %s    %s %s" % (
                self._fmt_dt(abs(b[0] - a[0])),
                "ΔA" if amp else "Δrpm",
                self._y_text(abs(b[1] - a[1]))), fill="#111827")
        draw.text((left, height - 36), "time %s" % self.time_unit.get(), fill="#111827")
        draw.text((8, top), "A" if amp else "rpm", fill="#111827")
        image.save(path)

    def _on_plot_resize(self, event):
        if event.width < 40 or event.height < 40:
            return
        self._draw(event.width, event.height)

    def _strokes(self, start, stop, step):
        if step is None or step <= 0:
            return
        k = math.floor(start / step) * step
        if k < start - step * 1e-6:
            k += step
        guard = 0
        while k <= stop + step * 1e-6 and guard < 500:
            yield k
            k += step
            guard += 1

    def _draw(self, w=None, h=None):
        c = self.plot
        if w is None:
            w = c.winfo_width()
        if h is None:
            h = c.winfo_height()
        if w < 40 or h < 40:
            return
        c.delete("all")
        left, right, top, bottom = 78, w - 16, 28, h - 52
        unit = {"us": "µs", "s": "s"}.get(self.time_unit.get(), "ms")
        amp = self._is_amp_graph()
        c.create_text(16, (top + bottom) / 2, text=("Y   A" if amp else "Y   rpm"), angle=90,
                      fill="#111", font=("Segoe UI", 12, "bold"))
        c.create_text((left + right) / 2, h - 8, anchor="s", fill="#111",
                      font=("Segoe UI", 12, "bold"), text="X   time, %s" % unit)
        c.create_rectangle(left, top, right, bottom, outline="#e4e4e7")
        traces = self._plot_traces()
        if amp:
            waiting = "Waiting for current samples"
        elif self._macawi():
            waiting = "Waiting for a Panoramix status frame"
        else:
            waiting = "Waiting for rpm from the driver"
        limits = self._limits(traces)
        if limits is None:
            self._geom = None
            c.create_text((left + right) / 2, (top + bottom) / 2, fill="#71717a", font=("Segoe UI", 13),
                          text=waiting)
            return
        t0, t1, y0, y1 = limits
        self._geom = (left, right, top, bottom, t0, t1, y0, y1)
        span_t = t1 - t0
        span_y = y1 - y0

        def xy(t_ms, rpm):
            x = left + (right - left) * ((t_ms - t0) / span_t)
            y = bottom - (bottom - top) * ((rpm - y0) / span_y)
            return x, y

        x_major = self.x_major if self.x_major else self._grid_step(span_t, 10)
        y_major = self.y_major if self.y_major else (self._amp_step(span_y, 6) if amp else self._grid_step(span_y, 6))
        x_minor = self.x_minor if self.x_minor else x_major / 5.0
        y_minor = self.y_minor if self.y_minor else y_major / 5.0
        for t_line in self._strokes(t0, t1, x_minor):
            x, _y = xy(t_line, y0)
            c.create_line(x, top, x, bottom, fill="#f4f4f5")
        for rpm_line in self._strokes(y0, y1, y_minor):
            _x, y = xy(t0, rpm_line)
            c.create_line(left, y, right, y, fill="#f4f4f5")
        for t_line in self._strokes(t0, t1, x_major):
            x, _y = xy(t_line, y0)
            c.create_line(x, top, x, bottom, fill="#e4e4e7")
            c.create_text(x, bottom + 14, anchor="n", fill="#3f3f46", font=("Segoe UI", 9),
                          text=self._t_text(t_line))
        for rpm_line in self._strokes(y0, y1, y_major):
            _x, y = xy(t0, rpm_line)
            c.create_line(left, y, right, y, fill="#d4d4d8")
            c.create_text(left - 8, y, anchor="e", fill="#3f3f46", font=("Segoe UI", 9),
                          text=self._y_text(rpm_line))
        c.create_rectangle(left, top, right, bottom, outline="#d4d4d8")
        if amp and y0 < 0.0 < y1:
            _x, y_zero = xy(t0, 0.0)
            c.create_line(left, y_zero, right, y_zero, fill="#a1a1aa")
        legend_x = left + 10
        for points, color, name in traces:
            window = [p for p in points if t0 <= p[0] <= t1]
            if len(traces) > 1:
                c.create_text(legend_x, top + 14, anchor="w", fill=color,
                              font=("Segoe UI", 9, "bold"), text=name)
                legend_x += 42
            if len(window) < 2:
                continue
            stride = max(1, len(window) // 2000)
            drawn = window[::stride]
            if drawn[-1] is not window[-1]:
                drawn.append(window[-1])
            pts = []
            for t_ms, value in drawn:
                x, y = xy(t_ms, value)
                pts.extend((x, y))
            c.create_line(*pts, fill=color, width=2)
            if (not amp) and name == "rpm":
                self._draw_response(c, xy, window, t0, left, top, right, bottom)
        for t_ms, color, tag in ((self.cursor_a, "#1d4ed8", "A"), (self.cursor_b, "#15803d", "B")):
            if t_ms is None:
                continue
            if t_ms < t0 or t_ms > t1:
                at_left = t_ms < t0
                x = left + 8 if at_left else right - 8
                anchor = "sw" if at_left else "se"
                y = bottom - (22 if tag == "B" else 6)
                c.create_text(x, y, anchor=anchor, fill=color, font=("Segoe UI", 9, "bold"),
                              text=("%s  earlier page" % tag) if at_left else ("%s  later page" % tag))
                continue
            x, _y = xy(t_ms, y0)
            c.create_line(x, top, x, bottom, fill=color, width=2)
            c.create_text(x + 6, bottom - 16, anchor="sw", fill=color, font=("Segoe UI", 9, "bold"), text=tag)
        self._show_measure(traces)

    def _grid_step(self, span, divisions):
        raw = max(float(span), 1.0) / float(divisions)
        mag = 10 ** math.floor(math.log10(raw))
        step = 10 * mag
        for factor in (1, 2, 5, 10):
            if raw <= factor * mag:
                step = factor * mag
                break
        return max(1, int(step))

    def _pin_response(self, c, left, top, right):
        if self.resp_cmd is None:
            return
        if self.resp_ms is None or self.resp_delta is None:
            line = "Response running    set %d rpm" % self.resp_cmd
        else:
            when = self._t_text(self.resp_t0) if self.resp_t0 is not None else "—"
            line = "Δ %+d rpm    %d ms    set %d rpm at %s" % (
                self.resp_delta, self.resp_ms, self.resp_cmd, when)
        item = c.create_text(left + 14, top + 10, anchor="nw", fill="#c2410c",
                             font=("Segoe UI", 10, "bold"), text=line)
        box = c.bbox(item)
        if box is None:
            return
        x0, y0, x1, y1 = box
        if x1 > right - 8:
            c.coords(item, right - 8, top + 10)
            c.itemconfigure(item, anchor="ne")
            box = c.bbox(item)
            if box is None:
                return
            x0, y0, x1, y1 = box
        plate = c.create_rectangle(x0 - 6, y0 - 4, x1 + 6, y1 + 4, fill="#fff7ed", outline="#fdba74")
        c.tag_raise(item, plate)

    def _draw_flag(self, c, xy, t0, t1, left, top, right, bottom):
        """Flag word on the rpm graph. The edge is the sample that carried it."""
        window = [p for p in self._flag_series() if t0 <= p[0] <= t1]
        if len(window) < 2:
            return
        span = float(bottom - top)
        y_lo = bottom - span * 0.04
        y_hi = bottom - span * 0.22

        def y_of(value):
            if value >= 400:
                return y_hi
            if value <= 0:
                return y_lo
            return y_lo + (y_hi - y_lo) * (float(value) / 400.0)

        if len(window) > 2000:
            stride = max(1, len(window) // 2000)
            drawn = [window[0]]
            prev = window[0][1]
            for index in range(1, len(window) - 1):
                value = window[index][1]
                if value != prev or index % stride == 0:
                    drawn.append(window[index])
                    prev = value
            drawn.append(window[-1])
        else:
            drawn = window
        pts = []
        prev_y = None
        for t_ms, value in drawn:
            x = xy(t_ms, 0)[0]
            y = y_of(value)
            if prev_y is None:
                pts.extend((x, y))
            else:
                pts.extend((x, prev_y, x, y))
            prev_y = y
        if len(pts) < 4:
            return
        c.create_line(*pts, fill="#c2410c", width=2)
        c.create_text(left + 8, y_hi, anchor="sw", fill="#c2410c",
                      font=("Segoe UI", 9, "bold"), text="flag")

    def _draw_response(self, c, xy, window, t0, left, top, right, bottom):
        if self.resp_t0 is None or self.resp_cmd is None:
            return
        end = self.resp_t1 if self.resp_t1 is not None else (self.time_ms if self.resp_wait else None)
        if end is None:
            return
        last = window[-1][0] if window else t0
        if (not window) or end < t0 or self.resp_t0 > last:
            self._pin_response(c, left, top, right)
            return
        color = "#c2410c"
        seg = []
        resp_pts = [p for p in window if self.resp_t0 <= p[0] <= end]
        if len(resp_pts) >= 2:
            stride = max(1, len(resp_pts) // 2000)
            drawn = resp_pts[::stride]
            if drawn[-1] is not resp_pts[-1]:
                drawn.append(resp_pts[-1])
            for t_ms, rpm in drawn:
                x, y = xy(t_ms, rpm)
                seg.extend((x, y))
        if len(seg) >= 4:
            c.create_line(*seg, fill=color, width=3)
        x0 = xy(max(self.resp_t0, t0), 0)[0]
        x1 = xy(min(end, last), 0)[0]
        y_cmd = xy(self.resp_t0, self.resp_cmd)[1]
        c.create_line(x0, y_cmd, x1, y_cmd, fill=color, dash=(3, 2))

        def stamp(t_ms, text, anchor):
            if t_ms < t0 or t_ms > last:
                return
            x = xy(t_ms, 0)[0]
            c.create_line(x, top, x, bottom, fill=color, dash=(4, 3))
            c.create_text(x + (8 if anchor == "nw" else -8), top + 4, anchor=anchor,
                          fill=color, font=("Segoe UI", 9, "bold"), text=text)

        stamp(self.resp_t0, "%d ms\nset %d rpm" % (self.resp_t0, self.resp_cmd), "ne")
        if self.resp_t1 is None or self.resp_rpm1 is None or self.resp_ms is None:
            return
        stamp(self.resp_t1, "%d ms\n%d rpm" % (self.resp_t1, self.resp_rpm1), "nw")
        if self.resp_delta is None:
            return
        mid_t = (max(self.resp_t0, t0) + min(self.resp_t1, last)) / 2.0
        mid_rpm = ((self.resp_rpm0 or 0) + self.resp_rpm1) / 2.0
        x, y = xy(mid_t, mid_rpm)
        y = min(bottom - 24, max(top + 28, y - 18))
        x = min(right - 12, max(left + 12, x))
        c.create_text(x, y, fill=color, font=("Segoe UI", 11, "bold"),
                      text="Δ %+d rpm    %d ms" % (self.resp_delta, self.resp_ms))


def _serial_modules():
    try:
        import serial
        from serial.tools import list_ports
        return serial, list_ports
    except ImportError:
        return None, None


def _check_studio_libs():
    """Load everything Studio needs for the ST-LINK. No probe is opened.

    The built app must have it all. From source it is skipped without pyocd.
    """
    try:
        from pyocd.core.helpers import ConnectHelper
        from pyocd.target import TARGET
        from pyocd.target.pack import pack_target
    except ImportError:
        if getattr(sys, "frozen", False):
            raise
        return
    import capstone
    import cmsis_pack_manager
    import libusb_package

    assert ConnectHelper is not None and capstone.cs_version()[0] >= 4
    cmsis_pack_manager.Cache(True, True)
    assert libusb_package.get_library_path() is not None, "libusb is missing"
    assert libusb_package.get_libusb1_backend() is not None, "libusb does not load"
    assert "cortex_m" in TARGET and "stm32h743xx" in TARGET
    # The step pyocd takes for the STSPIN32G4 when a probe is connected.
    pack_target.ManagedPacks.populate_target("stm32g431cb")


def _check_frames():
    assert command_frame(1, 30000) == bytes.fromhex("2401000075305A40")
    assert command_frame(1, 500) == bytes.fromhex("2401000001F46140")
    assert command_frame(2, 0) == bytes.fromhex("2402000000009740")
    assert mode_frame(1) == bytes.fromhex("240301000000df40")
    assert mode_frame(2) == bytes.fromhex("2403020000004340")
    assert mode_frame(3) == bytes.fromhex("240303000000d840")
    assert rpm_to_dac(100000) == 4096
    assert rpm_to_dac(50000) == 2048
    sample = bytes([0x26, 0, 0, 0, 100, 0, 0, 0x75, 0x30, 0, 250, 0, 40, 1])
    frame = sample + bytes([crc8(sample[1:]), 0x40])
    parsed = parse_bench(frame)
    assert parsed is not None
    assert parsed["ms"] == 100 and parsed["rpm"] == 30000
    assert parsed["new_command"] == 40 and parsed["response_ms"] is None and parsed["reached"] == 1
    assert parse_bench(frame[:-1] + b"\x00") is None
    legacy = bytes([0x26, 0, 0, 0, 50, 0, 0, 0x27, 0x10, 0, 100])
    legacy = legacy + bytes([crc8(legacy[1:]), 0x40])
    old = parse_bench(legacy)
    assert old is not None and old["ms"] == 50 and old["rpm"] == 10000
    assert old["response_ms"] is None and old["reached"] is None
    assert panoramix_frame(b"T!") == bytes.fromhex("5421373517")
    assert panoramix_frame(b"R007530").startswith(b"R007530")
    assert panoramix_check(panoramix_frame(macawi_source_payload("U"))[:-1]) == b"CU"
    assert panoramix_check(panoramix_frame(macawi_source_payload("A"))[:-1]) == b"CA"
    assert macawi_input_volts(0) == 0.0 and macawi_input_volts(150000) == 5.0
    assert abs(macawi_input_volts(30000) - 1.5) < 1e-9
    status = parse_panoramix_status(b"$A!12=00E652>03E8<1770")
    assert hex_signed(status["="], 24) == 58962
    assert hex_signed(status["!"], 8) + 50 == 68
    assert hex_signed(status[">"], 16) == 1000
    assert hex_signed(status["<"], 16) == 6000
    event = parse_panoramix_status(b"$A#0008!EC=000000")
    assert event["#"] == b"0008" and macawi_event_text(int(event["#"], 16)) == "power pin off"
    assert macawi_event_text(0x00100754) == "Hall stuck high, blocked"
    low, high = autoscale_y([38093, 38093])
    assert low < 38093 < high and high - low >= 1000
    low, high = autoscale_y([0, 40000])
    assert low == 0.0 and high > 40000
    wide = parse_panoramix_status(b"$A#00000008!EC=000000")
    assert wide["#"] == b"00000008" and wide["="] == b"000000"
    both = parse_panoramix_status(b"$$A!12=00E652")
    assert hex_signed(both["="], 24) == 58962
    assert hex_signed(both["!"], 8) + 50 == 68
    assert flag_rise(0, 400) and flag_rise(None, 400)
    assert not flag_rise(400, 400) and not flag_rise(0, 0)
    clock = {"flag": 0, "t0": None, "rpm0": None, "done": False}
    assert flag_clock_sample(clock, 1000, 1000, 30000, None) is False
    assert clock["t0"] is None
    assert flag_clock_sample(clock, 1001, 1100, 30000, 40) is False
    assert clock["t0"] is None
    assert flag_clock_sample(clock, 1002, 1200, 30000, 0) is False
    assert flag_clock_sample(clock, 1100, 1500, 30000, 400) is True
    assert clock["t0"] == 1100 and clock["rpm0"] == 1500
    assert flag_clock_sample(clock, 1200, 28000, 30000, 400) is False
    assert clock["done"] is False
    assert flag_clock_sample(clock, 1250, 28600, 30000, 0) is False
    assert clock["done"] is True and clock["ms"] == 150
    assert clock["ms"] != 1250 - 1000
    fall = {"flag": 0, "t0": None, "rpm0": None, "done": False}
    assert flag_clock_sample(fall, 2000, 30000, 10000, 400) is True
    assert flag_clock_sample(fall, 2100, 20000, 10000, 400) is False
    assert flag_clock_sample(fall, 2180, 11500, 10000, 0) is False
    assert fall["done"] is True and fall["ms"] == 180
    step = {"target": None, "t0": None, "done": False}
    assert target_clock_sample(step, 1000, 1000, 0) is False
    assert step["t0"] is None
    assert target_clock_sample(step, 1100, 1500, 30000) is True
    assert step["t0"] == 1100 and step["rpm0"] == 1500
    assert target_clock_sample(step, 1200, 20000, 30000) is False
    assert step["done"] is False
    assert target_clock_sample(step, 1280, 28600, 30000) is False
    assert step["done"] is True and step["ms"] == 180
    assert target_clock_sample(step, 1400, 29000, 30000) is False
    drop = {"target": 30000, "t0": None, "done": False}
    assert target_clock_sample(drop, 2000, 30000, 0) is True
    assert target_clock_sample(drop, 2300, 400, 0) is False
    assert drop["done"] is True and drop["ms"] == 300
    assert response_hit(30000, 28500)
    assert not response_hit(30000, 28499)
    assert response_hit(30000, 31500)
    assert response_hit(10000, 9500)
    assert not response_hit(10000, 9400)
    assert response_hit(30000, 25500, True)
    assert not response_hit(30000, 25499, True)
    assert not response_hit(30000, 25500, False)
    assert panoramix_frame(b"R000000").startswith(b"R000000")
    sample_status = b"$A!12=00E652"
    checked = panoramix_check(panoramix_frame(sample_status)[:-1])
    assert checked == sample_status
    assert panoramix_check(bytes.fromhex("5421373517")[:-1]) == b"T!"
    assert panoramix_check(bytes.fromhex("5421373417")[:-1]) is None
    _re, kind, msg_id = panoramix_fields(ord("$"))
    assert kind == 1
    _re, kind, msg_id = panoramix_fields(ord("R"))
    assert kind == 2 and msg_id == (ord("r") & 0x1F)
    _re, kind, msg_id = panoramix_fields(ord("c"))
    assert kind == 3 and msg_id == (ord("C") & 0x1F)
    assert panoramix_error(b"c00U") == 0
    assert panoramix_error(b"r01") == 0x01
    body = bytes([0x23, 0, 0, 0x75, 0x30, 1, 0, 250])
    status = body + bytes([crc8(body[1:]), 0x40])
    board = parse_status(status)
    assert board is not None and board["rpm"] == 30000 and board["slow_id"] == 1
    assert board["slow"] == 250
    assert parse_status(status[:-1] + b"\x00") is None
    _check_measure()
    _check_310()


class Board310:
    """Same receive and PWM map as V310_Driver_Board_V002 main.c."""

    TICKS = 133
    DUTY_FULL = 4096
    FULL = 100000
    MIN = 500

    def __init__(self):
        self.n = 0
        self.frame = bytearray(8)
        self.ticks = 0
        self.duty = 0

    def pwm(self, rpm):
        if rpm < self.MIN:
            duty = 0
        else:
            if rpm > self.FULL:
                rpm = self.FULL
            duty = (rpm * self.DUTY_FULL) // self.FULL
        self.duty = duty
        self.ticks = (duty * self.TICKS) // self.DUTY_FULL

    def rx(self, data):
        for byte in data:
            if self.n == 0:
                if byte != 0x24:
                    continue
                self.frame[0] = byte
                self.n = 1
                continue
            self.frame[self.n] = byte
            self.n += 1
            if self.n < 8:
                continue
            self.n = 0
            if self.frame[7] != 0x40 or crc8(self.frame[1:6]) != self.frame[6]:
                continue
            if self.frame[1] == 2:
                self.pwm(0)
                continue
            if self.frame[1] != 1:
                continue
            rpm = int.from_bytes(self.frame[2:6], "big")
            self.pwm(rpm)


def _status_frame(rpm, slow_id, slow):
    body = bytearray(7)
    body[0:4] = int(rpm).to_bytes(4, "big")
    body[4] = slow_id & 0xFF
    body[5:7] = int(slow).to_bytes(2, "big", signed=True)
    return bytes([0x23]) + bytes(body) + bytes([crc8(body), 0x40])


def _check_310():
    source = os.path.abspath(os.path.join(
        os.path.dirname(__file__), "..", "..", "V310_Driver_Board_V002", "Src", "main.c"))
    if os.path.isfile(source):
        text = open(source, "r", encoding="utf-8", errors="replace").read()
        start = text.index("soft_crc_array_8_bit[256]")
        table = [int(item, 16) for item in __import__("re").findall(r"0x[0-9A-Fa-f]{2}", text[start:start + 2500])]
        assert table[:256] == list(CRC8)
        assert "huart1.Init.BaudRate = 230400" in text
        assert "USART1_IRQHandler" in text
        assert "DRV_RPM_FULL                  100000u" in text
        assert "DRV_DUTY_FULL                 4096u" in text
    board = Board310()
    board.rx(command_frame(1, 30000))
    assert (board.ticks, board.duty) == (39, 1228)
    board.rx(command_frame(1, 60000))
    assert (board.ticks, board.duty) == (79, 2457)
    board.rx(command_frame(1, 100000))
    assert (board.ticks, board.duty) == (133, 4096)
    board.rx(command_frame(1, 500))
    assert (board.ticks, board.duty) == (0, 20)
    board.rx(command_frame(1, 499))
    assert (board.ticks, board.duty) == (0, 0)
    board.rx(command_frame(1, 30000))
    board.rx(command_frame(2, 0))
    assert (board.ticks, board.duty) == (0, 0)

    held = (board.ticks, board.duty)
    bad = bytearray(command_frame(1, 60000))
    bad[6] ^= 0xFF
    board.rx(bad)
    assert (board.ticks, board.duty) == held
    board.rx(command_frame(1, 0x24000000))
    assert (board.ticks, board.duty) == (133, 4096)

    heard = parse_status(_status_frame(38093, 1, 320))
    assert heard["rpm"] == 38093 and heard["slow_id"] == 1 and heard["slow"] == 320
    duty = parse_status(_status_frame(38093, 3, 1365))
    assert duty["slow_id"] == 3 and duty["slow"] == 1365
    fault = parse_status(_status_frame(0, 2, 1))
    assert fault["slow"] == 1
    noise = b"\x00\x11" + _status_frame(1000, 1, 250)
    assert parse_status(noise[noise.find(b"\x23"):noise.find(b"\x23") + 10])["rpm"] == 1000


def _check_measure():
    points = [(t, t * 10) for t in range(0, 101)]
    free = sample_at(points, 10.5, False)
    snap = sample_at(points, 10.5, True)
    assert free[0] == 10.5 and abs(free[1] - 105.0) < 1e-6 and free[2]
    assert snap[0] in (10, 11) and snap[2] is False
    again = sample_at(points, 10.5, False)
    assert again == free
    stats = characterize(points, 0, 1000, 0)
    assert stats["status"] == "ok"
    assert abs(stats["rise_10_90_ms"] - 80.0) < 1e-6
    assert stats["overshoot_pct"] == 0.0
    assert characterize([], 0, 1000, 0)["status"] == "Insufficient Data"
    lo, hi = autoscale_amp([-0.40, 0.20])
    assert lo < -0.40 and hi > 0.20
    short = [(0, 0), (1, 10)]
    assert characterize(short, 0, 1000, 0)["rise_10_90_ms"] is None


def _load_noccarc_logo(nav):
    """Nav logo from sim/assets/noccarc_logo.png (keep a ref on nav)."""
    path = os.path.join(_bundle_dir(), "assets", "noccarc_logo.png")
    if not os.path.isfile(path):
        path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "assets", "noccarc_logo.png"
        )
    if not os.path.isfile(path):
        return None
    try:
        from PIL import Image, ImageTk
        img = Image.open(path).convert("RGBA")
        # Fit nav height (~28 px).
        h = 24
        w = max(1, int(img.width * (h / float(img.height))))
        img = img.resize((w, h), Image.Resampling.LANCZOS)
        photo = ImageTk.PhotoImage(img)
        nav._noccarc_logo = photo  # prevent GC
        return photo
    except Exception:
        try:
            photo = tk.PhotoImage(file=path)
            nav._noccarc_logo = photo
            return photo
        except Exception:
            return None


# Graph Analyser is a separate tool (embed_analyser.py), not part of this repo.
# Each user points to their own copy with NOCCARC_GRAPH_ANALYSER=<folder>.
# Without it, the V410 OneDrive folder is tried; if absent the page says how to set it.
_GRAPH_ENV = "NOCCARC_GRAPH_ANALYSER"
_GRAPH_HOME = os.path.normpath(os.environ.get(_GRAPH_ENV) or os.path.join(
    os.path.expanduser("~"),
    "OneDrive - Noccarc Robotics",
    "DEVELOPMENT", "PROJECTS", "V410 DEVELOPMENT", "FIRMWARE", "GRAPH PLOTER",
))
_NO_WINDOW = 0x08000000 if sys.platform == "win32" else 0  # CREATE_NO_WINDOW


def _graph_python():
    """Python for the analyser: NOCCARC_GRAPH_PYTHON, else an installed pythonw/python."""
    explicit = os.environ.get("NOCCARC_GRAPH_PYTHON")
    if explicit and os.path.isfile(explicit):
        return explicit
    local = os.environ.get("LOCALAPPDATA") or ""
    candidate = os.path.join(local, "Programs", "Python", "Python313", "pythonw.exe")
    if os.path.isfile(candidate):
        return candidate
    if not _frozen():
        return sys.executable
    # Frozen: sys.executable is this app, not Python.
    return shutil.which("pythonw") or shutil.which("python") or ""


class GraphAnalyserHost:
    """Graph Analyser page. The waveform window is the existing analyzer, parented into this frame."""

    def __init__(self, parent):
        self.parent = parent
        self.proc = None
        self.status = tk.Label(
            parent, text="Graph Analyser", bg="#0c0f14", fg="#d5dde6",
            font=("Segoe UI", 12), justify=tk.LEFT,
        )
        self.status.pack(padx=16, pady=24, anchor="nw")
        parent.bind("<Map>", self._on_map, add="+")

    def _on_map(self, _event=None):
        if self.proc is not None and self.proc.poll() is None:
            return
        if sys.platform != "win32":
            self.status.configure(text="Graph Analyser runs on Windows only (it embeds a Windows window).")
            return
        script = os.path.join(_GRAPH_HOME, "embed_analyser.py")
        if not os.path.isfile(script):
            self.status.configure(
                text="Graph Analyser was not found.\n%s\n\n"
                "It is a separate tool. Set the environment variable\n%s=<folder with embed_analyser.py>\n"
                "and restart this app." % (script, _GRAPH_ENV))
            return
        python = _graph_python()
        if not python:
            self.status.configure(
                text="Graph Analyser needs Python installed.\n"
                "Install Python 3, or set NOCCARC_GRAPH_PYTHON=<path to pythonw.exe>.")
            return
        self.parent.update_idletasks()
        hwnd = int(self.parent.winfo_id())
        self.status.configure(text="Opening Graph Analyser…")
        try:
            self.proc = subprocess.Popen(
                [python, script, str(hwnd)],
                cwd=_GRAPH_HOME,
                creationflags=_NO_WINDOW,
            )
        except OSError as exc:
            self.status.configure(text="Graph Analyser did not open.\n%s" % exc)
            return
        self.parent.after(1000, self._watch)

    def _watch(self):
        process = self.proc
        if process is None:
            return
        if process.poll() is None:
            log_path = os.path.join(_GRAPH_HOME, "embed.log")
            if self.status.winfo_manager() and os.path.isfile(log_path):
                try:
                    with open(log_path, encoding="utf-8", errors="replace") as handle:
                        if "parented to" in handle.read():
                            self.status.pack_forget()
                except OSError:
                    pass
            self.parent.after(1000, self._watch)
            return
        log_path = os.path.join(_GRAPH_HOME, "embed.log")
        detail = ""
        if os.path.isfile(log_path):
            try:
                with open(log_path, encoding="utf-8", errors="replace") as handle:
                    detail = handle.read()[-400:]
            except OSError:
                detail = ""
        self.status.configure(text="Graph Analyser stopped.\n" + detail)

    def close(self):
        process = self.proc
        self.proc = None
        if process is None or process.poll() is not None:
            return
        if sys.platform != "win32":
            process.kill()
            return
        subprocess.run(
            ["taskkill", "/F", "/T", "/PID", str(process.pid)],
            capture_output=True,
            creationflags=_NO_WINDOW,
        )


def main():
    if "--check" in sys.argv:
        print_check()
        return
    if "--self-test" in sys.argv:
        _check_frames()
        _check_studio_libs()
        if "--ui" not in sys.argv:
            return
    root = tk.Tk()
    root.title("NOCCARC-MB100")
    root.geometry("1440x920")
    root.configure(bg="#f4f4f5")
    nav = tk.Frame(root, bg="#0f172a", height=36)
    nav.pack(fill=tk.X)
    nav.pack_propagate(False)
    logo = _load_noccarc_logo(nav)
    if logo is not None:
        tk.Label(nav, image=logo, bg="#0f172a").pack(side=tk.LEFT, padx=(10, 4), pady=4)
    tk.Label(nav, text="NOCCARC-MB100", bg="#0f172a", fg="white",
             font=("Segoe UI", 10, "bold")).pack(side=tk.LEFT, padx=(4, 12))
    host = tk.Frame(root, bg="#f4f4f5")
    host.pack(fill=tk.BOTH, expand=True)
    sim = tk.Frame(host, bg="#f4f4f5")
    link = tk.Frame(host, bg="#f4f4f5")
    studio = tk.Frame(host, bg="#f8fafc")
    graph = tk.Frame(host, bg="#0c0f14")

    # Top nav: Drive Link | Studio | Graph Analyser. Simulation opens from Drive Link.
    pages = {"link": link, "studio": studio, "graph": graph, "sim": sim}
    buttons = {}

    def show(which):
        for name, frame in pages.items():
            if name == which:
                frame.pack(fill=tk.BOTH, expand=True)
            else:
                frame.pack_forget()
        for name, btn in buttons.items():
            btn.configure(bg="#1d4ed8" if name == which else "#0f172a", fg="white")
        # Simulation is not a nav tab — clear tab highlight when it is open.
        if which == "sim":
            for btn in buttons.values():
                btn.configure(bg="#0f172a", fg="white")

    def open_simulation():
        show("sim")

    # Simulation header (Back) before lesson content so it stays on top.
    sim_bar = tk.Frame(sim, bg="#0f172a", height=28)
    sim_bar.pack(fill=tk.X, side=tk.TOP)
    sim_bar.pack_propagate(False)
    tk.Label(sim_bar, text="Simulation", bg="#0f172a", fg="white",
             font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=12)
    tk.Button(
        sim_bar, text="← Drive Link", font=("Segoe UI", 9),
        command=lambda: show("link"), bd=0, padx=10, pady=2,
        bg="#1d4ed8", fg="white", activebackground="#1e40af", activeforeground="white",
    ).pack(side=tk.RIGHT, padx=8, pady=2)
    sim_body = tk.Frame(sim, bg="#f4f4f5")
    sim_body.pack(fill=tk.BOTH, expand=True)
    FocLesson(sim_body)
    drive_link_ui = DriveLink(link, root, on_simulation=open_simulation)

    studio_ui = None
    try:
        studio_mod = _load_studio_page()
        studio_ui = studio_mod.StudioPage(studio, _studio_memory_dir())
    except Exception as exc:
        tk.Label(
            studio,
            text="Studio page failed to load.\nInstall: pip install -r tools/st_foc_monitor/requirements.txt\n\n%s"
            % exc,
            bg="#f8fafc", fg="#64748b", justify=tk.LEFT, font=("Segoe UI", 11),
        ).pack(padx=24, pady=24, anchor="nw")

    graph_host = GraphAnalyserHost(graph)

    for key, title in (("link", "Drive Link"), ("studio", "Studio"), ("graph", "Graph Analyser")):
        btn = tk.Button(
            nav, text=title, font=("Segoe UI", 9),
            command=lambda name=key: show(name), bd=0, padx=12, pady=4,
            bg="#0f172a", fg="white", activebackground="#1e293b", activeforeground="white",
        )
        btn.pack(side=tk.LEFT)
        buttons[key] = btn

    def on_close():
        # Tear down Studio timers/SWD first, then UART — keep this path short.
        if studio_ui is not None:
            try:
                studio_ui.shutdown()
            except Exception:
                pass
        try:
            drive_link_ui._close()
        except Exception:
            pass
        try:
            graph_host.close()
        except Exception:
            pass
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    show("link")
    if "--self-test" in sys.argv:
        root.after(200, lambda: show("link"))
        root.after(500, root.destroy)
    root.mainloop()


if __name__ == "__main__":
    main()
