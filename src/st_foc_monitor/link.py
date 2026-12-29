"""ASPEP / MCP link for the STSPIN32G4 Hall FOC image.

The performer capabilities in Src/mcp_config.c are version 0, no data CRC,
RX 7, TX sync 7, TX async 32. A session is beacon, then ping, then data.

Speed registers on this firmware are already rpm. The SPEED_REF setter casts
the rpm to int16 before scaling, so a command above 32767 rpm wraps. The
SPEED_RAMP setter scales first. A live speed reference is sent as a ramp
with duration 0, which is the same step the speed-reference register requests.
"""

import collections
import queue
import struct
import threading
import time

import uart_tx

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover - reported by the window
    serial = None
    list_ports = None

BAUD = 115200

# s16 current digit to peak amperes. Same factor as CURRENT_CONV_FACTOR_INV.
CURRENT_A_PER_COUNT = 3.3 / (65536.0 * 0.0005 * 20.0)

BEACON = 0x5
PING = 0x6
DATA_PACKET = 0x9
ACK = 0xA
NACK = 0xF

GET_DATA_ELEMENT = 0x10
SET_DATA_ELEMENT = 0x08
START_MOTOR = 0x18
STOP_MOTOR = 0x20
FAULT_ACK = 0x38
# MCP user callback 0. Payload is one mode byte: 1 six-step, 2 Hall FOC, 3 sensorless.
MODE_SELECT = 0x100
# Keep reading the mode while it waits: 1 handover, 8 six-step stopping, 9 re-init.
MODE_BUSY = (1, 8, 9)
# A mode command is sent again when its reply is lost. The board takes a repeat of
# the same mode as the same request.
MODE_TRIES = 4
# The active mode is read back all the time: one short request per second.
MODE_POLL_S = 1.0
MODE_BUSY_POLL_S = 0.4
# MCP user callback 1 (firmware 1.42+). Payload is a command byte and its value.
DRIVE = 0x108
DRIVE_READ = 0
DRIVE_SOURCE = 1
DRIVE_TEST_DUTY = 2
DRIVE_SS_STOP = 3
DRIVE_SS_OFFSET = 4
DRIVE_POLL_S = 0.5
# MCP user callback 2 (firmware 1.134+): version, MCU time and the Hall edge log.
EDGE = 0x110
EDGE_INFO = 0
EDGE_HEADER = 1
EDGE_ROWS = 2
EDGE_CLEAR = 3
EDGE_READ_MAX = 12
# MCP user callback 3 (firmware 1.140+): fault word, counters, first and last fault.
FAULT = 0x118
FAULT_READ = 0
FAULT_CLEAR = 1
FAULT_POLL_S = 0.5
FAULT_NAMES = (
    (0x0001, "Hall signal"),
    (0x0002, "Running sensorless after a Hall fault"),
    (0x0004, "Blocked rotor"),
    (0x0008, "30 A trip"),
    (0x0010, "Overload"),
    (0x0020, "Gate driver"),
    (0x0040, "Watchdog reset"),
    (0x0080, "Restart failed 3 times"),
    (0x0100, "Six-step 30 A limit"),
    (0x0200, "Bus voltage high"),
    (0x0400, "Bus voltage low"),
    (0x0800, "Temperature"),
    (0x1000, "Speed signal"),
    (0x2000, "Reverse rotation"),
    (0x4000, "Software"),
)
FAULT_MODES = {0: "changing", 1: "six-step", 2: "Hall FOC", 3: "sensorless"}
EDGE_KINDS = {1: "speed_jump", 2: "low_speed_reversal", 3: "steady_reference"}
CPU_HZ = 170000000
SOURCE_NAMES = {0: "Python", 1: "PWM input", 2: "Test duty"}
# Same values as Inc/six_step.h.
SIX_STEP_STATUS = {
    0: "off",
    1: "ready",
    2: "charging bootstrap",
    3: "running",
    4: "stalled",
    5: "stopped by a fault",
    6: "invalid Hall",
    7: "turned backward",
    8: "current limit stuck",
}
# Same as SPEED_UNIT in the firmware: 0.1 Hz.
RPM_PER_UNIT = 6

TYPE_16 = 2 << 3
TYPE_32 = 3 << 3
TYPE_RAW = 5 << 3


def _reg(identifier, type_bits):
    return (identifier << 6) | type_bits


REG_I_A = _reg(31, TYPE_16)
REG_I_B = _reg(32, TYPE_16)
REG_I_Q = _reg(35, TYPE_16)
REG_I_D = _reg(36, TYPE_16)
REG_SPEED_MEAS = _reg(1, TYPE_32)
REG_SPEED_REF = _reg(2, TYPE_32)
REG_BUS_VOLTAGE = _reg(22, TYPE_16)
REG_HEATS_TEMP = _reg(23, TYPE_16)
REG_MOTOR_POWER = _reg(109, TYPE_32)
REG_SPEED_RAMP = _reg(6, TYPE_RAW)
# High 16 bits are the faults present now. Low 16 bits stay set until Fault Ack.
REG_FAULTS = _reg(0, TYPE_32)
REG_STATUS = _reg(1, 1 << 3)

# The board can send its speed by itself (the ST data log). It is on only while Studio
# logs dl.rpm: question and answer alone gives one rpm every 16 ms.
REG_STREAM = _reg(20, TYPE_RAW)
# Speed of the sensor that runs the motor. In six-step the board has no data log.
STREAM_SPEED_REG = {2: _reg(60, TYPE_16), 3: _reg(46, TYPE_16)}
STREAM_STEP_MS = 2
# Eight values per packet. Shorter packets would take UART time from the replies.
STREAM_VALUES = 8
STREAM_BYTES = 4 + 2 * STREAM_VALUES + 2
STREAM_RETRY_S = 2.0
# A reply comes within about 20 ms. After damaged bytes, wait only this long for it.
DAMAGED_WAIT_S = 0.04
STREAM_TRIES = 3
# Host time of a value comes from the packet with the least delay in this window.
STREAM_CLOCK_S = 3.0
STREAM_CLOCK_MIN = 5
# No reply or stream packet is longer. A longer length is a broken header.
FRAME_MAX = 300

# Same bit values as Inc/mc_type.h.
_FAULT_BITS = (
    (0x0001, "FOC rate"),
    (0x0002, "Overvoltage"),
    (0x0004, "Undervoltage"),
    (0x0008, "Overtemperature"),
    (0x0010, "Startup"),
    (0x0020, "Speed feedback"),
    (0x0040, "Overcurrent"),
    (0x0080, "Software"),
    (0x0400, "Driver protection"),
)

# Performer capabilities. TX async 2048 >> 6 = 32. RX and TX sync (256 >> 5) - 1 = 7.
CAP_VERSION = 0
CAP_DATA_CRC = 0
CAP_RX = 7
CAP_TXS = 7
CAP_TXA = 32

POLL_REGS = (
    REG_I_A,
    REG_I_B,
    REG_I_Q,
    REG_I_D,
    REG_SPEED_MEAS,
    REG_SPEED_REF,
    REG_BUS_VOLTAGE,
    REG_HEATS_TEMP,
    REG_MOTOR_POWER,
    REG_SPEED_RAMP,
    REG_FAULTS,
)
# Firmware 1.134+ adds the MCU time when the state register is asked for as well.
POLL_REGS_TIME = POLL_REGS + (REG_STATUS,)

_CRC4_8 = (
    0x00, 0x02, 0x04, 0x06, 0x08, 0x0A, 0x0C, 0x0E, 0x07, 0x05, 0x03, 0x01, 0x0F, 0x0D, 0x0B, 0x09,
    0x07, 0x05, 0x03, 0x01, 0x0F, 0x0D, 0x0B, 0x09, 0x00, 0x02, 0x04, 0x06, 0x08, 0x0A, 0x0C, 0x0E,
    0x0E, 0x0C, 0x0A, 0x08, 0x06, 0x04, 0x02, 0x00, 0x09, 0x0B, 0x0D, 0x0F, 0x01, 0x03, 0x05, 0x07,
    0x09, 0x0B, 0x0D, 0x0F, 0x01, 0x03, 0x05, 0x07, 0x0E, 0x0C, 0x0A, 0x08, 0x06, 0x04, 0x02, 0x00,
    0x0B, 0x09, 0x0F, 0x0D, 0x03, 0x01, 0x07, 0x05, 0x0C, 0x0E, 0x08, 0x0A, 0x04, 0x06, 0x00, 0x02,
    0x0C, 0x0E, 0x08, 0x0A, 0x04, 0x06, 0x00, 0x02, 0x0B, 0x09, 0x0F, 0x0D, 0x03, 0x01, 0x07, 0x05,
    0x05, 0x07, 0x01, 0x03, 0x0D, 0x0F, 0x09, 0x0B, 0x02, 0x00, 0x06, 0x04, 0x0A, 0x08, 0x0E, 0x0C,
    0x02, 0x00, 0x06, 0x04, 0x0A, 0x08, 0x0E, 0x0C, 0x05, 0x07, 0x01, 0x03, 0x0D, 0x0F, 0x09, 0x0B,
    0x01, 0x03, 0x05, 0x07, 0x09, 0x0B, 0x0D, 0x0F, 0x06, 0x04, 0x02, 0x00, 0x0E, 0x0C, 0x0A, 0x08,
    0x06, 0x04, 0x02, 0x00, 0x0E, 0x0C, 0x0A, 0x08, 0x01, 0x03, 0x05, 0x07, 0x09, 0x0B, 0x0D, 0x0F,
    0x0F, 0x0D, 0x0B, 0x09, 0x07, 0x05, 0x03, 0x01, 0x08, 0x0A, 0x0C, 0x0E, 0x00, 0x02, 0x04, 0x06,
    0x08, 0x0A, 0x0C, 0x0E, 0x00, 0x02, 0x04, 0x06, 0x0F, 0x0D, 0x0B, 0x09, 0x07, 0x05, 0x03, 0x01,
    0x0A, 0x08, 0x0E, 0x0C, 0x02, 0x00, 0x06, 0x04, 0x0D, 0x0F, 0x09, 0x0B, 0x05, 0x07, 0x01, 0x03,
    0x0D, 0x0F, 0x09, 0x0B, 0x05, 0x07, 0x01, 0x03, 0x0A, 0x08, 0x0E, 0x0C, 0x02, 0x00, 0x06, 0x04,
    0x04, 0x06, 0x00, 0x02, 0x0C, 0x0E, 0x08, 0x0A, 0x03, 0x01, 0x07, 0x05, 0x0B, 0x09, 0x0F, 0x0D,
    0x03, 0x01, 0x07, 0x05, 0x0B, 0x09, 0x0F, 0x0D, 0x04, 0x06, 0x00, 0x02, 0x0C, 0x0E, 0x08, 0x0A,
)
_CRC4_4 = (
    0x00, 0x07, 0x0E, 0x09, 0x0B, 0x0C, 0x05, 0x02, 0x01, 0x06, 0x0F, 0x08, 0x0A, 0x0D, 0x04, 0x03,
)


def header_crc_ok(header):
    """True when the 4-bit CRC in bits 28..31 matches the firmware check."""
    crc = 0
    crc = _CRC4_8[crc ^ (header & 0xFF)]
    crc = _CRC4_8[crc ^ ((header >> 8) & 0xFF)]
    crc = _CRC4_8[crc ^ ((header >> 16) & 0xFF)]
    crc = _CRC4_8[crc ^ ((header >> 24) & 0xFF)]
    return crc == 0


def with_header_crc(header):
    header &= 0x0FFFFFFF
    crc = 0
    crc = _CRC4_8[crc ^ (header & 0xFF)]
    crc = _CRC4_8[crc ^ ((header >> 8) & 0xFF)]
    crc = _CRC4_8[crc ^ ((header >> 16) & 0xFF)]
    crc = _CRC4_4[crc ^ ((header >> 24) & 0x0F)]
    return header | (crc << 28)


def beacon_from_caps(caps):
    """Beacon the board compares in ASPEP_CheckBeacon. Sizes are the performer's."""
    header = (
        BEACON
        | ((int(caps["version"]) & 0x7) << 4)
        | ((int(caps["data_crc"]) & 0x1) << 7)
        | ((int(caps["rx"]) & 0x3F) << 8)
        | ((int(caps["txs"]) & 0x7F) << 14)
        | ((int(caps["txa"]) & 0x7F) << 21)
    )
    return with_header_crc(header)


def beacon_header():
    return beacon_from_caps({
        "version": CAP_VERSION,
        "data_crc": CAP_DATA_CRC,
        "rx": CAP_RX,
        "txs": CAP_TXS,
        "txa": CAP_TXA,
    })


def decode_beacon(header):
    return {
        "version": (header & 0x70) >> 4,
        "data_crc": (header >> 7) & 0x1,
        "rx": (header >> 8) & 0x3F,
        "txs": (header & 0x01FC000) >> 14,
        "txa": (header & 0x0FE00000) >> 21,
    }


def ping_header(packet_number=0):
    header = PING | ((packet_number & 0xFFFF) << 12)
    return with_header_crc(header)


def ping_cbit(header):
    return (header >> 4) & 0x1


def data_header(payload_len):
    header = DATA_PACKET | ((payload_len & 0x1FFF) << 4)
    return with_header_crc(header)


def packet_type(header):
    return header & 0xF


def payload_length(header):
    return (header >> 4) & 0x1FFF


def motor_command(command):
    """Motor 1 is protocol number 1. The firmware subtracts 1 and masks 3 bits."""
    return command | 0x1


def motor_register(reg):
    return reg | 0x1


def get_payload(regs):
    parts = [struct.pack("<H", motor_command(GET_DATA_ELEMENT))]
    for reg in regs:
        parts.append(struct.pack("<H", motor_register(reg)))
    return b"".join(parts)


def ramp_payload(rpm, duration_ms):
    """SPEED_RAMP raw block: uint16 size, int32 rpm, uint16 duration."""
    return (
        struct.pack("<H", motor_command(SET_DATA_ELEMENT))
        + struct.pack("<H", motor_register(REG_SPEED_RAMP))
        + struct.pack("<HiH", 6, int(rpm), int(duration_ms) & 0xFFFF)
    )


def stream_payload(reg, step_ticks, mark):
    """Start the board's data log of one 16-bit register. reg 0 stops it."""
    if not reg:
        raw = struct.pack("<H", 0) + bytes(6)
    else:
        raw = struct.pack("<HBBBBHB", STREAM_BYTES, step_ticks - 1, 1, 255, 0, motor_register(reg), mark) + b"\0"
    return (
        struct.pack("<H", motor_command(SET_DATA_ELEMENT))
        + struct.pack("<H", motor_register(REG_STREAM))
        + struct.pack("<H", len(raw))
        + raw
    )


def parse_stream(body, mark):
    """Board tick of the first value, then the speeds in rpm. None for another log."""
    count = (len(body) - 6) // 2
    if count < 1 or len(body) != 6 + 2 * count or body[-2] != mark or body[-1] != 0:
        return None
    values = struct.unpack_from("<%dh" % count, body, 4)
    return struct.unpack_from("<I", body)[0], [value * RPM_PER_UNIT for value in values]


class StreamClock:
    """Puts board ticks on the host clock. The quickest packet has no waiting time in it."""

    def __init__(self, tick_hz):
        self.tick_hz = tick_hz
        self._last = None
        self._ticks = 0
        self._seen = collections.deque()

    def times(self, tick, count, step_ticks, arrived, wire_s):
        """Host time of each value, or None until enough packets are in."""
        gap = 0 if self._last is None else (tick - self._last) & 0xFFFFFFFF
        if gap > STREAM_CLOCK_S * self.tick_hz:
            # The board restarted, or its data log stood still.
            self._seen.clear()
            gap = 0
        self._last = tick
        self._ticks += gap
        first = self._ticks / self.tick_hz
        sent = first + (count - 1) * step_ticks / self.tick_hz
        self._seen.append((arrived, arrived - wire_s - sent))
        while arrived - self._seen[0][0] > STREAM_CLOCK_S:
            self._seen.popleft()
        if len(self._seen) < STREAM_CLOCK_MIN:
            return None
        offset = min(item[1] for item in self._seen)
        return [offset + first + index * step_ticks / self.tick_hz for index in range(count)]


def command_payload(command):
    return struct.pack("<H", motor_command(command))


def mode_payload(mode):
    """User command 0 plus the mode byte. Zero reads the transition without changing it."""
    return command_payload(MODE_SELECT) + struct.pack("<B", int(mode) & 0xFF)


def parse_mode(payload):
    """Reply is active mode, transition, wait_ms, then the MCP status byte."""
    if len(payload) < 5:
        raise ValueError("short mode reply (%d)" % len(payload))
    active, transition, wait_ms = struct.unpack_from("<BBH", payload)
    return {
        "active": int(active),
        "transition": int(transition),
        "wait_ms": int(wait_ms),
        "status": int(payload[4]),
    }


def drive_payload(cmd, value=None):
    """User command 1. Source and offset are one byte, test duty is u16 in 0.01 %."""
    body = struct.pack("<B", int(cmd) & 0xFF)
    if cmd == DRIVE_TEST_DUTY:
        body += struct.pack("<H", max(0, min(10000, int(value))))
    elif value is not None:
        body += struct.pack("<B", int(value) & 0xFF)
    return command_payload(DRIVE) + body


def parse_drive(payload):
    """16 status bytes, then the MCP status byte."""
    if len(payload) < 17:
        raise ValueError("short drive reply (%d)" % len(payload))
    source, flags, si_duty, si_target, ss_duty = struct.unpack_from("<BBHhH", payload, 0)
    status, hall, step, offset = struct.unpack_from("<BBBB", payload, 8)
    limits, hall_speed = struct.unpack_from("<Hh", payload, 12)
    return {
        "source": int(source),
        "source_name": SOURCE_NAMES.get(int(source), str(source)),
        "present": bool(flags & 0x01),
        "running": bool(flags & 0x02),
        "sync": bool(flags & 0x04),
        "si_duty_pct": si_duty / 100.0,
        "si_target_rpm": si_target * RPM_PER_UNIT,
        "ss_duty_pct": ss_duty / 100.0,
        "ss_status": int(status),
        "ss_status_name": SIX_STEP_STATUS.get(int(status), str(status)),
        "hall": int(hall),
        "step": int(step),
        "offset": int(offset),
        "limit_count": int(limits),
        "hall_rpm": hall_speed * RPM_PER_UNIT,
        "status": int(payload[16]),
    }


def edge_payload(cmd, *values):
    """User command 2: command byte, then slot, first row and row count."""
    return command_payload(EDGE) + bytes([int(cmd) & 0xFF] + [int(v) & 0xFF for v in values])


def _edge_body(payload, size, what):
    if not payload or payload[-1] != 0:
        raise ValueError("%s refused (%s)" % (what, payload[-1] if payload else "empty"))
    if len(payload) != size + 1:
        raise ValueError("%s length %d" % (what, len(payload)))
    return payload[:-1]


def parse_edge_info(payload):
    """Firmware version, MCU time and recorder counters."""
    body = _edge_body(payload, 66, "edge info")
    protocol, major, minor, tick = struct.unpack_from("<BBHI", body, 0)
    edges, missed, flips, rejected, bad, latency, jumps = struct.unpack_from("<7I", body, 8)
    arms, rate, done, slots, rows, trigger = struct.unpack_from("<HHBBBB", body, 36)
    max_change, = struct.unpack_from("<H", body, 64)
    return {
        "protocol": protocol,
        "firmware_version": "%d.%d" % (major, minor),
        "firmware_build": body[44:64].decode("ascii", "replace").strip(),
        "mcu_ms": tick,
        "hall_edges": edges,
        "hall_missed": missed,
        "hall_dir_flips": flips,
        "hall_not_stored": rejected,
        "hall_bad_state": bad,
        "hall_latency_max_us": round(latency * 1e6 / CPU_HZ, 2),
        "speed_jumps": jumps,
        "max_change_one_turn_rpm": round(max_change * rate * 60.0 / 65536.0),
        "fall_arm_count": arms,
        "speed_rate_hz": rate,
        "slots_done": done,
        "slots": slots,
        "rows_per_slot": rows,
        "trigger_row": trigger,
    }


def fault_payload(cmd):
    """User command 3: 0 reads the fault record, 1 clears it."""
    return command_payload(FAULT) + bytes([int(cmd) & 0xFF])


def fault_names(word):
    return [name for bit, name in FAULT_NAMES if int(word) & bit]


def _fault_record(body, offset):
    tick, bits, speed, target, iq, id_, vbus, temp, mode, hall, tries, state = struct.unpack_from(
        "<IH4hHh4B", body, offset)
    if bits == 0:
        return None
    return {
        "mcu_ms": tick,
        "bits": bits,
        "faults": fault_names(bits),
        "mode": FAULT_MODES.get(mode, str(mode)),
        "hall_rpm": speed * RPM_PER_UNIT,
        "target_rpm": target * RPM_PER_UNIT,
        "iq_a": round(iq * CURRENT_A_PER_COUNT, 2),
        "id_a": round(id_ * CURRENT_A_PER_COUNT, 2),
        "vbus_v": round(vbus / 1000.0, 2),
        "temp_c": temp,
        "hall_state": hall,
        "restart": tries,
        "mc_state": state,
    }


def parse_fault(payload):
    body = _edge_body(payload, 66, "fault record")
    pins = body[1]
    latched, active, events, tries, regain, regain_max, trip, zero = struct.unpack_from("<8H", body, 2)
    limit_ms, = struct.unpack_from("<I", body, 18)
    return {
        "latched": latched,
        "active": active,
        "latched_names": fault_names(latched),
        "active_names": fault_names(active),
        "events": events,
        "restarts": tries,
        "regain_ms": regain,
        "regain_max_ms": regain_max,
        # COMP3 sees 3.33 mV per amp, on the 16-bit ADC scale.
        "trip_a": round((trip - zero) * 3.3 / 65536.0 / (0.0005 * 20.0 / 3.0), 1),
        "limit_ms": limit_ms,
        "line_healthy": bool(pins & 1),
        "driver_ok": bool(pins & 2),
        "driver_ready": bool(pins & 4),
        "first": _fault_record(body, 22),
        "last": _fault_record(body, 44),
    }


def fault_summary(record):
    """One line for the status bar. Empty when nothing is latched."""
    if not record or not record["latched"]:
        return ""
    text = ("Fault now: " if record["active"] else "Fault logged: ") + ", ".join(
        record["active_names"] or record["latched_names"])
    text += "  (%d stop%s" % (record["events"], "" if record["events"] == 1 else "s")
    if record["regain_ms"]:
        text += ", back in %d ms" % record["regain_ms"]
    return text + ")"


def parse_edge_header(payload):
    tick, mean, from_dpp, kind, slot = struct.unpack("<IhhBB", _edge_body(payload, 10, "edge slot"))
    return {
        "slot": slot,
        "kind": EDGE_KINDS.get(kind, str(kind)),
        "mcu_ms": tick,
        "mean_rpm": mean * RPM_PER_UNIT,
        "from_dpp": from_dpp,
    }


def parse_edge_rows(payload, count, rate_hz):
    """16 bytes a row, oldest first. Speeds use the board's own speed rate."""
    body = _edge_body(payload, 16 * count, "edge rows")
    rows = []
    for index in range(count):
        ticks, avg, iq, id_, angle, pins_in, pins_out, state, flags = struct.unpack_from(
            "<IhhhhBBBB", body, 16 * index)
        rows.append({
            "sector_us": ticks * 1e6 / CPU_HZ,
            "sector_rpm": 10.0 * CPU_HZ / ticks if ticks else 0.0,
            "avg_rpm": avg * rate_hz * 60.0 / 65536.0,
            "iq_a": iq * CURRENT_A_PER_COUNT,
            "id_a": id_ * CURRENT_A_PER_COUNT,
            "angle_deg": angle * 360.0 / 65536.0,
            "pins_enter": pins_in,
            "pins_after": pins_out,
            "state": state,
            "missed": flags & 1,
            "flip": (flags >> 1) & 1,
            "not_stored": (flags >> 2) & 1,
            "six_step": (flags >> 3) & 1,
            "trigger": (flags >> 4) & 1,
        })
    return rows


EDGE_CSV_KEYS = (
    "sector_us", "sector_rpm", "avg_rpm", "iq_a", "id_a", "angle_deg",
    "pins_enter", "pins_after", "state", "missed", "flip", "not_stored", "six_step", "trigger",
)


def edge_csv_lines(log):
    """hall_edge_log.csv. t_us is 0 at the trigger edge, and it adds the sector times."""
    yield "slot,kind,trigger_mcu_ms,mean_rpm,edge,t_us," + ",".join(EDGE_CSV_KEYS)
    for slot in log["slots"]:
        rows = slot["rows"]
        zero = next((i for i, row in enumerate(rows) if row["trigger"]), 0)
        base = sum(row["sector_us"] for row in rows[:zero + 1])
        at = 0.0
        for index, row in enumerate(rows):
            at += row["sector_us"]
            values = ["%.3f" % row[k] if isinstance(row[k], float) else str(row[k]) for k in EDGE_CSV_KEYS]
            yield "%d,%s,%d,%d,%d,%.2f,%s" % (
                slot["slot"], slot["kind"], slot["mcu_ms"], slot["mean_rpm"],
                index - zero, at - base, ",".join(values))


def frame(payload):
    header = data_header(len(payload))
    return struct.pack("<I", header) + payload


def fault_text(word):
    """Name the active fault bits. A cleared current fault can still be latched."""
    current = (int(word) >> 16) & 0xFFFF
    past = int(word) & 0xFFFF
    active = current or past
    if active == 0:
        return "none"
    names = [name for bit, name in _FAULT_BITS if active & bit]
    unknown = active
    for bit, _name in _FAULT_BITS:
        unknown &= ~bit
    if unknown:
        names.append("0x%04X" % unknown)
    text = ", ".join(names)
    if current == 0:
        return "latched " + text
    return text


def _fall_empty():
    return {
        "fall_target_rpm": None,
        "fall_i_cmd_ma": None,
        "fall_v_mv": None,
        "fall_shunt_ma": None,
        "fall_chart": None,
        "fall_brake": None,
        "fall_allow": None,
        "fall_on": None,
        "fall_hold": None,
        "fall_pulse": None,
        "fall_speed_rpm": None,
        "fall_ref_rpm": None,
        "fall_chart_target_rpm": None,
        "fall_chart_mv": None,
        "fall_bemf_mv": None,
        "fall_floor_mv": None,
        "fall_ceil_mv": None,
        "fall_vbus_mv": None,
        "fall_duty": None,
        "fall_p_mv": None,
        "fall_i_out_mv": None,
        "fall_want_rev": None,
        "fall_at_short": None,
        "fall_sync": None,
        "fall_rise": None,
        "fall_pair": None,
        "fall_blank": None,
        "fall_hall": None,
        "fall_step": None,
    }


def _parse_fall(block):
    """Fall block in front of the status byte.

    10 bytes was the first 1.110 cut. 36 bytes is the full decision:
    command, Hall speed, ramp, chart target, chart and back-EMF voltage,
    16 A line, ceiling, bus, duty, trim, shunt, flags, pair, blank, Hall, step.
    Flag byte: chart, opposite pattern, reverse allowed, fall owner, forced short.
    Second flag byte: want reverse, on the short, sync, rise, pair in bits 4-5.
    """
    out = _fall_empty()
    target, icmd, volts, shunt, flags, pulse = struct.unpack_from("<hhhhBB", block)
    out.update({
        "fall_target_rpm": int(target) * RPM_PER_UNIT,
        "fall_i_cmd_ma": int(icmd),
        "fall_v_mv": int(volts),
        "fall_shunt_ma": int(shunt),
        "fall_chart": int(flags) & 1,
        "fall_brake": (int(flags) >> 1) & 1,
        "fall_allow": (int(flags) >> 2) & 1,
        "fall_on": (int(flags) >> 3) & 1,
        "fall_hold": (int(flags) >> 4) & 1,
        "fall_pulse": int(pulse),
    })
    if len(block) < 36:
        return out
    speed, ref, chart_tgt, chart_mv, bemf, floor, ceil = struct.unpack_from("<hhhhhhh", block, 10)
    vbus, duty, p_mv, i_out = struct.unpack_from("<HHhh", block, 24)
    flags2, blank, hall, step = struct.unpack_from("<BBBB", block, 32)
    out.update({
        "fall_speed_rpm": int(speed) * RPM_PER_UNIT,
        "fall_ref_rpm": int(ref) * RPM_PER_UNIT,
        "fall_chart_target_rpm": int(chart_tgt) * RPM_PER_UNIT,
        "fall_chart_mv": int(chart_mv),
        "fall_bemf_mv": int(bemf),
        "fall_floor_mv": int(floor),
        "fall_ceil_mv": int(ceil),
        "fall_vbus_mv": int(vbus),
        "fall_duty": int(duty),
        "fall_p_mv": int(p_mv),
        "fall_i_out_mv": int(i_out),
        "fall_want_rev": int(flags2) & 1,
        "fall_at_short": (int(flags2) >> 1) & 1,
        "fall_sync": (int(flags2) >> 2) & 1,
        "fall_rise": (int(flags2) >> 3) & 1,
        "fall_pair": (int(flags2) >> 4) & 3,
        "fall_blank": int(blank),
        "fall_hall": int(hall),
        "fall_step": int(step),
    })
    return out


FALL_CSV_KEYS = (
    "fall_target_rpm", "fall_i_cmd_ma", "fall_v_mv", "fall_shunt_ma",
    "fall_chart", "fall_brake", "fall_allow", "fall_on", "fall_hold", "fall_pulse",
    "fall_speed_rpm", "fall_ref_rpm", "fall_chart_target_rpm",
    "fall_chart_mv", "fall_bemf_mv", "fall_floor_mv", "fall_ceil_mv", "fall_vbus_mv",
    "fall_duty", "fall_p_mv", "fall_i_out_mv",
    "fall_want_rev", "fall_at_short", "fall_sync", "fall_rise", "fall_pair",
    "fall_blank", "fall_hall", "fall_step",
)


def fall_csv(sample):
    """Fall columns for a snapshot row. Blank when this image has none."""
    parts = []
    for key in FALL_CSV_KEYS:
        value = sample.get(key)
        parts.append("" if value is None else str(int(value)))
    return ",".join(parts)


def parse_poll(payload):
    """Decode one monitor reply. Raises ValueError when the board rejects it.

    37 bytes is firmware 1.55: currents, speeds, bus, power, ramp, faults.
    39 and 43 are later images that added a command flag and a capture rpm.
    47 is the short fall block. 73 is the full 36-byte fall block.
    78 is firmware 1.134: motor state, the fall block, then the MCU time in ms.
    The status byte stays last. The 1.55 poll does not ask for those words.
    """
    if len(payload) not in (37, 39, 43, 47, 73, 78):
        raise ValueError("short reply (%d)" % len(payload))
    new_command = None
    si_target_rpm = None
    fall = None
    mc_state = None
    mcu_ms = None
    if len(payload) == 78:
        mc_state = payload[36]
        fall = _parse_fall(payload[37:73])
        mcu_ms, = struct.unpack_from("<I", payload, 73)
        payload = payload[:36] + payload[-1:]
    elif len(payload) == 73:
        fall = _parse_fall(payload[36:72])
        payload = payload[:36] + payload[-1:]
    elif len(payload) == 47:
        fall = _parse_fall(payload[36:46])
        payload = payload[:36] + payload[-1:]
    elif len(payload) == 43:
        new_command = struct.unpack_from("<H", payload, 36)[0]
        si_target_rpm = struct.unpack_from("<i", payload, 38)[0]
        payload = payload[:36] + payload[-1:]
    elif len(payload) == 39:
        new_command = struct.unpack_from("<H", payload, 36)[0]
        payload = payload[:36] + payload[-1:]
    status = payload[-1]
    if status != 0:
        raise ValueError("board status %d" % status)
    ia, ib, iq, id_ = struct.unpack_from("<hhhh", payload, 0)
    rpm, speed_ref = struct.unpack_from("<ii", payload, 8)
    vbus, temp = struct.unpack_from("<Hh", payload, 16)
    power, = struct.unpack_from("<f", payload, 20)
    raw_size, ramp_rpm, ramp_ms = struct.unpack_from("<HiH", payload, 24)
    faults, = struct.unpack_from("<I", payload, 32)
    if raw_size != 6:
        raise ValueError("ramp size %d" % raw_size)
    scale = CURRENT_A_PER_COUNT
    sample = {
        "ia": ia * scale,
        "ib": ib * scale,
        "ic": -(ia + ib) * scale,
        "iq": iq * scale,
        "id": id_ * scale,
        "rpm": rpm,
        "speed_ref": speed_ref,
        "vbus": vbus,
        "temp": temp,
        "power": power,
        "ramp_rpm": ramp_rpm,
        "ramp_ms": ramp_ms,
        "faults": faults,
        "fault": fault_text(faults),
        "new_command": new_command,
        "si_target_rpm": si_target_rpm,
        "mc_state": mc_state,
        "mcu_ms": mcu_ms,
    }
    sample.update(_fall_empty() if fall is None else fall)
    return sample


def list_com_ports():
    if list_ports is None:
        return []
    return [port.device for port in list_ports.comports()]


# Professional setpoint path: short edge FIFO + command-before-poll.
# Continuous spam collapses to edges; poll never blocks a pending speed TX.
SPEED_FIFO_MAX = 8


class BoardLink:
    """Owns the serial port on one thread. The window only queues commands."""

    def __init__(self, on_sample=None, on_series=None, series_wanted=None):
        self.events = queue.Queue()
        # Called on the serial thread for every sample, at once. The window takes its
        # events on a 20 ms timer, too late for a log that must keep each value.
        self._on_sample = on_sample
        # The board's own rpm stream: on_series takes [(host time, rpm)], and it runs
        # only while series_wanted() is true.
        self._on_series = on_series
        self._series_wanted = series_wanted
        self._board_mode = 0
        self._foc_hz = 0
        self._stream_reg = 0
        self._stream_mark = 0
        self._stream_clock = None
        self._stream_step = 0
        self._stream_next = 0.0
        self._stream_bad = 0
        self._framed = False
        self._rx = bytearray()
        self._rx_bad_at = None
        self._commands = queue.Queue()
        self._thread = None
        self._stop = threading.Event()
        self._ser = None
        self._data_crc = 0
        self._mode_code = 0
        self._mode_req = 0
        self._mode_watch = 0.0
        # Two refused reads and never a good one: this firmware has no mode command.
        self._mode_bad = 0
        self._mode_ok = False
        # Firmware before 1.42 has no drive callback. Two failed reads and never a good
        # one stop the polling. After a good one, a lost reply is only a lost reply.
        self._drive_ok = True
        self._drive_seen = False
        self._drive_bad = 0
        self._drive_next = 0.0
        # Set at connect. Firmware before 1.134 has no version or edge log.
        self._edge_ok = False
        self._edge_job = None
        # Set at connect. Firmware before 1.140 has no fault record.
        self._fault_ok = False
        self._fault_next = 0.0
        # Edge FIFO for speed/run/ramp (Tk never blocks; worker drains before poll).
        self._speed_lock = threading.Lock()
        self._speed_fifo = collections.deque()

    def connect(self, port):
        self.disconnect()
        self._drop_commands()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, args=(port,), daemon=True)
        self._thread.start()

    def disconnect(self):
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            self._commands.put(("close",))
            thread.join(timeout=1.5)
        self._thread = None
        with self._speed_lock:
            self._speed_fifo.clear()

    def send(self, command):
        """Queue a command. Speed setpoints use a short edge FIFO.

        - Distinct rpm edges are kept (up to SPEED_FIFO_MAX) so mid steps are
          not wasted before UART is free.
        - Duplicate of the tail is ignored.
        - RUN clears the FIFO (cold start with latest target).
        - STOP/mode/fault use the normal queue and still preempt.
        """
        if command and command[0] in ("speed", "run", "ramp"):
            with self._speed_lock:
                name = command[0]
                if name == "ramp":
                    rpm = int(command[1])
                    duration = int(command[2])
                    entry = ("ramp", rpm, duration)
                else:
                    rpm = int(command[1])
                    entry = (name, rpm)
                if name == "run":
                    self._speed_fifo.clear()
                    self._speed_fifo.append(entry)
                    return
                # If a RUN is waiting, only refresh its target (keep START).
                if self._speed_fifo and self._speed_fifo[0][0] == "run":
                    self._speed_fifo[0] = ("run", rpm)
                    # Drop any trailing speeds; RUN will apply the target.
                    while len(self._speed_fifo) > 1:
                        self._speed_fifo.pop()
                    return
                if self._speed_fifo and self._speed_fifo[-1][0] == entry[0]:
                    if int(self._speed_fifo[-1][1]) == rpm:
                        return
                if len(self._speed_fifo) >= SPEED_FIFO_MAX:
                    self._speed_fifo.popleft()
                self._speed_fifo.append(entry)
            return
        self._commands.put(command)

    def _take_next_speed(self):
        with self._speed_lock:
            if not self._speed_fifo:
                return None
            return self._speed_fifo.popleft()

    def _speed_pending(self):
        with self._speed_lock:
            return bool(self._speed_fifo)

    def _drop_commands(self):
        while True:
            try:
                self._commands.get_nowait()
            except queue.Empty:
                break
        with self._speed_lock:
            self._speed_fifo.clear()

    def _emit(self, kind, payload=None):
        self.events.put((kind, payload))

    def _run(self, port):
        if serial is None:
            self._emit("status", "pyserial is not installed")
            return
        try:
            self._ser = serial.Serial(
                port, BAUD, timeout=0.05, write_timeout=0.3, bytesize=8, parity="N", stopbits=1
            )
        except serial.SerialException as exc:
            self._emit("status", str(exc))
            return
        try:
            self._ser.reset_input_buffer()
            self._connect_session()
            self._probe_edge()
            self._emit("status", "connected")
            self._probe_fault()
            while not self._stop.is_set():
                # 1) Control plane first (stop / mode / fault / close).
                command = None
                try:
                    command = self._commands.get_nowait()
                except queue.Empty:
                    command = None
                if command is not None:
                    if command[0] == "close":
                        break
                    self._handle_command(command)

                # 2) Command-before-poll: drain every pending speed edge now.
                drained = False
                while True:
                    speed_cmd = self._take_next_speed()
                    if speed_cmd is None:
                        break
                    self._handle_command(speed_cmd)
                    drained = True
                if drained or self._speed_pending():
                    continue

                # 3) Telemetry only when no setpoint is waiting (re-check race).
                if self._speed_pending():
                    continue
                self._poll()
                self._edge_step()
                self._stream_update()
        except (serial.SerialException, OSError) as exc:
            self._drop_commands()
            self._emit("status", str(exc))
        else:
            self._emit("status", "idle")
        finally:
            if self._ser is not None:
                # The board must not go on sending to a closed port.
                self._stream_stop()
                try:
                    self._ser.close()
                except serial.SerialException:
                    pass
                self._ser = None

    def _connect_session(self):
        """Beacon, echo the board's sizes, then ping.

        Opening the port often makes the chip drop the first frame. A single
        beacon is not enough. The chip answers with its own sizes, and the
        next beacon has to repeat those sizes or the ping stays rejected.
        """
        self._emit("status", "beacon")
        caps = {
            "version": CAP_VERSION,
            "data_crc": CAP_DATA_CRC,
            "rx": CAP_RX,
            "txs": CAP_TXS,
            "txa": CAP_TXA,
        }
        last = "no beacon from the board"
        for _attempt in range(8):
            self._write(struct.pack("<I", beacon_from_caps(caps)))
            reply = self._read_packet(0.25)
            if reply is None:
                continue
            kind = packet_type(reply[0])
            if kind == NACK:
                last = "board nack %d" % ((reply[0] >> 8) & 0xFF)
                continue
            if kind != BEACON:
                continue
            caps = decode_beacon(reply[0])
            self._write(struct.pack("<I", beacon_from_caps(caps)))
            echo = self._read_packet(0.25)
            if echo is None or packet_type(echo[0]) != BEACON:
                continue
            caps = decode_beacon(echo[0])
            self._emit("status", "configured")
            self._write(struct.pack("<I", ping_header(0)))
            ping = self._read_packet(0.25)
            if ping is not None and packet_type(ping[0]) == PING and ping_cbit(ping[0]) == 1:
                self._data_crc = int(caps["data_crc"])
                return
            last = "board did not accept the beacon"
        raise serial.SerialException(last)

    def _handle_command(self, command):
        name = command[0]
        try:
            if name == "speed":
                payload = ramp_payload(command[1], 0)
                self._transact(payload)
                self._emit("armed", {"cmd": int(command[1]), "kind": "speed", "t": time.monotonic()})
            elif name == "ramp":
                payload = ramp_payload(command[1], command[2])
                self._transact(payload)
                self._emit(
                    "armed",
                    {"cmd": int(command[1]), "kind": "ramp", "duration_ms": int(command[2]), "t": time.monotonic()},
                )
            elif name == "run":
                # Cold start only. No sleep — ASPEP transacts already serialize on the worker.
                # Live steps must use "speed" (ramp only, no START_MOTOR).
                try:
                    self._transact(command_payload(FAULT_ACK))
                except (ValueError, serial.SerialException, OSError):
                    pass
                self._transact(ramp_payload(command[1], 0))
                started = self._transact(command_payload(START_MOTOR))
                if started and started[-1] not in (0, 1):
                    raise ValueError("start status %d" % started[-1])
                self._emit("armed", {"cmd": int(command[1]), "kind": "speed", "t": time.monotonic()})
                self._emit("status", "connected")
                if self._mode_code == 3:
                    self._mode_watch = time.monotonic() + 0.4
            elif name == "start":
                self._transact(command_payload(START_MOTOR))
                self._emit("status", "start sent")
                if self._mode_code == 3:
                    self._mode_watch = time.monotonic() + 0.4
            elif name == "stop":
                self._transact(command_payload(STOP_MOTOR))
                if self._drive_ok:
                    # STOP_MOTOR is ignored in IDLE, which is where six-step runs.
                    try:
                        self._drive(DRIVE_SS_STOP)
                    except (ValueError, serial.SerialException, OSError):
                        self._drive_lost()
                self._emit("status", "stop sent")
            elif name == "source":
                self._set_source(int(command[1]))
            elif name == "test_duty":
                self._drive(DRIVE_TEST_DUTY, command[1])
            elif name == "ss_stop":
                self._drive(DRIVE_SS_STOP)
            elif name == "offset":
                self._drive(DRIVE_SS_OFFSET, command[1])
            elif name == "drive":
                self._drive(DRIVE_READ)
            elif name == "edge_clear":
                if self._edge_ok:
                    self._edge_job = None
                    self._transact(edge_payload(EDGE_CLEAR))
            elif name == "edge_read":
                self._edge_job = self._edge_reader() if self._edge_ok else None
                if self._edge_job is None:
                    self._emit("edge_log", {"error": "this firmware has no edge log (needs 1.134 or later)"})
            elif name == "fault":
                self._transact(command_payload(FAULT_ACK))
                if self._fault_ok:
                    self._transact(fault_payload(FAULT_CLEAR))
                    self._fault_next = 0.0
                self._emit("status", "fault clear sent")
            elif name == "mode":
                self._set_mode(int(command[1]), int(command[2]) if len(command) > 2 else 0)
        except (ValueError, serial.SerialException, OSError) as exc:
            self._emit("status", str(exc))

    def _drive_lost(self):
        self._drive_bad += 1
        if self._drive_bad >= 2 and not self._drive_seen:
            self._drive_ok = False

    def _set_source(self, code):
        """Send the speed input and take it only from the board's own reply."""
        error = "no reply"
        for _attempt in range(MODE_TRIES):
            if self._stop.is_set():
                return
            try:
                report = self._drive(DRIVE_SOURCE, code)
                if report["source"] == code or report["status"] != 0:
                    return
                error = "board stays on %s" % report["source_name"]
            except (ValueError, serial.SerialException, OSError) as exc:
                error = str(exc)
                self._clear_input()
        self._emit("source_failed", {"asked": code, "error": error})

    def _set_mode(self, code, request=0):
        """Send a mode and read back what the board runs. 0 only reads.

        A lost reply used to drop the command with no sign of it. Now it is sent
        again, and "mode_failed" tells the window when no try got an answer.
        """
        taken = code not in (1, 2, 3)
        if not taken:
            self._mode_code = code
            self._mode_req = request
            # The other mode has another speed register. The loop starts it again.
            self._stream_stop()
            self._board_mode = 0
        error = "no reply"
        for _attempt in range(MODE_TRIES):
            if self._stop.is_set():
                return
            try:
                if not taken:
                    status = self._transact(mode_payload(code))
                    parse_mode(status)
                    taken = True
                    time.sleep(0.04)
                self._read_mode()
                return
            except ValueError as exc:
                # The board answered but has no mode command, or cut it short.
                error = str(exc)
                self._clear_input()
            except (serial.SerialException, OSError) as exc:
                error = str(exc)
                self._clear_input()
        self._emit("mode_failed", {"asked": code, "request": request, "error": error})

    def _read_mode(self):
        report = parse_mode(self._transact(mode_payload(0)))
        report["asked"] = self._mode_code
        report["request"] = self._mode_req
        self._mode_ok = True
        busy = report["transition"] in MODE_BUSY
        self._board_mode = 0 if busy else report["active"]
        self._mode_watch = time.monotonic() + (MODE_BUSY_POLL_S if busy else MODE_POLL_S)
        self._emit("mode", report)

    def _poll_mode(self):
        if (self._mode_bad >= 2 and not self._mode_ok) or time.monotonic() < self._mode_watch:
            return
        self._mode_watch = time.monotonic() + MODE_BUSY_POLL_S
        try:
            self._read_mode()
        except ValueError:
            self._mode_bad += 1
        except (serial.SerialException, OSError, TypeError):
            # One lost reply. The next poll asks again.
            pass

    def _clear_input(self):
        """Drop a late or broken reply, so the next request does not read it as its own."""
        time.sleep(0.02)
        reset = getattr(self._ser, "reset_input_buffer", None)
        if reset is not None:
            reset()

    def _drive(self, cmd, value=None):
        """Send one drive command and report the reply. A refused set reports status 1."""
        report = parse_drive(self._transact(drive_payload(cmd, value)))
        self._drive_ok = True
        self._drive_seen = True
        report["cmd"] = int(cmd)
        self._emit("drive", report)
        return report

    def _probe_edge(self):
        """Ask for the firmware version once. An older image refuses user command 2."""
        self._edge_ok = False
        self._edge_job = None
        self._foc_hz = 0
        for _attempt in range(3):
            try:
                info = parse_edge_info(self._transact(edge_payload(EDGE_INFO)))
            except ValueError:
                break
            except (serial.SerialException, OSError):
                continue
            self._edge_ok = True
            self._foc_hz = int(info["speed_rate_hz"])
            self._emit("board_info", info)
            return
        self._emit("board_info", None)

    def _probe_fault(self):
        """An older image refuses user command 3. Then it is not asked again."""
        self._fault_ok = False
        for _attempt in range(3):
            try:
                record = parse_fault(self._transact(fault_payload(FAULT_READ)))
            except ValueError:
                return
            except (serial.SerialException, OSError):
                continue
            self._fault_ok = True
            self._emit("fault_record", record)
            return

    def _poll_fault(self):
        if not self._fault_ok or time.monotonic() < self._fault_next:
            return
        self._fault_next = time.monotonic() + FAULT_POLL_S
        try:
            self._emit("fault_record", parse_fault(self._transact(fault_payload(FAULT_READ))))
        except (ValueError, serial.SerialException, OSError):
            # One lost reply. The next poll asks again.
            pass

    def _edge_reader(self):
        """One request per step, so the poll and the speed commands keep running."""
        def ask(parse, payload, *extra):
            for attempt in range(3):
                try:
                    return parse(self._transact(payload), *extra)
                except (ValueError, serial.SerialException, OSError):
                    if attempt == 2:
                        raise

        info = ask(parse_edge_info, edge_payload(EDGE_INFO))
        yield None
        slots = []
        for index in range(info["slots_done"]):
            slot = ask(parse_edge_header, edge_payload(EDGE_HEADER, index))
            slot["rows"] = []
            yield None
            first = 0
            while first < info["rows_per_slot"]:
                count = min(EDGE_READ_MAX, info["rows_per_slot"] - first)
                slot["rows"] += ask(
                    parse_edge_rows, edge_payload(EDGE_ROWS, index, first, count), count, info["speed_rate_hz"])
                first += count
                yield None
            slots.append(slot)
        yield {"info": info, "slots": slots}

    def _edge_step(self):
        if self._edge_job is None or self._speed_pending():
            return
        try:
            done = next(self._edge_job)
        except (ValueError, serial.SerialException, OSError) as exc:
            done = {"error": str(exc)}
        if done is not None:
            self._edge_job = None
            self._emit("edge_log", done)

    def _poll(self):
        # If a speed edge arrived as we entered poll, bail — main loop will TX it.
        if self._speed_pending():
            return
        try:
            payload = self._transact(get_payload(POLL_REGS_TIME if self._edge_ok else POLL_REGS))
            sample = parse_poll(payload)
        except (ValueError, serial.SerialException, OSError) as exc:
            self._emit("status", str(exc))
            time.sleep(0.01)
            return
        sample["t"] = time.monotonic()
        if self._on_sample is not None:
            self._on_sample(sample)
        self._emit("sample", sample)
        # Prefer pending speed over optional drive/mode follow-ups (fall/rise latency).
        if self._speed_pending():
            return
        if self._drive_ok and time.monotonic() >= self._drive_next:
            self._drive_next = time.monotonic() + DRIVE_POLL_S
            try:
                self._drive(DRIVE_READ)
            except (ValueError, serial.SerialException, OSError):
                self._drive_lost()
        if self._speed_pending():
            return
        self._poll_fault()
        if self._speed_pending():
            return
        self._poll_mode()

    def _stream_update(self):
        """Start, change or stop the board's rpm stream. Speed commands go first."""
        if self._on_series is None or self._series_wanted is None or self._speed_pending():
            return
        if not self._series_wanted():
            self._stream_bad = 0
            self._stream_stop()
            return
        if self._board_mode == 0:
            return
        reg = STREAM_SPEED_REG.get(self._board_mode, 0)
        step = self._foc_hz * STREAM_STEP_MS // 1000
        if not 2 <= step <= 256:
            reg = 0
        if reg == self._stream_reg:
            return
        self._stream_stop()
        if reg == 0 or self._stream_bad >= STREAM_TRIES or time.monotonic() < self._stream_next:
            return
        self._stream_mark = self._stream_mark % 255 + 1
        self._stream_step = step
        self._stream_clock = StreamClock(self._foc_hz)
        self._framed = True
        self._stream_reg = reg
        try:
            reply = self._transact(stream_payload(reg, step, self._stream_mark))
            if not reply or reply[-1] != 0:
                raise ValueError("no data log")
            self._stream_bad = 0
        except (ValueError, serial.SerialException, OSError):
            # The log goes on with the polled rpm.
            self._stream_bad += 1
            self._stream_next = time.monotonic() + STREAM_RETRY_S
            self._stream_stop()

    def _stream_stop(self):
        if not self._framed:
            return
        self._stream_reg = 0
        for _attempt in range(2):
            try:
                self._transact(stream_payload(0, 0, 0))
                break
            except (ValueError, serial.SerialException, OSError):
                continue
        # The board sends the packet it was filling, then it is silent again.
        try:
            self._read_framed(0.02)
        except (serial.SerialException, OSError):
            pass
        self._framed = False
        self._rx.clear()

    def _take_stream(self, body):
        if self._stream_reg == 0:
            return
        found = parse_stream(body, self._stream_mark)
        if found is None:
            return
        tick, values = found
        wire_s = (4 + len(body)) * 10.0 / BAUD
        times = self._stream_clock.times(tick, len(values), self._stream_step, time.time(), wire_s)
        if times is not None:
            self._on_series(list(zip(times, values)))

    def _next_frame(self):
        """One whole packet out of the received bytes, or None."""
        while len(self._rx) >= 4:
            header = struct.unpack_from("<I", self._rx)[0]
            kind = packet_type(header)
            size = 4
            good = header_crc_ok(header) and kind in (DATA_PACKET, ACK, NACK)
            if good and kind != NACK:
                size += payload_length(header) + (2 if self._data_crc else 0)
                good = size <= FRAME_MAX
            if not good:
                del self._rx[0]
                if self._rx_bad_at is None:
                    self._rx_bad_at = time.monotonic()
                continue
            if len(self._rx) < size:
                return None
            body = bytes(self._rx[4:size])
            del self._rx[:size]
            return header, body
        return None

    def _read_framed(self, timeout):
        """Read a reply while the board also sends its stream. Stream packets go to the log."""
        deadline = time.monotonic() + max(timeout, 0.0)
        while True:
            packet = self._next_frame()
            if packet is not None:
                if packet_type(packet[0]) != DATA_PACKET:
                    return packet
                body = packet[1][:-2] if self._data_crc else packet[1]
                self._take_stream(body)
                continue
            now = time.monotonic()
            if now >= deadline or (self._rx_bad_at is not None and now >= self._rx_bad_at + DAMAGED_WAIT_S):
                # Very likely the reply was in the damaged bytes. Ask again, don't hold the link.
                return None
            chunk = self._ser.read(max(1, getattr(self._ser, "in_waiting", 0)))
            if chunk:
                self._rx.extend(chunk)

    def _transact(self, payload):
        # The board only speaks when asked. Bytes already here are a late reply to
        # an older request, and reading them would shift every answer by one.
        late = getattr(self._ser, "in_waiting", 0)
        if self._framed:
            if late:
                self._rx.extend(self._ser.read(late))
            while self._read_framed(0.0) is not None:
                pass
            self._rx_bad_at = None
        elif late:
            self._ser.read(late)
        self._write_request(payload)
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            reply = self._read_packet(deadline - time.monotonic())
            if reply is None:
                break
            kind, body = reply
            if packet_type(kind) == ACK:
                if self._data_crc and len(body) >= 2:
                    body = body[:-2]
                return body
            if packet_type(kind) == NACK:
                raise serial.SerialException("board nack %d" % ((kind >> 8) & 0xFF))
            if packet_type(kind) == DATA_PACKET:
                # A stream that an earlier session left on. The loop stops it.
                self._framed = True
        raise serial.SerialException("no reply")

    def _write(self, data):
        self._ser.write(data)
        self._ser.flush()

    def _write_request(self, payload):
        """Header first, then the MCP bytes.

        USART FIFO is off. The chip reads 4 header bytes, and the 1 ms tick
        arms the DMA for the rest. Bytes that follow the header in the same
        burst overrun that one-byte holding register and the chip drops them.
        """
        wire = payload
        if self._data_crc:
            wire = payload + b"\xCA\xFE"
        uart_tx.write_parts(self._write, struct.pack("<I", data_header(len(payload))), wire)

    def _read_packet(self, timeout):
        if self._framed:
            return self._read_framed(timeout)
        deadline = time.monotonic() + max(timeout, 0.0)
        header_bytes = self._read_exact(4, deadline)
        if header_bytes is None:
            return None
        header = struct.unpack("<I", header_bytes)[0]
        if not header_crc_ok(header):
            waiting = getattr(self._ser, "in_waiting", 0)
            if waiting:
                self._ser.read(waiting)
            return None
        kind = packet_type(header)
        if kind in (DATA_PACKET, ACK):
            length = payload_length(header)
            extra = 2 if self._data_crc else 0
            if length + extra == 0:
                return header, b""
            body = self._read_exact(length + extra, deadline)
            if body is None:
                return None
            return header, body
        return header, b""

    def _read_exact(self, count, deadline):
        buf = bytearray()
        while len(buf) < count:
            if time.monotonic() > deadline:
                return None
            chunk = self._ser.read(count - len(buf))
            if chunk:
                buf.extend(chunk)
        return bytes(buf)
