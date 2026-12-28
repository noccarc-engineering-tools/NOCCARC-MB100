"""Live mirror of Drive Link ASPEP poll samples for Studio watches.

Drive Link owns the UART. Studio never opens a second link — it reads this copy
and queues writable commands (e.g. speed_cmd) for Drive Link to send.

Display (Variables live / Watch value): 50-sample moving average.
Graph / Log: use get_raw() — latest sample, not averaged.
"""

from __future__ import annotations

import collections
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

# Telemetry from link.parse_poll (numeric only; skip fault text).
MONITOR_FIELDS: Tuple[Tuple[str, str, str], ...] = (
    ("rpm", "dl.rpm", "rpm"),
    ("speed_ref", "dl.speed_ref", "rpm"),
    ("ramp_rpm", "dl.ramp_rpm", "rpm"),
    ("speed_wired", "dl.speed_wired", "rpm"),  # last rpm actually TX'd on ASPEP
    ("ia", "dl.ia", "A"),
    ("ib", "dl.ib", "A"),
    ("ic", "dl.ic", "A"),
    ("id", "dl.id", "A"),
    ("iq", "dl.iq", "A"),
    ("vbus", "dl.vbus", "V"),
    ("temp", "dl.temp", "C"),
    ("power", "dl.power", "W"),
    ("current", "dl.current", "A"),  # Macawi: peak motor current of the last turn
    ("faults", "dl.faults", ""),
    ("mode", "dl.mode", ""),  # read from the board: 1 six-step, 2 Hall FOC, 3 sensorless
    ("fall_target_rpm", "dl.fall_target_rpm", "rpm"),
    ("fall_i_cmd_ma", "dl.fall_i_cmd_ma", "mA"),
    ("fall_v_mv", "dl.fall_v_mv", "mV"),
    ("fall_shunt_ma", "dl.fall_shunt_ma", "mA"),
    ("fall_chart", "dl.fall_chart", ""),
    ("fall_brake", "dl.fall_brake", ""),
    ("fall_allow", "dl.fall_allow", ""),
    ("fall_on", "dl.fall_on", ""),
    ("fall_hold", "dl.fall_hold", ""),
    ("fall_pulse", "dl.fall_pulse", ""),
    ("fall_speed_rpm", "dl.fall_speed_rpm", "rpm"),
    ("fall_ref_rpm", "dl.fall_ref_rpm", "rpm"),
    ("fall_chart_target_rpm", "dl.fall_chart_target_rpm", "rpm"),
    ("fall_chart_mv", "dl.fall_chart_mv", "mV"),
    ("fall_bemf_mv", "dl.fall_bemf_mv", "mV"),
    ("fall_floor_mv", "dl.fall_floor_mv", "mV"),
    ("fall_ceil_mv", "dl.fall_ceil_mv", "mV"),
    ("fall_vbus_mv", "dl.fall_vbus_mv", "mV"),
    ("fall_duty", "dl.fall_duty", "count"),
    ("fall_p_mv", "dl.fall_p_mv", "mV"),
    ("fall_i_out_mv", "dl.fall_i_out_mv", "mV"),
    ("fall_want_rev", "dl.fall_want_rev", ""),
    ("fall_at_short", "dl.fall_at_short", ""),
    ("fall_sync", "dl.fall_sync", ""),
    ("fall_rise", "dl.fall_rise", ""),
    ("fall_pair", "dl.fall_pair", ""),
    ("fall_blank", "dl.fall_blank", ""),
    ("fall_hall", "dl.fall_hall", ""),
    ("fall_step", "dl.fall_step", ""),
)

# Commands Studio may queue; Drive Link drains and sends on its UART.
WRITE_FIELDS: Tuple[Tuple[str, str, str], ...] = (
    ("speed_cmd", "dl.speed_cmd", "rpm"),
)

# Distinct speed_cmd edges kept until Drive Link drains (professional step FIFO).
SPEED_EDGE_FIFO_MAX = 8

# Back-compat alias used by older callers.
DRIVE_FIELDS: Tuple[Tuple[str, str, str], ...] = MONITOR_FIELDS

MA_WINDOW = 50
# A code, not a measurement. The mean of 2 and 3 is not a mode.
NO_AVERAGE = ("mode",)

_lock = threading.Lock()
_buffers: Dict[str, Deque[float]] = {}
_avg: Dict[str, float] = {}
_raw: Dict[str, float] = {}
_t_host: float = 0.0
_connected_hint: bool = False
# Latest pending write per key (non-speed keys / status).
_pending: Dict[str, float] = {}
# Distinct speed_cmd edges (mid steps not wasted before drain).
_speed_edges: Deque[float] = collections.deque()
# Last commanded / echoed value for writable keys (UI + graph) — host intent.
_echo: Dict[str, float] = {}
# Optional wake callbacks (Drive Link owner) — fire after queue so UART drains ASAP.
_write_wake: List = []
# Mode the board reports, by name, with the host time it was first seen.
_modes: Deque[Tuple[float, str]] = collections.deque(maxlen=500)


def catalog() -> List[Tuple[str, str, str]]:
    """Monitor fields only (legacy name). Prefer catalog_monitor()."""
    return list(MONITOR_FIELDS)


def catalog_monitor() -> List[Tuple[str, str, str]]:
    return list(MONITOR_FIELDS)


def catalog_write() -> List[Tuple[str, str, str]]:
    return list(WRITE_FIELDS)


def is_write_key(key: str) -> bool:
    return any(k == key for k, _d, _u in WRITE_FIELDS)


def is_monitor_key(key: str) -> bool:
    return any(k == key for k, _d, _u in MONITOR_FIELDS)


def _mean(buf: Deque[float]) -> Optional[float]:
    if not buf:
        return None
    return float(sum(buf) / len(buf))


def publish(sample: Dict[str, Any], t_host: Optional[float] = None) -> None:
    """Drive Link calls this on each successful poll sample."""
    global _t_host, _connected_hint
    now = time.time() if t_host is None else float(t_host)
    with _lock:
        for key, _disp, _unit in MONITOR_FIELDS:
            if key not in sample:
                continue
            try:
                raw = float(sample[key])
            except (TypeError, ValueError):
                continue
            buf = _buffers.get(key)
            if buf is None:
                buf = collections.deque(maxlen=1 if key in NO_AVERAGE else MA_WINDOW)
                _buffers[key] = buf
            buf.append(raw)
            _raw[key] = raw
            avg = _mean(buf)
            if avg is not None:
                _avg[key] = avg
        _t_host = now
        _connected_hint = True


def mark_disconnected() -> None:
    global _connected_hint
    with _lock:
        _connected_hint = False
        _pending.clear()
        _speed_edges.clear()
        for box in (_buffers, _avg, _raw):
            box.pop("mode", None)
        _add_mode("")


def _add_mode(name: str) -> None:
    """Caller holds the lock. "" is not known, e.g. the cable is out."""
    if (_modes[-1][1] if _modes else "") != name:
        _modes.append((time.time(), name))


def note_mode(name: str) -> None:
    """Drive Link calls this with the mode the board reports, not the one picked."""
    with _lock:
        _add_mode(str(name or ""))


def mode_log(t_start: Optional[float] = None) -> List[Tuple[float, str]]:
    """Mode at t_start and every change after it, as (host time, name)."""
    with _lock:
        rows = list(_modes)
    if t_start is None:
        return rows
    before = [row for row in rows if row[0] <= t_start]
    first = [(t_start, before[-1][1] if before else "")]
    return first + [row for row in rows if row[0] > t_start]


def reset() -> None:
    """A new driver connects: values of the last one must not stay on screen."""
    global _t_host
    with _lock:
        _buffers.clear()
        _avg.clear()
        _raw.clear()
        _add_mode("")
        _t_host = 0.0


def forget(*keys: str) -> None:
    """The driver does not have these values any more, e.g. no rpm command in DAC in."""
    with _lock:
        for key in keys:
            _buffers.pop(key, None)
            _avg.pop(key, None)
            _raw.pop(key, None)


def note_wired(rpm: float) -> None:
    """Drive Link calls this when ASPEP has actually sent the speed setpoint."""
    try:
        v = float(rpm)
    except (TypeError, ValueError):
        return
    with _lock:
        _raw["speed_wired"] = v
        buf = _buffers.get("speed_wired")
        if buf is None:
            buf = collections.deque(maxlen=MA_WINDOW)
            _buffers["speed_wired"] = buf
        buf.append(v)
        avg = _mean(buf)
        if avg is not None:
            _avg["speed_wired"] = avg


def snapshot() -> Dict[str, float]:
    """Monitor display values (MA50) plus writable echoes."""
    with _lock:
        out = dict(_avg)
        out.update(_echo)
        return out


def get(key: str) -> Optional[float]:
    """Monitor display: MA50 for telemetry; last echo for write keys."""
    with _lock:
        if is_write_key(key):
            if key not in _echo:
                return None
            return float(_echo[key])
        if key not in _avg:
            return None
        return float(_avg[key])


def get_raw(key: str) -> Optional[float]:
    """Graph / Log: latest raw sample (no average); echo for write keys."""
    with _lock:
        if is_write_key(key):
            if key not in _echo:
                return None
            return float(_echo[key])
        if key not in _raw:
            return None
        return float(_raw[key])


def get_raw_last(key: str) -> Optional[float]:
    return get_raw(key)


def on_write_wake(callback) -> None:
    """Register Drive Link owner to wake when Studio queues a write."""
    if callback is None or callback in _write_wake:
        return
    _write_wake.append(callback)


def clear_write_wake() -> None:
    _write_wake.clear()


def request_write(key: str, value: float) -> None:
    """Studio queues a Drive Link command.

    speed_cmd: edge FIFO (distinct steps kept, max SPEED_EDGE_FIFO_MAX).
    Other keys: latest-wins pending.
    Echo updates immediately (host intent); use dl.speed_wired for on-wire time.
    """
    if not is_write_key(key):
        raise ValueError("not a writable Drive Link field: %s" % key)
    v = float(value)
    with _lock:
        _echo[key] = v
        if key == "speed_cmd":
            if not _speed_edges or abs(float(_speed_edges[-1]) - v) >= 0.5:
                if len(_speed_edges) >= SPEED_EDGE_FIFO_MAX:
                    _speed_edges.popleft()
                _speed_edges.append(v)
        else:
            _pending[key] = v
        wake = list(_write_wake)
    for cb in wake:
        try:
            cb()
        except Exception:
            pass


def drain_writes() -> List[Tuple[str, float]]:
    """Drive Link owner takes pending edges/commands (clears queues)."""
    with _lock:
        items: List[Tuple[str, float]] = [
            ("speed_cmd", float(rpm)) for rpm in _speed_edges
        ]
        _speed_edges.clear()
        items.extend(list(_pending.items()))
        _pending.clear()
    return items


def pending_count() -> int:
    with _lock:
        return len(_pending) + len(_speed_edges)


def last_update_age_s() -> float:
    with _lock:
        if not _avg and not _echo:
            return 1e9
        return max(0.0, time.time() - _t_host)


def is_fresh(max_age_s: float = 2.0) -> bool:
    return last_update_age_s() <= max_age_s


def status_text() -> str:
    age = last_update_age_s()
    with _lock:
        n = len(_avg)
        hint = _connected_hint
        fill = 0
        if _buffers:
            fill = max(len(b) for b in _buffers.values())
        n_write = len(WRITE_FIELDS)
        n_pend = len(_pending) + len(_speed_edges)
    if n == 0 and not hint:
        return "Drive Link mirror empty (connect Drive Link)"
    base = ""
    if age > 2.0 and n:
        base = "Drive Link mirror stale (%.1fs) · monitor MA%d" % (age, MA_WINDOW)
    elif hint:
        base = "Drive Link mirror live (%d fields) · monitor MA%d (%d/%d) · graph raw" % (
            n, MA_WINDOW, fill, MA_WINDOW
        )
    else:
        base = "Drive Link mirror (%d fields) · monitor MA%d" % (n, MA_WINDOW)
    if n_pend:
        return "%s · %d write pending · %d writable" % (base, n_pend, n_write)
    return "%s · %d writable" % (base, n_write)
