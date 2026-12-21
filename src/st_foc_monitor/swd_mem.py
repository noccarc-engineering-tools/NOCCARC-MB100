"""ST-Link SWD memory access for the Studio workbench.

Uses pyOCD when installed. Writes are gated to RAM-class windows for the
selected MCU target (F405 / H743 / H753 / STSPIN G4).
"""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import List, Optional, Sequence, Tuple

import swd_txn
import targets


class SwdError(RuntimeError):
    pass


# Requested SWD clock. pyOCD's V2 table programs the top step (divisor 0, 4.6 MHz)
# only when the request is at least 4.6 MHz. A 4 MHz request selects 1.8 MHz.
# pyOCD's default is 1 MHz when this is omitted.
SWD_CLOCK_HZ = 4_600_000
# Tried only after open() fails at SWD_CLOCK_HZ. A missing probe does not step down.
SWD_CLOCK_FALLBACK_HZ = (1_800_000, 950_000)


def format_swd_hz(hz: int) -> str:
    """Short label for the status line. 4600000 -> '4.6 MHz'."""
    hz = int(hz)
    if hz >= 1_000_000:
        mhz = hz / 1_000_000.0
        if abs(mhz - round(mhz)) < 1e-6:
            return "%d MHz" % int(round(mhz))
        return "%.1f MHz" % mhz
    if hz >= 1000:
        return "%d kHz" % int(round(hz / 1000.0))
    return "%d Hz" % hz


# Recent reads. This many failures in the window drop 4.6 MHz to 1.8 MHz.
READ_FAIL_WINDOW = 32
READ_FAIL_EASE = 8

# Symbols this close share one USB read. A wider hole keeps its own read.
READ_GAP_MAX = 16
# One ST-Link memory command. Word-aligned, under a 255-byte frame.
READ_BLOCK_MAX = 252


def _align_span(start: int, end: int) -> Tuple[int, int]:
    """Word-aligned (base, byte length) covering [start, end)."""
    base = start & ~3
    span_end = (end + 3) & ~3
    return base, span_end - base


def coalesce_word_reads(
    reqs: Sequence[Tuple[int, int]],
    word_allowed,
) -> Tuple[List[Tuple[int, int]], List[Tuple[int, int, int]]]:
    """Pack watched addresses into as few probe reads as the gaps allow.

    Symbols within READ_GAP_MAX bytes share one aligned block, then each symbol
    is sliced back out. A wider gap stays its own read, same width as before.
    Returns probe requests and, in the original request order, (probe index, offset, size).
    """
    n = len(reqs)
    if n == 0:
        return [], []
    order = sorted(range(n), key=lambda i: (int(reqs[i][0]), i))
    groups: List[List[Tuple[int, int, int]]] = []
    for i in order:
        addr, size = int(reqs[i][0]), int(reqs[i][1])
        if not groups:
            groups.append([(addr, size, i)])
            continue
        group = groups[-1]
        start = min(item[0] for item in group)
        end = max(item[0] + item[1] for item in group)
        gap = addr - end
        if gap < 0:
            gap = 0
        _base, span = _align_span(min(start, addr), max(end, addr + size))
        if gap <= READ_GAP_MAX and 0 < span <= READ_BLOCK_MAX:
            group.append((addr, size, i))
        else:
            groups.append([(addr, size, i)])

    packed: List[Tuple[int, int]] = []
    slices: List[Optional[Tuple[int, int, int]]] = [None] * n

    def alone(addr: int, size: int, idx: int) -> None:
        packed.append((addr, size))
        slices[idx] = (len(packed) - 1, 0, size)

    for group in groups:
        if len(group) == 1:
            alone(group[0][0], group[0][1], group[0][2])
            continue
        start = min(item[0] for item in group)
        end = max(item[0] + item[1] for item in group)
        base, span = _align_span(start, end)
        words_ok = (
            span >= 4
            and (span % 4) == 0
            and all(word_allowed(word) for word in range(base, base + span, 4))
        )
        if not words_ok:
            for addr, size, idx in group:
                alone(addr, size, idx)
            continue
        packed.append((base, span))
        probe_idx = len(packed) - 1
        for addr, size, idx in group:
            slices[idx] = (probe_idx, addr - base, size)
    return packed, slices  # type: ignore[return-value]


def address_allowed(
    addr: int,
    size: int,
    write: bool,
    target_label: str = targets.DEFAULT_LABEL,
) -> Tuple[bool, str]:
    return targets.address_allowed(addr, size, write, targets.by_label(target_label))


class SwdSession:
    """Thin pyOCD session. One probe, one target thread-safe lock."""

    def __init__(self):
        self._session = None
        self._target = None
        self._lock = threading.RLock()
        self._probe_id = None
        self._mcu = targets.by_label(targets.DEFAULT_LABEL)
        self._connected_pyocd_id = None
        self._swd_hz = None
        self._swd_clock_note = ""
        # C worker (swd_txn.dll). Python only performs the probe transfer.
        self._engine = None
        # One entry per probe write, stamped when that write returns.
        self._leaves = deque()
        self._leave_lock = threading.Lock()
        self._read_window = deque(maxlen=READ_FAIL_WINDOW)
        self._clock_eased = False

    @property
    def connected(self) -> bool:
        return self._target is not None

    @property
    def mcu_label(self) -> str:
        return self._mcu.label

    @property
    def connected_pyocd_id(self) -> Optional[str]:
        return self._connected_pyocd_id

    @property
    def swd_hz(self) -> Optional[int]:
        """Clock passed to pyOCD for this session. None when disconnected."""
        return self._swd_hz

    @property
    def swd_clock_note(self) -> str:
        """Empty when the requested 4.6 MHz open succeeded."""
        return self._swd_clock_note

    def connect(self, target_label: str = targets.DEFAULT_LABEL, unique_id: Optional[str] = None):
        try:
            from pyocd.core.helpers import ConnectHelper
        except ImportError as exc:
            raise SwdError(
                "pyocd is not installed. Run: pip install pyocd"
            ) from exc

        mcu = targets.by_label(target_label)
        self.disconnect()
        last_exc = None
        used_id = None
        used_hz = None
        # 4.6 MHz first (V2 divisor 0). Lower clocks run only after every target id fails to open.
        for hz in (SWD_CLOCK_HZ,) + SWD_CLOCK_FALLBACK_HZ:
            opened = False
            for pyocd_id in targets.connect_ids(mcu):
                options = {"target_override": pyocd_id, "frequency": int(hz)}
                session = None
                try:
                    try:
                        session = ConnectHelper.session_with_chosen_probe(
                            unique_id=unique_id,
                            options=options,
                            blocking=False,
                        )
                    except TypeError:
                        session = ConnectHelper.session_with_chosen_probe(
                            unique_id=unique_id,
                            target_override=pyocd_id,
                            frequency=int(hz),
                        )
                    if session is None:
                        raise SwdError(
                            "No ST-Link probe found. Close STM Studio / CubeIDE debug first."
                        )
                    session.open()
                    self._session = session
                    self._target = session.board.target
                    self._probe_id = unique_id
                    self._mcu = mcu
                    used_id = pyocd_id
                    used_hz = int(hz)
                    opened = True
                    break
                except SwdError:
                    raise
                except Exception as exc:
                    last_exc = exc
                    if session is not None:
                        try:
                            session.close()
                        except Exception:
                            pass
                    continue
            if opened:
                break
        if self._target is None:
            raise SwdError(
                "ST-Link open failed for %s at %s (tried %s): %s"
                % (
                    mcu.label,
                    ", ".join(format_swd_hz(hz) for hz in (SWD_CLOCK_HZ,) + SWD_CLOCK_FALLBACK_HZ),
                    ", ".join(targets.connect_ids(mcu)),
                    last_exc,
                )
            )
        self._connected_pyocd_id = used_id
        self._swd_hz = used_hz
        if used_hz == SWD_CLOCK_HZ:
            self._swd_clock_note = ""
        else:
            self._swd_clock_note = "%s open failed" % format_swd_hz(SWD_CLOCK_HZ)
        try:
            self._start_worker()
        except SwdError:
            self.disconnect()
            raise

    def disconnect(self):
        self._stop_worker()
        with self._lock:
            session = self._session
            self._session = None
            self._target = None
            self._swd_hz = None
            self._swd_clock_note = ""
            self._clock_eased = False
            self._read_window.clear()
            if session is not None:
                try:
                    session.close()
                except Exception:
                    pass

    def txn_stats(self):
        """Completed command writes and variable reads. No pacing counters."""
        if self._engine is None:
            return {
                "writes": 0,
                "reads": 0,
                "queued_writes": 0,
                "queued_reads": 0,
                "read_fails": 0,
            }
        return self._engine.stats()

    def _record_read(self, ok: bool) -> None:
        """One probe read finished. Repeated failures at 4.6 MHz drop the wire to 1.8 MHz."""
        self._read_window.append(0 if ok else 1)
        if ok or self._clock_eased or self._swd_hz != SWD_CLOCK_HZ:
            return
        if sum(self._read_window) < READ_FAIL_EASE:
            return
        self._ease_swd_clock()

    def _ease_swd_clock(self) -> None:
        session = self._session
        probe = getattr(session, "probe", None) if session is not None else None
        if probe is None or not hasattr(probe, "set_clock"):
            return
        try:
            probe.set_clock(SWD_CLOCK_FALLBACK_HZ[0])
        except Exception:
            return
        self._swd_hz = SWD_CLOCK_FALLBACK_HZ[0]
        self._swd_clock_note = "%s reads were failing, wire is %s" % (
            format_swd_hz(SWD_CLOCK_HZ),
            format_swd_hz(SWD_CLOCK_FALLBACK_HZ[0]),
        )
        self._clock_eased = True

    def _start_worker(self):
        try:
            self._engine = swd_txn.Engine(self._bridge_read, self._bridge_write)
        except Exception as exc:
            raise SwdError("SWD transaction library: %s" % exc) from exc

    def _stop_worker(self):
        engine = self._engine
        self._engine = None
        if engine is not None:
            engine.close()
        with self._leave_lock:
            self._leaves.clear()

    def _bridge_read(self, addr: int, size: int) -> bytes:
        try:
            data = bytes(self._read_unlocked(addr, size))
        except Exception:
            self._record_read(False)
            raise
        self._record_read(True)
        return data

    def _bridge_write(self, addr: int, data: bytes) -> None:
        if self._target is None:
            raise SwdError("SWD not connected")
        payload = bytes(data)
        self._target.write_memory_block8(int(addr), list(payload))
        # The probe call has returned, so this command has left.
        left_at = time.time()
        with self._leave_lock:
            self._leaves.append((left_at, int(addr), payload))

    def take_command_leaves(self) -> List[Tuple[float, int, bytes]]:
        """Command-leave stamps since the last take. Time is when the probe write returned."""
        with self._leave_lock:
            items = list(self._leaves)
            self._leaves.clear()
            return items

    def _engine_or_raise(self):
        if self._engine is None:
            raise SwdError("SWD not connected")
        return self._engine

    def read_memory(self, addr: int, size: int) -> bytes:
        ok, reason = address_allowed(addr, size, write=False, target_label=self._mcu.label)
        if not ok:
            raise SwdError(reason)
        try:
            return self._engine_or_raise().read(addr, size)
        except OSError as exc:
            raise SwdError(str(exc)) from exc

    def read_many(self, reqs: Sequence[Tuple[int, int]]) -> List[bytes]:
        """Read several symbols. A command write queued mid-record runs before the next symbol.

        Symbols within 16 bytes share one aligned block read, then each is sliced back.
        A wider gap stays its own read.
        """
        if not reqs:
            return []
        for addr, size in reqs:
            ok, reason = address_allowed(addr, size, write=False, target_label=self._mcu.label)
            if not ok:
                raise SwdError(reason)

        def word_allowed(word_addr: int) -> bool:
            ok_word, _reason = address_allowed(
                word_addr, 4, write=False, target_label=self._mcu.label
            )
            return ok_word

        packed, slices = coalesce_word_reads(reqs, word_allowed)
        try:
            blobs = self._engine_or_raise().read_many(packed)
        except OSError as exc:
            raise SwdError(str(exc)) from exc
        out: List[bytes] = []
        for idx, offset, size in slices:
            blob = blobs[idx]
            out.append(bytes(blob[offset : offset + size]))
        return out

    def _read_unlocked(self, addr: int, size: int):
        """Prefer word/halfword APIs when aligned — fewer DAP transfers than block8."""
        tgt = self._target
        if size == 4 and (addr & 3) == 0 and hasattr(tgt, "read32"):
            word = int(tgt.read32(addr)) & 0xFFFFFFFF
            return bytes(
                (
                    word & 0xFF,
                    (word >> 8) & 0xFF,
                    (word >> 16) & 0xFF,
                    (word >> 24) & 0xFF,
                )
            )
        if (
            size > 4
            and (addr & 3) == 0
            and (size & 3) == 0
            and hasattr(tgt, "read_memory_block32")
        ):
            words = tgt.read_memory_block32(addr, size // 4)
            out = bytearray()
            for word in words:
                value = int(word) & 0xFFFFFFFF
                out.extend(
                    (
                        value & 0xFF,
                        (value >> 8) & 0xFF,
                        (value >> 16) & 0xFF,
                        (value >> 24) & 0xFF,
                    )
                )
            return bytes(out)
        if size == 2 and (addr & 1) == 0 and hasattr(tgt, "read16"):
            half = int(tgt.read16(addr)) & 0xFFFF
            return bytes((half & 0xFF, (half >> 8) & 0xFF))
        if size == 1 and hasattr(tgt, "read8"):
            return bytes((int(tgt.read8(addr)) & 0xFF,))
        return tgt.read_memory_block8(addr, size)

    def post_command(self, addr: int, data: bytes) -> None:
        """Automated command. Returns before the probe write. Each posted step is kept, including a repeat."""
        ok, reason = address_allowed(addr, len(data), write=True, target_label=self._mcu.label)
        if not ok:
            raise SwdError(reason)
        try:
            self._engine_or_raise().post_auto(addr, data)
        except OSError as exc:
            raise SwdError(str(exc)) from exc

    def write_memory(self, addr: int, data: bytes):
        """Command write. Queued ahead of reads, with no added wait."""
        ok, reason = address_allowed(addr, len(data), write=True, target_label=self._mcu.label)
        if not ok:
            raise SwdError(reason)
        try:
            self._engine_or_raise().write(addr, data)
        except OSError as exc:
            raise SwdError(str(exc)) from exc


def list_probes():
    try:
        from pyocd.core.helpers import ConnectHelper
    except ImportError:
        return []
    try:
        probes = ConnectHelper.get_all_connected_probes(blocking=False)
    except Exception:
        return []
    out = []
    for probe in probes:
        uid = getattr(probe, "unique_id", None) or str(probe)
        desc = getattr(probe, "description", "ST-Link")
        out.append("%s | %s" % (uid, desc))
    return out
