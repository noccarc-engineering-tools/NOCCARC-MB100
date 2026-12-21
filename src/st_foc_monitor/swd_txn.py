"""Python wrapper around the C SWD transaction thread."""

from __future__ import annotations

import ctypes
import sys
from pathlib import Path
from typing import Callable, List, Optional, Sequence, Tuple

_IO = ctypes.CFUNCTYPE(
    ctypes.c_int,
    ctypes.c_void_p,
    ctypes.c_uint32,
    ctypes.POINTER(ctypes.c_uint8),
    ctypes.c_uint32,
)

_LIVE = {}


def dll_path() -> Path:
    """native/swd_txn_pace.dll on Windows, native/swd_txn_pace.so on Linux."""
    ext = ".dll" if sys.platform == "win32" else ".so"
    return Path(__file__).resolve().parent / "native" / ("swd_txn_pace" + ext)


def load():
    path = dll_path()
    if not path.is_file():
        raise FileNotFoundError("SWD transaction library is missing: %s" % path)
    lib = ctypes.CDLL(str(path))
    lib.swd_txn_open.argtypes = [_IO, _IO, ctypes.c_void_p]
    lib.swd_txn_open.restype = ctypes.c_void_p
    lib.swd_txn_close.argtypes = [ctypes.c_void_p]
    lib.swd_txn_close.restype = None
    lib.swd_txn_write.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.c_char_p,
        ctypes.c_uint32,
    ]
    lib.swd_txn_write.restype = ctypes.c_int
    lib.swd_txn_post_auto.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.c_char_p,
        ctypes.c_uint32,
    ]
    lib.swd_txn_post_auto.restype = ctypes.c_int
    lib.swd_txn_read.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_uint32,
    ]
    lib.swd_txn_read.restype = ctypes.c_int
    lib.swd_txn_read_many.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_uint32,
    ]
    lib.swd_txn_read_many.restype = ctypes.c_int
    lib.swd_txn_stats.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_uint32),
    ]
    lib.swd_txn_stats.restype = None
    return lib


class Engine:
    """One C worker. read_fn and write_fn perform the probe transfer."""

    def __init__(self, read_fn: Callable[[int, int], bytes], write_fn: Callable[[int, bytes], None]):
        self._read_fn = read_fn
        self._write_fn = write_fn
        self._lib = load()
        self._key = id(self)
        _LIVE[self._key] = self
        self._read_cb = _IO(self._on_read)
        self._write_cb = _IO(self._on_write)
        self._handle = self._lib.swd_txn_open(
            self._read_cb, self._write_cb, ctypes.c_void_p(self._key)
        )
        if not self._handle:
            _LIVE.pop(self._key, None)
            raise OSError("swd_txn_open failed")

    def close(self) -> None:
        handle = self._handle
        self._handle = None
        if handle:
            self._lib.swd_txn_close(handle)
        _LIVE.pop(self._key, None)

    def post_auto(self, addr: int, data: bytes) -> None:
        """Queue one step, including a repeat. The C worker sends each one. This call does not wait."""
        raw = bytes(data)
        rc = self._lib.swd_txn_post_auto(
            self._handle, ctypes.c_uint32(addr), raw, ctypes.c_uint32(len(raw))
        )
        if rc != 0:
            raise OSError("SWD command post failed (%d)" % rc)

    def write(self, addr: int, data: bytes) -> None:
        raw = bytes(data)
        rc = self._lib.swd_txn_write(
            self._handle, ctypes.c_uint32(addr), raw, ctypes.c_uint32(len(raw))
        )
        if rc != 0:
            raise OSError("SWD command write failed (%d)" % rc)

    def read(self, addr: int, size: int) -> bytes:
        buf = (ctypes.c_uint8 * size)()
        rc = self._lib.swd_txn_read(self._handle, ctypes.c_uint32(addr), buf, ctypes.c_uint32(size))
        if rc != 0:
            raise OSError("SWD read failed (%d)" % rc)
        return bytes(buf)

    def read_many(self, reqs: Sequence[Tuple[int, int]]) -> List[bytes]:
        count = len(reqs)
        if count == 0:
            return []
        addrs = (ctypes.c_uint32 * count)(*[int(a) for a, _s in reqs])
        sizes = (ctypes.c_uint32 * count)(*[int(s) for _a, s in reqs])
        total = sum(int(s) for _a, s in reqs)
        dst = (ctypes.c_uint8 * total)()
        rc = self._lib.swd_txn_read_many(
            self._handle, addrs, sizes, ctypes.c_uint32(count), dst, ctypes.c_uint32(total)
        )
        if rc != 0:
            raise OSError("SWD read record failed (%d)" % rc)
        out = []
        offset = 0
        raw = bytes(dst)
        for _addr, size in reqs:
            size = int(size)
            out.append(raw[offset : offset + size])
            offset += size
        return out

    def stats(self):
        writes = ctypes.c_uint32()
        reads = ctypes.c_uint32()
        queued_writes = ctypes.c_uint32()
        queued_reads = ctypes.c_uint32()
        read_fails = ctypes.c_uint32()
        self._lib.swd_txn_stats(
            self._handle,
            ctypes.byref(writes),
            ctypes.byref(reads),
            ctypes.byref(queued_writes),
            ctypes.byref(queued_reads),
            ctypes.byref(read_fails),
        )
        return {
            "writes": int(writes.value),
            "reads": int(reads.value),
            "queued_writes": int(queued_writes.value),
            "queued_reads": int(queued_reads.value),
            "read_fails": int(read_fails.value),
        }

    @staticmethod
    def _host(user) -> Optional["Engine"]:
        if user is None:
            return None
        return _LIVE.get(int(user))

    @staticmethod
    def _on_read(user, addr, buf, size):
        host = Engine._host(user)
        if host is None:
            return 1
        try:
            data = host._read_fn(int(addr), int(size))
        except Exception:
            return 1
        if data is None or len(data) < int(size):
            return 1
        for i in range(int(size)):
            buf[i] = data[i]
        return 0

    @staticmethod
    def _on_write(user, addr, buf, size):
        host = Engine._host(user)
        if host is None:
            return 1
        try:
            host._write_fn(int(addr), ctypes.string_at(buf, int(size)))
        except Exception:
            return 1
        return 0
