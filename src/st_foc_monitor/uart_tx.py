"""Python wrapper for the C UART header-then-payload write."""

from __future__ import annotations

import ctypes
import functools
import sys
from pathlib import Path
from typing import Callable

_WRITE = ctypes.CFUNCTYPE(
    ctypes.c_int,
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_uint8),
    ctypes.c_uint32,
)


def dll_path() -> Path:
    """native/uart_tx.dll on Windows, native/uart_tx.so on Linux."""
    ext = ".dll" if sys.platform == "win32" else ".so"
    return Path(__file__).resolve().parent / "native" / ("uart_tx" + ext)


@functools.lru_cache(maxsize=None)
def load():
    """Loaded once. Looking for the file on every message cost the app time."""
    path = dll_path()
    if not path.is_file():
        raise FileNotFoundError("UART write library is missing: %s" % path)
    lib = ctypes.CDLL(str(path))
    lib.uart_tx_write.argtypes = [
        _WRITE,
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_uint32,
    ]
    lib.uart_tx_write.restype = ctypes.c_int
    lib.uart_tx_gap_us.argtypes = []
    lib.uart_tx_gap_us.restype = ctypes.c_uint32
    return lib


def gap_us() -> int:
    return int(load().uart_tx_gap_us())


def write_parts(write_fn: Callable[[bytes], None], header: bytes, payload: bytes) -> None:
    """Write the header, wait in C, then write the payload. write_fn sends bytes."""
    header = bytes(header)
    payload = bytes(payload) if payload else b""
    if not header:
        raise ValueError("UART header is empty")
    box = {"err": None}

    def on_write(_user, data, size):
        try:
            write_fn(ctypes.string_at(data, int(size)))
            return 0
        except Exception as exc:
            box["err"] = exc
            return 1

    callback = _WRITE(on_write)
    header_buf = (ctypes.c_uint8 * len(header)).from_buffer_copy(header)
    if payload:
        payload_buf = (ctypes.c_uint8 * len(payload)).from_buffer_copy(payload)
        payload_ptr = ctypes.cast(payload_buf, ctypes.POINTER(ctypes.c_uint8))
        payload_len = len(payload)
    else:
        payload_buf = None
        payload_ptr = None
        payload_len = 0
    rc = load().uart_tx_write(
        callback,
        None,
        ctypes.cast(header_buf, ctypes.POINTER(ctypes.c_uint8)),
        ctypes.c_uint32(len(header)),
        payload_ptr,
        ctypes.c_uint32(payload_len),
    )
    # Keep the buffers alive until the C call returns.
    del header_buf, payload_buf, callback
    if box["err"] is not None:
        raise box["err"]
    if rc != 0:
        raise OSError("UART write failed (%d)" % rc)
