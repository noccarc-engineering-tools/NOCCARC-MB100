"""Realtime helpers for Studio 1 kHz capture: process/thread priority + paced loop.

Windows: HIGH_PRIORITY_CLASS for the process, TIME_CRITICAL for the capture thread.
This improves scheduling; it is not a hard realtime guarantee (ST-Link + USB still dominate).
"""

from __future__ import annotations

import os
import sys
import threading
import time
from typing import Optional, Tuple


_PRIOR_CLASS = None
_BOOSTED = False


def boost_process() -> Tuple[bool, str]:
    """Raise this process priority. Returns (ok, note)."""
    global _PRIOR_CLASS, _BOOSTED
    # Prefer psutil (already pulled in by pyocd); fall back to Win32 API.
    try:
        import psutil

        proc = psutil.Process()
        if _PRIOR_CLASS is None:
            _PRIOR_CLASS = proc.nice()
        if sys.platform == "win32":
            proc.nice(psutil.HIGH_PRIORITY_CLASS)
            _BOOSTED = True
            return True, "HIGH_PRIORITY_CLASS"
        proc.nice(-10)
        _BOOSTED = True
        return True, "nice -10"
    except Exception:
        pass
    if sys.platform != "win32":
        try:
            os.nice(-10)
            _BOOSTED = True
            return True, "nice -10"
        except Exception as exc:
            return False, "nice failed: %s" % exc
    try:
        import ctypes

        kernel32 = ctypes.windll.kernel32  # type: ignore[attr-defined]
        handle = ctypes.c_void_p(kernel32.GetCurrentProcess())
        if _PRIOR_CLASS is None:
            _PRIOR_CLASS = kernel32.GetPriorityClass(handle)
        HIGH_PRIORITY_CLASS = 0x00000080
        if kernel32.SetPriorityClass(handle, HIGH_PRIORITY_CLASS) == 0:
            return False, "SetPriorityClass failed (%d)" % (kernel32.GetLastError(),)
        _BOOSTED = True
        return True, "HIGH_PRIORITY_CLASS"
    except Exception as exc:
        return False, str(exc)


def restore_process() -> None:
    global _BOOSTED
    if not _BOOSTED:
        return
    _BOOSTED = False
    try:
        import psutil

        if _PRIOR_CLASS is not None:
            psutil.Process().nice(_PRIOR_CLASS)
            return
    except Exception:
        pass
    if sys.platform != "win32":
        return
    try:
        import ctypes

        kernel32 = ctypes.windll.kernel32  # type: ignore[attr-defined]
        handle = ctypes.c_void_p(kernel32.GetCurrentProcess())
        if _PRIOR_CLASS:
            kernel32.SetPriorityClass(handle, int(_PRIOR_CLASS))
    except Exception:
        pass


def boost_current_thread() -> Tuple[bool, str]:
    """Raise priority of the calling thread (capture worker).

    Use HIGHEST, not TIME_CRITICAL — the latter starves Tk when write-auto
    also runs on the UI thread (app appears frozen on Run).
    """
    if sys.platform != "win32":
        return False, "thread boost is Windows-only here"
    try:
        import ctypes

        kernel32 = ctypes.windll.kernel32  # type: ignore[attr-defined]
        handle = ctypes.c_void_p(kernel32.GetCurrentThread())
        THREAD_PRIORITY_HIGHEST = 2
        if kernel32.SetThreadPriority(handle, THREAD_PRIORITY_HIGHEST) == 0:
            return False, "SetThreadPriority failed (%d)" % (kernel32.GetLastError(),)
        return True, "THREAD_PRIORITY_HIGHEST"
    except Exception as exc:
        return False, str(exc)


def paced_loop(period_s: float, should_stop: threading.Event, spin_slack_s: float = 0.00015):
    """
    Yield timestamps at roughly period_s.
    Sleep for most of the period, then spin the last ~0.15 ms for tighter pacing.
    At high rates (period < 1 ms) use a shorter spin window.
    """
    period_s = max(1e-4, float(period_s))
    slack = min(spin_slack_s, period_s * 0.35)
    next_t = time.perf_counter()
    while not should_stop.is_set():
        now = time.perf_counter()
        delay = next_t - now
        if delay > slack:
            time.sleep(delay - slack)
        while time.perf_counter() < next_t and not should_stop.is_set():
            pass
        yield time.time()
        next_t += period_s
        # If we fell behind by more than one period, resync (avoid burst catch-up storms).
        behind = time.perf_counter() - next_t
        if behind > period_s:
            next_t = time.perf_counter()
