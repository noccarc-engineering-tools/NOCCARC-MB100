"""STM Studio–style workbench page: ELF symbols, SWD R/W, multi-trace curve.

Boundary rules:
- Max 12 watched variables
- Sample rate 5..2000 Hz (default 1000; continuous uses the Hz field, capped at 2000)
- High-rate / continuous: HIGH process priority + HIGHEST capture thread; async CSV/JSONL writer
- Flash read-only; RAM write only after confirm
- Missing pyelftools/pyocd: UI stays usable with clear status
"""

from __future__ import annotations

import collections
import json
import math
import os
import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from typing import Dict, List, Optional, Tuple

import analytics
import drive_link_share
import elf_symbols
import studio_export
import studio_rt
import swd_mem
import targets

SESSION_FILE = "studio_session.json"
SESSION_VERSION = 1

BG = "#f8fafc"
INK = "#111827"
MUTED = "#64748b"
GRID = "#e2e8f0"
COLORS = (
    "#c2410c",
    "#2563eb",
    "#16a34a",
    "#9333ea",
    "#db2777",
    "#0d9488",
    "#ca8a04",
    "#dc2626",
    "#4f46e5",
    "#059669",
    "#ea580c",
    "#7c3aed",
)

MAX_WATCH = 12
GRAPH_S = 10.0
RETAIN_S = 30.0
RATE_MIN = 5
RATE_MAX = 2000
RATE_DEFAULT = 1000
CAPTURE_HZ = studio_export.CAPTURE_HZ  # default when arming continuous Log
# Monitor display only (Watch / Live / cards): MA window. Graph + Log stay raw.
MONITOR_MA_WINDOW = 50
# Graph zoom maturity: never collapse axes or runaway redraw.
ZOOM_MIN_SPAN_X = 1e-6
ZOOM_MIN_SPAN_Y = 1e-9
ZOOM_MAX_SPAN_X = 1e12
ZOOM_MAX_SPAN_Y = 1e12
SPAN_S_MIN = 0.5
SPAN_S_MAX = 120.0
TYPE_CHOICES = (
    "uint8_t",
    "int8_t",
    "uint16_t",
    "int16_t",
    "uint32_t",
    "int32_t",
    "float",
)

EXPR_GUIDE = (
    "Source = any Watch MCU/Drive Link (incl. Write e.g. dl.speed_cmd). "
    "Filter: Custom (Python) or put MODE: custom. Then Create derived → graph. "
    "CODE: x,y,t,dt,state,mon,math,time → return float. "
    "t/dt = Time ref bar (PC or MCU seconds). pulse_s=0.2 is 200 ms on that clock."
)

AUTO_HZ_DEFAULT = 50
AUTO_HZ_MIN = 1
AUTO_HZ_MAX = 200
# Drive Link UART cannot take script-rate spam; coalesce + cap on the wire.
AUTO_DL_MAX_HZ = 25
AUTO_PUMP_MS_MIN = 10
AUTO_PUMP_MS_MAX = 50
AUTO_VALUE_EPS = 0.5  # skip UART re-send when |Δ| below this
# Tk must never sample/redraw at capture Hz — that freezes Run + write-auto.
UI_POLL_MAX_HZ = 50
UI_POLL_MAX_HZ_WITH_AUTO = 25
UI_POLL_MIN_MS = 20

# Graph time reference: PC wall clock, or any Watch with tick→time scale.
TIME_REF_PC = "PC time"
TIME_REF_VAR = "Variable"
X_AXIS_PC_MS = "PC time (ms)"
X_AXIS_PC_US = "PC time (us)"
# Preset label → (ticks per display unit, unit). Δx = Δtick / divisor (wrap-safe).
TIME_SCALE_PRESETS: Dict[str, Tuple[float, str]] = {
    # Empty unit → fill in _time_divisor_and_unit (HFOT task_1msec_cnt = raw ms).
    "raw (as sampled)": (1.0, ""),
    "1 ms task: 1 tick = 1 ms": (1.0, "ms"),
    "SysTick: 1 tick = 1 us": (1.0, "us"),
    "SysTick: /1000 → ms": (1000.0, "ms"),
    "F405 TIM3: /42000 → ms": (42000.0, "ms"),
    "C2000 ISR: /30 → ms": (30.0, "ms"),
    "Custom divisor → ms": (0.0, "ms"),  # 0 → use entry
}
# PC vs MCU Δ skew: warn if |Δmcu − Δpc| > max(abs_ms, frac * Δpc) when Δpc ≥ min_pc_ms.
TIME_SKEW_ABS_MS = 2.0
TIME_SKEW_FRAC = 0.20
TIME_SKEW_MIN_PC_MS = 1.0
# Tick jump larger than this many display-units → resync (counter reset), not wrap.
TIME_REF_JUMP_UNITS = 5000.0
TICK_WRAP_BITS = 32
# HFOT task_1msec_cnt: fill skipped ms (SWD gaps) up to this many ticks per sample.
HFOT_MS_FILL_MAX = 100
UI_SAMPLE_S = 0.02
UI_DRAW_S = 0.028
CAPTURE_SWITCH_S = 0.001


def _sample_at(path: List[Tuple[float, float]], x: float, snap: bool) -> Optional[Tuple[float, float, bool]]:
    """Nearest (or free) sample on a plotted path. Returns (x, y, snapped)."""
    if not path or x is None:
        return None
    if not snap:
        # Linear interpolate between neighbors.
        if x <= path[0][0]:
            return path[0][0], path[0][1], False
        if x >= path[-1][0]:
            return path[-1][0], path[-1][1], False
        for i in range(1, len(path)):
            x0, y0 = path[i - 1]
            x1, y1 = path[i]
            if x0 <= x <= x1 or x1 <= x <= x0:
                if x1 == x0:
                    return x0, y0, False
                frac = (x - x0) / (x1 - x0)
                return x, y0 + frac * (y1 - y0), False
        return None
    best = min(path, key=lambda p: abs(p[0] - x))
    return best[0], best[1], True


class StudioGraph:
    """FOC-style plot: time X (ms/us) or XY, with zoom locks, cursors, axis scrollbars."""

    def __init__(self, parent):
        frame = tk.Frame(parent, bg=BG)
        frame.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        head = tk.Frame(frame, bg=BG)
        head.pack(fill=tk.X)
        tk.Label(head, text="VarViewer curve", bg=BG, fg=INK, anchor="w").pack(side=tk.LEFT)
        plot = tk.Frame(frame, bg=BG)
        plot.pack(fill=tk.BOTH, expand=True)
        plot.rowconfigure(0, weight=1)
        plot.columnconfigure(0, weight=1)
        self.canvas = tk.Canvas(plot, bg="white", highlightthickness=1, highlightbackground=GRID)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.vbar = tk.Scrollbar(plot, orient=tk.VERTICAL, command=self._on_vscroll)
        self.vbar.grid(row=0, column=1, sticky="ns")
        self.hbar = tk.Scrollbar(plot, orient=tk.HORIZONTAL, command=self._on_hscroll)
        self.hbar.grid(row=1, column=0, sticky="ew")
        self._geom: Optional[Tuple[float, ...]] = None
        self._last_paths: List[Tuple[List[Tuple[float, float]], str, str]] = []
        self._data_x: Optional[Tuple[float, float]] = None
        self._data_y: Optional[Tuple[float, float]] = None
        self._on_press = None
        self._on_drag = None
        self._on_release = None
        self._on_resize = None
        self._on_pan_x = None
        self._on_pan_y = None
        self._scroll_guard = False
        self._last_wh = (0, 0)
        self.canvas.bind("<Button-1>", lambda e: self._on_press(e) if self._on_press else None)
        self.canvas.bind("<B1-Motion>", lambda e: self._on_drag(e) if self._on_drag else None)
        self.canvas.bind("<ButtonRelease-1>", lambda e: self._on_release(e) if self._on_release else None)
        self.canvas.bind("<Configure>", self._on_configure)

    def _on_configure(self, event):
        # Only redraw when size actually changes — prevents Y-zoom / resize freeze loops.
        wh = (int(event.width), int(event.height))
        if wh == self._last_wh or wh[0] < 40 or wh[1] < 40:
            return
        self._last_wh = wh
        if self._on_resize:
            self._on_resize(event)

    def bind_input(self, on_press, on_drag, on_release, on_resize=None, on_pan_x=None, on_pan_y=None):
        self._on_press = on_press
        self._on_drag = on_drag
        self._on_release = on_release
        self._on_resize = on_resize
        self._on_pan_x = on_pan_x
        self._on_pan_y = on_pan_y

    def px_to_x(self, px: float) -> Optional[float]:
        if self._geom is None:
            return None
        left, right, _t, _b, x0, x1, _y0, _y1 = self._geom
        if right == left:
            return x0
        return x0 + (px - left) / float(right - left) * (x1 - x0)

    @staticmethod
    def _bar_fractions(data_lo: float, data_hi: float, view_lo: float, view_hi: float) -> Tuple[float, float]:
        span = data_hi - data_lo
        if span <= 1e-18:
            return 0.0, 1.0
        a = (view_lo - data_lo) / span
        b = (view_hi - data_lo) / span
        a = max(0.0, min(1.0, a))
        b = max(0.0, min(1.0, b))
        if b <= a:
            b = min(1.0, a + 0.05)
        return a, b

    def _sync_scrollbars(self, x_lo: float, x_hi: float, y_lo: float, y_hi: float):
        self._scroll_guard = True
        try:
            if self._data_x is not None:
                d0, d1 = self._data_x
                # Pad data range so scrollbar can reach edges of zoomed view.
                d0 = min(d0, x_lo)
                d1 = max(d1, x_hi)
                if d1 > d0:
                    self._data_x = (d0, d1)
                    self.hbar.set(*self._bar_fractions(d0, d1, x_lo, x_hi))
                else:
                    self.hbar.set(0.0, 1.0)
            else:
                self.hbar.set(0.0, 1.0)
            if self._data_y is not None:
                d0, d1 = self._data_y
                d0 = min(d0, y_lo)
                d1 = max(d1, y_hi)
                if d1 > d0:
                    self._data_y = (d0, d1)
                    # Invert Y for scrollbar (top = high value).
                    a, b = self._bar_fractions(d0, d1, y_lo, y_hi)
                    self.vbar.set(1.0 - b, 1.0 - a)
                else:
                    self.vbar.set(0.0, 1.0)
            else:
                self.vbar.set(0.0, 1.0)
        finally:
            self._scroll_guard = False

    def _on_hscroll(self, *args):
        if self._scroll_guard or self._on_pan_x is None or self._data_x is None or self._geom is None:
            return
        d0, d1 = self._data_x
        _l, _r, _t, _b, x0, x1, _y0, _y1 = self._geom
        view = x1 - x0
        data = d1 - d0
        if data <= view or view <= 0:
            return
        if args[0] == "moveto":
            start = float(args[1])
            new_lo = d0 + start * data
        elif args[0] == "scroll":
            steps = float(args[1])
            what = args[2] if len(args) > 2 else "units"
            delta = (0.1 * view if what == "units" else view) * steps
            new_lo = x0 + delta
        else:
            return
        new_lo = max(d0, min(d1 - view, new_lo))
        self._on_pan_x(new_lo, new_lo + view)

    def _on_vscroll(self, *args):
        if self._scroll_guard or self._on_pan_y is None or self._data_y is None or self._geom is None:
            return
        d0, d1 = self._data_y
        _l, _r, _t, _b, _x0, _x1, y0, y1 = self._geom
        view = y1 - y0
        data = d1 - d0
        if data <= view or view <= 0:
            return
        if args[0] == "moveto":
            # Inverted: moveto 0 → top → high Y
            start = float(args[1])
            new_hi = d1 - start * data
            new_lo = new_hi - view
        elif args[0] == "scroll":
            steps = float(args[1])
            what = args[2] if len(args) > 2 else "units"
            # Positive scroll steps → down the bar → lower values
            delta = -(0.1 * view if what == "units" else view) * steps
            new_lo = y0 + delta
        else:
            return
        new_lo = max(d0, min(d1 - view, new_lo))
        self._on_pan_y(new_lo, new_lo + view)

    def draw(
        self,
        series: List[Tuple[collections.deque, str, str]],
        t_now: float,
        t0_run: Optional[float] = None,
        x_mode: str = "Time (ms)",
        x_series: Optional[collections.deque] = None,
        span_s: float = GRAPH_S,
        x_lock: Optional[Tuple[float, float]] = None,
        y_lock: Optional[Tuple[float, float]] = None,
        cursor_a: Optional[float] = None,
        cursor_b: Optional[float] = None,
        x_lag_s: float = 0.0,
        x_unit: Optional[str] = None,
    ):
        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 200)
        height = max(canvas.winfo_height(), 140)
        # Extra bottom margin so "X: ms" and tick labels are never clipped.
        left, right, top, bottom = 62, width - 14, 20, height - 44
        if t0_run is None:
            t0_run = t_now - span_s
        # Live lag: window ends at t_now - lag (lag 0 = normal trailing Buf).
        lag = max(0.0, float(x_lag_s or 0.0))
        window_end = t_now - lag
        window_t0 = window_end - span_s
        use_time = x_mode.startswith("Time")
        scale = 1e6 if x_mode == "Time (us)" else 1e3  # seconds → us / ms
        unit_label = (x_unit or "").strip()
        if not unit_label:
            if x_mode == "Time (ms)":
                unit_label = "ms"
            elif x_mode == "Time (us)":
                unit_label = "us"
            else:
                unit_label = x_mode

        def x_of_time(t: float) -> float:
            return (t - t0_run) * scale

        def fmt_x_tick(level: float) -> str:
            if use_time:
                if x_mode == "Time (us)":
                    if abs(level) >= 1e6:
                        return "%.2f s" % (level / 1e6)
                    if abs(level) >= 1000:
                        return "%.1f ms" % (level / 1000.0)
                    return "%.0f" % level
                # Time (ms) — always ms (never switch to seconds).
                if abs(level) >= 100:
                    return "%.0f ms" % level
                return "%.1f ms" % level
            # Variable / MCU time (already scaled to unit_label)
            if unit_label == "us" or unit_label.endswith("(us)"):
                if abs(level) >= 1e6:
                    return "%.2f s" % (level / 1e6)
                if abs(level) >= 1000:
                    return "%.1f ms" % (level / 1000.0)
                return "%.0f us" % level
            if unit_label == "ms" or "(ms)" in unit_label:
                # HFOT / MCU ms axis: always "1234 ms", never seconds.
                if abs(level) >= 100:
                    return "%.0f ms" % level
                return "%.1f ms" % level
            return "%.4g" % level

        plotted: List[Tuple[List[Tuple[float, float]], str, str]] = []
        all_x: List[float] = []
        all_y: List[float] = []
        full_x: List[float] = []
        full_y: List[float] = []
        x_by_t: Dict[float, float] = {}
        x_by_t_all: Dict[float, float] = {}
        if not use_time and x_series is not None:
            for t, xv in x_series:
                x_by_t_all[t] = xv
                if window_t0 <= t <= window_end or x_lock is not None:
                    x_by_t[t] = xv

        for points, color, name in series:
            if not use_time and name == x_mode:
                continue
            path: List[Tuple[float, float]] = []
            if use_time and x_lock is None:
                # Live view. Same result as the loop below, several times faster.
                points = list(points)
                if points:
                    times = [t for t, _yv in points]
                    full_x.append(x_of_time(min(times)))
                    full_x.append(x_of_time(max(times)))
                    full_y.extend([yv for _t, yv in points])
                    path = [((t - t0_run) * scale, yv) for t, yv in points if window_t0 <= t <= window_end]
                    all_x.extend([xv for xv, _yv in path])
                    all_y.extend([yv for _xv, yv in path])
                plotted.append((path, color, name))
                continue
            for t, yv in points:
                if use_time:
                    xv_all = x_of_time(t)
                else:
                    if t not in x_by_t_all:
                        continue
                    xv_all = x_by_t_all[t]
                full_x.append(xv_all)
                full_y.append(yv)
                if x_lock is None and (t < window_t0 or t > window_end):
                    continue
                if use_time:
                    xv = xv_all
                else:
                    if t not in x_by_t:
                        continue
                    xv = x_by_t[t]
                path.append((xv, yv))
                all_x.append(xv)
                all_y.append(yv)
            plotted.append((path, color, name))
        self._last_paths = plotted
        if full_x:
            self._data_x = (min(full_x), max(full_x))
        else:
            self._data_x = None
        if full_y:
            lo, hi = min(full_y), max(full_y)
            if lo == hi:
                lo -= 1.0
                hi += 1.0
            self._data_y = (lo, hi)
        else:
            self._data_y = None

        def auto_span(vals: List[float], fallback=(0.0, 1.0)):
            if vals:
                lo, hi = min(vals), max(vals)
                if lo == hi:
                    lo -= 1.0
                    hi += 1.0
                pad = 0.08 * (hi - lo)
                return lo - pad, hi + pad
            return fallback

        if x_lock is not None:
            x_lo, x_hi = x_lock
        elif use_time:
            x_lo = x_of_time(window_t0)
            x_hi = x_of_time(window_end)
            if x_hi <= x_lo:
                x_hi = x_lo + (1000.0 if scale == 1e3 else 1000.0)
        else:
            x_lo, x_hi = auto_span(all_x)
        if y_lock is not None:
            y_lo, y_hi = y_lock
        else:
            y_lo, y_hi = auto_span(all_y)
            # Unipolar live auto-range: zero-anchored (0 → max+pad), no floating baseline.
            if all_y and min(all_y) >= -1e-12:
                peak = max(all_y)
                pad = max(0.08 * max(peak, 1e-9), 1e-6)
                y_lo = 0.0
                y_hi = peak + pad if peak > 0 else 1.0

        # Sanitize spans so zoom never yields NaN / zero-width mapping.
        if not (x_hi > x_lo):
            mid = 0.5 * (x_lo + x_hi) if math.isfinite(x_lo) else 0.0
            x_lo, x_hi = mid - 0.5, mid + 0.5
        if not (y_hi > y_lo):
            mid = 0.5 * (y_lo + y_hi) if math.isfinite(y_lo) else 0.0
            y_lo, y_hi = mid - 0.5, mid + 0.5

        self._geom = (left, right, top, bottom, x_lo, x_hi, y_lo, y_hi)

        def map_xy(xv: float, yv: float):
            x = left + (right - left) * ((xv - x_lo) / (x_hi - x_lo if x_hi != x_lo else 1.0))
            y = bottom - (bottom - top) * ((yv - y_lo) / (y_hi - y_lo if y_hi != y_lo else 1.0))
            return x, y

        def fmt_y_tick(level: float) -> str:
            """Plain decimal ticks (11000, 15420) — never scientific 1.542e+04."""
            if not math.isfinite(level):
                return "—"
            a = abs(level)
            if a == 0.0:
                return "0"
            if a >= 100.0:
                return "%.0f" % level
            if a >= 10.0:
                return "%.1f" % level
            if a >= 1.0:
                return "%.2f" % level
            if a >= 0.01:
                return "%.3f" % level
            return "%.4f" % level

        for step in range(6):
            y = top + (bottom - top) * step / 5.0
            canvas.create_line(left, y, right, y, fill=GRID)
            level = y_hi - (y_hi - y_lo) * step / 5.0
            canvas.create_text(left - 4, y, text=fmt_y_tick(level), anchor="e", fill=MUTED, font=("Segoe UI", 8))
        for step in range(6):
            x = left + (right - left) * step / 5.0
            canvas.create_line(x, top, x, bottom, fill=GRID)
            level = x_lo + (x_hi - x_lo) * step / 5.0
            canvas.create_text(
                x, bottom + 11, text=fmt_x_tick(level), fill=MUTED, font=("Segoe UI", 8)
            )

        # Zero reference lines (visible when 0 is inside the zoomed view).
        if x_lo < 0.0 < x_hi:
            zx, _ = map_xy(0.0, y_lo)
            canvas.create_line(zx, top, zx, bottom, fill="#94a3b8", width=1.2, dash=(6, 3))
            canvas.create_text(zx + 3, bottom - 2, text="0", anchor="sw", fill="#64748b", font=("Segoe UI", 8, "bold"))
        if y_lo < 0.0 < y_hi:
            _, zy = map_xy(x_lo, 0.0)
            canvas.create_line(left, zy, right, zy, fill="#94a3b8", width=1.2, dash=(6, 3))
            canvas.create_text(left + 4, zy - 2, text="0", anchor="sw", fill="#64748b", font=("Segoe UI", 8, "bold"))

        # Keep unit title fully inside the canvas (was height-4 → clipped).
        canvas.create_text(
            (left + right) / 2, height - 12,
            text="X: %s" % unit_label, fill=MUTED, font=("Segoe UI", 9),
        )
        canvas.create_text(14, (top + bottom) / 2, text="Y", fill=MUTED, font=("Segoe UI", 9))

        legend_x = left + 6
        for path, color, name in plotted:
            if len(path) >= 2:
                coords = []
                for xv, yv in path:
                    x, y = map_xy(xv, yv)
                    coords.extend((x, y))
                canvas.create_line(*coords, fill=color, width=1.6)
            elif len(path) == 1:
                x, y = map_xy(path[0][0], path[0][1])
                canvas.create_oval(x - 3, y - 3, x + 3, y + 3, fill=color, outline=color)
            # Prefer last segment of dotted names (…ins_total_flow) for legend room.
            if "." in name and len(name) > 32:
                short = "…" + name.split(".")[-1]
                if len(short) > 28:
                    short = short[:25] + "…"
            else:
                short = name if len(name) <= 32 else (name[:29] + "…")
            canvas.create_text(legend_x, top + 6, text=short, anchor="w", fill=color, font=("Segoe UI", 8))
            legend_x += max(56, 7 * len(short))
            if legend_x > right - 40:
                break

        for tag, cx, col in (("A", cursor_a, "#2563eb"), ("B", cursor_b, "#dc2626")):
            if cx is None or cx < x_lo or cx > x_hi:
                continue
            px, _ = map_xy(cx, y_lo)
            canvas.create_line(px, top, px, bottom, fill=col, width=1.4, dash=(4, 2))
            canvas.create_text(px + 4, top + 14, text=tag, anchor="w", fill=col, font=("Segoe UI", 9, "bold"))

        if not plotted or all(len(p[0]) == 0 for p in plotted):
            canvas.create_text(
                (left + right) / 2, (top + bottom) / 2,
                text="Press Run to sample — X defaults to time (ms)",
                fill=MUTED, font=("Segoe UI", 11),
            )

        self._sync_scrollbars(x_lo, x_hi, y_lo, y_hi)


class StudioPage:
    def __init__(self, parent, memory_dir: str):
        self.parent = parent
        self.memory_dir = memory_dir
        self.symbols: List[elf_symbols.Symbol] = []
        self._symbol_by_name: Dict[str, List[elf_symbols.Symbol]] = {}
        self.filtered: List[elf_symbols.Symbol] = []
        # kind: mcu | derived | drive_link; role: monitor | write
        self.watches: List[dict] = []
        self._restoring_session = False
        self._elf_loaded_path: Optional[str] = None
        self._session_save_job = None
        self.swd = swd_mem.SwdSession()
        self.running = False
        self._poll_job = None
        self._color_i = 0
        self.elf_path = tk.StringVar(value="")
        self.filter_q = tk.StringVar(value="")
        self.rate_hz = tk.StringVar(value=str(RATE_DEFAULT))
        remembered_target = self._read_text("studio_target.txt") or targets.DEFAULT_LABEL
        self.target_name = tk.StringVar(value=targets.by_label(remembered_target).label)
        self.write_value = tk.StringVar(value="")
        self.type_override = tk.StringVar(value="float")
        self.add_role = tk.StringVar(value="Monitor")
        self.analytics_filter = tk.StringVar(value="Moving average")
        self.analytics_params = tk.StringVar(value="window=10")
        self.analytics_source = tk.StringVar(value="")
        self.auto_target = tk.StringVar(value="")
        self.auto_hz = tk.StringVar(value=str(AUTO_HZ_DEFAULT))
        self.auto_template = tk.StringVar(value=analytics.DEFAULT_WRITE_TEMPLATE)
        self.auto_enable = tk.BooleanVar(value=False)
        self.auto_status = tk.StringVar(value="idle")
        self.auto_value_disp = tk.StringVar(value="—")
        self._auto_job = None
        self._auto_script_thr: Optional[threading.Thread] = None
        self._auto_script_stop = threading.Event()
        self._dl_peek_job = None
        # True while a run has Drive Link values only because SWD is not connected.
        self._skip_mcu = False
        self._shutting_down = False
        self._auto_wr_q: queue.Queue = queue.Queue(maxsize=64)
        self._auto_wr_thr: Optional[threading.Thread] = None
        self._auto_wr_stop = threading.Event()
        self.continuous = tk.BooleanVar(value=False)
        self.snap_dir = self._read_text("studio_snap_dir.txt") or None
        self.logger: Optional[studio_export.ContinuousLogger] = None
        self._ui_next_t = 0.0
        self._stop_evt = threading.Event()
        self._worker: Optional[threading.Thread] = None
        self._ui_q: queue.Queue = queue.Queue(maxsize=8)
        self._ui_job = None
        # Flag points stamped at command-leave time. UI paints every one; the graph queue may drop samples.
        self._flag_pts: List[Tuple[float, Dict[str, float]]] = []
        self._flag_lock = threading.Lock()
        self._use_worker = False
        self._rt_continuous = False
        self._t0_run: Optional[float] = None
        self.x_axis = tk.StringVar(value="Time (ms)")  # PC: Time (ms|us); Variable: watch name
        self.time_ref = tk.StringVar(value=TIME_REF_PC)
        self.time_src = tk.StringVar(value="")
        self.time_scale = tk.StringVar(value="SysTick: /1000 → ms")
        self.time_scale_custom = tk.StringVar(value="1000")
        self._x_var_t0: Optional[float] = None  # legacy baseline (unused when delta path active)
        self._tick_prev_raw: Optional[int] = None
        self._tick_prev_pc: Optional[float] = None
        self._mcu_x_accum: float = 0.0
        self._mcu_x_series: collections.deque = collections.deque()
        self._tick_skew: bool = False
        self._tick_last_dt_mcu: float = 0.0
        self._tick_last_dt_pc: float = 0.0
        self.chip_time = tk.StringVar(value="")
        self._time_lock = threading.Lock()
        # Plain copies for the capture thread — never touch Tk StringVars off UI.
        self._rt_time_ref_is_var = False
        self._rt_time_src = ""
        self._rt_time_div = 1000.0
        self._rt_time_unit = "ms"
        self._rt_tick_bits = TICK_WRAP_BITS
        self._rt_retain_s = RETAIN_S
        self._rt_chip_last_t = 0.0
        self._rt_status_last_t = 0.0
        self._ui_draw_last_t = 0.0
        self._ui_draw_cost_s = 0.0
        self._ms_fill = None  # (t0, t1, d_tick) from last feed (Tk poll densify)
        self._ui_hfot_prev = None  # last HFOT cnt applied on UI thread
        self._ui_hfot_t_prev = None
        self.graph_span_s = tk.StringVar(value=str(int(GRAPH_S)))
        self.snap_to_sample = tk.BooleanVar(value=True)  # cursors always snap to samples
        self.frozen = False
        self._x_lock: Optional[Tuple[float, float]] = None
        self._y_lock: Optional[Tuple[float, float]] = None
        # Live horizontal pan: seconds behind t_now (0 = follow live). Not absolute lock.
        self._live_x_lag_s: float = 0.0
        self._cursor_a: Optional[float] = None
        self._cursor_b: Optional[float] = None
        self._drag_cursor: Optional[str] = None
        self._frozen_series: List[Tuple[list, str, str]] = []
        self._filters_path = os.path.join(memory_dir, "studio_filters.json")
        analytics.load_user_filters(self._filters_path)
        self.chip_link = tk.StringVar(value="SWD off")
        self.chip_run = tk.StringVar(value="Idle")
        self.studio_tab = tk.StringVar(value="dashboard")
        self._dash_value_labels: Dict[str, tk.Label] = {}
        self.status = tk.StringVar(
            value="Dashboard = curve + Snapshot/Log · Variables = ELF/filters · Capture = Folder."
        )
        self._build()
        # One ELF load max at startup (session path preferred). Never block twice.
        session_elf = ""
        try:
            sp = self._session_path()
            if os.path.isfile(sp):
                with open(sp, encoding="utf-8") as handle:
                    raw = json.load(handle)
                if isinstance(raw, dict):
                    session_elf = str(raw.get("elf_path") or "").strip()
        except Exception:
            session_elf = ""
        remembered = self._read_text("studio_elf.txt")
        boot_elf = session_elf if session_elf and os.path.isfile(session_elf) else remembered
        if boot_elf and os.path.isfile(boot_elf):
            self.elf_path.set(boot_elf)
            self._load_elf(silent=True, rebind=False, populate_tree=False)
        self._restore_session()
        # Fill ELF catalog after watches restored (keeps startup responsive).
        try:
            self.parent.after(50, lambda: self._apply_filter(populate_tree=True))
        except Exception:
            self._apply_filter(populate_tree=True)

    def _read_text(self, name: str) -> str:
        try:
            with open(os.path.join(self.memory_dir, name), encoding="utf-8") as handle:
                return handle.read().strip()
        except OSError:
            return ""

    def _write_text(self, name: str, text: str):
        with open(os.path.join(self.memory_dir, name), "w", encoding="utf-8") as handle:
            handle.write(text)

    def _session_path(self) -> str:
        return os.path.join(self.memory_dir, SESSION_FILE)

    def _rebuild_symbol_index(self) -> None:
        index: Dict[str, List[elf_symbols.Symbol]] = {}
        for sym in self.symbols:
            index.setdefault(sym.name, []).append(sym)
        self._symbol_by_name = index

    def _lookup_symbol(
        self, name: str, type_name: Optional[str] = None, prefer_writable: bool = False
    ) -> Optional[elf_symbols.Symbol]:
        matches = list(self._symbol_by_name.get(name) or ())
        if not matches:
            return None
        if prefer_writable:
            ram = [s for s in matches if s.writable]
            if ram:
                matches = ram
        sym = matches[0]
        if type_name and type_name.strip():
            return elf_symbols.override_type(sym, type_name.strip())
        return sym

    def _rebuild_watch_tree(self) -> None:
        if not hasattr(self, "watch_tree"):
            return
        try:
            self.watch_tree.delete(*self.watch_tree.get_children())
        except Exception:
            pass
        for w in self.watches:
            try:
                self._insert_watch_row(w)
            except Exception:
                pass
        self._refresh_source_box()
        self._refresh_dash_cards()
        self._refresh_auto_targets()
        self._refresh_x_axis_choices()
        if self.watches:
            try:
                self.run_btn.configure(state=tk.NORMAL)
            except Exception:
                pass

    def _rebind_mcu_watches_after_elf(self) -> Tuple[int, List[str]]:
        """Re-resolve MCU watches by symbol name after ELF reload. Returns (ok, missing)."""
        remapped: Dict[str, str] = {}
        missing: List[str] = []
        updated = 0
        for w in self.watches:
            if w.get("kind") != "mcu":
                continue
            name = w.get("display") or ""
            type_name = None
            old_sym = w.get("symbol")
            if old_sym is not None:
                type_name = getattr(old_sym, "type_name", None)
            type_name = w.get("type_name") or type_name
            prefer_w = w.get("role") == "write"
            new_sym = self._lookup_symbol(name, type_name=type_name, prefer_writable=prefer_w)
            old_iid = w.get("iid") or ""
            if new_sym is None:
                missing.append(name or old_iid)
                w["symbol"] = None
                continue
            new_iid = "mcu:%s@%08x" % (new_sym.name, new_sym.address)
            w["symbol"] = new_sym
            w["type_name"] = new_sym.type_name
            w["display"] = new_sym.name
            w["iid"] = new_iid
            if old_iid and old_iid != new_iid:
                remapped[old_iid] = new_iid
            updated += 1
        for w in self.watches:
            if w.get("kind") != "derived":
                continue
            src = w.get("source_iid")
            if src in remapped:
                w["source_iid"] = remapped[src]
        if remapped or missing:
            self._rebuild_watch_tree()
        return updated, missing

    def _serialize_watch(self, w: dict) -> dict:
        kind = w.get("kind")
        self._ensure_plot_flag(w)
        item: dict = {
            "kind": kind,
            "role": w.get("role") or "monitor",
            "display": w.get("display"),
            "color": w.get("color"),
            "plot": bool(w.get("plot", True)),
        }
        if kind == "mcu":
            sym = w.get("symbol")
            item["symbol_name"] = w.get("display")
            item["type_name"] = w.get("type_name") or (
                getattr(sym, "type_name", None) if sym else None
            )
            item["address"] = getattr(sym, "address", None) if sym else None
        elif kind == "drive_link":
            item["drive_key"] = w.get("drive_key")
        elif kind == "derived":
            src = next((x for x in self.watches if x["iid"] == w.get("source_iid")), None)
            item["source_display"] = src["display"] if src else w.get("source_display")
            item["filter_label"] = w.get("filter_label") or "Custom (Python)"
            item["filter_code"] = w.get("filter_code") or ""
        if w.get("role") == "write" and kind in ("mcu", "drive_link"):
            self._ensure_auto_fields(w)
            item["auto_code"] = w.get("auto_code") or ""
            item["auto_hz"] = float(w.get("auto_hz") or AUTO_HZ_DEFAULT)
            item["auto_enable"] = bool(w.get("auto_enable"))
        return item

    def _schedule_save_session(self) -> None:
        if self._shutting_down or self._restoring_session:
            return
        if self._session_save_job is not None:
            try:
                self.parent.after_cancel(self._session_save_job)
            except Exception:
                pass
        try:
            self._session_save_job = self.parent.after(400, self._save_session_now)
        except Exception:
            self._save_session_now()

    def _save_session(self) -> None:
        """Public save — debounced unless shutting down."""
        if self._shutting_down:
            self._save_session_now()
            return
        self._schedule_save_session()

    def _save_session_now(self) -> None:
        """Persist last Studio context for next launch (never auto-starts Run/auto)."""
        self._session_save_job = None
        if self._restoring_session:
            return
        try:
            w_sel = self._selected_auto_watch()
            if w_sel is not None:
                self._persist_auto_ui_to_watch(w_sel)
        except Exception:
            pass
        try:
            payload = {
                "version": SESSION_VERSION,
                "elf_path": self.elf_path.get().strip(),
                "target": self.target_name.get().strip(),
                "rate_hz": self.rate_hz.get().strip(),
                "graph_span_s": self.graph_span_s.get().strip(),
                "time_ref": self.time_ref.get(),
                "time_src": self.time_src.get(),
                "time_scale": self.time_scale.get(),
                "time_scale_custom": self.time_scale_custom.get(),
                "x_select": self.x_select.get() if hasattr(self, "x_select") else X_AXIS_PC_MS,
                "filter_q": self.filter_q.get(),
                "analytics_filter": self.analytics_filter.get(),
                "analytics_code": self._get_code_text() if hasattr(self, "code_text") else "",
                "watches": [self._serialize_watch(w) for w in self.watches],
            }
        except Exception:
            return
        path = self._session_path()
        try:
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, indent=2)
        except OSError:
            pass

    def _add_drive_link_by_key(self, key: str, role: str = "monitor") -> Optional[dict]:
        role = (role or "monitor").strip().lower()
        if role not in ("monitor", "write"):
            role = "monitor"
        catalog = (
            drive_link_share.catalog_write()
            if role == "write"
            else drive_link_share.catalog_monitor()
        )
        display = None
        for k, disp, _u in catalog:
            if k == key:
                display = disp
                break
        if display is None and role == "monitor":
            for k, disp, _u in drive_link_share.catalog_write():
                if k == key:
                    display = disp
                    break
        if display is None:
            return None
        iid = "drive:%s" % key
        for w in self.watches:
            if w["iid"] == iid or w.get("display") == display:
                return w
        if len(self.watches) >= MAX_WATCH:
            return None
        color = self._next_color()
        val = drive_link_share.get(key)
        watch = {
            "kind": "drive_link",
            "role": role,
            "iid": iid,
            "display": display,
            "drive_key": key,
            "symbol": None,
            "color": color,
            "points": collections.deque(),
            "last": "—" if val is None else "%.4g" % val,
            "last_num": val,
            "source_iid": None,
            "filter": None,
        }
        if role == "write":
            self._ensure_auto_fields(watch)
        self.watches.append(watch)
        self._insert_watch_row(watch)
        if role == "write":
            self._refresh_auto_targets()
        return watch

    def _add_mcu_by_name(
        self, name: str, role: str = "monitor", type_name: Optional[str] = None
    ) -> Optional[dict]:
        for w in self.watches:
            if w.get("kind") == "mcu" and w.get("display") == name:
                return w
        if len(self.watches) >= MAX_WATCH:
            return None
        sym = self._lookup_symbol(name, type_name=type_name, prefer_writable=(role == "write"))
        if sym is None:
            return None
        if role == "write" and not sym.writable:
            role = "monitor"
        iid = "mcu:%s@%08x" % (sym.name, sym.address)
        for w in self.watches:
            if w["iid"] == iid:
                return w
        color = self._next_color()
        watch = {
            "kind": "mcu",
            "role": role,
            "iid": iid,
            "display": sym.name,
            "symbol": sym,
            "type_name": sym.type_name,
            "color": color,
            "points": collections.deque(),
            "last": "—",
            "last_num": None,
            "source_iid": None,
            "filter": None,
        }
        self._ensure_auto_fields(watch)
        self.watches.append(watch)
        self._insert_watch_row(watch)
        self._refresh_auto_targets()
        return watch

    def _ensure_mon_watches(self, names: List[str]) -> List[str]:
        """Auto-add missing monitors named in mon.get(...). Returns still-missing names."""
        missing: List[str] = []
        for name in names:
            if any(w.get("display") == name for w in self.watches):
                continue
            added = None
            if name.startswith("dl."):
                key = name[3:]
                added = self._add_drive_link_by_key(key, role="monitor")
                if added is None:
                    added = self._add_drive_link_by_key(key, role="write")
            else:
                added = self._add_mcu_by_name(name, role="monitor")
            if added is None:
                missing.append(name)
        return missing

    def _mon_values_ready(self, names: List[str]) -> Tuple[bool, List[str]]:
        """True when every named watch has a numeric sample (or no names)."""
        if not names:
            return True, []
        waiting: List[str] = []
        snap = self._monitor_snapshot()
        for name in names:
            if name in snap:
                continue
            w = next((x for x in self.watches if x.get("display") == name), None)
            if w is None:
                waiting.append(name)
                continue
            v = w.get("last_num")
            if v is None and w.get("kind") == "drive_link":
                key = w.get("drive_key")
                if key:
                    v = drive_link_share.get_raw(key)
                    if v is None:
                        v = drive_link_share.get(key)
            if v is None:
                waiting.append(name)
        return (len(waiting) == 0), waiting

    def _restore_session(self) -> None:
        path = self._session_path()
        if not os.path.isfile(path):
            return
        try:
            with open(path, encoding="utf-8") as handle:
                data = json.load(handle)
        except Exception:
            return
        if not isinstance(data, dict):
            return
        self._restoring_session = True
        try:
            self._restore_session_body(data)
        finally:
            self._restoring_session = False

    def _restore_session_body(self, data: dict) -> None:
        elf = str(data.get("elf_path") or "").strip()
        if elf and os.path.isfile(elf):
            self.elf_path.set(elf)
            # Already loaded at boot when path matches — skip second parse.
            self._load_elf(silent=True, rebind=False, populate_tree=False)
        tgt = str(data.get("target") or "").strip()
        if tgt:
            try:
                self.target_name.set(targets.by_label(tgt).label)
            except Exception:
                pass
        for key, var in (
            ("rate_hz", self.rate_hz),
            ("graph_span_s", self.graph_span_s),
            ("filter_q", self.filter_q),
            ("time_scale_custom", self.time_scale_custom),
        ):
            val = data.get(key)
            if val is not None and str(val).strip():
                var.set(str(val).strip())
        tr = data.get("time_ref")
        if tr in (TIME_REF_PC, TIME_REF_VAR):
            self.time_ref.set(tr)
        ts = data.get("time_scale")
        if ts:
            self.time_scale.set(str(ts))
        af = data.get("analytics_filter")
        if af:
            self.analytics_filter.set(str(af))
            self._refresh_filter_box()
        ac = data.get("analytics_code")
        if ac:
            self._set_code_text(str(ac))
        items = data.get("watches") or []
        if not isinstance(items, list):
            items = []
        # Pass 1: MCU + Drive Link
        for item in items:
            if not isinstance(item, dict):
                continue
            kind = item.get("kind")
            role = item.get("role") or "monitor"
            if kind == "mcu":
                name = item.get("symbol_name") or item.get("display")
                if not name:
                    continue
                w = self._add_mcu_by_name(
                    str(name), role=str(role), type_name=item.get("type_name")
                )
                if w is None:
                    continue
                if item.get("color"):
                    w["color"] = item["color"]
                w["plot"] = bool(item.get("plot", True))
                if self.watch_tree.exists(w["iid"]):
                    self.watch_tree.item(w["iid"], values=self._watch_row_values(w))
                if role == "write":
                    self._ensure_auto_fields(w)
                    if item.get("auto_code"):
                        w["auto_code"] = str(item["auto_code"])
                    if item.get("auto_hz") is not None:
                        try:
                            w["auto_hz"] = float(item["auto_hz"])
                        except (TypeError, ValueError):
                            pass
                    w["auto_enable"] = bool(item.get("auto_enable"))
                    w["auto_running"] = False
            elif kind == "drive_link":
                key = item.get("drive_key")
                if not key:
                    disp = str(item.get("display") or "")
                    if disp.startswith("dl."):
                        key = disp[3:]
                if not key:
                    continue
                w = self._add_drive_link_by_key(str(key), role=str(role))
                if w is None:
                    continue
                if item.get("color"):
                    w["color"] = item["color"]
                w["plot"] = bool(item.get("plot", True))
                if self.watch_tree.exists(w["iid"]):
                    self.watch_tree.item(w["iid"], values=self._watch_row_values(w))
                if role == "write":
                    self._ensure_auto_fields(w)
                    if item.get("auto_code"):
                        w["auto_code"] = str(item["auto_code"])
                    if item.get("auto_hz") is not None:
                        try:
                            w["auto_hz"] = float(item["auto_hz"])
                        except (TypeError, ValueError):
                            pass
                    w["auto_enable"] = bool(item.get("auto_enable"))
                    w["auto_running"] = False
        # Pass 2: derived (needs sources)
        for item in items:
            if not isinstance(item, dict) or item.get("kind") != "derived":
                continue
            src_name = str(item.get("source_display") or "").strip()
            source = next(
                (x for x in self.watches if x.get("display") == src_name and x["kind"] in ("mcu", "drive_link")),
                None,
            )
            if source is None or len(self.watches) >= MAX_WATCH:
                continue
            label = str(item.get("filter_label") or "Custom (Python)")
            code = str(item.get("filter_code") or "")
            if not code:
                code = analytics.filter_code_text(label)
            try:
                filt = analytics.validate_and_make_filter(label, code)
            except Exception:
                continue
            display = str(item.get("display") or "").strip()
            if not display or any(w.get("display") == display for w in self.watches):
                existing = {w["display"] for w in self.watches}
                display = analytics.safe_name(src_name, "custom", existing)
            color = item.get("color") or self._next_color()
            iid = "derived:%s" % display
            watch = {
                "kind": "derived",
                "role": "monitor",
                "iid": iid,
                "display": display,
                "symbol": None,
                "color": color,
                "points": collections.deque(),
                "last": "—",
                "last_num": None,
                "source_iid": source["iid"],
                "filter": filt,
                "filter_label": label,
                "filter_code": code,
                "plot": bool(item.get("plot", True)),
            }
            self.watches.append(watch)
            self._insert_watch_row(watch)
        src_time = data.get("time_src")
        if src_time:
            self.time_src.set(str(src_time))
        # Restore X axis (PC ms/us or assigned Watch e.g. Tick).
        xs = str(data.get("x_select") or "").strip()
        if not xs:
            if tr == TIME_REF_VAR and src_time:
                xs = str(src_time)
            elif self.x_axis.get() == "Time (us)":
                xs = X_AXIS_PC_US
            else:
                xs = X_AXIS_PC_MS
        if hasattr(self, "x_select"):
            self.x_select.set(xs)
        try:
            self._refresh_x_axis_choices()
            self._apply_x_select_to_time_ref(reset_tracker=True)
            self._sync_time_ref_ui()
            self._refresh_script_clock_label()
        except Exception:
            pass
        self._refresh_source_box()
        self._refresh_dash_cards()
        self._refresh_auto_targets()
        n = len(self.watches)
        if n:
            self.status.set("Restored last session (%d watches) — Connect / Run when ready" % n)
            try:
                self.run_btn.configure(state=tk.NORMAL)
            except Exception:
                pass

    def _build(self):
        root = tk.Frame(self.parent, bg=BG)
        root.pack(fill=tk.BOTH, expand=True)
        self._root = root

        # Shared acquisition chrome (always visible — Run works from any sub-page)
        link = tk.Frame(root, bg=BG)
        link.pack(fill=tk.X, padx=6, pady=4)
        tk.Label(link, text="ST-Link SWD", bg=BG, fg=INK).pack(side=tk.LEFT)
        self.probe = ttk.Combobox(link, width=28, state="readonly")
        self.probe.pack(side=tk.LEFT, padx=4)
        tk.Button(link, text="Refresh", command=self._refresh_probes).pack(side=tk.LEFT)
        tk.Label(link, text="MCU", bg=BG).pack(side=tk.LEFT, padx=(8, 0))
        ttk.Combobox(
            link, textvariable=self.target_name, width=12, state="readonly",
            values=tuple(targets.LABELS),
        ).pack(side=tk.LEFT, padx=4)
        self.swd_btn = tk.Button(link, text="Connect SWD", command=self._toggle_swd)
        self.swd_btn.pack(side=tk.LEFT, padx=4)
        tk.Label(link, text="Hz", bg=BG).pack(side=tk.LEFT, padx=(8, 0))
        tk.Entry(link, textvariable=self.rate_hz, width=5).pack(side=tk.LEFT, padx=2)
        tk.Label(link, text="(5–2000)", bg=BG, fg=MUTED, font=("Segoe UI", 8)).pack(side=tk.LEFT)
        self.run_btn = tk.Button(link, text="Run", command=self._toggle_run, state=tk.DISABLED)
        self.run_btn.pack(side=tk.LEFT, padx=4)
        tk.Label(link, textvariable=self.chip_link, bg="#e2e8f0", fg=INK,
                 font=("Segoe UI", 8), padx=6).pack(side=tk.RIGHT, padx=4)
        tk.Label(link, textvariable=self.chip_run, bg="#e2e8f0", fg=INK,
                 font=("Segoe UI", 8), padx=6).pack(side=tk.RIGHT, padx=4)
        self.chip_time_lbl = tk.Label(
            link, textvariable=self.chip_time, bg="#e2e8f0", fg=INK,
            font=("Segoe UI", 8), padx=6,
        )
        self.chip_time_lbl.pack(side=tk.RIGHT, padx=4)

        # CubeMonitor-style Studio sub-pages
        sub = tk.Frame(root, bg="#f1f5f9")
        sub.pack(fill=tk.X, padx=6)
        self._tab_btns = {}
        for key, title in (
            ("dashboard", "Dashboard"),
            ("variables", "Variables"),
            ("capture", "Capture"),
        ):
            btn = tk.Button(
                sub, text=title, font=("Segoe UI", 9), bd=0, padx=14, pady=5,
                bg="#f1f5f9", fg=INK, activebackground="#e2e8f0",
                command=lambda k=key: self._show_studio_tab(k),
            )
            btn.pack(side=tk.LEFT)
            self._tab_btns[key] = btn

        # Shared Time ref — same controls on every Studio tab (graph, scripts, capture).
        time_bar = tk.Frame(root, bg="#eef2ff", highlightthickness=1, highlightbackground="#c7d2fe")
        time_bar.pack(fill=tk.X, padx=6, pady=(0, 2))
        self._build_time_ref_bar(time_bar)

        host = tk.Frame(root, bg=BG)
        host.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        self._tab_frames = {
            "dashboard": tk.Frame(host, bg=BG),
            "variables": tk.Frame(host, bg=BG),
            "capture": tk.Frame(host, bg=BG),
        }
        self._build_dashboard(self._tab_frames["dashboard"])
        self._build_variables(self._tab_frames["variables"])
        self._build_capture(self._tab_frames["capture"])
        self._on_filter_picked()
        self._refresh_auto_targets()

        status_row = tk.Frame(root, bg=BG)
        status_row.pack(fill=tk.X, padx=8, pady=(2, 6))
        tk.Label(
            status_row, textvariable=self.status, bg=BG, fg=MUTED, anchor="w",
            font=("Segoe UI", 9),
        ).pack(fill=tk.X)
        self._refresh_probes()
        self._show_studio_tab("dashboard")

    def _show_studio_tab(self, which: str):
        self.studio_tab.set(which)
        for name, frame in self._tab_frames.items():
            if name == which:
                frame.pack(fill=tk.BOTH, expand=True)
            else:
                frame.pack_forget()
        for name, btn in self._tab_btns.items():
            active = name == which
            btn.configure(
                bg="#1d4ed8" if active else "#f1f5f9",
                fg="white" if active else INK,
                font=("Segoe UI", 9, "bold") if active else ("Segoe UI", 9),
            )
        if which == "dashboard":
            self._refresh_dash_cards()
            self._redraw_graph()

    def _build_time_ref_bar(self, parent):
        """Shared X-axis + Tick scale for Dashboard / Variables / Capture."""
        tk.Label(
            parent, text="X axis", bg="#eef2ff", fg=INK, font=("Segoe UI", 9, "bold"),
        ).pack(side=tk.LEFT, padx=(8, 4), pady=4)
        self.x_select = tk.StringVar(value=X_AXIS_PC_MS)
        self.x_select_box = ttk.Combobox(
            parent, textvariable=self.x_select, width=28, state="readonly",
            values=(X_AXIS_PC_MS, X_AXIS_PC_US),
        )
        self.x_select_box.pack(side=tk.LEFT, padx=2, pady=4)
        self.x_select_box.bind("<<ComboboxSelected>>", lambda _e: self._on_x_select_changed())

        # Hidden legacy vars kept in sync for scripts / redraw.
        self.time_ref_box = None
        self.time_pc_frame = tk.Frame(parent, bg="#eef2ff")  # unused pack — scale lives below
        self.time_var_frame = tk.Frame(parent, bg="#eef2ff")
        tk.Label(self.time_var_frame, text="Tick→time", bg="#eef2ff", fg=MUTED).pack(side=tk.LEFT)
        self.time_src_box = ttk.Combobox(
            self.time_var_frame, textvariable=self.time_src, width=1, state="readonly",
        )  # kept for API; X axis owns the watch pick
        self.time_scale_box = ttk.Combobox(
            self.time_var_frame, textvariable=self.time_scale, width=22, state="readonly",
            values=tuple(TIME_SCALE_PRESETS.keys()),
        )
        self.time_scale_box.pack(side=tk.LEFT, padx=2)
        self.time_scale_box.bind("<<ComboboxSelected>>", lambda _e: self._on_time_scale_changed())
        self.time_custom_entry = tk.Entry(
            self.time_var_frame, textvariable=self.time_scale_custom, width=7,
        )
        self.time_custom_entry.bind("<Return>", lambda _e: self._on_time_scale_changed())
        self.time_custom_entry.bind("<FocusOut>", lambda _e: self._on_time_scale_changed())
        self._time_bar_tail = tk.Label(
            parent, text="", bg="#eef2ff", fg=MUTED, font=("Segoe UI", 8),
        )
        self.time_script_clock = tk.StringVar(value="scripts t: PC s")
        tk.Label(
            parent, textvariable=self.time_script_clock,
            bg="#eef2ff", fg=MUTED, font=("Segoe UI", 8),
        ).pack(side=tk.LEFT, padx=(10, 8), pady=4)
        self._sync_time_ref_ui()
        self._refresh_x_axis_choices()
        self._refresh_script_clock_label()

    def _build_dashboard(self, parent):
        """Live curve first — all FOC measure/zoom features kept."""
        body = tk.PanedWindow(parent, orient=tk.HORIZONTAL, bg=BG, sashwidth=4)
        body.pack(fill=tk.BOTH, expand=True)

        left = tk.Frame(body, bg=BG, width=220)
        body.add(left, minsize=180)
        right = tk.Frame(body, bg=BG)
        body.add(right, minsize=420)

        cards = tk.LabelFrame(left, text="Live values", bg=BG, fg=INK)
        cards.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)
        self.dash_cards = tk.Frame(cards, bg=BG)
        self.dash_cards.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        tk.Label(
            cards, text="Add vars on Variables tab", bg=BG, fg=MUTED, font=("Segoe UI", 8),
        ).pack(anchor="w", padx=6, pady=(0, 4))

        range_row = tk.Frame(right, bg=BG)
        range_row.pack(fill=tk.X)
        tk.Label(
            range_row, text="X axis / Tick→time above · Plot ON/off on Variables Watch",
            bg=BG, fg=MUTED, font=("Segoe UI", 8),
        ).pack(side=tk.LEFT)
        self._time_buf_label = tk.Label(range_row, text="Buf s", bg=BG, fg=MUTED)
        self._time_buf_label.pack(side=tk.LEFT, padx=(12, 0))
        tk.Entry(range_row, textvariable=self.graph_span_s, width=4).pack(side=tk.LEFT, padx=2)

        tools = tk.Frame(right, bg="#f4f4f5")
        tools.pack(fill=tk.X, pady=(2, 0))
        tool_kw = dict(side=tk.LEFT, padx=2, pady=4)
        self.freeze_btn = tk.Button(tools, text="Freeze", width=7, command=self._freeze)
        self.freeze_btn.pack(**tool_kw)
        tk.Button(tools, text="Resume", width=7, command=self._resume).pack(**tool_kw)
        tk.Button(tools, text="X in", width=4, command=lambda: self._zoom_btn("x", True)).pack(**tool_kw)
        tk.Button(tools, text="X out", width=5, command=lambda: self._zoom_btn("x", False)).pack(**tool_kw)
        tk.Button(tools, text="Y in", width=4, command=lambda: self._zoom_btn("y", True)).pack(**tool_kw)
        tk.Button(tools, text="Y out", width=5, command=lambda: self._zoom_btn("y", False)).pack(**tool_kw)
        tk.Button(tools, text="Reset", width=5, command=self._reset_view).pack(**tool_kw)
        tk.Button(tools, text="Fit", width=4, command=self._fit_view).pack(**tool_kw)
        tk.Button(tools, text="Clear", width=5, command=self._clear_cursors).pack(**tool_kw)
        tk.Button(tools, text="Snapshot", width=9, command=self._snapshot).pack(**tool_kw)
        tk.Label(
            tools, text="CSV+JSON+PNG", bg="#f4f4f5", fg=MUTED, font=("Segoe UI", 8),
        ).pack(side=tk.LEFT, padx=(0, 10), pady=4)

        # Second row: Log — always visible on graph page.
        tools2 = tk.Frame(right, bg="#f4f4f5")
        tools2.pack(fill=tk.X)
        tk.Checkbutton(
            tools2, text="Log", variable=self.continuous, bg="#f4f4f5",
            activebackground="#f4f4f5", font=("Segoe UI", 9),
            command=self._on_continuous_toggle,
        ).pack(side=tk.LEFT, padx=4, pady=4)

        measure = tk.Frame(right, bg="#f8fafc")
        measure.pack(fill=tk.X, pady=(0, 2))
        self.cursor_lbl = tk.Label(
            measure, bg="#f8fafc", fg=INK, font=("Consolas", 9),
            text="A  —    B  —    Δx  —    Δy  —", anchor="w",
        )
        self.cursor_lbl.pack(fill=tk.X, padx=8, pady=(2, 4))

        self.graph = StudioGraph(right)
        self.graph.bind_input(
            self._on_plot_press,
            self._on_plot_drag,
            self._on_plot_release,
            self._on_plot_resize,
            on_pan_x=self._pan_x,
            on_pan_y=self._pan_y,
        )
        self._redraw_graph()

    def _build_variables(self, parent):
        """ELF catalog, Watch, Write, Analytics Code — all prior features kept."""
        bar = tk.Frame(parent, bg=BG)
        bar.pack(fill=tk.X, padx=2, pady=2)
        tk.Label(bar, text="ELF", bg=BG, fg=INK).pack(side=tk.LEFT)
        tk.Entry(bar, textvariable=self.elf_path, width=52).pack(side=tk.LEFT, padx=4)
        tk.Button(bar, text="Browse…", command=self._browse_elf).pack(side=tk.LEFT)
        tk.Button(bar, text="Load", command=lambda: self._load_elf(False, rebind=True)).pack(
            side=tk.LEFT, padx=4
        )
        tk.Button(bar, text="Refresh", command=self._refresh_elf).pack(side=tk.LEFT, padx=2)

        body = tk.PanedWindow(parent, orient=tk.HORIZONTAL, bg=BG, sashwidth=4)
        body.pack(fill=tk.BOTH, expand=True)

        left = tk.Frame(body, bg=BG, width=380)
        body.add(left, minsize=300)
        right = tk.Frame(body, bg=BG)
        body.add(right, minsize=280)

        cat = tk.LabelFrame(left, text="Display variables (ELF)", bg=BG, fg=INK)
        cat.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)
        filt = tk.Frame(cat, bg=BG)
        filt.pack(fill=tk.X, padx=4, pady=2)
        tk.Label(filt, text="Filter", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        ent = tk.Entry(filt, textvariable=self.filter_q)
        ent.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        self._filter_job = None

        def _deferred_filter(_e=None):
            if self._filter_job is not None:
                try:
                    self.parent.after_cancel(self._filter_job)
                except Exception:
                    pass
            self._filter_job = self.parent.after(120, lambda: self._apply_filter(populate_tree=True))

        ent.bind("<KeyRelease>", _deferred_filter)
        cols = ("name", "class", "addr", "type", "size")
        self.sym_tree = ttk.Treeview(cat, columns=cols, show="headings", height=8)
        self.sym_tree.heading("name", text="Name")
        self.sym_tree.heading("class", text="Class")
        self.sym_tree.heading("addr", text="Address")
        self.sym_tree.heading("type", text="Type")
        self.sym_tree.heading("size", text="Size")
        self.sym_tree.column("name", width=160)
        self.sym_tree.column("class", width=70)
        self.sym_tree.column("addr", width=90)
        self.sym_tree.column("type", width=70)
        self.sym_tree.column("size", width=40)
        self.sym_tree.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        self.sym_tree.bind("<Double-1>", lambda _e: self._add_selected())

        add_row = tk.Frame(cat, bg=BG)
        add_row.pack(fill=tk.X, padx=4, pady=2)
        tk.Label(add_row, text="Import as", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        ttk.Combobox(
            add_row, textvariable=self.add_role, values=("Monitor", "Write"),
            width=9, state="readonly",
        ).pack(side=tk.LEFT, padx=2)
        tk.Label(add_row, text="type", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        ttk.Combobox(add_row, textvariable=self.type_override, values=TYPE_CHOICES, width=9).pack(
            side=tk.LEFT, padx=2
        )
        tk.Button(add_row, text="Add →", command=self._add_selected).pack(side=tk.LEFT, padx=2)

        # Drive Link live copy — Monitor telemetry + Writable commands (UART via Drive Link).
        dl = tk.LabelFrame(left, text="Drive Link data", bg=BG, fg=INK)
        dl.pack(fill=tk.BOTH, expand=False, padx=2, pady=2)
        self.dl_status = tk.StringVar(value=drive_link_share.status_text())
        tk.Label(dl, textvariable=self.dl_status, bg=BG, fg=MUTED, font=("Segoe UI", 8)).pack(
            anchor="w", padx=6, pady=(2, 0)
        )
        dl_cols = ("name", "unit", "value")

        mon = tk.LabelFrame(dl, text="Monitor (read)", bg=BG, fg=INK)
        mon.pack(fill=tk.BOTH, expand=True, padx=4, pady=2)
        self.dl_tree = ttk.Treeview(mon, columns=dl_cols, show="headings", height=5)
        self.dl_tree.heading("name", text="Name")
        self.dl_tree.heading("unit", text="Unit")
        self.dl_tree.heading("value", text="Live")
        self.dl_tree.column("name", width=120)
        self.dl_tree.column("unit", width=50)
        self.dl_tree.column("value", width=90)
        self.dl_tree.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)
        self.dl_tree.bind("<Double-1>", lambda _e: self._add_drive_link_selected(role="monitor"))
        tk.Button(
            mon, text="Add Monitor →", command=lambda: self._add_drive_link_selected(role="monitor"),
        ).pack(anchor="e", padx=2, pady=(0, 2))

        wr_dl = tk.LabelFrame(dl, text="Writable (command)", bg=BG, fg=INK)
        wr_dl.pack(fill=tk.BOTH, expand=False, padx=4, pady=(0, 4))
        self.dl_write_tree = ttk.Treeview(wr_dl, columns=dl_cols, show="headings", height=2)
        self.dl_write_tree.heading("name", text="Name")
        self.dl_write_tree.heading("unit", text="Unit")
        self.dl_write_tree.heading("value", text="Cmd")
        self.dl_write_tree.column("name", width=120)
        self.dl_write_tree.column("unit", width=50)
        self.dl_write_tree.column("value", width=90)
        self.dl_write_tree.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)
        self.dl_write_tree.bind(
            "<Double-1>", lambda _e: self._add_drive_link_selected(role="write"),
        )
        tk.Button(
            wr_dl, text="Add Write →", command=lambda: self._add_drive_link_selected(role="write"),
        ).pack(anchor="e", padx=2, pady=(0, 2))

        self._fill_drive_link_tree()
        self._schedule_drive_link_peek()

        watch = tk.LabelFrame(right, text="Watch window (click Plot to show/hide on graph)", bg=BG, fg=INK)
        watch.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)
        wcols = ("plot", "name", "class", "value", "color")
        self.watch_tree = ttk.Treeview(watch, columns=wcols, show="headings", height=10)
        self.watch_tree.heading("plot", text="Plot")
        self.watch_tree.heading("name", text="Name")
        self.watch_tree.heading("class", text="Class")
        self.watch_tree.heading("value", text="Value")
        self.watch_tree.heading("color", text="Color")
        self.watch_tree.column("plot", width=40, anchor="center")
        self.watch_tree.column("name", width=150)
        self.watch_tree.column("class", width=70)
        self.watch_tree.column("value", width=90)
        self.watch_tree.column("color", width=60)
        self.watch_tree.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        wr = tk.Frame(watch, bg=BG)
        wr.pack(fill=tk.X, padx=4, pady=2)
        tk.Button(wr, text="Remove", command=self._remove_watch).pack(side=tk.LEFT)
        tk.Button(wr, text="Clear", command=self._clear_watches).pack(side=tk.LEFT, padx=4)
        tk.Button(wr, text="Plot all", command=lambda: self._set_all_plot(True)).pack(side=tk.LEFT, padx=4)
        tk.Button(wr, text="Plot none", command=lambda: self._set_all_plot(False)).pack(side=tk.LEFT)
        tk.Entry(wr, textvariable=self.write_value, width=10).pack(side=tk.LEFT, padx=4)
        tk.Button(wr, text="Write", command=self._write_selected).pack(side=tk.LEFT)
        self.watch_tree.bind("<<TreeviewSelect>>", lambda _e: self._on_watch_selected())
        self.watch_tree.bind("<Button-1>", self._on_watch_tree_click)

        auto = tk.LabelFrame(right, text="Write automation (Python script)", bg=BG, fg=INK)
        auto.pack(fill=tk.X, padx=2, pady=2)
        ar0 = tk.Frame(auto, bg=BG)
        ar0.pack(fill=tk.X, padx=4, pady=2)
        tk.Label(ar0, text="Target", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        self.auto_target_box = ttk.Combobox(
            ar0, textvariable=self.auto_target, width=18, state="readonly",
        )
        self.auto_target_box.pack(side=tk.LEFT, padx=2)
        self.auto_target_box.bind("<<ComboboxSelected>>", lambda _e: self._on_auto_target_picked())
        tk.Checkbutton(
            ar0, text="Enable", variable=self.auto_enable, bg=BG,
            command=self._on_auto_enable_toggled,
        ).pack(side=tk.LEFT, padx=4)
        tk.Label(ar0, text="Hz", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        tk.Entry(ar0, textvariable=self.auto_hz, width=5).pack(side=tk.LEFT, padx=2)
        tk.Label(ar0, text="Template", bg=BG, fg=MUTED).pack(side=tk.LEFT, padx=(6, 0))
        ttk.Combobox(
            ar0, textvariable=self.auto_template,
            values=tuple(analytics.WRITE_GEN_TEMPLATES.keys()),
            width=12, state="readonly",
        ).pack(side=tk.LEFT, padx=2)
        tk.Button(ar0, text="Load", command=self._load_auto_template).pack(side=tk.LEFT, padx=2)
        ar1 = tk.Frame(auto, bg=BG)
        ar1.pack(fill=tk.X, padx=4, pady=2)
        tk.Label(ar1, text="Script", bg=BG, fg=MUTED).pack(side=tk.LEFT, anchor="n", pady=2)
        auto_code_frame = tk.Frame(ar1, bg=BG)
        auto_code_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)
        self.auto_code_text = tk.Text(
            auto_code_frame, height=5, width=40, font=("Consolas", 9),
            wrap=tk.WORD, relief=tk.SOLID, borderwidth=1,
        )
        self.auto_code_text.pack(fill=tk.BOTH, expand=True)
        self.auto_code_text.insert("1.0", analytics.write_gen_template(analytics.DEFAULT_WRITE_TEMPLATE))
        ar_btns = tk.Frame(ar1, bg=BG)
        ar_btns.pack(side=tk.LEFT, padx=4, anchor="n")
        tk.Button(ar_btns, text="Start", command=self._auto_start).pack(fill=tk.X, pady=1)
        tk.Button(ar_btns, text="Stop", command=self._auto_stop_selected).pack(fill=tk.X, pady=1)
        tk.Button(ar_btns, text="Reset", command=self._auto_reset).pack(fill=tk.X, pady=1)
        ar2 = tk.Frame(auto, bg=BG)
        ar2.pack(fill=tk.X, padx=4, pady=(0, 2))
        tk.Label(ar2, text="Status", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        tk.Label(ar2, textvariable=self.auto_status, bg=BG, fg=INK, width=12, anchor="w").pack(
            side=tk.LEFT, padx=4
        )
        tk.Label(ar2, text="Value", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        tk.Label(ar2, textvariable=self.auto_value_disp, bg=BG, fg=INK, width=12, anchor="w").pack(
            side=tk.LEFT, padx=4
        )
        tk.Label(
            auto, text=analytics.WRITE_GEN_GUIDE, bg=BG, fg=MUTED, font=("Segoe UI", 8),
            wraplength=420, justify=tk.LEFT,
        ).pack(anchor="w", padx=6, pady=(0, 4))

        an = tk.LabelFrame(right, text="Data analytics (Python filters)", bg=BG, fg=INK)
        an.pack(fill=tk.X, padx=2, pady=2)
        ar = tk.Frame(an, bg=BG)
        ar.pack(fill=tk.X, padx=4, pady=2)
        tk.Label(ar, text="Source", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        self.source_box = ttk.Combobox(ar, textvariable=self.analytics_source, width=18, state="readonly")
        self.source_box.pack(side=tk.LEFT, padx=2)
        tk.Label(ar, text="Filter", bg=BG, fg=MUTED).pack(side=tk.LEFT)
        self.filter_box = ttk.Combobox(
            ar, textvariable=self.analytics_filter,
            values=tuple(analytics.filter_labels()), width=16, state="readonly",
        )
        self.filter_box.pack(side=tk.LEFT, padx=2)
        self.filter_box.bind("<<ComboboxSelected>>", lambda _e: self._on_filter_picked())
        tk.Button(ar, text="Edit filters…", command=self._edit_filters).pack(side=tk.LEFT, padx=4)
        ar2 = tk.Frame(an, bg=BG)
        ar2.pack(fill=tk.X, padx=4, pady=2)
        tk.Label(ar2, text="Code", bg=BG, fg=MUTED).pack(side=tk.LEFT, anchor="n", pady=2)
        code_frame = tk.Frame(ar2, bg=BG)
        code_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)
        self.code_text = tk.Text(
            code_frame, height=6, width=40, font=("Consolas", 9),
            wrap=tk.WORD, relief=tk.SOLID, borderwidth=1,
        )
        self.code_text.pack(fill=tk.BOTH, expand=True)
        tk.Button(ar2, text="Create derived →", command=self._create_derived).pack(
            side=tk.LEFT, padx=4, anchor="n"
        )
        tk.Label(
            an, text=EXPR_GUIDE, bg=BG, fg=MUTED, font=("Segoe UI", 8),
            wraplength=420, justify=tk.LEFT,
        ).pack(anchor="w", padx=6, pady=(0, 4))

    def _build_capture(self, parent):
        """Capture settings: save Folder only. Snapshot / Log live on Dashboard graph."""
        box = tk.LabelFrame(parent, text="Capture settings", bg=BG, fg=INK)
        box.pack(fill=tk.BOTH, expand=True, padx=12, pady=12)

        tk.Label(
            box,
            text="Time ref (PC / Variable / SysTick) is the shared bar above all tabs — "
                 "same clock for graph X, filter t/dt, and write scripts.",
            bg=BG, fg=MUTED, wraplength=640, justify=tk.LEFT, font=("Segoe UI", 9),
        ).pack(anchor="w", padx=12, pady=(12, 4))

        folder_row = tk.Frame(box, bg=BG)
        folder_row.pack(fill=tk.X, padx=12, pady=(8, 6))
        tk.Label(folder_row, text="Save folder", bg=BG, fg=INK, font=("Segoe UI", 10)).pack(
            side=tk.LEFT
        )
        tk.Button(folder_row, text="Choose Folder…", command=self._choose_folder, width=16).pack(
            side=tk.LEFT, padx=10
        )
        self.folder_state_lbl = tk.Label(
            folder_row, text="Not set", bg=BG, fg=MUTED, font=("Segoe UI", 9),
        )
        self.folder_state_lbl.pack(side=tk.LEFT, padx=4)

        self.export_lbl = tk.Label(box, text="", bg=BG, fg=MUTED, anchor="w")
        self.export_lbl.pack(fill=tk.X, padx=12, pady=(8, 4))
        tk.Label(
            box,
            text="Folder path is never shown. Use Dashboard: Snapshot (CSV+JSON+PNG), "
                 "Log (continuous CSV+JSONL while Run).",
            bg=BG, fg=MUTED, wraplength=640, justify=tk.LEFT, font=("Segoe UI", 9),
        ).pack(anchor="w", padx=12, pady=(0, 12))
        if self.snap_dir and os.path.isdir(self.snap_dir):
            self._set_folder_state(True)

    def _refresh_dash_cards(self):
        for child in self.dash_cards.winfo_children():
            child.destroy()
        self._dash_value_labels.clear()
        if not self.watches:
            tk.Label(self.dash_cards, text="No watches yet", bg=BG, fg=MUTED).pack(anchor="w")
            return
        for w in self.watches:
            row = tk.Frame(self.dash_cards, bg="#ffffff", highlightbackground=GRID, highlightthickness=1)
            row.pack(fill=tk.X, pady=4, padx=2, ipady=4)
            top = tk.Frame(row, bg="#ffffff")
            top.pack(fill=tk.X, padx=6, pady=(4, 0))
            tk.Label(top, text="●", fg=w["color"], bg="#ffffff", font=("Segoe UI", 10)).pack(side=tk.LEFT)
            name = w["display"]
            if "." in name and len(name) > 24:
                short = "…" + name.split(".")[-1]
            else:
                short = name if len(name) <= 26 else (name[:23] + "…")
            tk.Label(top, text=short, bg="#ffffff", fg=MUTED, font=("Segoe UI", 8), anchor="w").pack(
                side=tk.LEFT, fill=tk.X, expand=True, padx=4
            )
            val = tk.Label(
                row, text=w.get("last", "—"), bg="#ffffff", fg=INK,
                font=("Consolas", 14, "bold"), anchor="e",
            )
            val.pack(fill=tk.X, padx=8, pady=(0, 4))
            self._dash_value_labels[w["iid"]] = val

    def _update_dash_card_values(self):
        for w in self.watches:
            lbl = self._dash_value_labels.get(w["iid"])
            if lbl is not None:
                lbl.configure(text=w.get("last", "—"), fg=w.get("color", INK))

    def _update_status_chips(self):
        parts = []
        if self.swd.connected:
            parts.append(self.target_name.get())
            if self.swd.swd_hz:
                parts.append(swd_mem.format_swd_hz(self.swd.swd_hz))
        else:
            parts.append("SWD off")
        if drive_link_share.is_fresh():
            parts.append("DL live")
        elif drive_link_share.snapshot():
            parts.append("DL stale")
        self.chip_link.set(" · ".join(parts))
        if self.running:
            self.chip_run.set("Running · %d Hz" % self._rate())
        elif self.frozen:
            self.chip_run.set("Frozen")
        else:
            self.chip_run.set("Idle")
        self._refresh_time_chip()

    def _browse_elf(self):
        path = filedialog.askopenfilename(
            title="Import ELF",
            filetypes=[("ELF", "*.elf *.out *.axf"), ("All", "*.*")],
        )
        if path:
            self.elf_path.set(path)
            self._load_elf(False, rebind=True)

    def _refresh_elf(self):
        """Reload ELF from disk and rebind all MCU watches to new addresses."""
        path = self.elf_path.get().strip()
        if not path:
            self.status.set("Choose an ELF path")
            return
        if not os.path.isfile(path):
            messagebox.showerror("ELF", "File not found:\n%s" % path)
            return
        self._load_elf(silent=False, rebind=True)

    def _load_elf(self, silent: bool, rebind: bool = True, populate_tree: bool = True):
        path = self.elf_path.get().strip()
        if not path:
            self.status.set("Choose an ELF path")
            return
        # Skip identical reload unless explicit Refresh/Load (rebind path).
        if (
            silent
            and not rebind
            and self._elf_loaded_path
            and os.path.normcase(os.path.abspath(path))
            == os.path.normcase(os.path.abspath(self._elf_loaded_path))
            and self.symbols
        ):
            return
        try:
            self.symbols = elf_symbols.load_elf_symbols(path)
        except Exception as exc:
            self.symbols = []
            self._symbol_by_name = {}
            self._elf_loaded_path = None
            self.status.set(str(exc))
            if not silent:
                messagebox.showerror("ELF", str(exc))
            return
        self._rebuild_symbol_index()
        self._elf_loaded_path = path
        self._write_text("studio_elf.txt", path)
        self._apply_filter(populate_tree=populate_tree)
        dotted = sum(1 for s in self.symbols if "." in s.name)
        msg = "Loaded %d symbols (%d struct members) from %s" % (
            len(self.symbols),
            dotted,
            os.path.basename(path),
        )
        if rebind and self.watches:
            n_ok, missing = self._rebind_mcu_watches_after_elf()
            msg += " · rebound %d MCU watch(es)" % n_ok
            if missing:
                msg += " · missing: %s" % ", ".join(missing[:6])
                if not silent:
                    messagebox.showwarning(
                        "ELF refresh",
                        "These Watch names are not in the new ELF:\n%s"
                        % "\n".join(missing),
                    )
            try:
                self._save_session()
            except Exception:
                pass
        self.status.set(msg)

    def _elf_class(self, sym: elf_symbols.Symbol) -> str:
        return "Write" if sym.writable else "Monitor"

    def _apply_filter(self, populate_tree: bool = True):
        self.filtered = elf_symbols.filter_symbols(self.symbols, self.filter_q.get())
        if not populate_tree or not hasattr(self, "sym_tree"):
            return
        tree = self.sym_tree
        tree.delete(*tree.get_children())
        # Cap catalog rows so UI never freezes on huge ELFs.
        limit = 800 if self.filter_q.get().strip() else 400
        for sym in self.filtered[:limit]:
            tree.insert(
                "",
                tk.END,
                iid="%s@%08x" % (sym.name, sym.address),
                values=(
                    sym.name,
                    self._elf_class(sym),
                    "0x%08X" % sym.address,
                    sym.type_name,
                    sym.size,
                ),
            )
        if len(self.filtered) > limit:
            self.status.set(
                "Filter shows first %d of %d matches — refine Filter text" % (limit, len(self.filtered))
            )

    def _selected_catalog_symbol(self) -> Optional[elf_symbols.Symbol]:
        sel = self.sym_tree.selection()
        if not sel:
            return None
        iid = sel[0]
        try:
            name, addr_s = iid.rsplit("@", 1)
            addr = int(addr_s, 16)
        except ValueError:
            return None
        for sym in self.filtered:
            if sym.name == name and sym.address == addr:
                return elf_symbols.override_type(sym, self.type_override.get())
        return None

    def _next_color(self) -> str:
        color = COLORS[self._color_i % len(COLORS)]
        self._color_i += 1
        return color

    def _watch_iid(self, watch: dict) -> str:
        return watch["iid"]

    def _refresh_source_box(self):
        names = [
            w["display"]
            for w in self.watches
            if w["kind"] in ("mcu", "drive_link")
        ]
        self.source_box["values"] = names
        if names and self.analytics_source.get() not in names:
            self.analytics_source.set(names[0])
        elif not names:
            self.analytics_source.set("")
        self._refresh_x_axis_choices()

    def _x_select_choices(self) -> Tuple[str, ...]:
        names = [w["display"] for w in self.watches]
        return (X_AXIS_PC_MS, X_AXIS_PC_US) + tuple(names)

    def _refresh_x_axis_choices(self):
        """Refresh X-axis list: PC ms/us + every Watch (assign Tick etc.)."""
        choices = self._x_select_choices()
        if hasattr(self, "x_select_box"):
            self.x_select_box["values"] = choices
            cur = self.x_select.get() if hasattr(self, "x_select") else ""
            if cur not in choices:
                if self.time_ref.get() == TIME_REF_VAR and self.time_src.get() in choices:
                    self.x_select.set(self.time_src.get())
                elif self.x_axis.get() == "Time (us)":
                    self.x_select.set(X_AXIS_PC_US)
                else:
                    self.x_select.set(X_AXIS_PC_MS)
        if hasattr(self, "time_src_box"):
            names = [w["display"] for w in self.watches]
            self.time_src_box["values"] = tuple(names)
        self._apply_x_select_to_time_ref(reset_tracker=False)
        self._sync_time_ref_ui()

    def _apply_x_select_to_time_ref(self, reset_tracker: bool = True) -> None:
        """Map X-axis dropdown → internal time_ref / time_src / x_axis."""
        if not hasattr(self, "x_select"):
            return
        val = (self.x_select.get() or X_AXIS_PC_MS).strip()
        if val == X_AXIS_PC_US:
            self.time_ref.set(TIME_REF_PC)
            self.x_axis.set("Time (us)")
            self.time_src.set("")
        elif val == X_AXIS_PC_MS or val in ("Time (ms)", TIME_REF_PC, ""):
            self.time_ref.set(TIME_REF_PC)
            self.x_axis.set("Time (ms)")
            self.time_src.set("")
        else:
            self.time_ref.set(TIME_REF_VAR)
            self.time_src.set(val)
            self.x_axis.set(val)
        self._sync_rt_time_cache()

    def _on_x_select_changed(self) -> None:
        self._apply_x_select_to_time_ref(reset_tracker=True)
        # HFOT 1 ms software counter: 1 tick = 1 ms (uint16 wrap).
        src = (self.time_src.get() or "").strip().lower()
        if self.time_ref.get() == TIME_REF_VAR and (
            "task_1msec_cnt" in src or src.endswith(".task_1msec_cnt")
        ):
            self.time_scale.set("1 ms task: 1 tick = 1 ms")
        self._reset_time_ref_tracker()
        self._sync_time_ref_ui()
        self._refresh_script_clock_label()
        self._redraw_graph()
        try:
            self._save_session()
        except Exception:
            pass

    def _sync_time_ref_ui(self) -> None:
        """Show Tick→time scale only when X axis is a Watch variable."""
        if not hasattr(self, "time_var_frame"):
            return
        self.time_var_frame.pack_forget()
        if self.time_ref.get() == TIME_REF_VAR:
            # Pack scale just after the X combobox.
            self.time_var_frame.pack(side=tk.LEFT, padx=(6, 0), after=self.x_select_box)
            self._on_time_scale_changed(redraw=False)
        if not hasattr(self, "x_select"):
            return
        if self.time_ref.get() == TIME_REF_VAR:
            src = self.time_src.get().strip()
            if src and self.x_select.get() != src:
                self.x_select.set(src)
        else:
            want = X_AXIS_PC_US if self.x_axis.get() == "Time (us)" else X_AXIS_PC_MS
            if self.x_select.get() != want:
                self.x_select.set(want)

    def _on_time_ref_changed(self) -> None:
        # Legacy hook — keep X dropdown as source of truth.
        self._on_x_select_changed()

    def _on_time_src_changed(self) -> None:
        src = self.time_src.get().strip()
        if src and hasattr(self, "x_select"):
            self.x_select.set(src)
        self._on_x_select_changed()

    def _on_time_scale_changed(self, redraw: bool = True) -> None:
        preset = self.time_scale.get()
        show_custom = preset.startswith("Custom")
        if hasattr(self, "time_custom_entry"):
            if show_custom:
                if not self.time_custom_entry.winfo_ismapped():
                    self.time_custom_entry.pack(side=tk.LEFT, padx=2)
            else:
                self.time_custom_entry.pack_forget()
        if redraw:
            self._reset_time_ref_tracker()
            self._redraw_graph()

    def _time_divisor_and_unit(self) -> Tuple[float, str]:
        """Return (ticks per display unit, unit). Δx = Δtick / divisor."""
        preset = self.time_scale.get()
        spec = TIME_SCALE_PRESETS.get(preset)
        if spec is None:
            return 1.0, ""
        div, unit = spec
        if preset.startswith("Custom") or div <= 0.0:
            try:
                div = float(self.time_scale_custom.get().strip() or "1000")
            except ValueError:
                div = 1000.0
            div = max(1e-12, div)
            unit = "ms"
        # HFOT task_1msec_cnt is already ms (uint16, +1/ms). Raw = those ms as-is.
        src = (self.time_src.get() or "").strip().lower()
        if (not unit) and (
            "task_1msec_cnt" in src or src.endswith(".task_1msec_cnt")
        ):
            unit = "ms"
        return float(div), unit

    def _sync_rt_time_cache(self) -> None:
        """Snapshot Time-ref settings for the capture thread (UI thread only)."""
        self._rt_time_ref_is_var = self.time_ref.get() == TIME_REF_VAR
        self._rt_time_src = self.time_src.get().strip()
        div, unit = self._time_divisor_and_unit()
        self._rt_time_div = float(div) if div else 1000.0
        self._rt_time_unit = unit or "ms"
        # uint16 HFOT 1 ms cnt vs uint32 SysTick / Tick.
        bits = TICK_WRAP_BITS
        src_l = self._rt_time_src.lower()
        if "task_1msec_cnt" in src_l or self.time_scale.get().startswith("1 ms task"):
            bits = 16
        else:
            for w in self.watches:
                if w.get("display") == self._rt_time_src and w.get("kind") == "mcu":
                    sym = w.get("symbol")
                    if sym is not None and int(getattr(sym, "size", 4) or 4) <= 2:
                        bits = 16
                    break
        self._rt_tick_bits = bits
        try:
            self._rt_retain_s = float(self._retain_s())
        except Exception:
            self._rt_retain_s = RETAIN_S

    def _reset_time_ref_tracker(self) -> None:
        self._sync_rt_time_cache()
        with self._time_lock:
            self._x_var_t0 = None
            self._tick_prev_raw = None
            self._tick_prev_pc = None
            self._mcu_x_accum = 0.0
            self._mcu_x_series.clear()
            self._tick_skew = False
            self._tick_last_dt_mcu = 0.0
            self._tick_last_dt_pc = 0.0
        # pulse_until / filter state must not keep old timebase values
        self._reset_derived_filter_state()
        self._refresh_time_chip()
        self._refresh_script_clock_label()

    def _reset_derived_filter_state(self) -> None:
        for w in self.watches:
            if w.get("kind") != "derived":
                continue
            filt = w.get("filter")
            if filt is not None and hasattr(filt, "reset"):
                try:
                    filt.reset()
                except Exception:
                    pass

    def _refresh_script_clock_label(self) -> None:
        if not hasattr(self, "time_script_clock"):
            return
        if self.time_ref.get() != TIME_REF_VAR:
            unit = "ms" if self.x_axis.get() == "Time (ms)" else "us"
            self.time_script_clock.set(
                "scripts/filters t,dt: PC seconds since Run · graph X: PC %s"
                % unit
            )
            return
        src = self.time_src.get().strip() or "?"
        _div, unit = self._time_divisor_and_unit()
        scale = self.time_scale.get()
        short = scale.split(":")[0] if ":" in scale else scale
        self.time_script_clock.set(
            "scripts/filters t,dt: MCU seconds (%s → %s) · graph X: %s (%s)"
            % (src, short.strip(), src, unit or "raw")
        )

    def _mcu_accum_seconds_unlocked(self) -> float:
        """MCU integrated time in seconds (call with _time_lock held)."""
        unit = self._rt_time_unit
        if unit == "ms":
            return float(self._mcu_x_accum) / 1000.0
        if unit == "us":
            return float(self._mcu_x_accum) / 1.0e6
        return float(self._mcu_x_accum)

    def _script_time_seconds_at(self, t_pc: float) -> float:
        """t for filters/write scripts.

        Variable + live MCU ticks while sampling → MCU seconds.
        Otherwise PC wall time (WriteGenerator zeros at first tick) so write
        automation advances without pressing Studio Run.
        Thread-safe: uses _rt_* cache, not Tk StringVars.
        """
        with self._time_lock:
            if (
                self._rt_time_ref_is_var
                and self.running
                and self._tick_prev_raw is not None
            ):
                return self._mcu_accum_seconds_unlocked()
        if self._t0_run is not None:
            return float(t_pc - self._t0_run)
        return float(t_pc)

    def _copy_mcu_x_series(self) -> Optional[collections.deque]:
        with self._time_lock:
            if not self._mcu_x_series:
                return None
            return collections.deque(self._mcu_x_series)

    @staticmethod
    def _uint_tick_delta(curr: int, prev: int, bits: int = TICK_WRAP_BITS) -> int:
        """Forward delta with modular wrap (e.g. uint32 SysTick)."""
        mask = (1 << bits) - 1
        return (int(curr) - int(prev)) & mask

    def _refresh_time_chip(self) -> None:
        if not hasattr(self, "chip_time_lbl"):
            return
        with self._time_lock:
            ref_var = self.time_ref.get() == TIME_REF_VAR
            prev = self._tick_prev_raw
            dt_mcu = self._tick_last_dt_mcu
            dt_pc = self._tick_last_dt_pc
            skew = self._tick_skew
        if not ref_var:
            self.chip_time.set("")
            self.chip_time_lbl.configure(bg="#e2e8f0", fg=INK)
            return
        _div, unit = self._time_divisor_and_unit()
        u = unit or "u"
        if prev is None:
            self.chip_time.set("MCU Δ —")
            self.chip_time_lbl.configure(bg="#e2e8f0", fg=INK)
            return
        text = "MCU Δ %.3g %s · PC Δ %.3g %s" % (dt_mcu, u, dt_pc, u if u else "ms")
        if skew:
            self.chip_time.set("SKEW · " + text)
            self.chip_time_lbl.configure(bg="#fecaca", fg="#991b1b")
        else:
            self.chip_time.set(text)
            self.chip_time_lbl.configure(bg="#dcfce7", fg="#166534")

    def _hfot_ms_axis(self) -> bool:
        """True when X is 1 tick = 1 ms (HFOT task_1msec_cnt raw / 1 ms task)."""
        return (
            bool(self._rt_time_ref_is_var)
            and float(self._rt_time_div) == 1.0
            and (self._rt_time_unit or "") == "ms"
            and int(getattr(self, "_rt_tick_bits", 32) or 32) <= 16
        )

    def _densify_watch_points_ms(self, t0: float, t1: float, d_tick: int) -> None:
        """Insert linear Y samples for skipped HFOT ms between t0 and t1 (PC times).

        Uses MCU X timestamps already filled by _feed_time_ref_sample so graph
        x_by_t keys match (points with unknown t_pc are dropped when drawing).
        """
        if d_tick < 2 or d_tick > HFOT_MS_FILL_MAX:
            return
        t0 = float(t0)
        t1 = float(t1)
        with self._time_lock:
            mids = [float(t) for t, _x in self._mcu_x_series if t0 < float(t) < t1]
        if not mids:
            # Fallback: same PC spacing used when feeding X.
            mids = [
                t0 + (k / float(d_tick)) * (t1 - t0) for k in range(1, int(d_tick))
            ]
        if len(mids) > HFOT_MS_FILL_MAX:
            step = max(1, len(mids) // HFOT_MS_FILL_MAX)
            mids = mids[::step][:HFOT_MS_FILL_MAX]
        retain = self._retain_s()
        for w in self.watches:
            pts = w.get("points")
            if pts is None or len(pts) < 2:
                continue
            if abs(float(pts[-1][0]) - t1) > 1e-3:
                continue
            t_end, y_end = pts.pop()
            t_start, y_start = float(pts[-1][0]), float(pts[-1][1])
            y_end = float(y_end)
            span_t = float(t_end) - t_start
            for t_i in mids:
                if span_t <= 0.0:
                    yi = y_end
                else:
                    frac = (float(t_i) - t_start) / span_t
                    yi = y_start + frac * (y_end - y_start)
                pts.append((float(t_i), yi))
            pts.append((float(t_end), y_end))
            while pts and (t1 - pts[0][0]) > retain:
                pts.popleft()

    def _feed_time_ref_sample(self, t_pc: float, sample: dict):
        """Wrap-safe tick Δ → display units; compare to PC Δ; build MCU X series.

        Safe from the capture thread: uses _rt_* cache only (no Tk StringVars).
        Chip/status UI updates are throttled so after(0) cannot flood Tk.
        Returns (t_prev_pc, t_pc, d_tick) when HFOT ms fill applies, else None.
        """
        self._ms_fill = None
        if not self._rt_time_ref_is_var:
            return None
        src = self._rt_time_src
        if not src or src not in sample:
            return None
        try:
            raw_f = float(sample[src])
        except (TypeError, ValueError):
            return None
        div = self._rt_time_div
        unit = self._rt_time_unit
        bits = int(getattr(self, "_rt_tick_bits", TICK_WRAP_BITS) or TICK_WRAP_BITS)
        bits = 16 if bits <= 16 else 32
        mask = (1 << bits) - 1
        raw_i = int(round(raw_f)) & mask
        retain = self._rt_retain_s
        status_msg = None
        need_chip = False
        fill_info = None
        hfot_ms = (
            float(div) == 1.0
            and (unit or "") == "ms"
            and bits <= 16
        )

        with self._time_lock:
            if self._tick_prev_raw is None or self._tick_prev_pc is None:
                self._tick_prev_raw = raw_i
                self._tick_prev_pc = float(t_pc)
                self._mcu_x_accum = 0.0
                self._mcu_x_series.append((float(t_pc), 0.0))
                self._tick_last_dt_mcu = 0.0
                self._tick_last_dt_pc = 0.0
                self._tick_skew = False
                need_chip = True
            else:
                d_tick = self._uint_tick_delta(raw_i, self._tick_prev_raw, bits=bits)
                t_prev = float(self._tick_prev_pc)
                dt_pc_ms = max(0.0, (float(t_pc) - t_prev) * 1000.0)
                dt_mcu = float(d_tick) / div
                if unit == "us":
                    dt_pc = dt_pc_ms * 1000.0
                    jump_lim = TIME_REF_JUMP_UNITS * 1000.0
                    skew_abs = TIME_SKEW_ABS_MS * 1000.0
                    skew_min_pc = TIME_SKEW_MIN_PC_MS * 1000.0
                else:
                    dt_pc = dt_pc_ms
                    jump_lim = TIME_REF_JUMP_UNITS
                    skew_abs = TIME_SKEW_ABS_MS
                    skew_min_pc = TIME_SKEW_MIN_PC_MS

                if d_tick > 0 and dt_mcu > jump_lim:
                    self._tick_prev_raw = raw_i
                    self._tick_prev_pc = float(t_pc)
                    self._tick_last_dt_mcu = 0.0
                    self._tick_last_dt_pc = dt_pc
                    self._tick_skew = True
                    need_chip = True
                    status_msg = (
                        "Time ref resync: tick jump Δ=%d (limit %.0f %s) — check counter reset"
                        % (d_tick, jump_lim, unit or "u")
                    )
                elif hfot_ms and d_tick >= 1:
                    # Exact integer ms from uint16 cnt; interpolate skipped ms.
                    accum0 = float(self._mcu_x_accum)
                    n_fill = min(int(d_tick), HFOT_MS_FILL_MAX)
                    for k in range(1, n_fill):
                        frac = k / float(d_tick)
                        t_i = t_prev + frac * (float(t_pc) - t_prev)
                        self._mcu_x_series.append((t_i, accum0 + float(k)))
                    self._mcu_x_accum = accum0 + float(d_tick)
                    self._mcu_x_series.append((float(t_pc), float(self._mcu_x_accum)))
                    while self._mcu_x_series and (t_pc - self._mcu_x_series[0][0]) > retain:
                        self._mcu_x_series.popleft()
                    self._tick_last_dt_mcu = float(d_tick)
                    self._tick_last_dt_pc = dt_pc
                    skew = False
                    if dt_pc >= skew_min_pc:
                        err = abs(float(d_tick) - dt_pc)
                        if err > max(skew_abs, TIME_SKEW_FRAC * dt_pc):
                            skew = True
                    self._tick_skew = skew
                    self._tick_prev_raw = raw_i
                    self._tick_prev_pc = float(t_pc)
                    need_chip = True
                    if d_tick >= 2 and d_tick <= HFOT_MS_FILL_MAX:
                        fill_info = (t_prev, float(t_pc), int(d_tick))
                    if skew:
                        status_msg = (
                            "Time ref SKEW: MCU Δ=%.3g %s vs PC Δ=%.3g %s (SWD lag or missed ticks)"
                            % (float(d_tick), unit or "u", dt_pc, unit or "u")
                        )
                else:
                    # Smooth X (ms): soften SWD gaps; blend toward PC Δ when close.
                    if d_tick > 0 and dt_pc > 0:
                        max_step = max(dt_pc * 3.0, 1.0 if unit != "us" else 1000.0)
                        if dt_mcu > max_step:
                            dt_mcu = max_step
                        if abs(dt_mcu - dt_pc) <= max(dt_pc * 0.5, skew_abs):
                            dt_mcu = 0.70 * dt_mcu + 0.30 * dt_pc
                    elif d_tick == 0 and dt_pc > 0:
                        # Float Tick lost low bits — advance X with PC so capture stays smooth.
                        dt_mcu = dt_pc
                    self._mcu_x_accum += dt_mcu
                    self._mcu_x_series.append((float(t_pc), float(self._mcu_x_accum)))
                    while self._mcu_x_series and (t_pc - self._mcu_x_series[0][0]) > retain:
                        self._mcu_x_series.popleft()
                    self._tick_last_dt_mcu = dt_mcu
                    self._tick_last_dt_pc = dt_pc
                    skew = False
                    if dt_pc >= skew_min_pc:
                        err = abs(dt_mcu - dt_pc)
                        if err > max(skew_abs, TIME_SKEW_FRAC * dt_pc):
                            skew = True
                    self._tick_skew = skew
                    self._tick_prev_raw = raw_i
                    self._tick_prev_pc = float(t_pc)
                    need_chip = True
                    if skew:
                        status_msg = (
                            "Time ref SKEW: MCU Δ=%.3g %s vs PC Δ=%.3g %s (SWD lag or missed ticks)"
                            % (dt_mcu, unit or "u", dt_pc, unit or "u")
                        )

        self._ms_fill = fill_info
        now = time.time()
        if need_chip and (now - self._rt_chip_last_t) >= 0.25:
            self._rt_chip_last_t = now
            try:
                self.parent.after(0, self._refresh_time_chip)
            except Exception:
                pass
        if status_msg and (now - self._rt_status_last_t) >= 1.0:
            self._rt_status_last_t = now
            try:
                self.parent.after(0, lambda m=status_msg: self.status.set(m))
            except Exception:
                pass
        return fill_info

    def _scale_x_series(
        self, points: Optional[collections.deque]
    ) -> Optional[collections.deque]:
        """Fallback absolute scale if delta series empty."""
        if points is None or len(points) == 0:
            return points
        div, _unit = self._time_divisor_and_unit()
        if self._x_var_t0 is None:
            self._x_var_t0 = float(points[0][1])
        raw0 = float(self._x_var_t0)
        out: collections.deque = collections.deque()
        for t, raw in points:
            out.append((t, (float(raw) - raw0) / div))
        return out

    def _span_s(self) -> float:
        try:
            return max(SPAN_S_MIN, min(SPAN_S_MAX, float(self.graph_span_s.get().strip() or GRAPH_S)))
        except ValueError:
            return GRAPH_S

    @staticmethod
    def _clamp_axis_span(lo: float, hi: float, min_span: float, max_span: float) -> Tuple[float, float]:
        if not math.isfinite(lo) or not math.isfinite(hi):
            return 0.0, 1.0
        if hi < lo:
            lo, hi = hi, lo
        span = hi - lo
        if span < min_span:
            mid = 0.5 * (lo + hi)
            lo, hi = mid - 0.5 * min_span, mid + 0.5 * min_span
            span = min_span
        if span > max_span:
            mid = 0.5 * (lo + hi)
            lo, hi = mid - 0.5 * max_span, mid + 0.5 * max_span
        return lo, hi

    @staticmethod
    def _include_zero_on_zoom_out(lo: float, hi: float, factor: float) -> Tuple[float, float]:
        """When zooming out, pull the view so the 0 reference can appear."""
        if factor <= 1.0:
            return lo, hi
        if lo > 0.0:
            return 0.0, hi
        if hi < 0.0:
            return lo, 0.0
        return lo, hi

    def _retain_s(self) -> float:
        return max(RETAIN_S, self._span_s() * 3.0)

    def _series_for_draw(self):
        if self.frozen and self._frozen_series:
            return self._frozen_series
        out = []
        for w in self.watches:
            if not w.get("plot", True):
                continue
            out.append((w["points"], w["color"], w["display"]))
        return out

    def _redraw_graph(self):
        t_now = time.time()
        if self._t0_run is None and self.watches:
            times = []
            for w in self.watches:
                times.extend(t for t, _ in w["points"])
            self._t0_run = min(times) if times else t_now
        use_pc = self.time_ref.get() != TIME_REF_VAR
        x_unit = None
        if use_pc:
            x_mode = self.x_axis.get()
            if x_mode not in ("Time (ms)", "Time (us)"):
                x_mode = "Time (ms)"
                self.x_axis.set(x_mode)
            x_series = None
        else:
            x_mode = self.time_src.get().strip() or self.x_axis.get()
            if x_mode.startswith("Time"):
                x_mode = ""
            self.x_axis.set(x_mode or self.x_axis.get())
            x_series = None
            src = self._frozen_series if (self.frozen and self._frozen_series) else None
            if src is not None and x_mode:
                for points, _c, name in src:
                    if name == x_mode:
                        x_series = points
                        break
            if x_series is None and x_mode:
                for w in self.watches:
                    if w["display"] == x_mode:
                        x_series = w["points"]
                        break
            _div, x_unit = self._time_divisor_and_unit()
            # Prefer wrap-safe Δ-integrated series; fall back to absolute scale.
            mcu_series = self._copy_mcu_x_series()
            if mcu_series is not None:
                x_series = mcu_series
            else:
                x_series = self._scale_x_series(x_series)
            # Footer / ticks: show ms when the scaled unit is ms (incl. raw HFOT).
            if x_unit == "ms":
                x_unit = "ms"
            elif not x_unit:
                x_unit = x_mode or "var"
            else:
                x_unit = "%s (%s)" % (x_mode or "var", x_unit) if x_mode else x_unit
        series = self._series_for_draw()
        # Frozen / Fit / absolute lock: x_lock. Live: sticky lag behind t_now.
        x_lock = self._x_lock
        x_lag = 0.0 if (self.frozen or x_lock is not None) else self._live_x_lag_s
        plot_mode = x_mode if (use_pc or x_mode) else "_var_"
        self.graph.draw(
            series,
            t_now,
            self._t0_run,
            plot_mode,
            x_series,
            span_s=self._span_s(),
            x_lock=x_lock,
            y_lock=self._y_lock,
            cursor_a=self._cursor_a,
            cursor_b=self._cursor_b,
            x_lag_s=x_lag,
            x_unit=x_unit,
        )
        self._update_measure()

    def _lock_current_view(self):
        geom = self.graph._geom
        if geom is None:
            return
        _l, _r, _t, _b, x0, x1, y0, y1 = geom
        self._x_lock = (x0, x1)
        self._y_lock = (y0, y1)

    def _lock_y_only(self):
        geom = self.graph._geom
        if geom is None:
            return
        self._y_lock = (geom[6], geom[7])

    def _pan_x(self, lo: float, hi: float):
        # Live time axis: convert scrollbar window → lag behind now (keeps waveform followable).
        if not self.frozen and self.x_axis.get().startswith("Time"):
            scale = 1e6 if self.x_axis.get() == "Time (us)" else 1e3
            t0 = self._t0_run if self._t0_run is not None else time.time()
            t_end = t0 + hi / scale
            t_now = time.time()
            lag = max(0.0, t_now - t_end)
            max_lag = max(0.0, self._retain_s() - self._span_s())
            lag = min(lag, max_lag)
            # Rightmost / near-live → resume normal trailing view.
            if lag < 0.05:
                lag = 0.0
            self._live_x_lag_s = lag
            self._x_lock = None
            self._redraw_graph()
            return
        self._x_lock = self._clamp_axis_span(lo, hi, ZOOM_MIN_SPAN_X, ZOOM_MAX_SPAN_X)
        self._redraw_graph()

    def _pan_y(self, lo: float, hi: float):
        lo, hi = self._clamp_axis_span(lo, hi, ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)
        self._y_lock = self._clamp_y_nonneg(lo, hi)
        self._redraw_graph()

    def _signal_y_nonneg(self) -> bool:
        """True when retained samples are all >= 0 (unipolar) — Y must not open below 0."""
        saw = False
        for w in self.watches:
            for _t, yv in w.get("points") or ():
                saw = True
                if yv < -1e-12:
                    return False
        if self.frozen:
            for points, _c, _n in self._frozen_series:
                for _t, yv in points:
                    saw = True
                    if yv < -1e-12:
                        return False
        return saw

    def _clamp_y_nonneg(self, lo: float, hi: float) -> Tuple[float, float]:
        if not self._signal_y_nonneg():
            return lo, hi
        if lo >= 0.0:
            return lo, hi
        span = hi - lo
        lo = 0.0
        hi = max(lo + max(span, ZOOM_MIN_SPAN_Y), hi)
        return self._clamp_axis_span(lo, hi, ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)

    def _signal_y_bounds(self) -> Tuple[Optional[float], Optional[float]]:
        lo = hi = None
        def acc(yv: float):
            nonlocal lo, hi
            lo = yv if lo is None else min(lo, yv)
            hi = yv if hi is None else max(hi, yv)
        for w in self.watches:
            for _t, yv in w.get("points") or ():
                acc(yv)
        if self.frozen:
            for points, _c, _n in self._frozen_series:
                for _t, yv in points:
                    acc(yv)
        return lo, hi

    def _signal_y_peak(self) -> Optional[float]:
        _lo, hi = self._signal_y_bounds()
        return hi

    def _smart_y_unipolar(self, factor: float, y0: float, y1: float) -> Tuple[float, float]:
        """Unipolar Y zoom: 0-anchored while span fits; further in leaves 0 toward mid + ~20% headroom."""
        s_lo, s_hi = self._signal_y_bounds()
        peak = s_hi if s_hi is not None else max(y1, 1.0)
        peak = max(peak, 0.0)
        if s_lo is None:
            s_lo = 0.0
        s_lo = max(0.0, s_lo)
        s_hi = max(peak, s_lo)
        mid = 0.5 * (s_lo + s_hi)
        if mid <= 1e-12:
            mid = max(peak * 0.5, 1e-9)

        # Span that still shows 0 → peak with ~20% top headroom.
        zero_span = max(peak * 1.20, ZOOM_MIN_SPAN_Y)
        cur_span = max(y1 - y0, ZOOM_MIN_SPAN_Y)
        new_span = max(ZOOM_MIN_SPAN_Y, min(ZOOM_MAX_SPAN_Y, cur_span * factor))

        def mid_window(span: float) -> Tuple[float, float]:
            # No min zoom-in floor: each Y in shrinks around mid (unipolar lo stays >= 0).
            use = max(span, ZOOM_MIN_SPAN_Y)
            lo = mid - 0.5 * use
            hi = mid + 0.5 * use
            if lo < 0.0:
                lo = 0.0
                hi = use
            return self._clamp_axis_span(lo, hi, ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)

        if factor < 1.0:
            # Zoom in: stay on 0 until the band can no longer hold 0→peak+20%.
            if y0 <= 1e-9 and new_span >= zero_span:
                return self._clamp_axis_span(0.0, max(new_span, zero_span), ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)
            return mid_window(new_span)

        # Zoom out: expand; once 0 re-enters, snap back to zero-anchored.
        if y0 <= 1e-9:
            return self._clamp_axis_span(0.0, max(new_span, zero_span), ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)
        lo = mid - 0.5 * new_span
        hi = mid + 0.5 * new_span
        if lo <= 0.0:
            return self._clamp_axis_span(0.0, max(new_span, zero_span), ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)
        return self._clamp_axis_span(lo, hi, ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)

    def _freeze(self):
        if self.frozen:
            return
        self._frozen_series = [
            (list(w["points"]), w["color"], w["display"]) for w in self.watches
        ]
        self._lock_current_view()
        self.frozen = True
        self.freeze_btn.configure(text="Frozen")
        self._update_status_chips()
        self._redraw_graph()

    def _resume(self):
        if not self.frozen:
            self._redraw_graph()
            return
        self.frozen = False
        self._frozen_series = []
        self.freeze_btn.configure(text="Freeze")
        self._x_lock = None
        self._y_lock = None
        self._live_x_lag_s = 0.0
        self._update_status_chips()
        self._redraw_graph()

    def _zoom_step(self, zoom_in: bool) -> float:
        """Dynamic step (~20%): in → 0.8, out → 1.25."""
        return 0.8 if zoom_in else 1.25

    def _zoom_btn(self, axis: str, zoom_in: bool):
        self._zoom(self._zoom_step(zoom_in), axis)

    def _zoom(self, factor: float, axis: str):
        """Live: X zooms Buf (keeps scrolling); Y locks Y only. Frozen: zoom locked view."""
        try:
            if not self.frozen:
                if axis == "x":
                    if self._x_lock is not None:
                        # Absolute X lock (Fit / XY) — zoom around locked X.
                        x0, x1 = self._x_lock
                        center = (x0 + x1) / 2.0
                        x0 = center - (center - x0) * factor
                        x1 = center + (x1 - center) * factor
                        if factor > 1.0:
                            x0, x1 = self._include_zero_on_zoom_out(x0, x1, factor)
                        self._x_lock = self._clamp_axis_span(x0, x1, ZOOM_MIN_SPAN_X, ZOOM_MAX_SPAN_X)
                    else:
                        # Live follow / lag pan: only change Buf — lag stays sticky.
                        span = self._span_s() * factor
                        span = min(SPAN_S_MAX, max(SPAN_S_MIN, span))
                        self.graph_span_s.set("%.3g" % span)
                        max_lag = max(0.0, self._retain_s() - span)
                        self._live_x_lag_s = min(self._live_x_lag_s, max_lag)
                    self._redraw_graph()
                    return
                # Live Y zoom — lock Y only; X keeps following (no freeze).
                if self._y_lock is None:
                    self._lock_y_only()
                if self._y_lock is None:
                    return
                y0, y1 = self._y_lock
                if self._signal_y_nonneg():
                    self._y_lock = self._smart_y_unipolar(factor, y0, y1)
                else:
                    center = (y0 + y1) / 2.0
                    y0 = center - (center - y0) * factor
                    y1 = center + (y1 - center) * factor
                    if factor > 1.0:
                        y0, y1 = self._include_zero_on_zoom_out(y0, y1, factor)
                    self._y_lock = self._clamp_axis_span(y0, y1, ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)
                self._redraw_graph()
                return

            # Frozen: both axes locked snapshot.
            self._lock_current_view()
            if axis == "x":
                if self._x_lock is None:
                    return
                x0, x1 = self._x_lock
                center = (x0 + x1) / 2.0
                x0 = center - (center - x0) * factor
                x1 = center + (x1 - center) * factor
                if factor > 1.0:
                    x0, x1 = self._include_zero_on_zoom_out(x0, x1, factor)
                self._x_lock = self._clamp_axis_span(x0, x1, ZOOM_MIN_SPAN_X, ZOOM_MAX_SPAN_X)
            else:
                if self._y_lock is None:
                    return
                y0, y1 = self._y_lock
                if self._signal_y_nonneg():
                    self._y_lock = self._smart_y_unipolar(factor, y0, y1)
                else:
                    center = (y0 + y1) / 2.0
                    y0 = center - (center - y0) * factor
                    y1 = center + (y1 - center) * factor
                    if factor > 1.0:
                        y0, y1 = self._include_zero_on_zoom_out(y0, y1, factor)
                    self._y_lock = self._clamp_axis_span(y0, y1, ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)
        except Exception:
            return
        self._redraw_graph()

    def _reset_view(self):
        self.graph_span_s.set(str(int(GRAPH_S)))
        self._x_lock = None
        self._y_lock = None
        self._live_x_lag_s = 0.0
        if self.frozen:
            self.frozen = False
            self._frozen_series = []
            self.freeze_btn.configure(text="Freeze")
        self._redraw_graph()

    def _fit_view(self):
        series = self._series_for_draw()
        xs: List[float] = []
        ys: List[float] = []
        # Use last drawn paths if available (already in plot units).
        for path, _c, _n in self.graph._last_paths:
            for xv, yv in path:
                xs.append(xv)
                ys.append(yv)
        if not xs and series:
            # Fallback: rebuild once without locking X (live must keep scrolling).
            self._x_lock = None
            self._y_lock = None
            self._live_x_lag_s = 0.0
            self._redraw_graph()
            for path, _c, _n in self.graph._last_paths:
                for xv, yv in path:
                    xs.append(xv)
                    ys.append(yv)
        if not ys:
            return
        y_lo, y_hi = min(ys), max(ys)
        pad_y = max(1e-9, (y_hi - y_lo) * 0.05) if y_hi > y_lo else max(abs(y_hi) * 0.05, 1e-3)
        if self._signal_y_nonneg():
            y_lo = max(0.0, y_lo - pad_y)
            y_hi = y_hi + pad_y
        else:
            y_lo, y_hi = y_lo - pad_y, y_hi + pad_y
        self._y_lock = self._clamp_axis_span(y_lo, y_hi, ZOOM_MIN_SPAN_Y, ZOOM_MAX_SPAN_Y)

        if self.frozen:
            # Frozen snapshot: fit both axes to the captured traces.
            if xs:
                pad_x = max(1e-9, (max(xs) - min(xs)) * 0.02)
                self._x_lock = (min(xs) - pad_x, max(xs) + pad_x)
        else:
            # Live: never absolute-lock X (that freezes the scrolling window).
            self._x_lock = None
            self._live_x_lag_s = 0.0
        self._redraw_graph()

    def _clear_cursors(self):
        self._cursor_a = None
        self._cursor_b = None
        self._update_measure()
        self._redraw_graph()

    def _fmt_x(self, x: Optional[float]) -> str:
        if x is None:
            return "—"
        if self.time_ref.get() == TIME_REF_VAR:
            _div, unit = self._time_divisor_and_unit()
            if unit == "us":
                return "%.0f us" % x
            if unit == "ms":
                return "%.3f ms" % x if abs(x) < 100 else "%.1f ms" % x
            return "%.4g" % x
        mode = self.x_axis.get()
        if mode == "Time (us)":
            return "%.0f us" % x
        if mode == "Time (ms)":
            return "%.3f ms" % x if abs(x) < 100 else "%.1f ms" % x
        return "%.4g" % x

    def _update_measure(self):
        snap = self.snap_to_sample.get()
        paths = self.graph._last_paths

        def one(tag, cx):
            if cx is None or not paths:
                return "%s  —" % tag
            got = _sample_at(paths[0][0], cx, snap)
            if got is None:
                return "%s  —" % tag
            sx, sy, was = got
            mark = "~" if was else ""
            if len(paths) == 1:
                return "%s  %s%s  %s%.4g" % (tag, mark, self._fmt_x(sx), mark, sy)
            parts = ["%s  %s%s" % (tag, mark, self._fmt_x(sx))]
            for path, _c, name in paths:
                g = _sample_at(path, cx, snap)
                if g is None:
                    continue
                short = name if len(name) <= 12 else name[:10] + "…"
                parts.append("%s %s%.4g" % (short, "~" if g[2] else "", g[1]))
            return "  ".join(parts)

        a = _sample_at(paths[0][0], self._cursor_a, snap) if paths and self._cursor_a is not None else None
        b = _sample_at(paths[0][0], self._cursor_b, snap) if paths and self._cursor_b is not None else None
        if a and b:
            dx = abs(b[0] - a[0])
            bits = []
            for path, _c, name in paths:
                ga = _sample_at(path, self._cursor_a, snap)
                gb = _sample_at(path, self._cursor_b, snap)
                if ga is None or gb is None:
                    continue
                label = "Δy" if len(paths) == 1 else ("Δ" + (name if len(name) <= 10 else name[:8] + "…"))
                bits.append("%s %.4g" % (label, abs(gb[1] - ga[1])))
            delta = "    Δx  %s    %s" % (self._fmt_x(dx), "  ".join(bits) or "Δy  —")
        else:
            delta = "    Δx  —    Δy  —"
        self.cursor_lbl.configure(
            text="%s    %s%s" % (one("A", self._cursor_a), one("B", self._cursor_b), delta)
        )

    def _on_plot_resize(self, _event):
        self._redraw_graph()

    def _on_plot_press(self, event):
        x = self.graph.px_to_x(event.x)
        if x is None or self.graph._geom is None:
            return
        left, right, _t, _b, x0, x1, _y0, _y1 = self.graph._geom
        span = max(x1 - x0, 1e-12)
        tol = 8.0 / max(right - left, 1) * span
        self._drag_cursor = None
        if self._cursor_a is not None and abs(x - self._cursor_a) <= tol:
            self._drag_cursor = "a"
        elif self._cursor_b is not None and abs(x - self._cursor_b) <= tol:
            self._drag_cursor = "b"
        elif self._cursor_a is None:
            self._cursor_a = x
        elif self._cursor_b is None:
            self._cursor_b = x
        else:
            # Replace nearer cursor.
            if abs(x - self._cursor_a) <= abs(x - self._cursor_b):
                self._cursor_a = x
                self._drag_cursor = "a"
            else:
                self._cursor_b = x
                self._drag_cursor = "b"
        if self.snap_to_sample.get() and self.graph._last_paths:
            for name, attr in (("a", "_cursor_a"), ("b", "_cursor_b")):
                if self._drag_cursor == name or (self._drag_cursor is None and getattr(self, attr) is not None):
                    got = _sample_at(self.graph._last_paths[0][0], getattr(self, attr), True)
                    if got is not None:
                        setattr(self, attr, got[0])
        self._redraw_graph()

    def _on_plot_drag(self, event):
        if self._drag_cursor is None:
            return
        x = self.graph.px_to_x(event.x)
        if x is None:
            return
        if self.snap_to_sample.get() and self.graph._last_paths:
            got = _sample_at(self.graph._last_paths[0][0], x, True)
            if got is not None:
                x = got[0]
        if self._drag_cursor == "a":
            self._cursor_a = x
        else:
            self._cursor_b = x
        self._redraw_graph()

    def _on_plot_release(self, _event):
        self._drag_cursor = None
        self._update_measure()

    @staticmethod
    def _ensure_plot_flag(watch: dict) -> None:
        if "plot" not in watch:
            watch["plot"] = True

    @staticmethod
    def _plot_cell(watch: dict) -> str:
        return "ON" if watch.get("plot", True) else "off"

    def _watch_row_values(self, watch: dict) -> Tuple[str, str, str, str, str]:
        if watch.get("kind") == "drive_link":
            klass = "DL Write" if watch.get("role") == "write" else "DriveLink"
        elif watch.get("kind") == "derived":
            klass = "Derived"
        else:
            klass = (watch.get("role") or "monitor").title()
        return (
            self._plot_cell(watch),
            watch["display"],
            klass,
            watch.get("last") or "—",
            watch.get("color") or "",
        )

    def _insert_watch_row(self, watch: dict):
        self._ensure_plot_flag(watch)
        vals = self._watch_row_values(watch)
        if hasattr(self, "watch_tree") and not self.watch_tree.exists(watch["iid"]):
            self.watch_tree.insert("", tk.END, iid=watch["iid"], values=vals)
        elif hasattr(self, "watch_tree") and self.watch_tree.exists(watch["iid"]):
            self.watch_tree.item(watch["iid"], values=vals)
        if not self._restoring_session:
            self._refresh_source_box()
            self._refresh_dash_cards()

    def _on_watch_tree_click(self, event) -> None:
        if not hasattr(self, "watch_tree"):
            return
        row = self.watch_tree.identify_row(event.y)
        col = self.watch_tree.identify_column(event.x)
        if not row or col != "#1":
            return
        self._toggle_watch_plot(row)

    def _toggle_watch_plot(self, iid: str) -> None:
        w = next((x for x in self.watches if x["iid"] == iid), None)
        if w is None:
            return
        self._ensure_plot_flag(w)
        w["plot"] = not bool(w.get("plot", True))
        if self.watch_tree.exists(iid):
            self.watch_tree.item(iid, values=self._watch_row_values(w))
        self._redraw_graph()
        try:
            self._save_session()
        except Exception:
            pass

    def _set_all_plot(self, on: bool) -> None:
        for w in self.watches:
            w["plot"] = bool(on)
            if self.watch_tree.exists(w["iid"]):
                self.watch_tree.item(w["iid"], values=self._watch_row_values(w))
        self._redraw_graph()
        try:
            self._save_session()
        except Exception:
            pass

    def _fill_drive_link_tree(self):
        if not hasattr(self, "dl_tree"):
            return
        for iid in self.dl_tree.get_children():
            self.dl_tree.delete(iid)
        snap = drive_link_share.snapshot()
        for key, display, unit in drive_link_share.catalog_monitor():
            val = snap.get(key)
            text = "—" if val is None else "%.4g" % val
            self.dl_tree.insert("", tk.END, iid="dlkey:%s" % key, values=(display, unit, text))
        if hasattr(self, "dl_write_tree"):
            for iid in self.dl_write_tree.get_children():
                self.dl_write_tree.delete(iid)
            for key, display, unit in drive_link_share.catalog_write():
                val = snap.get(key)
                text = "—" if val is None else "%.4g" % val
                self.dl_write_tree.insert(
                    "", tk.END, iid="dlwkey:%s" % key, values=(display, unit, text),
                )

    def _refresh_drive_link_rows(self):
        """Drive Link rows of the Variables window, also before Run and without SWD."""
        changed = False
        for watch in self.watches:
            if watch.get("kind") != "drive_link":
                continue
            key = watch.get("drive_key")
            shown = drive_link_share.get(key) if key else None
            text = "—" if shown is None else "%.6g" % shown
            if text == watch.get("last"):
                continue
            raw = drive_link_share.get_raw(key)
            watch["last"] = text
            watch["last_num"] = raw
            watch["last_raw"] = raw
            changed = True
            if self.watch_tree.exists(watch["iid"]):
                self.watch_tree.item(watch["iid"], values=self._watch_row_values(watch))
        if changed:
            self._update_dash_card_values()

    def _schedule_drive_link_peek(self):
        if self._shutting_down or not hasattr(self, "dl_tree"):
            return
        try:
            if hasattr(self, "watch_tree"):
                self._refresh_drive_link_rows()
        except Exception:
            pass
        try:
            self.dl_status.set(drive_link_share.status_text())
            snap = drive_link_share.snapshot()
            for key, _display, _unit in drive_link_share.catalog_monitor():
                iid = "dlkey:%s" % key
                if not self.dl_tree.exists(iid):
                    continue
                val = snap.get(key)
                text = "—" if val is None else "%.4g" % val
                cur = self.dl_tree.item(iid, "values")
                if cur:
                    self.dl_tree.item(iid, values=(cur[0], cur[1], text))
            if hasattr(self, "dl_write_tree"):
                for key, _display, _unit in drive_link_share.catalog_write():
                    iid = "dlwkey:%s" % key
                    if not self.dl_write_tree.exists(iid):
                        continue
                    val = snap.get(key)
                    text = "—" if val is None else "%.4g" % val
                    cur = self.dl_write_tree.item(iid, "values")
                    if cur:
                        self.dl_write_tree.item(iid, values=(cur[0], cur[1], text))
        except Exception:
            pass
        if self._shutting_down:
            return
        try:
            self._dl_peek_job = self.parent.after(250, self._schedule_drive_link_peek)
        except Exception:
            self._dl_peek_job = None

    def _add_drive_link_selected(self, role: str = "monitor"):
        role = (role or "monitor").strip().lower()
        if role not in ("monitor", "write"):
            role = "monitor"
        tree = self.dl_write_tree if role == "write" else self.dl_tree
        if tree is None:
            return
        sel = tree.selection()
        if not sel:
            self.status.set(
                "Select a Drive Link %s field (e.g. %s)"
                % ("writable" if role == "write" else "monitor",
                   "dl.speed_cmd" if role == "write" else "dl.rpm")
            )
            return
        iid_sel = sel[0]
        prefix = "dlwkey:" if role == "write" else "dlkey:"
        if not str(iid_sel).startswith(prefix):
            return
        key = str(iid_sel).split(":", 1)[1]
        catalog = (
            drive_link_share.catalog_write()
            if role == "write"
            else drive_link_share.catalog_monitor()
        )
        display = None
        for k, disp, _u in catalog:
            if k == key:
                display = disp
                break
        if display is None:
            return
        if role == "write" and not drive_link_share.is_write_key(key):
            messagebox.showwarning("Write class", "%s is not a writable Drive Link field." % display)
            return
        if len(self.watches) >= MAX_WATCH:
            messagebox.showwarning("Viewer", "Max %d variables on the curve." % MAX_WATCH)
            return
        iid = "drive:%s" % key
        for w in self.watches:
            if w["iid"] == iid:
                self.status.set("Already watching: %s" % display)
                return
        color = self._next_color()
        val = drive_link_share.get(key)
        watch = {
            "kind": "drive_link",
            "role": role,
            "iid": iid,
            "display": display,
            "drive_key": key,
            "symbol": None,
            "color": color,
            "points": collections.deque(),
            "last": "—" if val is None else "%.4g" % val,
            "last_num": val,
            "source_iid": None,
            "filter": None,
        }
        if role == "write":
            self._ensure_auto_fields(watch)
        self.watches.append(watch)
        self._insert_watch_row(watch)
        if role == "write":
            self._refresh_auto_targets()
        try:
            self._save_session()
        except Exception:
            pass
        self.run_btn.configure(state=tk.NORMAL)
        if role == "write":
            self.status.set(
                "Added %s as Write — use Write or Write automation (Drive Link must be connected)"
                % display
            )
        elif drive_link_share.is_fresh() and val is not None:
            self.status.set(
                "Added %s from Drive Link mirror — press Run (Drive Link must stay connected)"
                % display
            )
        elif drive_link_share.is_fresh():
            self.status.set("Added %s — the connected driver does not send this value" % display)
        else:
            self.status.set(
                "Added %s — connect Drive Link so the mirror fills, then Run" % display
            )
        self._redraw_graph()

    def _add_selected(self):
        sym = self._selected_catalog_symbol()
        if sym is None:
            self.status.set("Select a variable in the ELF list")
            return
        if len(self.watches) >= MAX_WATCH:
            messagebox.showwarning("Viewer", "Max %d variables on the curve." % MAX_WATCH)
            return
        role = self.add_role.get().strip().lower()
        if role not in ("monitor", "write"):
            role = "monitor"
        if role == "write" and not sym.writable:
            messagebox.showwarning(
                "Write class",
                "%s is not in writable RAM for this MCU map.\nImport as Monitor, or pick a RAM symbol."
                % sym.name,
            )
            return
        iid = "mcu:%s@%08x" % (sym.name, sym.address)
        for w in self.watches:
            if w["iid"] == iid:
                self.status.set("Already watching: %s" % sym.name)
                return
        color = self._next_color()
        watch = {
            "kind": "mcu",
            "role": role,
            "iid": iid,
            "display": sym.name,
            "symbol": sym,
            "type_name": sym.type_name,
            "color": color,
            "points": collections.deque(),
            "last": "—",
            "last_num": None,
            "source_iid": None,
            "filter": None,
        }
        self._ensure_auto_fields(watch)
        self.watches.append(watch)
        self._insert_watch_row(watch)
        self._refresh_auto_targets()
        try:
            self._save_session()
        except Exception:
            pass
        if self.swd.connected:
            self.run_btn.configure(state=tk.NORMAL)
            self._peek_watch(watch)
            self.status.set(
                "Added %s — press Run for live curve (X = time ms)" % sym.name
            )
        else:
            self.status.set(
                "Added %s — Connect SWD, then press Run" % sym.name
            )
        self._redraw_graph()

    def _refresh_filter_box(self):
        labels = tuple(analytics.filter_labels())
        self.filter_box["values"] = labels
        if self.analytics_filter.get() not in labels and labels:
            self.analytics_filter.set(labels[0])

    def _set_code_text(self, text: str):
        if not hasattr(self, "code_text"):
            self.analytics_params.set(text)
            return
        self.code_text.delete("1.0", tk.END)
        self.code_text.insert("1.0", text)
        # Keep legacy StringVar in sync for any leftover callers.
        self.analytics_params.set(text)

    def _get_code_text(self) -> str:
        if hasattr(self, "code_text"):
            return self.code_text.get("1.0", tk.END).strip()
        return self.analytics_params.get().strip()

    def _on_filter_picked(self):
        self._set_code_text(analytics.filter_code_text(self.analytics_filter.get()))

    def _edit_filters(self):
        win = tk.Toplevel(self.parent)
        win.title("Edit filters — Python")
        win.configure(bg=BG)
        win.geometry("720x520")
        win.transient(self.parent.winfo_toplevel())

        tk.Label(
            win,
            text="One language: Python. Select a filter to see its code. Edit, then Save custom (stability-checked).",
            bg=BG, fg=MUTED, anchor="w", wraplength=680, justify=tk.LEFT,
        ).pack(fill=tk.X, padx=8, pady=6)

        body = tk.Frame(win, bg=BG)
        body.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)
        left = tk.Frame(body, bg=BG)
        left.pack(side=tk.LEFT, fill=tk.Y)
        right = tk.Frame(body, bg=BG)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=8)

        listbox = tk.Listbox(left, width=28, height=22)
        listbox.pack(fill=tk.Y, expand=True)

        name_var = tk.StringVar()
        note_var = tk.StringVar(value="")

        tk.Label(right, text="Name", bg=BG, fg=MUTED).pack(anchor="w")
        tk.Entry(right, textvariable=name_var).pack(fill=tk.X, pady=2)
        tk.Label(right, text="Python code", bg=BG, fg=MUTED).pack(anchor="w", pady=(8, 0))
        code_row = tk.Frame(right, bg=BG)
        code_row.pack(fill=tk.BOTH, expand=True)
        code = tk.Text(code_row, height=16, font=("Consolas", 10), wrap=tk.NONE, relief=tk.SOLID, borderwidth=1)
        code.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll = tk.Scrollbar(code_row, orient=tk.VERTICAL, command=code.yview)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        code.configure(yscrollcommand=scroll.set)
        tk.Label(right, textvariable=note_var, bg=BG, fg=MUTED, wraplength=400, justify=tk.LEFT).pack(
            anchor="w", pady=4
        )
        tk.Label(right, text=EXPR_GUIDE, bg=BG, fg=MUTED, wraplength=400, justify=tk.LEFT,
                 font=("Segoe UI", 8)).pack(anchor="w")

        def set_code(text: str):
            code.delete("1.0", tk.END)
            code.insert("1.0", text)

        def get_code() -> str:
            return code.get("1.0", tk.END).strip()

        def refresh_list(select_label=None):
            listbox.delete(0, tk.END)
            for spec in analytics.FILTERS.values():
                tag = "" if spec.builtin else " [custom]"
                listbox.insert(tk.END, spec.label + tag)
            if select_label:
                labels = [s.label for s in analytics.FILTERS.values()]
                if select_label in labels:
                    listbox.selection_set(labels.index(select_label))
                    on_select()

        def on_select(_event=None):
            sel = listbox.curselection()
            if not sel:
                return
            raw = listbox.get(sel[0]).replace(" [custom]", "")
            spec = analytics.by_label(raw)
            name_var.set(spec.label)
            set_code(analytics.filter_code_text(spec.label))
            if spec.builtin and not spec.key.startswith("user_") and spec.key != "custom":
                note_var.set("Built-in Python shown — edit & Save as… to keep a custom copy")
            else:
                note_var.set("Custom Python — editable")

        listbox.bind("<<ListboxSelect>>", on_select)

        def save_custom():
            label = name_var.get().strip()
            if not label:
                messagebox.showerror("Filters", "Name required", parent=win)
                return
            raw = get_code()
            # Saving a named custom always runs as MODE: custom.
            if re.search(r"(?im)^MODE:\s*builtin\b", raw):
                raw = re.sub(r"(?im)^MODE:\s*builtin\b", "MODE: custom", raw, count=1)
            elif not re.search(r"(?im)^MODE:\s*", raw):
                raw = "MODE: custom\n" + raw
            try:
                analytics.validate_and_make_filter("Custom (Python)", raw)
            except Exception as exc:
                messagebox.showerror(
                    "Filters",
                    "Not saved — Python failed stability check:\n%s" % exc,
                    parent=win,
                )
                return
            parts = analytics.split_code_sections(raw)
            body = parts["body"] or "return x"
            spec = analytics.add_or_update_user_filter(
                label, body, {"expr": body, "code": raw}, code=raw
            )
            analytics.save_user_filters(self._filters_path)
            self._refresh_filter_box()
            self.analytics_filter.set(spec.label)
            self._on_filter_picked()
            refresh_list(spec.label)
            note_var.set("Saved (Python) to studio_filters.json")

        def save_as():
            label = name_var.get().strip()
            if not label.endswith("_custom"):
                name_var.set(label + "_custom" if label else "my_filter")
            save_custom()

        def delete_custom():
            label = name_var.get().strip()
            if not analytics.delete_user_filter(label):
                messagebox.showwarning("Filters", "Only custom filters can be deleted", parent=win)
                return
            analytics.save_user_filters(self._filters_path)
            self._refresh_filter_box()
            refresh_list()
            name_var.set("")
            set_code(analytics.filter_code_text("Custom (Python)"))

        def use_in_variables():
            """Copy this Python into the Variables Code box and close."""
            self.analytics_filter.set(name_var.get().strip() or self.analytics_filter.get())
            self._set_code_text(get_code())
            win.destroy()

        btns = tk.Frame(right, bg=BG)
        btns.pack(fill=tk.X, pady=8)
        tk.Button(btns, text="Save custom", command=save_custom).pack(side=tk.LEFT)
        tk.Button(btns, text="Save as…", command=save_as).pack(side=tk.LEFT, padx=4)
        tk.Button(btns, text="Use in Variables", command=use_in_variables).pack(side=tk.LEFT, padx=4)
        tk.Button(btns, text="Delete custom", command=delete_custom).pack(side=tk.LEFT, padx=4)
        tk.Button(btns, text="Close", command=win.destroy).pack(side=tk.RIGHT)

        refresh_list(self.analytics_filter.get())
        if not listbox.curselection():
            labels = [s.label for s in analytics.FILTERS.values()]
            cur = self.analytics_filter.get()
            if cur in labels:
                listbox.selection_set(labels.index(cur))
            elif labels:
                listbox.selection_set(0)
            on_select()

    def _create_derived(self):
        source_name = self.analytics_source.get().strip()
        source = None
        for w in self.watches:
            # MCU or Drive Link (Monitor or Write) — Write may be graphed + used as filter source.
            if w["kind"] in ("mcu", "drive_link") and w["display"] == source_name:
                source = w
                break
        if source is None:
            self.status.set(
                "Pick an Analytics Source from Watch (MCU or Drive Link, e.g. dl.speed_cmd)"
            )
            return
        if len(self.watches) >= MAX_WATCH:
            messagebox.showwarning("Viewer", "Max %d variables on the curve." % MAX_WATCH)
            return
        spec = analytics.by_label(self.analytics_filter.get())
        code = self._get_code_text()
        try:
            filt = analytics.validate_and_make_filter(spec.label, code)
        except Exception as exc:
            messagebox.showerror(
                "Analytics",
                "Not created — filter failed stability check:\n%s" % exc,
            )
            return
        # If code was a free expr on a built-in, name it as custom-derived.
        parts = analytics.split_code_sections(code)
        name_key = spec.key
        if (
            parts.get("mode") == "custom"
            or spec.key == "custom"
            or (parts.get("body") and "state" in str(parts.get("body")))
        ):
            name_key = "custom"
        existing = {w["display"] for w in self.watches}
        name = analytics.safe_name(source["display"], name_key, existing)
        color = self._next_color()
        iid = "derived:%s" % name
        watch = {
            "kind": "derived",
            "role": "monitor",
            "iid": iid,
            "display": name,
            "symbol": None,
            "color": color,
            "points": collections.deque(),
            "last": "—",
            "last_num": None,
            "source_iid": source["iid"],
            "filter": filt,
            "filter_label": spec.label,
            "filter_code": code,
        }
        self.watches.append(watch)
        self._insert_watch_row(watch)
        try:
            self._save_session()
        except Exception:
            pass
        self.status.set(
            "Derived %s = %s(%s) — press Run to plot"
            % (name, spec.label, source["display"])
        )
        # Derived from Drive Link needs Run without SWD; MCU needs SWD when present.
        if self.swd.connected or source.get("kind") == "drive_link" or self._has_drive_link_watches():
            self.run_btn.configure(state=tk.NORMAL)

    def _remove_watch(self):
        sel = self.watch_tree.selection()
        if not sel:
            return
        iid = sel[0]
        # Drop derived children that depend on this MCU watch.
        drop = {iid}
        changed = True
        while changed:
            changed = False
            for w in self.watches:
                if w["kind"] == "derived" and w.get("source_iid") in drop and w["iid"] not in drop:
                    drop.add(w["iid"])
                    changed = True
        for wid in list(drop):
            self._auto_stop_iid(wid)
            if self.watch_tree.exists(wid):
                self.watch_tree.delete(wid)
        self.watches = [w for w in self.watches if w["iid"] not in drop]
        self._refresh_source_box()
        self._refresh_dash_cards()
        self._refresh_auto_targets()
        try:
            self._save_session()
        except Exception:
            pass
        if not self.watches and self.running:
            self._stop_run()

    def _clear_watches(self):
        self._stop_run()
        self._auto_stop_all()
        self.watch_tree.delete(*self.watch_tree.get_children())
        self.watches.clear()
        self._color_i = 0
        self._refresh_source_box()
        self._refresh_dash_cards()
        self._refresh_auto_targets()

    def _refresh_probes(self):
        probes = swd_mem.list_probes()
        self.probe["values"] = probes
        if probes:
            self.probe.set(probes[0])
        else:
            self.probe.set("")
            if not self.swd.connected:
                self.status.set("No ST-Link seen (install pyocd, free the probe from STM Studio)")

    def _toggle_swd(self):
        if self.swd.connected:
            self._stop_run()
            self._auto_stop_all()
            self.swd.disconnect()
            self.swd_btn.configure(text="Connect SWD")
            self.run_btn.configure(state=tk.DISABLED)
            self.status.set("SWD disconnected")
            self._update_status_chips()
            return
        uid = None
        text = self.probe.get().strip()
        if text:
            uid = text.split("|", 1)[0].strip()
        mcu = targets.by_label(self.target_name.get())
        try:
            self.swd.connect(target_label=mcu.label, unique_id=uid)
        except Exception as exc:
            self.status.set(str(exc))
            messagebox.showerror("SWD", str(exc))
            return
        self._write_text("studio_target.txt", mcu.label)
        self.swd_btn.configure(text="Disconnect SWD")
        if self.watches:
            self.run_btn.configure(state=tk.NORMAL)
        used = self.swd.connected_pyocd_id or mcu.pyocd_id
        clock = swd_mem.format_swd_hz(self.swd.swd_hz) if self.swd.swd_hz else "clock unset"
        note = self.swd.swd_clock_note
        extra = (" " + note + ".") if note else ""
        self.status.set(
            "SWD connected as %s via %s at %s.%s Add variables, then Run."
            % (mcu.label, used, clock, extra)
        )
        self._update_status_chips()

    def _rate(self) -> int:
        try:
            hz = int(self.rate_hz.get().strip())
        except ValueError:
            hz = RATE_DEFAULT
        return max(RATE_MIN, min(RATE_MAX, hz))

    def _on_continuous_toggle(self):
        if self.continuous.get():
            # Keep the user's Hz field (clamped); only fill default if empty/invalid.
            try:
                cur = int(self.rate_hz.get().strip())
            except ValueError:
                cur = 0
            if cur < RATE_MIN or cur > RATE_MAX:
                self.rate_hz.set(str(CAPTURE_HZ))
            hz = self._rate()
            if self.running:
                if not self._start_logger_if_needed():
                    return
                self.status.set("Log ON — writing CSV + JSONL @ %d Hz (SWD may achieve less)" % hz)
                self._set_export_lbl("Log writing")
            else:
                self.status.set(
                    "Log armed @ %d Hz — press Run to write (set Folder on Capture if asked)."
                    % hz
                )
            return
        # Log unchecked: stop file writer if active; Run can continue.
        if self.logger is not None:
            self._stop_logger(run_continues=self.running)
        elif self.running:
            self.status.set("Log off — Run continues. Snapshot is on the Dashboard bar.")
        else:
            self.status.set("Log off. Snapshot is on the Dashboard graph bar.")

    def _set_folder_state(self, set_ok: bool):
        lbl = getattr(self, "folder_state_lbl", None)
        if lbl is None:
            return
        lbl.configure(text="Ready" if set_ok else "Not set", fg="#059669" if set_ok else MUTED)

    def _set_export_lbl(self, text: str):
        lbl = getattr(self, "export_lbl", None)
        if lbl is None:
            return
        try:
            lbl.configure(text=text)
        except Exception:
            pass

    def _choose_folder(self) -> Optional[str]:
        dest = filedialog.askdirectory(
            title="Log / snapshot folder",
            initialdir=self.snap_dir or os.getcwd(),
        )
        if not dest:
            return None
        self.snap_dir = dest
        self._write_text("studio_snap_dir.txt", dest)
        self._set_export_lbl("Folder set")
        self._set_folder_state(True)
        self.status.set("Save folder set (path hidden)")
        return dest

    def _reload_snap_dir(self):
        """Pick up a folder Graph Analyser saved in the same studio_snap_dir.txt."""
        text = (self._read_text("studio_snap_dir.txt") or "").strip().strip('"')
        if text and os.path.isdir(text):
            self.snap_dir = text
            self._set_folder_state(True)

    def _start_logger_if_needed(self) -> bool:
        if not self.continuous.get():
            return True
        if self.logger is not None:
            return True
        self._reload_snap_dir()
        dest = self.snap_dir if self.snap_dir and os.path.isdir(self.snap_dir) else None
        if dest is None:
            dest = self._choose_folder()
            if not dest:
                self.continuous.set(False)
                return False
        stamp = time.strftime("%Y%m%d_%H%M%S")
        folder = studio_export.unique_folder(dest, "Studio_Capture_%s" % stamp)
        cols = studio_export.watch_columns(self.watches)
        meta = {
            "started": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "mode": "continuous",
            "target_hz": self._rate(),
            "formats": ["measurement_data.csv", "measurement_data.jsonl", "capture_metadata.json"],
            "mcu": self.target_name.get(),
            "elf": self.elf_path.get(),
            "columns": cols,
            "watches": [
                {
                    "name": w["display"],
                    "kind": w["kind"],
                    "role": w["role"],
                    "source": w.get("source_iid"),
                    "filter": w.get("filter_label"),
                }
                for w in self.watches
            ],
            "drive_mode": drive_link_share.mode_log(time.time())[0][1] or None,
        }
        # dl.rpm in the log comes from the board's own 2 ms stream, at the time of each row.
        timed = {
            w["display"]: drive_link_share.rpm_at
            for w in self.watches
            if w.get("kind") == "drive_link" and w.get("drive_key") == "rpm"
        }
        if timed:
            drive_link_share.want_rpm_series(True)
        self.logger = studio_export.ContinuousLogger(
            folder, cols, meta, timed=timed, timed_until=drive_link_share.rpm_series_until)
        self._set_export_lbl("Log writing")
        return True

    def _stop_logger(self, *, run_continues: bool = False):
        # Null ref first so RT/UI writers skip before close (uncheck Log must not Stop Run).
        log = self.logger
        self.logger = None
        if log is None:
            return
        hz = None
        try:
            dur = max(1e-6, time.time() - log.t0)
            hz = log.count / dur
        except Exception:
            hz = None
        try:
            log.close(extra_meta={"achieved_hz": hz, "drive_mode_log": self._drive_mode_log(log.t0)})
            if drive_link_share.rpm_series_wanted():
                # Rows with the board's own rpm. The others have the polled rpm.
                meta = {"rows": log.timed_rows, "values": drive_link_share.rpm_series_count()}
                meta.update(drive_link_share.rpm_series_info())
                studio_export.add_metadata(log.meta_path, {"dl_rpm_stream": meta})
        except Exception:
            pass
        drive_link_share.want_rpm_series(False)
        self._set_export_lbl("Log saved")
        if run_continues:
            self.status.set(
                "Log saved — Run continues. Achieved ~%.1f Hz" % (hz or 0.0)
            )
        else:
            self.status.set("Log saved (CSV + JSONL). Achieved ~%.1f Hz" % (hz or 0.0))

    @staticmethod
    def _drive_mode_log(t_start):
        """Mode the board reported during a capture, and when it changed."""
        return [
            {"time_ms": round((t_seen - t_start) * 1000.0, 1), "mode": name or None}
            for t_seen, name in drive_link_share.mode_log(t_start)
        ]

    def _needs_rt_worker(self) -> bool:
        return self.continuous.get() or self._rate() >= 200

    def _has_mcu_watches(self) -> bool:
        return any(w.get("kind") == "mcu" for w in self.watches)

    def _has_drive_link_watches(self) -> bool:
        return any(w.get("kind") == "drive_link" for w in self.watches)

    def _auto_is_running(self) -> bool:
        return any(w.get("auto_running") for w in self.watches)

    def _ui_poll_hz(self) -> int:
        """Safe Tk sampling rate (never use full capture Hz on the UI thread)."""
        cap = UI_POLL_MAX_HZ_WITH_AUTO if self._auto_is_running() else UI_POLL_MAX_HZ
        return max(5, min(int(self._rate()), int(cap)))

    @staticmethod
    def _monitor_ma_update(watch: dict, raw: float) -> float:
        """Push raw into per-watch buffer; return MA for monitor display (graph stays raw)."""
        buf = watch.get("ma_buf")
        if buf is None:
            buf = collections.deque(maxlen=MONITOR_MA_WINDOW)
            watch["ma_buf"] = buf
        buf.append(float(raw))
        return float(sum(buf) / len(buf))

    def _toggle_run(self):
        if self.running:
            self._stop_run()
            return
        if not self.watches:
            self.status.set("Add at least one variable to the curve")
            return
        need_swd = self._has_mcu_watches()
        self._skip_mcu = False
        if need_swd and not self.swd.connected:
            if not (self._has_drive_link_watches() and drive_link_share.is_fresh(5.0)):
                self.status.set("Connect SWD first (MCU watches need SWD)")
                return
            # Drive Link values need no SWD. The MCU rows stay as they are.
            self._skip_mcu = True
            need_swd = False
        if (
            self._has_drive_link_watches()
            and not need_swd
            and not drive_link_share.is_fresh(5.0)
        ):
            self.status.set("Drive Link mirror empty — connect Drive Link and wait for samples")
            return
        if not self._start_logger_if_needed():
            return
        self.running = True
        self._ui_next_t = 0.0
        self._t0_run = time.time()
        self._rt_continuous = bool(self.continuous.get())
        self._reset_time_ref_tracker()  # also snapshots Time-ref cache for worker
        self._ui_hfot_prev = None
        self._ui_hfot_t_prev = None
        self._ms_fill = None
        for w in self.watches:
            w["points"].clear()
        self.run_btn.configure(text="Stop")
        hz = self._rate()
        # Drive-Link-only / low rate: poll on Tk — but never at 1 kHz (freezes with auto).
        self._use_worker = self._needs_rt_worker() and need_swd
        auto_on = self._auto_is_running()
        if self._use_worker:
            self._stop_evt.clear()
            while not self._ui_q.empty():
                try:
                    self._ui_q.get_nowait()
                except queue.Empty:
                    break
            self._worker = threading.Thread(
                target=self._capture_worker,
                args=(hz,),
                name="StudioCapture",
                daemon=True,
            )
            self._worker.start()
            self._ui_job = self.parent.after(20, self._drain_ui_queue)
            self.status.set(
                "RT capture %d Hz | dedicated thread%s"
                % (hz, " · write-auto active" if auto_on else "")
            )
        else:
            ui_hz = self._ui_poll_hz()
            self.status.set(
                "UI sampling %d Hz (cap; capture set %d)%s%s"
                % (
                    ui_hz,
                    hz,
                    " · write-auto active" if auto_on else "",
                    " · Drive Link only, MCU variables need SWD" if self._skip_mcu else "",
                )
            )
            self._schedule_poll()
        self._update_status_chips()
        self._show_studio_tab("dashboard")

    def _stop_run(self):
        self.running = False
        try:
            self.run_btn.configure(text="Run")
        except Exception:
            pass
        self._stop_evt.set()
        if self._poll_job is not None:
            try:
                self.parent.after_cancel(self._poll_job)
            except Exception:
                pass
            self._poll_job = None
        if self._ui_job is not None:
            try:
                self.parent.after_cancel(self._ui_job)
            except Exception:
                pass
            self._ui_job = None
        worker = self._worker
        self._worker = None
        # Daemon worker — do not block close for long (was 2 s).
        if worker is not None and worker.is_alive():
            worker.join(timeout=0.25)
        if not self._shutting_down:
            self._stop_logger()
            studio_rt.restore_process()
            self._update_status_chips()

    def _schedule_poll(self):
        if not self.running or self._use_worker:
            return
        hz = self._ui_poll_hz()
        delay_ms = max(UI_POLL_MIN_MS, int(round(1000.0 / hz)))
        self._poll_job = self.parent.after(delay_ms, self._poll_once)

    def _capture_worker(self, hz: int):
        thr_ok, thr_note = studio_rt.boost_current_thread()
        period = 1.0 / max(1, hz)
        # A drawing window keeps the Python lock for up to 5 ms. The capture must not wait that long.
        switch_s = sys.getswitchinterval()
        sys.setswitchinterval(CAPTURE_SWITCH_S)
        fatal = None
        try:
            for t_now in studio_rt.paced_loop(period, self._stop_evt):
                if self._stop_evt.is_set() or not self.running:
                    break
                sample, err = self._sample_all(t_now, update_series=False)
                if err == "skip":
                    continue
                if err == "fatal":
                    fatal = sample.get("_error", "read failed")
                    break
                if self.logger is not None:
                    try:
                        self._write_flag_rows(sample.get("_flag_early"))
                        self.logger.write_sample(
                            t_now,
                            {
                                k: v
                                for k, v in sample.items()
                                if not str(k).startswith("_") and not isinstance(v, dict)
                            },
                        )
                        self._write_flag_rows(sample.get("_flag_late"))
                    except Exception as exc:
                        # Use cached flag — never touch Tk BooleanVar off the UI thread.
                        if self._rt_continuous:
                            fatal = "log write failed: %s" % exc
                            break
                self._enqueue_flag_points(sample.get("_flag_early"), sample.get("_flag_late"))
                # UI gets a thinned stream (~50 Hz); drop if UI is behind. By time, not by
                # count: the real read rate is often far below the set rate.
                if hz <= 60 or t_now >= self._ui_next_t or self._ui_next_t - t_now > 1.0:
                    self._ui_next_t = t_now + UI_SAMPLE_S
                    try:
                        self._ui_q.put_nowait(("sample", t_now, sample))
                    except queue.Full:
                        try:
                            self._ui_q.get_nowait()
                        except queue.Empty:
                            pass
                        try:
                            self._ui_q.put_nowait(("sample", t_now, sample))
                        except queue.Full:
                            pass
        finally:
            sys.setswitchinterval(switch_s)
            try:
                self._ui_q.put_nowait(
                    ("done", time.time(), {"fatal": fatal, "thread_prio": thr_note if thr_ok else thr_note})
                )
            except queue.Full:
                pass

    def _drain_ui_queue(self):
        if not self.running and self._ui_q.empty():
            self._ui_job = None
            return
        latest = None
        try:
            while True:
                item = self._ui_q.get_nowait()
                if item[0] == "done":
                    self._paint_flag_points()
                    fatal = (item[2] or {}).get("fatal")
                    if fatal:
                        self.status.set(str(fatal))
                        self._stop_run()
                        return
                    self._ui_job = None
                    return
                latest = item
        except queue.Empty:
            pass
        if latest is not None and latest[0] == "sample":
            _, t_now, sample = latest
            self._apply_sample_to_ui(t_now, sample)
        self._paint_flag_points()
        if self.running:
            self._update_status_chips()
            self._ui_job = self.parent.after(20, self._drain_ui_queue)
        else:
            self._ui_job = None

    def _peek_watch(self, watch: dict):
        """One-shot SWD read so Watch value is not stuck at — before Run."""
        if watch.get("kind") != "mcu" or not self.swd.connected:
            return
        sym = watch["symbol"]
        try:
            raw = self.swd.read_memory(sym.address, sym.size)
            text = elf_symbols.format_value(sym.type_name, sym.size, raw)
            value = elf_symbols.unpack_value(sym.type_name, sym.size, raw)
        except Exception as exc:
            watch["last"] = "err"
            watch["last_num"] = None
            if self.watch_tree.exists(watch["iid"]):
                watch["last"] = "err"
                self.watch_tree.item(watch["iid"], values=self._watch_row_values(watch))
            self.status.set("Peek failed: %s" % exc)
            return
        try:
            raw_f = float(value)
            ma = self._monitor_ma_update(watch, raw_f)
            watch["last_raw"] = raw_f
            watch["last_num"] = raw_f
            watch["last"] = "%.6g" % ma
        except (TypeError, ValueError):
            watch["last"] = text
            watch["last_num"] = value
        if self.watch_tree.exists(watch["iid"]):
            self.watch_tree.item(watch["iid"], values=self._watch_row_values(watch))

    def _monitor_snapshot(self) -> Dict[str, float]:
        """Watch display_name → latest raw float for script ``mon`` dict (read-only)."""
        out: Dict[str, float] = {}
        for w in self.watches:
            name = w.get("display")
            if not name:
                continue
            v = None
            # Prefer live Drive Link mirror so write scripts see rpm/vbus without Run.
            if w.get("kind") == "drive_link":
                key = w.get("drive_key")
                if key:
                    v = drive_link_share.get_raw(key)
                    if v is None:
                        v = drive_link_share.get(key)
            if v is None:
                v = w.get("last_raw", w.get("last_num"))
            if v is None:
                continue
            try:
                out[str(name)] = float(v)
            except (TypeError, ValueError):
                continue
        return out

    def _split_command_leaves(self, t_now: float):
        """Probe writes already taken. Early left before this sample; late left during it."""
        early = []
        late = []
        try:
            leaves = self.swd.take_command_leaves()
        except Exception:
            return early, late
        for left_at, addr, payload in leaves:
            item = (float(left_at), int(addr), bytes(payload))
            if item[0] <= float(t_now):
                early.append(item)
            else:
                late.append(item)
        return early, late

    def _watch_at_addr(self, addr: int) -> List[dict]:
        out = []
        for w in self.watches:
            if w.get("kind") != "mcu":
                continue
            sym = w.get("symbol")
            if sym is None:
                continue
            try:
                if int(sym.address) == int(addr):
                    out.append(w)
            except (TypeError, ValueError):
                continue
        return out

    def _unpack_leave(self, watch: dict, payload: bytes) -> Optional[float]:
        sym = watch.get("symbol")
        if sym is None:
            return None
        try:
            return float(elf_symbols.unpack_value(sym.type_name, sym.size, payload))
        except Exception:
            return None

    def _derived_on_flag(
        self,
        source: dict,
        value: float,
        t_leave: float,
        by_iid: dict,
        mon: dict,
        row: dict,
        advance: bool,
    ) -> None:
        """Put derived flags that follow this command onto the leave-time row."""
        changed = {source.get("iid"): float(value)}
        mon = dict(mon)
        mon[source.get("display")] = float(value)
        t_script = self._script_time_seconds_at(t_leave)
        for _ in range(len(self.watches)):
            moved = False
            for derived in self.watches:
                if derived.get("kind") != "derived":
                    continue
                src_id = derived.get("source_iid")
                if src_id not in changed or derived.get("iid") in changed:
                    continue
                if advance:
                    filt = derived.get("filter")
                    if filt is None:
                        continue
                    try:
                        out = float(filt.update(float(changed[src_id]), t_script, mon=mon))
                    except Exception:
                        continue
                    if math.isnan(out) or math.isinf(out):
                        continue
                    derived["last_raw"] = out
                    derived["last_num"] = out
                else:
                    current = derived.get("last_raw", derived.get("last_num"))
                    if current is None:
                        continue
                    try:
                        out = float(current)
                    except (TypeError, ValueError):
                        continue
                changed[derived.get("iid")] = out
                name = derived.get("display")
                if name:
                    row[name] = out
                    mon[name] = out
                moved = True
            if not moved:
                break

    def _flag_rows(self, events, by_iid: dict, mon: dict, advance: bool):
        """One log row per command leave.

        Other columns are copied from values already held. No probe read and no sleep.
        """
        rows = []
        for left_at, watch, value in events:
            row = {}
            for held_watch in self.watches:
                name = held_watch.get("display")
                if not name:
                    continue
                held = held_watch.get("last_raw")
                if held is None:
                    continue
                try:
                    row[name] = float(held)
                except (TypeError, ValueError):
                    continue
            row[watch["display"]] = float(value)
            self._derived_on_flag(watch, float(value), left_at, by_iid, mon, row, advance)
            watch["last_raw"] = float(value)
            watch["last_num"] = float(value)
            rows.append((float(left_at), row))
        return rows

    def _write_flag_rows(self, rows) -> None:
        log = self.logger
        if log is None or not rows:
            return
        for left_at, row in rows:
            log.write_sample(float(left_at), row)

    @staticmethod
    def _flag_names(rows) -> set:
        names = set()
        for _left_at, row in rows or ():
            names.update(row)
        return names

    def _enqueue_flag_points(self, early, late) -> None:
        rows = []
        for batch in (early, late):
            if batch:
                rows.extend(batch)
        if not rows:
            return
        with self._flag_lock:
            self._flag_pts.extend(rows)

    def _paint_flag_points(self) -> None:
        with self._flag_lock:
            rows = list(self._flag_pts)
            self._flag_pts.clear()
        if not rows:
            return
        by_name = {w.get("display"): w for w in self.watches}
        for left_at, row in rows:
            for name, value in row.items():
                watch = by_name.get(name)
                if watch is None:
                    continue
                self._add_point_at(watch, float(left_at), float(value))

    def _add_point_at(self, watch: dict, t: float, value: float) -> None:
        pts = watch.get("points")
        if pts is None:
            return
        if pts and t < pts[-1][0]:
            buf = list(pts)
            i = len(buf)
            while i > 0 and buf[i - 1][0] > t:
                i -= 1
            if i > 0 and buf[i - 1][0] == t:
                buf[i - 1] = (t, value)
            else:
                buf.insert(i, (t, value))
            pts.clear()
            pts.extend(buf)
        elif pts and pts[-1][0] == t:
            pts[-1] = (t, value)
        else:
            pts.append((t, value))
        newest = pts[-1][0]
        retain = self._retain_s()
        while pts and (newest - pts[0][0]) > retain:
            pts.popleft()

    def _sample_all(self, t_now: float, update_series: bool) -> Tuple[dict, Optional[str]]:
        """Read MCU + Drive Link mirror + derived filters.

        Graph / Log use raw samples. Monitor text (Watch / cards) uses MA50.
        update_series=True only from the Tk thread (low-rate path).
        """
        values = {}
        texts = {}
        errors = 0
        mcu_count = 0
        by_iid = {w["iid"]: w for w in self.watches}
        # Batch all MCU SWD reads under one lock (read16/32 when aligned).
        mcu_jobs = []
        for w in self.watches:
            if w["kind"] != "mcu" or self._skip_mcu:
                continue
            mcu_count += 1
            sym = w.get("symbol")
            if sym is None:
                errors += 1
                w["last"] = "no ELF"
                w["last_num"] = None
                values["_error"] = "MCU watch missing symbol — Refresh ELF"
                continue
            mcu_jobs.append(w)
        if mcu_jobs:
            reqs = [(w["symbol"].address, w["symbol"].size) for w in mcu_jobs]
            try:
                blobs = self.swd.read_many(reqs)
            except Exception as exc:
                values["_error"] = str(exc)
                return values, "skip"
            if blobs is not None:
                early_leave, late_leave = self._split_command_leaves(t_now)
                latest_early = {}
                for _left_at, addr, payload in early_leave:
                    latest_early[addr] = payload
                late_addrs = {addr for _t, addr, _payload in late_leave}
                for w, raw in zip(mcu_jobs, blobs):
                    sym = w["symbol"]
                    try:
                        value = float(elf_symbols.unpack_value(sym.type_name, sym.size, raw))
                    except Exception as exc:
                        errors += 1
                        w["last"] = "err"
                        w["last_num"] = None
                        values["_error"] = str(exc)
                        continue
                    prev = w.get("last_raw")
                    try:
                        addr = int(sym.address)
                    except (TypeError, ValueError):
                        addr = -1
                    # A command that left during this read must not move the flag at t_now.
                    if addr in latest_early:
                        left_val = self._unpack_leave(w, latest_early[addr])
                        if left_val is not None:
                            value = left_val
                    elif addr in late_addrs and prev is not None:
                        value = float(prev)
                    ma = self._monitor_ma_update(w, value)
                    w["last_raw"] = value
                    w["last_num"] = value
                    w["last"] = "%.6g" % ma
                    values[w["display"]] = value  # raw → graph / log
                    texts[w["display"]] = w["last"]  # MA → monitor label
                    if update_series:
                        pts = w["points"]
                        pts.append((t_now, value))
                        while pts and (t_now - pts[0][0]) > self._retain_s():
                            pts.popleft()
                values["_flag_early_src"] = early_leave
                values["_flag_late_src"] = late_leave
        for w in self.watches:
            if w["kind"] != "drive_link":
                continue
            key = w.get("drive_key")
            raw_v = drive_link_share.get_raw(key) if key else None
            ma_v = drive_link_share.get(key) if key else None
            if raw_v is None:
                # Not sent by this driver. An old value must not look live.
                continue
            raw_v = float(raw_v)
            if ma_v is None:
                ma_v = self._monitor_ma_update(w, raw_v)
            else:
                ma_v = float(ma_v)
            w["last_raw"] = raw_v
            w["last_num"] = raw_v
            w["last"] = "%.6g" % ma_v
            values[w["display"]] = raw_v
            texts[w["display"]] = w["last"]
            if update_series:
                pts = w["points"]
                pts.append((t_now, raw_v))
                while pts and (t_now - pts[0][0]) > self._retain_s():
                    pts.popleft()
        # Advance shared Time ref (MCU Δ) before filters/scripts use t/dt.
        fill = self._feed_time_ref_sample(t_now, values)
        mon = self._monitor_snapshot()
        t_script = self._script_time_seconds_at(t_now)
        for w in self.watches:
            if w["kind"] != "derived":
                continue
            src = by_iid.get(w.get("source_iid"))
            if src is None or w.get("filter") is None:
                continue
            src_val = src.get("last_raw", src.get("last_num"))
            if src_val is None:
                continue
            try:
                value = float(w["filter"].update(float(src_val), t_script, mon=mon))
            except Exception:
                continue
            if math.isnan(value) or math.isinf(value):
                continue
            ma = self._monitor_ma_update(w, value)
            w["last_raw"] = value
            w["last_num"] = value
            w["last"] = "%.6g" % ma
            values[w["display"]] = value
            texts[w["display"]] = w["last"]
            mon[w["display"]] = value
            if update_series:
                pts = w["points"]
                pts.append((t_now, value))
                while pts and (t_now - pts[0][0]) > self._retain_s():
                    pts.popleft()
        # Tk poll path: densify Y for skipped HFOT ms (worker path does this in UI apply).
        if update_series and fill is not None:
            self._densify_watch_points_ms(fill[0], fill[1], fill[2])
        early_events = []
        for left_at, addr, payload in (values.pop("_flag_early_src", None) or ()):
            for watch in self._watch_at_addr(addr):
                left_val = self._unpack_leave(watch, payload)
                if left_val is not None:
                    early_events.append((left_at, watch, left_val))
        late_events = []
        for left_at, addr, payload in (values.pop("_flag_late_src", None) or ()):
            for watch in self._watch_at_addr(addr):
                left_val = self._unpack_leave(watch, payload)
                if left_val is not None:
                    late_events.append((left_at, watch, left_val))
        if early_events or late_events:
            values["_flag_early"] = self._flag_rows(early_events, by_iid, mon, False)
            values["_flag_late"] = self._flag_rows(late_events, by_iid, mon, True)
        values["_texts"] = texts
        if mcu_count and errors == mcu_count:
            return values, "fatal"
        return values, None

    def _apply_sample_to_ui(self, t_now: float, sample: dict):
        texts = sample.get("_texts") or {}
        t_prev_ui = self._ui_hfot_t_prev
        hfot_prev = self._ui_hfot_prev
        for w in self.watches:
            if w["display"] not in sample:
                continue
            value = sample[w["display"]]
            if value is None:
                continue
            try:
                raw_f = float(value)
            except (TypeError, ValueError):
                continue
            # Graph: always raw. Monitor label: prefer MA text from _sample_all (avoid double-buffer).
            if w["display"] in texts:
                show = texts[w["display"]]
            else:
                show = "%.6g" % self._monitor_ma_update(w, raw_f)
            # Late command rows already stored the value that left. Do not put the old sample back.
            if w["display"] not in self._flag_names(sample.get("_flag_late")):
                w["last_raw"] = raw_f
                w["last_num"] = raw_f
            w["last"] = show
            pts = w["points"]
            pts.append((t_now, raw_f))
            while pts and (t_now - pts[0][0]) > self._retain_s():
                pts.popleft()
            if self.watch_tree.exists(w["iid"]):
                self.watch_tree.item(w["iid"], values=self._watch_row_values(w))
        # Fill skipped HFOT ms across thinned UI samples (worker X already dense).
        src = (self.time_src.get() or "").strip()
        if (
            self._hfot_ms_axis()
            and src
            and src in sample
            and t_prev_ui is not None
            and hfot_prev is not None
        ):
            try:
                hfot_now = int(round(float(sample[src]))) & 0xFFFF
                d_tick = self._uint_tick_delta(hfot_now, int(hfot_prev), bits=16)
                if 2 <= d_tick <= HFOT_MS_FILL_MAX:
                    self._densify_watch_points_ms(float(t_prev_ui), float(t_now), int(d_tick))
                self._ui_hfot_prev = hfot_now
            except (TypeError, ValueError):
                pass
        elif src and src in sample:
            try:
                self._ui_hfot_prev = int(round(float(sample[src]))) & 0xFFFF
            except (TypeError, ValueError):
                pass
        self._ui_hfot_t_prev = float(t_now)
        self._ms_fill = None
        self._update_dash_card_values()
        # Graph redraw is expensive: at most ~30 Hz, and at most a quarter of the window's time.
        now = time.time()
        if not self.frozen and abs(now - self._ui_draw_last_t) >= max(UI_DRAW_S, 4.0 * self._ui_draw_cost_s):
            self._ui_draw_last_t = now
            begin = time.perf_counter()
            self._redraw_graph()
            self._ui_draw_cost_s = min(0.25, time.perf_counter() - begin)

    def _snapshot(self):
        if not self.watches:
            self.status.set("Add watches before Snapshot")
            return
        self._reload_snap_dir()
        dest = self.snap_dir if self.snap_dir and os.path.isdir(self.snap_dir) else None
        if dest is None:
            dest = self._choose_folder()
            if not dest:
                self.status.set("Snapshot cancelled — set Folder on Capture (or pick when asked)")
                return
        try:
            folder = self._write_snapshot(dest)
        except Exception as exc:
            self._set_export_lbl("Snapshot failed")
            self.status.set("Snapshot failed: %s" % exc)
            messagebox.showerror("Snapshot", str(exc))
            return
        if folder is None:
            self._set_export_lbl("Snapshot failed")
            self.status.set("Snapshot failed")
            return
        self._set_export_lbl("Snapshot saved")
        self.status.set("Snapshot saved (CSV + JSON + PNG)")
        messagebox.showinfo(
            "Snapshot",
            "Saved three files:\nmeasurement_data.csv\nsnapshot_metadata.json\ngraph_snapshot.png",
        )

    def _write_snapshot(self, dest: str) -> Optional[str]:
        self.parent.update_idletasks()
        self.parent.update()
        stamp = time.strftime("%Y%m%d_%H%M%S")
        folder = studio_export.unique_folder(dest, "Studio_Snapshot_%s" % stamp)
        cols = studio_export.watch_columns(self.watches)
        rows = studio_export.snapshot_rows(self.watches)
        studio_export.write_csv(os.path.join(folder, "measurement_data.csv"), rows, cols)
        meta = {
            "captured": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "formats": [
                "measurement_data.csv",
                "snapshot_metadata.json",
                "graph_snapshot.png",
            ],
            "mcu": self.target_name.get(),
            "elf": self.elf_path.get(),
            "sample_hz_ui": self._rate(),
            "continuous": bool(self.continuous.get()),
            "columns": cols,
            "samples": len(rows),
            "watches": [
                {
                    "name": w["display"],
                    "kind": w["kind"],
                    "role": w["role"],
                    "color": w["color"],
                    "last": w.get("last"),
                    "filter": w.get("filter_label"),
                }
                for w in self.watches
            ],
        }
        studio_export.write_metadata_json(os.path.join(folder, "snapshot_metadata.json"), meta)
        image = studio_export.grab_widget_png(self.parent)
        png = os.path.join(folder, "graph_snapshot.png")
        if image is not None:
            image.save(png)
        else:
            meta["screen_capture"] = False
            studio_export.write_metadata_json(os.path.join(folder, "snapshot_metadata.json"), meta)
        return folder

    def _poll_once(self):
        if not self.running:
            return
        t_now = time.time()
        sample, err = self._sample_all(t_now, update_series=True)
        if err == "skip":
            self._schedule_poll()
            return
        if err == "fatal":
            self.status.set(sample.get("_error", "read failed"))
            self._stop_run()
            return
        for w in self.watches:
            if w["display"] not in sample:
                continue
            if self.watch_tree.exists(w["iid"]):
                self.watch_tree.item(w["iid"], values=self._watch_row_values(w))
        self._update_dash_card_values()
        if self.logger is not None:
            values = {
                k: v
                for k, v in sample.items()
                if not str(k).startswith("_") and not isinstance(v, dict)
            }
            try:
                self._write_flag_rows(sample.get("_flag_early"))
                self.logger.write_sample(t_now, values)
                self._write_flag_rows(sample.get("_flag_late"))
            except Exception as exc:
                if self.continuous.get():
                    self.status.set("Log write failed: %s" % exc)
                    self._stop_run()
                return
        self._enqueue_flag_points(sample.get("_flag_early"), sample.get("_flag_late"))
        self._paint_flag_points()
        now = time.time()
        if not self.frozen and (now - self._ui_draw_last_t) >= (1.0 / 15.0):
            self._ui_draw_last_t = now
            self._redraw_graph()
        self._schedule_poll()

    def _write_selected(self):
        sel = self.watch_tree.selection()
        if not sel:
            self.status.set("Select a Write-class watch to write")
            return
        iid = sel[0]
        watch = next((w for w in self.watches if w["iid"] == iid), None)
        if watch is None:
            return
        if watch.get("role") != "write":
            messagebox.showerror(
                "Write",
                "Only Write-class watches can be written.\nDerived / Monitor are read-only.",
            )
            return
        text = self.write_value.get().strip()
        if not text:
            self.status.set("Enter a value to write")
            return

        # Drive Link writable command (UART owned by Drive Link page).
        if watch.get("kind") == "drive_link":
            key = watch.get("drive_key") or ""
            if not drive_link_share.is_write_key(key):
                messagebox.showerror("Write", "Refused: %s is not writable" % watch["display"])
                return
            try:
                value = float(text)
            except ValueError:
                messagebox.showerror("Write", "Bad value: need a number")
                return
            ok = messagebox.askyesno(
                "Confirm write",
                "Queue Drive Link command %s = %s?\n\n"
                "Drive Link must be connected; it sends on its UART.\n"
                "Live motor speed commands can fault the drive."
                % (watch["display"], text),
            )
            if not ok:
                return
            try:
                drive_link_share.request_write(key, value)
            except Exception as exc:
                messagebox.showerror("Write", str(exc))
                self.status.set(str(exc))
                return
            watch["last"] = "%.4g" % value
            watch["last_num"] = value
            if self.watch_tree.exists(watch["iid"]):
                self.watch_tree.item(watch["iid"], values=self._watch_row_values(watch))
            self.status.set("Queued %s = %s (Drive Link sends when connected)" % (watch["display"], text))
            return

        if watch.get("kind") != "mcu":
            messagebox.showerror("Write", "Unsupported write target")
            return
        if not self.swd.connected:
            messagebox.showerror("Write", "Connect SWD first")
            return
        sym = watch["symbol"]
        if not sym.writable:
            messagebox.showerror("Write", "Refused: %s is not in writable RAM" % sym.name)
            return
        try:
            payload = elf_symbols.pack_value(sym.type_name, sym.size, text)
        except Exception as exc:
            messagebox.showerror("Write", "Bad value: %s" % exc)
            return
        ok = messagebox.askyesno(
            "Confirm write",
            "Write %s to %s\n0x%08X (%s, %d bytes)?\n\nLive motor variables can fault the drive."
            % (text, sym.name, sym.address, sym.type_name, sym.size),
        )
        if not ok:
            return
        try:
            self.swd.write_memory(sym.address, payload)
        except Exception as exc:
            messagebox.showerror("Write", str(exc))
            self.status.set(str(exc))
            return
        self.status.set("Wrote %s = %s" % (sym.name, text))

    # ------------------------------------------------------------------
    # Write automation (Python generator → MCU at Hz)
    # ------------------------------------------------------------------

    @staticmethod
    def _ensure_auto_fields(watch: dict) -> None:
        watch.setdefault("auto_code", analytics.write_gen_template(analytics.DEFAULT_WRITE_TEMPLATE))
        watch.setdefault("auto_hz", float(AUTO_HZ_DEFAULT))
        watch.setdefault("auto_enable", False)
        watch.setdefault("auto_running", False)
        watch.setdefault("auto_gen", None)
        watch.setdefault("auto_last_t", 0.0)
        watch.setdefault("auto_last_val", None)
        watch.setdefault("auto_status", "idle")

    def _writable_auto_watches(self) -> List[dict]:
        out = []
        for w in self.watches:
            if w.get("role") != "write":
                continue
            if w.get("kind") == "mcu":
                sym = w.get("symbol")
                if sym is None or not getattr(sym, "writable", False):
                    continue
            elif w.get("kind") == "drive_link":
                key = w.get("drive_key") or ""
                if not drive_link_share.is_write_key(key):
                    continue
            else:
                continue
            self._ensure_auto_fields(w)
            out.append(w)
        return out

    def _refresh_auto_targets(self) -> None:
        names = [w["display"] for w in self._writable_auto_watches()]
        self.auto_target_box["values"] = names
        cur = self.auto_target.get()
        if cur and cur in names:
            return
        if names:
            self.auto_target.set(names[0])
            self._on_auto_target_picked()
        else:
            self.auto_target.set("")
            self.auto_enable.set(False)
            self.auto_status.set("idle")
            self.auto_value_disp.set("—")

    def _auto_watch_by_display(self, name: str) -> Optional[dict]:
        for w in self._writable_auto_watches():
            if w["display"] == name:
                return w
        return None

    def _selected_auto_watch(self) -> Optional[dict]:
        name = self.auto_target.get().strip()
        if name:
            w = self._auto_watch_by_display(name)
            if w is not None:
                return w
        sel = self.watch_tree.selection()
        if sel:
            w = next((x for x in self.watches if x["iid"] == sel[0]), None)
            if w is not None and w.get("role") == "write" and w.get("kind") in ("mcu", "drive_link"):
                self._ensure_auto_fields(w)
                return w
        return None

    def _on_watch_selected(self) -> None:
        sel = self.watch_tree.selection()
        if not sel:
            return
        w = next((x for x in self.watches if x["iid"] == sel[0]), None)
        if w is None or w.get("role") != "write" or w.get("kind") not in ("mcu", "drive_link"):
            return
        self._ensure_auto_fields(w)
        self.auto_target.set(w["display"])
        self._load_auto_ui_from_watch(w)

    def _on_auto_target_picked(self) -> None:
        w = self._auto_watch_by_display(self.auto_target.get().strip())
        if w is None:
            return
        self._load_auto_ui_from_watch(w)
        if self.watch_tree.exists(w["iid"]):
            self.watch_tree.selection_set(w["iid"])

    def _load_auto_ui_from_watch(self, watch: dict) -> None:
        self._ensure_auto_fields(watch)
        self.auto_enable.set(bool(watch.get("auto_enable")))
        self.auto_hz.set("%.0f" % float(watch.get("auto_hz", AUTO_HZ_DEFAULT)))
        self.auto_status.set(str(watch.get("auto_status") or "idle"))
        lv = watch.get("auto_last_val")
        self.auto_value_disp.set("—" if lv is None else "%.4g" % lv)
        code = watch.get("auto_code") or analytics.write_gen_template(analytics.DEFAULT_WRITE_TEMPLATE)
        self.auto_code_text.delete("1.0", tk.END)
        self.auto_code_text.insert("1.0", code)

    def _persist_auto_ui_to_watch(self, watch: dict) -> None:
        self._ensure_auto_fields(watch)
        watch["auto_enable"] = bool(self.auto_enable.get())
        try:
            hz = float(self.auto_hz.get().strip())
        except ValueError:
            hz = float(AUTO_HZ_DEFAULT)
        watch["auto_hz"] = max(AUTO_HZ_MIN, min(AUTO_HZ_MAX, hz))
        watch["auto_code"] = self.auto_code_text.get("1.0", tk.END).rstrip()

    def _on_auto_enable_toggled(self) -> None:
        w = self._selected_auto_watch()
        if w is None:
            self.auto_enable.set(False)
            return
        w["auto_enable"] = bool(self.auto_enable.get())
        if not w["auto_enable"] and w.get("auto_running"):
            self._auto_stop_iid(w["iid"])

    def _load_auto_template(self) -> None:
        name = self.auto_template.get().strip() or analytics.DEFAULT_WRITE_TEMPLATE
        self.auto_code_text.delete("1.0", tk.END)
        self.auto_code_text.insert("1.0", analytics.write_gen_template(name))
        # Profile uses absolute t — 50 Hz is enough; UART is capped separately.
        if name in ("air_rpm", "air_ramp"):
            self.auto_hz.set("50")
        w = self._selected_auto_watch()
        if w is not None:
            w["auto_code"] = self.auto_code_text.get("1.0", tk.END).rstrip()
            if name in ("air_rpm", "air_ramp"):
                w["auto_hz"] = self._parse_auto_hz()

    def _parse_auto_hz(self) -> float:
        try:
            hz = float(self.auto_hz.get().strip())
        except ValueError:
            hz = float(AUTO_HZ_DEFAULT)
        return max(AUTO_HZ_MIN, min(AUTO_HZ_MAX, hz))

    @staticmethod
    def _format_auto_write(sym, value: float) -> str:
        t = (sym.type_name or "").strip().lower()
        if "float" in t or t in ("f32", "double"):
            return "%.9g" % float(value)
        return str(int(round(float(value))))

    def _auto_start(self) -> None:
        w = self._selected_auto_watch()
        if w is None:
            messagebox.showwarning(
                "Write automation",
                "Import MCU Write or Drive Link Writable (e.g. dl.speed_cmd), then select Target.",
            )
            return
        kind = w.get("kind")
        if kind == "mcu":
            if not self.swd.connected:
                messagebox.showerror("Write automation", "Connect SWD first")
                return
            sym = w.get("symbol")
            if sym is None or not sym.writable:
                messagebox.showerror("Write automation", "Refused: not writable RAM")
                return
            confirm_msg = (
                "Start scripted writes to %s\n0x%08X (%s) at %.0f Hz?\n\n"
                "Confirm once; each tick writes without another prompt.\n"
                "Live motor variables can fault the drive."
                % (sym.name, sym.address, sym.type_name, float(w.get("auto_hz") or AUTO_HZ_DEFAULT))
            )
            target_name = sym.name
        elif kind == "drive_link":
            key = w.get("drive_key") or ""
            if not drive_link_share.is_write_key(key):
                messagebox.showerror("Write automation", "Refused: not a writable Drive Link field")
                return
            confirm_msg = (
                "Start scripted Drive Link commands to %s at %.0f Hz?\n\n"
                "Confirm once; each tick queues a UART command (Drive Link must stay connected).\n"
                "Live motor speed commands can fault the drive."
                % (w["display"], float(w.get("auto_hz") or AUTO_HZ_DEFAULT))
            )
            target_name = w["display"]
        else:
            messagebox.showerror("Write automation", "Unsupported write target")
            return
        self._persist_auto_ui_to_watch(w)
        if not w.get("auto_enable"):
            messagebox.showwarning(
                "Write automation",
                "Check Enable on this target before Start.",
            )
            return
        code = w.get("auto_code") or ""
        try:
            gen = analytics.build_write_generator(code)
        except Exception as exc:
            messagebox.showerror("Write automation", "Bad script: %s" % exc)
            w["auto_status"] = "error"
            self.auto_status.set("error")
            return
        mon_names = analytics.extract_mon_names(code)
        still_missing = self._ensure_mon_watches(mon_names)
        if still_missing:
            messagebox.showwarning(
                "Write automation",
                "Script needs monitors that are not in Watch / ELF / Drive Link:\n%s\n\n"
                "Add them first, then Start again."
                % "\n".join(still_missing),
            )
            return
        ready, waiting = self._mon_values_ready(mon_names)
        if mon_names and not ready:
            confirm_msg += (
                "\n\nWaiting for live samples: %s\n"
                "(auto holds output until they appear — connect Drive Link / Run as needed)"
                % ", ".join(waiting)
            )
        ok = messagebox.askyesno("Confirm write automation", confirm_msg)
        if not ok:
            return
        gen.reset()
        w["auto_gen"] = gen
        w["auto_mon_names"] = list(mon_names)
        w["auto_running"] = True
        w["auto_last_t"] = 0.0
        w["auto_status"] = "waiting mon" if (mon_names and not ready) else "running"
        self.auto_status.set(w["auto_status"])
        self.status.set("Write automation started: %s @ %.0f Hz" % (target_name, w["auto_hz"]))
        try:
            self._save_session()
        except Exception:
            pass
        self._auto_ensure_thread()

    def _auto_stop_selected(self) -> None:
        w = self._selected_auto_watch()
        if w is None:
            return
        self._auto_stop_iid(w["iid"])
        self.auto_status.set(w.get("auto_status") or "stopped")
        self.status.set("Write automation stopped: %s" % w["display"])

    def _auto_stop_iid(self, iid: str) -> None:
        w = next((x for x in self.watches if x["iid"] == iid), None)
        if w is None:
            return
        w["auto_running"] = False
        w["auto_status"] = "stopped"
        if w.get("auto_gen") is not None:
            # Keep gen for Reset continuity; mark idle state only
            pass
        if self._selected_auto_watch() is w:
            self.auto_status.set("stopped")
        if not any(x.get("auto_running") for x in self.watches):
            self._auto_cancel_job()

    def _auto_stop_all(self) -> None:
        for w in self.watches:
            if w.get("auto_running"):
                w["auto_running"] = False
                w["auto_status"] = "stopped"
        self._auto_cancel_job()
        self.auto_status.set("stopped")

    def _auto_reset(self) -> None:
        w = self._selected_auto_watch()
        if w is None:
            return
        self._persist_auto_ui_to_watch(w)
        gen = w.get("auto_gen")
        if gen is not None:
            gen.reset()
        else:
            try:
                gen = analytics.build_write_generator(w.get("auto_code") or "")
                w["auto_gen"] = gen
            except Exception:
                pass
        w["auto_last_t"] = 0.0
        w["auto_last_val"] = None
        if not w.get("auto_running"):
            w["auto_status"] = "idle"
            self.auto_status.set("idle")
        self.auto_value_disp.set("—")
        self.status.set("Write automation reset: %s" % w["display"])

    def _auto_cancel_job(self) -> None:
        self._auto_script_stop.set()
        if self._auto_job is not None:
            try:
                self.parent.after_cancel(self._auto_job)
            except Exception:
                pass
            self._auto_job = None

    def _auto_ui(self, fn) -> None:
        """Hop a label update onto Tk. The command itself does not wait for this."""
        if self._shutting_down:
            return
        try:
            self.parent.after(0, fn)
        except Exception:
            pass

    def _auto_ensure_thread(self) -> None:
        if self._shutting_down:
            return
        if not any(w.get("auto_running") for w in self.watches):
            return
        thr = self._auto_script_thr
        if thr is not None and thr.is_alive():
            self._auto_script_stop.clear()
            return
        self._auto_script_stop.clear()
        self._auto_script_thr = threading.Thread(
            target=self._auto_script_main, name="StudioAutoScript", daemon=True
        )
        self._auto_script_thr.start()

    def _auto_script_main(self) -> None:
        while not self._auto_script_stop.is_set() and not self._shutting_down:
            delay = self._auto_tick()
            if delay is None or self._auto_script_stop.is_set():
                break
            if self._auto_script_stop.wait(max(0.0, delay)):
                break

    def _ensure_auto_write_thread(self) -> None:
        thr = self._auto_wr_thr
        if thr is not None and thr.is_alive():
            return
        self._auto_wr_stop.clear()

        def _worker():
            while not self._auto_wr_stop.is_set() and not self._shutting_down:
                try:
                    job = self._auto_wr_q.get(timeout=0.2)
                except queue.Empty:
                    continue
                if job is None:
                    break
                addr, payload = job
                try:
                    self.swd.write_memory(addr, payload)
                except Exception:
                    pass

        self._auto_wr_thr = threading.Thread(
            target=_worker, name="StudioAutoWrite", daemon=True
        )
        self._auto_wr_thr.start()

    def _enqueue_mcu_auto_write(self, addr: int, payload: bytes) -> None:
        """Queue one MCU write and return. Earlier steps stay in the queue."""
        self._ensure_auto_write_thread()
        job = (int(addr), bytes(payload))
        try:
            self._auto_wr_q.put_nowait(job)
        except queue.Full:
            try:
                self._auto_wr_q.get_nowait()
            except queue.Empty:
                pass
            try:
                self._auto_wr_q.put_nowait(job)
            except queue.Full:
                pass

    def _stop_auto_write_thread(self) -> None:
        self._auto_wr_stop.set()
        try:
            self._auto_wr_q.put_nowait(None)
        except queue.Full:
            pass
        thr = self._auto_wr_thr
        self._auto_wr_thr = None
        if thr is not None and thr.is_alive():
            thr.join(timeout=0.25)

    def _auto_deliver(self, watch: dict, val: float) -> str:
        """Write one automation sample; returns display text. Raises on failure."""
        kind = watch.get("kind")
        if kind == "drive_link":
            key = watch.get("drive_key") or ""
            drive_link_share.request_write(key, float(val))
            text = "%.9g" % float(val)
            watch["last"] = "%.4g" % float(val)
            watch["last_num"] = float(val)
            return text
        if kind == "mcu":
            if not self.swd.connected:
                raise RuntimeError("SWD disconnected")
            sym = watch.get("symbol")
            if sym is None:
                raise RuntimeError("missing symbol")
            text = self._format_auto_write(sym, val)
            payload = elf_symbols.pack_value(sym.type_name, sym.size, text)
            self._enqueue_mcu_auto_write(sym.address, payload)
            return text
        raise RuntimeError("unsupported write kind")

    def _auto_tick(self) -> Optional[float]:
        """One script cycle off the Tk thread. A new MCU value is queued, not waited on."""
        if self._shutting_down:
            return None
        now = time.time()
        any_run = False
        next_due = 0.05
        for w in self.watches:
            if not w.get("auto_running"):
                continue
            if not w.get("auto_enable"):
                w["auto_running"] = False
                w["auto_status"] = "stopped"
                continue
            if w.get("kind") == "mcu" and not self.swd.connected:
                w["auto_running"] = False
                w["auto_status"] = "swd lost"
                self._auto_ui(lambda: self.auto_status.set("swd lost"))
                continue
            gen = w.get("auto_gen")
            if gen is None:
                w["auto_running"] = False
                w["auto_status"] = "error"
                continue
            hz = float(w.get("auto_hz") or AUTO_HZ_DEFAULT)
            hz = max(AUTO_HZ_MIN, min(AUTO_HZ_MAX, hz))
            if w.get("kind") == "drive_link":
                hz = min(hz, float(AUTO_DL_MAX_HZ))
            period = 1.0 / hz
            last_t = float(w.get("auto_last_t") or 0.0)
            remain = period - (now - last_t) if last_t > 0.0 else 0.0
            if remain > 0.0:
                any_run = True
                next_due = min(next_due, remain)
                continue
            mon_names = w.get("auto_mon_names")
            if mon_names is None:
                mon_names = analytics.extract_mon_names(w.get("auto_code") or "")
                w["auto_mon_names"] = list(mon_names)
            # Do NOT re-scan ELF / re-add watches every tick — that froze the UI.
            ready, waiting = self._mon_values_ready(list(mon_names or ()))
            if not ready:
                w["auto_status"] = "waiting mon"
                w["auto_last_t"] = now  # pace waiting checks to script Hz
                any_run = True
                next_due = min(next_due, max(period, 0.2))
                prev_wait = w.get("_wait_ui")
                key = ",".join(waiting[:4])
                if prev_wait != key:
                    w["_wait_ui"] = key
                    self._auto_ui(lambda k=key: self.auto_status.set("waiting: %s" % k))
                continue
            try:
                mon = self._monitor_snapshot()
                t_script = self._script_time_seconds_at(now)
                val = float(gen.tick(t_script, mon=mon))
            except Exception as exc:
                w["auto_running"] = False
                w["auto_status"] = "error"
                msg = "Auto script error on %s: %s" % (w["display"], exc)
                self._auto_ui(lambda m=msg: self.status.set(m))
                continue
            prev = w.get("auto_last_val")
            unchanged = (
                prev is not None
                and abs(float(val) - float(prev)) < AUTO_VALUE_EPS
            )
            text = "%.9g" % float(val)
            if not unchanged:
                try:
                    text = self._auto_deliver(w, val)
                except Exception as exc:
                    w["auto_running"] = False
                    w["auto_status"] = "error"
                    msg = "Auto write failed %s: %s" % (w["display"], exc)
                    self._auto_ui(lambda m=msg: self.status.set(m))
                    continue
            w["auto_last_t"] = now
            w["auto_last_val"] = val
            w["auto_status"] = "running"
            any_run = True
            next_due = min(next_due, period)
            if not unchanged:
                shown = "%.4g" % val
                self._auto_ui(lambda s=shown, t=text: self._auto_show_sent(s, t))
        if any_run or any(w.get("auto_running") for w in self.watches):
            return max(0.0, next_due)
        return None

    def _auto_show_sent(self, shown: str, text: str) -> None:
        self.auto_status.set("running")
        self.auto_value_disp.set(shown)
        self.write_value.set(text)

    def shutdown(self):
        """Fast teardown for window close — cancel timers, stop threads, drop SWD."""
        self._shutting_down = True
        try:
            self._save_session()
        except Exception:
            pass
        if self._dl_peek_job is not None:
            try:
                self.parent.after_cancel(self._dl_peek_job)
            except Exception:
                pass
            self._dl_peek_job = None
        self._stop_run()
        self._auto_stop_all()
        self._stop_auto_write_thread()
        thr = self._auto_script_thr
        self._auto_script_thr = None
        if thr is not None and thr.is_alive():
            thr.join(timeout=0.25)
        try:
            self._stop_logger()
        except Exception:
            pass
        try:
            studio_rt.restore_process()
        except Exception:
            pass
        # pyOCD close can stall; never block UI teardown more than a moment.
        try:
            thr = threading.Thread(target=self.swd.disconnect, name="SwdDisconnect", daemon=True)
            thr.start()
            thr.join(timeout=0.4)
        except Exception:
            try:
                self.swd.disconnect()
            except Exception:
                pass
