"""Studio data export: snapshot (CSV + JSON + PNG) and continuous long capture.

Matches the FOC monitor three-file snapshot style. Continuous mode writes
measurement_data.csv and measurement_data.jsonl while sampling.
"""

from __future__ import annotations

import csv
import json
import os
import queue
import threading
import time
from typing import Callable, Dict, Iterable, List, Optional, Sequence


# Continuous-log default / UI hint. Capture still limited by SWD + USB.
CAPTURE_HZ = 2000
# Longer than one 16 ms stream packet, the reply it can wait for, and the USB.
TIMED_WAIT_S = 0.1
# While a log is saved the window stands still, and the Macawi driver stops the motor
# after 500 ms without a request. So the last rows wait less.
TIMED_CLOSE_S = 0.03


def unique_folder(dest: str, base: str) -> str:
    folder = os.path.join(dest, base)
    suffix = 2
    while os.path.exists(folder):
        folder = os.path.join(dest, "%s_%d" % (base, suffix))
        suffix += 1
    os.makedirs(folder)
    return folder


def watch_columns(watches: Sequence[dict]) -> List[str]:
    return [w["display"] for w in watches]


def snapshot_rows(watches: Sequence[dict]) -> List[Dict[str, float]]:
    """Merge per-watch time series onto a common time grid (union of sample times)."""
    times = set()
    series = {}
    for w in watches:
        pts = list(w.get("points") or [])
        series[w["display"]] = pts
        for t, _ in pts:
            times.add(t)
    if not times:
        return []
    ordered = sorted(times)
    # Index cursors for nearest-previous sample per series.
    cursors = {name: 0 for name in series}
    last = {name: None for name in series}
    rows = []
    for t in ordered:
        row = {"t_s": t, "time_ms": (t - ordered[0]) * 1000.0}
        for name, pts in series.items():
            i = cursors[name]
            while i < len(pts) and pts[i][0] <= t:
                last[name] = pts[i][1]
                i += 1
            cursors[name] = i
            row[name] = last[name]
        rows.append(row)
    return rows


def write_csv(path: str, rows: Iterable[dict], columns: Sequence[str]):
    fieldnames = ["time_ms"] + list(columns)
    with open(path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            out = {"time_ms": "%.3f" % row.get("time_ms", 0.0)}
            for col in columns:
                val = row.get(col)
                out[col] = "" if val is None else ("%.9g" % val)
            writer.writerow(out)


def write_metadata_json(path: str, meta: dict):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(meta, handle, indent=2)


def add_metadata(path: str, extra: dict):
    with open(path, encoding="utf-8") as handle:
        meta = json.load(handle)
    meta.update(extra)
    write_metadata_json(path, meta)


class ContinuousLogger:
    """Append-only CSV + JSONL logger for long captures.

    Disk I/O runs on a background thread so the SWD capture loop is not stalled
    by flush/write. If the queue fills, samples are dropped (counted in meta).
    """

    def __init__(self, folder: str, columns: Sequence[str], meta: dict, queue_max: int = 80000,
                 timed: Optional[Dict[str, Callable[[float], Optional[float]]]] = None,
                 timed_until: Optional[Callable[[], float]] = None):
        self.folder = folder
        # Columns with a value for each time. It comes a little later than the row, so
        # the writer thread waits until timed_until() has passed the row, TIMED_WAIT_S at most.
        self._timed = dict(timed or {})
        self._timed_until = timed_until
        self.timed_rows = 0
        self._close_by: Optional[float] = None
        self.columns = list(columns)
        self.t0 = time.time()
        self.count = 0
        self.dropped = 0
        self.csv_path = os.path.join(folder, "measurement_data.csv")
        self.jsonl_path = os.path.join(folder, "measurement_data.jsonl")
        self.meta_path = os.path.join(folder, "capture_metadata.json")
        write_metadata_json(self.meta_path, meta)
        self._csv = open(self.csv_path, "w", encoding="utf-8", newline="", buffering=1024 * 256)
        self._jsonl = open(self.jsonl_path, "w", encoding="utf-8", buffering=1024 * 256)
        self._writer = csv.DictWriter(
            self._csv,
            fieldnames=["time_ms"] + self.columns,
            extrasaction="ignore",
        )
        self._writer.writeheader()
        self._csv.flush()
        self._q: queue.Queue = queue.Queue(maxsize=max(1000, int(queue_max)))
        self._stop = threading.Event()
        self._thr = threading.Thread(target=self._writer_loop, name="StudioLogWriter", daemon=True)
        self._thr.start()

    def write_sample(self, t: float, values: Dict[str, Optional[float]]):
        # Snapshot values now — caller may mutate watch dicts on next tick.
        snap = {col: values.get(col) for col in self.columns}
        try:
            self._q.put_nowait((t, snap))
        except queue.Full:
            self.dropped += 1

    def _wait_for_timed(self, t: float):
        end = time.monotonic() + TIMED_WAIT_S
        while self._timed_until is None or self._timed_until() < t:
            now = time.monotonic()
            if self._stop.is_set():
                if self._close_by is None:
                    self._close_by = now + TIMED_CLOSE_S
                end = min(end, self._close_by)
            if now >= end or time.time() - t >= TIMED_WAIT_S:
                break
            time.sleep(0.002)

    def _writer_loop(self):
        n_since_flush = 0
        while True:
            try:
                item = self._q.get(timeout=0.05)
            except queue.Empty:
                if self._stop.is_set() and self._q.empty():
                    break
                continue
            if item is None:
                break
            t, values = item
            if self._timed:
                self._wait_for_timed(t)
                for col, value_at in self._timed.items():
                    val = value_at(t)
                    if val is not None:
                        values[col] = val
                        self.timed_rows += 1
            time_ms = (t - self.t0) * 1000.0
            row = {"time_ms": "%.3f" % time_ms}
            payload = {"time_ms": time_ms, "t_s": t}
            for col in self.columns:
                val = values.get(col)
                row[col] = "" if val is None else ("%.9g" % val)
                payload[col] = val
            try:
                self._writer.writerow(row)
                self._jsonl.write(json.dumps(payload, separators=(",", ":")) + "\n")
            except Exception:
                continue
            self.count += 1
            n_since_flush += 1
            if n_since_flush >= 500:
                n_since_flush = 0
                try:
                    self._csv.flush()
                    self._jsonl.flush()
                except Exception:
                    pass

    def close(self, extra_meta: Optional[dict] = None):
        self._stop.set()
        try:
            self._q.put(None, timeout=1.0)
        except Exception:
            pass
        try:
            self._thr.join(timeout=8.0)
        except Exception:
            pass
        try:
            self._csv.flush()
            self._jsonl.flush()
        except Exception:
            pass
        try:
            self._csv.close()
        except Exception:
            pass
        try:
            self._jsonl.close()
        except Exception:
            pass
        meta = {}
        try:
            with open(self.meta_path, encoding="utf-8") as handle:
                meta = json.load(handle)
        except Exception:
            meta = {}
        meta["stopped"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        meta["samples"] = self.count
        meta["dropped_samples"] = self.dropped
        meta["duration_s"] = time.time() - self.t0
        if extra_meta:
            meta.update(extra_meta)
        write_metadata_json(self.meta_path, meta)


def grab_widget_png(widget):
    try:
        from PIL import ImageGrab
    except ImportError:
        return None
    widget.update_idletasks()
    widget.update()
    if not widget.winfo_viewable():
        return None
    x = widget.winfo_rootx()
    y = widget.winfo_rooty()
    w = widget.winfo_width()
    h = widget.winfo_height()
    if w <= 1 or h <= 1:
        return None
    return ImageGrab.grab(bbox=(x, y, x + w, y + h))
