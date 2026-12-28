"""ST Hall FOC monitor.

Five regions: communication, speed meter and monitors, setpoints, graphs,
and the snapshot of all three. Monitor numbers are a 300 ms average.
Graphs and response time use the raw samples.

Run: python app.py
Close Motor Pilot first so the COM port is free.
"""

import json
import os
import queue
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import link
import metrics
import studio_page

GRAPH_S = 10.0
RETAIN_S = 30.0
BG = "#f8fafc"
INK = "#111827"
MUTED = "#64748b"
GRID = "#e2e8f0"
ORANGE = "#c2410c"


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


def _memory_dir():
    root = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    folder = os.path.join(root, "MTB100")
    os.makedirs(folder, exist_ok=True)
    return folder


def _read_text(name):
    try:
        with open(os.path.join(_memory_dir(), name), encoding="utf-8") as handle:
            return handle.read().strip()
    except OSError:
        return ""


def _write_text(name, text):
    with open(os.path.join(_memory_dir(), name), "w", encoding="utf-8") as handle:
        handle.write(text)


def _fmt(value, spec):
    if value is None:
        return "—"
    return format(value, spec)


class Graph:
    def __init__(self, parent, title, height=150):
        self.title = title
        frame = tk.Frame(parent, bg=BG)
        frame.pack(fill=tk.X, padx=8, pady=2)
        tk.Label(frame, text=title, bg=BG, fg=INK, anchor="w").pack(fill=tk.X)
        self.canvas = tk.Canvas(frame, height=height, bg="white", highlightthickness=1, highlightbackground=GRID)
        self.canvas.pack(fill=tk.X)

    def draw(self, series, t_now):
        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 200)
        height = max(canvas.winfo_height(), 40)
        left, right, top, bottom = 48, width - 12, 8, height - 18
        t0 = t_now - GRAPH_S
        t1 = t_now
        values = []
        for points, _color, _name in series:
            for t, value in points:
                if t0 <= t <= t1:
                    values.append(value)
        if values:
            y_lo = min(values)
            y_hi = max(values)
        else:
            y_lo, y_hi = -1.0, 1.0
        if y_lo == y_hi:
            y_lo -= 1.0
            y_hi += 1.0
        pad = 0.08 * (y_hi - y_lo)
        y_lo -= pad
        y_hi += pad

        def xy(t, value):
            x = left + (right - left) * ((t - t0) / GRAPH_S)
            y = bottom - (bottom - top) * ((value - y_lo) / (y_hi - y_lo))
            return x, y

        for step in range(6):
            y = top + (bottom - top) * step / 5.0
            canvas.create_line(left, y, right, y, fill=GRID)
            level = y_hi - (y_hi - y_lo) * step / 5.0
            canvas.create_text(left - 4, y, text="%.3g" % level, anchor="e", fill=MUTED, font=("Segoe UI", 8))
        for step in range(6):
            x = left + (right - left) * step / 5.0
            canvas.create_line(x, top, x, bottom, fill=GRID)
            # Same window as before (GRAPH_S seconds), labeled in ms like Studio.
            ms = int(round((-GRAPH_S + step * GRAPH_S / 5.0) * 1000.0))
            canvas.create_text(x, bottom + 8, text="%d ms" % ms, fill=MUTED, font=("Segoe UI", 8))
        if y_lo < 0.0 < y_hi:
            _x, y = xy(t_now, 0.0)
            canvas.create_line(left, y, right, y, fill="#cbd5e1")
        legend_x = left + 6
        for points, color, name in series:
            visible = [(t, value) for t, value in points if t0 <= t <= t1]
            if len(visible) >= 2:
                coords = []
                for t, value in visible:
                    x, y = xy(t, value)
                    coords.extend((x, y))
                canvas.create_line(*coords, fill=color, width=1.5)
            canvas.create_text(legend_x, top + 8, text=name, anchor="w", fill=color, font=("Segoe UI", 8))
            legend_x += 48


class MonitorApp:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("MTB100 monitor + Studio")
        self.root.configure(bg=BG)
        self.root.geometry("1200x900")
        self.board = link.BoardLink()
        self.connected = False
        self.history = []
        self.traces = {
            name: metrics.MovingAverage()
            for name in ("temp", "vbus", "power", "rpm", "speed_ref")
        }
        self.step = metrics.StepResponse()
        self.run = metrics.Performance()
        self.last_raw_rpm = None
        self.fault_seen = None
        self.last_gap_s = None
        self.last_fault = "—"
        self.prev_t = None
        self.speed_cmd = tk.StringVar(value="0")
        self.ramp_rpm = tk.StringVar(value="0")
        self.ramp_ms = tk.StringVar(value="2000")
        self.sent_speed = None
        self.sent_ramp_rpm = None
        self.sent_ramp_ms = None
        self.phase = tk.StringVar(value="all")
        self.snap_dir = _read_text("st_foc_snapshot_dir.txt") or None
        self.studio = None
        self._build()
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        self.root.after(50, self._tick)

    def _build(self):
        nb = ttk.Notebook(self.root)
        nb.pack(fill=tk.BOTH, expand=True)
        foc = tk.Frame(nb, bg=BG)
        studio_tab = tk.Frame(nb, bg=BG)
        nb.add(foc, text="FOC monitor")
        nb.add(studio_tab, text="Studio (ELF / SWD)")
        self.studio = studio_page.StudioPage(studio_tab, _memory_dir())

        top = tk.Frame(foc, bg=BG)
        top.pack(fill=tk.X, padx=8, pady=6)
        tk.Label(top, text="COM", bg=BG, fg=INK).pack(side=tk.LEFT)
        self.port = ttk.Combobox(top, width=12, state="readonly")
        self.port.pack(side=tk.LEFT, padx=4)
        tk.Button(top, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT)
        self.connect_btn = tk.Button(top, text="Connect", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=4)
        self.link_lbl = tk.Label(top, text="idle", bg=BG, fg=MUTED, width=28, anchor="w")
        self.link_lbl.pack(side=tk.LEFT, padx=6)
        tk.Button(top, text="Start", command=lambda: self._send(("start",))).pack(side=tk.LEFT)
        tk.Button(top, text="Stop", command=lambda: self._send(("stop",))).pack(side=tk.LEFT, padx=4)
        tk.Button(top, text="Clear fault", command=lambda: self._send(("fault",))).pack(side=tk.LEFT)

        mode = tk.Frame(foc, bg=BG)
        mode.pack(fill=tk.X, padx=8)
        tk.Label(mode, text="Hall FOC", bg=BG, fg=INK).pack(side=tk.LEFT)
        tk.Label(mode, text="Sensorless", bg=BG, fg="#cbd5e1").pack(side=tk.LEFT, padx=12)
        tk.Label(mode, text="Six-step", bg=BG, fg="#cbd5e1").pack(side=tk.LEFT)
        tk.Label(mode, text="UART MCP monitor", bg=BG, fg=MUTED).pack(side=tk.LEFT, padx=16)

        meter = tk.Frame(foc, bg=BG)
        meter.pack(fill=tk.X, padx=8, pady=6)
        self.meter_lbl = tk.Label(meter, text="— rpm", bg=BG, fg=INK, font=("Segoe UI", 28))
        self.meter_lbl.pack(side=tk.LEFT)
        self.resp_lbl = tk.Label(meter, text="Response  timing", bg=BG, fg=MUTED, font=("Segoe UI", 12))
        self.resp_lbl.pack(side=tk.LEFT, padx=24)
        self.metric_lbl = tk.Label(meter, text="", bg=BG, fg=INK, font=("Segoe UI", 10))
        self.metric_lbl.pack(side=tk.LEFT)
        tk.Label(
            foc,
            text="Response uses raw rpm. Rise within 5 percent, fall within 15 percent.",
            bg=BG, fg=MUTED, anchor="w",
        ).pack(fill=tk.X, padx=8)

        monitors = tk.Frame(foc, bg=BG)
        monitors.pack(fill=tk.X, padx=8, pady=4)
        self.mon_lbl = {}
        for key, title in (
            ("temp", "Temp °C"),
            ("vbus", "Bus V"),
            ("power", "Power W"),
            ("rpm", "rpm"),
            ("speed_ref", "Speed ref rpm"),
            ("gap", "Sample gap ms"),
            ("fault", "Fault"),
        ):
            box = tk.Frame(monitors, bg="white", highlightbackground=GRID, highlightthickness=1)
            box.pack(side=tk.LEFT, padx=4, ipadx=8, ipady=4)
            tk.Label(box, text=title, bg="white", fg=MUTED, font=("Segoe UI", 8)).pack(anchor="w")
            width = 18 if key == "fault" else 10
            label = tk.Label(box, text="—", bg="white", fg=INK, font=("Segoe UI", 14), width=width, anchor="w")
            label.pack()
            self.mon_lbl[key] = label

        perf = tk.LabelFrame(foc, text="Marked run, 300 ms average", bg=BG, fg=INK)
        perf.pack(fill=tk.X, padx=8, pady=4)
        row = tk.Frame(perf, bg=BG)
        row.pack(fill=tk.X, padx=4, pady=4)
        tk.Button(row, text="Mark run", command=self._mark).pack(side=tk.LEFT)
        tk.Button(row, text="End run", command=self._end).pack(side=tk.LEFT, padx=4)
        self.perf_lbl = {}
        for key, title in (
            ("electrical_w", "Electrical W"),
            ("copper_w", "Copper W"),
            ("electromagnetic_w", "Electromagnetic W"),
            ("w_per_1000_rpm", "W / 1000 rpm"),
            ("temperature_c", "Temp °C"),
            ("temperature_rise_c", "Rise °C"),
        ):
            box = tk.Frame(row, bg=BG)
            box.pack(side=tk.LEFT, padx=8)
            tk.Label(box, text=title, bg=BG, fg=MUTED, font=("Segoe UI", 8)).pack(anchor="w")
            label = tk.Label(box, text="—", bg=BG, fg=INK, font=("Segoe UI", 12), width=10, anchor="w")
            label.pack()
            self.perf_lbl[key] = label

        sets = tk.Frame(foc, bg=BG)
        sets.pack(fill=tk.X, padx=8, pady=4)
        tk.Label(sets, text="Speed reference", bg=BG).pack(side=tk.LEFT)
        tk.Entry(sets, textvariable=self.speed_cmd, width=8).pack(side=tk.LEFT, padx=4)
        tk.Button(sets, text="Set", command=self._set_speed).pack(side=tk.LEFT)
        tk.Label(sets, text="Ramp target", bg=BG).pack(side=tk.LEFT, padx=(16, 0))
        tk.Entry(sets, textvariable=self.ramp_rpm, width=8).pack(side=tk.LEFT, padx=4)
        tk.Label(sets, text="ms", bg=BG).pack(side=tk.LEFT)
        tk.Entry(sets, textvariable=self.ramp_ms, width=6).pack(side=tk.LEFT, padx=4)
        tk.Button(sets, text="Send ramp", command=self._set_ramp).pack(side=tk.LEFT)

        phase = tk.Frame(foc, bg=BG)
        phase.pack(fill=tk.X, padx=8)
        tk.Label(phase, text="Phase current", bg=BG).pack(side=tk.LEFT)
        for value, text in (("all", "All"), ("ia", "Ia"), ("ib", "Ib"), ("ic", "Ic")):
            tk.Radiobutton(
                phase, text=text, value=value, variable=self.phase, bg=BG,
                command=self._draw,
            ).pack(side=tk.LEFT, padx=4)

        self.phase_graph = Graph(foc, "Phase current, A")
        self.iq_graph = Graph(foc, "Id and Iq, A")
        self.rpm_graph = Graph(foc, "rpm")

        foot = tk.Frame(foc, bg=BG)
        foot.pack(fill=tk.X, padx=8, pady=6)
        tk.Button(foot, text="Snapshot", command=self._capture).pack(side=tk.LEFT)
        self.snap_lbl = tk.Label(foot, text="", bg=BG, fg=MUTED, anchor="w")
        self.snap_lbl.pack(side=tk.LEFT, padx=8)
        self._refresh_ports()

    def _refresh_ports(self):
        ports = link.list_com_ports()
        self.port["values"] = ports
        remembered = _read_text("st_foc_port.txt")
        if remembered in ports:
            self.port.set(remembered)
        elif ports:
            self.port.set(ports[0])

    def _toggle_connect(self):
        if self.connected:
            self.board.disconnect()
            self.connected = False
            self.connect_btn.configure(text="Connect")
            self.link_lbl.configure(text="idle")
            return
        port = self.port.get().strip()
        if not port:
            self.link_lbl.configure(text="Choose a COM port")
            return
        _write_text("st_foc_port.txt", port)
        self.history.clear()
        self.prev_t = None
        self.last_raw_rpm = None
        for trace in self.traces.values():
            trace.samples.clear()
            trace.t0 = None
        self.board.connect(port)
        self.connected = True
        self.connect_btn.configure(text="Disconnect")

    def _send(self, command):
        if not self.connected:
            self.link_lbl.configure(text="Connect the COM port first")
            return
        self.board.send(command)

    def _set_speed(self):
        try:
            rpm = int(self.speed_cmd.get())
        except ValueError:
            self.link_lbl.configure(text="Speed reference must be rpm")
            return
        self._send(("speed", rpm))

    def _set_ramp(self):
        try:
            rpm = int(self.ramp_rpm.get())
            duration = int(self.ramp_ms.get())
        except ValueError:
            self.link_lbl.configure(text="Ramp needs rpm and milliseconds")
            return
        if duration < 0 or duration > 65535:
            self.link_lbl.configure(text="Duration is 0 to 65535 ms")
            return
        self._send(("ramp", rpm, duration))

    def _mark(self):
        t = self.prev_t if self.prev_t is not None else time.monotonic()
        self.run.begin(t)
        self._show_performance(None)

    def _end(self):
        t = self.prev_t if self.prev_t is not None else time.monotonic()
        self.run.end(t)
        self._show_performance(self.run.frozen)

    def _tick(self):
        self._drain()
        self._draw()
        self.root.after(50, self._tick)

    def _drain(self):
        while True:
            try:
                kind, payload = self.board.events.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                self.link_lbl.configure(text=payload)
                if payload == "idle" and self.connect_btn.cget("text") == "Disconnect":
                    self.connected = False
                    self.connect_btn.configure(text="Connect")
            elif kind == "armed":
                self.step.arm(payload["t"] * 1000.0, self.last_raw_rpm, payload["cmd"])
                self.resp_lbl.configure(text="Response  timing", fg=INK)
                self.metric_lbl.configure(text="")
                if payload["kind"] == "speed":
                    self.sent_speed = payload["cmd"]
                else:
                    self.sent_ramp_rpm = payload["cmd"]
                    self.sent_ramp_ms = payload["duration_ms"]
            elif kind == "sample":
                self._take_sample(payload)
            elif kind == "fault_record":
                self._show_fault_record(payload)

    def _show_fault_record(self, record):
        """Name a new fault once. The next status message may replace it."""
        key = (record["latched"], record["active"], record["events"])
        if key != self.fault_seen:
            self.fault_seen = key
            text = link.fault_summary(record)
            if text:
                self.link_lbl.configure(text=text)

    def _take_sample(self, sample):
        t = sample["t"]
        if self.prev_t is not None:
            self.last_gap_s = t - self.prev_t
        self.prev_t = t
        self.last_raw_rpm = sample["rpm"]
        self.last_fault = sample.get("fault", "none")
        self.history.append(sample)
        cutoff = t - RETAIN_S
        while self.history and self.history[0]["t"] < cutoff:
            self.history.pop(0)
        self.traces["temp"].add(t, sample["temp"])
        self.traces["vbus"].add(t, sample["vbus"])
        self.traces["power"].add(t, sample["power"])
        self.traces["rpm"].add(t, sample["rpm"])
        self.traces["speed_ref"].add(t, sample["speed_ref"])
        self.run.add(sample)
        self.step.sample(t * 1000.0, sample["rpm"])
        self._show_monitors(t)
        self._show_response()
        if self.run.active:
            self._show_performance(self.run.current(t))

    def _show_monitors(self, t):
        rpm = self.traces["rpm"].mean() if self.traces["rpm"].ready(t) else None
        self.meter_lbl.configure(text=("—" if rpm is None else "%.0f" % rpm) + " rpm")
        shown = {
            "temp": _fmt(self.traces["temp"].mean() if self.traces["temp"].ready(t) else None, ".1f"),
            "vbus": _fmt(self.traces["vbus"].mean() if self.traces["vbus"].ready(t) else None, ".1f"),
            "power": _fmt(self.traces["power"].mean() if self.traces["power"].ready(t) else None, ".2f"),
            "rpm": _fmt(rpm, ".0f"),
            "speed_ref": _fmt(self.traces["speed_ref"].mean() if self.traces["speed_ref"].ready(t) else None, ".0f"),
            "gap": _fmt(None if self.last_gap_s is None else self.last_gap_s * 1000.0, ".0f"),
            "fault": self.last_fault,
        }
        for key, text in shown.items():
            self.mon_lbl[key].configure(text=text)
        fault_fg = INK if self.last_fault in ("—", "none") else "#b91c1c"
        self.mon_lbl["fault"].configure(fg=fault_fg)

    def _show_response(self):
        if self.step.ms is None:
            return
        self.resp_lbl.configure(
            text="Response  %d ms    Δ %+d rpm" % (self.step.ms, self.step.delta),
            fg=ORANGE,
        )
        stats = self.step.metrics()
        if stats.get("status") != "ok":
            self.metric_lbl.configure(text=stats.get("status", ""))
            return
        rise = stats["rise_10_90_ms"]
        settle = stats["settling_ms"]
        rise_s = "—" if rise is None else "%.1f ms" % rise
        settle_s = "—" if settle is None else "%.0f ms" % settle
        self.metric_lbl.configure(
            text="10-90  %s    overshoot  %.1f%%    settle  %s" % (rise_s, stats["overshoot_pct"], settle_s)
        )

    def _show_performance(self, block):
        for key, label in self.perf_lbl.items():
            value = None if block is None else block.get(key)
            spec = ".3f" if key.endswith("_w") or key == "w_per_1000_rpm" else ".2f"
            label.configure(text=_fmt(value, spec))

    def _series(self, key):
        return [(sample["t"], sample[key]) for sample in self.history]

    def _draw(self):
        t_now = self.prev_t if self.prev_t is not None else time.monotonic()
        choice = self.phase.get()
        phase_series = []
        colors = {"ia": "#dc2626", "ib": "#16a34a", "ic": "#2563eb"}
        names = {"ia": "Ia", "ib": "Ib", "ic": "Ic"}
        keys = ("ia", "ib", "ic") if choice == "all" else (choice,)
        for key in keys:
            phase_series.append((self._series(key), colors[key], names[key]))
        self.phase_graph.draw(phase_series, t_now)
        self.iq_graph.draw(
            [(self._series("id"), "#2563eb", "Id"), (self._series("iq"), ORANGE, "Iq")],
            t_now,
        )
        self.rpm_graph.draw([(self._series("rpm"), INK, "rpm")], t_now)

    def _monitor_block(self, t):
        ready = {}
        for name, trace in self.traces.items():
            ready[name] = trace.mean() if trace.ready(t) else None
        return ready

    def _capture(self):
        dest = self.snap_dir if self.snap_dir and os.path.isdir(self.snap_dir) else None
        if dest is None:
            dest = filedialog.askdirectory(title="Snapshot folder", initialdir=os.getcwd())
            if not dest:
                return
            self.snap_dir = dest
            _write_text("st_foc_snapshot_dir.txt", dest)
        folder = self._write_snapshot(dest)
        if folder is None:
            self.snap_lbl.configure(text="Snapshot could not see the window")
            return
        self.snap_lbl.configure(text=folder)
        messagebox.showinfo("Snapshot", "Snapshot saved.")

    def _write_snapshot(self, dest):
        self.root.update_idletasks()
        self.root.update()
        t = self.prev_t if self.prev_t is not None else time.monotonic()
        rpm_name = int(self.last_raw_rpm or 0)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = "ST_FOC_Snapshot_%dRPM_%s" % (rpm_name, stamp)
        folder = os.path.join(dest, base)
        suffix = 2
        while os.path.exists(folder):
            folder = os.path.join(dest, "%s_%d" % (base, suffix))
            suffix += 1
        os.makedirs(folder)
        with open(os.path.join(folder, "measurement_data.csv"), "w", encoding="utf-8") as handle:
            handle.write(
                "time_ms,rpm,id_a,iq_a,ia_a,ib_a,ic_a,"
                "fall_target_rpm,fall_i_cmd_ma,fall_v_mv,fall_shunt_ma,"
                "fall_chart,fall_brake,fall_allow,fall_on,fall_hold,fall_pulse,"
                "fall_speed_rpm,fall_ref_rpm,fall_chart_target_rpm,"
                "fall_chart_mv,fall_bemf_mv,fall_floor_mv,fall_ceil_mv,fall_vbus_mv,"
                "fall_duty,fall_p_mv,fall_i_out_mv,"
                "fall_want_rev,fall_at_short,fall_sync,fall_rise,fall_pair,"
                "fall_blank,fall_hall,fall_step\n"
            )
            for sample in self.history:
                handle.write(
                    "%.3f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%s\n" % (
                        sample["t"] * 1000.0,
                        sample["rpm"],
                        sample["id"],
                        sample["iq"],
                        sample["ia"],
                        sample["ib"],
                        sample["ic"],
                        _fall_csv(sample),
                    )
                )
        stats = self.step.metrics()
        monitors = self._monitor_block(t)
        performance = self.run.current(t)
        meta = {
            "captured": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "port": self.port.get() or None,
            "mode": "Hall FOC",
            "mode_note": "This image is Hall FOC only",
            "response_ms": self.step.ms,
            "response_delta_rpm": self.step.delta,
            "response_command_rpm": self.step.cmd,
            "rise_10_90_ms": stats.get("rise_10_90_ms"),
            "overshoot_pct": stats.get("overshoot_pct"),
            "settling_ms": stats.get("settling_ms"),
            "step_status": stats.get("status"),
            "sample_gap_ms": None if self.last_gap_s is None else self.last_gap_s * 1000.0,
            "monitor_300ms": {
                "temp_c": monitors.get("temp"),
                "vbus_v": monitors.get("vbus"),
                "power_w": monitors.get("power"),
                "rpm": monitors.get("rpm"),
                "speed_ref_rpm": monitors.get("speed_ref"),
            },
            "performance": performance,
            "setpoints": {
                "speed_ref_rpm": self.sent_speed,
                "ramp_target_rpm": self.sent_ramp_rpm,
                "ramp_duration_ms": self.sent_ramp_ms,
                "mode": "Hall FOC",
            },
        }
        with open(os.path.join(folder, "snapshot_metadata.json"), "w", encoding="utf-8") as handle:
            json.dump(meta, handle, indent=2)
        image = self._grab_page()
        path = os.path.join(folder, "graph_snapshot.png")
        if image is not None:
            image.save(path)
        return folder

    def _grab_page(self):
        try:
            from PIL import ImageGrab
        except ImportError:
            return None
        self.root.lift()
        self.root.update_idletasks()
        self.root.update()
        if not self.root.winfo_viewable():
            return None
        x = self.root.winfo_rootx()
        y = self.root.winfo_rooty()
        w = self.root.winfo_width()
        h = self.root.winfo_height()
        if w < 40 or h < 40:
            return None
        return ImageGrab.grab(bbox=(x, y, x + w, y + h))

    def _close(self):
        if self.studio is not None:
            self.studio.shutdown()
        self.board.disconnect()
        self.root.destroy()

    def run_forever(self):
        self.root.mainloop()


def main():
    if link.serial is None:
        root = tk.Tk()
        root.withdraw()
        messagebox.showerror("ST Hall FOC monitor", "Install pyserial, then open the monitor again.")
        return
    MonitorApp().run_forever()


if __name__ == "__main__":
    main()
