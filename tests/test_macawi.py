"""Macawi (Panoramix) input selection: the real Drive Link page against a simulated driver.

The driver below follows "Instructions for Use Panoramix V6" and shares no code
with the app. It needs a screen, so it is skipped where tkinter cannot open one.
Run: python -m unittest test_macawi
"""

import gc
import json
import os
import sys
import tempfile
import threading
import time
import tkinter as tk
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
for _folder in (os.path.join(_HERE, "..", "..", "sim"), os.path.join(_HERE, "..", "src")):
    if os.path.isfile(os.path.join(_folder, "six_step_sim.py")):
        sys.path.insert(0, os.path.abspath(_folder))
_MONITOR = os.path.join(_HERE, "..", "src", "st_foc_monitor")
if os.path.isdir(_MONITOR):
    sys.path.insert(0, os.path.abspath(_MONITOR))

import six_step_sim as app

UART, DAC = app.MACAWI_SOURCE_LABELS


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _bit in range(8):
            crc = ((crc << 1) ^ 0x97) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class Driver:
    """Serial port with a Panoramix behind it."""

    def __init__(self):
        now = time.monotonic()
        self.rx, self.out = bytearray(), bytearray()
        self.last = self.clock = now
        self.status_at = 0.0
        self.volt = self.rpm = 0.0
        self.lose = self.timeouts = 0
        self.unplugged = False
        self.seen = []
        self.reboot()

    def reboot(self):
        self.mode, self.state, self.tags, self.target = "A", "B", b"", 0

    @property
    def in_waiting(self):
        now = time.monotonic()
        step, self.clock = now - self.clock, now
        if self.mode == "U" and now - self.last > 0.5 and self.target:
            self.timeouts += 1
            self.target = 0
        goal = self.volt * 20000 if self.mode == "A" else self.target
        self.rpm += (goal - self.rpm) * min(1.0, step * 20)
        if now >= self.status_at:
            self.status_at = now + 0.01
            tags = b"#0040!E2=%06X>03E8" % int(self.rpm) if b"=" in self.tags else b""
            self.send(b"$" + self.state.encode() + tags)
        return len(self.out)

    def read(self, count):
        data = bytes(self.out[:count])
        del self.out[:count]
        return data

    def flush(self):
        pass

    def close(self):
        pass

    def send(self, payload):
        self.out += payload + b"%02X" % crc8(payload) + b"\x17"

    def write(self, data):
        if self.unplugged:
            raise OSError("unplugged")
        self.rx += data
        while 0x17 in self.rx:
            end = self.rx.index(0x17)
            frame = bytes(self.rx[:end])
            del self.rx[:end + 1]
            if len(frame) < 3:
                continue
            assert int(frame[-2:], 16) == crc8(frame[:-2]), frame
            if self.lose:
                self.lose -= 1
                continue
            self.last = time.monotonic()
            self.answer(chr(frame[0] & 0x7F), frame[1:-2])

    def answer(self, letter, body):
        if letter not in "ET":
            self.seen.append(letter + body.decode())
        if letter == "C":
            self.mode = body.decode()
            self.send(b"c00" + body)
        elif letter == "R":
            if self.mode == "U":
                self.target = int(body, 16)
            self.send(b"r00" if self.mode == "U" else b"r01")
        elif letter == "Z":
            if self.mode == "U":
                self.state = body.decode()
            self.send((b"z00" if self.mode == "U" else b"z01") + self.state.encode())
        elif letter == "S":
            self.tags = body[4:]
            self.send(b"s00")
        elif letter == "T":
            self.send(b"t=%06X" % int(self.rpm))
        elif letter == "E":
            self.send(b"e" + body)


class FastDriver(Driver):
    """The same driver with real message times on the UART and a USB adapter behind it."""

    def __init__(self, hold_s=0.0, shortest_ms=1, refuse=False, skip=0):
        self.lock = threading.RLock()
        self.hold_s, self.shortest, self.refuse, self.skip = hold_s, shortest_ms, refuse, skip
        self.free_at = self.next_status = self.flush_at = time.time()
        self.born = time.time()
        self.line, self.held = [], bytearray()
        self.interval, self.asked, self.sent, self.dropped, self.temps = 0.01, [], 0, 0, 0
        super().__init__()

    def true_rpm(self, at):
        return 6000 + int((at - self.born) * 2000)

    def time_of(self, rpm):
        return self.born + (rpm - 6000) / 2000

    def put(self, payload, at):
        start = max(at, self.free_at)
        frame = payload + b"%02X" % crc8(payload) + b"\x17"
        self.free_at = start + len(frame) * 10 / 115200
        self.line.append((self.free_at, frame))

    def send(self, payload):
        self.put(payload, time.time() + 0.0005)

    def run(self):
        now = time.time()
        while self.next_status <= now:
            at = self.next_status
            self.next_status += self.interval
            self.sent += 1
            if self.free_at > at or (self.skip and self.sent % self.skip == 0):
                self.dropped += 1
                continue
            value = {"#": b"#00000040", "=": b"=%06X" % self.true_rpm(at), "!": b"!E2", ">": b">03E8"}
            self.put(b"$" + self.state.encode() + b"".join(value[chr(tag)] for tag in self.tags), at)
        while self.line and self.line[0][0] <= now:
            done, frame = self.line.pop(0)
            while self.hold_s and self.flush_at < done:
                self.out += self.held
                self.held.clear()
                self.flush_at += self.hold_s
            self.held += frame
            if not self.hold_s or len(self.held) >= 62:
                self.out += self.held
                self.held.clear()
        if self.hold_s and self.flush_at <= now:
            self.out += self.held
            self.held.clear()
            self.flush_at = now + self.hold_s

    @property
    def in_waiting(self):
        with self.lock:
            self.run()
            now = time.monotonic()
            if self.mode == "U" and now - self.last > 0.5 and self.target:
                self.timeouts += 1
                self.target = 0
            return len(self.out)

    def read(self, count):
        with self.lock:
            return super().read(count)

    def write(self, data):
        with self.lock:
            self.run()
            super().write(data)

    def answer(self, letter, body):
        if letter == "S":
            self.asked.append(int(body[:4], 16))
            if self.refuse and self.asked[-1] < 10:
                return self.send(b"s16")
            self.interval = max(self.asked[-1], self.shortest) / 1000
        if letter == "T" and body == b"!":
            self.temps += 1
            return self.send(b"t!E7")
        return super().answer(letter, body)


def studio_log(case, share, run_for, folder, seconds, before_stop=None, on_start=None, on_saved=None):
    """A Studio log of dl.rpm with a row every 2 ms, as next to MCU variables."""
    studio = app._load_studio_page()
    page = tk.Frame(case.root)
    page.pack()
    view = studio.StudioPage(page, folder)
    try:
        view.watches.append({"iid": "x", "kind": "drive_link", "role": "monitor", "drive_key": "rpm",
                             "display": "dl.rpm", "color": "#000", "points": []})
        view.snap_dir = folder
        view._reload_snap_dir = lambda: None
        view.continuous.set(True)
        if on_start is not None:
            run_for(0.7)  # the first drawing of the page
            on_start()
        case.assertTrue(view._start_logger_if_needed())
        log, stop = view.logger, threading.Event()

        def rows():
            while not stop.is_set():
                log.write_sample(time.time(), {"dl.rpm": share.get_raw("rpm")})
                time.sleep(0.002)

        writer = threading.Thread(target=rows)
        writer.start()
        run_for(seconds)
        if before_stop is not None:
            before_stop()
        stop.set()
        writer.join()
        view._stop_logger()
        if on_saved is not None:
            on_saved()
        with open(log.csv_path, encoding="utf-8") as handle:
            data = [line.split(",") for line in handle.read().split()[1:]]
        with open(log.meta_path, encoding="utf-8") as handle:
            meta = json.load(handle)
        view.watches.clear()
        return [(log.t0 + float(t) / 1000.0, float(rpm or 0)) for t, rpm in data], meta
    finally:
        view.shutdown()
        page.destroy()
        del view, page
        gc.collect()


class MacawiInputTests(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(str(exc))
        self.errors = []
        self.root.report_callback_exception = lambda *args: self.errors.append(repr(args[1]))
        self.driver = driver = Driver()
        port = type("Port", (), {"Serial": staticmethod(lambda *a, **k: driver), "SerialException": OSError})
        self.modules = app._serial_modules
        app._serial_modules = lambda: (port, None)
        page = tk.Frame(self.root)
        page.pack()
        self.page = app.DriveLink(page, self.root)
        self.page.protocol.set("Macawi")

    def tearDown(self):
        if hasattr(self, "modules"):
            app._serial_modules = self.modules
            self.page._close()
            self.root.destroy()
            self.assertEqual(self.errors, [])

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.root.update()
            time.sleep(0.002)

    def connect(self, source=UART):
        self.page.macawi_source.set(source)
        self.page.port_var.set("COMX")
        self.page._toggle()
        self.wait(0.7)
        self.assertTrue(self.page.connected)

    def pick(self, source, seconds=0.7):
        first = len(self.driver.seen)
        self.page.macawi_source.set(source)
        self.page._macawi_set_source()
        self.wait(seconds)
        return self.driver.seen[first:]

    def set_rpm(self, text, seconds=0.35):
        first = len(self.driver.seen)
        self.page.speed_var.set(text)
        self.page._start()
        self.wait(seconds)
        return self.driver.seen[first:]

    def use(self, **state):
        """Swap in the driver with real UART times."""
        if self.page.connected:
            self.page._toggle()  # left by a subtest that failed
        self.driver = driver = FastDriver(**state)
        app._serial_modules = lambda: (
            type("Port", (), {"Serial": staticmethod(lambda *a, **k: driver), "SerialException": OSError}), None)
        self.share = self.page._drive_link_share_mod()
        return driver

    def log_quality(self, rows, driver):
        """Median time between new values, and how far each value is from its own time."""
        rows = [row for row in rows if row[0] > rows[0][0] + 1.0]
        new = [b[0] for a, b in zip(rows, rows[1:]) if a[1] != b[1]]
        gaps = sorted(b - a for a, b in zip(new, new[1:]))
        late = sorted(t - driver.time_of(rpm) for t, rpm in rows)
        return gaps[len(gaps) // 2], late[len(late) // 20], late[-len(late) // 20]

    def test_log_gets_a_new_rpm_every_3_ms(self):
        for hold in (0.0, 0.016):
            with self.subTest(adapter_hold=hold), tempfile.TemporaryDirectory() as folder:
                driver = self.use(hold_s=hold)
                self.connect()
                self.assertEqual(driver.asked, [10])
                ran = []

                def motor():
                    self.wait(0.25)
                    ran.append((driver.timeouts, driver.target))

                def command():
                    self.assertEqual(self.set_rpm("45000"), ["R00AFC8"])

                rows, meta = studio_log(
                    self, self.share, self.wait, folder, 3.5, command,
                    on_start=lambda: self.set_rpm("30000"), on_saved=motor)
                gap, early, late = self.log_quality(rows, driver)
                self.assertLess(gap, 0.0052)
                # The driver leaves a status out while it answers the temperature request, and
                # the app notices after 0.15 s. Until then a value is one message (3 ms) early,
                # and the port is read every 2 ms.
                self.assertGreater(early, -0.006)
                self.assertLess(late, 0.009)
                info = meta["dl_rpm_stream"]
                self.assertEqual((info["driver"], info["asked_ms"]), ("Macawi", 3))
                self.assertAlmostEqual(info["measured_ms"], 3.0, delta=0.2)
                self.assertGreater(info["rows"], 0.6 * meta["samples"])
                # The motor kept running, the temperature is still read, then 10 ms again.
                self.assertEqual(ran, [(0, 45000)])
                self.assertGreaterEqual(driver.temps, 2)
                self.wait(0.6)
                self.assertEqual(driver.asked, [10, 3, 10])
                self.assertIsNone(self.page.macawi_fast)
                self.assertGreater(self.page.rpm, 6000)
                self.page._toggle()

    def test_short_window_freeze_keeps_the_motor_and_a_hang_stops_it(self):
        for freeze, stops in ((0.3, 0), (0.7, 1)):
            for phase in range(3):
                with self.subTest(freeze=freeze, phase=phase):
                    driver = self.use()
                    self.connect()
                    self.set_rpm("30000")
                    self.wait(0.03 * phase)
                    time.sleep(freeze)
                    self.wait(0.15)
                    self.assertEqual((driver.timeouts, driver.target), (stops, 0 if stops else 30000))
                    self.page._toggle()

    def test_log_when_the_driver_skips_slows_or_refuses(self):
        for state, step in (({"skip": 20}, 3.15), ({"shortest_ms": 5}, 5.0), ({"refuse": True}, None)):
            with self.subTest(**state), tempfile.TemporaryDirectory() as folder:
                driver = self.use(**state)
                self.connect()
                ran = []

                def motor():
                    self.wait(0.25)
                    ran.append((driver.timeouts, driver.target))

                # Opening a Studio page holds the window for longer than the 500 ms limit
                # of the driver, so the motor starts after it.
                rows, meta = studio_log(
                    self, self.share, self.wait, folder, 3,
                    on_start=lambda: self.set_rpm("30000"), on_saved=motor)
                _gap, early, late = self.log_quality(rows, driver)
                self.assertEqual(ran, [(0, 30000)])
                if step is None:
                    # As before this change: the polled 10 ms rpm is in the log.
                    self.assertEqual(meta["dl_rpm_stream"]["rows"], 0)
                    self.assertEqual(driver.interval, 0.01)
                    self.assertLess(late, 0.06)
                else:
                    self.assertAlmostEqual(meta["dl_rpm_stream"]["measured_ms"], step, delta=0.25)
                    self.assertGreater(early, -0.008)
                    self.assertLess(late, 0.014)
                self.page._toggle()

    def test_power_cycle_and_cable_pulled_during_a_log(self):
        driver = self.use()
        self.connect()
        self.set_rpm("30000")
        self.share.want_rpm_series(True)
        try:
            self.wait(0.8)
            self.assertEqual(driver.asked, [10, 3])
            with driver.lock:
                driver.reboot()
                driver.interval = 0.01
            self.wait(1.2)
            self.assertEqual((driver.mode, driver.target), ("U", 0))
            self.assertEqual((driver.asked[-1], driver.interval), (3, 0.003))
            driver.unplugged = True
            self.wait(0.8)
            self.assertFalse(self.page.connected)
            self.assertIsNone(self.page.macawi_fast)
        finally:
            self.share.want_rpm_series(False)

    def test_disconnect_during_a_log_puts_10_ms_back(self):
        driver = self.use()
        self.connect()
        self.share.want_rpm_series(True)
        try:
            self.wait(0.6)
            self.assertEqual(driver.asked, [10, 3])
            self.page._toggle()
            self.assertEqual(driver.asked, [10, 3, 10])
        finally:
            self.share.want_rpm_series(False)

    def test_menus(self):
        menu = self.page.mode_menu["menu"]
        self.assertEqual([menu.entrycget(i, "label") for i in range(menu.index("end") + 1)], ["FOC"])
        self.page.protocol.set("TI MCU")
        self.assertEqual(self.page.drive_mode.get(), "Hall FOC")

    def test_uart_speed_limits_and_keep_alive(self):
        self.connect()
        self.assertEqual(self.driver.seen[:2], ["CU", "ZA"])
        for text, frame in (("0", "R000000"), ("60", "R00003C"), ("150000", "R0249F0")):
            self.assertEqual(self.set_rpm(text), [frame])
        for text in ("-1", "150001", "abc", "", "nan", "inf"):
            self.assertEqual(self.set_rpm(text, 0.1), [], text)
        self.driver.lose = 1
        self.wait(1.5)
        self.assertEqual(self.driver.timeouts, 0)

    def test_newest_speed_wins(self):
        self.connect()
        for rpm in range(1000, 21000, 1000):
            self.page._send_rpm(rpm)
        self.wait(0.8)
        self.assertEqual(self.driver.target, 20000)

    def test_dac_in(self):
        self.driver.volt = 1.0
        self.connect(DAC)
        self.assertEqual(self.driver.seen, ["CA", "S000A#!>="])
        self.assertAlmostEqual(self.page.rpm, 20000, delta=400)
        self.assertEqual(self.set_rpm("30000"), [])
        self.assertIn("1.50 V", self.page.macawi_lbl.cget("text"))
        self.page._stop()
        self.wait(0.8)
        self.assertEqual((self.driver.mode, self.driver.target), ("U", 0))
        self.assertEqual(self.page.macawi_source.get(), UART)

    def test_back_to_uart_starts_at_zero(self):
        self.connect()
        self.set_rpm("40000")
        self.pick(DAC)
        self.driver.target = 40000
        self.assertEqual(self.pick(UART), ["CU", "ZA", "R000000"])

    def test_lost_change_shows_the_real_input(self):
        self.connect()
        self.driver.lose = 3
        self.pick(DAC, 1.2)
        self.assertEqual(self.page.macawi_source.get(), UART)
        self.assertIn("No reply", self.page.macawi_lbl.cget("text"))

    def test_driver_power_cycle(self):
        self.connect()
        self.set_rpm("40000")
        self.driver.reboot()
        self.wait(1.0)
        self.assertEqual((self.driver.mode, self.driver.target), ("U", 0))
        self.assertIn(b"=", self.driver.tags)

    def test_cable_pulled(self):
        self.connect()
        self.driver.unplugged = True
        self.wait(0.6)
        self.assertFalse(self.page.connected)


if __name__ == "__main__":
    unittest.main()
