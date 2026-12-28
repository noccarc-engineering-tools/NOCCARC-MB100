"""Macawi (Panoramix) input selection: the real Drive Link page against a simulated driver.

The driver below follows "Instructions for Use Panoramix V6" and shares no code
with the app. It needs a screen, so it is skipped where tkinter cannot open one.
Run: python -m unittest test_macawi
"""

import os
import sys
import time
import tkinter as tk
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
for _folder in (os.path.join(_HERE, "..", "..", "sim"), os.path.join(_HERE, "..", "src")):
    if os.path.isfile(os.path.join(_folder, "six_step_sim.py")):
        sys.path.insert(0, os.path.abspath(_folder))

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
