"""Drive Link values in Studio's Variables window, for each driver. Needs a screen, no board.

Run: python -m unittest test_studio_drive_link
"""

import tempfile
import time
import tkinter as tk
import unittest

import test_macawi  # finds six_step_sim and holds the simulated Macawi driver

app = test_macawi.app


class TiPort:
    """Sends one prepared frame every 10 ms and takes any command."""

    in_waiting = 16

    def __init__(self, frame):
        self.frame = frame
        self.at = 0.0

    def read(self, _count):
        now = time.monotonic()
        if now < self.at:
            return b""
        self.at = now + 0.01
        return self.frame

    def write(self, data):
        pass

    def flush(self):
        pass

    def close(self):
        pass


class StudioDriveLinkTests(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(str(exc))
        self.modules = app._serial_modules
        self.studio_mod = app._load_studio_page()
        self.share = self.studio_mod.drive_link_share
        self.share.reset()
        self.folder = tempfile.TemporaryDirectory()
        link_page, studio_page = tk.Frame(self.root), tk.Frame(self.root)
        link_page.pack()
        studio_page.pack()
        self.link = app.DriveLink(link_page, self.root)
        self.studio = self.studio_mod.StudioPage(studio_page, self.folder.name)

    def tearDown(self):
        if hasattr(self, "studio"):
            app._serial_modules = self.modules
            self.studio.shutdown()
            self.link._close()
            self.root.destroy()
            self.share.reset()
            self.folder.cleanup()

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.root.update()
            time.sleep(0.002)

    def connect(self, driver, port):
        app._serial_modules = lambda: (
            type("Port", (), {"Serial": staticmethod(lambda *a, **k: port), "SerialException": OSError}), None)
        self.link.protocol.set(driver)
        self.link.port_var.set("COMX")
        self.link._toggle()
        self.assertTrue(self.link.connected)

    def add(self, key):
        self.studio.dl_tree.selection_set("dlkey:" + key)
        self.studio._add_drive_link_selected(role="monitor")

    def shown(self, key):
        return self.studio.watch_tree.item("drive:" + key, "values")[3]

    def test_macawi_updates_before_run_and_in_run(self):
        driver = test_macawi.Driver()
        self.connect("Macawi", driver)
        for key in ("rpm", "temp", "current", "faults", "speed_ref", "iq"):
            self.add(key)
        self.link.speed_var.set("20000")
        self.wait(0.7)
        self.link._start()
        self.wait(1.5)
        self.assertAlmostEqual(float(self.shown("rpm")), 20000, delta=200)
        self.assertAlmostEqual(float(self.shown("temp")), 20, delta=0.1)
        self.assertAlmostEqual(float(self.shown("current")), 1.0, delta=0.01)
        self.assertEqual(float(self.shown("faults")), 0x40)
        self.assertEqual(float(self.shown("speed_ref")), 20000)
        self.assertEqual(self.shown("iq"), "—")
        self.studio._toggle_run()
        self.assertTrue(self.studio.running)
        self.link.speed_var.set("40000")
        self.link._start()
        self.wait(1.5)
        self.assertAlmostEqual(float(self.shown("rpm")), 40000, delta=400)
        rpm = next(w for w in self.studio.watches if w["drive_key"] == "rpm")
        self.assertGreater(len(rpm["points"]), 10)
        # DAC in: there is no rpm command any more.
        self.link.macawi_source.set(test_macawi.DAC)
        self.link._macawi_set_source()
        self.wait(1.0)
        self.assertEqual(self.shown("speed_ref"), "—")

    def test_ti_and_tis310_update(self):
        bench = bytes([0x26]) + (100).to_bytes(4, "big") + (30000).to_bytes(4, "big") + (251).to_bytes(2, "big")
        bench += (40).to_bytes(2, "big") + bytes([1])
        bench += bytes([app.crc8(bench[1:]), 0x40])
        self.assertIsNotNone(app.parse_bench(bench))
        self.connect("TI MCU", TiPort(bench))
        self.add("rpm")
        self.add("temp")
        self.wait(0.8)
        self.assertEqual(float(self.shown("rpm")), 30000)
        self.assertAlmostEqual(float(self.shown("temp")), 25.1, delta=0.05)
        self.link._toggle()
        # The other driver sends nothing yet: the old rpm must not stay on screen.
        self.connect("TIS 310", TiPort(b""))
        self.wait(0.6)
        self.assertEqual(self.shown("rpm"), "—")
        self.link.port.frame = app._status_frame(38093, 1, 320)
        self.wait(0.6)
        self.assertEqual(float(self.shown("rpm")), 38093)

    def test_run_with_mcu_variables_and_no_swd(self):
        self.studio.watches.append({
            "kind": "mcu", "role": "monitor", "iid": "mcu:x", "display": "x", "symbol": None, "color": "#000000",
            "points": self.studio_mod.collections.deque(), "last": "—", "last_num": None})
        self.studio._insert_watch_row(self.studio.watches[-1])
        self.studio._toggle_run()
        self.assertFalse(self.studio.running)
        self.share.publish({"rpm": 5000})
        self.add("rpm")
        self.studio._toggle_run()
        self.assertTrue(self.studio.running)
        for rpm in range(5000, 8000, 50):
            self.share.publish({"rpm": rpm})
            self.wait(0.01)
        self.wait(0.4)
        self.assertGreater(float(self.shown("rpm")), 6000)
        self.assertTrue(self.studio.running)
        self.assertIn("MCU variables need SWD", self.studio.status.get())


if __name__ == "__main__":
    unittest.main()
