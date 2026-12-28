"""Mode change on the ST driver: the window shows the board's mode, and a lost packet is sent again.

A simulated board answers real packets, so lost and late replies behave as on the
cable. Needs a screen, no board. Run: python -m unittest test_st_mode
"""

import json
import os
import struct
import tempfile
import time
import tkinter as tk
import unittest

import test_macawi  # finds six_step_sim

app = test_macawi.app
SIX, HALL, SL = 1, 2, 3


class Board:
    """Serial port with a board behind it. mode is what the motor really runs."""

    def __init__(self, link, mode=HALL):
        self.link, self.mode, self.transition, self.wait = link, mode, 2, 0
        self.head, self.out, self.asked, self.reads = None, [], [], 0
        self.lose_request = self.lose_reply = self.late = 0
        self.late_s, self.refuse, self.old, self.slow_until = 0.55, False, False, 0.0
        self.then, self.silent, self.short = None, False, 0
        # Speed input: 0 Python, 1 PWM, 2 test duty. The board powers up on PWM.
        self.drive, self.source, self.source_asked, self.speeds = True, 1, [], []
        self.lose_source = self.lose_drive = 0

    @property
    def in_waiting(self):
        now = time.monotonic()
        return sum(len(data) for at, data in self.out if at <= now)

    def reset_input_buffer(self):
        now = time.monotonic()
        self.out = [item for item in self.out if item[0] > now]

    def read(self, count):
        end = time.monotonic() + 0.05
        while time.monotonic() < end:
            if self.out and self.out[0][0] <= time.monotonic():
                at, data = self.out.pop(0)
                if len(data) > count:
                    self.out.insert(0, (at, data[count:]))
                return data[:count]
            time.sleep(0.001)
        return b""

    def write(self, data):
        if self.head is None:
            self.head = bytes(data)
            return
        self.head = None
        if not self.silent:
            self.request(bytes(data))

    def flush(self):
        pass

    def close(self):
        pass

    def request(self, data):
        link = self.link
        command, = struct.unpack_from("<H", data)
        if command == link.motor_command(link.MODE_SELECT):
            if self.old:
                return self.reply(b"\x02")
            asked = data[2]
            if self.then and time.monotonic() >= self.slow_until:
                self.mode, self.transition = self.then
                self.then = None
            if asked:
                self.asked.append(asked)
                if self.lose_request:
                    self.lose_request -= 1
                    return None
                if self.refuse:
                    self.transition = 4
                elif time.monotonic() < self.slow_until:
                    self.transition, self.then = 1, (asked, 2)
                else:
                    self.mode, self.transition = asked, 2
                if self.lose_reply:
                    self.lose_reply -= 1
                    return None
                if self.late:
                    self.late -= 1
                    return self.reply(self.report(), self.late_s)
            else:
                self.reads += 1
                if self.short:
                    self.short -= 1
                    return self.reply(b"\x02")
            return self.reply(self.report())
        if command == link.motor_command(link.GET_DATA_ELEMENT):
            body = struct.pack("<hhhhiiHhf", 0, 0, 0, 0, 1600, 1600, 24, 30, 1.0)
            body += struct.pack("<HiHI", 6, 1600, 0, 0) + b"\0"
            return self.reply(body)
        if command == link.motor_command(link.DRIVE) and self.drive:
            if data[2] == link.DRIVE_SOURCE:
                self.source_asked.append(data[3])
                if self.lose_source:
                    self.lose_source -= 1
                    return None
                self.source = data[3]
            elif self.lose_drive:
                self.lose_drive -= 1
                return None
            return self.reply(bytes([self.source, 1]) + bytes(15))
        if command == link.motor_command(link.SET_DATA_ELEMENT):
            self.speeds.append(struct.unpack_from("<i", data, 6)[0])
        if command in (link.motor_command(link.DRIVE), link.motor_command(link.EDGE)) or data[:2] == b"\x19\x01":
            return self.reply(b"\x02")
        return self.reply(b"\0")

    def report(self):
        return struct.pack("<BBHB", self.mode, self.transition, self.wait, 0)

    def reply(self, body, delay=0.012):
        header = self.link.with_header_crc(self.link.ACK | (len(body) << 4))
        self.out.append((time.monotonic() + delay, struct.pack("<I", header) + body))
        self.out.sort(key=lambda item: item[0])


class ModeTests(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(str(exc))
        page = tk.Frame(self.root)
        page.pack()
        self.ui = app.DriveLink(page, self.root)
        self.link = self.ui._ensure_st()[0]
        self.saved = self.link.serial, self.link.BoardLink._connect_session
        self.link.BoardLink._connect_session = lambda _self: None
        self.share = self.ui._drive_link_share_mod()
        self.share.reset()

    def tearDown(self):
        if hasattr(self, "ui"):
            self.ui._close()
            self.link.serial, self.link.BoardLink._connect_session = self.saved
            self.root.destroy()
            self.share.reset()

    def open(self, mode=HALL, **state):
        self.board = Board(self.link, mode)
        for name, value in state.items():
            setattr(self.board, name, value)
        self.link.serial = type("Port", (), {
            "Serial": staticmethod(lambda *_a, **_k: self.board), "SerialException": OSError})
        self.ui.protocol.set("ST Hall FOC")
        self.ui.port_var.set("COMX")
        self.ui._toggle()

    def run_for(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not (until and until()):
            # One event at a time: update() does not return while drawing is
            # slower than the 20 ms timer, e.g. on a loaded PC.
            if not self.root.tk.dooneevent(2):  # 2: do not wait
                time.sleep(0.002)

    def shown(self):
        return self.ui.drive_mode.get(), self.ui.st_mode_lbl["text"]

    def settled(self):
        return not self.ui._st_mode_want and self.ui.st_active_mode is not None

    def test_connect_shows_the_mode_and_sends_none(self):
        for mode, name in ((SL, "Sensorless"), (HALL, "Hall FOC"), (SIX, "Six-step")):
            self.open(mode)
            self.run_for(3, self.settled)
            self.assertEqual(self.shown(), (name, name))
            self.assertEqual(self.board.asked, [])
            self.run_for(0.3)
            self.assertEqual(self.share.get_raw("mode"), mode)
            self.ui._toggle()
            self.assertEqual(self.ui.st_mode_lbl["text"], "—")

    def test_lost_request_reply_and_late_reply(self):
        self.open(SL)
        self.run_for(3, self.settled)
        for fault in ("lose_request", "lose_reply", "late"):
            for mode, name in ((HALL, "Hall FOC"), (SL, "Sensorless")):
                with self.subTest(fault=fault, mode=name):
                    setattr(self.board, fault, 1)
                    self.ui._choose_mode(name)
                    self.run_for(4, self.settled)
                    self.run_for(0.4)
                    self.assertEqual(self.board.mode, mode)
                    self.assertEqual(self.shown(), (name, name))
                    self.assertEqual(self.share.get_raw("mode"), mode)

    def test_no_answer_at_all_is_said(self):
        self.open(SL)
        self.run_for(3, self.settled)
        self.board.lose_request = 99
        self.ui._choose_mode("Hall FOC")
        self.run_for(0.2)
        self.assertIn("→ Hall FOC", self.ui.st_mode_lbl["text"])
        self.run_for(5, self.settled)
        self.assertEqual(len(self.board.asked), self.link.MODE_TRIES)
        self.assertEqual(self.shown(), ("Sensorless", "Sensorless  (Hall FOC not set)"))
        self.assertIn("NOT set", self.ui.status_lbl["text"])

    def test_refused_by_the_board(self):
        self.open(SL, refuse=True)
        self.run_for(3, self.settled)
        self.ui._choose_mode("Hall FOC")
        self.run_for(3, self.settled)
        self.assertEqual(self.shown(), ("Sensorless", "Sensorless  (Hall FOC refused)"))
        self.assertIn("refused, still Sensorless", self.ui.status_lbl["text"])
        self.assertFalse(self.ui._st_mode_chosen)

    def test_switch_that_takes_time(self):
        self.open(HALL)
        self.run_for(3, self.settled)
        self.board.slow_until = time.monotonic() + 0.8
        self.ui._choose_mode("Sensorless")
        self.run_for(0.3)
        self.assertEqual(self.ui.st_mode_lbl["text"], "Hall FOC → Sensorless ...")
        self.run_for(3, self.settled)
        self.assertEqual(self.shown(), ("Sensorless", "Sensorless"))

    def test_board_restart_is_seen(self):
        self.open(HALL)
        self.run_for(3, self.settled)
        self.ui._choose_mode("Sensorless")
        self.run_for(3, self.settled)
        self.board.mode = HALL
        self.run_for(2.5, lambda: self.ui.st_active_mode == HALL)
        self.assertEqual(self.shown(), ("Hall FOC", "Hall FOC  (changed by the board)"))
        self.assertIn("by itself", self.ui.status_lbl["text"])
        self.assertFalse(self.ui._st_mode_chosen)

    def test_silent_board_and_broken_replies(self):
        self.open(SL)
        self.run_for(3, self.settled)
        self.board.short = 3
        self.board.mode = HALL
        self.run_for(5, lambda: self.ui.st_active_mode == HALL)
        self.assertEqual(self.ui.drive_mode.get(), "Hall FOC")
        self.board.silent = True
        self.run_for(app.ST_MODE_STALE_S + 2, lambda: self.ui.st_active_mode is None)
        self.assertEqual(self.shown(), ("—", "—  (board does not answer)"))
        self.assertIsNone(self.share.get_raw("mode"))
        self.board.silent = False
        self.run_for(4, self.settled)
        self.assertEqual(self.shown(), ("Hall FOC", "Hall FOC"))

    def test_old_firmware_and_read_rate(self):
        self.open(HALL, old=True)
        self.run_for(1.5)
        self.assertEqual(self.ui.st_mode_lbl["text"], "—")
        self.assertGreater(len(self.ui.st_history), 20)
        self.ui._toggle()
        self.open(HALL)
        self.run_for(3)
        self.assertLessEqual(self.board.reads, 4)

    def test_studio_capture_keeps_the_mode(self):
        self.open(SL)
        self.run_for(3, self.settled)
        studio = app._load_studio_page()
        from_start = time.time()
        self.assertEqual(studio.drive_link_share.mode_log(from_start)[0][1], "Sensorless")
        self.run_for(0.1)
        self.ui._choose_mode("Hall FOC")
        self.run_for(3, self.settled)
        log = studio.StudioPage._drive_mode_log(from_start)
        self.assertEqual([row["mode"] for row in log], ["Sensorless", "Hall FOC"])
        self.assertEqual(log[0]["time_ms"], 0)
        self.assertGreater(log[1]["time_ms"], 90)
        with tempfile.TemporaryDirectory() as folder:
            page = tk.Frame(self.root)
            page.pack()
            view = studio.StudioPage(page, folder)
            try:
                view.snap_dir = folder
                view._reload_snap_dir = lambda: None
                view.continuous.set(True)
                self.assertTrue(view._start_logger_if_needed())
                path = view.logger.meta_path
                self.ui._choose_mode("Sensorless")
                self.run_for(3, self.settled)
                view._stop_logger()
                with open(path, encoding="utf-8") as handle:
                    meta = json.load(handle)
                self.assertEqual(meta["drive_mode"], "Hall FOC")
                self.assertEqual([row["mode"] for row in meta["drive_mode_log"]], ["Hall FOC", "Sensorless"])
                self.assertTrue(os.path.isfile(path))
            finally:
                view.shutdown()

    def pick_input(self, name):
        self.ui.st_source.set(name)
        self.ui._st_set_source()

    def set_rpm(self, rpm):
        self.ui.speed_var.set(str(rpm))
        self.ui._start()

    def test_input_type_and_rpm_box_in_every_mode(self):
        self.open(HALL)
        self.run_for(3, self.settled)
        board, code = self.board, app.ST_SOURCE_CODE
        # As before: type an rpm right after connect and press Set.
        self.set_rpm(11000)
        self.run_for(2, lambda: 11000 in board.speeds)
        self.assertEqual((board.source, board.speeds[-1]), (0, 11000))
        for step, mode in enumerate(("Six-step", "Sensorless", "Hall FOC")):
            with self.subTest(mode=mode):
                self.ui._choose_mode(mode)
                self.run_for(3, self.settled)
                for name in ("PWM input", "Test duty"):
                    self.pick_input(name)
                    self.run_for(2, lambda: self.ui.st_board_source == code[name])
                    sent = len(board.speeds)
                    self.set_rpm(22000)
                    self.run_for(0.2)
                    self.assertEqual(board.source, code[name])
                    self.assertEqual(len(board.speeds), sent)
                    self.assertIn("Pick Python", self.ui.status_lbl["text"])
                self.pick_input("Python")
                self.set_rpm(30000 + step)
                self.run_for(2, lambda: 30000 + step in board.speeds)
                self.assertEqual((board.source, board.speeds[-1]), (0, 30000 + step))

    def test_input_type_with_lost_packets_and_restart(self):
        self.open(HALL)
        self.run_for(3, self.settled)
        self.pick_input("Python")
        self.run_for(2, lambda: self.ui.st_board_source == 0)
        self.board.lose_source = 1
        self.pick_input("PWM input")
        self.run_for(3, lambda: self.ui.st_board_source == 1)
        self.assertEqual((self.board.source, self.board.source_asked.count(1)), (1, 2))
        self.pick_input("Python")
        self.run_for(2, lambda: self.ui.st_board_source == 0)
        # One lost status reply, then the board restarts on PWM.
        self.board.lose_drive = 1
        self.run_for(3, lambda: self.board.lose_drive == 0)
        self.board.source = 1
        self.run_for(3, lambda: self.ui.st_board_source == 1)
        self.assertEqual(self.ui.st_board_source, 1)
        self.assertEqual(str(self.ui.st_drive_lbl["fg"]), "#b91c1c")
        self.set_rpm(25000)
        self.run_for(2, lambda: 25000 in self.board.speeds)
        self.assertEqual((self.board.source, self.board.speeds[-1]), (0, 25000))
        self.board.lose_source = 99
        self.pick_input("PWM input")
        self.run_for(4, lambda: "NOT set" in self.ui.status_lbl["text"])
        self.assertIn("Speed input NOT set", self.ui.status_lbl["text"])


if __name__ == "__main__":
    unittest.main()
