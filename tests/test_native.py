"""Checks for the native SWD/UART helpers (swd_txn_pace, uart_tx). No board required.

Runs against native/*.dll on Windows and native/*.so on Linux
(build the .so files with scripts/build_linux.sh first).
"""

import os
import sys
import threading
import time
import unittest

# Modules sit beside this file (lab repo) or in ../src/st_foc_monitor (NOCCARC-MB100 repo tests/).
_HERE = os.path.dirname(os.path.abspath(__file__))
for _dir in (os.path.join(_HERE, "..", "src", "st_foc_monitor"), _HERE):
    if os.path.isfile(os.path.join(_dir, "link.py")):
        sys.path.insert(0, os.path.normpath(_dir))
        break

import swd_txn
import uart_tx

BASE = 0x20000000


class FakeTarget:
    """4 KiB of target RAM at BASE, thread-safe."""

    def __init__(self):
        self.mem = bytearray(4096)
        self.lock = threading.Lock()

    def read(self, addr, size):
        off = addr - BASE
        if off < 0 or off + size > len(self.mem):
            raise IOError("bad address 0x%08X" % addr)
        with self.lock:
            return bytes(self.mem[off:off + size])

    def write(self, addr, data):
        off = addr - BASE
        with self.lock:
            self.mem[off:off + len(data)] = data


@unittest.skipUnless(swd_txn.dll_path().is_file(), "native SWD helper not built")
class SwdTxnTests(unittest.TestCase):
    def setUp(self):
        self.target = FakeTarget()
        self.eng = swd_txn.Engine(self.target.read, self.target.write)

    def tearDown(self):
        self.eng.close()

    def test_write_then_read(self):
        self.eng.write(BASE + 16, b"\x11\x22\x33\x44")
        self.assertEqual(self.eng.read(BASE + 16, 4), b"\x11\x22\x33\x44")

    def test_read_many(self):
        self.eng.write(BASE + 16, b"\x11\x22\x33\x44")
        got = self.eng.read_many([(BASE + 16, 2), (BASE + 18, 2), (BASE, 4)])
        self.assertEqual(got, [b"\x11\x22", b"\x33\x44", b"\x00" * 4])

    def test_auto_fifo_keeps_last_value(self):
        for i in range(12):  # FIFO holds 8; the oldest are dropped
            self.eng.post_auto(BASE + 64, bytes([i]) * 4)
        time.sleep(0.05)
        self.assertEqual(self.eng.read(BASE + 64, 4), bytes([11]) * 4)

    def test_bad_read_raises(self):
        with self.assertRaises(OSError):
            self.eng.read(BASE + 8192, 4)

    def test_write_visible_to_next_read_under_load(self):
        stale = []

        def reader():
            for _ in range(400):
                self.eng.read_many([(BASE, 4), (BASE + 4, 4)])

        def writer():
            for i in range(400):
                value = bytes([i & 0xFF]) * 4
                self.eng.write(BASE + 128, value)
                if self.eng.read(BASE + 128, 4) != value:
                    stale.append(i)

        threads = [threading.Thread(target=reader) for _ in range(4)]
        threads.append(threading.Thread(target=writer))
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=30)
        self.assertEqual(stale, [])

    def test_write_after_close_raises(self):
        self.eng.close()
        with self.assertRaises(OSError):
            self.eng.write(BASE, b"\x00")


@unittest.skipUnless(uart_tx.dll_path().is_file(), "native UART helper not built")
class UartTxTests(unittest.TestCase):
    def test_header_gap_payload(self):
        stamps = []
        uart_tx.write_parts(lambda data: stamps.append((time.perf_counter(), bytes(data))),
                            b"\xAA\x55", b"\x01\x02\x03")
        self.assertEqual([d for _, d in stamps], [b"\xAA\x55", b"\x01\x02\x03"])
        gap_us = (stamps[1][0] - stamps[0][0]) * 1e6
        self.assertGreaterEqual(gap_us, uart_tx.gap_us())
        self.assertLess(gap_us, uart_tx.gap_us() + 20000)  # loose upper bound for busy CI PCs


if __name__ == "__main__":
    unittest.main()
