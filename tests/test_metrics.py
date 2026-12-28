"""Unit checks for the monitor math and the ASPEP header. No board required."""

import os
import struct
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

import link
import metrics
import swd_mem
import swd_txn
import targets


class HeaderTests(unittest.TestCase):
    def test_crc_roundtrip(self):
        for length in (0, 1, 22, 33, 256):
            header = link.with_header_crc(link.data_header(length) & 0x0FFFFFFF)
            self.assertTrue(link.header_crc_ok(header))
            self.assertEqual(link.payload_length(header), length)
            self.assertEqual(link.packet_type(header), link.DATA_PACKET)

    def test_beacon_matches_board_capabilities(self):
        header = link.beacon_header()
        self.assertTrue(link.header_crc_ok(header))
        caps = link.decode_beacon(header)
        self.assertEqual(caps, {"version": 0, "data_crc": 0, "rx": 7, "txs": 7, "txa": 32})
        self.assertEqual(link.decode_beacon(link.beacon_from_caps(caps)), caps)

    def test_request_header_carries_mcp_length_only(self):
        payload = link.get_payload(link.POLL_REGS)
        header = link.data_header(len(payload))
        self.assertTrue(link.header_crc_ok(header))
        self.assertEqual(link.packet_type(header), link.DATA_PACKET)
        self.assertEqual(link.payload_length(header), 24)

    def test_ping_cbit(self):
        header = link.ping_header(0)
        self.assertTrue(link.header_crc_ok(header))
        self.assertEqual(link.ping_cbit(header), 0)
        accepted = link.with_header_crc((header & 0x0FFFFFFF) | (1 << 4) | (1 << 5))
        self.assertEqual(link.ping_cbit(accepted), 1)

    def test_mode_command_is_user_callback_zero(self):
        payload = link.mode_payload(2)
        header = struct.unpack_from("<H", payload)[0]
        self.assertEqual(header & 0xFFF8, link.MODE_SELECT)
        self.assertEqual((header - 1) & 0x7, 0)
        self.assertEqual(payload[2], 2)
        report = link.parse_mode(bytes([2, 2, 12, 0, 0]))
        self.assertEqual(report, {"active": 2, "transition": 2, "wait_ms": 12, "status": 0})

    def test_motor_one_command_selects_index_zero(self):
        word = link.motor_command(link.GET_DATA_ELEMENT)
        self.assertEqual((word - 1) & 0x7, 0)

    def test_ramp_payload_is_unpadded(self):
        payload = link.ramp_payload(60000, 2000)
        self.assertEqual(len(payload), 12)
        size, rpm, duration = struct.unpack_from("<HiH", payload, 4)
        self.assertEqual((size, rpm, duration), (6, 60000, 2000))

    def test_poll_converts_current_counts(self):
        # 198 counts is about 1 A. Iq -0.39 A and Id -0.16 A from the bench screen.
        counts_iq = round(-0.39 / link.CURRENT_A_PER_COUNT)
        counts_id = round(-0.16 / link.CURRENT_A_PER_COUNT)
        body = struct.pack(
            "<hhhhiiHhfHiHI",
            0, 0, counts_iq, counts_id,
            12684, 12666,
            23, 38,
            -0.6,
            6, 12666, 0,
            0x0002 << 16,
        )
        payload = body + bytes([0])
        sample = link.parse_poll(payload)
        self.assertAlmostEqual(sample["iq"], -0.39, places=2)
        self.assertAlmostEqual(sample["id"], -0.16, places=2)
        self.assertEqual(sample["rpm"], 12684)
        self.assertAlmostEqual(sample["power"], -0.6, places=5)
        self.assertEqual(sample["temp"], 38)
        self.assertEqual(sample["vbus"], 23)
        self.assertAlmostEqual(sample["ic"], 0.0, places=6)
        self.assertEqual(sample["fault"], "Overvoltage")
        self.assertIsNone(sample["new_command"])
        flagged = link.parse_poll(body + struct.pack("<H", 400) + bytes([0]))
        self.assertEqual(flagged["new_command"], 400)
        self.assertEqual(flagged["rpm"], 12684)
        self.assertIsNone(flagged["si_target_rpm"])
        captured = link.parse_poll(body + struct.pack("<Hi", 400, 30000) + bytes([0]))
        self.assertEqual(captured["si_target_rpm"], 30000)
        self.assertEqual(captured["new_command"], 400)
        self.assertEqual(captured["rpm"], 12684)
        self.assertIsNone(captured["fall_target_rpm"])
        fall = struct.pack("<hhhhBB", 166, 13000, -9600, -4500, 0x0F, 1)
        logged = link.parse_poll(body + fall + bytes([0]))
        self.assertEqual(logged["rpm"], 12684)
        self.assertEqual(logged["fall_target_rpm"], 996)
        self.assertEqual(logged["fall_i_cmd_ma"], 13000)
        self.assertEqual(logged["fall_v_mv"], -9600)
        self.assertEqual(logged["fall_shunt_ma"], -4500)
        self.assertEqual(logged["fall_chart"], 1)
        self.assertEqual(logged["fall_brake"], 1)
        self.assertEqual(logged["fall_allow"], 1)
        self.assertEqual(logged["fall_on"], 1)
        self.assertEqual(logged["fall_hold"], 0)
        self.assertEqual(logged["fall_pulse"], 1)
        self.assertIsNone(logged["fall_speed_rpm"])
        full = struct.pack(
            "<hhhhBBhhhhhhhHHhhBBBB",
            166, 13000, -9600, -4500, 0x0F, 1,
            10000, 10000, 166, -2000, 5400, -9600, 5400,
            24000, 400, -100, 20,
            0x1A, 2, 5, 3,
        )
        self.assertEqual(len(full), 36)
        whole = link.parse_poll(body + full + bytes([0]))
        self.assertEqual(whole["fall_speed_rpm"], 60000)
        self.assertEqual(whole["fall_ref_rpm"], 60000)
        self.assertEqual(whole["fall_chart_target_rpm"], 996)
        self.assertEqual(whole["fall_chart_mv"], -2000)
        self.assertEqual(whole["fall_bemf_mv"], 5400)
        self.assertEqual(whole["fall_floor_mv"], -9600)
        self.assertEqual(whole["fall_ceil_mv"], 5400)
        self.assertEqual(whole["fall_vbus_mv"], 24000)
        self.assertEqual(whole["fall_duty"], 400)
        self.assertEqual(whole["fall_p_mv"], -100)
        self.assertEqual(whole["fall_i_out_mv"], 20)
        self.assertEqual(whole["fall_want_rev"], 0)
        self.assertEqual(whole["fall_at_short"], 1)
        self.assertEqual(whole["fall_sync"], 0)
        self.assertEqual(whole["fall_rise"], 1)
        self.assertEqual(whole["fall_pair"], 1)
        self.assertEqual(whole["fall_blank"], 2)
        self.assertEqual(whole["fall_hall"], 5)
        self.assertEqual(whole["fall_step"], 3)
        self.assertIsNone(whole["mcu_ms"])
        timed = link.parse_poll(body + bytes([6]) + full + struct.pack("<I", 123456) + bytes([0]))
        self.assertEqual(timed["mcu_ms"], 123456)
        self.assertEqual(timed["mc_state"], 6)
        self.assertEqual({k: v for k, v in timed.items() if k not in ("mcu_ms", "mc_state")},
                         {k: v for k, v in whole.items() if k not in ("mcu_ms", "mc_state")})
        self.assertEqual(link.fault_text(0x0020), "latched Speed feedback")
        self.assertEqual(link.fault_text(0), "none")


class _FakeEdgeBoard(link.BoardLink):
    """Answers user command 2 like firmware 1.134, or refuses it like an older image."""

    def __init__(self, has_log=True, slots=2):
        super().__init__()
        self.has_log = has_log
        self.slots = slots
        self.asked = []

    def _transact(self, payload):
        self.asked.append(payload)
        if payload[:2] != link.command_payload(link.EDGE):
            return bytes([0])
        if not self.has_log:
            return bytes([0x0D])
        cmd = payload[2]
        if cmd == link.EDGE_INFO:
            return (struct.pack("<BBHI7IHHBBBB", 1, 1, 134, 5000, 9, 0, 0, 0, 0, 170, 3, 2, 30000,
                                self.slots, 5, 64, 39)
                    + b"Dec 23 2026 15:44:05" + struct.pack("<H", 146) + bytes([0]))
        if cmd == link.EDGE_HEADER:
            return struct.pack("<IhhBB", 4000, 13333, 2912, 1, payload[3]) + bytes([0])
        if cmd == link.EDGE_ROWS:
            first, count = payload[4], payload[5]
            return b"".join(
                struct.pack("<IhhhhBBBB", 21250, 2912, 0, 0, 0, 5, 5, 5, 0x10 if first + i == 39 else 0)
                for i in range(count)) + bytes([0])
        return bytes([0])

    def drain(self, kind):
        found = []
        while not self.events.empty():
            name, payload = self.events.get()
            if name == kind:
                found.append(payload)
        return found


class EdgeLogTests(unittest.TestCase):
    def test_log_is_read_one_request_per_step(self):
        board = _FakeEdgeBoard()
        board._probe_edge()
        self.assertEqual(board.drain("board_info")[0]["firmware_version"], "1.134")
        board._handle_command(("edge_read",))
        for _step in range(40):
            before = len(board.asked)
            board._edge_step()
            self.assertLessEqual(len(board.asked) - before, 1)
        log = board.drain("edge_log")[0]
        self.assertEqual([len(slot["rows"]) for slot in log["slots"]], [64, 64])
        self.assertAlmostEqual(log["slots"][0]["rows"][0]["sector_rpm"], 80000, delta=1)
        lines = list(link.edge_csv_lines(log))
        self.assertEqual(len(lines), 129)
        self.assertEqual({line.count(",") for line in lines}, {lines[0].count(",")})
        self.assertIn(",0,0.00,", lines[40])

    def test_speed_command_goes_before_the_log(self):
        board = _FakeEdgeBoard()
        board._probe_edge()
        board._handle_command(("edge_read",))
        board.send(("speed", 1000))
        count = len(board.asked)
        board._edge_step()
        self.assertEqual(len(board.asked), count)

    def test_older_firmware_reports_no_log(self):
        board = _FakeEdgeBoard(has_log=False)
        board._probe_edge()
        self.assertEqual(board.drain("board_info"), [None])
        board._handle_command(("edge_read",))
        self.assertIn("error", board.drain("edge_log")[0])


class _FakeFaultBoard(_FakeEdgeBoard):
    """Answers user command 3 like firmware 1.140."""

    LAST = struct.pack("<IH4hHh4B", 9000, 0x0008, 13333, 13333, 993, -199, 22999, 41, 2, 5, 1, 6)

    def __init__(self, known=True, latched=0x0008, active=0):
        super().__init__()
        self.known = known
        self.latched = latched
        self.active = active

    def _transact(self, payload):
        if payload[:2] != link.command_payload(link.FAULT):
            return super()._transact(payload)
        self.asked.append(payload)
        if not self.known:
            return bytes([0x0D])
        if payload[2] == link.FAULT_CLEAR:
            self.latched = self.active
            return bytes([0])
        return (struct.pack("<BB8HI", 1, 7, self.latched, self.active, 1, 1, 18, 25, 34752, 32767, 2)
                + self.LAST + self.LAST + bytes([0]))


class FaultRecordTests(unittest.TestCase):
    def test_record_is_read_and_named(self):
        board = _FakeFaultBoard()
        board._probe_fault()
        record = board.drain("fault_record")[0]
        self.assertEqual(record["latched_names"], ["30 A trip"])
        self.assertEqual(record["active_names"], [])
        self.assertAlmostEqual(record["trip_a"], 30.0, delta=0.1)
        self.assertEqual(record["last"]["hall_rpm"], 79998)
        self.assertAlmostEqual(record["last"]["iq_a"], 5.0, delta=0.05)
        self.assertEqual(record["last"]["mode"], "Hall FOC")
        self.assertTrue(record["line_healthy"] and record["driver_ok"])
        self.assertEqual(link.fault_summary(record), "Fault logged: 30 A trip  (1 stop, back in 18 ms)")

    def test_clear_goes_to_both_commands(self):
        board = _FakeFaultBoard()
        board._probe_fault()
        board._handle_command(("fault",))
        self.assertIn(link.command_payload(link.FAULT_ACK), board.asked)
        self.assertEqual(board.latched, 0)
        board.drain("fault_record")
        board._poll_fault()
        self.assertEqual(link.fault_summary(board.drain("fault_record")[0]), "")

    def test_older_firmware_is_asked_once(self):
        board = _FakeFaultBoard(known=False)
        board._probe_fault()
        board._handle_command(("fault",))
        board._poll_fault()
        asked = [p for p in board.asked if p[:2] == link.command_payload(link.FAULT)]
        self.assertEqual(len(asked), 1)
        self.assertEqual(board.drain("fault_record"), [])


class MetricTests(unittest.TestCase):
    def test_copper_matches_the_bench_point(self):
        loss = metrics.copper_w(-0.16, -0.39)
        self.assertAlmostEqual(loss, 0.079965, places=5)

    def test_average_waits_for_300_ms(self):
        window = metrics.MovingAverage()
        window.add(0.0, 10.0)
        window.add(0.1, 20.0)
        self.assertFalse(window.ready(0.2))
        window.add(0.3, 30.0)
        self.assertTrue(window.ready(0.3))
        self.assertAlmostEqual(window.mean(), 20.0)

    def test_average_drops_samples_older_than_the_window(self):
        window = metrics.MovingAverage()
        window.add(0.0, 100.0)
        window.add(0.3, 0.0)
        window.add(0.45, 0.0)
        self.assertNotIn(100.0, [value for _t, value in window.samples])
        self.assertAlmostEqual(window.mean(), 0.0)

    def test_response_uses_the_raw_sample(self):
        step = metrics.StepResponse()
        step.arm(0.0, 0.0, 10000)
        step.sample(20.0, 9000)
        step.sample(40.0, 9000)
        self.assertIsNone(step.ms)
        step.sample(60.0, 9600)
        self.assertEqual(step.ms, 60.0)
        self.assertEqual(step.delta, 9600)

    def test_fall_uses_the_wider_band(self):
        step = metrics.StepResponse()
        step.arm(0.0, 10000.0, 0)
        step.sample(10.0, 1000)
        self.assertIsNone(step.ms)
        step.sample(20.0, 0)
        self.assertEqual(step.ms, 20.0)

    def test_performance_is_blank_until_300_ms(self):
        run = metrics.Performance()
        run.begin(0.0)
        run.add(_sample(0.1, power=-0.6, id_a=-0.16, iq_a=-0.39, rpm=12684, temp=38))
        self.assertIsNone(run.current(0.2))
        run.add(_sample(0.3, power=-0.6, id_a=-0.16, iq_a=-0.39, rpm=12684, temp=38))
        block = run.current(0.3)
        self.assertAlmostEqual(block["electrical_w"], 0.6, places=5)
        self.assertAlmostEqual(block["copper_w"], 0.079965, places=5)
        self.assertAlmostEqual(block["electromagnetic_w"], 0.6 - 0.079965, places=5)
        self.assertAlmostEqual(block["w_per_1000_rpm"], 0.6 / 12.684, places=4)

    def test_temperature_rise_uses_the_run_ends(self):
        run = metrics.Performance()
        run.begin(0.0)
        run.add(_sample(0.0, temp=38))
        run.add(_sample(0.3, temp=38))
        run.add(_sample(1.0, temp=41))
        run.add(_sample(1.3, temp=41))
        block = run.current(1.3)
        self.assertAlmostEqual(block["temperature_rise_c"], 3.0, places=5)


class _FakeBoard:
    def __init__(self):
        self.target = object()


class _FakeSession:
    def __init__(self, fail):
        self.fail = fail
        self.board = _FakeBoard()
        self.closed = False

    def open(self):
        if self.fail:
            raise RuntimeError("SWD fault")

    def close(self):
        self.closed = True


class SwdClockTests(unittest.TestCase):
    def test_labels(self):
        self.assertEqual(swd_mem.SWD_CLOCK_HZ, 4_600_000)
        self.assertEqual(swd_mem.format_swd_hz(4_600_000), "4.6 MHz")
        self.assertEqual(swd_mem.format_swd_hz(4_000_000), "4 MHz")
        self.assertEqual(swd_mem.format_swd_hz(1_800_000), "1.8 MHz")
        self.assertEqual(swd_mem.format_swd_hz(950_000), "950 kHz")

    def _patch(self, opens):
        from pyocd.core.helpers import ConnectHelper

        calls = []

        def fake(unique_id=None, options=None, blocking=False, **kwargs):
            calls.append(dict(options or {}))
            freq = (options or {}).get("frequency")
            fail = opens.get(freq, True)
            return _FakeSession(fail)

        orig = ConnectHelper.session_with_chosen_probe
        ConnectHelper.session_with_chosen_probe = staticmethod(fake)
        return calls, orig, ConnectHelper

    def test_requests_4_6mhz_and_stops(self):
        calls, orig, helper = self._patch({4_600_000: False})
        session = swd_mem.SwdSession()
        try:
            session.connect(target_label="STM32F405", unique_id="PROBE")
            self.assertEqual(session.swd_hz, 4_600_000)
            self.assertEqual(session.swd_clock_note, "")
            self.assertTrue(session.connected)
            self.assertEqual(calls[0]["frequency"], 4_600_000)
            self.assertEqual(calls[0]["target_override"], "cortex_m")
            self.assertEqual(len(calls), 1)
        finally:
            helper.session_with_chosen_probe = orig
            session.disconnect()
        self.assertIsNone(session.swd_hz)
        self.assertFalse(session.connected)

    def test_repeated_failures_drop_the_wire_to_1_8(self):
        session = swd_mem.SwdSession()
        calls = []

        class _Probe:
            def set_clock(self, hz):
                calls.append(hz)

        class _Session:
            probe = _Probe()

        session._session = _Session()
        session._swd_hz = swd_mem.SWD_CLOCK_HZ
        for _ in range(swd_mem.READ_FAIL_EASE - 1):
            session._record_read(False)
        self.assertEqual(calls, [])
        session._record_read(False)
        self.assertEqual(calls, [1_800_000])
        self.assertEqual(session.swd_hz, 1_800_000)
        self.assertIn("1.8 MHz", session.swd_clock_note)
        session._record_read(False)
        self.assertEqual(len(calls), 1)

    def test_steps_down_only_after_4_6mhz_open_fails(self):
        n_ids = len(targets.connect_ids(targets.by_label("STM32F405")))
        calls, orig, helper = self._patch({4_600_000: True, 1_800_000: False})
        session = swd_mem.SwdSession()
        try:
            session.connect(target_label="STM32F405")
            self.assertEqual(session.swd_hz, 1_800_000)
            self.assertEqual(session.swd_clock_note, "4.6 MHz open failed")
            freqs = [c["frequency"] for c in calls]
            self.assertEqual(freqs[:n_ids], [4_600_000] * n_ids)
            self.assertEqual(freqs[n_ids], 1_800_000)
            self.assertNotIn(950_000, freqs)
        finally:
            helper.session_with_chosen_probe = orig
            session.disconnect()

    def test_missing_probe_does_not_step_down(self):
        from pyocd.core.helpers import ConnectHelper

        calls = []

        def fake(unique_id=None, options=None, blocking=False, **kwargs):
            calls.append(dict(options or {}))
            return None

        orig = ConnectHelper.session_with_chosen_probe
        ConnectHelper.session_with_chosen_probe = staticmethod(fake)
        session = swd_mem.SwdSession()
        try:
            with self.assertRaises(swd_mem.SwdError):
                session.connect(target_label="STM32F405")
            self.assertEqual(len(calls), 1)
            self.assertEqual(calls[0]["frequency"], 4_600_000)
            self.assertFalse(session.connected)
        finally:
            ConnectHelper.session_with_chosen_probe = orig


class CoalesceTests(unittest.TestCase):
    def test_close_words_share_one_block_and_a_gap_stays_separate(self):
        def allow(_addr):
            return True

        packed, slices = swd_mem.coalesce_word_reads(
            [
                (0x2000B840, 4),
                (0x2000BD20, 2),
                (0x20000D78, 4),
                (0x20000D74, 4),
            ],
            allow,
        )
        self.assertEqual(
            packed,
            [
                (0x20000D74, 8),
                (0x2000B840, 4),
                (0x2000BD20, 2),
            ],
        )
        self.assertEqual(slices[0], (1, 0, 4))
        self.assertEqual(slices[1], (2, 0, 2))
        self.assertEqual(slices[2], (0, 4, 4))
        self.assertEqual(slices[3], (0, 0, 4))

    def test_same_word_stays_one_read32(self):
        packed, slices = swd_mem.coalesce_word_reads(
            [(0x20000000, 1), (0x20000001, 1)],
            lambda _addr: True,
        )
        self.assertEqual(packed, [(0x20000000, 4)])
        self.assertEqual(slices, [(0, 0, 1), (0, 1, 1)])

    def test_lone_symbol_keeps_its_own_width(self):
        packed, _slices = swd_mem.coalesce_word_reads(
            [(0x20000008, 1)],
            lambda _addr: True,
        )
        self.assertEqual(packed, [(0x20000008, 1)])

    def test_disallowed_span_stays_separate(self):
        packed, slices = swd_mem.coalesce_word_reads(
            [(0x20000000, 4), (0x20000004, 4)],
            lambda addr: addr == 0x20000000,
        )
        self.assertEqual(packed, [(0x20000000, 4), (0x20000004, 4)])
        self.assertEqual(slices, [(0, 0, 4), (1, 0, 4)])


class FlagRowTests(unittest.TestCase):
    def test_command_row_keeps_other_channels(self):
        import threading

        import studio_page

        page = studio_page.StudioPage.__new__(studio_page.StudioPage)
        page._time_lock = threading.Lock()
        page._rt_time_ref_is_var = False
        page.running = False
        page._tick_prev_raw = None
        page._t0_run = None
        flow = {"kind": "mcu", "display": "flow", "iid": "a", "last_raw": 1.5, "last_num": 1.5}
        step = {"kind": "mcu", "display": "step", "iid": "b", "last_raw": 100.0, "last_num": 100.0}
        page.watches = [flow, step]
        rows = studio_page.StudioPage._flag_rows(
            page, [(1.0, step, 2452.0)], {"b": step}, {}, False
        )
        self.assertEqual(len(rows), 1)
        _left_at, row = rows[0]
        self.assertEqual(row["flow"], 1.5)
        self.assertEqual(row["step"], 2452.0)
        self.assertEqual(step["last_raw"], 2452.0)


class _WordTarget:
    """Known little-endian words so a packed read can be sliced back."""

    def __init__(self):
        self.log = []

    def read32(self, addr):
        self.log.append(("r32", addr))
        if addr == 0x20000000:
            return 0x44332211
        if addr == 0x20000004:
            return 0x00000055
        return 0

    def read8(self, addr):
        self.log.append(("r8", addr))
        return 0xAB

    def read16(self, addr):
        self.log.append(("r16", addr))
        return 0

    def read_memory_block8(self, addr, size):
        self.log.append(("b8", addr, size))
        return [0] * size

    def read_memory_block32(self, addr, nwords):
        self.log.append(("b32", addr, nwords))
        words = []
        for i in range(nwords):
            at = addr + 4 * i
            if at == 0x20000000:
                words.append(0x44332211)
            elif at == 0x20000004:
                words.append(0x00000055)
            elif at == 0x20000008:
                words.append(0x000000AB)
            else:
                words.append(0)
        return words

    def write_memory_block8(self, addr, data):
        self.log.append(("w", addr))


class _GateTarget:
    """First read blocks so a command can arrive mid-record."""

    def __init__(self):
        self.log = []
        self.entered = threading.Event()
        self.release = threading.Event()

    def read32(self, addr):
        self.log.append(("r", addr))
        if addr == 0x20000000:
            self.entered.set()
            if not self.release.wait(2.0):
                raise TimeoutError("gate")
        return 1

    def read_memory_block32(self, addr, nwords):
        self.log.append(("b32", addr))
        if addr == 0x20000000:
            self.entered.set()
            if not self.release.wait(2.0):
                raise TimeoutError("gate")
        return [1] * nwords

    def write_memory_block8(self, addr, data):
        self.log.append(("w", addr))
        self.wrote_at = time.time()


class SwdTxnTests(unittest.TestCase):
    def test_manager_has_no_sleep(self):
        import pathlib

        text = pathlib.Path(swd_mem.__file__).read_text(encoding="utf-8")
        self.assertNotIn("time.sleep", text)
        native = pathlib.Path(swd_txn.__file__).resolve().parent / "native" / "swd_txn.c"
        c_text = native.read_text(encoding="utf-8")
        self.assertNotIn("Sleep(", c_text)
        self.assertTrue(swd_txn.dll_path().is_file())

    def test_command_write_cuts_in_before_the_next_read(self):
        from pyocd.core.helpers import ConnectHelper

        def fake(unique_id=None, options=None, blocking=False, **kwargs):
            return _FakeSession(False)

        orig = ConnectHelper.session_with_chosen_probe
        ConnectHelper.session_with_chosen_probe = staticmethod(fake)
        session = swd_mem.SwdSession()
        gate = _GateTarget()
        try:
            session.connect(target_label="STM32F405")
            session._target = gate
            holder = {}

            def run():
                try:
                    holder["data"] = session.read_many(
                        [(0x20000000, 4), (0x20000004, 4)]
                    )
                except Exception as exc:
                    holder["err"] = exc

            reader = threading.Thread(target=run)
            reader.start()
            self.assertTrue(gate.entered.wait(2.0))
            queued = {}

            def later_read():
                try:
                    session.read_memory(0x20000008, 4)
                    queued["ok"] = True
                except Exception as exc:
                    queued["err"] = exc

            extra = threading.Thread(target=later_read)
            extra.start()
            deadline = time.perf_counter() + 1.0
            while session.txn_stats()["queued_reads"] < 1:
                if time.perf_counter() > deadline:
                    self.fail("read did not queue behind the in-flight record")
            writer = threading.Thread(
                target=lambda: session.write_memory(0x20000010, b"\x01\x00\x00\x00")
            )
            writer.start()
            deadline = time.perf_counter() + 1.0
            while session.txn_stats()["queued_writes"] < 1:
                if time.perf_counter() > deadline:
                    self.fail("command write did not queue")
            t0 = time.perf_counter()
            gate.release.set()
            writer.join(2.0)
            cut_in_s = time.perf_counter() - t0
            reader.join(2.0)
            extra.join(2.0)
            self.assertNotIn("err", holder)
            self.assertNotIn("err", queued)
            kinds = [kind for kind, _addr in gate.log]
            self.assertEqual(kinds, ["b32", "w", "r"])
            self.assertLess(cut_in_s, 0.05)
            self.assertEqual(session.txn_stats()["writes"], 1)
            self.assertEqual(session.txn_stats()["reads"], 2)
        finally:
            gate.release.set()
            ConnectHelper.session_with_chosen_probe = orig
            session.disconnect()

    def test_posted_command_returns_before_the_probe_write(self):
        from pyocd.core.helpers import ConnectHelper

        def fake(unique_id=None, options=None, blocking=False, **kwargs):
            return _FakeSession(False)

        orig = ConnectHelper.session_with_chosen_probe
        ConnectHelper.session_with_chosen_probe = staticmethod(fake)
        session = swd_mem.SwdSession()
        gate = _GateTarget()
        try:
            session.connect(target_label="STM32F405")
            session._target = gate
            holder = {}

            def run():
                try:
                    holder["data"] = session.read_many([(0x20000000, 4), (0x20000004, 4)])
                except Exception as exc:
                    holder["err"] = exc

            reader = threading.Thread(target=run)
            reader.start()
            self.assertTrue(gate.entered.wait(2.0))
            t0 = time.perf_counter()
            session.post_command(0x20000010, b"\x02\x00\x00\x00")
            posted_s = time.perf_counter() - t0
            self.assertLess(posted_s, 0.05)
            self.assertEqual(session.take_command_leaves(), [])
            gate.release.set()
            reader.join(2.0)
            self.assertNotIn("err", holder)
            kinds = [kind for kind, _addr in gate.log]
            self.assertEqual(kinds, ["b32", "w"])
            self.assertEqual(session.txn_stats()["writes"], 1)
            leaves = session.take_command_leaves()
            self.assertEqual(len(leaves), 1)
            left_at, addr, payload = leaves[0]
            self.assertEqual(addr, 0x20000010)
            self.assertEqual(payload, b"\x02\x00\x00\x00")
            self.assertGreaterEqual(left_at, gate.wrote_at)
            self.assertLess(left_at - gate.wrote_at, 0.02)
        finally:
            gate.release.set()
            ConnectHelper.session_with_chosen_probe = orig
            session.disconnect()

    def test_step_posts_repeat_the_same_value(self):
        from pyocd.core.helpers import ConnectHelper

        class gate:
            def __init__(self):
                self.log = []
                self.entered = threading.Event()
                self.release = threading.Event()

            def read32(self, addr):
                if addr == 0x20000000:
                    self.entered.set()
                    if not self.release.wait(2.0):
                        raise TimeoutError("gate")
                return 1

            def write_memory_block8(self, addr, data):
                self.log.append(bytes(data))

        def fake(unique_id=None, options=None, blocking=False, **kwargs):
            return _FakeSession(False)

        orig = ConnectHelper.session_with_chosen_probe
        ConnectHelper.session_with_chosen_probe = staticmethod(fake)
        session = swd_mem.SwdSession()
        target = gate()
        try:
            session.connect(target_label="STM32F405")
            session._target = target
            holder = {}

            def run():
                try:
                    holder["data"] = session.read_many([(0x20000000, 4)])
                except Exception as exc:
                    holder["err"] = exc

            reader = threading.Thread(target=run)
            reader.start()
            self.assertTrue(target.entered.wait(2.0))
            # The same step is written again on the next cycle.
            for value in (1, 1, 2):
                session.post_command(0x20000010, value.to_bytes(4, "little"))
            target.release.set()
            reader.join(2.0)
            deadline = time.perf_counter() + 2.0
            while session.txn_stats()["writes"] < 3:
                if time.perf_counter() > deadline:
                    self.fail("expected 3 step writes, got %s" % session.txn_stats()["writes"])
                time.sleep(0.01)
            self.assertNotIn("err", holder)
            self.assertEqual(
                target.log,
                [value.to_bytes(4, "little") for value in (1, 1, 2)],
            )
        finally:
            target.release.set()
            ConnectHelper.session_with_chosen_probe = orig
            session.disconnect()

    def test_same_word_symbols_are_one_read32(self):
        from pyocd.core.helpers import ConnectHelper

        def fake(unique_id=None, options=None, blocking=False, **kwargs):
            return _FakeSession(False)

        orig = ConnectHelper.session_with_chosen_probe
        ConnectHelper.session_with_chosen_probe = staticmethod(fake)
        session = swd_mem.SwdSession()
        target = _WordTarget()
        try:
            session.connect(target_label="STM32F405")
            session._target = target
            blobs = session.read_many(
                [
                    (0x20000000, 1),
                    (0x20000001, 1),
                    (0x20000002, 2),
                    (0x20000004, 1),
                    (0x20000005, 1),
                    (0x20000008, 1),
                ]
            )
            self.assertEqual(blobs[0], b"\x11")
            self.assertEqual(blobs[1], b"\x22")
            self.assertEqual(blobs[2], b"\x33\x44")
            self.assertEqual(blobs[3], b"\x55")
            self.assertEqual(blobs[4], b"\x00")
            self.assertEqual(blobs[5], b"\xab")
            self.assertEqual(target.log, [("b32", 0x20000000, 3)])
            target.log.clear()
            session.read_many([(0x20000002, 1), (0x20000003, 2)])
            self.assertEqual(target.log, [("b32", 0x20000000, 2)])
        finally:
            ConnectHelper.session_with_chosen_probe = orig
            session.disconnect()

    def test_failed_read_is_one_try(self):
        from pyocd.core.helpers import ConnectHelper

        class _FailRead:
            def __init__(self):
                self.n = 0

            def read32(self, addr):
                self.n += 1
                raise OSError("swd")

        def fake(unique_id=None, options=None, blocking=False, **kwargs):
            return _FakeSession(False)

        orig = ConnectHelper.session_with_chosen_probe
        ConnectHelper.session_with_chosen_probe = staticmethod(fake)
        session = swd_mem.SwdSession()
        target = _FailRead()
        try:
            session.connect(target_label="STM32F405")
            session._target = target
            with self.assertRaises(swd_mem.SwdError):
                session.read_many([(0x20000000, 4)])
            self.assertEqual(target.n, 1)
            self.assertEqual(session.txn_stats()["read_fails"], 1)
            self.assertEqual(session.txn_stats()["reads"], 0)
        finally:
            ConnectHelper.session_with_chosen_probe = orig
            session.disconnect()


class UartTxTests(unittest.TestCase):
    def test_header_gap_is_two_ms_in_c(self):
        import uart_tx

        self.assertEqual(uart_tx.gap_us(), 2000)
        stamps = []

        def write(data):
            stamps.append((time.perf_counter(), data))

        t0 = time.perf_counter()
        uart_tx.write_parts(write, b"HDR!", b"PAYLOAD")
        elapsed = time.perf_counter() - t0
        self.assertEqual([item[1] for item in stamps], [b"HDR!", b"PAYLOAD"])
        gap = stamps[1][0] - stamps[0][0]
        self.assertGreaterEqual(gap, 0.0018)
        self.assertLess(gap, 0.0035)
        self.assertLess(elapsed, 0.004)
        import pathlib

        text = pathlib.Path(link.__file__).read_text(encoding="utf-8")
        self.assertNotIn("time.sleep(0.005)", text)


def _sample(t, power=-0.6, id_a=-0.16, iq_a=-0.39, rpm=12684, temp=38):
    return {"t": t, "power": power, "id": id_a, "iq": iq_a, "rpm": rpm, "temp": temp}


if __name__ == "__main__":
    unittest.main()
