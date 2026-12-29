"""The app window must not stand still while a log runs."""

import collections
import random
import time
import tkinter as tk
import unittest

import test_macawi  # first: it adds the app folders to the path
import studio_page


class WindowTests(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(str(exc))
        self.root.geometry("900x600")

    def tearDown(self):
        self.root.destroy()

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.root.update()
            time.sleep(0.002)

    def test_hidden_drive_link_graph_is_not_drawn(self):
        page = tk.Frame(self.root)
        page.pack(fill="both", expand=True)
        link = test_macawi.app.DriveLink(page, self.root)
        self.wait(0.3)
        drawn = []
        real = link._draw
        link._draw = lambda *size: (drawn.append(1), real(*size))

        def samples(count):
            for _n in range(count):
                link.time_ms += 20.0
                link._push_point(link.time_ms, 30000.0)
                link._refresh()
                self.wait(0.02)

        link.time_ms = 0.0
        samples(15)
        self.assertGreater(len(drawn), 4)
        page.pack_forget()
        self.wait(0.1)
        drawn.clear()
        samples(15)
        self.assertEqual(drawn, [])
        self.assertEqual(len(link.points), 30)
        # What came in meanwhile is there as soon as the page is back.
        page.pack(fill="both", expand=True)
        self.wait(0.2)
        self.assertGreater(len(drawn), 0)
        self.assertFalse(link.plot_dirty)
        self.assertAlmostEqual(link._geom[5], link.time_ms)

    def test_live_studio_graph_draws_the_same_picture(self):
        """The live view has its own short loop. It must give what the full loop gives."""
        frame = tk.Frame(self.root)
        frame.pack(fill="both", expand=True)
        canvas = tk.Canvas(frame, width=800, height=400)
        canvas.pack()
        graph = studio_page.StudioGraph.__new__(studio_page.StudioGraph)
        graph.canvas = canvas
        graph._last_paths, graph._data_x, graph._data_y, graph._geom = [], None, None, None
        graph._sync_scrollbars = lambda *a, **k: None
        self.root.update()
        rng = random.Random(1)
        now = 1000.0
        series = [
            (collections.deque((now - 30 + n * 0.02, rng.uniform(-5, 50)) for n in range(1500)), "#2563eb", "a"),
            (collections.deque((now - 4 + n * 0.02, 7.0) for n in range(200)), "#dc2626", "b"),
            (collections.deque(), "#16a34a", "empty"),
        ]
        for mode, scale in (("Time (ms)", 1e3), ("Time (us)", 1e6)):
            for lag in (0.0, 6.0):
                with self.subTest(mode=mode, lag=lag):
                    graph.draw(series, now, now - 30, mode, None, span_s=10.0, x_lag_s=lag)
                    want = []
                    for points, color, name in series:
                        want.append((
                            [((t - (now - 30)) * scale, y) for t, y in points if now - lag - 10.0 <= t <= now - lag],
                            color, name))
                    self.assertEqual(graph._last_paths, want)
                    every = [point for points, _c, _n in series for point in points]
                    self.assertEqual(graph._data_x, tuple(
                        (pick(t for t, _y in every) - (now - 30)) * scale for pick in (min, max)))
                    self.assertEqual(graph._data_y, tuple(pick(y for _t, y in every) for pick in (min, max)))

    def test_graph_rate_follows_time_and_not_the_set_rate(self):
        """Set to 2000 Hz with a real rate of 250 Hz, the graph got 6 points a second."""
        page = studio_page.StudioPage.__new__(studio_page.StudioPage)
        import queue
        import threading

        page._stop_evt = threading.Event()
        page._ui_q = queue.Queue()
        page._ui_next_t = 0.0
        page.running = True
        page.logger = None
        page._rt_continuous = False
        page._enqueue_flag_points = lambda *a: None
        reads = []

        def sample(t_now, update_series):
            time.sleep(0.004)
            reads.append(t_now)
            if t_now - reads[0] > 1.0:
                page._stop_evt.set()
            return {"v": 1.0}, None

        page._sample_all = sample
        page._capture_worker(2000)
        shown = [item for item in list(page._ui_q.queue) if item[0] == "sample"]
        self.assertGreater(len(reads), 100)
        self.assertGreater(len(shown), 25)
        self.assertLess(len(shown), 60)


if __name__ == "__main__":
    unittest.main()
