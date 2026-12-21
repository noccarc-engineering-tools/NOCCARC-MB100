"""Monitor averages and the raw step response.

Monitoring numbers are the mean of the last 300 ms. Response time, the
10-90 rise, overshoot, and settle use the raw rpm samples only.
"""

from collections import deque

WINDOW_S = 0.3
RS_OHM = 0.30
COPPER_FACTOR = 1.5
HORIZON_MS = 8000.0


def copper_w(id_a, iq_a):
    """Copper loss in watts. Id and Iq are peak phase amperes, Rs is ohms per phase."""
    return COPPER_FACTOR * RS_OHM * (id_a * id_a + iq_a * iq_a)


def response_hit(cmd, rpm, falling=False):
    """Rise is inside 5 percent. A fall is inside 15 percent."""
    band = 0.15 if falling else 0.05
    return abs(rpm - cmd) <= abs(cmd) * band


class MovingAverage:
    """Mean of samples that fall inside the last `window_s` seconds.

    The mean is withheld until `window_s` has passed since the first sample.
    """

    def __init__(self, window_s=WINDOW_S):
        self.window_s = window_s
        self.samples = deque()
        self.t0 = None

    def add(self, t, value):
        if self.t0 is None:
            self.t0 = t
        self.samples.append((t, value))
        cutoff = t - self.window_s
        while self.samples and self.samples[0][0] < cutoff:
            self.samples.popleft()

    def ready(self, t):
        return self.t0 is not None and (t - self.t0) >= self.window_s and len(self.samples) > 0

    def mean(self):
        if not self.samples:
            return None
        return sum(value for _t, value in self.samples) / float(len(self.samples))


def characterize(points, t0, cmd, rpm0, t_end=None, horizon_ms=HORIZON_MS):
    """10-90 rise, overshoot, and settling from timestamped raw samples."""
    if t0 is None or cmd is None or rpm0 is None:
        return {"status": "Insufficient Data"}
    end = t0 + horizon_ms
    if t_end is not None:
        end = min(end, t_end)
    series = [point for point in points if t0 <= point[0] <= end]
    if len(series) < 2:
        return {"status": "Insufficient Data"}
    span = cmd - rpm0
    if abs(span) < 1.0:
        return {"status": "Insufficient Data"}
    rising = span > 0

    def crossed(level):
        prev_t, prev_y = series[0]
        for t_ms, rpm in series[1:]:
            if rising and prev_y < level <= rpm:
                frac = 0.0 if rpm == prev_y else (level - prev_y) / float(rpm - prev_y)
                return prev_t + (t_ms - prev_t) * frac
            if (not rising) and prev_y > level >= rpm:
                frac = 0.0 if rpm == prev_y else (prev_y - level) / float(prev_y - rpm)
                return prev_t + (t_ms - prev_t) * frac
            prev_t, prev_y = t_ms, rpm
        return None

    t10 = crossed(rpm0 + 0.10 * span)
    t90 = crossed(rpm0 + 0.90 * span)
    rise = None if t10 is None or t90 is None else t90 - t10
    rpms = [rpm for _t, rpm in series]
    peak = max(rpms) if rising else min(rpms)
    over = ((peak - cmd) if rising else (cmd - peak)) / abs(span) * 100.0
    if over < 0.0:
        over = 0.0
    band = max(abs(span) * 0.05, 1.0)
    last_out = -1
    for index, (_t_ms, rpm) in enumerate(series):
        if abs(rpm - cmd) > band:
            last_out = index
    settle = None
    if last_out + 1 < len(series):
        settle = series[last_out + 1][0] - t0
    final = series[-1][1]
    return {
        "status": "ok",
        "rise_10_90_ms": rise,
        "overshoot_pct": over,
        "settling_ms": settle,
        "final_rpm": final,
        "steady_error_rpm": final - cmd,
        "samples": len(series),
    }


class StepResponse:
    """Times a speed command from raw rpm. The averaged rpm is never passed in."""

    def __init__(self):
        self.waiting = False
        self.t0 = None
        self.rpm0 = None
        self.cmd = None
        self.ms = None
        self.delta = None
        self.points = []

    def arm(self, t_ms, rpm_now, cmd):
        self.waiting = True
        self.cmd = cmd
        self.ms = None
        self.delta = None
        self.points = []
        if rpm_now is None:
            self.t0 = None
            self.rpm0 = None
        else:
            self.t0 = t_ms
            self.rpm0 = rpm_now
            self.points.append((t_ms, rpm_now))

    def sample(self, t_ms, rpm):
        if not self.waiting or self.cmd is None:
            return
        if self.t0 is None:
            self.t0 = t_ms
            self.rpm0 = rpm
            self.points.append((t_ms, rpm))
            return
        if t_ms < self.t0:
            return
        self.points.append((t_ms, rpm))
        falling = self.cmd < self.rpm0
        if response_hit(self.cmd, rpm, falling):
            self.ms = t_ms - self.t0
            self.delta = rpm - self.rpm0
            self.waiting = False

    def metrics(self):
        t_end = None if self.waiting or self.ms is None or self.t0 is None else self.t0 + self.ms
        return characterize(self.points, self.t0, self.cmd, self.rpm0, t_end)


def _mean(values):
    if not values:
        return None
    return sum(values) / float(len(values))


class Performance:
    """300 ms performance figures for a marked run, from raw samples."""

    def __init__(self, window_s=WINDOW_S):
        self.window_s = window_s
        self.t0 = None
        self.t1 = None
        self.head = []
        self.tail = deque()
        self.frozen = None

    def begin(self, t):
        self.t0 = t
        self.t1 = None
        self.head = []
        self.tail.clear()
        self.frozen = None

    def end(self, t):
        if self.t0 is None:
            return
        self.t1 = t
        self.frozen = self._compute(t)

    @property
    def active(self):
        return self.t0 is not None and self.t1 is None

    def add(self, sample):
        if not self.active:
            return
        t = sample["t"]
        if t - self.t0 <= self.window_s:
            self.head.append(sample)
        self.tail.append(sample)
        cutoff = t - self.window_s
        while self.tail and self.tail[0]["t"] < cutoff:
            self.tail.popleft()

    def current(self, t):
        if self.frozen is not None and not self.active:
            return self.frozen
        if not self.active:
            return None
        return self._compute(t)

    def _compute(self, t):
        if self.t0 is None or (t - self.t0) < self.window_s or not self.tail:
            return None
        electrical = []
        copper = []
        per_krpm = []
        temps = []
        for sample in self.tail:
            power = abs(sample["power"])
            loss = copper_w(sample["id"], sample["iq"])
            electrical.append(power)
            copper.append(loss)
            temps.append(sample["temp"])
            rpm = abs(sample["rpm"])
            if rpm >= 1.0:
                per_krpm.append(power / (rpm / 1000.0))
        e_mean = _mean(electrical)
        c_mean = _mean(copper)
        head_temps = [sample["temp"] for sample in self.head]
        rise = None
        if head_temps and t >= self.t0 + self.window_s:
            tail_temp = _mean(temps)
            if tail_temp is not None:
                rise = tail_temp - _mean(head_temps)
        return {
            "electrical_w": e_mean,
            "copper_w": c_mean,
            "electromagnetic_w": None if e_mean is None or c_mean is None else e_mean - c_mean,
            "w_per_1000_rpm": _mean(per_krpm),
            "temperature_c": _mean(temps),
            "temperature_rise_c": rise,
        }
