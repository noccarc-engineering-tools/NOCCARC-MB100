"""Python filters for Studio derived (analytics) variables.

Each filter takes a scalar sample and returns a processed scalar.
New filters can be added by registering a factory in FILTERS.
"""

from __future__ import annotations

import collections
import json
import math
import os
import re
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional


def _dry_mon() -> Dict[str, float]:
    """Missing monitor keys → 0.0 during validate/dry-run only."""
    return collections.defaultdict(float)


class FilterBase:
    name = "base"
    """Human label."""

    def reset(self):
        pass

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        raise NotImplementedError


class PassThrough(FilterBase):
    name = "passthrough"

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        return value


class MovingAverage(FilterBase):
    name = "moving_average"

    def __init__(self, window: int = 10):
        self.window = max(1, int(window))
        self._buf: List[float] = []

    def reset(self):
        self._buf.clear()

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        self._buf.append(value)
        if len(self._buf) > self.window:
            self._buf.pop(0)
        return sum(self._buf) / len(self._buf)


class LowPass(FilterBase):
    name = "low_pass"

    def __init__(self, alpha: float = 0.1):
        self.alpha = min(1.0, max(0.0, float(alpha)))
        self._y: Optional[float] = None

    def reset(self):
        self._y = None

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        if self._y is None:
            self._y = value
        else:
            self._y = self.alpha * value + (1.0 - self.alpha) * self._y
        return self._y


class HighPass(FilterBase):
    name = "high_pass"

    def __init__(self, alpha: float = 0.1):
        self.alpha = min(1.0, max(0.0, float(alpha)))
        self._prev_x: Optional[float] = None
        self._y = 0.0

    def reset(self):
        self._prev_x = None
        self._y = 0.0

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        if self._prev_x is None:
            self._prev_x = value
            self._y = 0.0
            return 0.0
        self._y = self.alpha * (self._y + value - self._prev_x)
        self._prev_x = value
        return self._y


class Kalman1D(FilterBase):
    name = "kalman"

    def __init__(self, q: float = 1e-3, r: float = 1e-2):
        self.q = float(q)
        self.r = float(r)
        self._x: Optional[float] = None
        self._p = 1.0

    def reset(self):
        self._x = None
        self._p = 1.0

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        if self._x is None:
            self._x = value
            self._p = 1.0
            return value
        # Predict
        self._p = self._p + self.q
        # Update
        k = self._p / (self._p + self.r)
        self._x = self._x + k * (value - self._x)
        self._p = (1.0 - k) * self._p
        return self._x


class RateOfChange(FilterBase):
    name = "rate"

    def __init__(self):
        self._prev: Optional[float] = None
        self._t: Optional[float] = None

    def reset(self):
        self._prev = None
        self._t = None

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        if self._prev is None or self._t is None or t <= self._t:
            self._prev = value
            self._t = t
            return 0.0
        dt = t - self._t
        out = (value - self._prev) / dt if dt > 1e-9 else 0.0
        self._prev = value
        self._t = t
        return out


class LinearRegressionSlope(FilterBase):
    """Slope of ordinary least-squares fit over a sliding window (units / second)."""

    name = "regression_slope"

    def __init__(self, window: int = 20):
        self.window = max(2, int(window))
        self._pts: List[tuple] = []

    def reset(self):
        self._pts.clear()

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        self._pts.append((t, value))
        if len(self._pts) > self.window:
            self._pts.pop(0)
        n = len(self._pts)
        if n < 2:
            return 0.0
        mean_t = sum(p[0] for p in self._pts) / n
        mean_y = sum(p[1] for p in self._pts) / n
        num = sum((p[0] - mean_t) * (p[1] - mean_y) for p in self._pts)
        den = sum((p[0] - mean_t) ** 2 for p in self._pts)
        if den < 1e-18:
            return 0.0
        return num / den


class ScaleOffset(FilterBase):
    name = "scale_offset"

    def __init__(self, scale: float = 1.0, offset: float = 0.0):
        self.scale = float(scale)
        self.offset = float(offset)

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        return value * self.scale + self.offset


class RpmCmdPulse(FilterBase):
    """Pulse high when rpm set-cmd (x) changes vs previous sample.

    Output = pulse_val for pulse_ms after each change, else 0.
    First sample does not pulse (establishes the baseline).
    """

    name = "rpm_cmd_pulse"

    def __init__(
        self,
        pulse_val: float = 400.0,
        pulse_ms: float = 50.0,
        eps: float = 1.0,
    ):
        self.pulse_val = float(pulse_val)
        self.pulse_ms = max(0.0, float(pulse_ms))
        self.eps = max(0.0, float(eps))
        self._prev: Optional[float] = None
        self._until: float = -1.0

    def reset(self):
        self._prev = None
        self._until = -1.0

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        x = float(value)
        if self._prev is None:
            self._prev = x
            return 0.0
        if abs(x - self._prev) >= self.eps:
            self._until = float(t) + self.pulse_ms / 1000.0
        self._prev = x
        if float(t) < self._until:
            return self.pulse_val
        return 0.0


# Allow free math / small Python bodies; block obvious escapes.
_BANNED_EXPR = ("import", "open", "exec", "eval", "__", "os.", "sys.", "lambda", "builtins", "subprocess")


def _safe_check(text: str) -> None:
    low = (text or "").lower()
    if any(b in low for b in _BANNED_EXPR):
        raise ValueError("unsafe Python blocked")
    if len(text or "") > 4000:
        raise ValueError("code too long (max 4000 chars)")


def _helpers() -> Dict[str, Any]:
    return {
        "abs": abs,
        "min": min,
        "max": max,
        "sin": math.sin,
        "cos": math.cos,
        "sqrt": math.sqrt,
        "exp": math.exp,
        "log": math.log,
        "pi": math.pi,
        "math": math,
        "time": time,
        "len": len,
        "sum": sum,
        "float": float,
        "int": int,
        "range": range,
        "list": list,
        "dict": dict,
    }


class CustomExpr(FilterBase):
    """Single-line / expression Python. Inputs x,y,t,dt → one float."""

    name = "custom"

    def __init__(self, expr: str = "x", **_kwargs):
        self.expr = (expr or "x").strip() or "x"
        self._y: Optional[float] = None
        self._t: Optional[float] = None
        _safe_check(self.expr)

    def reset(self):
        self._y = None
        self._t = None

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        dt = 0.0 if self._t is None else (t - self._t)
        y = 0.0 if self._y is None else self._y
        env = {
            "x": float(value),
            "y": float(y),
            "t": float(t),
            "dt": float(dt),
            "mon": dict(mon or {}),
        }
        env.update(_helpers())
        try:
            out = eval(self.expr, {"__builtins__": {}}, env)  # noqa: S307
            out_f = float(out)
            if math.isnan(out_f) or math.isinf(out_f):
                return y
            self._y = out_f
            self._t = t
            return self._y
        except Exception:
            self._t = t
            return y


class CustomPython(FilterBase):
    """Complete Python body with locals via state.

    Available names: x, y, t, dt, state, mon (dict of Watch display → float),
    helpers, and PARAMS as locals. Body must ``return`` a float.
    """

    name = "custom_python"

    def __init__(self, body: str = "return x", params: Optional[Dict[str, Any]] = None, **_kwargs):
        self.body = (body or "return x").strip() or "return x"
        self.params = dict(params or {})
        self._y: Optional[float] = None
        self._t: Optional[float] = None
        self.state: Dict[str, Any] = {}
        self._fn = None
        _safe_check(self.body)
        self._compile()

    def _compile(self):
        # Indent user body into a function so ``return`` works.
        indented = "\n".join("    " + ln if ln.strip() else "" for ln in self.body.splitlines())
        if "return" not in self.body:
            raise ValueError("complete CODE must include a return <float> line")
        local: Dict[str, Any] = {}
        glob = {"__builtins__": {}}
        glob.update(_helpers())
        # Inject params as defaults into function via closure in body preamble.
        preamble = "".join("    %s = %r\n" % (k, v) for k, v in self.params.items() if str(k).isidentifier())
        src = (
            "def __filter_update(x, y, t, dt, state, mon):\n"
            + preamble
            + indented
            + "\n"
        )
        try:
            exec(src, glob, local)  # noqa: S102 — gated by _safe_check
        except SyntaxError as exc:
            raise ValueError("Python syntax error: %s" % exc) from exc
        self._fn = local["__filter_update"]

    def reset(self):
        self._y = None
        self._t = None
        self.state = {}

    def update(self, value: float, t: float, mon: Optional[Dict[str, float]] = None) -> float:
        dt = 0.0 if self._t is None else (t - self._t)
        y = 0.0 if self._y is None else self._y
        mon_map = dict(mon or {})
        try:
            out = self._fn(float(value), float(y), float(t), float(dt), self.state, mon_map)
            out_f = float(out)
            if math.isnan(out_f) or math.isinf(out_f):
                return y
            self._y = out_f
            self._t = t
            return self._y
        except Exception:
            self._t = t
            return y


@dataclass
class FilterSpec:
    key: str
    label: str
    factory: Callable[..., FilterBase]
    defaults: Dict[str, Any] = field(default_factory=dict)
    editable: bool = False
    expr: str = ""
    builtin: bool = True


BUILTIN_FILTERS: Dict[str, FilterSpec] = {
    "passthrough": FilterSpec("passthrough", "Passthrough", PassThrough, {}),
    "moving_average": FilterSpec(
        "moving_average", "Moving average", MovingAverage, {"window": 10}
    ),
    "low_pass": FilterSpec("low_pass", "Low-pass (EMA)", LowPass, {"alpha": 0.1}),
    "high_pass": FilterSpec("high_pass", "High-pass", HighPass, {"alpha": 0.1}),
    "kalman": FilterSpec("kalman", "Kalman 1D", Kalman1D, {"q": 0.001, "r": 0.01}),
    "rate": FilterSpec("rate", "Rate of change", RateOfChange, {}),
    "regression_slope": FilterSpec(
        "regression_slope", "Regression slope", LinearRegressionSlope, {"window": 20}
    ),
    "scale_offset": FilterSpec(
        "scale_offset", "Scale + offset", ScaleOffset, {"scale": 1.0, "offset": 0.0}
    ),
    "rpm_cmd_pulse": FilterSpec(
        "rpm_cmd_pulse",
        "RPM cmd pulse",
        RpmCmdPulse,
        {"pulse_val": 400.0, "pulse_ms": 50.0, "eps": 1.0},
    ),
    "custom": FilterSpec(
        "custom",
        "Custom (Python)",
        CustomPython,
        {},
        editable=True,
        expr="return x",
        builtin=True,
    ),
}

# Runtime catalog = builtins + user filters loaded from JSON.
FILTERS: Dict[str, FilterSpec] = dict(BUILTIN_FILTERS)


def filter_labels() -> List[str]:
    return [spec.label for spec in FILTERS.values()]


def by_label(label: str) -> FilterSpec:
    text = (label or "").strip()
    for spec in FILTERS.values():
        if spec.label == text or spec.key == text:
            return spec
    return FILTERS["moving_average"]


def make_filter(label: str, params: Optional[Dict[str, Any]] = None) -> FilterBase:
    spec = by_label(label)
    args = dict(spec.defaults)
    if params:
        args.update(params)
    # Strip parser bookkeeping keys.
    clean = {
        k: v
        for k, v in args.items()
        if not str(k).startswith("_") and k not in ("expr", "code", "MODE")
    }
    if not spec.builtin or spec.key.startswith("user_"):
        code = args.get("code")
        if code:
            parts = split_code_sections(str(code))
            body = parts["body"] or "return x"
            if "return" not in body:
                body = body + "\nreturn x"
            return CustomPython(body=body, params=parts["params"] or clean)
        expr = str(args.get("expr", spec.expr or "x"))
        if "return" in expr or "\n" in expr or "state" in expr:
            body = expr if "return" in expr else ("return " + expr)
            return CustomPython(body=body, params=clean)
        return CustomExpr(expr=expr)
    if spec.key == "custom":
        return CustomPython(
            body=(
                "alpha = 0.1\n"
                "prev = state.get(\"y\", y)\n"
                "out = alpha * x + (1.0 - alpha) * prev\n"
                "state[\"y\"] = out\n"
                "return out\n"
            ),
            params=clean,
        )
    return spec.factory(**clean)


def _slug(name: str) -> str:
    base = re.sub(r"[^a-zA-Z0-9_]+", "_", name.strip()).strip("_").lower()
    return base or "user_filter"


def add_or_update_user_filter(
    label: str,
    expr: str,
    defaults: Optional[Dict[str, Any]] = None,
    code: Optional[str] = None,
) -> FilterSpec:
    key = "user_" + _slug(label)
    for existing in list(FILTERS.values()):
        if existing.label == label and existing.key.startswith("user_"):
            key = existing.key
            break
    defs = dict(defaults or {})
    if code:
        defs["code"] = code
    defs["expr"] = expr
    spec = FilterSpec(
        key=key,
        label=label.strip() or key,
        factory=CustomPython,
        defaults=defs,
        editable=True,
        expr=expr,
        builtin=False,
    )
    FILTERS[key] = spec
    return spec


def delete_user_filter(label: str) -> bool:
    spec = by_label(label)
    if spec.builtin or not spec.key.startswith("user_"):
        return False
    FILTERS.pop(spec.key, None)
    return True


def user_filters() -> List[FilterSpec]:
    return [s for s in FILTERS.values() if not s.builtin]


def load_user_filters(path: str) -> int:
    if not path or not os.path.isfile(path):
        return 0
    try:
        with open(path, encoding="utf-8") as handle:
            data = json.load(handle)
    except Exception:
        return 0
    # Drop previous user entries.
    for key in [k for k in FILTERS if k.startswith("user_")]:
        FILTERS.pop(key, None)
    count = 0
    for item in data if isinstance(data, list) else data.get("filters", []):
        label = str(item.get("label") or item.get("name") or "").strip()
        expr = str(item.get("expr") or "return x").strip()
        code = item.get("code") or (item.get("defaults") or {}).get("code")
        if not label:
            continue
        defaults = item.get("defaults") or {"expr": expr}
        if isinstance(defaults, dict):
            defaults = dict(defaults)
            defaults["expr"] = expr
            if code:
                defaults["code"] = code
        add_or_update_user_filter(label, expr, defaults, code=code)
        count += 1
    return count


def save_user_filters(path: str) -> None:
    payload = []
    for spec in user_filters():
        payload.append(
            {
                "key": spec.key,
                "label": spec.label,
                "expr": spec.expr or spec.defaults.get("expr", "return x"),
                "code": spec.defaults.get("code") or spec.expr,
                "defaults": spec.defaults,
            }
        )
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump({"filters": payload}, handle, indent=2)


def parse_params(text: str) -> Dict[str, Any]:
    """Parse 'window=20, alpha=0.2' or 'expr=0.9*y + 0.1*x'."""
    out: Dict[str, Any] = {}
    raw = (text or "").strip()
    if not raw:
        return out
    if raw.startswith("expr="):
        out["expr"] = raw[5:].strip()
        return out
    # Mixed: keep expr=... as the last key taking the remainder.
    if ", expr=" in raw:
        head, expr = raw.split(", expr=", 1)
        out["expr"] = expr.strip()
        raw = head
    for part in raw.split(","):
        part = part.strip()
        if not part or "=" not in part:
            continue
        key, value = part.split("=", 1)
        key = key.strip()
        value = value.strip()
        if key == "expr":
            out[key] = value
            continue
        try:
            out[key] = float(value)
        except ValueError:
            out[key] = value
    return out


_HEADER = (
    "# Language: Python only\n"
    "# MODE: builtin  → uses PARAMS with the built-in (fast)\n"
    "# MODE: custom   → runs the CODE block (edit CODE like a normal function body)\n"
    "# Inputs: x=sample, y=prev out, t=time(s), dt=Δt(s), state=dict for locals\n"
    "# Output: return <float>\n"
)


def _template(mode: str, params: str, code: str, title: str) -> str:
    return (
        _HEADER
        + "# Filter: %s\n" % title
        + "MODE: %s\n" % mode
        + "\n"
        + "# === PARAMS (Option A) — change numbers here for builtin ===\n"
        + params
        + "\n"
        + "# === CODE (complete) — inputs → locals → return ===\n"
        + code
        + "\n"
    )


# Full Python for each filter: PARAMS + complete CODE (I/O + locals).
FILTER_PYTHON: Dict[str, str] = {
    "passthrough": _template(
        "builtin",
        "# (no params)\n",
        "return x\n",
        "Passthrough",
    ),
    "moving_average": _template(
        "builtin",
        "window = 10\n",
        (
            "buf = state.setdefault(\"buf\", [])\n"
            "buf.append(x)\n"
            "if len(buf) > window:\n"
            "    buf.pop(0)\n"
            "return sum(buf) / len(buf)\n"
        ),
        "Moving average",
    ),
    "low_pass": _template(
        "builtin",
        "alpha = 0.1\n",
        (
            "prev = state.get(\"y\", y)\n"
            "out = alpha * x + (1.0 - alpha) * prev\n"
            "state[\"y\"] = out\n"
            "return out\n"
        ),
        "Low-pass (EMA)",
    ),
    "high_pass": _template(
        "builtin",
        "alpha = 0.1\n",
        (
            "prev_x = state.get(\"prev_x\", x)\n"
            "prev_y = state.get(\"y\", 0.0)\n"
            "out = alpha * (prev_y + x - prev_x)\n"
            "state[\"prev_x\"] = x\n"
            "state[\"y\"] = out\n"
            "return out\n"
        ),
        "High-pass",
    ),
    "kalman": _template(
        "builtin",
        "q = 0.001\n"
        "r = 0.01\n",
        (
            "est = state.get(\"x\", x)\n"
            "p = state.get(\"p\", 1.0)\n"
            "p = p + q\n"
            "k = p / (p + r)\n"
            "est = est + k * (x - est)\n"
            "p = (1.0 - k) * p\n"
            "state[\"x\"] = est\n"
            "state[\"p\"] = p\n"
            "return est\n"
        ),
        "Kalman 1D",
    ),
    "rate": _template(
        "builtin",
        "# (no params)\n",
        (
            "prev_x = state.get(\"prev_x\", x)\n"
            "prev_t = state.get(\"prev_t\", t)\n"
            "dtt = t - prev_t\n"
            "out = ((x - prev_x) / dtt) if dtt > 1e-9 else 0.0\n"
            "state[\"prev_x\"] = x\n"
            "state[\"prev_t\"] = t\n"
            "return out\n"
        ),
        "Rate of change",
    ),
    "regression_slope": _template(
        "builtin",
        "window = 20\n",
        (
            "pts = state.setdefault(\"pts\", [])\n"
            "pts.append((t, x))\n"
            "if len(pts) > window:\n"
            "    pts.pop(0)\n"
            "n = len(pts)\n"
            "if n < 2:\n"
            "    return 0.0\n"
            "mean_t = sum(p[0] for p in pts) / n\n"
            "mean_y = sum(p[1] for p in pts) / n\n"
            "num = sum((p[0] - mean_t) * (p[1] - mean_y) for p in pts)\n"
            "den = sum((p[0] - mean_t) ** 2 for p in pts)\n"
            "return (num / den) if den > 1e-18 else 0.0\n"
        ),
        "Regression slope",
    ),
    "scale_offset": _template(
        "builtin",
        "scale = 1.0\n"
        "offset = 0.0\n",
        "return scale * x + offset\n",
        "Scale + offset",
    ),
    "rpm_cmd_pulse": _template(
        "builtin",
        "pulse_val = 400.0\n"
        "pulse_ms = 50.0\n"
        "eps = 1.0\n",
        (
            "# x = Source (use dl.speed_cmd). Pulse high on each cmd change.\n"
            "prev = state.get(\"prev_x\")\n"
            "until = float(state.get(\"until\", -1.0))\n"
            "if prev is None:\n"
            "    state[\"prev_x\"] = x\n"
            "    return 0.0\n"
            "if abs(x - float(prev)) >= eps:\n"
            "    until = t + pulse_ms / 1000.0\n"
            "    state[\"until\"] = until\n"
            "state[\"prev_x\"] = x\n"
            "if t < until:\n"
            "    return pulse_val\n"
            "return 0.0\n"
        ),
        "RPM cmd pulse",
    ),
    "custom": _template(
        "custom",
        "# (optional params)\n",
        (
            "# Example EMA as complete custom code:\n"
            "alpha = 0.1\n"
            "prev = state.get(\"y\", y)\n"
            "out = alpha * x + (1.0 - alpha) * prev\n"
            "state[\"y\"] = out\n"
            "return out\n"
        ),
        "Custom (Python)",
    ),
}


def filter_code_text(label: str) -> str:
    """Full Python text shown in the Code editor for a filter."""
    spec = by_label(label)
    if not spec.builtin or spec.key.startswith("user_"):
        saved = spec.defaults.get("code") or spec.expr or "return x"
        if "MODE:" in str(saved) or "return" in str(saved):
            return str(saved) if str(saved).endswith("\n") else (str(saved) + "\n")
        return _template("custom", "# (optional)\n", "return %s\n" % saved, spec.label)
    text = FILTER_PYTHON.get(spec.key)
    if text:
        return text
    return _template("builtin", "# (no params)\n", "return x\n", spec.label)


def _strip_code_comments(text: str) -> str:
    lines = []
    for line in (text or "").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        lines.append(s)
    return "\n".join(lines).strip()


def _is_param_assignment_line(line: str) -> bool:
    """True for 'window=10', 'window = 10' (scalar RHS only)."""
    if "=" not in line:
        return False
    for part in line.split(","):
        part = part.strip()
        if not part or "=" not in part:
            return False
        key, val = part.split("=", 1)
        key = key.strip()
        val = val.strip()
        if not key.isidentifier() or key == "MODE":
            return False
        try:
            float(val)
        except ValueError:
            if val.lower() in ("true", "false"):
                continue
            return False
    return True


def split_code_sections(text: str) -> Dict[str, Any]:
    """Split Studio Code box into mode, params, and complete CODE body."""
    mode = "builtin"
    params: Dict[str, Any] = {}
    code_lines: List[str] = []
    section = "header"  # header | params | code
    for raw in (text or "").splitlines():
        line = raw.rstrip()
        stripped = line.strip()
        low = stripped.lower()
        if low.startswith("mode:"):
            val = stripped.split(":", 1)[1].strip().lower()
            mode = "custom" if val.startswith("custom") else "builtin"
            continue
        if stripped.startswith("# === PARAMS"):
            section = "params"
            continue
        if stripped.startswith("# === CODE"):
            section = "code"
            continue
        if section == "params":
            if stripped.startswith("#") or not stripped:
                continue
            if _is_param_assignment_line(stripped):
                params.update(
                    parse_params(
                        stripped.replace(" = ", "=").replace("= ", "=").replace(" =", "=")
                    )
                )
            continue
        if section == "code":
            # Keep code lines including blanks for indentation; drop pure comments later at compile if needed
            if stripped.startswith("#"):
                continue
            code_lines.append(line)
            continue
        # header / unmarked: treat assignment as params, return/body as code
        if stripped.startswith("#") or not stripped:
            continue
        if low.startswith("mode:"):
            continue
        if _is_param_assignment_line(stripped):
            params.update(
                parse_params(stripped.replace(" = ", "=").replace("= ", "=").replace(" =", "="))
            )
        else:
            code_lines.append(line)
    body = "\n".join(code_lines).rstrip()
    return {"mode": mode, "params": params, "body": body, "code": body}


def parse_code_box(text: str) -> Dict[str, Any]:
    """Parse Analytics Code box (MODE / PARAMS / CODE)."""
    parts = split_code_sections(text)
    out: Dict[str, Any] = dict(parts["params"])
    out["_mode"] = parts["mode"]
    out["_body"] = parts["body"]
    # Legacy: single free expr with no sections
    if not parts["body"] and not parts["params"]:
        body = _strip_code_comments(text)
        if body.startswith("expr="):
            out["expr"] = body[5:].strip()
        elif body:
            if "return" in body or "\n" in body or "state" in body:
                out["_mode"] = "custom"
                out["_body"] = body if body.lstrip().startswith("return") or "return" in body else ("return " + body)
            else:
                out["expr"] = body
    return out


def dry_run_filter(filt: FilterBase, samples: Optional[List[tuple]] = None) -> None:
    """Run a few samples; raise ValueError if the filter is unstable."""
    pts = samples or [(0.0, 0.0), (1.0, 0.01), (-0.5, 0.02), (2.0, 0.03)]
    filt.reset()
    mon = _dry_mon()
    for x, t in pts:
        try:
            y = filt.update(float(x), float(t), mon=mon)
        except Exception as exc:
            raise ValueError("filter crashed on sample: %s" % exc) from exc
        if not isinstance(y, (int, float)):
            raise ValueError("filter must return a number")
        if math.isnan(float(y)) or math.isinf(float(y)):
            raise ValueError("filter returned NaN/Inf (check divide-by-zero)")
    filt.reset()


_MON_NAME_RE = re.compile(
    r"""mon\s*\.\s*get\s*\(\s*['\"]([^'\"]+)['\"]"""
    r"""|mon\s*\[\s*['\"]([^'\"]+)['\"]\s*\]""",
    re.IGNORECASE,
)


def extract_mon_names(code_text: str) -> List[str]:
    """Watch display names referenced via mon.get('…') or mon['…'] in script CODE."""
    found: List[str] = []
    seen = set()
    for m in _MON_NAME_RE.finditer(code_text or ""):
        name = (m.group(1) or m.group(2) or "").strip()
        if name and name not in seen:
            seen.add(name)
            found.append(name)
    return found


def validate_and_make_filter(label: str, code_text: str) -> FilterBase:
    """Build a filter from the Code box; validate before use (stability gate)."""
    spec = by_label(label)
    parts = split_code_sections(code_text)
    mode = parts["mode"]
    params = dict(parts["params"])
    body = parts["body"].strip()

    # Custom catalog entries / Custom (Python) always run the CODE box body.
    if (
        not spec.builtin
        or spec.key.startswith("user_")
        or spec.key == "custom"
    ):
        mode = "custom"
    # CODE with return/state but no MODE line → still custom (common paste case).
    if mode != "custom" and body and ("return" in body or "state" in body):
        mode = "custom"

    if mode == "custom":
        if not body:
            # Fall back to single-line expr if present in legacy parse
            legacy = parse_code_box(code_text)
            if legacy.get("expr"):
                filt = CustomExpr(expr=str(legacy["expr"]))
                dry_run_filter(filt)
                return filt
            raise ValueError("MODE: custom needs a CODE block with return <float>")
        # Ensure return
        if "return" not in body:
            body = body + "\nreturn x"
        try:
            filt = CustomPython(body=body, params=params)
        except Exception as exc:
            raise ValueError("cannot build custom Python: %s" % exc) from exc
        dry_run_filter(filt)
        return filt

    # MODE: builtin — Option A params only
    try:
        filt = make_filter(label, params)
    except Exception as exc:
        raise ValueError("cannot build filter: %s" % exc) from exc
    dry_run_filter(filt)
    return filt


def safe_name(base: str, filter_key: str, existing: set) -> str:
    root = "%s__%s" % (base, filter_key)
    root = "".join(ch if (ch.isalnum() or ch == "_") else "_" for ch in root)
    if root not in existing:
        return root
    i = 2
    while ("%s_%d" % (root, i)) in existing:
        i += 1
    return "%s_%d" % (root, i)


# ---------------------------------------------------------------------------
# Write automation generators (time → float for MCU writes)
# ---------------------------------------------------------------------------

WRITE_GEN_GUIDE = (
    "Write script: t/dt follow Studio Time ref (PC or Variable/SysTick seconds), "
    "state=dict, params, mon=Watch values (mon.get(\"dl.rpm\", 0)), math + time. "
    "Must return float. Templates: air_ramp / sine / square / ramp / hold / air_rpm / custom."
)

DEFAULT_WRITE_TEMPLATE = "air_ramp"

WRITE_GEN_TEMPLATES: Dict[str, str] = {
    "air_ramp": (
        "# Write script: air-line open-loop → step command\n"
        "# Reference PWM 0..4056 maps onto 100..16000 in the same proportion.\n"
        "# command = 100 + pwm * (16000 - 100) / 4056\n"
        "# Off / idle / done hold 100.\n"
        "# Timing: step 3 s off / 3 s on ×13, then stairs.\n"
        "# === PARAMS ===\n"
        "out_min = 100.0\n"
        "out_max = 16000.0\n"
        "pwm_full = 4056.0\n"
        "step_off_ms = 3000.0\n"
        "step_on_ms = 3000.0\n"
        "stair_zero_ms = 2000.0\n"
        "repeat = 0.0\n"
        "\n"
        "# === CODE ===\n"
        "lv = [300,600,900,1200,1500,1800,2100,2400,2700,3000,3300,3600,3900]\n"
        "sh = [1000,500,300,200,100,50,25,12,6,2,1]\n"
        "n = len(lv)\n"
        "base = float(state.get(\"t_base\", 0.0))\n"
        "ms = int((t - base) * 1000.0)\n"
        "span = out_max - out_min\n"
        "off = out_min\n"
        "if state.get(\"done\", 0) and repeat == 0.0:\n"
        "    return off\n"
        "out = off\n"
        "seg = (step_off_ms + step_on_ms) * n\n"
        "if ms < seg:\n"
        "    period = int(step_off_ms + step_on_ms)\n"
        "    idx = int(ms / period)\n"
        "    if idx >= n:\n"
        "        idx = n - 1\n"
        "    if (ms % period) >= int(step_off_ms):\n"
        "        p = float(lv[idx])\n"
        "        out = out_min + (p / pwm_full) * span\n"
        "else:\n"
        "    rem = ms - int(seg)\n"
        "    found = 0\n"
        "    for i in range(len(sh)):\n"
        "        hold = int(sh[i])\n"
        "        seglen = int(stair_zero_ms) + hold * n\n"
        "        if rem < seglen:\n"
        "            found = 1\n"
        "            if rem >= int(stair_zero_ms):\n"
        "                idx = int((rem - int(stair_zero_ms)) / hold)\n"
        "                if idx >= n:\n"
        "                    idx = n - 1\n"
        "                p = float(lv[idx])\n"
        "                out = out_min + (p / pwm_full) * span\n"
        "            break\n"
        "        rem -= seglen\n"
        "    if found == 0:\n"
        "        if repeat != 0.0:\n"
        "            state[\"t_base\"] = t\n"
        "            state[\"done\"] = 0\n"
        "            return off\n"
        "        state[\"done\"] = 1\n"
        "        return off\n"
        "if out < out_min:\n"
        "    out = out_min\n"
        "if out > out_max:\n"
        "    out = out_max\n"
        "return out\n"
    ),
    "sine": (
        "# Write script: sine\n"
        "# === PARAMS ===\n"
        "freq_hz = 1.0\n"
        "amp = 1.0\n"
        "offset = 0.0\n"
        "\n"
        "# === CODE ===\n"
        "return amp * sin(2 * pi * freq_hz * t) + offset\n"
    ),
    "square": (
        "# Write script: square\n"
        "# === PARAMS ===\n"
        "freq_hz = 1.0\n"
        "amp = 1.0\n"
        "offset = 0.0\n"
        "\n"
        "# === CODE ===\n"
        "phase = (t * freq_hz) % 1.0\n"
        "return (amp if phase < 0.5 else -amp) + offset\n"
    ),
    "ramp": (
        "# Write script: ramp\n"
        "# === PARAMS ===\n"
        "rate = 1.0\n"
        "start = 0.0\n"
        "\n"
        "# === CODE ===\n"
        "return start + rate * t\n"
    ),
    "hold": (
        "# Write script: hold\n"
        "# === PARAMS ===\n"
        "value = 0.0\n"
        "\n"
        "# === CODE ===\n"
        "return value\n"
    ),
    "air_rpm": (
        "# Write script: air-line open-loop → dl.speed_cmd (rpm)\n"
        "# PWM ladder 300..3900 mapped to rpm_min..rpm_max.\n"
        "# NEVER command below rpm_min (1000): off / idle / done also hold rpm_min.\n"
        "# Timing from firmware test: step 3s off/on ×13, then stairs.\n"
        "# t follows Studio Time ref (Variable ms ticks → seconds).\n"
        "# Script Hz 50 is enough (UART capped ~25 Hz). Target: dl.speed_cmd.\n"
        "# === PARAMS ===\n"
        "rpm_min = 1000.0\n"
        "rpm_max = 80000.0\n"
        "step_off_ms = 3000.0\n"
        "step_on_ms = 3000.0\n"
        "stair_zero_ms = 2000.0\n"
        "repeat = 0.0\n"
        "\n"
        "# === CODE ===\n"
        "lv = [300,600,900,1200,1500,1800,2100,2400,2700,3000,3300,3600,3900]\n"
        "sh = [1000,500,300,200,100,50,25,12,6,2,1]\n"
        "n = len(lv)\n"
        "base = float(state.get(\"t_base\", 0.0))\n"
        "ms = int((t - base) * 1000.0)\n"
        "if state.get(\"done\", 0) and repeat == 0.0:\n"
        "    return rpm_min\n"
        "out = rpm_min\n"
        "seg = (step_off_ms + step_on_ms) * n\n"
        "if ms < seg:\n"
        "    period = int(step_off_ms + step_on_ms)\n"
        "    idx = int(ms / period)\n"
        "    if idx >= n:\n"
        "        idx = n - 1\n"
        "    if (ms % period) >= int(step_off_ms):\n"
        "        p = float(lv[idx])\n"
        "        out = rpm_min + (p - 300.0) / 3600.0 * (rpm_max - rpm_min)\n"
        "else:\n"
        "    rem = ms - int(seg)\n"
        "    found = 0\n"
        "    for i in range(len(sh)):\n"
        "        hold = int(sh[i])\n"
        "        seglen = int(stair_zero_ms) + hold * n\n"
        "        if rem < seglen:\n"
        "            found = 1\n"
        "            if rem >= int(stair_zero_ms):\n"
        "                idx = int((rem - int(stair_zero_ms)) / hold)\n"
        "                if idx >= n:\n"
        "                    idx = n - 1\n"
        "                p = float(lv[idx])\n"
        "                out = rpm_min + (p - 300.0) / 3600.0 * (rpm_max - rpm_min)\n"
        "            break\n"
        "        rem -= seglen\n"
        "    if found == 0:\n"
        "        if repeat != 0.0:\n"
        "            state[\"t_base\"] = t\n"
        "            state[\"done\"] = 0\n"
        "            return rpm_min\n"
        "        state[\"done\"] = 1\n"
        "        return rpm_min\n"
        "out = max(out, rpm_min)\n"
        "out = min(out, rpm_max)\n"
        "return out\n"
    ),
    "custom": (
        "# Write script: custom — edit CODE; t/dt = Time ref seconds\n"
        "# Inputs: t, dt, state, params, mon (mon.get(\"dl.rpm\", 0))\n"
        "# === PARAMS ===\n"
        "value = 0.0\n"
        "\n"
        "# === CODE ===\n"
        "return value\n"
    ),
}


class WriteGenerator:
    """Sandboxed Python body: (t, dt, state, params, mon) → float for write."""

    def __init__(self, body: str, params: Optional[Dict[str, float]] = None):
        self.body = (body or "").strip()
        if not self.body:
            raise ValueError("empty generator body")
        _safe_check(self.body)
        self.params = dict(params or {})
        self.state: Dict[str, Any] = {}
        self._t0: Optional[float] = None
        self._t_prev: Optional[float] = None
        self._y: float = 0.0
        self._fn = None
        self._compile()

    def _compile(self) -> None:
        if "return" not in self.body:
            raise ValueError("write script must include return <float>")
        indented = "\n".join(
            "    " + ln if ln.strip() else "" for ln in self.body.splitlines()
        )
        preamble = "".join(
            "    %s = %r\n" % (k, v)
            for k, v in self.params.items()
            if str(k).isidentifier()
        )
        src = "def _gen(t, dt, state, params, mon):\n" + preamble + indented + "\n"
        loc: Dict[str, Any] = {}
        glob: Dict[str, Any] = {"__builtins__": {}}
        glob.update(_helpers())
        try:
            exec(src, glob, loc)  # noqa: S102 — gated by _safe_check
        except SyntaxError as exc:
            raise ValueError("Python syntax error: %s" % exc) from exc
        self._fn = loc["_gen"]

    def reset(self) -> None:
        self.state.clear()
        self._t0 = None
        self._t_prev = None
        self._y = 0.0

    def tick(self, t_abs: float, mon: Optional[Dict[str, float]] = None) -> float:
        """Advance with absolute wall time; returns float to write."""
        if self._t0 is None:
            self._t0 = t_abs
        t = float(t_abs - self._t0)
        dt = 0.0 if self._t_prev is None else float(t_abs - self._t_prev)
        self._t_prev = t_abs
        mon_map = dict(mon or {})
        try:
            out = self._fn(t, dt, self.state, self.params, mon_map)
            out_f = float(out)
            if math.isnan(out_f) or math.isinf(out_f):
                return self._y
            self._y = out_f
            return out_f
        except Exception:
            return self._y


def parse_write_gen_code(text: str) -> Dict[str, Any]:
    """Parse # PARAMS / # CODE blocks (same layout as filter editor)."""
    return split_code_sections(text)


def build_write_generator(code_text: str) -> WriteGenerator:
    """Build + dry-run a WriteGenerator from editor text."""
    parts = parse_write_gen_code(code_text)
    body = (parts.get("body") or "").strip()
    params = dict(parts.get("params") or {})
    if not body:
        # Treat whole text as body if no # CODE section
        raw = (code_text or "").strip()
        if raw.startswith("#"):
            raise ValueError("CODE block empty — add return <float>")
        body = raw
        if not body:
            raise ValueError("empty write script")
        if "return" not in body:
            body = body + "\nreturn 0.0"
    gen = WriteGenerator(body=body, params=params)
    dry_run_write_generator(gen)
    return gen


def dry_run_write_generator(gen: WriteGenerator, steps: int = 3) -> None:
    gen.reset()
    t0 = 0.0
    mon = _dry_mon()
    for i in range(steps):
        y = gen.tick(t0 + i * 0.02, mon=mon)
        if not isinstance(y, (int, float)) or math.isnan(float(y)) or math.isinf(float(y)):
            raise ValueError("generator returned non-finite value")
    gen.reset()


def write_gen_template(name: str) -> str:
    key = (name or DEFAULT_WRITE_TEMPLATE).strip().lower()
    return WRITE_GEN_TEMPLATES.get(key, WRITE_GEN_TEMPLATES[DEFAULT_WRITE_TEMPLATE])
