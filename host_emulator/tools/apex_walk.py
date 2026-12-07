"""Keyword library for conformance-walk profiles.

A profile does `from apex_walk import *` and defines `def walk():` from these
keywords. They act on the link and model bound by the runner while walk() executes.
"""

from __future__ import annotations

import builtins
import operator
import time
from dataclasses import dataclass, field
from enum import Enum, IntEnum
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

import apex_codec as _codec
import apex_model as _m

__all__ = [
    "host", "device", "Stage", "FlightState", "DeviceState", "Precond", "Lifecycle",
    "Command", "AckResult", "HostCond", "TrigCat", "FaultBit", "Iface", "Level",
    "FAULT_RESERVED_MASK", "FAULT_LATCHED_MASK",
    "REQUIRED", "RECOMMENDED",
    "set", "sleep", "wait_until", "wait_for_device", "expect", "log",
    "enable", "disable", "trigger", "start_precondition", "send", "value", "fail",
    "reenumerate", "display_info", "name_request",
    "check", "check_until", "now", "frames", "frame_count", "stats", "Stats", "CheckResult",
    "WalkError", "WalkFailed", "WalkAborted",
]


# ---------------------------------------------------------------------------
# Exceptions and enums
# ---------------------------------------------------------------------------

class WalkError(Exception):
    """Profile or usage mistake."""


class WalkFailed(WalkError):
    """A wait timed out or an expect() did not hold."""


class WalkAborted(WalkError):
    """The runner asked the walk to stop."""


class Stage(str, Enum):
    STANDBY = "standby"
    GND = "gnd"
    THROTTLE = "throttle"
    FLYING = "flying"


class FlightState(IntEnum):  # Core §3.2.5 wire values
    UNKNOWN = 0
    STANDBY = 1
    PROPS_ON_GND = 2
    PROPS_ON_FLYING = 3
    FAULT = 255
    GND = 2      # alias
    FLYING = 3   # alias


class DeviceState(IntEnum):  # Activation §3
    STANDBY = 1
    VALIDATING = 2
    READY = 3
    ENABLING = 4
    ENABLED = 5
    DISABLING = 6
    EXECUTING = 7
    EXHAUSTED = 8
    FAULT = 255


class Precond(IntEnum):  # Activation §4.1
    NOT_STARTED = 0
    RUNNING = 1
    VALID = 2
    FAILED = 3


class Lifecycle(str, Enum):  # host-side device lifecycle status
    UNKNOWN = "UNKNOWN"
    PROVISIONAL = "PROVISIONAL"
    CONNECTED = "CONNECTED"
    EXPENDED = "EXPENDED"
    FAULT = "FAULT"


class Command(IntEnum):  # Activation §6.2 COMMAND.command
    START_PRECONDITION = 1
    SET_ENABLED = 2
    SET_DISABLED = 3
    TRIGGER = 4


class AckResult(IntEnum):  # Activation §6.6 ACK.result
    ACCEPTED = 0
    REJECT_WRONG_STATE = 1
    REJECT_BAD_INDEX = 2
    REJECT_PRECONDITION = 3
    REJECT_NOT_SUPPORTED = 4
    REJECT_MALFORMED = 5
    REJECT_BUSY = 6


class HostCond(IntEnum):  # Activation §6.3 host_condition
    NONE = 0
    HOVER = 1
    ALT_ABOVE = 2
    ALT_BELOW = 3
    GPS_FIX = 4
    PROPS_ON_FLYING = 5
    PROPS_ON_GROUND = 6
    PROPS_WITH_THROTTLE = 7
    PROPS_ON_FLYING_TIMER = 8
    CUSTOM = 255


class TrigCat(IntEnum):  # Activation §5 trigger-source categories
    HOST_COMMAND = 1
    HARDWARE_INPUT = 2
    TIMER = 3
    EXTERNAL_SIGNAL = 4


class FaultBit(IntEnum):  # Activation §6.5 fault_flags bit numbers
    PRECONDITION_FAILED = 0
    SEQUENCE_VIOLATION = 1
    TRIGGER_WINDOW_EXPIRED = 2
    COMMS_LOST = 3
    INTERNAL_ERROR = 4
    TRANSITION_FAILED = 5


FAULT_RESERVED_MASK = 0xFFC0   # bits 6..15 "must be zero"
FAULT_LATCHED_MASK = (1 << FaultBit.PRECONDITION_FAILED) | (1 << FaultBit.SEQUENCE_VIOLATION) | (1 << FaultBit.INTERNAL_ERROR)


class Iface(IntEnum):  # Core §3.2.1 interface_flags bits
    I2C = 1 << 0
    GPIO = 1 << 1
    USB = 1 << 2
    CVBS = 1 << 3


class Level(str, Enum):
    REQUIRED = "REQUIRED"
    RECOMMENDED = "RECOMMENDED"


REQUIRED, RECOMMENDED = Level.REQUIRED, Level.RECOMMENDED


@dataclass
class CheckResult:
    id: str
    ok: bool
    level: Level
    msg: str
    ref: str
    actual: str
    t: float

    @property
    def tag(self) -> str:
        if self.ok:
            return "PASS"
        return "FAIL" if self.level is Level.REQUIRED else "WARN"

    def line(self) -> str:
        s = f"{self.tag} {self.id}"
        if self.msg:
            s += f": {self.msg}"
        if self.actual:
            s += f" [{self.actual}]"
        if self.ref:
            s += f" ({self.ref})"
        return s


# ---------------------------------------------------------------------------
# Runner binding
# ---------------------------------------------------------------------------

_ctx: Any = None  # WalkContext set by the runner; one walk at a time


def _bind(ctx: Any) -> None:
    global _ctx
    _ctx = ctx


def _unbind() -> None:
    global _ctx
    _ctx = None


def _need_ctx() -> Any:
    if _ctx is None:
        raise WalkError("apex_walk keywords only work inside walk() when run by the walk runner")
    return _ctx


def _fmt(v: Any) -> str:
    if isinstance(v, Enum):
        return v.name
    if isinstance(v, tuple):
        return " ".join(_fmt(x) for x in v)
    return str(v)


def _devs(model: _m.Model) -> Dict[int, _m.DeviceState]:
    """Copy of model.devs that is safe to iterate while the UI thread updates it."""
    return dict(model.devs)


# ---------------------------------------------------------------------------
# Conditions and readables
# ---------------------------------------------------------------------------

class Condition:
    """Deferred predicate over the model, built by comparing a Readable."""

    def __init__(self, fn: Callable[[_m.Model], bool], text: str,
                 actual: Optional[Callable[[_m.Model], str]] = None) -> None:
        self._fn, self._text, self._actual = fn, text, actual

    def check(self, model: _m.Model) -> bool:
        return bool(self._fn(model))

    def describe(self, model: _m.Model) -> str:
        if self._actual is None:
            return self._text
        try:
            return f"{self._text} (now {self._actual(model)})"
        except WalkError as e:
            return f"{self._text} ({e})"

    def __and__(self, o: "Condition") -> "Condition":
        return Condition(lambda m: self.check(m) and o.check(m), f"({self} and {o})")

    def __or__(self, o: "Condition") -> "Condition":
        return Condition(lambda m: self.check(m) or o.check(m), f"({self} or {o})")

    def __invert__(self) -> "Condition":
        return Condition(lambda m: not self.check(m), f"not {self}")

    def __str__(self) -> str:
        return self._text

    def __bool__(self) -> bool:
        raise WalkError(f"'{self._text}' is a Condition, not a bool: use expect()/wait_until(), "
                        "or value(x) to read a plain value")


class Readable:
    """Something with a current value in the model; comparisons build Conditions."""

    def __init__(self, name: str, getter: Callable[[_m.Model], Any]) -> None:
        self.name, self._getter = name, getter

    def read(self, model: _m.Model) -> Any:
        return self._getter(model)

    def _cmp(self, op: Callable[[Any, Any], bool], other: Any, sym: str) -> Condition:
        def fn(m: _m.Model) -> bool:
            try:
                return op(self.read(m), other)
            except TypeError:   # e.g. None < 3
                return False
        return Condition(fn, f"{self.name} {sym} {_fmt(other)}", lambda m: _fmt(self.read(m)))

    def __eq__(self, other: Any) -> Condition:  # type: ignore[override]
        return self._cmp(operator.eq, other, "==")

    def __ne__(self, other: Any) -> Condition:  # type: ignore[override]
        return self._cmp(operator.ne, other, "!=")

    def __lt__(self, other: Any) -> Condition:
        return self._cmp(operator.lt, other, "<")

    def __le__(self, other: Any) -> Condition:
        return self._cmp(operator.le, other, "<=")

    def __gt__(self, other: Any) -> Condition:
        return self._cmp(operator.gt, other, ">")

    def __ge__(self, other: Any) -> Condition:
        return self._cmp(operator.ge, other, ">=")

    __hash__ = object.__hash__

    def is_in(self, *values: Any) -> Condition:
        return Condition(lambda m: self.read(m) in values,
                         f"{self.name} in ({', '.join(_fmt(v) for v in values)})",
                         lambda m: _fmt(self.read(m)))

    def __repr__(self) -> str:
        return self.name


class Target(Readable):
    """A Readable that set() can drive through a REPL command."""

    def __init__(self, name: str, getter: Callable[[_m.Model], Any],
                 normalize: Callable[[Any], Any], to_cmd: Callable[[Any], str],
                 readback: Callable[[Any], Optional[Callable[[_m.Model], bool]]]) -> None:
        super().__init__(name, getter)
        self.normalize, self.to_cmd, self.readback = normalize, to_cmd, readback


# ---------------------------------------------------------------------------
# host.* targets
# ---------------------------------------------------------------------------

def _int_in(name: str, lo: int, hi: int) -> Callable[[Any], int]:
    def f(v: Any) -> int:
        if isinstance(v, bool) or not isinstance(v, int):
            raise WalkError(f"{name}: expected an int {lo}..{hi}, got {v!r}")
        if not lo <= v <= hi:
            raise WalkError(f"{name}: {v} outside {lo}..{hi}")
        return v
    return f


def _bool(name: str) -> Callable[[Any], bool]:
    def f(v: Any) -> bool:
        if isinstance(v, bool):
            return v
        if v in (0, 1):
            return bool(v)
        raise WalkError(f"{name}: expected True/False, got {v!r}")
    return f


def _stage_norm(v: Any) -> Stage:
    try:
        return Stage(v.value if isinstance(v, Stage) else str(v).lower())
    except ValueError:
        raise WalkError(f"host.stage: expected Stage.STANDBY/GND/THROTTLE/FLYING, got {v!r}") from None


def _stage_read(m: _m.Model) -> Optional[Stage]:
    h = m.host
    if not h.armed and h.flight == 1:
        return Stage.STANDBY
    if h.armed and h.flight == 2:
        return Stage.THROTTLE if h.thr > 0 else Stage.GND
    if h.armed and h.flight == 3:
        return Stage.FLYING
    return None


_STAGE_READBACK: Dict[Stage, Callable[[_m.Model], bool]] = {
    Stage.STANDBY: lambda m: not m.host.armed and m.host.flight == 1,
    Stage.GND: lambda m: m.host.armed and m.host.flight == 2,
    Stage.THROTTLE: lambda m: m.host.armed and m.host.flight == 2 and m.host.thr > 0,
    Stage.FLYING: lambda m: m.host.armed and m.host.flight == 3 and m.host.thr > 0,
}


def _flight_norm(v: Any) -> FlightState:
    try:
        return FlightState(v)
    except ValueError:
        raise WalkError(f"host.flight_state: expected a FlightState, got {v!r}") from None


def _flight_read(m: _m.Model) -> Optional[FlightState]:
    try:
        return FlightState(m.host.flight)
    except ValueError:
        return None


def _aout_norm(v: Any) -> tuple:
    if v == "auto":
        return ("auto",)
    if isinstance(v, tuple) and len(v) == 2 and v[0] == "raw":
        return ("raw", _int_in("host.aout raw", 0, 4095)(v[1]))
    return ("mv", _int_in("host.aout", 0, 3300)(v))


def _aout_cmd(v: tuple) -> str:
    return {"auto": "aout auto", "raw": f"aout raw {v[-1]}", "mv": f"aout {v[-1]}"}[v[0]]


def _aout_readback(v: tuple) -> Callable[[_m.Model], bool]:
    want = "auto" if v[0] == "auto" else "manual"
    return lambda m: m.host.aout == want


def _warn_norm(v: Any) -> int:
    if isinstance(v, bool) or not isinstance(v, int):
        raise WalkError(f"host.warn: expected an int bitfield 0..255, got {v!r}")
    if not 0 <= v <= 255:
        raise WalkError(f"host.warn: {v} outside 0..255")
    return v


class _GpioIndex:
    def __init__(self) -> None:
        self._t: Dict[int, Target] = {}

    def __getitem__(self, pin: int) -> Target:
        if pin not in (3, 4):
            raise WalkError(f"host.gpio[{pin}]: connector pins are 3 and 4")
        if pin not in self._t:
            attr = f"gpio{pin}"
            self._t[pin] = Target(
                f"host.gpio[{pin}]",
                lambda m, a=attr: getattr(m.host, a),
                lambda v, p=pin: int(_bool(f"host.gpio[{p}]")(v)),
                lambda v, p=pin: f"gpio {p} {v}",
                lambda v, a=attr: (lambda m: getattr(m.host, a) == str(v)),
            )
        return self._t[pin]


class _HostRef:
    def __init__(self) -> None:
        self.stage = Target("host.stage", _stage_read, _stage_norm,
                            lambda v: f"stage {v.value}", lambda v: _STAGE_READBACK[v])
        self.throttle = Target("host.throttle", lambda m: m.host.thr, _int_in("host.throttle", 0, 100),
                               lambda v: f"throttle {v}", lambda v: (lambda m: m.host.thr == v))
        self.flight_state = Target("host.flight_state", _flight_read, _flight_norm,
                                   lambda v: f"flight {_codec.FLIGHT_CMD[int(v)]}",
                                   lambda v: (lambda m: m.host.flight == int(v)))
        self.armed = Target("host.armed", lambda m: m.host.armed, _bool("host.armed"),
                            lambda v: "arm" if v else "disarm", lambda v: (lambda m: m.host.armed == v))
        self.power = Target("host.power", lambda m: m.host.power, _int_in("host.power", 0, 60000),
                            lambda v: f"power {v}", lambda v: (lambda m: m.host.power == v))
        self.auto_fire = Target("host.auto_fire", lambda m: m.host.auto, _bool("host.auto_fire"),
                                lambda v: f"auto {'on' if v else 'off'}", lambda v: (lambda m: m.host.auto == v))
        self.aout = Target("host.aout", lambda m: m.host.aout, _aout_norm, _aout_cmd, _aout_readback)
        self.gpio = _GpioIndex()
        # airframe host profile, host heartbeat, HOST_STATE warnings.
        self.airframe = Target("host.airframe", lambda m: m.host.airframe, _bool("host.airframe"),
                            lambda v: f"airframe {'on' if v else 'off'}", lambda v: (lambda m: m.host.airframe == v))
        self.hb = Target("host.hb", lambda m: m.host.hb, _bool("host.hb"),
                         lambda v: f"hb {'on' if v else 'off'}", lambda v: (lambda m: m.host.hb == v))
        self.warn = Target("host.warn", lambda m: m.host.warn, _warn_norm,
                           lambda v: f"warn {v:02x}", lambda v: (lambda m: m.host.warn == v))


host = _HostRef()


# ---------------------------------------------------------------------------
# device / device(n)
# ---------------------------------------------------------------------------

class _PrecondIndex:
    def __init__(self, dev: "DeviceRef") -> None:
        self._dev = dev

    def __getitem__(self, i: int) -> Readable:
        def get(m: _m.Model) -> Optional[Precond]:
            d = self._dev._get(m)
            try:
                return Precond(d.precond[i])
            except (IndexError, ValueError):
                return None
        return Readable(f"{self._dev}.precond[{i}]", get)


class DeviceRef:
    """`device` = first connected device, resolved when a keyword runs; `device(2)` = explicit id."""

    def __init__(self, dev_id: Optional[int] = None) -> None:
        self._id = dev_id

    def __call__(self, dev_id: int) -> "DeviceRef":
        return DeviceRef(int(dev_id))

    def __str__(self) -> str:
        return "device" if self._id is None else f"device({self._id})"

    __repr__ = __str__

    def resolve(self, model: _m.Model, since: Optional[float] = None,
                exclude: Tuple[int, ...] = ()) -> int:
        devs = _devs(model)
        if self._id is not None:
            if self._id not in devs:
                raise WalkFailed(f"device {self._id} not seen")
            return self._id
        if since is not None:
            # Only a session that connected after the mark qualifies.
            fresh = sorted(i for i, d in devs.items()
                           if i not in exclude and d.status in ("CONNECTED", "EXPENDED") and d.obs.connected_t > since)
            if fresh:
                return fresh[0]
            raise WalkFailed("no device connected since the mark")
        connected = sorted(i for i, d in devs.items() if i not in exclude and d.status == "CONNECTED")
        if connected:
            return connected[0]
        known = sorted(i for i, d in devs.items() if i not in exclude and d.act_state is not None)
        if known:
            return known[0]
        raise WalkFailed("no device connected")

    def _get(self, model: _m.Model) -> _m.DeviceState:
        return _devs(model)[self.resolve(model)]

    def _r(self, field: str, conv: Callable[[Any], Any], label: Optional[str] = None) -> Readable:
        return Readable(f"{self}.{label or field}", lambda m: conv(getattr(self._get(m), field)))

    @property
    def state(self) -> Readable:
        return self._r("act_state", lambda v: None if v is None else _enum_or_int(DeviceState, v), "state")

    @property
    def status(self) -> Readable:
        return self._r("status", lambda v: v)

    @property
    def remaining(self) -> Readable:
        return self._r("remaining", lambda v: v)

    @property
    def fault(self) -> Readable:
        return self._r("fault", lambda v: v)

    @property
    def name(self) -> Readable:
        return self._r("name", lambda v: v)

    @property
    def precond(self) -> _PrecondIndex:
        return self._precond_index()

    def _precond_index(self) -> "_PrecondIndex":
        return _PrecondIndex(self)

    @property
    def last_trigger(self) -> Readable:
        return self._r("last_trigger", lambda v: v)

    @property
    def mass(self) -> Readable:
        return self._r("mass_g", lambda v: v, "mass")

    # -- observations ------------------------------------------------------
    @property
    def cap(self) -> Readable:
        """Parsed CAPABILITY or None."""
        return self._r("cap", lambda v: v)

    @property
    def info(self) -> Readable:
        """The DEVICE_INFO burst that led to this id, or None."""
        return Readable(f"{self}.info", lambda m: self._get(m).obs.info)

    @property
    def obs(self) -> Readable:
        """The live per-device observation record."""
        return Readable(f"{self}.obs", lambda m: self._get(m).obs)

    @property
    def connected_t(self) -> Readable:
        return Readable(f"{self}.connected_t", lambda m: self._get(m).obs.connected_t)

    def ack_count(self, cmd: "Command", since: float = 0.0) -> Readable:
        """Number of ACKs paired with COMMAND `cmd` transmitted after `since`."""
        def get(m: _m.Model) -> int:
            o = self._get(m).obs
            with m.lock:
                return sum(1 for a in o.acks if a.cmd == int(cmd) and a.t_cmd > since)
        return Readable(f"{self}.ack_count({Command(cmd).name})", get)

    def last_ack(self, cmd: "Command", since: float = 0.0) -> Readable:
        """The latest paired ACK for COMMAND `cmd` transmitted after `since`, or None."""
        def get(m: _m.Model) -> Optional[_m.AckObs]:
            o = self._get(m).obs
            with m.lock:
                hits = [a for a in o.acks if a.cmd == int(cmd) and a.t_cmd > since]
            return hits[-1] if hits else None
        return Readable(f"{self}.last_ack({Command(cmd).name})", get)

    def orphan_count(self, cmd: "Command", since: float = 0.0) -> Readable:
        """ACKs for `cmd` after `since` that no outstanding COMMAND explained (duplicates)."""
        def get(m: _m.Model) -> int:
            o = self._get(m).obs
            with m.lock:
                return sum(1 for t, c in o.orphan_hist if c == int(cmd) and t > since)
        return Readable(f"{self}.orphan_count({Command(cmd).name})", get)

    def status_count(self, since: float = 0.0) -> Readable:
        def get(m: _m.Model) -> int:
            o = self._get(m).obs
            with m.lock:
                return sum(1 for s in o.status_hist if s[0] > since)
        return Readable(f"{self}.status_count", get)

    def states_seen(self, since: float = 0.0) -> Readable:
        """Set of activation states reported by STATUS after `since`."""
        def get(m: _m.Model) -> Set[int]:
            o = self._get(m).obs
            with m.lock:
                return {s[1] for s in o.status_hist if s[0] > since}
        return Readable(f"{self}.states_seen", get)

    @property
    def id(self) -> int:
        return self.resolve(_need_ctx().model)


def _enum_or_int(enum_cls: Any, v: int) -> Any:
    try:
        return enum_cls(v)
    except ValueError:
        return v


device = DeviceRef()


# ---------------------------------------------------------------------------
# Keywords
# ---------------------------------------------------------------------------

def _wait_slices(ctx: Any, seconds: float, on_tick: Optional[Callable[[], bool]] = None) -> bool:
    """Wait up to `seconds` in ≤100 ms slices; True as soon as on_tick() holds. Abortable."""
    deadline = time.monotonic() + max(0.0, seconds)
    while True:
        if on_tick is not None and on_tick():
            ctx.progress(None)
            return True
        rem = deadline - time.monotonic()
        if rem <= 0:
            ctx.progress(None)
            return False
        ctx.progress(rem)
        if ctx.stop.wait(min(0.1, rem)):
            raise WalkAborted()


def set(target: Target, value: Any) -> None:  # noqa: A001 - shadows builtins.set on purpose
    """Drive a host.* target and, when the firmware echoes #ST, verify it took effect."""
    ctx = _need_ctx()
    if not isinstance(target, Target):
        raise WalkError(f"set(): first argument must be a host.* target, got {target!r}")
    v = target.normalize(value)
    ctx.step(f"set {target.name} = {_fmt(v)}")
    pred = target.readback(v)
    already = pred is not None and pred(ctx.model)
    ctx.link.send(target.to_cmd(v))
    if pred is None or already or ctx.no_mon or ctx.passive:
        _wait_slices(ctx, ctx.settle_s)
        return
    if not _wait_slices(ctx, ctx.readback_s, lambda: pred(ctx.model)):
        raise WalkFailed(f"{target.name} did not read back {_fmt(v)} within {ctx.readback_s:g} s "
                         f"(now {_fmt(target.read(ctx.model))})")


def sleep(seconds: float) -> None:
    ctx = _need_ctx()
    ctx.step(f"sleep {seconds:g}s")
    _wait_slices(ctx, float(seconds))


def wait_until(cond: Condition, timeout: float, poll: float = 0.05) -> None:
    """Block until `cond` holds; WalkFailed after `timeout` seconds."""
    ctx = _need_ctx()
    if not isinstance(cond, Condition):
        raise WalkError("wait_until(): expected a Condition such as device.state == DeviceState.READY")
    ctx.step(f"wait_until {cond} (<= {timeout:g}s)")
    if not _wait_slices(ctx, float(timeout), lambda: cond.check(ctx.model)):
        raise WalkFailed(f"timeout after {timeout:g} s waiting for {cond.describe(ctx.model)}")


def wait_for_device(timeout: float = 15, dev_id: Optional[int] = None,
                    since: Optional[float] = None, exclude: Any = ()) -> int:
    """Wait for a CONNECTED device (or `dev_id`); returns its id.

    `since` restricts the match to a session connected after that mark;
    `exclude` lists ids to ignore.
    """
    ctx = _need_ctx()
    ref = DeviceRef(dev_id)
    excl = tuple(int(x) for x in ([exclude] if isinstance(exclude, int) else exclude))
    what = f"{ref}" + (" (new session)" if since is not None else "")
    ctx.step(f"wait_for_device {what} (<= {timeout:g}s)")

    def present() -> bool:
        try:
            ref.resolve(ctx.model, since, excl)
            return True
        except WalkFailed:
            return False

    if not _wait_slices(ctx, float(timeout), present):
        raise WalkFailed(f"no device discovered after {timeout:g} s")
    dev_id = ref.resolve(ctx.model, since, excl)
    ctx.emit(f"device {dev_id} present")
    return dev_id


def expect(cond: Condition, msg: Optional[str] = None) -> None:
    ctx = _need_ctx()
    if not isinstance(cond, Condition):
        raise WalkError("expect(): expected a Condition such as device.state != DeviceState.FAULT")
    ctx.step(f"expect {cond}")
    if not cond.check(ctx.model):
        raise WalkFailed((msg + ": " if msg else "") + cond.describe(ctx.model))


def log(text: str) -> None:
    _need_ctx().emit(str(text))


def _dev_cmd(verb: str, dev: Optional[DeviceRef], extra: str = "") -> None:
    ctx = _need_ctx()
    ref = dev if dev is not None else device
    dev_id = ref.resolve(ctx.model)
    ctx.step(f"{verb} device {dev_id}{extra}")
    ctx.link.send(f"{verb} {dev_id}{extra}")
    _wait_slices(ctx, ctx.settle_s)


def enable(dev: Optional[DeviceRef] = None) -> None:
    _dev_cmd("enable", dev)


def disable(dev: Optional[DeviceRef] = None) -> None:
    _dev_cmd("disable", dev)


def trigger(dev: Optional[DeviceRef] = None) -> None:
    _dev_cmd("trigger", dev)


def start_precondition(dev: Optional[DeviceRef], idx: int) -> None:
    _dev_cmd("start", dev, f" {_int_in('precondition index', 0, 15)(idx)}")


def reenumerate(dev: Any = None) -> None:
    """Send RESET_REQUEST: to one device, or bus-wide (`None` / "all")."""
    ctx = _need_ctx()
    if dev is None or dev == "all":
        ctx.step("reenumerate all (RESET_REQUEST broadcast)")
        ctx.link.send("rstreq all")
    else:
        dev_id = dev.resolve(ctx.model) if isinstance(dev, DeviceRef) else int(dev)
        ctx.step(f"reenumerate device {dev_id} (RESET_REQUEST)")
        ctx.link.send(f"rstreq {dev_id}")
    _wait_slices(ctx, ctx.settle_s)


def display_info(dev: Optional[DeviceRef], chars: int, banners: int) -> None:
    """Send HOST_DISPLAY_INFO with an explicit char_limit / banner count."""
    _dev_cmd("display", dev, f" {_int_in('char_limit', 0, 255)(chars)} {_int_in('banners', 0, 255)(banners)}")


def name_request(dev: Optional[DeviceRef] = None, bytes_allocated: int = 32) -> None:
    _dev_cmd("name", dev, f" {_int_in('bytes_allocated', 0, 255)(bytes_allocated)}")


def send(cmd: str) -> None:
    """Raw REPL escape hatch."""
    ctx = _need_ctx()
    ctx.step(f"send `{cmd}`")
    ctx.link.send(str(cmd))
    _wait_slices(ctx, ctx.settle_s)


def value(readable: Readable) -> Any:
    """Plain read for arithmetic or `if`; comparisons on readables build Conditions instead."""
    return readable.read(_need_ctx().model)


def fail(msg: str) -> None:
    raise WalkFailed(str(msg))


# ---------------------------------------------------------------------------
# Observation keywords and soft checks
# ---------------------------------------------------------------------------

def now() -> float:
    """Wall time of the last line the model ingested; a mark for `since=`."""
    return _need_ctx().model.clock


def frames(direction: Optional[str] = None, tt: Optional[int] = None, msg: Optional[int] = None,
           dev: Any = None, since: float = 0.0) -> List[_m.FrameObs]:
    """Decoded frames with t > since; direction 'rx' = device->host, 'tx' = host->device."""
    ctx = _need_ctx()
    dev_id = dev.resolve(ctx.model) if isinstance(dev, DeviceRef) else dev
    return ctx.model.frames_since(since, direction, tt, msg, dev_id)


def frame_count(direction: Optional[str] = None, tt: Optional[int] = None, msg: Optional[int] = None,
                dev: Any = None, since: float = 0.0) -> Readable:
    """Number of matching frames, as a readable."""
    label = "frames(" + ",".join(f"{k}={v}" for k, v in (("dir", direction), ("tt", tt), ("msg", msg), ("dev", dev)) if v is not None) + ")"

    def get(m: _m.Model) -> int:
        dev_id = dev.resolve(m) if isinstance(dev, DeviceRef) else dev
        return len(m.frames_since(since, direction, tt, msg, dev_id))
    return Readable(label, get)


@dataclass
class Stats:
    """Per-device measurements over frames with t > since."""
    since: float
    status_count: int = 0
    status_gap_max: float = 0.0        # longest gap between STATUS frames
    status_first_t: float = 0.0
    rx_count: int = 0
    rx_gap_max: float = 0.0            # longest gap between any two frames
    fault_or: int = 0
    states: Set[int] = field(default_factory=builtins.set)   # `set` is the keyword in this module
    remaining: List[int] = field(default_factory=list)
    statuses: List[Tuple[float, int, int, int]] = field(default_factory=list)   # (t, state, remaining, fault)
    display_count: int = 0
    display_targets: Set[int] = field(default_factory=builtins.set)
    display_maxlen: int = 0
    display_min_interval: Dict[int, float] = field(default_factory=dict)   # per target
    acks: List[_m.AckObs] = field(default_factory=list)
    ack_latency_max_ms: float = 0.0
    ack_orphans: int = 0
    cmd_unacked: int = 0
    cap_count: int = 0
    config_ack_count: int = 0

    def __str__(self) -> str:
        return (f"status n={self.status_count} gap<={self.status_gap_max:.2f}s rx gap<={self.rx_gap_max:.2f}s "
                f"fault=0x{self.fault_or:04x} display n={self.display_count} len<={self.display_maxlen} "
                f"acks={len(self.acks)} lat<={self.ack_latency_max_ms:.0f}ms orphans={self.ack_orphans}")


def _gap_max(ts: List[float]) -> float:
    return max((b - a for a, b in zip(ts, ts[1:])), default=0.0)


def stats(dev: Optional[DeviceRef] = None, since: float = 0.0) -> Stats:
    """Measurements for `dev` over everything observed after `since`."""
    ctx = _need_ctx()
    ref = dev if dev is not None else device
    d = ref._get(ctx.model)
    o = d.obs
    s = Stats(since)
    with ctx.model.lock:
        st = [x for x in o.status_hist if x[0] > since]
        rx = [t for t in o.rx_t if t > since]
        disp = [x for x in o.display_hist if x[0] > since]
        s.acks = [a for a in o.acks if a.t_cmd > since]
        s.ack_orphans, s.cmd_unacked = o.ack_orphans, o.cmd_unacked
        s.cap_count = sum(1 for t in o.cap_t if t > since)
        s.config_ack_count = sum(1 for t, _ in o.config_ack if t > since)
    s.status_count = len(st)
    s.statuses = st
    if st:
        s.status_first_t = st[0][0]
        s.status_gap_max = _gap_max([x[0] for x in st])
        s.states = {x[1] for x in st}
        s.remaining = [x[2] for x in st]
        for x in st:
            s.fault_or |= x[3]
    s.rx_count = len(rx)
    s.rx_gap_max = _gap_max(rx)
    s.display_count = len(disp)
    if disp:
        s.display_targets = {x[1] for x in disp}
        s.display_maxlen = max(x[2] for x in disp)
        per: Dict[int, List[float]] = {}
        for t, target, _ in disp:
            per.setdefault(target, []).append(t)
        s.display_min_interval = {k: min((b - a for a, b in zip(v, v[1:])), default=float("inf"))
                                  for k, v in per.items()}
    if s.acks:
        s.ack_latency_max_ms = max(a.latency_ms for a in s.acks)
    return s


def _record(ok: bool, cid: str, msg: str, level: Level, ref: str, actual: str) -> bool:
    ctx = _need_ctx()
    if not isinstance(level, Level):
        raise WalkError(f"check(): level must be REQUIRED or RECOMMENDED, got {level!r}")
    ctx.record_check(CheckResult(str(cid), bool(ok), level, str(msg), str(ref), actual, ctx.model.clock))
    return bool(ok)


def check(cond: Any, id: str, msg: str = "", level: Level = REQUIRED, ref: str = "") -> bool:  # noqa: A002
    """Soft assertion: records PASS/FAIL (WARN for RECOMMENDED) and continues.

    `cond` is a Condition or a plain bool. A failed REQUIRED check makes the
    walk FAILED at the end. Returns the outcome.
    """
    ctx = _need_ctx()
    if isinstance(cond, Condition):
        ok = cond.check(ctx.model)
        actual = cond.describe(ctx.model)
    else:
        ok, actual = bool(cond), ""
    return _record(ok, id, msg, level, ref, actual)


def check_until(cond: Condition, timeout: float, id: str, msg: str = "",  # noqa: A002
                level: Level = REQUIRED, ref: str = "") -> bool:
    """Soft wait: PASS once `cond` holds, FAIL/WARN when `timeout` passes first."""
    ctx = _need_ctx()
    if not isinstance(cond, Condition):
        raise WalkError("check_until(): expected a Condition")
    ok = _wait_slices(ctx, float(timeout), lambda: cond.check(ctx.model))
    return _record(ok, id, msg, level, ref, cond.describe(ctx.model) + ("" if ok else f" after {timeout:g}s"))

