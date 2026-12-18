"""Keyword library for device-side walks: the reference device tests a host.

A profile does `from apex_device_walk import *` and defines `def walk():`.
`dev` is the reference device, `host_*` what the host sent, `operator` whoever
flies the host; the rest is re-exported from apex_walk. Frame directions keep
their host-side meaning ('tx' = host -> device). See walks/README.md.
"""

from __future__ import annotations

import builtins
import os
import sys
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Any, List, Optional, Sequence, Set, Tuple

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "host_emulator", "tools"))

import apex_codec as _codec  # noqa: E402
import apex_model as _m  # noqa: E402
import apex_walk as _w  # noqa: E402
from apex_walk import (  # noqa: E402,F401
    FAULT_LATCHED_MASK, FAULT_RESERVED_MASK, RECOMMENDED, REQUIRED, AckResult, CheckResult, Command,
    Condition, DeviceRef, DeviceState, FaultBit, FlightState, HostCond, Iface, Level, Lifecycle,
    Precond, Readable, Stage, TrigCat, WalkAborted, WalkError, WalkFailed, check, check_until,
    device, expect, fail, frame_count, frames, log, now, sleep, value, wait_for_device, wait_until,
)

__all__ = [
    # from apex_walk
    "Stage", "FlightState", "DeviceState", "Precond", "Lifecycle", "Command", "AckResult", "HostCond",
    "TrigCat", "FaultBit", "Iface", "Level", "FAULT_RESERVED_MASK", "FAULT_LATCHED_MASK",
    "REQUIRED", "RECOMMENDED", "sleep", "wait_until", "wait_for_device", "expect", "log", "value", "fail",
    "check", "check_until", "now", "frames", "frame_count", "device",
    "WalkError", "WalkFailed", "WalkAborted",
    # device side
    "Link", "Cfg", "Act", "CfgAck", "TT_CONFIG", "TT_ACTIVATION", "Operator", "dev", "operator", "me",
    "host_frames", "device_frames", "host_frame_count", "host_commands", "host_command_count",
    "host_beacon_count", "host_stats", "HostStats",
]


class Link(IntEnum):  # the device's core link state (`#DS link=`)
    DISCOVERING = 0
    PROVISIONAL = 1
    CONNECTED = 2
    REJECTED = 3
    INCOMPATIBLE = 4


class Cfg(IntEnum):  # Core §3.2 CONFIG msg_id
    DEVICE_INFO = 1
    CONFIG_REPLY = 2
    NAME_REQUEST = 3
    NAME_REPLY = 4
    HOST_STATE = 5
    CONFIG_ACK = 6
    PHYS_REQUEST = 9
    PHYS_INFO = 10
    PHYS_ACK = 11
    VERSION_BEACON = 12
    RESET_REQUEST = 13


class Act(IntEnum):  # Activation §6 class_msg_id
    CAPABILITY = 1
    COMMAND = 2
    STATUS = 3
    ACK = 4
    HOST_DISPLAY_INFO = 5
    DISPLAY_TEXT = 6


class CfgAck(IntEnum):  # Core §3.2.2 ack codes
    OK = 0x00
    REJECT_CLASS = 0x01
    REJECT_INTERFACE = 0x02
    PROVISIONAL = 0x04
    REJECT_CLASS_VERSION = 0x05
    REJECT_MASS = 0x06
    REJECT_PHYS = 0x08
    REJECT_POLICY = 0x09


TT_CONFIG, TT_ACTIVATION = 1, 2
ERROR_SETTLE_S = 0.15      # a `?? ...` reply reaches the model within this of the prompt


def _ctx() -> Any:
    ctx = _w._need_ctx()
    if not hasattr(ctx.model, "ds"):
        raise WalkError("device-side keywords need the reference device's link: run this walk with "
                        "//reference_device/tools:apex_device_walk")
    return ctx


def _enum(cls: Any, v: Any) -> Any:
    try:
        return cls(v)
    except ValueError:
        return v


# ---------------------------------------------------------------------------
# dev: the reference device (the test instrument)
# ---------------------------------------------------------------------------

class _DsIndex:
    def __init__(self, name: str, getter: Any) -> None:
        self._name, self._getter = name, getter

    def __getitem__(self, i: int) -> Readable:
        return Readable(f"{self._name}[{i}]", lambda m, i=i: self._getter(m, i))


def _ds(name: str, conv: Any) -> Readable:
    """A readable over the latest `#DS` record; None until one has arrived."""
    return Readable(f"dev.{name}", lambda m: conv(m.ds) if m.ds.seen else None)


def _precond(m: Any, i: int) -> Optional[Precond]:
    if not m.ds.seen or i >= len(m.ds.pre):
        return None
    return _enum(Precond, m.ds.pre[i])


def _pin(m: Any, pin: int) -> Optional[int]:
    if pin not in (3, 4):
        raise WalkError(f"dev.pin[{pin}]: connector pins are 3 and 4")
    return getattr(m.ds, f"pin{pin}") if m.ds.seen else None


class _DevRef:
    """The reference device: state readables and REPL actions."""

    def __init__(self) -> None:
        self.link = _ds("link", lambda s: _enum(Link, s.link))
        self.id = _ds("id", lambda s: s.id)
        self.state = _ds("state", lambda s: _enum(DeviceState, s.state))
        self.remaining = _ds("remaining", lambda s: s.rem)
        self.fault = _ds("fault", lambda s: s.fault)
        self.last_trigger = _ds("last_trigger", lambda s: s.trig)
        self.host_flight = _ds("host_flight", lambda s: None if s.flight is None else _enum(FlightState, s.flight))
        self.host_warn = _ds("host_warn", lambda s: s.warn)
        self.dirty = _ds("dirty", lambda s: s.dirty)
        self.mute = _ds("mute", lambda s: s.mute)
        self.precond = _DsIndex("dev.precond", _precond)
        self.pin = _DsIndex("dev.pin", _pin)
        self.errors = Readable("dev.errors", lambda m: m.error_count)

    # -- actions -------------------------------------------------------------
    def command(self, cmd: str, may_fail: bool = False) -> bool:
        """Send one REPL command to the device. A `?? ...` reply raises WalkFailed,
        or returns False with `may_fail` (e.g. probing for a firmware feature)."""
        ctx = _ctx()
        ctx.step(f"device `{cmd}`")
        before = ctx.model.error_count
        ctx.link.send(str(cmd))
        flush = getattr(ctx.link, "flush_pending", None)
        if flush is not None and not ctx.passive:
            flush(1.0)                      # written, and the prompt came back
        _w._wait_slices(ctx, ERROR_SETTLE_S)
        if ctx.passive or ctx.model.error_count == before:
            return True
        if may_fail:
            return False
        raise WalkFailed(f"the device refused `{cmd}`: {ctx.model.last_error}")

    def profile(self, commands: Sequence[str], timeout: float = 3.0) -> None:
        """Stage a profile (REPL commands) and `apply` it: fresh activation state,
        and a voluntary RESET_REQUEST when a session is up."""
        ctx = _ctx()
        for c in commands:
            self.command(c)
        self.command("apply")
        if not ctx.passive and not _w._wait_slices(ctx, timeout, lambda: ctx.model.ds.seen and not ctx.model.ds.dirty):
            raise WalkFailed("the device still reports staged edits after `apply`")

    def start(self, idx: int) -> None:
        self.command(f"start {int(idx)}")

    def passed(self, idx: int) -> None:
        self.command(f"pass {int(idx)}")

    def failed(self, idx: int) -> None:
        self.command(f"fail {int(idx)}")

    def trig(self, source: int = 1) -> bool:
        return self.command(f"trig {int(source)}", may_fail=True)

    def disarm(self) -> bool:
        return self.command("disarm", may_fail=True)

    def fault_latch(self, flags: int = 1 << FaultBit.INTERNAL_ERROR) -> None:
        self.command(f"fault {int(flags):x}")

    def rearm(self) -> None:
        """Fresh activation state, same profile; re-enumerates."""
        self.command("rearm")

    def reenum(self) -> bool:
        """Announce a voluntary RESET_REQUEST; activation state survives."""
        return self.command("reenum", may_fail=True)

    def txmute(self, on: bool) -> bool:
        """Test hook: stop (or resume) transmitting on the APEX UART. False if
        the firmware predates the hook."""
        return self.command(f"txmute {'on' if on else 'off'}", may_fail=True)

    def ackdrop(self, n: int) -> bool:
        """Test hook: silently drop the next `n` activation ACKs."""
        return self.command(f"ackdrop {int(n)}", may_fail=True)


dev = _DevRef()


def me() -> DeviceRef:
    """The current session as a `device(<id>)` reference (cap, obs, ACK pairing,
    and the host-reported `.status` when the operator forwards it)."""
    ctx = _ctx()
    if not ctx.model.ds.seen or ctx.model.ds.link != Link.CONNECTED:
        raise WalkFailed("the device has no session (link is not CONNECTED)")
    return DeviceRef(ctx.model.ds.id)


# ---------------------------------------------------------------------------
# What the host sent
# ---------------------------------------------------------------------------

def host_frames(tt: Optional[int] = None, msg: Optional[int] = None, dev: Any = None,  # noqa: A002
                since: float = 0.0, beacons: bool = False) -> List[_m.FrameObs]:
    """Host -> device frames with t > since. VERSION_BEACONs are left out unless
    `beacons` (they carry protocol_version 0xFF, not a session version)."""
    out = frames("tx", tt, msg, dev, since)
    return out if beacons else [f for f in out if f.pv != _codec.PV_BEACON]


def device_frames(tt: Optional[int] = None, msg: Optional[int] = None, dev: Any = None,  # noqa: A002
                  since: float = 0.0) -> List[_m.FrameObs]:
    """Device -> host frames with t > since (what this device transmitted)."""
    return frames("rx", tt, msg, dev, since)


def host_frame_count(tt: Optional[int] = None, msg: Optional[int] = None, dev: Any = None,  # noqa: A002
                     since: float = 0.0) -> Readable:
    name = "host_frames(" + ",".join(f"{k}={v}" for k, v in (("tt", tt), ("msg", msg), ("dev", dev)) if v is not None) + ")"
    return Readable(name, lambda m: len([f for f in m.frames_since(since, "tx", tt, msg, dev)
                                         if f.pv != _codec.PV_BEACON]))


def _commands(m: Any, cmd: Optional[int], since: float, idx: Optional[int]) -> List[_m.FrameObs]:
    out = []
    for f in m.frames_since(since, "tx", TT_ACTIVATION, Act.COMMAND):
        p = f.payload
        if len(p) < 2 or (cmd is not None and p[1] != int(cmd)):
            continue
        if idx is not None and (len(p) < 3 or p[2] != idx):
            continue
        out.append(f)
    return out


def host_commands(cmd: Optional[Command] = None, since: float = 0.0, idx: Optional[int] = None) -> List[_m.FrameObs]:
    """COMMAND frames the host sent (optionally one command, one precondition index)."""
    return _commands(_ctx().model, cmd, since, idx)


def host_command_count(cmd: Optional[Command] = None, since: float = 0.0, idx: Optional[int] = None) -> Readable:
    what = "COMMAND" if cmd is None else Command(cmd).name
    return Readable(f"host {what}" + (f"[{idx}]" if idx is not None else "") + " count",
                    lambda m: len(_commands(m, cmd, since, idx)))


def host_beacon_count(since: float = 0.0) -> Readable:
    return Readable("host VERSION_BEACON count",
                    lambda m: len([f for f in m.frames_since(since, "tx") if f.pv == _codec.PV_BEACON]))


@dataclass
class HostStats:
    """What the host transmitted in (since, until]."""
    since: float
    until: float
    tx_count: int = 0                  # every frame, beacons included
    tx_gap_max: float = 0.0            # longest silence, window edges included
    hs_count: int = 0                  # HOST_STATE frames
    hs_gap_max: float = 0.0
    hs_rate: float = 0.0               # per second over the window
    hs_flights: Set[int] = field(default_factory=builtins.set)
    hs_warn_or: int = 0
    hs_not_broadcast: int = 0          # HOST_STATE with a device_id other than 0xFF
    hs_short: int = 0                  # HOST_STATE with fewer than 3 payload bytes
    beacons: int = 0
    versions: Set[int] = field(default_factory=builtins.set)     # protocol_version of session frames
    addressed: Set[int] = field(default_factory=builtins.set)    # device_ids of session frames
    commands: List[Tuple[float, int, int]] = field(default_factory=list)   # (t, command, arg or -1)
    resets: List[Tuple[float, int]] = field(default_factory=list)          # RESET_REQUEST (t, device_id)

    def __str__(self) -> str:
        return (f"tx n={self.tx_count} gap<={self.tx_gap_max:.2f}s HOST_STATE n={self.hs_count} "
                f"({self.hs_rate:.1f}/s, gap<={self.hs_gap_max:.2f}s) flights={sorted(self.hs_flights)} "
                f"beacons={self.beacons} commands={len(self.commands)}")


def host_stats(since: float = 0.0, until: Optional[float] = None) -> HostStats:
    """Measurements over everything the host sent after `since` (up to `until`, default now)."""
    ctx = _ctx()
    end = ctx.model.clock if until is None else until
    s = HostStats(since, end)
    fr = [f for f in ctx.model.frames_since(since, "tx") if f.t <= end]
    s.tx_count = len(fr)
    edges = [since] + [f.t for f in fr] + [end]
    s.tx_gap_max = max((b - a for a, b in zip(edges, edges[1:])), default=0.0)
    hs_t: List[float] = []
    for f in fr:
        if f.pv == _codec.PV_BEACON:
            s.beacons += 1
            continue
        s.versions.add(f.pv)
        s.addressed.add(f.dev)
        p = f.payload
        if f.tt == TT_CONFIG and f.msg == Cfg.HOST_STATE:
            hs_t.append(f.t)
            if f.dev != _codec.DEV_BROADCAST:
                s.hs_not_broadcast += 1
            if len(p) < 3:
                s.hs_short += 1
            else:
                s.hs_flights.add(p[1])
                s.hs_warn_or |= p[2]
        elif f.tt == TT_CONFIG and f.msg == Cfg.RESET_REQUEST:
            s.resets.append((f.t, f.dev))
        elif f.tt == TT_ACTIVATION and f.msg == Act.COMMAND and len(p) >= 2:
            s.commands.append((f.t, p[1], p[2] if len(p) >= 3 else -1))
    s.hs_count = len(hs_t)
    s.hs_gap_max = max((b - a for a, b in zip(hs_t, hs_t[1:])), default=0.0)
    span = end - since
    s.hs_rate = s.hs_count / span if span > 0 else 0.0
    return s


# ---------------------------------------------------------------------------
# operator: whoever flies the host
# ---------------------------------------------------------------------------

STAGE_ACTION = {
    Stage.STANDBY: "disarm the host (STANDBY, props off)",
    Stage.GND: "arm the host with props on the ground, throttle at idle (PROPS_ON_GND)",
    Stage.THROTTLE: "raise the throttle past the threshold, still on the ground",
    Stage.FLYING: "take off (PROPS_ON_FLYING)",
}


class Operator:
    """Performs the actions a host needs a pilot for. Modes: 'emulator' (sent to
    the host emulator's REPL on `link`), 'manual' (logged as `ACTION: ...` for a
    person), 'replay' (recorded session, nothing sent), 'none' (no operator)."""

    def __init__(self, mode: str = "none", link: Any = None, patience: float = 60.0) -> None:
        if mode not in ("emulator", "manual", "replay", "none"):
            raise WalkError(f"operator mode {mode!r}: expected emulator, manual, replay or none")
        if mode == "emulator" and link is None:
            raise WalkError("operator mode 'emulator' needs the host emulator's link")
        self.mode, self.link, self.patience = mode, link, float(patience)

    @property
    def available(self) -> bool:
        return self.mode != "none"

    @property
    def automatic(self) -> bool:
        """Actions take effect at once and exactly as asked (no person in the loop)."""
        return self.mode in ("emulator", "replay")

    @property
    def reports(self) -> bool:
        """The host's own lifecycle events (`[host] device N -> EXPENDED`) reach the model."""
        return self.mode in ("emulator", "replay")

    def wait(self, seconds: float) -> float:
        """Timeout for an action's effect: as given when automatic, else >= `patience`."""
        return float(seconds) if self.automatic else max(float(seconds), self.patience)

    def act(self, text: str, cmd: Optional[str] = None) -> None:
        """One operator action: `cmd` on the emulator REPL, or `text` as a prompt."""
        ctx = _ctx()
        if self.mode == "none":
            raise WalkError("no operator: guard operator actions with `if operator.available:`")
        ctx.step(f"operator: {text}" + (f"  (`{cmd}`)" if cmd and self.automatic else ""))
        if self.mode == "manual":
            ctx.emit(f"ACTION: {text}  (waiting up to {self.patience:g} s)")
        elif self.mode == "emulator" and cmd:
            self.link.send(cmd)
            flush = getattr(self.link, "flush_pending", None)
            if flush is not None:
                flush(1.0)
        _w._wait_slices(ctx, ctx.settle_s)

    def _id(self) -> int:
        return _ctx().model.ds.id

    def prepare(self) -> None:
        """Bring the host to a known start: disarmed, nominal, hands-free starts on."""
        if self.mode == "manual":
            self.act("power the host, leave it disarmed (STANDBY) with no warnings")
            return
        for cmd in ("airframe on", "auto on", "hb on", "warn 0"):
            self.act("host emulator setup", cmd)
        self.stage(Stage.STANDBY)

    def restore(self) -> None:
        self.stage(Stage.STANDBY)
        if self.automatic:
            self.act("host emulator back to its defaults", "airframe off")

    def stage(self, stage: Stage) -> None:
        self.act(STAGE_ACTION[Stage(stage)], f"stage {Stage(stage).value}")

    def throttle(self, pct: int) -> None:
        self.act(f"set the throttle to about {int(pct)}%", f"throttle {int(pct)}")

    def start(self, idx: int) -> None:
        self.act(f"confirm the prompt for precondition {int(idx)} (host sends START_PRECONDITION)",
                 f"start {self._id()} {int(idx)}")

    def enable(self) -> None:
        self.act("enable the payload (host sends SET_ENABLED)", f"enable {self._id()}")

    def disable(self) -> None:
        self.act("disable the payload (host sends SET_DISABLED)", f"disable {self._id()}")

    def trigger(self) -> None:
        self.act("trigger the payload (host sends TRIGGER)", f"trigger {self._id()}")


class _OperatorProxy:
    """`operator` in a profile: the Operator the tool bound for this run."""

    def __getattr__(self, name: str) -> Any:
        op = _ctx().extras.get("operator")
        if op is None:
            op = _ctx().extras["operator"] = Operator("none")
        return getattr(op, name)


operator = _OperatorProxy()
