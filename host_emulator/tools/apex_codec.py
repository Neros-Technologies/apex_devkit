"""APEX v1.0 wire codec for the dashboard (stdlib only).

Parses the emulator's #RX/#TX hex records into a Frame and renders one-line
summaries; also parses #ST/#MON and the legacy text lines. Frame layout: Core
§3.1; enums from apex_core.h / apex_activation.h / apex_analog_hmi.h (v1.0.0).
"""

from __future__ import annotations

import re
import struct
from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

# ---------------------------------------------------------------------------
# Sizing (apex_core.h §3.1.4)
# ---------------------------------------------------------------------------

HEADER_LEN = 4
CRC_LEN = 2
MAX_PAYLOAD = 255
MAX_FRAME = HEADER_LEN + MAX_PAYLOAD + CRC_LEN  # 261 decoded
MAX_ENCODED = MAX_FRAME + MAX_FRAME // 254 + 1 + 1  # 264 incl. delimiter

PV_V1 = 0x01
PV_BEACON = 0xFF

DEV_UNASSIGNED = 0x01
DEV_BROADCAST = 0xFF

# ---------------------------------------------------------------------------
# Enum tables
# ---------------------------------------------------------------------------

TRAFFIC = {1: "CFG", 2: "ACT", 3: "HMI", 4: "WAY", 5: "RPT", 6: "USB", 7: "MAV"}
TRAFFIC_LONG = {
    1: "CONFIG", 2: "ACTIVATION", 3: "ANALOG_HMI", 4: "WAYFINDING",
    5: "REPEATER", 6: "USB_FS_HUB", 7: "MAVLINK",
}

CFG_MSG = {
    1: "DEVICE_INFO", 2: "CONFIG_REPLY", 3: "NAME_REQUEST", 4: "NAME_REPLY",
    5: "HOST_STATE", 6: "CONFIG_ACK", 7: "BAUD_CHANGE_REQUEST",
    8: "BAUD_CHANGE_ACK", 9: "PHYS_REQUEST", 10: "PHYS_INFO", 11: "PHYS_ACK",
    12: "VERSION_BEACON", 13: "RESET_REQUEST",
}
CFG_ACK = {
    0x00: "OK", 0x01: "REJECT_CLASS", 0x02: "REJECT_INTERFACE",
    0x04: "PROVISIONAL", 0x05: "REJECT_CLASS_VERSION", 0x06: "REJECT_MASS",
    0x07: "REJECT_BAUD", 0x08: "REJECT_PHYS", 0x09: "REJECT_POLICY",
}
IFACE_BITS = {0: "I2C", 1: "GPIO", 2: "USB", 3: "CVBS"}
FLIGHT = {0: "UNKNOWN", 1: "STANDBY", 2: "PROPS_ON_GND", 3: "PROPS_ON_FLYING", 255: "FAULT"}
FLIGHT_CMD = {0: "unknown", 1: "standby", 2: "gnd", 3: "flying", 255: "fault"}  # REPL spellings
WARN_BITS = {0: "RC_LINK_LOSS"}
BAUD = {0: "115200", 1: "460800", 2: "921600"}

ACT_MSG = {
    1: "CAPABILITY", 2: "COMMAND", 3: "STATUS", 4: "ACK",
    5: "HOST_DISPLAY_INFO", 6: "DISPLAY_TEXT",
}
ACT_CMD = {1: "START_PRECONDITION", 2: "SET_ENABLED", 3: "SET_DISABLED", 4: "TRIGGER"}
ACT_STATE = {
    0: "RESERVED", 1: "STANDBY", 2: "VALIDATING", 3: "READY", 4: "ENABLING",
    5: "ENABLED", 6: "DISABLING", 7: "EXECUTING", 8: "EXHAUSTED", 255: "FAULT",
}
PRECOND = {0: "NotStarted", 1: "Running", 2: "Valid", 3: "Failed"}
ACT_ACK = {
    0: "ACCEPTED", 1: "REJECT_WRONG_STATE", 2: "REJECT_BAD_INDEX",
    3: "REJECT_PRECONDITION", 4: "REJECT_NOT_SUPPORTED", 5: "REJECT_MALFORMED",
    6: "REJECT_BUSY",
}
HOST_COND = {
    0: "NONE", 1: "HOVER", 2: "ALT_ABOVE", 3: "ALT_BELOW", 4: "GPS_FIX",
    5: "PROPS_ON_FLYING", 6: "PROPS_ON_GROUND", 7: "PROPS_WITH_THROTTLE",
    8: "PROPS_ON_FLYING_TIMER", 255: "CUSTOM",
}
TRIG_CAT = {1: "HOST_COMMAND", 2: "HARDWARE_INPUT", 3: "TIMER", 4: "EXTERNAL_SIGNAL"}
FAULT_BITS = {
    0: "PRECONDITION_FAILED", 1: "SEQUENCE_VIOLATION", 2: "TRIGGER_WINDOW_EXPIRED",
    3: "COMMS_LOST", 4: "INTERNAL_ERROR", 5: "TRANSITION_FAILED",
}
# Host-side lifecycle status (apex_status.h), as in "[host] device N -> X".
DEV_STATUS = {0: "UNKNOWN", 1: "PROVISIONAL", 2: "CONNECTED", 3: "EXPENDED", 255: "FAULT"}

HMI_MSG = {1: "CAPABILITY", 2: "CONFIG", 3: "ACK", 4: "CONTROL_DATA"}

ACT_DISPLAY_PRECOND_MAX = 0x0F
ACT_DISPLAY_BANNER_MIN = 0xF0
ACT_DISPLAY_BANNER_MAX = 0xFE

# Inverse maps used when seeding state from the emulator's human `status` text.
ACT_STATE_BY_NAME = {v: k for k, v in ACT_STATE.items()}
PRECOND_BY_NAME = {v: k for k, v in PRECOND.items()}
FLIGHT_BY_NAME = {v: k for k, v in FLIGHT.items()}


def name(table: Dict[int, str], v: int, fmt: str = "0x{:02x}") -> str:
    return table.get(v, fmt.format(v))


def bits(table: Dict[int, str], v: int) -> str:
    """Render a bitfield as 'A|B' using the table, or '0' / the raw hex."""
    if v == 0:
        return "0"
    out = []
    for b in range(16):
        if v & (1 << b):
            out.append(table.get(b, f"bit{b}"))
    return "|".join(out)


# ---------------------------------------------------------------------------
# CRC / COBS
# ---------------------------------------------------------------------------

def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


class CodecError(Exception):
    pass


def cobs_decode(enc: bytes) -> bytes:
    """Decode one COBS block (no leading/trailing 0x00)."""
    out = bytearray()
    i = 0
    n = len(enc)
    while i < n:
        code = enc[i]
        if code == 0:
            raise CodecError("cobs")
        i += 1
        end = i + code - 1
        if end > n:
            raise CodecError("cobs")
        out += enc[i:end]
        i = end
        if code < 0xFF and i < n:
            out.append(0)
    return bytes(out)


def cobs_encode(dec: bytes) -> bytes:
    """Encode to a COBS block (no trailing 0x00). Used by tests/tools."""
    out = bytearray()
    idx = 0
    n = len(dec)
    while True:
        # find next zero within 254 bytes
        j = idx
        while j < n and dec[j] != 0 and j - idx < 254:
            j += 1
        run = dec[idx:j]
        out.append(len(run) + 1)
        out += run
        if j >= n:
            break
        if dec[j] == 0:
            idx = j + 1
            if idx >= n:
                # trailing zero -> an empty final block
                out.append(1)
                break
        else:
            idx = j  # 254-byte run without a zero
    return bytes(out)


# ---------------------------------------------------------------------------
# Frame
# ---------------------------------------------------------------------------

@dataclass
class Frame:
    pv: int = 0
    tt: int = 0
    dev: int = 0
    plen: int = 0
    payload: bytes = b""
    crc_ok: bool = False
    error: Optional[str] = None  # 'cobs' | 'crc' | 'short' | 'len' | 'hex' | None
    raw: bytes = b""             # the encoded body as carried in #RX/#TX

    @property
    def ok(self) -> bool:
        return self.error is None

    @property
    def msg_id(self) -> int:
        return self.payload[0] if self.payload else -1


def build_frame(pv: int, tt: int, dev: int, payload: bytes) -> bytes:
    """Encode a complete frame body (no trailing 0x00). Tests/tools only."""
    hdr = bytes([pv, tt, dev, len(payload)])
    body = hdr + payload
    crc = crc16_ccitt_false(body)
    return cobs_encode(body + struct.pack("<H", crc))


def parse_encoded(enc: bytes) -> Frame:
    """Parse one encoded frame body. Never raises."""
    f = Frame(raw=enc)
    # encoded[1..3] are PV/TT/ID verbatim (Core §3.1.6): label even corrupt frames.
    if len(enc) >= 4:
        f.pv, f.tt, f.dev = enc[1], enc[2], enc[3]
    if len(enc) < 5:
        f.error = "short"
        return f
    try:
        dec = cobs_decode(enc)
    except CodecError:
        f.error = "cobs"
        return f
    if len(dec) < HEADER_LEN + CRC_LEN:
        f.error = "short"
        return f
    f.pv, f.tt, f.dev, f.plen = dec[0], dec[1], dec[2], dec[3]
    body, crc_rx = dec[:-CRC_LEN], struct.unpack("<H", dec[-CRC_LEN:])[0]
    f.payload = body[HEADER_LEN:]
    if len(f.payload) != f.plen:
        f.error = "len"
        return f
    f.crc_ok = crc16_ccitt_false(body) == crc_rx
    if not f.crc_ok:
        f.error = "crc"
    return f


def parse_hex_frame(hexstr: str) -> Frame:
    try:
        enc = bytes.fromhex(hexstr.strip())
    except ValueError:
        return Frame(error="hex")
    return parse_encoded(enc)


# ---------------------------------------------------------------------------
# Decoded message content
# ---------------------------------------------------------------------------

@dataclass
class DecodeCtx:
    """Cross-frame knowledge the decoder needs: STATUS carries n_preconditions
    bytes but only CAPABILITY (or the emulator's `status` text) says how many."""
    n_precond: Dict[int, int] = field(default_factory=dict)


@dataclass
class Capability:
    uuid: bytes
    n_precond: int
    trig: list
    gpio: list        # (precond_idx, pin, active_high)
    gpio_trig: list   # (trig_idx, pin, active_high)
    hostcond: list    # (precond_idx, cond, param, auto)
    enable_ms: int = 0
    disable_ms: int = 0

    def short(self) -> str:
        parts = [f"npre={self.n_precond}", f"trig=[{','.join(name(TRIG_CAT, t) for t in self.trig)}]"]
        if self.gpio:
            parts.append("gpio=[" + " ".join(
                f"p{i}<-Pin{p}/{'hi' if h else 'lo'}" for i, p, h in self.gpio) + "]")
        if self.gpio_trig:
            parts.append("gpiotrig=[" + " ".join(
                f"t{i}<-Pin{p}/{'hi' if h else 'lo'}" for i, p, h in self.gpio_trig) + "]")
        if self.hostcond:
            parts.append("hostcond=[" + " ".join(
                f"p{i}<-{name(HOST_COND, c)}" + (f"({prm})" if prm else "") + (" auto" if a else "")
                for i, c, prm, a in self.hostcond) + "]")
        if self.enable_ms or self.disable_ms:
            parts.append(f"en={self.enable_ms}ms dis={self.disable_ms}ms")
        return " ".join(parts)


def parse_capability(p: bytes) -> Optional[Capability]:
    """Activation §6.3, positional optional tails (absent tail == zero)."""
    if len(p) < 19:
        return None
    uuid = p[1:17]
    n_pre, n_trig = p[17], p[18]
    i = 19
    trig = list(p[i:i + n_trig])
    i += n_trig

    def take(n: int) -> Optional[bytes]:
        nonlocal i
        if i + n > len(p):
            return None
        b = p[i:i + n]
        i += n
        return b

    gpio, gpio_trig, hostcond = [], [], []
    b = take(1)
    if b is not None:
        for _ in range(b[0]):
            e = take(2)
            if e is None:
                break
            gpio.append((e[0], e[1] & 0x7F, bool(e[1] & 0x80)))
    b = take(1)
    if b is not None:
        for _ in range(b[0]):
            e = take(2)
            if e is None:
                break
            gpio_trig.append((e[0], e[1] & 0x7F, bool(e[1] & 0x80)))
    b = take(1)
    if b is not None:
        for _ in range(b[0]):
            e = take(5)
            if e is None:
                break
            hostcond.append((e[0], e[1], struct.unpack("<H", e[2:4])[0], e[4]))
    en = dis = 0
    b = take(4)
    if b is not None:
        en, dis = struct.unpack("<HH", b)
    return Capability(uuid, n_pre, trig, gpio, gpio_trig, hostcond, en, dis)


@dataclass
class Status:
    state: int
    remaining: int
    last_trigger: int
    fault: int
    precond: list
    n_inferred: bool
    extra: int  # payload_specific byte count


def parse_status(p: bytes, dev: int, ctx: DecodeCtx) -> Optional[Status]:
    """Activation §6.5. Needs n_preconditions from CAPABILITY; if unknown,
    assume no payload_specific bytes and infer n = len - 6."""
    if len(p) < 6:
        return None
    state, rem, trig = p[1], p[2], p[3]
    fault = struct.unpack("<H", p[4:6])[0]
    n = ctx.n_precond.get(dev)
    inferred = n is None
    if inferred:
        n = len(p) - 6
    pre = list(p[6:6 + n])
    extra = max(0, len(p) - 6 - n)
    return Status(state, rem, trig, fault, pre, inferred, extra)


def display_target(t: int) -> str:
    if t <= ACT_DISPLAY_PRECOND_MAX:
        return f"p{t}"
    if ACT_DISPLAY_BANNER_MIN <= t <= ACT_DISPLAY_BANNER_MAX:
        return f"banner{t - ACT_DISPLAY_BANNER_MIN}"
    return f"0x{t:02x}"


def _ascii(b: bytes) -> str:
    return b.decode("ascii", "replace")


def _u16(p: bytes, o: int) -> int:
    return struct.unpack_from("<H", p, o)[0]


def _i16(p: bytes, o: int) -> int:
    return struct.unpack_from("<h", p, o)[0]


def _i32(p: bytes, o: int) -> int:
    return struct.unpack_from("<i", p, o)[0]


def summarize_cfg(f: Frame) -> str:
    p = f.payload
    m = p[0]
    n = CFG_MSG.get(m, f"CFG_0x{m:02x}")
    try:
        if f.pv == PV_BEACON or m == 12:
            return f"VERSION_BEACON min={_u16(p, 1)} max={_u16(p, 3)}"
        if m == 1:
            return (f"{n} class={name(TRAFFIC_LONG, p[1])} ifaces={bits(IFACE_BITS, p[2])} "
                    f"cv={p[3]}..{p[4]} mass={_u16(p, 5)}g")
        if m == 2:
            return (f"{n} ack={name(CFG_ACK, p[1])} id={p[2]:02x} cv={p[3]} "
                    f"host_cv={p[4]}..{p[5]}")
        if m == 3:
            return n
        if m == 4:
            return f'{n} name="{_ascii(p[1:])}"'
        if m == 5:
            warn = p[2] if len(p) > 2 else 0
            return f"{n} flight={name(FLIGHT, p[1])} warn={bits(WARN_BITS, warn)}"
        if m == 6:
            return f"{n} id={p[1]:02x}"
        if m == 7:
            return f"{n} baud={name(BAUD, p[1])}"
        if m == 8:
            return f"{n} ack={name(CFG_ACK, p[1])} baud={name(BAUD, p[2])}"
        if m == 9 or m == 13:
            return n
        if m == 10:
            return (f"{n} mass={_u16(p, 1)}g cg=({_i16(p, 3)},{_i16(p, 5)},{_i16(p, 7)})mm "
                    f"I=({_i32(p, 9)},{_i32(p, 13)},{_i32(p, 17)}) "
                    f"P=({_i32(p, 21)},{_i32(p, 25)},{_i32(p, 29)})g.cm2")
        if m == 11:
            return f"{n} ack={name(CFG_ACK, p[1])} id={p[2]:02x}"
    except (IndexError, struct.error):
        return f"{n} (short payload, {len(p)}B)"
    return f"{n} len={len(p)}"


def summarize_act(f: Frame, ctx: DecodeCtx) -> str:
    p = f.payload
    m = p[0]
    n = ACT_MSG.get(m, f"ACT_0x{m:02x}")
    try:
        if m == 1:
            cap = parse_capability(p)
            if cap is None:
                return f"{n} (short payload, {len(p)}B)"
            return f"{n} uuid={cap.uuid[:4].hex()}.. {cap.short()}"
        if m == 2:
            s = f"{n} {name(ACT_CMD, p[1])}"
            if p[1] == 1 and len(p) > 2:
                s += f" idx={p[2]}"
            return s
        if m == 3:
            st = parse_status(p, f.dev, ctx)
            if st is None:
                return f"{n} (short payload, {len(p)}B)"
            rem = "inf" if st.remaining == 0xFF else str(st.remaining)
            trig = "-" if st.last_trigger == 0xFF else str(st.last_trigger)
            s = f"{n} state={name(ACT_STATE, st.state)} rem={rem} trig={trig} fault={bits(FAULT_BITS, st.fault)}"
            for i, ps in enumerate(st.precond):
                s += f" p{i}={name(PRECOND, ps)}"
            if st.n_inferred and st.precond:
                s += " (n inferred)"
            if st.extra:
                s += f" +{st.extra}B specific"
            return s
        if m == 4:
            return f"{n} cmd={name(ACT_CMD, p[1])} -> {name(ACT_ACK, p[2])} state={name(ACT_STATE, p[3])}"
        if m == 5:
            return f"{n} chars={p[1] or 32} banners={p[2]}"
        if m == 6:
            tlen = p[2]
            text = _ascii(p[3:3 + tlen])
            body = f'"{text}"' if tlen else "(clear)"
            return f"{n} target={display_target(p[1])} {body}"
    except (IndexError, struct.error):
        return f"{n} (short payload, {len(p)}B)"
    return f"{n} len={len(p)}"


def summarize_hmi(f: Frame) -> str:
    p = f.payload
    m = p[0]
    n = HMI_MSG.get(m, f"HMI_0x{m:02x}")
    if m == 4:
        return f"{n} n={len(p) - 1}"
    return f"{n} len={len(p)}"


def class_tag(tt: int) -> str:
    if tt in TRAFFIC:
        return TRAFFIC[tt]
    if 0xF0 <= tt <= 0xFE:
        return "VND"
    return f"T{tt:02x}"


def summarize(f: Frame, ctx: Optional[DecodeCtx] = None) -> Tuple[str, str]:
    """Return (class_tag, one-line text) for the feed."""
    ctx = ctx or DecodeCtx()
    tag = class_tag(f.tt) if f.tt else "???"
    if f.error == "hex":
        return "???", "?? unparseable hex"
    if f.error == "short":
        return tag, f"?? short frame ({len(f.raw)}B)"
    if f.error == "cobs":
        return tag, f"?? bad cobs ({len(f.raw)}B)"
    if f.error == "len":
        return tag, f"?? length mismatch hdr={f.plen} got={len(f.payload)}"
    if f.error == "crc":
        dec_body = None
        try:
            dec_body = cobs_decode(f.raw)
        except CodecError:
            pass
        got = struct.unpack("<H", dec_body[-2:])[0] if dec_body else 0
        calc = crc16_ccitt_false(dec_body[:-2]) if dec_body else 0
        return tag, f"?? bad crc calc={calc:04x} got={got:04x}"
    if f.plen == 0:
        return tag, "heartbeat"
    if f.pv == PV_BEACON:
        return "CFG", summarize_cfg(f)
    if f.tt == 1:
        return tag, summarize_cfg(f)
    if f.tt == 2:
        return tag, summarize_act(f, ctx)
    if f.tt == 3:
        return tag, summarize_hmi(f)
    return tag, f"{name(TRAFFIC_LONG, f.tt, 'TT_0x{:02x}')} msg={f.payload[0]} len={f.plen}"


# ---------------------------------------------------------------------------
# Emulator text records
# ---------------------------------------------------------------------------

RE_KV = re.compile(r"(\w+)=(\S+)")


def parse_kv(line: str) -> Dict[str, str]:
    return dict(RE_KV.findall(line))


def parse_st(line: str) -> Optional[Dict[str, str]]:
    """'#ST armed=1 thr=60 flight=3 power=500 auto=1 aout=auto mv=550 gpio3=auto gpio4=1 run=0'"""
    if not line.startswith("#ST"):
        return None
    return parse_kv(line[3:])


def parse_mon(line: str) -> Optional[Dict[str, str]]:
    """'#MON on board=G071 proto=1 maxenc=264 mask=ff'"""
    if not line.startswith("#MON"):
        return None
    rest = line[4:].split()
    d = parse_kv(line[4:])
    d["on"] = "1" if rest and rest[0] == "on" else "0"
    return d


def parse_drop(line: str) -> Optional[Dict[str, str]]:
    if not line.startswith("#DROP"):
        return None
    return parse_kv(line[5:])


# Legacy text lines: fallback without monitor mode, and the only source of
# host-side lifecycle status (not carried on the wire).
RE_HOST_DEV_STATUS = re.compile(r"^\[host\] device (\d+) -> (\w+)")
RE_STATUS_HOST = re.compile(r"^host: armed=(\d) throttle=(\d+)% flight=(\w+) auto=(on|off)")
RE_STATUS_POWER = re.compile(r"^power: (\d+) W")
RE_STATUS_DEV = re.compile(r"^dev (\d+): state=(\w+) remaining=(\d+) preconds=(\d+)")
RE_STATUS_PRE = re.compile(r"^p(\d+)=(\w+)$")
RE_STAGE = re.compile(r"^\[stage\] (\w+): armed=(\d) throttle=(\d+)% flight=(\w+)")
