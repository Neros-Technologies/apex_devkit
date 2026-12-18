"""Serial transport for the dashboard: the emulator REPL on the ST-Link VCP.

Yields classified lines: 'rec' (#-records), 'event' ([host]/[run]/...), 'repl',
'sys'. Normalising and one-command-in-flight pacing follow the REPL bracket and
128-byte ring rules in host_emulator/README.md, "Monitor mode".
"""

from __future__ import annotations

import argparse
import glob
import os
import queue
import sys
import threading
import time
from dataclasses import dataclass
from typing import List, Optional

try:
    import serial  # pyserial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover - reported to the user at startup
    serial = None
    list_ports = None

PROMPT = b"apex> "
ERASE = b"\x1b[K"
CMD_TIMEOUT_S = 0.30
RECONNECT_S = 1.0


@dataclass
class Line:
    t: float        # time.monotonic() at receipt
    wall: float     # time.time() at receipt
    kind: str       # 'rec' | 'event' | 'repl' | 'sys'
    text: str


def classify(text: str) -> str:
    if text.startswith("#"):
        return "rec"
    if text.startswith("["):
        return "event"
    return "repl"


def normalise(raw: bytes, inflight: Optional[str] = None) -> Optional[str]:
    """One raw REPL row -> its text, or None for noise (prompts, echo, empty)."""
    seg = raw.rsplit(ERASE, 1)[-1]
    s = seg.replace(b"\r", b"").decode("ascii", "replace")
    while s.startswith("apex> "):
        s = s[6:]
    s = s.strip()
    if not s:
        return None
    if inflight is not None and s == inflight:
        return None
    # Pre-fix firmware glued the echoed command to a bracketed line; peel it off.
    if inflight and s.startswith(inflight) and s[len(inflight):len(inflight) + 1] in ("[", "#"):
        s = s[len(inflight):]
    return s


# ---------------------------------------------------------------------------
# Port discovery
# ---------------------------------------------------------------------------

STLINK_VID = 0x0483
PORT_GLOBS = ("/dev/cu.usbmodem*", "/dev/tty.usbmodem*", "/dev/ttyACM*", "/dev/serial/by-id/*STLink*")


def candidate_ports() -> List[str]:
    found: List[str] = []
    seen: set = set()   # realpaths already added — a by-id symlink and its /dev node are one port

    def add(dev: str) -> None:
        key = os.path.realpath(dev)
        if key in seen:
            return
        seen.add(key)
        found.append(dev)

    if list_ports is not None:
        for p in list_ports.comports():
            dev = p.device
            if p.vid == STLINK_VID or any(glob.fnmatch.fnmatch(dev, g) for g in PORT_GLOBS):
                add(dev)
    for g in PORT_GLOBS:
        for dev in glob.glob(g):
            add(dev)
    # On macOS prefer the callout (cu.*) node over the dial-in (tty.*) twin.
    if sys.platform == "darwin":
        cu = [d for d in found if d.startswith("/dev/cu.")]
        if cu:
            found = cu + [d for d in found if d not in cu and
                          d.replace("/dev/tty.", "/dev/cu.") not in cu]
    return found


# ---------------------------------------------------------------------------
# Link base
# ---------------------------------------------------------------------------

class BaseLink:
    """Interface shared by the live serial link and the replay link."""

    def __init__(self) -> None:
        self.lines: "queue.Queue[Line]" = queue.Queue()
        self.connected = False
        self.passive = False       # replay link: sends are not delivered
        self.port_name = "-"
        self._log = None
        self._log_lock = threading.Lock()   # _emit runs from the read thread and the walk thread

    def start(self) -> None:
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    def send(self, cmd: str) -> None:
        raise NotImplementedError

    # -- helpers -----------------------------------------------------------
    def _emit(self, kind: str, text: str, wall: Optional[float] = None) -> None:
        ln = Line(time.monotonic(), wall if wall is not None else time.time(), kind, text)
        self.lines.put(ln)
        if self._log is not None:
            ts = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ln.wall))
            ms = int((ln.wall % 1) * 1000)
            try:
                with self._log_lock:   # keep concurrent writers' lines from interleaving
                    self._log.write(f"{ts}.{ms:03d} {kind} {text}\n")
                    self._log.flush()
            except OSError:
                pass

    def annotate(self, kind: str, text: str) -> None:
        """Inject a locally generated line (e.g. a walk step) into the feed and the session log."""
        self._emit(kind, text)

    def open_log(self, path: Optional[str]) -> None:
        if path:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            self._log = open(path, "a", encoding="utf-8")

    def close_log(self) -> None:
        if self._log is not None:
            try:
                self._log.close()
            finally:
                self._log = None


# ---------------------------------------------------------------------------
# Live serial link
# ---------------------------------------------------------------------------

class SerialLink(BaseLink):
    def __init__(self, port: str, baud: int = 115200, send_mon: bool = True,
                 log_path: Optional[str] = None) -> None:
        super().__init__()
        if serial is None:
            raise RuntimeError("pyserial is not installed: pip install -r tools/requirements.txt")
        self.port_name = port
        self.baud = baud
        self.send_mon = send_mon
        self.open_log(log_path)
        self._cmdq: "queue.Queue[str]" = queue.Queue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="apex-serial", daemon=True)
        self._ser = None
        self._sent_total = 0

    # -- public ------------------------------------------------------------
    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self.close_log()

    def send(self, cmd: str) -> None:
        self._cmdq.put(cmd)

    def flush_pending(self, timeout: float = 0.5) -> None:
        """Wait (bounded) for the queue to drain — used on quit for `mon off`."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and (not self._cmdq.empty() or self._inflight):
            time.sleep(0.02)

    # -- thread ------------------------------------------------------------
    def _open(self) -> bool:
        try:
            self._ser = serial.Serial(self.port_name, self.baud, timeout=0.05, write_timeout=0.5)
            self._ser.reset_input_buffer()
            return True
        except (serial.SerialException, OSError) as e:
            self._ser = None
            self._last_err = str(e)
            return False

    def _connect_sequence(self) -> None:
        # Drain anything the queue held from before the (re)connect, then seed.
        while not self._cmdq.empty():
            try:
                self._cmdq.get_nowait()
            except queue.Empty:
                break
        self._cmdq.put("")          # bare CR -> fresh prompt
        if self.send_mon:
            self._cmdq.put("mon on")
        self._cmdq.put("status")

    def _run(self) -> None:
        buf = bytearray()
        self._inflight: Optional[str] = None
        deadline = 0.0
        prompt_seen = False
        echo_seen = False
        self._last_err = ""
        was_connected = False

        while not self._stop.is_set():
            if self._ser is None:
                if self._open():
                    self.connected = True
                    was_connected = True
                    buf.clear()
                    self._inflight = None
                    self._emit("sys", f"connected {self.port_name} @ {self.baud}")
                    self._connect_sequence()
                else:
                    if was_connected or not self.connected:
                        self.connected = False
                    # Only nag once per second.
                    self._emit("sys", f"waiting for {self.port_name}: {self._last_err.splitlines()[0] if self._last_err else 'not found'}")
                    self._stop.wait(RECONNECT_S)
                    continue

            try:
                n = self._ser.in_waiting
                data = self._ser.read(n if n else 1)
            except (serial.SerialException, OSError) as e:
                self._emit("sys", f"disconnected: {e}")
                self.connected = False
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
                continue

            if data:
                buf += data
                while True:
                    nl = buf.find(b"\n")
                    if nl < 0:
                        break
                    raw = bytes(buf[:nl])
                    del buf[:nl + 1]
                    # The echoed command arrives as its own row; consume it.
                    if self._inflight is not None:
                        seg = raw.rsplit(ERASE, 1)[-1].replace(b"\r", b"")
                        while seg.startswith(PROMPT):
                            seg = seg[len(PROMPT):]
                        if seg.strip() == self._inflight.encode("ascii", "replace"):
                            echo_seen = True
                            continue
                    text = normalise(raw, self._inflight)
                    if text is None:
                        continue
                    self._emit(classify(text), text)
                # Prompt detection on the residual (no newline follows a prompt).
                tail = bytes(buf).rsplit(ERASE, 1)[-1].replace(b"\r", b"")
                if tail.endswith(PROMPT):
                    prompt_seen = True

            now = time.monotonic()
            if self._inflight is not None:
                # A bare CR (empty command) produces no echo row, only a prompt.
                if (prompt_seen and (echo_seen or self._inflight == "")) or now > deadline:
                    self._inflight = None
            if self._inflight is None and not self._cmdq.empty():
                try:
                    cmd = self._cmdq.get_nowait()
                except queue.Empty:
                    cmd = None
                if cmd is not None:
                    try:
                        self._ser.write(cmd.encode("ascii", "replace") + b"\r")
                        self._sent_total += 1
                    except (serial.SerialException, OSError) as e:
                        self._emit("sys", f"write failed: {e}")
                        continue
                    self._inflight = cmd
                    deadline = now + CMD_TIMEOUT_S
                    prompt_seen = False
                    echo_seen = False
                    if cmd:
                        self._emit("sys", f"> {cmd}")

        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Replay link (from a --log file)
# ---------------------------------------------------------------------------

class ReplayLink(BaseLink):
    """Replays a --log file with its original timing (scaled by `speed`)."""

    def __init__(self, path: str, speed: float = 1.0, loop: bool = False) -> None:
        super().__init__()
        self.port_name = f"replay:{os.path.basename(path)}"
        self.passive = True
        self.path = path
        self.speed = max(0.01, speed)
        self.loop = loop
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="apex-replay", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)

    def send(self, cmd: str) -> None:
        if cmd:
            self._emit("sys", f"replay: would send '{cmd}'")

    def flush_pending(self, timeout: float = 0.0) -> None:
        return

    @staticmethod
    def _parse(line: str):
        # "2026-09-16T12:03:44.123 kind text..."
        parts = line.rstrip("\n").split(" ", 2)
        if len(parts) < 3:
            return None
        ts, kind, text = parts
        try:
            base = time.mktime(time.strptime(ts[:19], "%Y-%m-%dT%H:%M:%S"))
            frac = float("0" + ts[19:]) if len(ts) > 19 else 0.0
        except ValueError:
            return None
        return base + frac, kind, text

    def _run(self) -> None:
        self.connected = True
        while not self._stop.is_set():
            try:
                with open(self.path, "r", encoding="utf-8") as fh:
                    rows = [r for r in (self._parse(l) for l in fh) if r]
            except OSError as e:
                self._emit("sys", f"replay: cannot open {self.path}: {e}")
                return
            if not rows:
                self._emit("sys", "replay: file has no parseable lines")
                return
            self._emit("sys", f"replay: {len(rows)} lines from {self.path} x{self.speed:g}")
            prev = rows[0][0]
            for wall, kind, text in rows:
                if self._stop.is_set():
                    return
                dt = max(0.0, (wall - prev)) / self.speed
                if dt:
                    self._stop.wait(min(dt, 2.0))
                prev = wall
                if kind == "sys" and text.startswith("connected"):
                    pass
                self._emit(kind, text)
            if not self.loop:
                self._emit("sys", "replay: end of file")
                return


# ---------------------------------------------------------------------------
# Argument parsing and link setup shared by the tools
# ---------------------------------------------------------------------------

def add_link_args(ap: argparse.ArgumentParser) -> None:
    ap.add_argument("--port", help="serial port (default: auto-detect the ST-Link VCP)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--log-dir", default="logdump",
                    help="directory for the stamped per-session log, e.g. apex_host_<YYYYmmdd-HHMMSS>.log (default: %(default)s)")
    ap.add_argument("--log", metavar="FILE", help="log to this exact file instead of a stamped one in --log-dir")
    ap.add_argument("--no-log", action="store_true", help="do not write a session log")
    ap.add_argument("--no-mon", action="store_true", help="do not send `mon on` (old firmware)")


def resolve_relative_paths(args: argparse.Namespace, names) -> None:
    """Under `bazel run` cwd is the runfiles tree; resolve relative paths from the caller's directory."""
    wd = os.environ.get("BUILD_WORKING_DIRECTORY")
    if not wd:
        return
    for attr in names:
        v = getattr(args, attr, None)
        if isinstance(v, list):
            setattr(args, attr, [p if os.path.isabs(p) else os.path.join(wd, p) for p in v])
        elif v and not os.path.isabs(v):
            setattr(args, attr, os.path.join(wd, v))


def probe_role(port: str, baud: int = 115200, timeout: float = 0.6) -> Optional[str]:
    """Ask the board on `port` what it is ('host', 'device', or None) with
    `mon status`: only the reference device's `#MON` reply carries `role=device`."""
    if serial is None:
        return None
    try:
        with serial.Serial(port, baud, timeout=0.05, write_timeout=0.5) as ser:
            ser.reset_input_buffer()
            ser.write(b"\rmon status\r")
            buf = bytearray()
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                buf += ser.read(256)
                for raw in bytes(buf).split(b"\n"):
                    text = normalise(raw)
                    if text and text.startswith("#MON"):
                        return "device" if "role=device" in text else "host"
    except (serial.SerialException, OSError):
        return None
    return None


def ports_by_role() -> dict:
    """{port: 'host' | 'device' | None} for every candidate port (one probe each)."""
    return {c: probe_role(c) for c in candidate_ports()}


def pick_port(explicit: Optional[str], role: Optional[str] = None) -> str:
    """Explicit port, or the single ST-Link candidate, or the one candidate
    that answers as `role` ('host' | 'device'); otherwise explain and exit 2."""
    if explicit:
        return explicit
    cands = candidate_ports()
    if len(cands) == 1:
        return cands[0]
    if not cands:
        sys.stderr.write("no ST-Link VCP found (looked for /dev/cu.usbmodem*, /dev/ttyACM*, VID 0483).\n"
                         "Plug the NUCLEO in via its ST-Link micro-USB, or pass --port.\n")
        sys.exit(2)
    roles = {c: probe_role(c) for c in cands} if role else {}
    match = [c for c in cands if roles.get(c) == role]
    if len(match) == 1:
        return match[0]
    what = f"; none answered as the APEX {role}" if role and not match else ""
    sys.stderr.write(f"several candidate ports{what}; pass --port <one of>:\n" + "".join(
        f"  {c}" + (f"  ({roles[c]})" if roles.get(c) else "") + "\n" for c in cands))
    sys.exit(2)


def open_link(args: argparse.Namespace, role: str = "host", log_prefix: str = "apex_host"):
    """SerialLink from add_link_args() options, plus the stamped session-log path (or None)."""
    log_path = None
    if not args.no_log:
        log_path = args.log or os.path.join(args.log_dir, time.strftime(f"{log_prefix}_%Y%m%d-%H%M%S.log"))
    link = SerialLink(pick_port(args.port, role), args.baud, send_mon=not args.no_mon, log_path=log_path)
    link.lines.put(Line(time.monotonic(), time.time(), "sys", f"logging to {log_path or '(disabled)'}"))
    return link, log_path
