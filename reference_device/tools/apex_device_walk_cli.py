#!/usr/bin/env python3
"""Headless device-side walk runner: the reference device tests a host.

    bazel run //reference_device/tools:apex_device_walk -- host_conformance [-v|-q] [--operator ...]

Exit 0 = PASSED, 1 = FAILED/ABORTED (Ctrl-C aborts), 2 = usage / profile / port error.
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "host_emulator", "tools"))
sys.path.insert(0, HERE)

from apex_device_model import DeviceModel  # noqa: E402
from apex_device_walk import Operator  # noqa: E402
from apex_model import drain  # noqa: E402
from apex_walk import WalkError  # noqa: E402
from apex_walk_runner import WalkRunner, format_report, resolve_walk_path  # noqa: E402
from serial_link import (  # noqa: E402
    Line, ReplayLink, SerialLink, add_link_args, ports_by_role, resolve_relative_paths,
)

ARROWS = {"walk": ">>>", "event": "---", "err": "!!!", "sys": "...", "rx": "D>H", "tx": "H>D", "repl": "   "}


def default_walks_dir() -> str:
    return os.path.join(HERE, "walks")   # abspath, not realpath: stay inside a runfiles tree


def fmt(e) -> str:
    ts = time.strftime("%H:%M:%S", time.localtime(e.wall)) + f".{int((e.wall % 1) * 1000):03d}"
    body = f"dev {e.dev:02x}  {e.cls:<4} {e.text}" if e.kind in ("rx", "tx") and e.dev is not None else e.text
    return f"{ts}  {ARROWS.get(e.kind, '   ')}  {body}"


def resolve_ports(args) -> tuple:
    """(device port, host emulator port or None); exits 2 when the device cannot be found."""
    dev_port, host_port = args.port, args.host_port
    want_host = args.operator in ("auto", "emulator") and not host_port
    if not dev_port or want_host:
        roles = ports_by_role()
        if not dev_port:
            devs = [p for p, r in roles.items() if r == "device"]
            if len(devs) != 1:
                sys.stderr.write("could not find exactly one reference device; pass --port <one of>:\n" + "".join(
                    f"  {p}" + (f"  ({r})" if r else "") + "\n" for p, r in roles.items()))
                sys.exit(2)
            dev_port = devs[0]
        if want_host:
            hosts = [p for p, r in roles.items() if r == "host" and p != dev_port]
            host_port = hosts[0] if len(hosts) == 1 else None
    return dev_port, host_port


def main() -> int:
    ap = argparse.ArgumentParser(description="run one device-side walk: the reference device tests a host")
    ap.add_argument("profile", nargs="?", default="host_conformance",
                    help="profile path, or a stem found in the walks directories (default: %(default)s)")
    add_link_args(ap)
    ap.set_defaults(log_dir=os.path.join("logdump", "device"))
    ap.add_argument("--operator", choices=("auto", "emulator", "manual", "none"), default="auto",
                    help="who flies the host (default: %(default)s)")
    ap.add_argument("--host-port", metavar="DEV", help="the host emulator's REPL port, for --operator emulator")
    ap.add_argument("--patience", type=float, default=60.0, metavar="S",
                    help="--operator manual: seconds to wait for each ACTION (default: %(default)g)")
    ap.add_argument("--swap", action="store_true",
                    help="send `uart swap on` first (straight-through APEX UART cable)")
    ap.add_argument("--walks-dir", action="append", default=[], metavar="DIR",
                    help="extra directory searched for profiles (repeatable)")
    ap.add_argument("-v", "--verbose", action="store_true", help="also print frames and REPL replies")
    ap.add_argument("-q", "--quiet", action="store_true", help="print only walk lines")
    ap.add_argument("--report", metavar="FILE",
                    help="write a conformance report (verdict, counts, full run log) to FILE")
    ap.add_argument("--replay", metavar="FILE|DIR",
                    help="run the walk's checks against a session log instead of hardware "
                         "(a directory = its newest .log; pass the --operator the session used)")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier")
    args = ap.parse_args()
    resolve_relative_paths(args, ("log", "log_dir", "walks_dir", "replay", "report"))

    dirs = [*args.walks_dir, default_walks_dir()]
    path = resolve_walk_path(args.profile, dirs)
    if path is None:
        sys.stderr.write(f"profile not found: {args.profile} (searched cwd and {', '.join(dirs)})\n")
        return 2

    host_link = None
    if args.replay and os.path.isdir(args.replay):
        logs = sorted(glob.glob(os.path.join(args.replay, "*.log")), key=os.path.getmtime)
        if not logs:
            sys.stderr.write(f"no .log files in {args.replay}\n")
            return 2
        args.replay = logs[-1]
    if args.replay:
        link = ReplayLink(args.replay, speed=args.speed)
        args.no_mon = True
        op = Operator("none" if args.operator == "none" else "manual" if args.operator == "manual" else "replay",
                      patience=args.patience)
    else:
        dev_port, host_port = resolve_ports(args)
        if args.operator == "emulator" and not host_port:
            sys.stderr.write("--operator emulator: no host emulator found; pass --host-port\n")
            return 2
        log_path = None
        if not args.no_log:
            log_path = args.log or os.path.join(args.log_dir, time.strftime("apex_device_walk_%Y%m%d-%H%M%S.log"))
        try:
            link = SerialLink(dev_port, args.baud, send_mon=not args.no_mon, log_path=log_path)
            if args.operator in ("auto", "emulator") and host_port:
                host_link = SerialLink(host_port, args.baud, send_mon=False)
        except (RuntimeError, OSError) as e:
            sys.stderr.write(f"{e}\n")
            return 2
        link.lines.put(Line(time.monotonic(), time.time(), "sys", f"logging to {log_path or '(disabled)'}"))
        if host_link is not None:
            op = Operator("emulator", host_link)
        else:
            op = Operator("manual" if args.operator == "manual" else "none", patience=args.patience)
        link.annotate("sys", f"device on {dev_port}; operator: {op.mode}"
                      + (f" (host emulator on {host_port})" if host_link is not None else ""))

    model = DeviceModel()
    runner = WalkRunner(link, model, no_mon=args.no_mon, extras={"operator": op})
    shown = {"walk"} if args.quiet else ({"walk", "event", "err", "sys"} | ({"rx", "tx", "repl"} if args.verbose else set()))
    log_lines: list = []

    def pump() -> None:
        # Forward the host emulator's events so the model sees its lifecycle reports.
        while host_link is not None and not host_link.lines.empty():
            ln = host_link.lines.get_nowait()
            if ln.kind == "event":
                link.annotate("event", ln.text)
        for e in drain(link.lines, model):
            line = fmt(e)
            log_lines.append(line)
            if e.kind in shown:
                print(line, flush=True)

    link.start()
    if host_link is not None:
        host_link.start()
    rc = 1
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not (link.connected and (args.no_mon or model.host.mon_on)):
            pump()
            time.sleep(0.02)
        if args.replay:
            link.connected = True
        if not link.connected:
            sys.stderr.write("no link to the board\n")
            return 2
        if not args.replay and model.role != "device":
            sys.stderr.write("the board on this port did not answer `mon on` as the reference device "
                             "(a device-side walk needs //reference_device firmware with monitor mode)\n")
            return 2
        if args.swap and not args.replay:
            link.send("uart swap on")
        try:
            runner.start(path)
        except WalkError as e:
            sys.stderr.write(f"{e}\n")
            return 2
        while runner.running:
            pump()
            time.sleep(0.02)
        runner.join(1.0)
        pump()
        rc = 0 if runner.status.state == "PASSED" else 1
    except KeyboardInterrupt:
        runner.abort()
        runner.join(1.0)
        pump()
        rc = 1
    finally:
        if args.report and runner.status.state in ("PASSED", "FAILED", "ABORTED"):
            try:
                os.makedirs(os.path.dirname(os.path.abspath(args.report)) or ".", exist_ok=True)
                with open(args.report, "w", encoding="utf-8") as fh:
                    fh.write(format_report(runner.status, runner.checks, log_lines))
                print(f"report written to {args.report}", flush=True)
            except OSError as e:
                sys.stderr.write(f"could not write report {args.report}: {e}\n")
        if not args.replay:
            if runner.status.state in ("FAILED", "ABORTED"):
                # A walk that stopped early must not leave the device mute or eating ACKs.
                link.send("txmute off")
                link.send("ackdrop 0")
            if model.host.mon_on and not args.no_mon:
                link.send("mon off")
            link.flush_pending(1.0)
        link.stop()
        if host_link is not None:
            host_link.stop()
    return rc


if __name__ == "__main__":
    sys.exit(main())
