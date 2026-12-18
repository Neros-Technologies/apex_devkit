"""End-to-end run of walks/host_conformance.py against a scripted bench.

FakeBench plays the reference device's REPL and a host on its APEX UART.
Its quirks are host faults; each makes the matching check fail or warn.

    bazel test //reference_device/tools:test_host_walk
"""

import os
import struct
import sys
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "host_emulator", "tools"))
sys.path.insert(0, HERE)

import apex_codec as codec  # noqa: E402
import apex_walk_runner as runner_mod  # noqa: E402
from apex_device_model import DeviceModel  # noqa: E402
from apex_device_walk import Operator  # noqa: E402
from apex_model import drain  # noqa: E402
from apex_walk_runner import WalkRunner  # noqa: E402
from serial_link import BaseLink  # noqa: E402

WALK = os.path.join(HERE, "walks", "host_conformance.py")

STANDBY, VALIDATING, READY, ENABLING, ENABLED, DISABLING, EXECUTING, EXHAUSTED, FAULT = 1, 2, 3, 4, 5, 6, 7, 8, 255
NOT_STARTED, RUNNING, VALID = 0, 1, 2
ACCEPTED, REJ_WRONG_STATE, REJ_BAD_INDEX, REJ_BUSY = 0, 1, 2, 6
DISCOVERING, PROVISIONAL, CONNECTED = 0, 1, 2
CMD_START, CMD_ENABLE, CMD_DISABLE, CMD_TRIGGER = 1, 2, 3, 4

# Walk timing constants shrunk for the test (the bench's host watchdog is short too).
FAST = dict(STEADY_S=2.6, QUIET_S=0.5, SILENCE_S=4.0, STALE_S=4.0, HOLD_S=1.3, RETX_S=1.0,
            RECOVER_S=4.0, DISCOVER_S=5.0)
HOST_WATCHDOG_S = 1.6
FAULT_RECYCLE_S = 0.8
RETX_S = 0.3


class FakeBench(BaseLink):
    """The reference device's REPL (this link) wired to a scripted host, on a 20 ms tick."""

    def __init__(self, **quirks):
        super().__init__()
        self.q = dict(no_hooks=False, no_retx=False, beacon_in_session=False, slow_host_state=False,
                      starts_prompted=False, restarts_after_reenum=False, no_reactive_reset=False,
                      no_expended=False, never_drops_silent=False, no_display_info=False, class_ver=1,
                      deaf=False)
        self.q.update(quirks)
        self.sent = []
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.timers = []
        # device
        self.walk_profile = False
        self.staged = []
        self.dirty = False
        self.link = DISCOVERING
        self.dev_id = 1
        self.mute = False
        self.ackdrop = 0
        self.flight_seen = None
        self.pin4 = 0
        self.pin_since = 0.0
        self.last_status = 0.0
        self.last_ds = None
        self.mon = False
        self.fresh()
        # host
        self.h = dict(armed=0, thr=0, flight=1, auto=1)
        self.slot = None            # dict(id, status, last_rx, fault_t, cap, has_status, pre, started)
        self.next_id = 2
        self.pending = {}           # cmd -> [t, attempts, arg]
        self.last_host_state = 0.0
        self.last_beacon = 0.0
        self.last_reactive = 0.0

    # -- link API ------------------------------------------------------------
    def start(self):
        self.connected = True
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(1.0)

    def flush_pending(self, timeout=0.0):
        pass

    def after(self, delay, fn):
        self.timers.append((time.time() + delay, fn))

    # -- wire ------------------------------------------------------------------
    def dtx(self, tt, dev, payload, pv=1):
        """Device -> host."""
        payload = bytes(payload)
        if self.mute:
            return
        if self.ackdrop and tt == 2 and payload[:1] == b"\x04":
            self.ackdrop -= 1
            return
        if self.mon:
            self._emit("rec", "#TX " + codec.build_frame(pv, tt, dev, payload).hex())
        self.host_rx(tt, dev, payload, pv)

    def htx(self, tt, dev, payload, pv=1):
        """Host -> device."""
        payload = bytes(payload)
        if self.mon:
            self._emit("rec", "#RX " + codec.build_frame(pv, tt, dev, payload).hex())
        self.dev_rx(tt, dev, payload, pv)

    def ds(self):
        fl = "-" if self.flight_seen is None else str(self.flight_seen)
        line = (f"#DS link={self.link} id={self.dev_id} state={self.state} rem={self.rem} fault={self.fault:04x} "
                f"trig={self.trig} pre={''.join(str(p) for p in self.pre) or '-'} pin3=0 pin4={self.pin4} "
                f"flight={fl} warn=00 dirty={int(self.dirty)} mute={int(self.mute)}")
        if self.mon and line != self.last_ds:
            self.last_ds = line
            self._emit("rec", line)

    def host_event(self, text):
        self._emit("event", f"[host] {text}")   # what the tool forwards from the emulator's REPL

    # -- device ------------------------------------------------------------------
    def fresh(self):
        n = 6 if self.walk_profile else 3
        self.state, self.pre, self.rem, self.fault, self.trig = STANDBY, [NOT_STARTED] * n, 2 if self.walk_profile else 3, 0, 255

    def status(self):
        self.dtx(2, self.dev_id, [3, self.state, self.rem, self.trig] + list(struct.pack("<H", self.fault)) + self.pre)
        self.last_status = time.time()

    def set_state(self, s):
        if s != self.state:
            self.state = s
            self.status()

    def capability(self):
        if self.walk_profile:
            binds = [(1, 6, 0, 1), (2, 7, 30, 1), (3, 5, 0, 1), (4, 5, 0, 0), (5, 255, 0, 1)]
            gpio = [(3, 0x84)]
        else:
            binds = [(1, 7, 5, 1), (2, 5, 0, 1)]
            gpio = [(1, 0x83), (2, 0x84)]
        cap = [1] + [0x5E] * 16 + [len(self.pre), 2, 1, 2] + [len(gpio)] + [b for g in gpio for b in g] + [0] + [len(binds)]
        for idx, cond, param, auto in binds:
            cap += [idx, cond] + list(struct.pack("<H", param)) + [auto]
        return cap + list(struct.pack("<HH", 400, 300))

    def begin_discovery(self):
        self.link, self.dev_id, self.flight_seen = DISCOVERING, 1, None
        if self.state in (ENABLED, ENABLING):
            self.state = READY

        def hello():
            if self.link != DISCOVERING:
                return
            self.dtx(1, 0xFF, [12, 1, 0, 1, 0], pv=0xFF)
            self.dtx(1, 1, [1, 2, 0x02, 1, 1] + list(struct.pack("<H", 250)))
            self.after(0.5, hello)     # retry until the host answers
        self.after(0.05, hello)

    def rebuild(self):
        if self.link == CONNECTED:
            self.dtx(1, self.dev_id, [13])
        self.fresh()
        self.begin_discovery()

    def validate(self, idx):
        if idx < len(self.pre) and self.pre[idx] == RUNNING:
            self.pre[idx] = VALID
            self.settle()

    def settle(self):
        if self.state == VALIDATING and all(p == VALID for p in self.pre):
            self.set_state(READY)
        elif self.link == CONNECTED:
            self.status()

    def start_pre(self, idx):
        if self.pre[idx] != NOT_STARTED:
            return
        self.pre[idx] = RUNNING
        timed = idx == 0 or (self.walk_profile and idx in (1, 2))
        if timed:
            self.after(0.2, lambda: self.validate(idx))
        if self.link == CONNECTED:
            self.status()

    def ack(self, cmd, result):
        self.dtx(2, self.dev_id, [4, cmd, result, self.state])

    def fire(self, source):
        self.rem -= 1
        self.trig = source
        self.set_state(EXECUTING)
        self.after(0.3, lambda: self.set_state(EXHAUSTED if self.rem == 0 else ENABLED))

    def dev_command(self, cmd, arg):
        if cmd == CMD_START:
            if arg is None or arg >= len(self.pre):
                return self.ack(cmd, REJ_BAD_INDEX)
            if self.state not in (STANDBY, VALIDATING, READY):
                return self.ack(cmd, REJ_WRONG_STATE)
            self.ack(cmd, ACCEPTED)
            self.start_pre(arg)
        elif cmd == CMD_ENABLE:
            if self.state == READY:
                self.ack(cmd, ACCEPTED)
                self.set_state(ENABLING)
                self.after(0.2, lambda: self.set_state(ENABLED) if self.state == ENABLING else None)
            else:
                self.ack(cmd, ACCEPTED if self.state in (ENABLED, ENABLING) else REJ_WRONG_STATE)
        elif cmd == CMD_DISABLE:
            if self.state in (ENABLED, ENABLING):
                self.ack(cmd, ACCEPTED)
                self.set_state(DISABLING)
                self.after(0.15, lambda: self.set_state(READY) if self.state == DISABLING else None)
            else:
                self.ack(cmd, REJ_WRONG_STATE)
        elif cmd == CMD_TRIGGER:
            if self.state == EXECUTING:
                self.ack(cmd, REJ_BUSY)
            elif self.state == ENABLED and self.rem > 0:
                self.ack(cmd, ACCEPTED)
                self.fire(0)
            else:
                self.ack(cmd, REJ_WRONG_STATE)

    def dev_rx(self, tt, dev, p, pv):
        if pv == codec.PV_BEACON or not p:
            return
        m = p[0]
        if dev == 0xFF:
            if tt == 1 and m == 5 and self.link == CONNECTED:
                self.flight_seen = p[1]
            elif tt == 1 and m == 13 and self.link == CONNECTED:
                self.begin_discovery()
            return
        if dev == 1 and self.link != CONNECTED and tt == 1:
            if m == 2 and p[1] == 0x04:
                self.link = PROVISIONAL
            elif m == 9:
                self.dtx(1, 1, [10] + list(struct.pack("<H", 250)) + [0] * 30)
            elif m in (2, 11) and p[1] == 0 and p[2]:
                self.link, self.dev_id = CONNECTED, p[2]
                self.dtx(1, self.dev_id, [6, self.dev_id])
                self.dtx(2, self.dev_id, self.capability())
                if self.state == STANDBY:
                    self.state = VALIDATING
                    self.after(0.1, lambda: self.start_pre(0))
                self.status()
            return
        if dev != self.dev_id or self.link != CONNECTED:
            return
        if tt == 1 and m == 13:
            self.begin_discovery()
        elif tt == 2 and m == 2 and len(p) >= 2:
            self.dev_command(p[1], p[2] if len(p) >= 3 else None)

    # -- device REPL ---------------------------------------------------------------
    def send(self, cmd):
        with self._lock:
            self.sent.append(cmd)
            reply = self._repl(cmd.split())
            if reply:
                self._emit("repl", reply)
            self.ds()

    def _repl(self, a):
        if not a:
            return None
        c = a[0]
        if c == "mon":
            if a[1:] == ["on"]:
                self.mon = True
                self._emit("rec", "#MON on role=device board=FAKE proto=1 maxenc=264")
                self.last_ds = None
            elif a[1:] == ["off"]:
                self.mon = False
            return None
        if c in ("txmute", "ackdrop") and self.q["no_hooks"]:
            return f"?? unknown command '{c}' (try help)"
        if c == "txmute":
            self.mute = a[1] == "on"
            return "APEX TX muted" if self.mute else "APEX TX live"
        if c == "ackdrop":
            self.ackdrop = int(a[1])
            return f"dropping the next {self.ackdrop} ACK(s)"
        if c in ("pre", "set", "preset") and len(a) > 1:
            self.staged.append(a)
            self.dirty = True
            return None
        if c == "apply":
            self.walk_profile = any(x[:2] == ["pre", "add"] for x in self.staged) and not any(x[0] == "preset" for x in self.staged[-1:])
            self.staged, self.dirty = [], False
            self.rebuild()
            return f"applied: {len(self.pre)} precondition(s); re-enumerating"
        if c == "rearm":
            self.rebuild()
            return "rearmed: fresh activation state; re-enumerating"
        if c == "reenum":
            if self.link != CONNECTED:
                return "?? no session to re-enumerate"
            self.dtx(1, self.dev_id, [13])
            self.begin_discovery()
            return "ok"
        if c in ("start", "pass"):
            i = int(a[1])
            if i >= len(self.pre):
                return f"?? usage: {c} <precondition index>"
            if c == "start":
                self.start_pre(i)
            else:
                self.pre[i] = VALID
                self.settle()
            return "ok"
        if c == "fault":
            self.fault = int(a[1], 16) if len(a) > 1 else 0x10
            self.set_state(FAULT)
            return "ok (rearm to clear)"
        return None

    # -- host ----------------------------------------------------------------------
    def host_cmd(self, cmd, arg=None):
        if self.slot is None:
            return
        self.pending[cmd] = [time.time(), 1, arg]   # before the send: the ACK comes back synchronously
        self.htx(2, self.slot["id"], [2, cmd] + ([arg] if arg is not None else []))

    def host_rx(self, tt, dev, p, pv):
        if self.q["deaf"] or pv == codec.PV_BEACON:
            return
        now = time.time()
        m = p[0] if p else -1
        s = self.slot
        if dev == 1:
            if tt != 1:
                return
            if m == 1:                                              # DEVICE_INFO
                if s is not None and s["status"] in ("FAULT", "EXPENDED"):
                    self.slot = s = None
                if s is None:
                    cv = self.q["class_ver"]
                    self.htx(1, 1, [2, 0x04, 0, cv, 1, 1])          # ACK_PROVISIONAL
                    self.htx(1, 1, [9])                             # PHYS_REQUEST
            elif m == 10 and s is None:                             # PHYS_INFO
                nid = self.next_id
                self.next_id += 1
                self.slot = dict(id=nid, status="PROVISIONAL", last_rx=now, fault_t=0.0, cap=False,
                                 has_status=False, pre=[], started=set())
                self.htx(1, 1, [11, 0x00, nid])                     # PHYS_ACK OK + id
            return
        if s is None or dev != s["id"]:
            if not self.q["no_reactive_reset"] and now - self.last_reactive >= 1.0:
                self.last_reactive = now
                self.htx(1, dev, [13])                              # reactive RESET_REQUEST
            return
        if s["status"] == "FAULT":
            return                                                  # held until recycled
        s["last_rx"] = now
        if tt == 1 and m == 6 and s["status"] == "PROVISIONAL":
            s["status"] = "CONNECTED"
            self.host_event(f"device {dev} -> CONNECTED")
        elif tt == 1 and m == 13:
            self.host_event(f"device {dev} -> UNKNOWN")
            self.slot = None
            self.pending.clear()
        elif tt == 2 and m == 1:
            s["cap"], s["has_status"], s["started"] = True, False, set()
            if not self.q["no_display_info"]:
                self.htx(2, dev, [5, 10, 1])                        # HOST_DISPLAY_INFO
        elif tt == 2 and m == 3 and len(p) >= 6:
            s["has_status"], s["pre"], s["state"] = True, list(p[6:]), p[1]
            if p[1] == EXHAUSTED and s["status"] == "CONNECTED" and not self.q["no_expended"]:
                s["status"] = "EXPENDED"
                self.host_event(f"device {dev} -> EXPENDED")
        elif tt == 2 and m == 4 and len(p) >= 2:
            self.pending.pop(p[1], None)

    def host_tick(self, now):
        s, h = self.slot, self.h
        period = 2.2 if self.q["slow_host_state"] else 1.0
        if now - self.last_host_state >= period:
            self.last_host_state = now
            self.htx(1, 0xFF, [5, h["flight"], 0])
        unlinked = s is None or s["status"] in ("FAULT", "EXPENDED")
        if (unlinked or self.q["beacon_in_session"]) and now - self.last_beacon >= 0.5:
            self.last_beacon = now
            self.htx(1, 0xFF, [12, 1, 0, 1, 0], pv=0xFF)
        if s is None:
            return
        if s["status"] == "CONNECTED" and now - s["last_rx"] >= HOST_WATCHDOG_S and not self.q["never_drops_silent"]:
            s["status"], s["fault_t"] = "FAULT", now
            self.host_event(f"device {s['id']} -> FAULT")
        elif s["status"] == "FAULT" and now - s["fault_t"] >= FAULT_RECYCLE_S:
            self.slot = None
            return
        if s["status"] == "CONNECTED" and s["cap"] and h["auto"] and self.walk_profile:
            met = {1: h["armed"], 2: h["armed"] and h["thr"] >= 30, 3: h["flight"] == 3}
            if self.q["starts_prompted"]:
                met[4] = h["flight"] == 3
            for idx, ok in met.items():
                if not ok or idx in s["started"]:
                    continue
                if self.q["restarts_after_reenum"]:
                    known = NOT_STARTED
                elif not s["has_status"]:
                    continue
                else:
                    known = s["pre"][idx] if idx < len(s["pre"]) else NOT_STARTED
                if known == NOT_STARTED:
                    s["started"].add(idx)
                    self.host_cmd(CMD_START, idx)
        for cmd, (t, attempts, arg) in list(self.pending.items()):
            if now - t < RETX_S:
                continue
            if self.q["no_retx"] or attempts >= 3:
                del self.pending[cmd]
            else:
                self.pending[cmd] = [now, attempts + 1, arg]
                self.htx(2, s["id"], [2, cmd] + ([arg] if arg is not None else []))
        # Connector Pin 4: driven while armed and the bound precondition is Running / Valid.
        pin = int(bool(h["armed"]) and self.walk_profile and len(self.pre) > 3 and self.pre[3] in (RUNNING, VALID)
                  and s["status"] == "CONNECTED")
        self.pin4 = pin
        if pin and self.pre[3] == RUNNING:              # level held for 100 ms -> Valid
            self.pin_since = self.pin_since or now
            if now - self.pin_since >= 0.1:
                self.validate(3)
        else:
            self.pin_since = 0.0

    def host_repl(self, cmd):
        """The host emulator's REPL: what the operator link sends."""
        with self._lock:
            a, h = cmd.split(), self.h
            if not a:
                return
            if a[0] == "auto":
                h["auto"] = int(a[1] == "on")
            elif a[0] == "throttle":
                h["thr"] = int(a[1])
            elif a[0] == "stage":
                h["armed"], thr, h["flight"] = {"standby": (0, 0, 1), "gnd": (1, 0, 2), "throttle": (1, 60, 2),
                                                "flying": (1, 60, 3)}[a[1]]
                h["thr"] = thr if (thr == 0 or h["thr"] == 0) else h["thr"]
                self.htx(1, 0xFF, [5, h["flight"], 0])
                self.last_host_state = time.time()
            elif a[0] == "start":
                self.host_cmd(CMD_START, int(a[2]))
            elif a[0] in ("enable", "disable", "trigger"):
                self.host_cmd({"enable": CMD_ENABLE, "disable": CMD_DISABLE, "trigger": CMD_TRIGGER}[a[0]])
            self.ds()

    # -- tick ------------------------------------------------------------------------
    def _run(self):
        while not self._stop.is_set():
            now = time.time()
            with self._lock:
                due = [t for t in self.timers if t[0] <= now]
                self.timers = [t for t in self.timers if t[0] > now]
                for _, fn in due:
                    fn()
                self.host_tick(now)
                if self.link == CONNECTED and now - self.last_status >= 1.0:
                    self.status()
                self.ds()
            time.sleep(0.02)


class OperatorLink:
    """The operator's end: commands go to the bench's host-emulator REPL."""

    def __init__(self, bench):
        self.bench = bench
        self.sent = []

    def send(self, cmd):
        self.sent.append(cmd)
        self.bench.host_repl(cmd)


def run_walk(bench, operator="emulator", timeout=120.0, fast=FAST):
    model = DeviceModel()
    op_link = OperatorLink(bench)
    op = Operator("emulator", op_link) if operator == "emulator" else Operator(operator)
    runner = WalkRunner(bench, model, settle_s=0.05, extras={"operator": op})
    feed = []
    real_load = runner_mod.load_profile

    def load(path):
        info = real_load(path)
        for k, v in fast.items():
            setattr(info.module, k, v)
        return info
    runner_mod.load_profile = load
    try:
        bench.start()
        bench.send("mon on")
        runner.start(WALK)
        t0 = time.monotonic()
        while runner.running and time.monotonic() - t0 < timeout:
            feed.extend(drain(bench.lines, model))
            time.sleep(0.01)
        runner.abort()
        runner.join(1.0)
        feed.extend(drain(bench.lines, model))
    finally:
        runner_mod.load_profile = real_load
        bench.stop()
    return runner.status, [e.text for e in feed if e.kind == "walk"], op_link


def checks(lines, tag):
    return {l.split()[3].rstrip(":") for l in lines if l.startswith(f"[walk] CHECK {tag} ")}


class CompliantHostTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bench = FakeBench()
        cls.status, cls.lines, cls.op = run_walk(cls.bench)

    def test_passes(self):
        bad = [l for l in self.lines if "CHECK FAIL" in l or "CHECK WARN" in l]
        self.assertEqual(self.status.state, "PASSED", f"{self.status.message}\n" + "\n".join(bad))
        self.assertEqual(self.status.checks_fail, 0)
        # The bench's host watchdog is shorter than 5 s; nothing else may warn.
        self.assertEqual(checks(self.lines, "WARN"), {"silence.not_early"}, "\n".join(bad))

    def test_every_phase_ran(self):
        for n in range(10):
            self.assertTrue(any(l.startswith(f"[walk] === phase {n}:") for l in self.lines), f"phase {n} missing")

    def test_key_checks_recorded(self):
        passed = checks(self.lines, "PASS")
        for cid in ("disc.reply_addr", "disc.prov_id_withheld", "disc.class_version", "disc.class_gated",
                    "disc.display_info", "steady.tx_floor", "steady.no_beacons", "steady.no_arming",
                    "cond.gnd.start", "cond.thr.below", "cond.thr.start", "cond.fly.start", "cond.fly.pin4",
                    "cond.prompted4", "cond.prompted5", "cond.confirm4", "cmd.retransmit", "cmd.retransmit.timing",
                    "cmd.enable.shape", "cmd.trigger.once", "cmd.disable.ready", "reenum.reconnect",
                    "reenum.slot_freed", "reenum.no_restart", "silence.beacons_resume", "silence.fault_surfaced",
                    "silence.reactive_reset", "silence.reconnect", "fault.session_kept", "fault.rearm.reconnect",
                    "fault.rearm.start1", "fault.rearm.prompted4", "exh.expended", "exh.beacons_resume",
                    "final.wire_version"):
            self.assertIn(cid, passed, f"{cid} not among passed checks")
        self.assertTrue(any(l.startswith("[walk] REPORT host_conformance:") for l in self.lines))

    def test_leaves_the_bench_clean(self):
        self.assertFalse(self.bench.mute)
        self.assertEqual(self.bench.ackdrop, 0)
        self.assertFalse(self.bench.walk_profile, "device is back on its default profile")
        self.assertEqual(self.op.sent[-2:], ["stage standby", "airframe off"])


class NoOperatorTests(unittest.TestCase):
    def test_passes_with_the_operator_phases_skipped(self):
        status, lines, op = run_walk(FakeBench(), operator="none")
        self.assertEqual(status.state, "PASSED", status.message)
        self.assertEqual(op.sent, [])
        passed = checks(lines, "PASS")
        self.assertIn("silence.reactive_reset", passed)
        self.assertIn("reenum.reconnect", passed)
        self.assertFalse({c for c in passed if c.startswith(("cond.", "cmd.", "exh."))})
        self.assertTrue(any("NOTE: no operator" in l for l in lines))


class NonCompliantHostTests(unittest.TestCase):
    def run_with(self, **quirks):
        status, lines, _ = run_walk(FakeBench(**quirks))
        return status, lines

    def assert_fails_with(self, cid, **quirks):
        status, lines = self.run_with(**quirks)
        self.assertEqual(status.state, "FAILED", status.message)
        self.assertIn(cid, checks(lines, "FAIL"), "\n".join(l for l in lines if "FAIL" in l))
        return lines

    def assert_warns_with(self, cid, **quirks):
        status, lines = self.run_with(**quirks)
        self.assertEqual(status.state, "PASSED", status.message)
        self.assertIn(cid, checks(lines, "WARN"), "\n".join(l for l in lines if "WARN" in l))

    def test_beacons_inside_a_session(self):
        self.assert_fails_with("steady.no_beacons", beacon_in_session=True)

    def test_host_too_quiet(self):
        self.assert_fails_with("steady.tx_floor", slow_host_state=True)

    def test_starts_a_prompted_precondition(self):
        self.assert_fails_with("cond.prompted4", starts_prompted=True)

    def test_wrong_class_version(self):
        self.assert_fails_with("disc.class_version", class_ver=2)

    def test_never_drops_a_silent_device(self):
        self.assert_fails_with("silence.beacons_resume", never_drops_silent=True)

    def test_exhausted_not_expended(self):
        self.assert_fails_with("exh.expended", no_expended=True)

    def test_no_retransmit_is_only_a_warning(self):
        self.assert_warns_with("cmd.retransmit", no_retx=True)

    def test_restart_after_reenumeration_is_only_a_warning(self):
        self.assert_warns_with("reenum.no_restart", restarts_after_reenum=True)

    def test_no_reactive_reset_is_only_a_warning(self):
        self.assert_warns_with("silence.reactive_reset", no_reactive_reset=True)

    def test_old_firmware_skips_the_hook_phases(self):
        status, lines = self.run_with(no_hooks=True)
        self.assertEqual(status.state, "PASSED", status.message)
        self.assertTrue(any("firmware lacks `txmute`" in l for l in lines))
        self.assertFalse({c for c in checks(lines, "PASS") if c.startswith("silence.")})

    def test_dead_host_is_diagnosed(self):
        status, lines = self.run_with(deaf=True)
        self.assertEqual(status.state, "FAILED")
        self.assertIn("never answered", status.message)


if __name__ == "__main__":
    unittest.main()
