"""End-to-end run of walks/example_conformance.py against a scripted device.

FakeRig plays the emulator's REPL/monitor stream and an activation-class
device; its quirks make the matching REQUIRED checks fail.

    bazel test //host_emulator/tools:test_example_walk
"""

import os
import struct
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_codec as codec  # noqa: E402
import apex_walk_runner as runner_mod  # noqa: E402
from apex_model import Model, drain  # noqa: E402
from apex_walk_runner import WalkRunner, default_walks_dir  # noqa: E402
from serial_link import BaseLink  # noqa: E402

WALK = os.path.join(default_walks_dir(), "example_conformance.py")

# Activation wire values
STANDBY, VALIDATING, READY, ENABLING, ENABLED, DISABLING, EXECUTING, EXHAUSTED = 1, 2, 3, 4, 5, 6, 7, 8
NOT_STARTED, RUNNING, VALID = 0, 1, 2
ACCEPTED, REJ_WRONG_STATE, REJ_BAD_INDEX, REJ_BUSY = 0, 1, 2, 6

# Walk timing constants shrunk for the test.
FAST = dict(STEADY_S=2.6, STAGE_S=0.4, LATCH_S=1.2, HOLD_S=2.2, SETTLE_S=0.3, REDISCOVER_S=4.0,
            READY_S=6.0, PRECOND_S=3.0, DISCOVER_S=6.0)


class FakeRig(BaseLink):
    """Host emulator REPL plus a scripted activation device on a 20 ms tick."""

    def __init__(self, **quirks):
        super().__init__()
        self.q = dict(no_config_ack=False, accept_enable_in_standby=False, no_rediscover=False,
                      slow_ack=0.0, double_ack=False, long_text=False, usb=False, watchdog_s=1.6)
        self.q.update(quirks)
        self.sent = []
        # host model (what #ST reports)
        self.h = dict(armed=0, thr=0, flight=1, power=0, auto=1, aout="auto", mv=300, gpio3="auto", gpio4="auto",
                      run=0, airframe=0, hb=1, warn=0)
        # device
        self.dev_id = 0
        self.next_id = 2
        self.state = STANDBY
        self.pre = [NOT_STARTED] * 3
        self.remaining = 3
        self.last_trig = 0xFF
        self.fault = 0
        self.connected = False
        self.discovering = False
        self.timers = []            # (due, fn)
        self.last_status = 0.0
        self.last_host_state = 0.0
        self.last_banner = None
        self.expended_id = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.selftest_due = None

    # -- link API ----------------------------------------------------------
    def start(self):
        self.connected = True
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(1.0)

    def flush_pending(self, timeout=0.0):
        pass

    # -- emit helpers ------------------------------------------------------
    def rx(self, tt, dev, payload, pv=1):
        self._emit("rec", "#RX " + codec.build_frame(pv, tt, dev, bytes(payload)).hex())

    def tx(self, tt, dev, payload, pv=1):
        self._emit("rec", "#TX " + codec.build_frame(pv, tt, dev, bytes(payload)).hex())

    def st(self):
        h = self.h
        self._emit("rec", ("#ST armed={armed} thr={thr} flight={flight} power={power} auto={auto} aout={aout} mv={mv} "
                           "gpio3={gpio3} gpio4={gpio4} run={run} airframe={airframe} hb={hb} warn={warn:02x}").format(**h))

    def host_state(self):
        self.tx(1, 0xFF, [5, self.h["flight"], self.h["warn"]])
        self.last_host_state = time.time()

    def status(self):
        p = [3, self.state, self.remaining, self.last_trig] + list(struct.pack("<H", self.fault)) + self.pre
        self.rx(2, self.dev_id, p)
        self.last_status = time.time()
        if self.state == EXHAUSTED and self.expended_id != self.dev_id:
            self.expended_id = self.dev_id
            self._emit("event", f"[host] device {self.dev_id} -> EXPENDED")

    def banner(self):
        names = {STANDBY: "STANDBY", VALIDATING: "VALIDATING", READY: "READY", ENABLING: "ENABLING",
                 ENABLED: "ENABLED", DISABLING: "DISABLING", EXECUTING: "EXECUTING", EXHAUSTED: "EXHAUSTED"}
        text = names.get(self.state, "?")
        if self.q["long_text"]:
            text = text + " ACTIVATION DEVICE"
        if text != self.last_banner:
            self.rx(2, self.dev_id, [6, 0xF0, len(text)] + list(text.encode()))
            self.last_banner = text

    def after(self, delay, fn):
        self.timers.append((time.time() + delay, fn))

    def set_state(self, s):
        if s != self.state:
            self.state = s
            self.status()
            self.banner()

    # -- discovery ---------------------------------------------------------
    def begin_discovery(self, reset=False):
        """Drop the session and re-discover: beacon, DEVICE_INFO, and so on."""
        if self.discovering:
            return
        self.discovering = True
        old = self.dev_id
        if reset and old:
            self._emit("event", f"[host] device {old} -> UNKNOWN")
        self.connected = False
        if self.state in (ENABLED, ENABLING):
            self.state = READY
        self.last_banner = None
        iface = 0x02 | (0x04 if self.q["usb"] else 0)

        def step1():
            self.rx(1, 0xFF, [12, 1, 0, 1, 0], pv=0xFF)               # device beacon
            self.after(0.05, step2)

        def step2():
            self.rx(1, 1, [1, 2, iface, 1, 1] + list(struct.pack("<H", 250)))   # DEVICE_INFO
            if self.q["usb"]:
                self.tx(1, 1, [2, 0x02, 0, 0, 1, 1])                  # REJECT_INTERFACE
                self.discovering = False
                return
            if self.h["airframe"]:
                self.tx(1, 1, [2, 0x04, 0, 1, 1, 1])                  # ACK_PROVISIONAL
                self.tx(1, 1, [9])                                    # PHYS_REQUEST
                self.after(0.05, step3)
            else:
                nid = self.next_id
                self.tx(1, 1, [2, 0x00, nid, 1, 1, 1])                # ACK_OK
                self.after(0.02, lambda: step4(nid))

        def step3():
            self.rx(1, 1, [10] + list(struct.pack("<H", 250)) + [0] * 30)   # PHYS_INFO
            nid = self.next_id
            self.tx(1, 1, [11, 0x00, nid])                            # PHYS_ACK OK id
            self.after(0.02, lambda: step4(nid))

        def step4(nid):
            self.next_id += 1
            self.dev_id = nid
            if not self.q["no_config_ack"]:
                self.rx(1, nid, [6, nid])                             # CONFIG_ACK
            self._emit("event", f"[host] device {nid} -> CONNECTED")
            self.connected = True
            self.discovering = False
            cap = [1] + [0x5E] * 16 + [3, 2, 1, 2] + [2, 1, 0x83, 2, 0x84] + [1, 1, 0x84] \
                + [2, 1, 7] + list(struct.pack("<H", 5)) + [1, 2, 5] + list(struct.pack("<H", 0)) + [1] \
                + list(struct.pack("<HH", 200, 100))
            self.rx(2, nid, cap)                                      # CAPABILITY
            self.tx(2, nid, [5, 10 if self.h["airframe"] else 32, 1 if self.h["airframe"] else 2])   # HOST_DISPLAY_INFO
            if self.state == STANDBY:
                self.state = VALIDATING
                self.selftest_due = time.time() + 0.3                 # auto-start precondition 0
            self.status()
            self.banner()
            self.last_host_state = time.time()

        self.after(0.05, step1)

    # -- commands ----------------------------------------------------------
    def ack(self, cmd, result):
        def do():
            self.rx(2, self.dev_id, [4, cmd, result, self.state])
            if self.q["double_ack"]:
                self.rx(2, self.dev_id, [4, cmd, result, self.state])
        if self.q["slow_ack"]:
            self.after(self.q["slow_ack"], do)
        else:
            do()

    def command(self, cmd, arg=None):
        self.tx(2, self.dev_id, [2, cmd] + ([arg] if arg is not None else []))
        if cmd == 1:                                                    # START_PRECONDITION
            if arg is None or arg >= 3:
                return self.ack(cmd, REJ_BAD_INDEX)
            if self.state not in (STANDBY, VALIDATING):
                return self.ack(cmd, REJ_WRONG_STATE)
            self.ack(cmd, ACCEPTED)
            if self.pre[arg] == NOT_STARTED:
                self.pre[arg] = RUNNING
                self.status()
                self.after(0.25, lambda: self.validate(arg))
        elif cmd == 2:                                                  # SET_ENABLED
            if self.state == READY or (self.state in (STANDBY, VALIDATING) and self.q["accept_enable_in_standby"]):
                self.ack(cmd, ACCEPTED)
                self.set_state(ENABLING)
                self.after(0.15, lambda: self.set_state(ENABLED) if self.state == ENABLING else None)
            elif self.state in (ENABLED, ENABLING):
                self.ack(cmd, ACCEPTED)
            else:
                self.ack(cmd, REJ_WRONG_STATE)
        elif cmd == 3:                                                  # SET_DISABLED
            if self.state in (ENABLED, ENABLING):
                self.ack(cmd, ACCEPTED)
                self.set_state(DISABLING)
                self.after(0.1, lambda: self.set_state(READY) if self.state == DISABLING else None)
            else:
                self.ack(cmd, REJ_WRONG_STATE)
        elif cmd == 4:                                                  # TRIGGER
            if self.state == EXECUTING:
                self.ack(cmd, REJ_BUSY)
            elif self.state == ENABLED and self.remaining > 0:
                self.ack(cmd, ACCEPTED)
                self.fire(0)
            else:
                self.ack(cmd, REJ_WRONG_STATE)

    def fire(self, source):
        self.remaining -= 1
        self.last_trig = source
        self.set_state(EXECUTING)

        def done():
            self.set_state(EXHAUSTED if self.remaining == 0 else ENABLED)
        self.after(0.3, done)

    def validate(self, idx):
        if self.pre[idx] == RUNNING:
            self.pre[idx] = VALID
            if all(p == VALID for p in self.pre) and self.state == VALIDATING:
                self.set_state(READY)
            else:
                self.status()

    # -- REPL ----------------------------------------------------------------
    def send(self, cmd):
        with self._lock:
            self.sent.append(cmd)
            self._dispatch(cmd.split())

    def _dispatch(self, a):
        h = self.h
        if not a:
            return
        c = a[0]
        if c == "mon":
            if len(a) > 1 and a[1] == "on":
                self._emit("rec", "#MON on board=FAKE proto=1 maxenc=264 mask=ff")
                self.st()
            return
        if c == "airframe":
            h["airframe"] = 1 if a[1] == "on" else 0
        elif c == "hb":
            h["hb"] = 1 if a[1] == "on" else 0
        elif c == "warn":
            h["warn"] = int(a[1], 16)
            self.host_state()
        elif c == "auto":
            h["auto"] = 1 if a[1] == "on" else 0
        elif c == "arm":
            h["armed"] = 1
        elif c == "disarm":
            h["armed"] = 0
        elif c == "throttle":
            h["thr"] = int(a[1])
        elif c == "power":
            h["power"] = int(a[1])
        elif c == "gpio":
            h["gpio3" if a[1] == "3" else "gpio4"] = a[2]
            if a[1] == "4" and a[2] == "1" and self.state == ENABLED and self.remaining > 0:
                self.fire(1)                                             # hardware trigger source
        elif c == "stage":
            h["gpio3"] = h["gpio4"] = "auto"
            preset = {"standby": (0, 0, 0, 1), "gnd": (1, 0, 50, 2), "throttle": (1, 60, 250, 2), "flying": (1, 60, 500, 3)}[a[1]]
            h["armed"], thr, h["power"], h["flight"] = preset
            h["thr"] = thr if (thr == 0 or h["thr"] == 0) else h["thr"]
            self.host_state()
        elif c == "flight":
            h["flight"] = {"unknown": 0, "standby": 1, "gnd": 2, "flying": 3, "fault": 255}[a[1]]
            self.host_state()
        elif c == "rstreq":
            self.tx(1, 0xFF, [13])
            self.begin_discovery(reset=True)
            return
        elif c == "start":
            self.command(1, int(a[2]))
            return
        elif c in ("enable", "disable", "trigger"):
            self.command({"enable": 2, "disable": 3, "trigger": 4}[c])
            return
        else:
            return   # status / display / name / osd ...
        self.st()

    # -- tick ------------------------------------------------------------------
    def _run(self):
        while not self._stop.is_set():
            now = time.time()
            with self._lock:
                due = [t for t in self.timers if t[0] <= now]
                self.timers = [t for t in self.timers if t[0] > now]
                for _, fn in due:
                    fn()
                if self.selftest_due and now >= self.selftest_due:
                    self.selftest_due = None
                    self.pre[0] = RUNNING
                    self.status()
                    self.after(0.2, lambda: self.validate(0))
                if self.connected and self.dev_id:
                    if now - self.last_status >= 1.0:
                        self.status()
                    if self.h["hb"] and now - self.last_host_state >= 1.0:
                        self.host_state()
                    if not self.h["hb"] and not self.q["no_rediscover"] \
                            and now - self.last_host_state >= self.q["watchdog_s"]:
                        self.begin_discovery(reset=False)              # device watchdog
                        self.last_host_state = now
            time.sleep(0.02)


def run_walk(rig, timeout=90.0, fast=FAST):
    model = Model()
    runner = WalkRunner(rig, model, settle_s=0.05)
    feed = []
    real_load = runner_mod.load_profile

    def load(path):
        info = real_load(path)
        for k, v in fast.items():
            setattr(info.module, k, v)
        return info
    runner_mod.load_profile = load
    try:
        rig.start()
        rig.send("mon on")
        runner.start(WALK)
        t0 = time.monotonic()
        while runner.running and time.monotonic() - t0 < timeout:
            feed.extend(drain(rig.lines, model))
            time.sleep(0.01)
        runner.join(1.0)
        feed.extend(drain(rig.lines, model))
    finally:
        runner_mod.load_profile = real_load
        rig.stop()
    return runner.status, [e.text for e in feed if e.kind == "walk"]


def checks(lines, tag):
    """Check ids logged with the given tag: '[walk] CHECK PASS <id>: ...' -> {'<id>', ...}."""
    return {l.split()[3].rstrip(":") for l in lines if l.startswith(f"[walk] CHECK {tag} ")}


class CompliantDeviceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.status, cls.lines = run_walk(FakeRig())

    def test_passes(self):
        fails = [l for l in self.lines if "CHECK FAIL" in l]
        self.assertEqual(self.status.state, "PASSED", f"{self.status.message}\n" + "\n".join(fails))
        self.assertEqual(self.status.checks_fail, 0)

    def test_every_phase_ran(self):
        for n in range(10):
            self.assertTrue(any(l.startswith(f"[walk] === phase {n}:") for l in self.lines), f"phase {n} missing")

    def test_key_checks_recorded(self):
        passed = checks(self.lines, "PASS")
        for cid in ("disc.beacon_first", "disc.provisional_tolerated", "disc.config_ack_once", "disc.cap_once",
                    "disc.trig_host_command", "steady.status_rate", "steady.tx_floor", "neg.enable.result",
                    "neg.bad_index.result", "pre.ready", "pre.latch", "cmd.enable.in_time", "cmd.enable_dup.ack_once",
                    "cmd.disable.in_time", "cmd.trigger_ready.result", "cmd.trigger.remaining", "cmd.trigger.source",
                    "cmd.trigger_dup.ack_once", "cmd.hw_trigger", "robust.warn_rc_loss.status_continues",
                    "rec.rstreq.reconnect", "rec.rstreq.remaining_survives", "rec.wd.rediscovers", "rec.wd.reconnect",
                    "exh.exhausted", "exh.expended", "final.fault_reserved"):
            self.assertIn(cid, passed, f"{cid} not among passed checks")
        self.assertIn("rec.wd.not_early", checks(self.lines, "WARN"))   # the rig's watchdog is short
        self.assertTrue(any(l.startswith("[walk] REPORT example_conformance:") for l in self.lines))


class NonCompliantDeviceTests(unittest.TestCase):
    def assert_fails_with(self, cid, **quirks):
        status, lines = run_walk(FakeRig(**quirks))
        self.assertEqual(status.state, "FAILED", status.message)
        self.assertIn(cid, checks(lines, "FAIL"), "\n".join(l for l in lines if "FAIL" in l))
        return lines

    def test_missing_config_ack(self):
        self.assert_fails_with("disc.config_ack_once", no_config_ack=True)

    def test_enable_accepted_in_standby(self):
        self.assert_fails_with("neg.enable.result", accept_enable_in_standby=True)

    def test_no_rediscovery_after_host_silence(self):
        self.assert_fails_with("rec.wd.rediscovers", no_rediscover=True)

    def test_slow_and_duplicate_acks(self):
        lines = self.assert_fails_with("neg.enable.latency", slow_ack=0.45, double_ack=True)
        self.assertIn("neg.enable.ack_once", checks(lines, "FAIL"))

    def test_long_display_text_is_only_a_warning(self):
        status, lines = run_walk(FakeRig(long_text=True))
        self.assertEqual(status.state, "PASSED", status.message)
        self.assertIn("steady.display_len", checks(lines, "WARN"))

    def test_usb_device_is_diagnosed(self):
        status, lines = run_walk(FakeRig(usb=True), fast=dict(FAST, DISCOVER_S=1.5))
        self.assertEqual(status.state, "FAILED")
        self.assertIn("REJECT_INTERFACE", status.message)
        self.assertIn("USB", status.message)


if __name__ == "__main__":
    unittest.main()
