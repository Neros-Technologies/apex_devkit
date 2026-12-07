"""Tests for the walk DSL and runner against a scripted fake link (no hardware).

    bazel test //host_emulator/tools:test_apex_walk
    python3 -m unittest host_emulator/tools/test_apex_walk.py
"""

import os
import sys
import tempfile
import textwrap
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_codec as codec  # noqa: E402
import apex_walk as w  # noqa: E402
from apex_model import Model, drain  # noqa: E402
from apex_walk_runner import (  # noqa: E402
    WalkRunner, default_walks_dir, list_profiles, load_profile, resolve_walk_path,
)
from serial_link import BaseLink  # noqa: E402

ST = "#ST armed={armed} thr={thr} flight={flight} power={power} auto=1 aout={aout} mv=300 gpio3={g3} gpio4=auto run=0"
# Current firmware appends airframe/hb/warn.
ST_AIRFRAME = ST + " airframe={airframe} hb={hb} warn={warn:02x}"


def st(armed=0, thr=0, flight=1, power=0, aout="auto", g3="auto"):
    return ST.format(armed=armed, thr=thr, flight=flight, power=power, aout=aout, g3=g3)


def st_airframe(airframe=0, hb=1, warn=0, **kw):
    return ST_AIRFRAME.format(armed=0, thr=0, flight=1, power=0, aout="auto", g3="auto", airframe=airframe, hb=hb, warn=warn, **kw)


def status_frame(dev, state, pre=(0, 0), remaining=3, fault=0, trig=0xFF):
    return "#RX " + codec.build_frame(1, 2, dev, bytes([3, state, remaining, trig]) + fault.to_bytes(2, "little") + bytes(pre)).hex()


# -- wire builders for the observation tests (hex records as the firmware emits them) --
def rx(tt, dev, payload, pv=1):
    return "#RX " + codec.build_frame(pv, tt, dev, bytes(payload)).hex()


def tx(tt, dev, payload, pv=1):
    return "#TX " + codec.build_frame(pv, tt, dev, bytes(payload)).hex()


def beacon_rx():
    return rx(1, 0xFF, [12, 1, 0, 1, 0], pv=0xFF)


def device_info_rx(cls=2, iface=0x02, cv=(1, 1), mass=250):
    return rx(1, 1, [1, cls, iface, cv[0], cv[1]] + list(mass.to_bytes(2, "little")))


def config_reply_tx(ack, dev_id):
    return tx(1, 1, [2, ack, dev_id, 1, 1, 1])


def capability_rx(dev, n_pre=3, trig=(1, 2), gpio=((1, 3, True), (2, 4, True)),
                  hostcond=((1, 7, 5, 1), (2, 5, 0, 1)), timing=None):
    p = [1] + [0x5E] * 16 + [n_pre, len(trig)] + list(trig) + [len(gpio)]
    for idx, pin, hi in gpio:
        p += [idx, pin | (0x80 if hi else 0)]
    p += [0]  # gpio trigger bindings
    p += [len(hostcond)]
    for idx, cond, param, auto in hostcond:
        p += [idx, cond] + list(param.to_bytes(2, "little")) + [auto]
    if timing:
        p += list(timing[0].to_bytes(2, "little")) + list(timing[1].to_bytes(2, "little"))
    return rx(2, dev, p)


def command_tx(dev, cmd, *args):
    return tx(2, dev, [2, cmd, *args])


def ack_rx(dev, cmd, result, state):
    return rx(2, dev, [4, cmd, result, state])


def display_rx(dev, target, text):
    return rx(2, dev, [6, target, len(text)] + list(text.encode()))


class FakeLink(BaseLink):
    """Records sends; answers each command prefix with scripted lines."""

    def __init__(self, responses=None):
        super().__init__()
        self.sent = []
        self.responses = responses or {}

    def start(self):
        self.connected = True

    def stop(self):
        pass

    def send(self, cmd):
        self.sent.append(cmd)
        for prefix, lines in self.responses.items():
            if cmd.startswith(prefix):
                for kind, text in lines:
                    self._emit(kind, text)

    def flush_pending(self, timeout=0.0):
        pass


class Harness:
    """Runner + fake link; pump() plays the UI thread."""

    def __init__(self, responses=None, **kw):
        self.link = FakeLink(responses)
        self.model = Model()
        self.runner = WalkRunner(self.link, self.model, **kw)
        self.feed = []
        self.tmp = tempfile.TemporaryDirectory()

    def profile(self, body, name="p"):
        path = os.path.join(self.tmp.name, f"{name}.py")
        with open(path, "w") as fh:
            fh.write('"""test profile"""\nfrom apex_walk import *\n\ndef walk():\n' + textwrap.indent(textwrap.dedent(body), "    "))
        return path

    def pump(self):
        self.feed.extend(drain(self.link.lines, self.model))

    def run(self, body, timeout=5.0, before=None, during=None):
        if before:
            for kind, text in before:
                self.link._emit(kind, text)
            self.pump()
        self.runner.start(self.profile(body))
        t0 = time.monotonic()
        pending = list(during or [])
        while self.runner.running and time.monotonic() - t0 < timeout:
            if pending and time.monotonic() - t0 > 0.2:
                for wall, kind, text in pending:
                    self.link._emit(kind, text, wall=wall)
                pending = []
            self.pump()
            time.sleep(0.01)
        self.runner.join(1.0)
        self.pump()
        self.tmp.cleanup()
        return self.runner.status

    def walk_lines(self):
        return [e.text for e in self.feed if e.kind == "walk"]


class SetTests(unittest.TestCase):
    def test_set_sends_and_reads_back(self):
        h = Harness({"throttle 60": [("rec", st(thr=60))]}, readback_s=0.5)
        s = h.run("set(host.throttle, 60)")
        self.assertEqual(s.state, "PASSED", s.message)
        self.assertEqual(h.link.sent, ["throttle 60"])
        self.assertIn("[walk] step 1: set host.throttle = 60", h.walk_lines())

    def test_set_fails_without_readback(self):
        h = Harness({}, readback_s=0.3)
        s = h.run("set(host.throttle, 60)")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("did not read back 60", s.message)
        self.assertTrue(any(l.startswith("[walk] FAILED p at step 1") for l in h.walk_lines()))

    def test_set_already_current_does_not_wait(self):
        h = Harness({}, readback_s=2.0, settle_s=0.05)
        t0 = time.monotonic()
        s = h.run("set(host.throttle, 0)")   # model default thr=0
        self.assertEqual(s.state, "PASSED")
        self.assertLess(time.monotonic() - t0, 1.0)
        self.assertEqual(h.link.sent, ["throttle 0"])

    def test_stage_readback(self):
        h = Harness({"stage flying": [("rec", st(armed=1, thr=60, flight=3, power=500))]}, readback_s=0.5)
        s = h.run("set(host.stage, Stage.FLYING)\nexpect(host.throttle >= 60)")
        self.assertEqual(s.state, "PASSED", s.message)
        self.assertEqual(h.link.sent, ["stage flying"])

    def test_bad_value_is_walk_error(self):
        h = Harness({})
        s = h.run("set(host.throttle, 150)")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("outside 0..100", s.message)

    def test_passive_link_skips_readback(self):
        h = Harness({}, readback_s=2.0, settle_s=0.05)
        h.link.passive = True
        t0 = time.monotonic()
        s = h.run("set(host.throttle, 42)")
        self.assertEqual(s.state, "PASSED")
        self.assertLess(time.monotonic() - t0, 1.0)

    def test_aout_and_gpio_commands(self):
        h = Harness({"aout": [("rec", st(aout="manual"))], "gpio 3 1": [("rec", st(g3="1"))]}, readback_s=0.5)
        s = h.run("set(host.aout, 1200)\nset(host.gpio[3], 1)")
        self.assertEqual(s.state, "PASSED", s.message)
        self.assertEqual(h.link.sent, ["aout 1200", "gpio 3 1"])

    def test_airframe_hb_warn_targets_read_back(self):
        h = Harness({"airframe on": [("rec", st_airframe(airframe=1))], "hb off": [("rec", st_airframe(airframe=1, hb=0))],
                     "warn 01": [("rec", st_airframe(airframe=1, hb=0, warn=1))]}, readback_s=0.5)
        s = h.run("set(host.airframe, True)\nset(host.hb, False)\nset(host.warn, 1)\n"
                  "expect(host.airframe == True)\nexpect(host.hb == False)\nexpect(host.warn == 1)")
        self.assertEqual(s.state, "PASSED", s.message)
        self.assertEqual(h.link.sent, ["airframe on", "hb off", "warn 01"])

    def test_airframe_absent_on_old_firmware_fails_readback(self):
        h = Harness({"airframe on": [("rec", st())]}, readback_s=0.3)
        s = h.run("set(host.airframe, True)")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("host.airframe did not read back", s.message)


class DeviceTests(unittest.TestCase):
    def test_full_tiny_walk(self):
        h = Harness({"enable 2": [("rec", status_frame(2, 5))]}, settle_s=0.05)
        s = h.run(
            "wait_for_device(1)\nenable(device)\nwait_until(device.state == DeviceState.ENABLED, 1)",
            before=[("event", "[host] device 2 -> CONNECTED")])
        self.assertEqual(s.state, "PASSED", s.message)
        self.assertEqual(h.link.sent, ["enable 2"])
        self.assertTrue(any("PASSED p  3 steps" in l for l in h.walk_lines()), h.walk_lines())

    def test_wait_for_device_timeout(self):
        h = Harness({})
        s = h.run("wait_for_device(timeout=0.3)")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("no device discovered after 0.3 s", s.message)

    def test_wait_until_timeout_reports_actual(self):
        h = Harness({})
        s = h.run("wait_until(device.state == DeviceState.READY, 0.3)",
                  before=[("event", "[host] device 2 -> CONNECTED"), ("rec", status_frame(2, 2))])
        self.assertEqual(s.state, "FAILED")
        self.assertIn("device.state == READY (now VALIDATING)", s.message)

    def test_unknown_explicit_device(self):
        h = Harness({})
        s = h.run("enable(device(9))")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("device 9 not seen", s.message)

    def test_precond_and_status_readables(self):
        h = Harness({})
        s = h.run(
            "expect(device.precond[1] == Precond.VALID)\nexpect(device.status == Lifecycle.CONNECTED)\n"
            "expect(device.precond[7] == None)",
            before=[("event", "[host] device 2 -> CONNECTED"), ("rec", status_frame(2, 3, (2, 2)))])
        self.assertEqual(s.state, "PASSED", s.message)


class ObservationTests(unittest.TestCase):
    """Model observations from synthetic frames with controlled wall times."""

    def feed(self, h, rows):
        for wall, kind, text in rows:
            h.link._emit(kind, text, wall=wall)
        h.pump()

    def test_discovery_sequence_is_attached_to_the_new_id(self):
        h = Harness({})
        self.feed(h, [
            (100.0, "rec", tx(1, 0xFF, [13])),                    # RESET_REQUEST (boot sweep)
            (100.2, "rec", beacon_rx()),
            (100.5, "rec", device_info_rx(iface=0x0A, mass=250)),
            (100.7, "rec", device_info_rx(iface=0x0A, mass=250)),  # retry, same burst
            (100.8, "rec", config_reply_tx(0x04, 0)),             # ACK_PROVISIONAL
            (100.8, "rec", tx(1, 1, [9])),                         # PHYS_REQUEST
            (100.9, "rec", rx(1, 1, [10, 4, 1] + [0] * 30)),       # PHYS_INFO mass=260 (governs mass_g)
            (100.9, "rec", tx(1, 1, [11, 0, 2])),                  # PHYS_ACK OK id=2
            (101.0, "rec", rx(1, 2, [6, 2])),                      # CONFIG_ACK
            (101.0, "event", "[host] device 2 -> CONNECTED"),
            (101.1, "rec", capability_rx(2, timing=(1500, 800))),
        ])
        d = h.model.devs[2]
        o = d.obs
        self.assertEqual(d.status, "CONNECTED")
        self.assertIsNotNone(o.info)
        self.assertTrue(o.info.beacon_before)
        self.assertEqual((o.info.n, o.info.iface, o.info.mass, o.info.cls_tt), (2, 0x0A, 250, 2))
        self.assertEqual(d.mass_g, 260)
        self.assertTrue(o.prov)
        self.assertEqual((o.phys_req_tx, o.phys_info_rx, o.phys_ack_result), (1, 1, 0))
        self.assertEqual(o.attached_t, 100.9)
        self.assertEqual(o.connected_t, 101.0)
        self.assertEqual(o.config_ack, [(101.0, 2)])
        self.assertEqual(o.cap_t, [101.1])
        self.assertEqual((d.cap.enable_ms, d.cap.disable_ms), (1500, 800))
        self.assertEqual(h.model.last_reset_tx_t, 100.0)
        self.assertEqual(h.model.clock, 101.1)
        self.assertEqual(len(h.model.frames_since(100.0, "rx", 1, 1)), 2)

    def test_tx_command_to_unknown_id_is_not_a_default_phantom(self):
        # A COMMAND to an id we have never heard from (e.g. `enable 9`) still gets
        # tracked for a possible ACK, but must never become first_dev()'s default,
        # and must age out.
        h = Harness({})
        self.feed(h, [
            (10.0, "rec", beacon_rx()), (10.1, "rec", device_info_rx()),
            (10.2, "rec", config_reply_tx(0, 2)),                    # a real device, id 2
            (11.0, "rec", tx(2, 9, [2, 2])),                         # SET_ENABLED to phantom id 9
        ])
        self.assertIn(9, h.model.devs)                              # tracked for pairing
        self.assertEqual(h.model.first_dev(), 2)                    # real device, never the phantom
        h.model.devs[9].created = time.monotonic() - 100           # fast-forward past the purge window
        h.model.purge()
        self.assertNotIn(9, h.model.devs)                          # phantom reaped
        self.assertIn(2, h.model.devs)                             # real device kept

    def test_id_reuse_starts_a_fresh_session(self):
        # A recycled id must not inherit the previous device's OSD / capability.
        h = Harness({})
        self.feed(h, [
            (10.0, "rec", beacon_rx()), (10.1, "rec", device_info_rx()),
            (10.2, "rec", config_reply_tx(0, 2)),                    # assign id 2
            (10.3, "rec", capability_rx(2)),
            (10.4, "rec", rx(2, 2, [6, 0x00, 3] + list(b"ABC"))),    # DISPLAY_TEXT -> osd[0]
        ])
        self.assertEqual(h.model.devs[2].osd.get(0), "ABC")
        self.assertIsNotNone(h.model.devs[2].cap)
        self.feed(h, [
            (20.0, "rec", beacon_rx()), (20.1, "rec", device_info_rx()),
            (20.2, "rec", config_reply_tx(0, 2)),                    # re-assign id 2 (new session)
        ])
        self.assertEqual(h.model.devs[2].osd, {})
        self.assertIsNone(h.model.devs[2].cap)

    def test_second_discovery_without_beacon_is_flagged(self):
        h = Harness({})
        self.feed(h, [
            (10.0, "rec", beacon_rx()), (10.1, "rec", device_info_rx()), (10.2, "rec", config_reply_tx(0, 2)),
            (20.0, "rec", device_info_rx()), (20.1, "rec", config_reply_tx(0, 3)),
        ])
        self.assertTrue(h.model.devs[2].obs.info.beacon_before)
        self.assertFalse(h.model.devs[3].obs.info.beacon_before)
        self.assertEqual(h.model.devs[3].obs.info.t_first, 20.0)

    def test_command_ack_pairing_latency_and_orphans(self):
        h = Harness({})
        self.feed(h, [
            (5.00, "rec", command_tx(2, 2)),            # SET_ENABLED
            (5.05, "rec", ack_rx(2, 2, 0, 4)),          # ACCEPTED, ENABLING
            (5.10, "rec", ack_rx(2, 2, 0, 4)),          # duplicate ACK -> orphan
            (6.00, "rec", command_tx(2, 4)),            # TRIGGER, never acked
            (9.00, "rec", command_tx(2, 4)),            # expires the previous one
            (9.30, "rec", ack_rx(2, 4, 1, 3)),
        ])
        o = h.model.devs[2].obs
        self.assertEqual(len(o.acks), 2)
        self.assertAlmostEqual(o.acks[0].latency_ms, 50.0, places=3)
        self.assertEqual((o.acks[1].cmd, o.acks[1].result, o.acks[1].state), (4, 1, 3))
        self.assertAlmostEqual(o.acks[1].latency_ms, 300.0, places=3)
        self.assertEqual(o.ack_orphans, 1)
        self.assertEqual(o.cmd_unacked, 1)
        self.assertEqual(o.cmd_tx[4], 2)

    def test_status_display_and_stats(self):
        h = Harness({})
        rows = [(t, "rec", status_frame(2, 2, fault=0x0040)) for t in (0.0, 1.0, 2.0, 3.5)]
        rows += [(3.6, "rec", status_frame(2, 3))]
        rows += [(1.2, "rec", display_rx(2, 0xF0, "READY")), (1.3, "rec", display_rx(2, 0xF0, "READY!")),
                 (2.0, "rec", display_rx(2, 0x00, "SELFTEST OK")), (2.5, "rec", display_rx(2, 0xF1, "x"))]
        rows.sort(key=lambda r: r[0])
        self.feed(h, rows)
        o = h.model.devs[2].obs
        self.assertEqual(o.fault_or, 0x0040)
        self.assertEqual([x[1] for x in o.state_hist], [2, 3])
        # stats() reads through the bound context.
        w._bind(type("C", (), {"model": h.model})())
        try:
            sx = w.stats(w.device(2), since=0.5)
        finally:
            w._unbind()
        self.assertEqual(sx.status_count, 4)
        self.assertAlmostEqual(sx.status_gap_max, 1.5)
        self.assertEqual(sx.states, {2, 3})
        self.assertEqual(sx.display_count, 4)
        self.assertEqual(sx.display_targets, {0x00, 0xF0, 0xF1})
        self.assertEqual(sx.display_maxlen, 11)
        self.assertAlmostEqual(sx.display_min_interval[0xF0], 0.1)
        self.assertEqual(sx.fault_or, 0x0040)

    def test_wait_for_device_since_skips_stale_session(self):
        h = Harness({})
        self.feed(h, [
            (1.0, "rec", rx(1, 2, [6, 2])), (1.0, "event", "[host] device 2 -> CONNECTED"),
            (1.5, "rec", status_frame(2, 3)),
        ])
        s = h.run(
            "t = now()\nif now() != 1.5: fail('clock')\n"
            "n = wait_for_device(1.0, since=t)\nif device(n).id != 3: fail('picked %d' % device(n).id)\n"
            "expect(device(n).connected_t > t)\nexpect(frame_count('rx', tt=1, msg=6, since=t) == 1)",
            before=None, during=[(2.0, "rec", rx(1, 3, [6, 3])), (2.0, "event", "[host] device 3 -> CONNECTED")])
        self.assertEqual(s.state, "PASSED", s.message)

    def test_wait_for_device_since_times_out_on_stale_only(self):
        h = Harness({})
        self.feed(h, [(1.0, "event", "[host] device 2 -> CONNECTED")])
        s = h.run("wait_for_device(0.3, since=now())")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("no device discovered", s.message)


class CheckTests(unittest.TestCase):
    def test_required_failure_fails_at_end(self):
        h = Harness({})
        s = h.run("check(False, 'a.one', 'first', ref='Core §1')\ncheck(True, 'a.two')\n"
                  "check(host.armed == True, 'a.three', level=RECOMMENDED)\nlog('still running')")
        self.assertEqual(s.state, "FAILED")
        self.assertEqual(s.message, "1 required check(s) failed: a.one")
        self.assertEqual((s.checks_pass, s.checks_fail, s.checks_warn), (1, 1, 1))
        lines = h.walk_lines()
        self.assertIn("[walk] CHECK FAIL a.one: first (Core §1)", lines)
        self.assertIn("[walk] CHECK PASS a.two", lines)
        self.assertTrue(any(l.startswith("[walk] CHECK WARN a.three [host.armed == True (now False)]") for l in lines), lines)
        self.assertIn("[walk] still running", lines)
        self.assertIn("[walk] REPORT p: 3 checks - required 1 pass / 1 FAIL, recommended 0 pass / 1 warn", lines)
        self.assertIn("[walk]   FAIL a.one: first (Core §1)", lines)
        self.assertTrue(any(l.startswith("[walk] FAILED p  ") and "a.one" in l for l in lines), lines)

    def test_recommended_only_passes(self):
        h = Harness({})
        s = h.run("check(False, 'r.one', level=RECOMMENDED)\ncheck(True, 'r.two')")
        self.assertEqual(s.state, "PASSED", s.message)
        self.assertEqual((s.checks_pass, s.checks_fail, s.checks_warn), (1, 0, 1))
        self.assertTrue(any(l.startswith("[walk] REPORT p: 2 checks") for l in h.walk_lines()))

    def test_check_until_timeout_continues(self):
        h = Harness({})
        t0 = time.monotonic()
        s = h.run("ok = check_until(host.armed == True, 0.3, 'c.wait', 'arm seen')\nexpect(host.throttle == 0)\n"
                  "check(ok == False, 'c.returned_false')")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("c.wait", s.message)
        self.assertLess(time.monotonic() - t0, 3.0)
        self.assertTrue(any("CHECK FAIL c.wait: arm seen [host.armed == True (now False) after 0.3s]" in l
                            for l in h.walk_lines()), h.walk_lines())

    def test_check_until_pass(self):
        h = Harness({"arm": [("rec", st(armed=1))]}, readback_s=0.5)
        s = h.run("set(host.armed, True)\ncheck_until(host.armed == True, 1.0, 'c.ok')")
        self.assertEqual(s.state, "PASSED", s.message)
        self.assertEqual(s.checks_pass, 1)

    def test_bad_level_is_walk_error(self):
        h = Harness({})
        s = h.run("check(True, 'x', level='REQUIRED')")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("level must be", s.message)

    def test_reenumerate_and_display_info_commands(self):
        h = Harness({}, settle_s=0.02)
        s = h.run("reenumerate('all')\nreenumerate(device)\ndisplay_info(device, 10, 1)\nname_request(device)",
                  before=[("event", "[host] device 2 -> CONNECTED")])
        self.assertEqual(s.state, "PASSED", s.message)
        self.assertEqual(h.link.sent, ["rstreq all", "rstreq 2", "display 2 10 1", "name 2 32"])


class ControlTests(unittest.TestCase):
    def test_expect_failure_message_and_step(self):
        h = Harness({})
        s = h.run("sleep(0.01)\nexpect(host.armed == True, 'boom')")
        self.assertEqual(s.state, "FAILED")
        self.assertEqual(s.step_no, 2)
        self.assertTrue(s.message.startswith("boom: host.armed == True"), s.message)

    def test_abort(self):
        h = Harness({})
        h.runner.start(h.profile("sleep(10)"))
        time.sleep(0.15)
        self.assertTrue(h.runner.running)
        t0 = time.monotonic()
        h.runner.abort()
        h.runner.join(1.0)
        self.assertLess(time.monotonic() - t0, 0.5)
        h.pump()
        self.assertEqual(h.runner.status.state, "ABORTED")
        self.assertTrue(any(l.startswith("[walk] ABORTED p at step 1 (sleep 10s)") for l in h.walk_lines()))
        h.tmp.cleanup()

    def test_profile_exception_is_reported(self):
        h = Harness({})
        s = h.run("1 / 0")
        self.assertEqual(s.state, "FAILED")
        self.assertIn("ZeroDivisionError", s.message)

    def test_condition_is_not_bool(self):
        with self.assertRaises(w.WalkError):
            bool(w.host.armed == True)  # noqa: E712
        c = (w.host.throttle >= 10) & ~(w.host.armed == True) | (w.host.power == 5)  # noqa: E712
        m = Model()
        m.host.thr = 20
        self.assertTrue(c.check(m))
        self.assertIn("host.throttle >= 10", str(c))

    def test_keywords_outside_runner_raise(self):
        with self.assertRaises(w.WalkError):
            w.sleep(0.01)

    def test_start_twice_rejected(self):
        h = Harness({})
        h.runner.start(h.profile("sleep(2)"))
        with self.assertRaises(w.WalkError):
            h.runner.start(h.profile("sleep(1)", "q"))
        h.runner.abort()
        h.runner.join(1.0)
        h.tmp.cleanup()


class ProfileTests(unittest.TestCase):
    def test_bundled_profiles(self):
        infos = list_profiles([default_walks_dir()])
        stems = [i.stem for i in infos]
        self.assertIn("example_conformance", stems)
        self.assertNotIn("_template", stems)
        nc = next(i for i in infos if i.stem == "example_conformance")
        self.assertTrue(nc.doc.startswith("Example host conformance"), nc.doc)
        self.assertTrue(callable(load_profile(nc.path).module.walk))
        self.assertTrue(callable(load_profile(os.path.join(default_walks_dir(), "_template.py")).module.walk))

    def test_load_errors(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "bad.py")
            open(p, "w").write("x = 1\n")
            with self.assertRaises(w.WalkError):
                load_profile(p)
            open(p, "w").write("raise RuntimeError('nope')\n")
            with self.assertRaises(w.WalkError):
                load_profile(p)
            with self.assertRaises(w.WalkError):
                load_profile(os.path.join(d, "missing.py"))

    def test_resolve_walk_path(self):
        d = default_walks_dir()
        self.assertEqual(resolve_walk_path("example_conformance", [d]), os.path.join(d, "example_conformance.py"))
        self.assertEqual(resolve_walk_path(os.path.join(d, "example_conformance.py"), []),
                         os.path.join(d, "example_conformance.py"))
        self.assertIsNone(resolve_walk_path("nope", [d]))


class ReportTests(unittest.TestCase):
    """The downloadable conformance report is well formed: verdict, counts, full log."""

    def _report(self, state="FAILED"):
        from apex_walk_runner import WalkStatus, format_report
        REQ, REC = w.Level.REQUIRED, w.Level.RECOMMENDED
        checks = [
            w.CheckResult("disc.beacon", True, REQ, "beacon before DEVICE_INFO", "Core 3.6", "", 0.0),
            w.CheckResult("pre.ready", False, REQ, "device READY", "Act 3", "state==READY (now FAULT)", 0.0),
            w.CheckResult("disc.phys", False, REC, "PHYS_INFO answered", "Core 3.2.10", "", 0.0),
        ]
        st = WalkStatus(name="example_conformance", state=state, step_no=42,
                        started=1.0, ended=73.7, message="1 required check(s) failed: pre.ready")
        log = ["12:00:00.000  >>>  [walk] start example_conformance",
               "12:00:01.000  D>H  dev 03  ACT  STATUS state=VALIDATING"]
        return format_report(st, checks, log)

    def test_report_structure(self):
        r = self._report("FAILED")
        lines = r.splitlines()
        self.assertIn("APEX conformance walk report", lines[1])
        vi = next(i for i, l in enumerate(lines) if l.startswith("Verdict:"))
        ci = next(i for i, l in enumerate(lines) if l.startswith("Checks:"))
        li = lines.index("Full run log")
        self.assertIn("FAILED", lines[vi])
        self.assertLess(vi, ci)        # verdict is above the counts
        self.assertLess(ci, li)        # counts are above the full log
        self.assertIn("1 pass / 1 FAIL", r)        # required
        self.assertIn("0 pass / 1 warn", r)        # recommended
        self.assertIn("Failed required checks:", r)
        self.assertIn("FAIL pre.ready", r)
        self.assertIn("WARN disc.phys", r)
        self.assertIn("[walk] start example_conformance", r)   # full log included
        self.assertTrue(r.endswith("\n"))

    def test_report_passed_has_no_fail_section(self):
        from apex_walk_runner import WalkStatus, format_report
        st = WalkStatus(name="x", state="PASSED", step_no=5, started=0.0, ended=2.0)
        r = format_report(st, [w.CheckResult("a.b", True, w.Level.REQUIRED, "ok", "", "", 0.0)], ["line one"])
        self.assertIn("Verdict:  PASSED", r)
        self.assertIn("1 pass / 0 FAIL", r)
        self.assertNotIn("Failed required checks:", r)
        self.assertIn("line one", r)


if __name__ == "__main__":
    unittest.main()
