"""Template walk profile (files starting with `_` are hidden from the menu).

Vocabulary (from apex_walk):
  set(target, value)            host.stage (Stage.STANDBY/GND/THROTTLE/FLYING), host.throttle 0..100,
                                host.flight_state (FlightState.UNKNOWN/STANDBY/PROPS_ON_GND/PROPS_ON_FLYING/FAULT),
                                host.armed, host.power <W>, host.auto_fire, host.gpio[3|4] 0|1,
                                host.aout <mV> | "auto" | ("raw", code)
  sleep(seconds)
  wait_until(condition, timeout)   e.g. device.state == DeviceState.READY, device.precond[0] == Precond.VALID,
                                   device.status == Lifecycle.CONNECTED, host.throttle >= 60; combine with & | ~
  wait_for_device(timeout=15)       first CONNECTED device; device(2) names an explicit id;
                                   since=now() waits for a session that connected after the mark
  expect(condition, "message")      fails the walk if false (hard)
  check(cond, "id", "msg", level=REQUIRED|RECOMMENDED, ref="…")   soft: recorded, walk continues,
                                   FAILED at the end if a REQUIRED check failed; check_until(cond, timeout, "id", …)
  enable(device) / disable(device) / trigger(device) / start_precondition(device, idx)
  reenumerate() / display_info(device, chars, banners) / name_request(device)
  host.airframe / host.hb / host.warn  airframe host profile, host heartbeat, HOST_STATE warnings
  now() / frames(...) / stats(device, since)   observations: timing, ACK pairing, discovery order
  send("raw repl command")          escape hatch
  value(readable)                   plain read for arithmetic; log("text"); fail("message")
  See example_conformance.py for a full checklist-style walk.

Note: `set` intentionally shadows Python's builtin inside profiles (use dict/list literals instead).
Keep module level to imports and constants; the file is imported when the walk starts.
"""
from apex_walk import *


def walk():
    set(host.stage, Stage.GND)
    sleep(30)
    set(host.throttle, 60)
    sleep(10)
    set(host.stage, Stage.FLYING)
    wait_until(device.state == DeviceState.READY, timeout=10)
