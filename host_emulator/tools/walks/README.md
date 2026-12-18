# Writing a conformance walk

A **walk** is a short Python file that drives the APEX host emulator through a
scripted sequence — flight stages, throttle, device commands — and checks what
the device under test does. The dashboard lists every walk in this directory
under `AUTOMATION > conformance walk`; the same file runs headlessly for scripting.

This guide is also available as a styled page: open [`guide.html`](guide.html) in a browser.

Walks here test a **device**. For walks that script the reference device to
test a **host**, see [`reference_device/tools/walks/README.md`](../../../reference_device/tools/walks/README.md).

## 1. The shape of a walk file

```python
"""Ground, throttle up, fly; enable and fire the first device."""
from apex_walk import *


def walk():
    wait_for_device(timeout=15)
    set(host.stage, Stage.GND)
    sleep(30)
    set(host.throttle, 60)
    sleep(10)
    set(host.stage, Stage.FLYING)
    wait_until(device.state == DeviceState.READY, timeout=6)
    enable(device)
    wait_until(device.state == DeviceState.ENABLED, timeout=6)
    trigger(device)
    expect(device.state != DeviceState.FAULT, "device faulted after TRIGGER")
```

Three rules:

| Rule | Why it matters |
| --- | --- |
| First line is a docstring | Its first line is the description shown in the menu. |
| `from apex_walk import *` | Brings in every keyword, target and enum below. |
| Steps live inside `def walk():` | The file is imported when you pick it; only `walk()` runs. Keep module level to imports and constants. |

Save it as `<name>.py` in this directory. Files starting with `_` are hidden
from the menu (that is how `_template.py` stays out of the list).

## 2. Running a walk

| Where | How |
| --- | --- |
| Dashboard | `AUTOMATION > conformance walk`, pick the profile. `a` aborts. The state panel shows the current step and countdown, then PASSED / FAILED / ABORTED. |
| Any file | Same submenu, `run from path...`, then a path or a bare stem. |
| Extra directory | `--walks-dir DIR` on either command (repeatable). |
| Headless | `bazel run //host_emulator/tools:apex_walk -- <stem or path> [-v \| -q]`. Exit 0 PASSED, 1 FAILED/ABORTED, 2 usage. |

Every step is written to the feed and the session log as a `[walk]` line, so a
finished walk can be replayed later with `--replay logdump`.

## 3. Keywords

| Keyword | What it does |
| --- | --- |
| `set(target, value)` | Sends the REPL command for a `host.*` target, then waits up to 1.5 s for the board's `#ST` echo to confirm the new value. Fails the walk if it never reads back. Skips the wait when the value is already current. |
| `sleep(seconds)` | Pauses. The panel counts it down; abort interrupts it. |
| `wait_until(condition, timeout)` | Polls a condition every 50 ms; fails the walk when `timeout` seconds pass first. The failure message includes the value actually seen. |
| `wait_for_device(timeout=15)` | Waits for a device to reach CONNECTED and returns its id. `wait_for_device(15, dev_id=3)` waits for a specific id. `wait_for_device(15, since=now())` waits for a session that connected *after* the mark (use after `reenumerate`, when the old id is still CONNECTED in the model); `exclude=[2]` ignores ids. |
| `expect(condition, "message")` | Checks once, immediately. Fails the walk with your message if false. |
| `enable(device)` `disable(device)` `trigger(device)` | Sends the activation command to the device. Follow with `wait_until(...)` to confirm the state change. |
| `start_precondition(device, index)` | Sends START_PRECONDITION for precondition `index` (0..15). |
| `reenumerate()` `reenumerate(device)` | Sends RESET_REQUEST bus-wide (`"all"`, the default) or to one device; the device must drop its session and re-discover, and comes back under a **new** id. |
| `display_info(device, chars, banners)` | Sends HOST_DISPLAY_INFO with an explicit `char_limit` / banner count (the airframe host uses 10 / 1). |
| `name_request(device, bytes_allocated=32)` | Sends NAME_REQUEST. |
| `check(cond, "id", "message", level=REQUIRED, ref="…")` | **Soft** assertion: records PASS / FAIL (or WARN for `RECOMMENDED`) and keeps going. `cond` is a condition or a plain bool. Any failed REQUIRED check makes the walk FAILED when it ends. Returns the outcome. |
| `check_until(cond, timeout, "id", …)` | Soft `wait_until`: PASS as soon as the condition holds, FAIL/WARN when `timeout` passes first. Never aborts the walk. |
| `now()` | A time mark for `since=` arguments: the wall time of the last record the model ingested (the recorded time in replay). |
| `frames(direction, tt, msg, dev, since)` | Decoded frames after `since`: `frames("rx", tt=1, msg=1, since=t)` = DEVICE_INFO frames. Each has `.t .dir .pv .tt .dev .msg .payload .summary`. `frame_count(...)` is the same query as a readable, for `check_until(frame_count(...) >= 1, …)`. |
| `stats(device, since)` | Measurements since the mark: `status_count`, `status_gap_max`, `rx_gap_max`, `fault_or`, `states`, `statuses`, `display_count/targets/maxlen/min_interval`, `acks` (paired COMMAND→ACK with `.latency_ms .result .state`), `ack_latency_max_ms`, `cap_count`, `config_ack_count`. |
| `log("text")` | Writes a `[walk]` line without counting as a step. |
| `send("raw repl command")` | Escape hatch: any REPL line, sent verbatim. |
| `value(readable)` | Reads a plain Python value (for arithmetic or an `if`). |
| `fail("message")` | Fails the walk unconditionally. |

Device commands and `send()` settle for 0.2 s and do not wait for an ACK; the
STATUS frame that follows is what `wait_until` observes.

## 4. Host targets — what `set()` can drive

All targets live on `host`. Each maps to one REPL command and reads back from
the host model.

| Target | Values | REPL command | Notes |
| --- | --- | --- | --- |
| `host.stage` | `Stage.STANDBY` `Stage.GND` `Stage.THROTTLE` `Stage.FLYING` | `stage <x>` | Composite preset, see the table below. Clears GPIO overrides. |
| `host.throttle` | `0`..`100` | `throttle <pct>` | Percent. Local to the host model; not on the wire. |
| `host.flight_state` | `FlightState.UNKNOWN` `STANDBY` `PROPS_ON_GND` `PROPS_ON_FLYING` `FAULT` | `flight <x>` | Raw HOST_STATE broadcast. `GND` / `FLYING` are aliases. |
| `host.armed` | `True` / `False` | `arm` / `disarm` | |
| `host.power` | `0`..`60000` | `power <W>` | Emulated motor draw; drives the current-sense DAC. |
| `host.auto_fire` | `True` / `False` | `auto on` / `auto off` | Autonomous START_PRECONDITION when a host condition is met. |
| `host.gpio[3]` `host.gpio[4]` | `0` / `1` | `gpio <pin> <level>` | Manual override of a connector line. No "auto" value: the next `stage` clears it. |
| `host.aout` | `0`..`3300` mV, `"auto"`, `("raw", 0..4095)` | `aout <mV>` / `aout auto` / `aout raw <n>` | Motor-current analog line. |
| `host.airframe` | `True` / `False` | `airframe on` / `airframe off` | airframe host profile: interfaces I2C\|GPIO\|CVBS, PROVISIONAL + PHYS_REQUEST discovery, HOST_DISPLAY_INFO 10/1, one START_PRECONDITION per binding per session, pins driven while armed and the precondition is Running/Valid. Takes effect at the next (re-)discovery. |
| `host.hb` | `True` / `False` | `hb on` / `hb off` | Host heartbeat: the 1 Hz HOST_STATE broadcast. `False` silences the host so the device's 5 s watchdog can be observed. |
| `host.warn` | `0`..`255` | `warn <hex>` | HOST_STATE warnings bitfield (bit 0 = RC_LINK_LOSS). |

### What each stage sets

| Stage | armed | throttle | power | flight_state |
| --- | --- | --- | --- | --- |
| `STANDBY` | off | 0 | 0 W | STANDBY |
| `GND` | on | 0 | 50 W | PROPS_ON_GND |
| `THROTTLE` | on | 60 if it was 0 | 250 W | PROPS_ON_GND |
| `FLYING` | on | 60 if it was 0 | 500 W | PROPS_ON_FLYING |

Every host target is also readable, so `expect(host.throttle >= 60)` and
`wait_until(host.stage == Stage.FLYING, 2)` work. `host.stage` is inferred from
armed / throttle / flight_state.

## 5. Device readables — what you can wait for

`device` is the first CONNECTED device, resolved each time a keyword runs.
`device(2)` names an explicit id.

| Readable | Type | Values |
| --- | --- | --- |
| `device.state` | `DeviceState` | `STANDBY` `VALIDATING` `READY` `ENABLING` `ENABLED` `DISABLING` `EXECUTING` `EXHAUSTED` `FAULT` |
| `device.status` | `Lifecycle` | `PROVISIONAL` `CONNECTED` `EXPENDED` `FAULT` `UNKNOWN` (host-side lifecycle) |
| `device.precond[i]` | `Precond` | `NOT_STARTED` `RUNNING` `VALID` `FAILED`; `None` if index `i` is unknown |
| `device.remaining` | int | activations remaining; `255` = unlimited |
| `device.fault` | int | STATUS fault bitfield (`0` = none) |
| `device.name` | str | NAME_REPLY, if the device sent one |
| `device.last_trigger` | int | STATUS `last_trigger_source`; `255` = none |
| `device.mass` | int | mass in grams from DEVICE_INFO / PHYS_INFO |
| `device.id` | int | the resolved device id |
| `device.cap` | `Capability` or `None` | parsed CAPABILITY: `.n_precond .trig .gpio .gpio_trig .hostcond .enable_ms .disable_ms` (read with `value()`) |
| `device.info` | `InfoObs` or `None` | the DEVICE_INFO burst that produced this id: `.t_first .n .cls_tt .iface .cv_min .cv_max .mass .beacon_before` |
| `device.obs` | `DevObs` | raw observations: `.attached_t .connected_t .prov .phys_req_tx .phys_info_rx .config_ack .cap_t .fault_or …` (prefer `stats()`) |
| `device.connected_t` | float | when this session reached CONNECTED |
| `device.ack_count(Command.X, since)` | int | ACKs paired with COMMAND `X` sent after the mark |
| `device.last_ack(Command.X, since)` | `AckObs` or `None` | `.latency_ms .result .state .t_cmd .t_ack` |
| `device.orphan_count(Command.X, since)` | int | ACKs that no outstanding COMMAND explains (duplicates) |
| `device.status_count(since)` | int | STATUS frames after the mark |
| `device.states_seen(since)` | set | every activation state reported after the mark (catches a brief EXECUTING) |

Enums for the wire values: `Command`, `AckResult`, `HostCond`, `TrigCat`, `FaultBit`, `Iface`.

## 6. Conditions

Comparing a readable builds a **condition** that is evaluated later by
`wait_until` or `expect`:

```python
device.state == DeviceState.READY
host.throttle >= 60
device.precond[0].is_in(Precond.VALID, Precond.RUNNING)
```

Operators: `==` `!=` `<` `<=` `>` `>=` and `.is_in(...)`. Combine with `&`
(and), `|` (or), `~` (not):

```python
wait_until((device.state == DeviceState.READY) & (device.fault == 0), timeout=6)
expect(~(device.status == Lifecycle.FAULT), "device dropped to FAULT")
```

A condition is not a boolean: `if device.state == DeviceState.READY:` raises an
error. Use `value()` when you need a plain value:

```python
if value(device.remaining) == 1:
    log("last activation")
```

## 7. Outcomes

| Result | When |
| --- | --- |
| **PASSED** | `walk()` returned and no REQUIRED `check` failed. |
| **FAILED** | A `wait_until` timed out, an `expect` or `fail` fired, a `set` did not read back, a device was missing, the profile raised any other exception (reported with its type and message), or `walk()` returned with at least one failed REQUIRED check. |
| **ABORTED** | `a` in the dashboard, Ctrl-C headlessly, or quitting mid-walk. |

The summary line names the step: `[walk] FAILED my_walk at step 4 (wait_until
device.state == READY (<= 6s)): timeout after 6 s waiting for device.state ==
READY (now VALIDATING)`.

### Checks and the report

`check()` / `check_until()` write one line each as they run:

```
[walk] CHECK PASS disc.config_ack_once: CONFIG_ACK sent exactly once (got 1) (Core §3.2.6 'exactly once')
[walk] CHECK FAIL neg.enable.result: result ACCEPTED (expected REJECT_WRONG_STATE) (Activation §3 ...)
[walk] CHECK WARN steady.display_len: DISPLAY_TEXT within the host's 10-char limit (longest 14) (...)
```

When the walk ends (any outcome) the runner prints a report before the verdict:

```
[walk] REPORT example_conformance: 74 checks - required 60 pass / 1 FAIL, recommended 12 pass / 1 warn
[walk]   FAIL neg.enable.result: result ACCEPTED (expected REJECT_WRONG_STATE) (...)
[walk]   WARN steady.display_len: ...
[walk] FAILED example_conformance  212 steps in 118.3 s: 1 required check(s) failed: neg.enable.result
```

The dashboard's state panel shows the running counts (`checks 60 ok / 1 FAIL / 1 warn`).
Checks are not steps, so they do not advance the step counter.

## 9. The bundled example conformance walk

`example_conformance.py` is a worked example of a full conformance walk for an
activation-class device. It puts the emulator into the example host profile
(`host.airframe`), forces a clean re-discovery and then checks, phase by phase,
what the example host relies on:

| Phase | What is exercised | REQUIRED checks (abridged) |
| --- | --- | --- |
| 1 discovery | beacon → DEVICE_INFO → ACK_PROVISIONAL → PHYS_REQUEST → PHYS_ACK(OK) → CONFIG_ACK → CAPABILITY | beacon before DEVICE_INFO; class ACTIVATION; mass ≠ 0; class version includes 1; interfaces ⊆ I2C\|GPIO\|CVBS (USB is rejected by the host); survives the PROVISIONAL phase; CONFIG_ACK exactly once with the right id; CAPABILITY exactly once, well-formed, with a HOST_COMMAND trigger source |
| 2 steady state | 6 s in STANDBY | STATUS ≥ 1 Hz; never silent > 1 s; reserved fault bits zero; DISPLAY_TEXT only to targets 0x00-0x0F / 0xF0 at ≤ 5 Hz |
| 3 rejections | SET_ENABLED, TRIGGER, bad START index while STANDBY | one ACK each ≤ 300 ms with REJECT_WRONG_STATE / REJECT_BAD_INDEX; state unchanged; no fault |
| 4 preconditions | GND → THROTTLE → FLYING, one START per binding, as the host does | each START ACCEPTED; each precondition leaves NotStarted; READY; preconditions stay latched when the host condition drops |
| 5 command policy | SET_ENABLED, a duplicate SET_ENABLED, SET_DISABLED, TRIGGER while READY, TRIGGER, two back-to-back TRIGGERs, hardware trigger via the pin if declared | ACCEPTED once; ENABLED within 2 × `enable_time_ms`; duplicates answered once and never fault; remaining decrements; `last_trigger_source` set |
| 6 robustness | disarm, HOST_STATE FAULT / UNKNOWN, RC_LINK_LOSS warning | STATUS keeps flowing, no fault, still CONNECTED (FAULT/UNKNOWN cases are RECOMMENDED: the host never sends them) |
| 7 recovery | RESET_REQUEST; then host silence | re-discovers within 2 s of RESET_REQUEST with a fresh beacon, CAPABILITY re-sent, `activations_remaining` preserved; re-discovers within 7 s of the last HOST_STATE when the host goes quiet (the host FAULTs the slot at 5 s) |
| 8 exhaustion | remaining activations fired (if ≤ 3) | EXHAUSTED reported; host lifecycle EXPENDED |

RECOMMENDED checks (warnings) cover PHYS_INFO support, OSD text ≤ 10 chars, sub-second CAPABILITY/CONNECT timing, host conditions the host can evaluate, and similar. Not covered: baud changes, multi-class devices, non-activation classes, HOVER/ALT/GPS conditions (proxied), the Pin 9 power cycle, real RC switches, malformed-frame injection.

```sh
bazel run //host_emulator/tools:apex_walk -- example_conformance -v            # live, ~2 min
bazel run //host_emulator/tools:apex_walk -- example_conformance --replay logdump   # re-check a recorded session
bazel test //host_emulator/tools:test_example_walk                              # the walk against a scripted device
```

It needs firmware with the `airframe` / `hb` / `warn` / `rstreq` commands (the first `set(host.airframe, True)` fails fast otherwise).

Start it against a **freshly powered device**: the walk ends by spending the device's activations (EXHAUSTED), and a device that is already READY, EXHAUSTED or FAULT when the walk begins cannot pass the STANDBY-rejection and precondition phases (the walk logs a `NOTE` when it sees that). Power-cycle the device between runs; on the reference device `rearm` on its REPL (or B1 while EXHAUSTED / FAULT) does the same without a reset. Running it against the reference device, including with other precondition profiles, is described in [`reference_device/README.md`](../../../reference_device/README.md#running-the-conformance-walk-against-it).

## 8. Tips

- `set` shadows Python's builtin inside a walk file. Use `{}` / `list(...)` if you need a real set or collection.
- Enum names match the protocol: `DeviceState.READY`, `FlightState.PROPS_ON_FLYING`, `Precond.VALID`.
- Loops and helpers are fine — it is ordinary Python:

  ```python
  def spool(pct, dwell):
      set(host.throttle, pct)
      sleep(dwell)

  def walk():
      wait_for_device()
      set(host.stage, Stage.GND)
      for pct in (20, 40, 60):
          spool(pct, 5)
      set(host.stage, Stage.FLYING)
  ```

- With `--no-mon` (firmware without monitor mode) `set()` cannot verify readback and settles for 0.2 s instead.
- `_template.py` in this directory is a copy-ready starting point.
