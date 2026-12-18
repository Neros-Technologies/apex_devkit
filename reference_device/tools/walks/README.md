# Writing a device-side walk

A device-side walk scripts the **reference device** and checks what the
**host** does. It is the mirror image of the host-side walks in
[`host_emulator/tools/walks`](../../../host_emulator/tools/walks/README.md),
and shares their runner, their check/report machinery and their wire enums.
Read that guide first; this one covers only what is different.

## 1. The shape of a walk file

```python
"""One line shown in listings."""
from apex_device_walk import *

def walk():
    dev.profile(["pre clear", "pre add GND src=timer ms=200 start=host cond=gnd auto=1"])
    wait_until(dev.link == Link.CONNECTED, 15)
    if operator.available:
        t = now()
        operator.stage(Stage.GND)
        check_until(host_command_count(Command.START_PRECONDITION, t, idx=0) >= 1, operator.wait(3),
                    "start.gnd", "host starts the ground precondition", level=RECOMMENDED,
                    ref="Activation §6.3")
```

Files in this directory whose names do not start with `_` are found by stem.

## 2. Running a walk

```sh
bazel run //reference_device/tools:apex_device_walk -- <stem or path> [-v | -q] [--operator ...]
python3 reference_device/tools/apex_device_walk_cli.py walks/host_conformance.py
```

Exit 0 PASSED, 1 FAILED / ABORTED, 2 usage. The link is the reference device's
REPL (found by role, or `--port`). `--report FILE` writes the verdict, counts
and full log; `--replay FILE|DIR` re-judges a recorded session.

## 3. Directions and time

The model keeps the host-side meaning of a frame's direction, so both kinds of
walk read the same way:

| Direction | Meaning | Device monitor record |
| --- | --- | --- |
| `'tx'` | host → device | `#RX` |
| `'rx'` | device → host | `#TX` |

`now()` is a mark for every `since=` argument, exactly as on the host side.
Timestamps are when the PC received the monitor line, a few milliseconds after
the frame.

## 4. `dev` — the reference device

Readables (from the device's `#DS` record; `None` until one arrives):

| Readable | Value |
| --- | --- |
| `dev.link` | `Link.DISCOVERING / PROVISIONAL / CONNECTED / REJECTED / INCOMPATIBLE` |
| `dev.id` | assigned device id (1 while unassigned) |
| `dev.state` | `DeviceState` |
| `dev.remaining`, `dev.fault`, `dev.last_trigger` | as in STATUS |
| `dev.precond[i]` | `Precond` |
| `dev.pin[3]`, `dev.pin[4]` | connector line level, 0 / 1 |
| `dev.host_flight`, `dev.host_warn` | last HOST_STATE this session (`None` before the first) |
| `dev.dirty`, `dev.mute` | staged edits pending; `txmute` active |

Actions (each is one REPL command; a `?? ...` reply fails the walk):

| Action | REPL | Notes |
| --- | --- | --- |
| `dev.profile([...])` | the commands, then `apply` | fresh state; voluntary RESET_REQUEST when a session is up |
| `dev.start(i)` / `dev.passed(i)` / `dev.failed(i)` | `start` / `pass` / `fail` | drive a precondition locally |
| `dev.reenum()` | `reenum` | RESET_REQUEST, state survives |
| `dev.rearm()` | `rearm` | fresh state, same profile |
| `dev.fault_latch(flags)` | `fault <hex>` | default INTERNAL_ERROR |
| `dev.trig(src)` / `dev.disarm()` | `trig` / `disarm` | return False if refused |
| `dev.txmute(on)` / `dev.ackdrop(n)` | test hooks | return False on firmware without them |
| `dev.command("...")` | anything | `may_fail=True` returns False instead of failing |

`me()` is the current session as a host-side `device(<id>)` reference: `.cap`,
`.info`, `.obs`, `.ack_count(...)`, and `.status` (the lifecycle the host
reported, when the operator link forwards it).

## 5. What the host sent

| Keyword | Returns |
| --- | --- |
| `host_frames(tt, msg, dev, since)` | host → device frames, beacons left out (`beacons=True` keeps them) |
| `host_frame_count(tt, msg, dev, since)` | the same as a readable |
| `host_commands(cmd, since, idx)` / `host_command_count(...)` | COMMAND frames, optionally one command / one precondition index |
| `host_beacon_count(since)` | VERSION_BEACONs, as a readable |
| `host_stats(since, until)` | `HostStats`: `tx_gap_max`, `hs_count`, `hs_gap_max`, `hs_rate`, `hs_flights`, `hs_warn_or`, `beacons`, `versions`, `addressed`, `commands`, `resets` |
| `device_frames(tt, msg, dev, since)` | what this device transmitted |

`Cfg` and `Act` name the message ids (`Cfg.CONFIG_REPLY`, `Act.HOST_DISPLAY_INFO`);
`TT_CONFIG` / `TT_ACTIVATION` the traffic types; `CfgAck` the CONFIG_REPLY codes.

## 6. `operator` — whoever flies the host

| Member | Emulator command | Manual prompt |
| --- | --- | --- |
| `operator.stage(Stage.X)` | `stage x` | arm / take off / disarm |
| `operator.throttle(pct)` | `throttle n` | set the throttle |
| `operator.start(i)` | `start <id> i` | confirm the prompt |
| `operator.enable()` / `disable()` / `trigger()` | `enable <id>` ... | enable / disable / trigger the payload |
| `operator.prepare()` / `restore()` | `airframe on`, `auto on`, ... / back | power the host, disarmed |
| `operator.act(text, cmd)` | any | any |

| Property | Meaning |
| --- | --- |
| `operator.available` | False with `--operator none`: guard every action with it |
| `operator.automatic` | actions are exact and immediate (emulator / replay) |
| `operator.reports` | the host's own lifecycle events reach the model |
| `operator.wait(s)` | `s` when automatic, else at least `--patience` |

## 7. Tips

- Levels follow the spec's words: a MUST is `REQUIRED`, a SHOULD is
  `RECOMMENDED`.
- Wait for `dev.host_flight != None` after a re-discovery before reading it:
  the device forgets HOST_STATE with the session.
- Always turn `txmute` and `ackdrop` off again. The runner clears both when a
  walk fails or is aborted, but a walk that passes is trusted to have done so.
- A host holds a FAULT slot for about 5 s before recycling it, and only then
  treats the stale id as unknown: allow 9 s for a reactive reset.
