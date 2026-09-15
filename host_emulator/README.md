# APEX host emulator (NUCLEO-G071RB)

Firmware that **emulates an APEX host** (the drone / flight controller) so payload
devices can be exercised for conformance — primarily **activation-class** devices.
It is the mirror image of [`reference_device`](../reference_device) (the reference
*device*): wire the two boards together for an end-to-end loopback.

You drive it interactively from a **REPL on the ST-Link Virtual COM Port** and watch
verbose protocol logs as it discovers a device, reads its capabilities, walks the
airframe through its flight stages, and fires the matching host actions.

Built for the `//platforms:stm32g071` platform (the `armclang` toolchain entry
in MODULE.bazel carries the cortex-m0plus + `-DSTM32G071xx` flags; compiler is
the open-source Arm Toolchain for Embedded, clang-based). The G071 has a **real 12-bit DAC**, so
the motor-current line is driven directly (no PWM/RC filter), and every rig
signal lands on the Arduino headers — no soldering.

## What it does

- Speaks the APEX wire protocol on **USART1** (the link to the device under test).
- Runs the host-side stack: discovery / device-ID assignment, `HOST_STATE`
  broadcast, the activation-class host (CAPABILITY / COMMAND / STATUS / ACK /
  DISPLAY_TEXT / HOST_DISPLAY_INFO).
- Models a flight controller — `armed`, `throttle %`, `flight_state` — and
  evaluates the **host conditions** an activation device can gate on:
  - `PROPS_ON_GROUND`     — FC armed, props at idle.
  - `PROPS_WITH_THROTTLE` — FC armed and throttle ≥ the device's % threshold.
  - `PROPS_ON_FLYING`     — `HOST_STATE == PROPS_ON_FLYING`.
- When a device declares a precondition bound to one of those conditions with
  `auto_trigger`, the emulator fires `START_PRECONDITION` autonomously as soon as
  the condition is met (just like a real host). It also drives the connector
  discrete lines and the motor-current analog line so GPIO-backed preconditions
  validate.

## Build & flash

```sh
bazel build //host_emulator:host_emulator       # .hex  (NUCLEO-G071RB)
bazel build //host_emulator:host_emulator_bin   # .bin
```

Flashing: the `.hex`/`.bin`/`.elf` outputs are plain artifacts — use any SWD
programmer (STM32CubeProgrammer, probe-rs, OpenOCD).

### NUCLEO-G491RE variant

The emulator also builds for the NUCLEO-G491RE (STM32G4, Cortex-M4F) — handy
when a G071 board isn't at hand. Same App/ layer and identical Arduino-header
pinout; only the Core BSP differs (`Core_g4/`: M4F 170 MHz clock tree,
hard-float, USART AF7, per-channel DMA vectors), selected by
`//platforms:stm32g491`.

```sh
bazel build //host_emulator:host_emulator_g491       # .hex  (NUCLEO-G491RE)
bazel build //host_emulator:host_emulator_g491_bin   # .bin
```

The reference device stays G071-only, so a mixed rig (G491 host emulator + G071
reference device) is a supported pairing — verified end-to-end in
hardware-in-the-loop (discovery → CONFIG → full activation walk).

The APEX library is fetched from the public
[APEX](https://github.com/Neros-Technologies/APEX) release via
`new_git_repository` in `//MODULE.bazel`. To build against a **local**
apex checkout (e.g. while iterating on the spec):

```sh
bazel build //host_emulator:host_emulator \
  --override_repository=apex=/path/to/apex
```

## Wiring (NUCLEO-G071RB)

| Signal                      | Pin       | Notes                                              |
| --------------------------- | --------- | -------------------------------------------------- |
| APEX UART TX                | PC4 (D1)  | → device RX (USART1 AF1, 115200 8N1)               |
| APEX UART RX                | PC5 (D0)  | ← device TX                                        |
| REPL + log                  | PA2 / PA3 | ST-Link VCP (USART2, 115200 8N1) — on-board        |
| Connector Pin 3 drive       | PB3 (D3)  | output → device Pin-3 input                        |
| Connector Pin 4 drive       | PB5 (D4)  | output → device Pin-4 input                        |
| Motor-current analog (Pin 1)| PA4 (A2)  | **DAC1_OUT1** (real DAC) → device analog in (A2)   |
| LED (heartbeat)             | PA5       | on-board LD4 (green)                               |
| User button                 | PC13      | on-board B1 (**active-low**) — kicks off `run`     |

Common ground between the two boards. The motor-current line is now a true
analog output — wire **PA4 → device analog input** directly (no RC filter):
0 %→0 V, 100 %→3.3 V by default (rescale with `aout scale`).

### Clock note

The PLL is driven from the **HSI16** (not HSE), so bring-up does not depend on
the NUCLEO's oscillator solder-bridge configuration. HSI 16 MHz ×8 /2 → 64 MHz
SYSCLK. UART baud tolerance is fine on the HSI's ~1 % accuracy.

## REPL

Open the ST-Link VCP at **115200 8N1** (e.g. `tio /dev/ttyACM0`). Type `help`:

```
stage <standby|gnd|throttle|flying>   set the logical flight stage
arm | disarm                          FC armed flag
throttle <pct>                        0..100
flight <unknown|standby|gnd|flying|fault>   raw HOST_STATE
gpio <3|4> <0|1>                      manually drive a connector line
aout <mV> | aout raw <code> | aout auto | aout scale <mV>   motor-current line ('dac' alias)
start <dev> <idx>                     send START_PRECONDITION
enable <dev> | disable <dev> | trigger <dev>
display <dev>                         send HOST_DISPLAY_INFO (OSD real estate)
phys <dev>                            request PHYS_INFO (mass + inertia)
osd [dev]                             show latest OSD strings pushed via DISPLAY_TEXT
diag [on|off]                         link diagnostics: one-shot snapshot, or toggle the 2 s auto-print (default off)
auto <on|off>                         autonomous host-condition firing (default on)
status                                host model + discovered devices
run [dev]                             hands-free full-stage conformance walk
reset                                 back to STANDBY / disarmed
```

### Typical conformance session

1. Power the device under test; it is discovered and its CAPABILITY logged.
2. `status` to see its preconditions, host-condition bindings, and GPIO bindings.
3. `run` — the emulator walks STANDBY → PROPS_ON_GND → PROPS_WITH_THROTTLE →
   PROPS_ON_FLYING, auto-fires the preconditions each stage unlocks, drives the
   GPIO/analog lines, then `SET_ENABLED` once the device is READY and `TRIGGER`
   once ENABLED — logging every frame.
4. Or drive each step by hand (`stage gnd`, `throttle 60`, `start 1 0`,
   `enable 1`, `trigger 1`, …) and read the `STATUS`/`ACK` lines to judge
   conformance.

The emulator only drives and observes — it prints everything (TX/RX, device
state, precondition states, ACK results) for a human to judge. It does not assert
pass/fail.
