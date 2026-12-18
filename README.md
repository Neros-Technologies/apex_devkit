# APEX devkit

Tools for developing **APEX payload devices** and validating their compliance
with the APEX protocol — the UART payload-interface spoken between an
airframe (the *host*) and its payload (the *device*).

Two firmware images. Both target the **NUCLEO-G071RB** (STM32G071, Cortex-M0+)
— every signal lands on the Arduino headers, so the rig needs no soldering —
and both also build for the **NUCLEO-H533RE** (the host emulator for the
NUCLEO-G491RE as well):

| Package | Role | What it's for |
| --- | --- | --- |
| [`//host_emulator`](host_emulator/) | Emulates the **host** (drone / flight controller) | Point it at *your* device to check conformance. REPL + verbose protocol log on the ST-Link VCP; walks the airframe flight stages and fires host conditions exactly like a real FC. A Python curses dashboard ([`host_emulator/tools/`](host_emulator/README.md#curses-front-end-tools)) drives it over the same USB cable with live host-state readouts and a decoded traffic feed. |
| [`//reference_device`](reference_device/) | A known-good **activation-class device** | Worked example of a compliant device, and the second half of the two-board self-test rig: the `example_conformance` walk passes against it in full. Its precondition set is configurable at runtime (default: self-test, `PROPS_WITH_THROTTLE` on Pin 3, `PROPS_ON_FLYING` on Pin 4), from its own VCP REPL or a curses dashboard ([`reference_device/tools/`](reference_device/README.md#curses-dashboard-tools)). |

## Quick start

```sh
bazel build //host_emulator:host_emulator_elf        # or :host_emulator (.hex), :host_emulator_bin
bazel build //reference_device:reference_device_elf
bazel run   //host_emulator/tools:apex_host_tui      # curses dashboard for the host emulator (PC side)
bazel run   //reference_device/tools:apex_device_tui  # curses dashboard for the reference device
```

The NUCLEO-H533RE images are `//host_emulator:host_emulator_h533` and
`//reference_device:reference_device_h533`.

Open the ST-Link VCP at **115200 8N1** and type `help`. The one-command
smoke test is `run`: it waits for discovery, then walks
STANDBY → PROPS_ON_GND → +throttle → PROPS_ON_FLYING, starts each precondition
the device binds to a host condition, and on READY enables + triggers it.
The **conformance verdict** comes from the PC-side
`example_conformance` walk, a worked example that drives the emulator the way an
example airframe host does and prints a REQUIRED/RECOMMENDED checklist:

```sh
bazel run //host_emulator/tools:apex_walk -- example_conformance -v   # exit 0 = PASSED
```

Each package README documents its pinout, REPL commands, and internals.

## Two-board rig (host emulator ↔ reference device)

Wire two NUCLEO-G071RB boards (Arduino headers only). Two NUCLEO-H533RE
boards wire the same way by header label (D0/D1/D3/D4); only the analog line
moves to PA4 on the morpho header (CN7 pin 32) on each board:

| Signal | Host board | Device board | Note |
| --- | --- | --- | --- |
| APEX UART | D1 = PC4 (USART1_TX) / D0 = PC5 (RX) | D0 = PC5 (RX) / D1 = PC4 (TX) | crossover (D1→D0 both ways) |
| Motor-current analog | A2 = PA4 (DAC1_OUT1) | A2 = PA4 (ADC1_IN4) | straight |
| Connector Pin 3 | D3 = PB3 (out) | D3 = PB3 (in) | straight |
| Connector Pin 4 | D4 = PB5 (out) | D4 = PB5 (in) | straight |
| GND | GND | GND | common ground |

If the UART pair is cabled straight-through (D0–D0, D1–D1) instead, leave it:
`uart swap on` on the reference device's REPL swaps TX and RX inside its USART.

The REPL/debug consoles need no wiring (USART2 → ST-LINK VCP on each board).
With both boards on USB the PC tools tell them apart by asking (`mon status`),
so neither dashboard needs `--port`.

Each side can test the other:

```sh
bazel run //host_emulator/tools:apex_walk -- example_conformance          # host emulator tests the device
bazel run //reference_device/tools:apex_device_walk -- host_conformance   # reference device tests the host
```
The user button B1 (PC13, the device's hardware trigger) is **active-low** on
the Nucleo-64.

**Power-on order no longer matters** (APEX v1). Both sides beacon their
supported wire-version range until each has heard the other (proactive mutual
beaconing), and a freshly booted host runs a `RESET_REQUEST` boot sweep
(§3.2.13) that re-enumerates any device still holding a stale session from a
previous host incarnation. Device hot-swaps are arbitrated by the 5 s heartbeat
watchdog. (Under v0 the host had to come up first — that caveat is retired.)

## Dependency map

This repo builds with **no Neros infrastructure**. ST's HAL/CMSIS come
straight from ST's public GitHub (pinned in `MODULE.bazel`, shim BUILD
overlays in [`third_party/stm32/`](third_party/stm32/)) and the target
platform is defined locally in [`platforms/`](platforms/); nothing of ST's is
vendored here.

The toolchain rules are Neros's public
[bazel_armclang](https://github.com/Neros-Technologies/bazel_armclang)
(wrapping the open-source Arm Toolchain for Embedded), and the APEX protocol
library itself comes from Neros's public
[APEX](https://github.com/Neros-Technologies/APEX) release (pinned in
`MODULE.bazel`; `--override_repository=apex=/path/to/apex` builds against a
local checkout instead). Flashing is via any SWD programmer (STM32CubeProgrammer,
probe-rs, OpenOCD) against the plain `.hex`/`.bin`/`.elf` artifacts.

## Repo layout

```
host_emulator/       APEX host emulator firmware (App/ = logic, Core/ = Cube-style bring-up)
host_emulator/tools/ Python curses dashboard for the host emulator (pyserial + stdlib curses)
reference_device/    Reference activation-class device firmware (App/ = logic, Core*/ = per-board bring-up)
reference_device/tools/ Python curses dashboard for the reference device
third_party/apex/    BUILD overlay for the @apex protocol library
third_party/stm32/   BUILD overlays for ST's hal-driver / cmsis-device-g0 / cmsis-core repos
toolchains/          stm32g071 arm-none-eabi toolchain config + linker script
platforms/           local target-platform + MCU constraint definitions
```
