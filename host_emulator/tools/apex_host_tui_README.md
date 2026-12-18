# `apex_host_tui.py` — the console dashboard

A single-file **curses console program** that drives the APEX host emulator over
its ST-Link Virtual COM Port and renders a live dashboard: a menu of host
actions on the left, the host model and discovered devices top-right, and the
decoded APEX traffic (both directions) bottom-right. It puts the board into
`mon on` and reads the machine-readable `#RX`/`#TX`/`#ST` stream the firmware
emits in monitor mode (see the emulator [`README.md`](../README.md) → *Monitor
mode*).

This file is the **presentation + input layer only**. It owns the terminal, the
menu, the key bindings and the drawing. Everything underneath — the serial I/O,
the protocol decode, the host/device model, and the conformance-walk engine —
lives in sibling modules that it imports. This guide documents **every function
in `apex_host_tui.py`**, then summarises the collaborator entry points it calls.

- [Running it](#running-it)
- [How the pieces fit](#how-the-pieces-fit)
- [Module-level names](#module-level-names)
- [`MenuItem`](#menuitem)
- [`App` — the dashboard](#app--the-dashboard)
  - [Lifecycle & helpers](#lifecycle--helpers)
  - [Commands & prompts](#commands--prompts)
  - [Menu activation & submenus](#menu-activation--submenus)
  - [View / feed toggles](#view--feed-toggles)
  - [Input handling](#input-handling)
  - [Ingest](#ingest)
  - [Geometry & drawing](#geometry--drawing)
  - [Main loop](#main-loop)
- [`main()`](#main)
- [Collaborator modules](#collaborator-modules)

---

## Running it

```sh
# Hermetic: Bazel brings its own Python + pinned pyserial, nothing to install.
bazel run //host_emulator/tools:apex_host_tui                      # auto-detect the VCP
bazel run //host_emulator/tools:apex_host_tui -- --port /dev/cu.usbmodem1103
bazel run //host_emulator/tools:apex_host_tui -- --replay logdump --speed 4   # no hardware

# Or straight from the checkout with your own Python 3.9+:
pip install -r requirements.txt       # pyserial; curses is stdlib on macOS/Linux
python3 apex_host_tui.py
```

Minimum terminal size is **100×30**. Below that the program draws only a
"terminal too small" message until you resize.

### Command-line flags

Built from `argparse` in [`main()`](#main). Link flags (`--port`, `--baud`,
`--log`, `--log-dir`, `--no-log`, `--no-mon`) are contributed by
`serial_link.add_link_args`; the rest are local:

| Flag | Meaning |
| --- | --- |
| `--port DEV` | Serial device; omitted → auto-detect the ST-Link VCP. With several ST-Links attached, each board is asked what it is (`mon status`) and the host emulator is used; the reference device (`role=device`) is skipped. |
| `--baud N` | Baud rate (default 115200). |
| `--log FILE` / `--log-dir DIR` / `--no-log` | Where (or whether) to record the session log. Default: `logdump/apex_host_<stamp>.log`. |
| `--no-mon` | Don't send `mon on`; the panel then relies on `status` text + `[host]` lines (for firmware without monitor mode). |
| `--replay FILE\|DIR` | Drive the UI from a recorded session log instead of hardware. A directory replays its newest `*.log`. |
| `--speed F` | Replay speed multiplier. |
| `--loop` | Loop the replay file. |
| `--ascii` | ASCII-only glyphs (no box-drawing / arrows). |
| `--raw` | Start the feed in raw byte-stream view. |
| `--walks-dir DIR` | Extra directory of conformance-walk profiles for the menu (repeatable). |

### Keys

`Up`/`Down` move the selection or scroll · `PgUp`/`PgDn` page the feed · `End`
jump to newest · `Enter` run the selected item · `Tab`/`Left`/`Right` switch
focus menu ↔ feed · `:` raw REPL command · `h` hide/show host→device frames ·
`x` cycle feed view · `p` pause/resume · `c` clear · `a` abort the running walk ·
`s` save a walk report · `Esc`/`Left` leave a submenu · `?` help · `q` quit
(sends `mon off` first).

---

## How the pieces fit

```
   firmware VCP (#RX/#TX/#ST, [host] log lines)
        │
   serial_link.SerialLink / ReplayLink      ── reader thread → link.lines queue
        │                                       App.send() → link.send() (writes REPL cmds)
        ▼
   apex_model.drain(link.lines, model)       ── parses each line, updates the Model,
        │                                       returns FeedEntry rows (uses apex_codec)
        ▼
   App.pump()  →  self.feed  +  self.model   ── App.draw() renders both every ~50 ms
        ▲
   apex_walk_runner.WalkRunner               ── optional scripted walk, same link+model
```

`App` never touches a serial port or parses a frame itself — it pulls
`FeedEntry` rows from `apex_model.drain`, keeps them in a bounded `deque`, and
reads the shared `Model` for the state panel. The only thing it *writes* is REPL
command strings, via `self.link.send`.

---

## Module-level names

| Name | What it is |
| --- | --- |
| `MIN_W, MIN_H = 100, 30` | Minimum usable terminal size. |
| `MENU_W` | Menu-column width. Seeded at 28, then **recomputed at import time** from the longest menu label (`+ mark + state-marker + gap + scroll-indicator`) so no label clips. |
| `STATE_H = 12` | Height of the top-right state panel (host + devices). |
| `FEED_MAX = 2000` | Cap on retained feed rows (and on the paused-while-buffering backlog). |
| `MENU` | The static `List[MenuItem]` for the root menu (see [`MenuItem`](#menuitem)). |
| `HELP_LINES` | The text shown in the `?` help overlay. |
| `C_RX … C_WALK` | Colour-pair ids, `range(1, 12)`: RX, TX, EVT, ERR, TITLE, DIM, SEL, HDR, OK, WARN, WALK. Consumed by `App.setup`/`App.attr`. |

---

## `MenuItem`

```python
@dataclass
class MenuItem:
    label: str
    cmd: Optional[str]     = None   # direct REPL command, sent on Enter
    prompt: Optional[str]  = None   # opens an input prompt (App._open_prompt key)
    action: Optional[str]  = None   # local UI action (App._do_action)
    submenu: Optional[str] = None   # opens a generated child menu
    hint: str              = ""     # bottom-line help shown while selected
    group: bool            = False  # section header; not selectable
```

Exactly one of `cmd` / `prompt` / `action` / `submenu` is normally set (or
`group=True` for a non-selectable header). `App.activate` dispatches on which one
is present.

---

## `App` — the dashboard

One long-lived instance owns the whole UI. Constructed in `main()` inside
`curses.wrapper`.

### Lifecycle & helpers

#### `__init__(self, stdscr, link, args)`
Wires up all state: the curses screen (`self.scr`), the link, the shared
`Model`, the `feed` deque, a `WalkRunner`, the list of walk directories, view
flags (`show_tx`, `view`, `paused`), focus/selection cursors, the pending-prompt
slot, and the throttle timers (`dirty`, `last_draw`). It also picks the
arrow glyphs (`D→H`/`H→D` vs ASCII `D>H`/`H>D`) from the locale and `--ascii`.
No I/O happens here.

#### `setup(self)`
Curses init: hide the cursor, enable keypad decoding, set a 50 ms `getch`
timeout, and build the colour pairs (falling back to attribute-only styling if
the terminal has no colour). Sets `self.colors`.

#### `attr(self, pid, extra=0) -> int`
Resolves a colour-pair id to a curses attribute. With colour it returns
`color_pair(pid) | extra`; without, it maps the semantic ids onto monochrome
fallbacks (`A_REVERSE`, `A_DIM`, `A_BOLD`). Every draw call goes through this so
the UI degrades cleanly on a colourless terminal.

#### `put(self, y, x, text, attr=0, width=None)`
The one safe write primitive. Clips to the screen bounds and the given width,
and swallows the `curses.error` that a write to the bottom-right corner always
raises. All drawing uses this instead of `addstr` directly.

#### `flash(self, text, secs=2.5)`
Shows a transient status message on the bottom line for `secs` seconds (tracked
via `self.msg` / `self.msg_until`) and marks the screen dirty.

#### `_save_report(self)`  *(key `s`)*
Writes a downloadable conformance report for the most recent finished walk:
verdict, pass/fail/warn counts, then the full run log. It prefers to slice the
real session-log file (from the last `[walk] start` onward); if there's no log
file it falls back to the on-screen feed. Output goes to
`<log-dir>/walk-<name>-<stamp>.txt` via `apex_walk_runner.format_report`. Flashes
the path, or an error if nothing has finished / the write fails.

### Commands & prompts

#### `send(self, cmd)`
Writes a REPL command string to the board (`self.link.send`) and flashes
`sent: <cmd>`. This is the **only** place the UI mutates the device.

#### `_open_prompt(self, kind)`
Opens the single-line input prompt at the bottom of the screen for one of the
argument-taking actions. It builds a `specs` table keyed by `kind`, each entry a
`(label, default, submit)` triple, then stores the active one in `self.prompt`
and shows the text cursor. The `submit` callables validate input and return
`(command-or-callable, error)`. Supported kinds: `throttle`, `power`, `start`,
`enable`, `disable`, `trigger`, `display`, `phys`, `aout`, `mask`, `raw`
(the `:` key), `walk_path`. Device-id prompts default to the first discovered
device (`Model.first_dev`).

Nested helpers (closures) defined inside it:
- **`int_in(lo, hi)`** → returns a parser that accepts an int (any base, via
  `int(s, 0)`) only within `[lo, hi]`, else `None`.
- **`dev_cmd(verb)`** → returns a submit function that validates a device id
  (2..254) and forms `"<verb> <id>"`; used for enable/disable/trigger/display/phys.

#### `_submit_walk_path(self, s)`
Submit handler for the `walk_path` prompt. Resolves a typed path-or-stem against
the walk directories (`resolve_walk_path`) and, on success, returns a **callable**
that starts the walk (`_start_walk`). Returns `(None, "not found")` otherwise.

#### `_submit_start(s)` *(staticmethod)*
Validates the `start <dev> <idx>` prompt: two integers, device 2..254 and
precondition index 0..15. Returns `("start <dev> <idx>", None)` or an error.

#### `_submit_aout(s)` *(staticmethod)*
Validates the motor-current prompt. Accepts `auto`, `raw <code 0..4095>`, or a
millivolt value `0..3300`, mapping each to the matching `aout …` REPL command.

#### `_submit_mask(s)` *(staticmethod)*
Validates the monitor-mask prompt: two hex digits (`0x` optional), `00..ff`,
emitting `mon mask <hh>`.

### Menu activation & submenus

#### `activate(self)`  *(Enter on a menu item)*
Dispatches the selected `MenuItem`: ignore if it's a `group`; else send its
`cmd`, open its `prompt`, enter its `submenu`, or run its local `action`.

#### `_do_action(self, action)`
Decodes the string-encoded local actions: `view:<name>` → `_set_view`;
`menu:back` → `_leave_submenu`; `walk:start:<path>` → `_start_walk`;
`walk:abort` → `_abort_walk`; `walk:rescan` → rebuild the walk submenu;
`toggle_tx` / `toggle_pause` / `clear` → the matching toggles.

#### `_submenu(self, name) -> List[MenuItem]`
Builds a child menu on demand. Only `"walk"` is non-trivial: it lists an "abort"
entry when a walk is running, then one entry per discovered profile
(`list_profiles`, docstring as the hint), then "run from path…", the firmware
built-in `run`, "rescan", and "< back". Any other name yields just a back item.

#### `_enter_submenu(self, name)` / `_leave_submenu(self)`
Push/pop the menu stack (saving and restoring the selection and scroll offset)
so submenus nest cleanly. `Esc`/`Left` leaves one.

#### `_start_walk(self, path)`
Starts a scripted conformance walk via `WalkRunner.start`. Refuses if one is
already running, surfaces a `WalkError` as a flash, refreshes the walk submenu
(so the "abort" entry appears), and snaps the feed to newest.

#### `_abort_walk(self)`  *(key `a`)*
Signals the running walk to stop (`WalkRunner.abort`), or flashes "no walk
running".

### View / feed toggles

#### `_set_view(self, view)`
Switches the feed view to `decoded` / `hex` / `raw`, resets scroll, flashes.

#### `_toggle_tx(self)`  *(key `h`)*
Shows/hides host→device (TX) frames in the feed.

#### `_toggle_pause(self)`  *(key `p`)*
Pauses/resumes the feed. While paused, incoming entries buffer in
`pending_while_paused`; resuming flushes them in and jumps to newest. The model
keeps updating regardless.

#### `_clear_feed(self)`  *(key `c`)*
Empties the feed and the paused backlog, resets scroll.

#### `_menu_label(self, item) -> str`
Returns the display label with a live state indicator for the toggle/view
items: `(*)`/`( )` for the active feed view, `[x]`/`[ ]` for host-TX and pause.

### Input handling

#### `handle_key(self, ch)`
The top-level key dispatcher, run once per `getch`. Order matters: a resize just
marks dirty; an open help overlay closes on any key; an open prompt routes to
`_prompt_key`; otherwise the global keys (`q ? : h x p c a s`) fire, then submenu
`Esc`/`Left`, then focus switching (`Tab`/arrows/`BTab`), then `End`, and finally
focus-specific navigation. In **menu** focus the arrows move the selection and
`Enter` activates; in **feed** focus they scroll (`Enter`/`End` → newest).

#### `_move_sel(self, delta)`
Moves the menu selection by `delta`, **skipping group headers** so the cursor
never lands on a non-selectable row. Stops at the ends.

#### `_prompt_key(self, ch)`
Edits the active input prompt: `Esc` cancels, `Enter` calls the prompt's
`submit` (and, on success, either calls the returned callable or sends the
returned command), Backspace/`Ctrl-U` edit, printable chars append (capped at
80). Validation errors stay on screen without closing the prompt.

### Ingest

#### `pump(self)`
Pulls freshly parsed `FeedEntry` rows from `apex_model.drain(self.link.lines,
self.model)` — which also advances the shared model — and appends them to the
feed (or to the paused backlog). Trims the backlog to `FEED_MAX` and marks the
screen dirty when there's new data or more queued.

### Geometry & drawing

#### `_geom(self) -> (h, w, rx, feed_h)`
Computes layout: terminal height/width, the x where the right pane starts
(`MENU_W + 1`), and the feed height (`h - 2 - STATE_H - 1`). Every draw method
derives its region from this.

#### `draw(self)`
Top-level repaint: erase, bail with a centred message if the terminal is below
`MIN_W×MIN_H`, else draw title, menu, state, feed, bottom line, and the help
overlay if open, then `refresh`.

#### `_draw_title(self, w)`
The top status bar: program name, port, board, `mon` state, tx/view flags,
`[PAUSED]`/`[WALK]` badges on the left; link status, rx rate, and frame counters
(`rx/tx/bad`) on the right.

#### `_draw_menu(self, h)`
Draws the left menu column with the vertical separator, keeps the selection in
view (adjusting `menu_top`), renders group headers, the selected row (with a `>`
marker when the menu has focus), and up/down scroll arrows when the menu
overflows.

#### `_draw_state(self)`
The top-right panel. **HOST** block: flight state (coloured red on FAULT, green
on PROPS_ON_FLYING), armed flag, throttle, power, auto-fire, run status; the
`aout`/GPIO outputs and monitor mask with any drop counters (`rx_ovf`, `masked`,
`ring_ovf`, `bp`); the "last frame N s ago" line with a warning if the firmware
never answered `mon on`; then the walk line. **DEVICES** block: one-to-three
rows per discovered device — id, host-lifecycle status (coloured), class,
activation state, remaining activations, fault bits, mass and name; a second row
of precondition states with host-condition and GPIO bindings; and an OSD row of
the latest `DISPLAY_TEXT` strings. Ends by drawing the TRAFFIC separator/title.

#### `_draw_walk_line(self, y, x, width)`
Renders the one-line walk status from `WalkRunner.status`: `IDLE` hint, or
`RUNNING` with step/description/countdown/elapsed, or `PASSED`/`FAILED`/`ABORTED`
with the outcome, plus the check tallies — each in its own colour.

#### `_entry_rows(self, e, width) -> List[(text, attr)]`
Turns one `FeedEntry` into its display row(s), honouring the current view. Picks
an arrow and colour per kind (`rx`/`tx`/`event`/`err`/`walk`/`sys`/`repl`). In
`raw` view it defers to `_raw_rows` for frames and drops non-bus lines; in
`decoded`/`hex` it formats a timestamp + arrow + decoded summary, and in `hex`
appends the frame's hex bytes on a second line.

#### `_raw_rows(self, ts, arrow, attr, hexstr, width)`
Renders one frame as its raw wire bytes — the `#RX`/`#TX` body plus the trailing
`0x00` delimiter — wrapped across as many rows as the width needs, with a byte
count and a hanging indent.

#### `_draw_feed(self)`
Draws the bottom-right traffic feed. Filters out TX when hidden, builds rows
from newest backwards until it has enough to fill the view plus the scroll
offset, clamps scroll, shows the visible slice, and overlays a "scrolled -N" tag
and a "+N pending" badge when paused.

#### `_draw_bottom(self, h, w)`
The bottom line. When a prompt is open it shows `label: buffer`, any validation
error, the Enter/Esc hint, and positions the text cursor. Otherwise it shows a
flashed message if one is live, else a context-sensitive hint for the selected
item (what Enter will do) plus the global key reminders.

#### `_draw_help(self, h, w)`
Draws the centred `?` help overlay from `HELP_LINES`.

### Main loop

#### `run(self)`
The whole program after setup. Calls `setup()`, starts the link, then loops
until `self.quit`: read a key (`getch`, 50 ms timeout) and dispatch it, `pump()`
new traffic, purge stale devices every 2 s, keep redrawing while a walk runs,
refresh the walk submenu when a walk ends, and repaint on the dirty/elapsed
throttle (~20 fps when busy, at least every 0.5 s). The `finally` block **always**
runs cleanup — abort any running walk, send `mon off` and flush if we started
monitoring, and stop the link — so an exception or `Ctrl-C` never leaves the
board streaming into the next program that opens the port.

---

## `main()`

The entry point / CLI. Builds the argument parser (link args from
`serial_link.add_link_args` plus the local flags above), resolves relative
`--log`/`--log-dir`/`--replay`/`--walks-dir` paths against the invocation
directory (needed under `bazel run`), sets a snappy `ESCDELAY`, resolves a
`--replay` directory to its newest log, then constructs either a `ReplayLink`
(replay) or a real `SerialLink` (`open_link`). Finally it runs
`App(stdscr, link, args).run()` inside `curses.wrapper`, swallows
`KeyboardInterrupt`, and returns a process exit code. `__main__` wires
`sys.exit(main())`.

---

## Collaborator modules

The console delegates everything non-UI to four sibling modules. These are the
entry points `apex_host_tui.py` actually calls; each module has its own fuller
detail in its source.

### `serial_link.py` — transport
- **`add_link_args(ap)`** — registers `--port/--baud/--log/--log-dir/--no-log/--no-mon`.
- **`resolve_relative_paths(args, names)`** — rebases path args onto the launch dir.
- **`open_link(args)`** → a `SerialLink`; **`ReplayLink(path, speed, loop)`** for `--replay`.
- A link exposes `.start()`, `.stop()`, `.send(cmd)`, `.flush_pending()`, the
  `.lines` queue the reader thread fills, and `.port_name` / `.connected`.
  Both subclass `BaseLink`, which also owns the session-log writing.

### `apex_model.py` — decode + state
- **`drain(lines, model)`** — pops every queued `Line`, feeds it through the
  model, and returns the `FeedEntry` rows to display. The console calls this
  once per `pump()`.
- **`Model`** — the shared state the panel reads: `.host` (a `HostState`),
  `.devs` (per-device `DeviceState`), frame counters, `rx_rate()`, `first_dev()`,
  `purge()`. Updated from the `#ST`/`#RX`/`#TX` records and `[host]` log lines.
- **`FeedEntry`** — one display row (kind, dev, class, text, hex, wall-clock).

### `apex_codec.py` — wire format
Frame/COBS/CRC decode and the enum name tables the panel formats with:
`ACT_STATE`, `FLIGHT`, `PRECOND`, `HOST_COND`, `FAULT_BITS`, and the helpers
`name()`, `bits()`, `display_target()`.

### `apex_walk_runner.py` — scripted walks
- **`WalkRunner(link, model, no_mon)`** — runs a walk profile on its own thread
  against the same link + model; `.start(path)`, `.abort()`, `.join()`,
  `.running`, `.status`, `.checks`.
- **`default_walks_dir()`**, **`list_profiles(dirs)`**, **`resolve_walk_path(arg, dirs)`**
  — discover and resolve profiles for the conformance-walk submenu.
- **`format_report(status, checks, log_lines)`** — renders the text report that
  `App._save_report` writes.

Authoring guide for walk profiles: [`walks/README.md`](walks/README.md).
