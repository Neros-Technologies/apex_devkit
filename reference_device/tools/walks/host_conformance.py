"""Host conformance from the device side: discovery, heartbeat, host conditions, commands, recovery.

Scripts the reference device and judges what the host does on the wire.
PASSED means every REQUIRED check held; RECOMMENDED checks only warn.

    bazel run //reference_device/tools:apex_device_walk -- host_conformance -v
"""
import apex_codec as codec
from apex_device_walk import *

# Timeouts and dwell times (seconds).
DISCOVER_S = 15.0     # session up after the profile is applied
REPLY_S = 1.0         # DEVICE_INFO -> first CONFIG_REPLY
CONNECT_S = 5.0       # DEVICE_INFO -> assigned id
STEADY_S = 6.0        # steady-state observation window
GAP_S = 1.25          # longest allowed silence from the host
ACTION_S = 3.0        # an operator action shows up on the wire (automatic operator)
QUIET_S = 1.5         # window in which the host must NOT have sent something
PRECOND_S = 3.0       # a started precondition goes Valid
RETX_S = 1.5          # a lost ACK is answered by a retransmit
SILENCE_S = 8.0       # host notices a silent device (5 s watchdog + margin)
STALE_S = 9.0         # reactive reset once the FAULT slot is recycled (>= 5 s after the fault)
RECOVER_S = 8.0       # session back after a (re-)discovery starts
HOLD_S = 2.5          # device FAULT held this long

# The profile this walk gives the device: one precondition per host behaviour.
P_SLF, P_GND, P_THR, P_FLY, P_MAN, P_CUS = range(6)
THR_PARAM = 30
PROFILE = [
    "pre clear",
    "set act 2", "set exec 600", "set enable 400", "set disable 300",
    "pre add SLF src=timer ms=300 start=auto",
    "pre add GND src=timer ms=200 start=host cond=gnd auto=1",
    f"pre add THR src=timer ms=200 start=host cond=throttle param={THR_PARAM} auto=1",
    "pre add FLY src=gpio pin=4 level=hi ms=100 start=host cond=flying auto=1",
    "pre add MAN src=manual start=host cond=flying auto=0",
    "pre add CUS src=manual start=host cond=custom auto=1",
]
AUTO = {P_GND: "PROPS_ON_GROUND", P_THR: "PROPS_WITH_THROTTLE", P_FLY: "PROPS_ON_FLYING"}
PROMPTED = {P_MAN: "auto_trigger = 0", P_CUS: "host_condition = CUSTOM"}
FLIGHT_VALUES = {0, 1, 2, 3, 255}

CORE = "Core"
ACT = "Activation"

hooks = True   # device firmware has `txmute` / `ackdrop`


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------

def phase(n, title):
    log(f"=== phase {n}: {title} ===")


def note(text):
    log(f"NOTE: {text}")


def ack_name(v):
    return codec.CFG_ACK.get(v, f"0x{v:02x}")


def sent(cid, cmd, since, timeout, msg, idx=None, level=REQUIRED, ref=""):
    """The host sent COMMAND `cmd` (for precondition `idx`) after `since`."""
    return check_until(host_command_count(cmd, since, idx) >= 1, timeout, cid, msg, level=level, ref=ref)


def not_sent(cid, cmd, since, msg, idx=None, level=REQUIRED, ref=""):
    n = value(host_command_count(cmd, since, idx))
    return check(n == 0, cid, f"{msg} (saw {n})", level=level, ref=ref)


def new_session(cid, since, timeout, what, ref):
    """Wait for a session that connected after `since`; returns its id or None."""
    try:
        nid = wait_for_device(timeout, since=since)
    except WalkFailed as e:
        check(False, cid, f"{what} ({e})", ref=ref)
        return None
    check(True, cid, f"{what} (id {nid})", ref=ref)
    wait_until(dev.link == Link.CONNECTED, 2.0)
    return nid


def discovery_checks(cid, since):
    """Judge the host's side of the discovery that started after `since`."""
    obs = value(me().obs)
    info = obs.info
    my_id = value(dev.id)
    replies = host_frames(TT_CONFIG, Cfg.CONFIG_REPLY, since=since)
    check(bool(replies), f"{cid}.reply", "DEVICE_INFO answered with CONFIG_REPLY", ref=f"{CORE} §3.2.2")
    if not replies or info is None:
        return
    r = replies[0]
    p = r.payload
    check(r.dev == codec.DEV_UNASSIGNED, f"{cid}.reply_addr",
          f"CONFIG_REPLY outer device_id is the unassigned marker 0x01 (got {r.dev:#04x})",
          ref=f"{CORE} §3.2.2 'MUST ... match the device_id of the DEVICE_INFO'")
    check(len(p) >= 6, f"{cid}.reply_len", f"CONFIG_REPLY carries its 6-byte payload (got {len(p)})",
          ref=f"{CORE} §3.2.2")
    dt = r.t - info.t_first
    check(dt <= REPLY_S, f"{cid}.reply_fast", f"first CONFIG_REPLY {dt * 1000:.0f} ms after DEVICE_INFO",
          level=RECOMMENDED, ref=f"{CORE} §3.3")
    if len(p) >= 6:
        ack, rid, sel, hmin, hmax = p[1], p[2], p[3], p[4], p[5]
        if ack == CfgAck.PROVISIONAL:
            check(rid == 0, f"{cid}.prov_id_withheld", f"ACK_PROVISIONAL withholds the id (got {rid:#04x})",
                  ref=f"{CORE} §3.2.2 '0x00 on ACK_PROVISIONAL'")
        check(1 <= hmin <= hmax, f"{cid}.host_range", f"host class-version range is contiguous ({hmin}..{hmax})",
              ref=f"{CORE} §3.2.2 host_class_min / host_class_max")
        want = min(info.cv_max, hmax)
        check(sel == want and info.cv_min <= sel, f"{cid}.class_version",
              f"selected_class_version {sel} = min(device max {info.cv_max}, host max {hmax})",
              ref=f"{CORE} §3.2.2 'never selects below the maximum mutual version'")
    check(2 <= my_id <= 0xFE, f"{cid}.id_range", f"assigned device_id {my_id:#04x} is in 0x02..0xFE",
          ref=f"{CORE} §3.1.3")
    if obs.attached_t:
        dt = obs.attached_t - info.t_first
        check(dt <= CONNECT_S, f"{cid}.id_in_time", f"id assigned {dt:.2f} s after the first DEVICE_INFO",
              ref=f"{CORE} §3.5 (a pre-CONNECTED device times out after 5 s)")
        # Provisional phase: everything before the terminal ACK_OK is addressed to 0x01.
        early = [f for f in host_frames(since=since) if f.t < obs.attached_t and f.dev != codec.DEV_BROADCAST]
        stray = sorted({f.dev for f in early if f.dev != codec.DEV_UNASSIGNED})
        check(not stray, f"{cid}.pre_latch_addr",
              "pre-assignment frames are addressed to 0x01" + (f" (also {[hex(x) for x in stray]})" if stray else ""),
              ref=f"{CORE} §3.3 'all frames still at device_id = 0x01'")
    if obs.config_ack:
        t_ack = obs.config_ack[0][0]
        gated = [f for f in host_frames(dev=my_id, since=since) if f.tt != TT_CONFIG and f.t < t_ack]
        check(not gated, f"{cid}.class_gated", f"no class traffic before CONFIG_ACK ({len(gated)} early frame(s))",
              ref=f"{CORE} §3.3 'class traffic stays gated until CONNECTED'")
    if obs.cap_t:
        t_cap = obs.cap_t[0]
        check_until(host_frame_count(TT_ACTIVATION, Act.HOST_DISPLAY_INFO, my_id, since) >= 1, 1.0,
                    f"{cid}.display_info", "HOST_DISPLAY_INFO sent after CAPABILITY",
                    level=RECOMMENDED, ref=f"{ACT} §6.7 'should send one ... immediately after CAPABILITY'")
        di = host_frames(TT_ACTIVATION, Act.HOST_DISPLAY_INFO, my_id, since)
        if di:
            dt = di[0].t - t_cap
            check(dt <= 0.5, f"{cid}.display_info_fast", f"HOST_DISPLAY_INFO {dt * 1000:.0f} ms after CAPABILITY",
                  level=RECOMMENDED, ref=f"{ACT} §6.7")
            check(len(di[0].payload) >= 3, f"{cid}.display_info_len",
                  f"HOST_DISPLAY_INFO carries char_limit and n_banner_lines ({len(di[0].payload)} bytes)",
                  level=RECOMMENDED, ref=f"{ACT} §6.7")


def validate_locally(indices):
    """Bring preconditions to Valid from the device side (no host involved)."""
    for i in indices:
        st = value(dev.precond[i])
        if st == Precond.VALID:
            continue
        if st == Precond.NOT_STARTED:
            dev.start(i)
        dev.passed(i)


def host_starts_preconditions(cid):
    """Fly GND -> THROTTLE -> FLYING and judge each START_PRECONDITION. Ends READY."""
    w = operator.wait(ACTION_S)
    ref_auto = f"{ACT} §6.3 auto_trigger = 1 'should send START_PRECONDITION autonomously'"
    ref_early = f"{ACT} §6.3 host-condition bindings declare *when* the host starts"

    t = now()
    operator.stage(Stage.GND)
    check_until(dev.host_flight == FlightState.PROPS_ON_GND, w, f"{cid}.gnd.host_state",
                "HOST_STATE reports PROPS_ON_GND", ref=f"{CORE} §3.2.5")
    sent(f"{cid}.gnd.start", Command.START_PRECONDITION, t, w, "START for the PROPS_ON_GROUND precondition",
         idx=P_GND, level=RECOMMENDED, ref=ref_auto)
    sleep(QUIET_S)
    for i in (P_THR, P_FLY):
        not_sent(f"{cid}.gnd.not_early{i}", Command.START_PRECONDITION, t,
                 f"no START for precondition {i} ({AUTO[i]}) while only on the ground", idx=i,
                 level=RECOMMENDED, ref=ref_early)

    if operator.automatic:
        low = max(1, THR_PARAM // 3)
        t2 = now()
        operator.throttle(low)
        sleep(QUIET_S)
        not_sent(f"{cid}.thr.below", Command.START_PRECONDITION, t2,
                 f"no START for PROPS_WITH_THROTTLE at {low}% (threshold {THR_PARAM}%)", idx=P_THR,
                 level=RECOMMENDED, ref=f"{ACT} §6.3 condition_param")
        operator.throttle(THR_PARAM + 20)
    else:
        operator.stage(Stage.THROTTLE)
    sent(f"{cid}.thr.start", Command.START_PRECONDITION, t, w,
         f"START for the PROPS_WITH_THROTTLE({THR_PARAM}) precondition", idx=P_THR, level=RECOMMENDED, ref=ref_auto)
    not_sent(f"{cid}.thr.not_early", Command.START_PRECONDITION, t,
             "no START for PROPS_ON_FLYING before take-off", idx=P_FLY, level=RECOMMENDED, ref=ref_early)

    operator.stage(Stage.FLYING)
    check_until(dev.host_flight == FlightState.PROPS_ON_FLYING, w, f"{cid}.fly.host_state",
                "HOST_STATE reports PROPS_ON_FLYING", ref=f"{CORE} §3.2.5")
    started = sent(f"{cid}.fly.start", Command.START_PRECONDITION, t, w,
                   "START for the PROPS_ON_FLYING precondition", idx=P_FLY, level=RECOMMENDED, ref=ref_auto)
    if started:
        check_until(dev.precond[P_FLY] == Precond.VALID, PRECOND_S, f"{cid}.fly.pin4",
                    "host drives connector Pin 4 high for the GPIO-bound precondition (needs the D4 wire)",
                    level=RECOMMENDED, ref=f"{ACT} §6.3 gpio_bindings")
    sleep(QUIET_S)
    for i, why in PROMPTED.items():
        not_sent(f"{cid}.prompted{i}", Command.START_PRECONDITION, t,
                 f"precondition {i} ({why}) is not started without the pilot", idx=i,
                 ref=f"{ACT} §6.3 / §4.1 'waits for manual confirmation'")
    c = value(me().cap)
    n_pre = c.n_precond if c else len(PROFILE)
    bad = sorted({a for _, cmd, a in host_stats(t).commands if cmd == Command.START_PRECONDITION and a >= n_pre})
    check(not bad, f"{cid}.idx_valid", "every START_PRECONDITION names a declared precondition"
          + (f" (also {bad})" if bad else ""), ref=f"{ACT} §6.2")
    counts = {i: value(host_command_count(Command.START_PRECONDITION, t, i)) for i in AUTO}
    check(all(n <= 1 for n in counts.values()), f"{cid}.start_once",
          f"an ACKed START_PRECONDITION is not repeated (per precondition: {counts})",
          level=RECOMMENDED, ref=f"{ACT} §7.2 retransmit only when no ACK arrives")

    # The pilot confirms the prompted ones; the device then validates them itself.
    for i in PROMPTED:
        t3 = now()
        operator.start(i)
        if not sent(f"{cid}.confirm{i}", Command.START_PRECONDITION, t3, w,
                    f"START for precondition {i} once the pilot confirms", idx=i, level=RECOMMENDED,
                    ref=f"{ACT} §4.1"):
            dev.start(i)
        dev.passed(i)
    validate_locally(AUTO)   # anything the host left unstarted (already warned above)
    wait_until(dev.state == DeviceState.READY, 5.0)


def enable_via_operator(cid, timeout):
    t = now()
    operator.enable()
    sent(f"{cid}.sent", Command.SET_ENABLED, t, timeout, "host sends SET_ENABLED", ref=f"{ACT} §7.1 step 6")
    return t, check_until(dev.state == DeviceState.ENABLED, 3.0, f"{cid}.enabled",
                          "device ENABLED (via ENABLING: enable_time_ms = 400)", ref=f"{ACT} §3")


# ---------------------------------------------------------------------------
# the walk
# ---------------------------------------------------------------------------

def walk():
    global hooks

    # ---- 0. prerequisites (hard) -----------------------------------------
    phase(0, "prerequisites: test hooks off, operator ready, walk profile applied")
    wait_until(dev.link != None, 3.0)  # noqa: E711 - a #DS record has arrived
    hooks = dev.txmute(False) and dev.ackdrop(0)
    if not hooks:
        note("device firmware lacks `txmute` / `ackdrop`: rebuild and flash //reference_device; "
             "the lost-ACK and silence phases are skipped")
    if operator.available:
        operator.prepare()
        if not operator.automatic:
            note("manual operator: follow each ACTION line on the host")
    else:
        note("no operator: the phases that need someone to fly the host are skipped "
             "(attach the host emulator, or pass --operator manual)")
    t0 = now()
    dev.profile(PROFILE)
    try:
        wait_until(dev.link == Link.CONNECTED, DISCOVER_S)
    except WalkFailed:
        diagnose_no_session(t0)
        return
    my_id = value(dev.id)
    wait_until(me().cap != None, 3.0)  # noqa: E711

    # ---- 1. discovery ------------------------------------------------------
    phase(1, "discovery: CONFIG_REPLY, id assignment, class gating, HOST_DISPLAY_INFO")
    discovery_checks("disc", t0)
    beacons = [f for f in frames("tx") if f.pv == codec.PV_BEACON and len(f.payload) >= 5]
    if beacons:
        b = beacons[-1].payload
        lo, hi = int.from_bytes(b[1:3], "little"), int.from_bytes(b[3:5], "little")
        check(1 <= lo <= hi <= 65534 and lo <= 1, "disc.beacon_range",
              f"host VERSION_BEACON range {lo}..{hi} is valid and includes wire v1", ref=f"{CORE} §3.6.2")
    else:
        note("no host VERSION_BEACON captured (the device already held one before monitoring began)")

    # ---- 2. steady state ---------------------------------------------------
    phase(2, f"steady state ({STEADY_S:g} s window): heartbeat floor, HOST_STATE, silence on the class channel")
    sleep(1.5)   # let the discovery traffic settle before judging beacons
    t = now()
    sleep(STEADY_S)
    s = host_stats(t)
    log(f"steady: {s}")
    check(s.tx_gap_max <= GAP_S, "steady.tx_floor",
          f"host never silent for > 1 s (max gap {s.tx_gap_max:.2f} s; the device re-discovers at 5 s)",
          ref=f"{CORE} §3.5 'each side must send at least one frame per second'")
    check(s.hs_count >= STEADY_S - 1 and s.hs_gap_max <= GAP_S and s.hs_rate <= 5.5, "steady.host_state_rate",
          f"HOST_STATE at 1-5 Hz ({s.hs_count} in {STEADY_S:g} s, max gap {s.hs_gap_max:.2f} s)",
          level=RECOMMENDED, ref=f"{CORE} §3.2.5 'should send HOST_STATE periodically at 1-5 Hz'")
    if s.hs_count:
        check(s.hs_not_broadcast == 0, "steady.host_state_broadcast", "HOST_STATE is a broadcast (device_id 0xFF)",
              ref=f"{CORE} §3.2.5 Transport")
        check(s.hs_short == 0, "steady.host_state_len", "HOST_STATE carries flight_state and warnings",
              ref=f"{CORE} §3.2.5")
        odd = sorted(s.hs_flights - FLIGHT_VALUES)
        check(not odd, "steady.flight_values", f"flight_state values are defined ones (saw {sorted(s.hs_flights)})",
              ref=f"{CORE} §3.2.5")
        check(s.hs_warn_or & 0xFE == 0, "steady.warn_reserved",
              f"warnings bits 1-7 zero (OR 0x{s.hs_warn_or:02x})", level=RECOMMENDED, ref=f"{CORE} §3.2.5")
    check(s.beacons == 0, "steady.no_beacons", f"no VERSION_BEACON inside the session (saw {s.beacons})",
          ref=f"{CORE} §3.6.2 'MUST stop beaconing once a session is established'")
    check(s.versions <= {1}, "steady.wire_version", f"every session frame is wire v1 (saw {sorted(s.versions)})",
          ref=f"{CORE} §3.6.1 single-version sessions")
    others = sorted(s.addressed - {my_id, codec.DEV_BROADCAST})
    check(not others, "steady.addressing",
          f"frames are addressed to this device ({my_id:#04x}) or broadcast"
          + (f" (also {[hex(x) for x in others]})" if others else ""), level=RECOMMENDED, ref=f"{CORE} §3.1.3")
    arm = [c for c in s.commands if c[1] in (Command.SET_ENABLED, Command.TRIGGER)]
    check(not arm, "steady.no_arming", f"no SET_ENABLED / TRIGGER while the device is still VALIDATING ({len(arm)})",
          ref=f"{ACT} §3 'triggers fire only in ENABLED'")
    if value(dev.host_flight) == FlightState.STANDBY:
        starts = [c for c in s.commands if c[1] == Command.START_PRECONDITION]
        check(not starts, "steady.no_early_start",
              f"no START_PRECONDITION while the host is in STANDBY ({len(starts)})",
              level=RECOMMENDED, ref=f"{ACT} §6.3 host-condition bindings")

    # ---- 3. host conditions ------------------------------------------------
    phase(3, "host conditions: autonomous START_PRECONDITION per binding, prompts left to the pilot")
    if operator.available:
        host_starts_preconditions("cond")
    else:
        note("skipping the host-condition checks (no operator); validating the preconditions locally")
        validate_locally(range(1, len(AUTO) + len(PROMPTED) + 1))
        wait_until(dev.state == DeviceState.READY, 5.0)

    # ---- 4. commands -------------------------------------------------------
    phase(4, "commands: lost-ACK retransmit, SET_ENABLED, TRIGGER, SET_DISABLED")
    if not operator.available:
        note("skipping the command checks (no operator)")
    else:
        w = operator.wait(ACTION_S)
        if hooks:
            dev.ackdrop(1)
        t = now()
        operator.enable()
        got = sent("cmd.enable.sent", Command.SET_ENABLED, t, w, "host sends SET_ENABLED", ref=f"{ACT} §7.1 step 6")
        if hooks and got:
            check_until(host_command_count(Command.SET_ENABLED, t) >= 2, RETX_S, "cmd.retransmit",
                        "SET_ENABLED retransmitted when its ACK is lost", level=RECOMMENDED,
                        ref=f"{ACT} §7.2 'should retransmit the command'")
            tx = host_commands(Command.SET_ENABLED, t)
            if len(tx) >= 2:
                dt = tx[1].t - tx[0].t
                check(0.15 <= dt <= 0.7, "cmd.retransmit.timing", f"retransmit after {dt * 1000:.0f} ms",
                      level=RECOMMENDED, ref=f"{ACT} §7.2 recommended 200-500 ms")
        if hooks:
            dev.ackdrop(0)
        enabled = check_until(dev.state == DeviceState.ENABLED, 3.0, "cmd.enable.enabled",
                              "device ENABLED (via ENABLING: enable_time_ms = 400)", ref=f"{ACT} §3")
        sleep(QUIET_S)
        s = host_stats(t)
        n_en = sum(1 for c in s.commands if c[1] == Command.SET_ENABLED)
        check(n_en <= 3, "cmd.enable.no_flood", f"SET_ENABLED sent at most 3 times ({n_en})",
              level=RECOMMENDED, ref=f"{ACT} §7.2 'up to 3 attempts'")
        undo = [c for c in s.commands if c[1] == Command.SET_DISABLED]
        check(not undo and not s.resets and value(dev.link) == Link.CONNECTED, "cmd.enable.shape",
              "host accepts the ENABLING -> ENABLED shape (no SET_DISABLED / RESET_REQUEST in reply)",
              ref=f"{ACT} §3 'A host must accept both shapes'")

        if enabled:
            rem0 = value(dev.remaining)
            t = now()
            operator.trigger()
            sent("cmd.trigger.sent", Command.TRIGGER, t, w, "host sends TRIGGER", ref=f"{ACT} §7.1 step 7")
            check_until(dev.remaining == rem0 - 1, 3.0, "cmd.trigger.fired",
                        f"the device executed once (activations_remaining {rem0} -> {rem0 - 1})", ref=f"{ACT} §6.5")
            check_until(dev.state == DeviceState.ENABLED, 3.0, "cmd.trigger.settles",
                        "device back in ENABLED after the action", ref=f"{ACT} §3")
            sleep(QUIET_S)
            n_tr = value(host_command_count(Command.TRIGGER, t))
            check(n_tr == 1, "cmd.trigger.once", f"one ACKed TRIGGER is one COMMAND (saw {n_tr})",
                  level=RECOMMENDED, ref=f"{ACT} §7.2")
            check(value(dev.remaining) == rem0 - 1, "cmd.trigger.single_shot",
                  f"exactly one activation was spent (remaining {value(dev.remaining)})", ref=f"{ACT} §7.2")

            t = now()
            operator.disable()
            sent("cmd.disable.sent", Command.SET_DISABLED, t, w, "host sends SET_DISABLED", ref=f"{ACT} §7.1 step 6")
            check_until(dev.state == DeviceState.READY, 3.0, "cmd.disable.ready",
                        "device back in READY (via DISABLING)", ref=f"{ACT} §3")

    # ---- 5. device-initiated re-enumeration -------------------------------
    phase(5, "device-announced RESET_REQUEST: slot freed, new session, state read rather than presumed")
    old = value(dev.id)
    flying = operator.available and value(dev.host_flight) == FlightState.PROPS_ON_FLYING
    t = now()
    dev.reenum()
    nid = new_session("reenum.reconnect", t, RECOVER_S, "host serves a fresh discovery after the device's RESET_REQUEST",
                      f"{CORE} §3.2.13 Host obligations")
    if nid is not None:
        # As in phase 1: let the new session's CAPABILITY reach the model first, or the
        # HOST_DISPLAY_INFO checks in discovery_checks() are skipped on a race.
        wait_until(me().cap != None, 3.0)  # noqa: E711
        discovery_checks("reenum", t)
        sleep(QUIET_S)
        if nid != old:
            obs = value(me().obs)
            stale = [f for f in host_frames(dev=old, since=t) if f.t > obs.attached_t]
            check(not stale, "reenum.slot_freed",
                  f"nothing addressed to the old id {old:#04x} after the new assignment ({len(stale)} frame(s))",
                  ref=f"{CORE} §3.2.13 'frees the device's slot'")
        if flying:
            n = value(host_command_count(Command.START_PRECONDITION, t))
            check(n == 0, "reenum.no_restart",
                  f"no START_PRECONDITION for preconditions STATUS already reports Valid ({n} sent)",
                  level=RECOMMENDED, ref=f"{ACT} §7.4 'the host reads that state rather than presuming'")
        n = value(host_command_count(Command.SET_ENABLED, t)) + value(host_command_count(Command.TRIGGER, t))
        check(n == 0, "reenum.no_rearm", f"the host does not enable or trigger on its own after re-enumeration ({n})",
              ref=f"{ACT} §7.4 'a successor host never inherits a payload it did not itself arm'")

    # ---- 6. device silence, then a stale session --------------------------
    phase(6, "device silence: 5 s watchdog, port back to beaconing, reactive RESET_REQUEST for the stale id")
    if not hooks:
        note("skipping the silence phase (firmware lacks `txmute`)")
    elif value(dev.link) != Link.CONNECTED:
        note("skipping the silence phase (no session)")
    else:
        stale_id = value(dev.id)
        dev.txmute(True)
        wait_until(dev.mute == True, 2.0)  # noqa: E712
        last_tx = max([f.t for f in device_frames(dev=stale_id)] or [now()])
        t = now()
        noticed = check_until(host_beacon_count(t) >= 1, SILENCE_S, "silence.beacons_resume",
                              "host drops the silent device and beacons on the port again",
                              ref=f"{CORE} §3.5 host watchdog; §3.6.2 rule 1 (a FAULT slot's port is unlinked)")
        if noticed:
            first = [f for f in frames("tx", since=t) if f.pv == codec.PV_BEACON][0].t
            dt = first - last_tx
            check(dt >= 4.0, "silence.not_early", f"the slot was held for the 5 s window ({dt:.1f} s of silence)",
                  level=RECOMMENDED, ref=f"{CORE} §3.5 '5-second window'")
        if operator.reports:
            check_until(device(stale_id).status == Lifecycle.FAULT, 2.0, "silence.fault_surfaced",
                        "host marks the device FAULT", level=RECOMMENDED,
                        ref=f"{CORE} §3.5 'should mark the device as FAULT and surface that state'")
        s = host_stats(t)
        check(s.tx_gap_max <= GAP_S, "silence.host_alive", f"host keeps transmitting meanwhile (max gap {s.tx_gap_max:.2f} s)",
              ref=f"{CORE} §3.5")

        # The device still believes it is CONNECTED: its next frame carries a stale id.
        t = now()
        dev.txmute(False)
        reset = check_until(host_frame_count(TT_CONFIG, Cfg.RESET_REQUEST, stale_id, t) >= 1, STALE_S,
                            "silence.reactive_reset",
                            f"addressed RESET_REQUEST for the stale id {stale_id:#04x} once its FAULT slot is recycled",
                            level=RECOMMENDED, ref=f"{CORE} §3.8 reactive reset; §3.3.1 recycling")
        nid = None
        if reset:
            nid = new_session("silence.reconnect", t, RECOVER_S, "the device is back in a fresh session",
                              f"{CORE} §3.8 'bounds recovery at roughly one second'")
            n = len(host_frames(TT_CONFIG, Cfg.RESET_REQUEST, stale_id, t))
            span = max(1.0, now() - t)
            check(n <= span + 1, "silence.reset_rate", f"reactive resets rate-limited to 1 Hz ({n} in {span:.1f} s)",
                  level=RECOMMENDED, ref=f"{CORE} §3.8 '<= 1 Hz per id'")
        if nid is None:
            note("recovering the session from the device side (`reenum`)")
            t = now()
            dev.reenum()
            nid = new_session("silence.recover", t, RECOVER_S, "host accepts the device again",
                              f"{CORE} §3.3")

    # ---- 7. device fault, then a fresh device ------------------------------
    phase(7, "device FAULT: session kept, nothing armed; then a re-armed device is served from scratch")
    if value(dev.link) != Link.CONNECTED:
        fail("no session before the fault phase")
    t = now()
    dev.fault_latch()
    wait_until(dev.state == DeviceState.FAULT, 2.0)
    sleep(HOLD_S)
    s = host_stats(t)
    check(s.tx_gap_max <= GAP_S and value(dev.link) == Link.CONNECTED, "fault.session_kept",
          f"host keeps the session with a FAULT device (max gap {s.tx_gap_max:.2f} s)",
          ref=f"{CORE} §3.3 'no host verdict terminates the session'")
    arm = [c for c in s.commands if c[1] in (Command.SET_ENABLED, Command.TRIGGER)]
    check(not arm, "fault.no_arming", f"no SET_ENABLED / TRIGGER to a device reporting FAULT ({len(arm)})",
          level=RECOMMENDED, ref=f"{ACT} §3 FAULT")
    t = now()
    dev.rearm()
    nid = new_session("fault.rearm.reconnect", t, RECOVER_S, "host re-discovers the re-armed device",
                      f"{CORE} §3.2.13")
    ready = False
    if nid is not None:
        wait_until(me().cap != None, 3.0)  # noqa: E711
        wait_until(dev.host_flight != None, 2.5)  # noqa: E711 - first HOST_STATE of the session
        if operator.available and value(dev.host_flight) == FlightState.PROPS_ON_FLYING:
            w = operator.wait(ACTION_S)
            for i, cond in AUTO.items():
                sent(f"fault.rearm.start{i}", Command.START_PRECONDITION, t, w,
                     f"new session: START for {cond} (still met) is sent again", idx=i, level=RECOMMENDED,
                     ref=f"{ACT} §7.4 / §6.3 bindings are per session")
            check_until(dev.precond[P_FLY] == Precond.VALID, PRECOND_S, "fault.rearm.pin4",
                        "host drives Pin 4 for the GPIO-bound precondition again", level=RECOMMENDED,
                        ref=f"{ACT} §6.3 gpio_bindings")
            sleep(QUIET_S)
            for i, why in PROMPTED.items():
                not_sent(f"fault.rearm.prompted{i}", Command.START_PRECONDITION, t,
                         f"precondition {i} ({why}) still waits for the pilot", idx=i, ref=f"{ACT} §6.3 / §4.1")
        validate_locally(range(1, len(AUTO) + len(PROMPTED) + 1))
        wait_until(dev.state == DeviceState.READY, 5.0)
        ready = True

    # ---- 8. exhaustion -----------------------------------------------------
    phase(8, "exhaustion: last activation spent -> EXPENDED, port beacons for a replacement")
    if not (operator.available and ready):
        note("skipping exhaustion (no operator, or the device is not READY)")
    else:
        w = operator.wait(ACTION_S)
        spent = True
        while value(dev.remaining) > 0:
            if value(dev.state) == DeviceState.READY:
                _, ok = enable_via_operator("exh.enable", w)
                if not ok:
                    spent = False
                    break
            r = value(dev.remaining)
            t = now()
            operator.trigger()
            if not check_until(dev.remaining == r - 1, w + 3.0, f"exh.trigger{r}",
                               f"activations_remaining {r} -> {r - 1}", ref=f"{ACT} §6.5"):
                spent = False
                break
            wait_until(dev.state.is_in(DeviceState.ENABLED, DeviceState.EXHAUSTED), 3.0)
        if spent:
            wait_until(dev.state == DeviceState.EXHAUSTED, 3.0)
            t = now()
            if operator.reports:
                check_until(me().status == Lifecycle.EXPENDED, 3.0, "exh.expended",
                            "host moves the device to EXPENDED", ref=f"{ACT} §7.3 'must transition ... to EXPENDED'")
            check_until(host_beacon_count(t) >= 1, 3.0, "exh.beacons_resume",
                        "host beacons past the expended device, ready for a replacement",
                        level=RECOMMENDED, ref=f"{CORE} §3.6.2 rule 1 (an EXPENDED slot's port is unlinked)")
            sleep(QUIET_S)
            s = host_stats(t)
            check(not s.commands, "exh.no_commands", f"no COMMAND to an EXHAUSTED device ({len(s.commands)})",
                  level=RECOMMENDED, ref=f"{ACT} §3 EXHAUSTED")
            check(s.tx_gap_max <= GAP_S and value(dev.link) == Link.CONNECTED, "exh.session_kept",
                  "the expended session is still serviced", ref=f"{CORE} §3.6.2 'the expended session is not disturbed'")

    # ---- 9. wrap-up --------------------------------------------------------
    phase(9, "wrap-up: host disarmed, device back on its default profile")
    s = host_stats(t0)
    check(s.versions <= {1}, "final.wire_version", f"every session frame was wire v1 (saw {sorted(s.versions)})",
          ref=f"{CORE} §3.6.1")
    if operator.available:
        operator.restore()
    if hooks:
        dev.txmute(False)
        dev.ackdrop(0)
    dev.profile(["preset default"])
    log("=== host conformance walk complete; see REPORT ===")


def diagnose_no_session(t0):
    """Fail with a reason derived from what the host sent since t0."""
    replies = host_frames(TT_CONFIG, Cfg.CONFIG_REPLY, since=t0)
    beacons = [f for f in frames("tx", since=t0) if f.pv == codec.PV_BEACON]
    link = value(dev.link)
    if replies:
        ack = replies[-1].payload[1] if len(replies[-1].payload) > 1 else 0xFF
        if ack not in (CfgAck.OK, CfgAck.PROVISIONAL):
            fail(f"the host rejected this device with ACK_{ack_name(ack)}")
        fail(f"the host answered DEVICE_INFO but never delivered a terminal ACK_OK (device link {link.name})")
    if device_frames(TT_CONFIG, Cfg.DEVICE_INFO, since=t0):
        fail("the device sent DEVICE_INFO but the host never answered")
    if beacons:
        fail("the host beacons but the device never got as far as DEVICE_INFO (wire-version ranges disjoint?)")
    fail("nothing from the host: no VERSION_BEACON, no traffic (UART wiring? try `uart swap on`; host powered?)")
