"""Example host conformance: discovery, steady state, command policy, recovery.

Drives an activation-class device the way an example airframe host does and
records a checklist. PASSED means every REQUIRED check held; RECOMMENDED
checks only warn. Needs firmware with `airframe`, `hb`, `warn` and `rstreq`.

    bazel run //host_emulator/tools:apex_walk -- example_conformance -v
"""
import apex_codec as codec
from apex_walk import *

# Timeouts and dwell times (seconds unless noted).
DISCOVER_S = 20.0     # device discovered after the phase-0 RESET_REQUEST
READY_S = 20.0        # preconditions -> READY after the last host stage
PRECOND_S = 5.0       # a started precondition reaches Running/Valid
ACK_MS = 300.0        # ACK latency bound as measured through the VCP
GAP_S = 1.25          # longest allowed silence between device frames
STEADY_S = 6.0        # observation window in STANDBY
ENABLE_MIN_S = 2.0    # floor for the 2 x enable/disable time bound
REDISCOVER_S = 8.0    # re-discovery after host silence
SETTLE_S = 0.5        # after an ACK, before counting ACKs / reading state
STAGE_S = 1.0         # dwell after each host stage before issuing STARTs
LATCH_S = 2.0         # host condition dropped during the latch check
HOLD_S = 2.5          # each host-state robustness case
DISPLAY_CHARS = 10    # example host HOST_DISPLAY_INFO char_limit

HOST_IFACES = int(Iface.I2C) | int(Iface.GPIO) | int(Iface.CVBS)
HOST_EVALUABLE = {HostCond.HOVER, HostCond.ALT_ABOVE, HostCond.ALT_BELOW, HostCond.GPS_FIX,
                  HostCond.PROPS_ON_FLYING, HostCond.PROPS_ON_GROUND, HostCond.PROPS_WITH_THROTTLE,
                  HostCond.PROPS_ON_FLYING_TIMER}
PROXIED = {HostCond.HOVER, HostCond.ALT_ABOVE, HostCond.ALT_BELOW, HostCond.GPS_FIX}   # fired at FLYING

HOST = "example host"
CORE = "Core"
ACT = "Activation"
LIVE = (Lifecycle.CONNECTED, Lifecycle.EXPENDED)

dut = device   # rebound to device(<id>) after every (re-)discovery


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------

def phase(n, title):
    log(f"=== phase {n}: {title} ===")


def note(text):
    log(f"NOTE: {text}")


def cond_name(cond):
    return HostCond(cond).name if cond in HostCond._value2member_map_ else f"0x{cond:02x}"


def ack_name(r):
    try:
        return AckResult(r).name
    except ValueError:
        return f"0x{r:02x}"


def send_and_ack(cid, cmd, do, results, ref="", level=REQUIRED):
    """Send one COMMAND via do(); expect an ACK <= ACK_MS with a result in `results`."""
    t = now()
    do()
    check_until(dut.ack_count(cmd, t) >= 1, 1.0, f"{cid}.ack",
                f"{cmd.name} answered by an ACK", level=level, ref=f"{ACT} §6.6 one ACK per COMMAND")
    a = value(dut.last_ack(cmd, t))
    if a is not None:
        check(a.latency_ms <= ACK_MS, f"{cid}.latency",
              f"ACK within {ACK_MS:.0f} ms (measured {a.latency_ms:.0f} ms)", ref=f"{ACT} §8 ACK <= 200 ms")
        want = ", ".join(r.name for r in results)
        check(a.result in {int(r) for r in results}, f"{cid}.result",
              f"result {ack_name(a.result)} (expected {want})", level=level, ref=ref)
    return t, a


def ack_once(cid, cmd, t):
    n = value(dut.ack_count(cmd, t)) + value(dut.orphan_count(cmd, t))
    check(n == 1, f"{cid}.ack_once", f"exactly one ACK for the {cmd.name} COMMAND (got {n})",
          ref=f"{ACT} §6.6 'exactly one ACK frame'")


def no_fault(cid, msg="no fault raised"):
    f = value(dut.fault) or 0
    check(f & FAULT_LATCHED_MASK == 0 and value(dut.state) != DeviceState.FAULT, cid,
          f"{msg} (fault_flags=0x{f:04x})", ref=f"{ACT} §6.6 'a reject never sets a fault flag'")


def cap():
    return value(dut.cap)


def host_command_index():
    c = cap()
    return c.trig.index(int(TrigCat.HOST_COMMAND)) if c and int(TrigCat.HOST_COMMAND) in c.trig else None


def cond_met_at(cond, stage):
    """Whether the example host would consider `cond` met at this emulator stage."""
    if cond == HostCond.PROPS_ON_GROUND:
        return stage in (Stage.GND, Stage.THROTTLE, Stage.FLYING)
    if cond == HostCond.PROPS_WITH_THROTTLE:
        return stage in (Stage.THROTTLE, Stage.FLYING)
    if cond in (HostCond.PROPS_ON_FLYING, HostCond.PROPS_ON_FLYING_TIMER):
        return stage == Stage.FLYING
    if cond in PROXIED:
        return stage == Stage.FLYING
    return False


def drive_preconditions(cid="pre"):
    """Walk GND -> THROTTLE -> FLYING and START each bound precondition once."""
    c = cap()
    binds = list(c.hostcond) if c else []          # (precond_idx, host_condition, param, auto)
    thr = 60
    for _, cond, param, _ in binds:
        if cond == HostCond.PROPS_WITH_THROTTLE:
            thr = max(thr, min(100, int(param)))
    started = {}
    for stage in (Stage.GND, Stage.THROTTLE, Stage.FLYING):
        set(host.stage, stage)
        if stage == Stage.THROTTLE and thr != 60:
            set(host.throttle, thr)
        sleep(STAGE_S)
        for idx, cond, param, auto in binds:
            if idx in started or not cond_met_at(cond, stage):
                continue
            if value(dut.precond[idx]) != Precond.NOT_STARTED:
                continue
            if not auto:
                note(f"precond {idx} <- {cond_name(cond)} is not auto_trigger; the host would prompt the operator")
            if cond in PROXIED:
                note(f"precond {idx} <- {cond_name(cond)} needs FC sensors; proxied by the FLYING stage")
            t, a = send_and_ack(f"{cid}.start{idx}", Command.START_PRECONDITION,
                                lambda i=idx: start_precondition(dut, i), {AckResult.ACCEPTED},
                                ref=f"{HOST} auto-start; {ACT} §6.2")
            started[idx] = t
            check_until(dut.precond[idx].is_in(Precond.RUNNING, Precond.VALID), PRECOND_S,
                        f"{cid}.progress{idx}", f"precondition {idx} leaves NotStarted", ref=f"{ACT} §4")
    ready = check_until(dut.state == DeviceState.READY, READY_S, f"{cid}.ready",
                        f"device READY within {READY_S:g} s of the last stage", ref=f"{ACT} §3 READY")
    if c and ready:
        allv = all(value(dut.precond[i]) == Precond.VALID for i in range(c.n_precond))
        check(allv, f"{cid}.all_valid", "every precondition Valid", ref=f"{ACT} §4.1")
    return ready


def rediscover(cid, since, timeout):
    """Wait for a new session after `since` and rebind dut; returns the id or None."""
    global dut
    try:
        nid = wait_for_device(timeout, since=since)
    except WalkFailed as e:
        check(False, f"{cid}.reconnect", f"device re-discovers and reaches CONNECTED ({e})",
              ref=f"{CORE} §3.5 / §3.2.13")
        return None
    dut = device(nid)
    check(True, f"{cid}.reconnect", f"device reconnected as id {nid}", ref=f"{CORE} §3.5 / §3.2.13")
    check_until(dut.cap != None, 5.0, f"{cid}.cap_resent",  # noqa: E711
                "CAPABILITY re-sent after re-discovery", ref=f"{ACT} §7 'CAPABILITY is re-emitted'")
    check_until(dut.remaining != None, 3.0, f"{cid}.status_resumes",  # noqa: E711
                "STATUS resumes after re-discovery", ref=f"{ACT} §6.5")
    return nid


def diagnose_no_device(t0):
    """Fail with a reason derived from the frames seen since t0."""
    replies = frames("tx", tt=1, msg=2, since=t0)
    infos = frames("rx", tt=1, msg=1, since=t0)
    beacons = [f for f in frames("rx", since=t0) if f.pv == codec.PV_BEACON]
    if replies:
        ack = replies[-1].payload[1]
        if ack not in (0x00, 0x04):
            why = codec.CFG_ACK.get(ack, f"0x{ack:02x}")
            hint = " — device requests USB; the example host grants I2C|GPIO|CVBS only" if ack == 0x02 else ""
            fail(f"host rejected DEVICE_INFO with {why}{hint}")
        fail("host accepted DEVICE_INFO but the device never reached CONNECTED (no CONFIG_ACK / class traffic)")
    if infos:
        fail("device sent DEVICE_INFO but the host never answered (check the device's beacon / wire version)")
    if beacons:
        fail("device beacons but never sends DEVICE_INFO (does it wait for the host beacon and then retry?)")
    fail("no beacon and no DEVICE_INFO from the device after RESET_REQUEST (link / baud / power?)")


# ---------------------------------------------------------------------------
# the walk
# ---------------------------------------------------------------------------

def walk():
    global dut

    # ---- 0. prerequisites (hard) -----------------------------------------
    phase(0, "prerequisites: example host profile, clean re-discovery")
    try:
        set(host.airframe, True)
    except WalkFailed:
        fail("firmware lacks the `airframe` command: rebuild and flash //host_emulator")
    set(host.hb, True)
    set(host.warn, 0)
    set(host.auto_fire, False)
    set(host.stage, Stage.STANDBY)
    t0 = now()
    reenumerate("all")
    try:
        first_id = wait_for_device(DISCOVER_S, since=t0)
    except WalkFailed:
        diagnose_no_device(t0)
        return
    dut = device(first_id)
    wait_until(dut.cap != None, 5.0)  # noqa: E711
    wait_until(dut.remaining != None, 3.0)  # noqa: E711
    st0 = value(dut.state)
    if st0 not in (DeviceState.STANDBY, DeviceState.VALIDATING):
        note(f"device reports {DeviceState(st0).name} straight after discovery: this walk expects a freshly "
             "powered device (STANDBY / VALIDATING), so later phases will not hold. Power-cycle it "
             "(reference device: `rearm`, or B1 once EXHAUSTED / FAULT) and run again")

    # ---- 1. discovery ------------------------------------------------------
    phase(1, "discovery: beacon gate, PROVISIONAL + PHYS_REQUEST, CONFIG_ACK, CAPABILITY")
    info = value(dut.info)
    obs = value(dut.obs)
    resets = frames("tx", tt=1, msg=13, since=t0)
    check(info is not None, "disc.info_seen", "DEVICE_INFO burst attributed to the new session", ref=f"{CORE} §3.2.1")
    if info is not None:
        check(info.beacon_before, "disc.beacon_first",
              "device VERSION_BEACON seen before its DEVICE_INFO", ref=f"{CORE} §3.6 'beacon before DEVICE_INFO'")
        if resets:
            dt = info.t_first - resets[-1].t
            check(dt <= 2.0, "disc.info_after_reset",
                  f"DEVICE_INFO within 2 s of RESET_REQUEST (measured {dt:.2f} s)", ref=f"{CORE} §3.2.13")
        check(info.cls_tt == 2, "disc.class_activation", f"device_class_req = ACTIVATION (got {info.cls_tt})",
              ref=f"{CORE} §3.2.1")
        check(info.mass != 0, "disc.mass_nonzero", f"mass_grams != 0 (got {info.mass} g)",
              ref=f"{CORE} §3.2.1 'MUST NOT report 0'")
        check(1 <= info.cv_min <= info.cv_max and info.cv_min <= 1 <= info.cv_max, "disc.class_version",
              f"class version range contiguous and includes v1 ({info.cv_min}..{info.cv_max})",
              ref=f"{CORE} §3.2.1 / §3.6.1")
        extra = info.iface & ~HOST_IFACES
        check(extra == 0, "disc.iface_subset",
              f"interface_flags 0x{info.iface:02x} within the example host's I2C|GPIO|CVBS"
              + (" (USB would be REJECT_INTERFACE)" if extra else ""), ref=f"{HOST} interface grant")
        check(info.n <= 12, "disc.info_retry_cadence",
              f"DEVICE_INFO retries at a sane cadence ({info.n} in {info.t_last - info.t_first:.2f} s)",
              level=RECOMMENDED, ref=f"{CORE} §3.3 '>= 1 Hz, <= 100 Hz'")
    check(obs.prov, "disc.provisional_tolerated",
          "device tolerated ACK_PROVISIONAL and completed the phase", ref=f"{CORE} §3.3 provisional phase")
    check(obs.phys_info_rx >= 1, "disc.phys_answered",
          f"PHYS_REQUEST answered with PHYS_INFO ({obs.phys_req_tx} req / {obs.phys_info_rx} info)",
          level=RECOMMENDED, ref=f"{CORE} §3.2.10; a silent device connects ~1.5 s later")
    if info is not None and obs.connected_t:
        dt = obs.connected_t - info.t_first
        check(dt <= 1.0, "disc.connect_fast", f"CONNECTED within 1 s of the first DEVICE_INFO (measured {dt:.2f} s)",
              level=RECOMMENDED, ref=f"{CORE} §3.3")
    acks = list(obs.config_ack)
    check(len(acks) == 1, "disc.config_ack_once", f"CONFIG_ACK sent exactly once (got {len(acks)})",
          ref=f"{CORE} §3.2.6 'exactly once'")
    if acks:
        check(acks[0][1] == dut.id, "disc.config_ack_id",
              f"CONFIG_ACK body id {acks[0][1]:#04x} equals the assigned id {dut.id:#04x}", ref=f"{CORE} §3.2.6")
    caps_t = list(obs.cap_t)
    check(len(caps_t) == 1, "disc.cap_once", f"CAPABILITY sent exactly once (got {len(caps_t)})",
          ref=f"{ACT} §6.3 'sent once, unprompted'")
    if caps_t and obs.attached_t:
        dt = caps_t[0] - obs.attached_t
        check(dt <= 1.0, "disc.cap_prompt", f"CAPABILITY within 1 s of ACK_OK (measured {dt:.2f} s)",
              level=RECOMMENDED, ref=f"{ACT} §6.3 'immediately after'")
    c = cap()
    check(c is not None and c.n_precond <= 16, "disc.cap_parses", "CAPABILITY parses", ref=f"{ACT} §6.3")
    if c is not None:
        check(len(c.trig) >= 1, "disc.trig_nonempty", f"n_trigger_sources >= 1 (got {len(c.trig)})", ref=f"{ACT} §6.3")
        check(host_command_index() is not None, "disc.trig_host_command",
              "a HOST_COMMAND trigger source is declared (the host only arms/fires such devices)",
              ref=f"{HOST} command policy")
        pins = {p for _, p, _ in c.gpio} | {p for _, p, _ in c.gpio_trig}
        check(pins <= {3, 4}, "disc.pins_3_4", f"GPIO bindings use connector pins 3/4 only (got {sorted(pins)})",
              ref=f"{ACT} §6.3 pin_and_level")
        idx_ok = (all(i < c.n_precond for i, _, _ in c.gpio)
                  and all(i < c.n_precond for i, _, _, _ in c.hostcond)
                  and all(i < len(c.trig) for i, _, _ in c.gpio_trig))
        check(idx_ok, "disc.idx_in_range", "binding indices reference declared preconditions / trigger sources",
              ref=f"{ACT} §6.3 'undeclared index makes the frame malformed'")
        bad = [cond_name(cd) for _, cd, _, auto in c.hostcond if auto and cd not in HOST_EVALUABLE]
        check(not bad, "disc.cond_evaluable",
              "every auto_trigger host condition is one the host evaluates" + (f" (not: {bad})" if bad else ""),
              level=RECOMMENDED, ref=f"{HOST} host conditions; CUSTOM/NONE never fire")
        if c.enable_ms or c.disable_ms:
            note(f"declared enable_time_ms={c.enable_ms} disable_time_ms={c.disable_ms}")

    # ---- 2. steady state ---------------------------------------------------
    phase(2, f"steady state in STANDBY ({STEADY_S:g} s window)")
    t = now()
    sleep(STEADY_S)
    s = stats(dut, since=t)
    log(f"steady: {s}")
    check(s.status_count >= STEADY_S - 1 and s.status_gap_max <= GAP_S, "steady.status_rate",
          f"STATUS at >= 1 Hz ({s.status_count} in {STEADY_S:g} s, max gap {s.status_gap_max:.2f} s)",
          ref=f"{ACT} §8 'periodic STATUS >= 1 Hz'")
    check(s.rx_gap_max <= GAP_S, "steady.tx_floor",
          f"device never silent for > 1 s (max gap {s.rx_gap_max:.2f} s; the host FAULTs the slot at 5 s)",
          ref=f"{CORE} §3.5 'at least one frame per second'")
    check(s.fault_or & FAULT_RESERVED_MASK == 0, "steady.fault_reserved",
          f"fault_flags bits 6-15 zero (OR 0x{s.fault_or:04x})", ref=f"{ACT} §6.5")
    check(s.fault_or & FAULT_LATCHED_MASK == 0 and DeviceState.FAULT not in s.states, "steady.no_fault",
          f"no latched fault in STANDBY (states seen {sorted(s.states)})", ref=f"{ACT} §3")
    sd = stats(dut, since=t0)   # OSD text is pushed on change: judge the whole session
    bad_targets = sorted(x for x in sd.display_targets if not (x <= 0x0F or x == 0xF0))
    check(not bad_targets, "steady.display_targets",
          "DISPLAY_TEXT targets are precondition lines or banner 0xF0"
          + (f" (the host drops {[hex(x) for x in bad_targets]})" if bad_targets else ""),
          ref=f"{HOST} DISPLAY_TEXT targets 0x00-0x0F and 0xF0")
    if sd.display_count:
        fastest = min(sd.display_min_interval.values())
        check(fastest >= 0.18, "steady.display_rate",
              f"DISPLAY_TEXT <= 5 Hz per target (min interval {fastest:.2f} s)", ref=f"{ACT} §8 '<= 5 Hz per target'")
        check(sd.display_maxlen <= DISPLAY_CHARS, "steady.display_len",
              f"DISPLAY_TEXT within the host's {DISPLAY_CHARS}-char limit (longest {sd.display_maxlen})",
              level=RECOMMENDED, ref=f"{HOST} HOST_DISPLAY_INFO char_limit=10")
    else:
        note("device pushed no DISPLAY_TEXT since discovery (optional)")

    # ---- 3. rejections in STANDBY -----------------------------------------
    phase(3, "out-of-state COMMANDs in STANDBY are rejected without faulting")
    state0 = value(dut.state)
    for cid, cmd, do, want in (
        ("neg.enable", Command.SET_ENABLED, lambda: enable(dut), {AckResult.REJECT_WRONG_STATE}),
        ("neg.trigger", Command.TRIGGER, lambda: trigger(dut), {AckResult.REJECT_WRONG_STATE}),
    ):
        t, a = send_and_ack(cid, cmd, do, want, ref=f"{ACT} §3 'must reject SET_ENABLED from any state other than READY...'")
        sleep(SETTLE_S)
        ack_once(cid, cmd, t)
        check(value(dut.state) == state0, f"{cid}.state", f"state unchanged ({DeviceState(state0).name})", ref=f"{ACT} §3")
        no_fault(f"{cid}.no_fault")
    c = cap()
    if c is not None and c.n_precond < 16:
        bad_idx = c.n_precond
        t, a = send_and_ack("neg.bad_index", Command.START_PRECONDITION,
                            lambda: start_precondition(dut, bad_idx), {AckResult.REJECT_BAD_INDEX},
                            ref=f"{ACT} §6.6 REJECT_BAD_INDEX")
        sleep(SETTLE_S)
        ack_once("neg.bad_index", Command.START_PRECONDITION, t)
        no_fault("neg.bad_index.no_fault")
    check(dut.status.is_in(*LIVE), "neg.still_connected", "device still CONNECTED after rejects",
          ref=f"{CORE} §3.3 'no host verdict terminates the session'")

    # ---- 4. preconditions --------------------------------------------------
    phase(4, "precondition drive: GND -> THROTTLE -> FLYING, one START per binding")
    ready = drive_preconditions("pre")
    if ready:
        c = cap()
        t = now()
        set(host.flight_state, FlightState.PROPS_ON_GND)
        sleep(LATCH_S)
        still = value(dut.state) == DeviceState.READY and all(
            value(dut.precond[i]) == Precond.VALID for i in range(c.n_precond if c else 0))
        check(still, "pre.latch", "preconditions stay Valid and device stays READY when the host condition drops",
              ref=f"{ACT} §4.1 'must not revert'")
        set(host.flight_state, FlightState.PROPS_ON_FLYING)
        sleep(0.5)

    # ---- 5. command policy -------------------------------------------------
    phase(5, "command policy: SET_ENABLED / retries / SET_DISABLED / TRIGGER")
    hc = host_command_index()
    if not ready or hc is None:
        note("skipping command policy: device not READY or no HOST_COMMAND trigger source")
    else:
        c = cap()
        en_s = max(ENABLE_MIN_S, 2.0 * c.enable_ms / 1000.0)
        dis_s = max(ENABLE_MIN_S, 2.0 * c.disable_ms / 1000.0)

        t, a = send_and_ack("cmd.enable", Command.SET_ENABLED, lambda: enable(dut), {AckResult.ACCEPTED},
                            ref=f"{ACT} §3 SET_ENABLED from READY")
        check_until(dut.state.is_in(DeviceState.ENABLING, DeviceState.ENABLED), 1.0, "cmd.enable.leaves_ready",
                    "STATUS leaves READY within 1 s (the host re-sends SET_ENABLED while it still reads READY)",
                    level=RECOMMENDED, ref=f"{HOST} command retry")
        if a is not None:
            s = stats(dut, since=t)
            after = [x for x in s.statuses if x[0] > a.t_ack and x[1] != DeviceState.READY]
            if after:
                dt = after[0][0] - a.t_ack
                check(dt <= 0.15, "cmd.enable.status_after_ack",
                      f"first STATUS with the new state {dt * 1000:.0f} ms after the ACK",
                      level=RECOMMENDED, ref=f"{ACT} §8 'STATUS within 100 ms of a transition'")
        enabled = check_until(dut.state == DeviceState.ENABLED, en_s, "cmd.enable.in_time",
                              f"ENABLED within {en_s:.1f} s (2 x enable_time_ms, min {ENABLE_MIN_S:g} s)",
                              ref=f"{HOST} 'ARM TIMEOUT' at 2 x enable_time_ms")
        ack_once("cmd.enable", Command.SET_ENABLED, t)
        no_fault("cmd.enable.no_fault")

        if enabled:
            t, a = send_and_ack("cmd.enable_dup", Command.SET_ENABLED, lambda: enable(dut),
                                {AckResult.ACCEPTED, AckResult.REJECT_BUSY},
                                ref=f"{HOST} re-sends SET_ENABLED; {ACT} §3 SET_ENABLED legal in ENABLED")
            if a is not None:
                check(a.result == AckResult.ACCEPTED, "cmd.enable_dup.accepted",
                      f"duplicate SET_ENABLED while ENABLED is ACCEPTED (got {ack_name(a.result)})",
                      level=RECOMMENDED, ref=f"{ACT} §3")
            sleep(SETTLE_S)
            ack_once("cmd.enable_dup", Command.SET_ENABLED, t)
            check(dut.state == DeviceState.ENABLED, "cmd.enable_dup.state", "still ENABLED after the duplicate",
                  ref=f"{ACT} §3")
            no_fault("cmd.enable_dup.no_fault")

            t, a = send_and_ack("cmd.disable", Command.SET_DISABLED, lambda: disable(dut), {AckResult.ACCEPTED},
                                ref=f"{HOST} arm switch released -> SET_DISABLED")
            check_until(dut.state == DeviceState.READY, dis_s, "cmd.disable.in_time",
                        f"READY within {dis_s:.1f} s of SET_DISABLED", ref=f"{ACT} §3 DISABLING -> READY")
            ack_once("cmd.disable", Command.SET_DISABLED, t)

            t, a = send_and_ack("cmd.trigger_ready", Command.TRIGGER, lambda: trigger(dut),
                                {AckResult.REJECT_WRONG_STATE}, ref=f"{ACT} §3 'triggers fire only in ENABLED'")
            sleep(SETTLE_S)
            ack_once("cmd.trigger_ready", Command.TRIGGER, t)
            check(dut.state == DeviceState.READY, "cmd.trigger_ready.state", "still READY", ref=f"{ACT} §3")
            no_fault("cmd.trigger_ready.no_fault")

            t, a = send_and_ack("cmd.reenable", Command.SET_ENABLED, lambda: enable(dut), {AckResult.ACCEPTED},
                                ref=f"{ACT} §3")
            enabled = check_until(dut.state == DeviceState.ENABLED, en_s, "cmd.reenable.in_time",
                                  f"ENABLED again within {en_s:.1f} s", ref=f"{ACT} §3")

        if enabled:
            # TRIGGER, then a second TRIGGER straight after (the host's retry pattern).
            rem0 = value(dut.remaining)
            t, a = send_and_ack("cmd.trigger", Command.TRIGGER, lambda: trigger(dut), {AckResult.ACCEPTED},
                                ref=f"{HOST} trigger switch -> TRIGGER while ENABLED")
            trigger(dut)
            check_until(dut.ack_count(Command.TRIGGER, t) >= 2, 1.5, "cmd.trigger_dup.ack",
                        "a second TRIGGER sent during/after execution is also answered", ref=f"{ACT} §6.6")
            if rem0 == 255:
                check_until(dut.remaining == 255, 3.0, "cmd.trigger.remaining", "activations_remaining stays 0xFF (unlimited)",
                            ref=f"{ACT} §6.5")
            else:
                check_until(dut.remaining.is_in(rem0 - 1, rem0 - 2), 3.0, "cmd.trigger.remaining",
                            f"activations_remaining {rem0} -> {rem0 - 1} (or {rem0 - 2} if the second TRIGGER fired too)",
                            ref=f"{ACT} §6.5")
            check(DeviceState.EXECUTING in value(dut.states_seen(t)), "cmd.trigger.executing_seen",
                  "EXECUTING reported in STATUS (may be shorter than one STATUS period)",
                  level=RECOMMENDED, ref=f"{ACT} §3 EXECUTING")
            check_until(dut.last_trigger == hc, 3.0, "cmd.trigger.source",
                        f"last_trigger_source = HOST_COMMAND index {hc}", ref=f"{ACT} §6.5")
            check_until(dut.state.is_in(DeviceState.ENABLED, DeviceState.READY, DeviceState.EXHAUSTED), 5.0,
                        "cmd.trigger.settles", "state settles to ENABLED / READY / EXHAUSTED after execution",
                        ref=f"{ACT} §3")
            sleep(SETTLE_S)
            n = value(dut.ack_count(Command.TRIGGER, t)) + value(dut.orphan_count(Command.TRIGGER, t))
            check(n == 2, "cmd.trigger_dup.ack_once", f"exactly one ACK per TRIGGER COMMAND (got {n} for 2)",
                  ref=f"{ACT} §6.6")
            second = value(dut.last_ack(Command.TRIGGER, t))
            if second is not None and n >= 2:
                check(second.result in (AckResult.ACCEPTED, AckResult.REJECT_BUSY, AckResult.REJECT_WRONG_STATE),
                      "cmd.trigger_dup.result",
                      f"second TRIGGER ACCEPTED or rejected BUSY / WRONG_STATE (got {ack_name(second.result)})",
                      ref=f"{ACT} §3 / §6.6")
            no_fault("cmd.trigger.no_fault", "back-to-back TRIGGERs never fault the device")

            rem = value(dut.remaining)
            c = cap()
            if c.gpio_trig and value(dut.state) == DeviceState.ENABLED and (rem == 255 or rem >= 2):
                tidx, pin, hi = c.gpio_trig[0]
                t = now()
                set(host.gpio[pin], 1 if hi else 0)
                check_until(dut.remaining == (255 if rem == 255 else rem - 1), 2.0, "cmd.hw_trigger",
                            f"hardware trigger via Pin {pin} fires an activation",
                            level=RECOMMENDED, ref=f"{HOST} pin control while ENABLED")
                check_until(dut.last_trigger == tidx, 2.0, "cmd.hw_trigger.source",
                            f"last_trigger_source = trigger index {tidx}", level=RECOMMENDED, ref=f"{ACT} §6.5")
                set(host.gpio[pin], 0 if hi else 1)
                send("stage flying")   # clears the manual pin override
                check_until(~(dut.state == DeviceState.EXECUTING), 5.0, "cmd.hw_trigger.settles",
                            "execution completes", level=RECOMMENDED, ref=f"{ACT} §3")
            elif c.gpio_trig:
                note("skipping hardware-trigger check (not ENABLED, or keeping the last activation for phase 8)")

            if value(dut.state) == DeviceState.ENABLED:
                t, a = send_and_ack("cmd.disable_end", Command.SET_DISABLED, lambda: disable(dut), {AckResult.ACCEPTED},
                                    ref=f"{ACT} §3")
                check_until(dut.state == DeviceState.READY, dis_s, "cmd.disable_end.in_time",
                            f"READY within {dis_s:.1f} s", ref=f"{ACT} §3")

    # ---- 6. host-state robustness -----------------------------------------
    phase(6, "host-state robustness: disarm, FAULT / UNKNOWN flight state, RC_LINK_LOSS warning")
    was_ready = value(dut.state) == DeviceState.READY
    for cid, target, val, level, ref in (
        ("robust.disarm", host.stage, Stage.STANDBY, REQUIRED, f"{HOST} FC disarm -> STANDBY; {ACT} §4.1 latch"),
        ("robust.flight_fault", host.flight_state, FlightState.FAULT, RECOMMENDED, f"{CORE} §3.2.5 (the host never sends FAULT)"),
        ("robust.flight_unknown", host.flight_state, FlightState.UNKNOWN, RECOMMENDED, f"{CORE} §3.2.5"),
        ("robust.warn_rc_loss", host.warn, 1, REQUIRED, f"{HOST} failsafe -> RC_LINK_LOSS warning; {CORE} §3.2.5"),
    ):
        if cid == "robust.flight_fault":
            set(host.stage, Stage.FLYING)   # re-arm after the disarm case
            sleep(0.5)
        t = now()
        set(target, val)
        sleep(HOLD_S)
        check(value(dut.status_count(t)) >= 2, f"{cid}.status_continues",
              f"STATUS keeps flowing while {target.name} = {val.name if hasattr(val, 'name') else val}",
              level=level, ref=ref)
        f = value(dut.fault) or 0
        check(value(dut.state) != DeviceState.FAULT and f & FAULT_LATCHED_MASK == 0, f"{cid}.no_fault",
              f"no FAULT / latched fault bit (fault_flags=0x{f:04x})", level=level, ref=ref)
        check(dut.status.is_in(*LIVE), f"{cid}.connected", "session still up", level=level, ref=ref)
        if cid == "robust.disarm" and was_ready:
            check(dut.state == DeviceState.READY, "robust.disarm.stays_ready",
                  "READY retained across a disarm (preconditions are latched)", level=RECOMMENDED,
                  ref=f"{ACT} §4.1")
    set(host.warn, 0)
    set(host.flight_state, FlightState.PROPS_ON_FLYING)

    # ---- 7. recovery -------------------------------------------------------
    phase(7, "recovery: RESET_REQUEST re-enumeration, then host silence (device watchdog)")
    rem_before = value(dut.remaining)
    t = now()
    reenumerate("all")
    nid = rediscover("rec.rstreq", t, 15.0)
    if nid is not None:
        info = value(dut.info)
        resets = frames("tx", tt=1, msg=13, since=t)
        if info is not None and resets:
            dt = info.t_first - resets[0].t
            check(dt <= 2.0, "rec.rstreq.info_fast",
                  f"DEVICE_INFO within 2 s of RESET_REQUEST (measured {dt:.2f} s)", ref=f"{CORE} §3.2.13")
            check(info.beacon_before, "rec.rstreq.beacon_first", "device re-beacons before DEVICE_INFO",
                  ref=f"{CORE} §3.2.13 're-enters discovery-phase beaconing'")
        s = stats(dut, since=t)
        check(s.cap_count == 1, "rec.rstreq.cap_once", f"CAPABILITY re-sent exactly once ({s.cap_count})",
              ref=f"{ACT} §7")
        check(s.config_ack_count == 1, "rec.rstreq.config_ack_once",
              f"CONFIG_ACK exactly once ({s.config_ack_count})", ref=f"{CORE} §3.2.6")
        if rem_before is not None:
            check_until(dut.remaining == rem_before, 3.0, "rec.rstreq.remaining_survives",
                        f"activations_remaining {rem_before} preserved across re-discovery",
                        ref=f"{ACT} §7 'activations_remaining survives'")
        no_fault("rec.rstreq.no_fault")

        # Host silence: the device's watchdog must bring it back through discovery.
        set(host.hb, False)
        hs = frames("tx", tt=1, msg=5)
        hs_t = hs[-1].t if hs else now()
        t = now()
        seen = check_until(frame_count("rx", tt=1, msg=1, since=t) >= 1, REDISCOVER_S, "rec.wd.rediscovers",
                           f"device re-enters discovery within {REDISCOVER_S:g} s of host silence",
                           ref=f"{CORE} §3.5 5 s watchdog; the host FAULTs the slot at 5 s")
        set(host.hb, True)
        if seen:
            first = frames("rx", tt=1, msg=1, since=t)[0].t
            dt = first - hs_t
            check(dt <= 7.0, "rec.wd.latency", f"re-discovery {dt:.1f} s after the last HOST_STATE (<= 7 s)",
                  ref=f"{CORE} §3.5")
            check(dt >= 4.5, "rec.wd.not_early", f"watchdog not shorter than ~5 s ({dt:.1f} s)",
                  level=RECOMMENDED, ref=f"{CORE} §3.5 '5 s'")
            nid = rediscover("rec.wd", t, 10.0)
            if nid is not None:
                no_fault("rec.wd.no_fault")

    # ---- 8. exhaustion -----------------------------------------------------
    phase(8, "exhaustion: EXHAUSTED -> host marks EXPENDED")
    rem = value(dut.remaining) if nid is not None else None
    if rem is None:
        note("skipping exhaustion: no device")
    elif rem == 0:
        check_until(dut.state == DeviceState.EXHAUSTED, 5.0, "exh.exhausted",
                    "device reports EXHAUSTED with no activations left", ref=f"{ACT} §3 EXHAUSTED")
        check_until(dut.status == Lifecycle.EXPENDED, 3.0, "exh.expended",
                    "host lifecycle EXPENDED", ref=f"{ACT} §7.3")
    elif 1 <= rem <= 3 and host_command_index() is not None:
        if drive_preconditions("exh.pre"):
            c = cap()
            en_s = max(ENABLE_MIN_S, 2.0 * c.enable_ms / 1000.0)
            for _ in range(rem):
                if value(dut.state) == DeviceState.READY:
                    enable(dut)
                    if not check_until(dut.state == DeviceState.ENABLED, en_s, "exh.enable", "ENABLED before each TRIGGER",
                                       ref=f"{ACT} §3"):
                        break
                r = value(dut.remaining)
                trigger(dut)
                if not check_until(dut.remaining == r - 1, 5.0, f"exh.trigger{r}", f"remaining {r} -> {r - 1}",
                                   ref=f"{ACT} §6.5"):
                    break
                check_until(~(dut.state == DeviceState.EXECUTING), 5.0, f"exh.settle{r}", "execution completes",
                            ref=f"{ACT} §3")
            check_until(dut.state == DeviceState.EXHAUSTED, 5.0, "exh.exhausted",
                        "device reports EXHAUSTED when activations_remaining reaches 0", ref=f"{ACT} §3 EXHAUSTED")
            check_until(dut.status == Lifecycle.EXPENDED, 3.0, "exh.expended",
                        "host lifecycle EXPENDED", ref=f"{ACT} §7.3")
    else:
        note(f"skipping exhaustion: activations_remaining = {rem} (unlimited or > 3)")

    # ---- 9. wrap-up --------------------------------------------------------
    phase(9, "wrap-up")
    if nid is not None:
        f_or = stats(dut).fault_or
        check(f_or & FAULT_RESERVED_MASK == 0, "final.fault_reserved",
              f"reserved fault bits never set (OR 0x{f_or:04x})", ref=f"{ACT} §6.5")
    set(host.stage, Stage.STANDBY)
    set(host.airframe, False)
    log("=== example conformance walk complete; see REPORT ===")
