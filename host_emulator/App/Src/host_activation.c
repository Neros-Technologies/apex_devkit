/*
 * host_activation.c — core device events and activation-host hooks
 * (CAPABILITY / STATUS / ACK / DISPLAY_TEXT / PHYS), plus the autonomous
 * START_PRECONDITION firing driven off the emulated airframe model.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "host_state.h"

#include <string.h>

#include "main.h"

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_host.h"

/* ======================================================================== */
/* Activation-host hooks                                                     */
/* ======================================================================== */

void on_core_device_event(void* user,
                          uint8_t device_id,
                          apex_device_status_t status)
{
  (void)user;
  repl_async_begin();
  vcp("[host] device %u -> %s\r\n", device_id, dev_status_name(status));
  tracked_dev_t* d = dev_lookup(device_id);
  if (d)
  {
    if (status == APEX_DEV_STATUS_EXPENDED)
    {
      /* Keep the slot for inspection but stop re-arming preconditions. */
      d->start_sent_mask = 0;
    }
    else if (status == APEX_DEV_STATUS_UNKNOWN || status == APEX_DEV_STATUS_FAULT)
    {
      /* Session over: free the slot. A re-enumerating device gets a new id. */
      d->in_use = false;
    }
  }
  repl_async_end();
}

void on_act_capability(void* user,
                       uint8_t device_id,
                       const apex_activation_capability_t* cap)
{
  (void)user;
  tracked_dev_t* d = dev_get_or_alloc(device_id);
  repl_async_begin();
  if (!d)
  {
    vcp("[host] device table full; ignoring dev %u\r\n", device_id);
    repl_async_end();
    return;
  }

  d->has_cap = true;
  d->has_status = false; /* wait for this session's first STATUS */
  d->cap = *cap;
  d->n_precond = cap->n_preconditions;
  d->start_sent_mask = 0; /* fresh session */

  vcp("[host] CAPABILITY from dev %u\r\n", device_id);
  vcp("       uuid=");
  for (int i = 0; i < 16; i++) vcp("%02x", cap->payload_type_uuid[i]);
  vcp("\r\n       preconditions=%u trigger_sources=%u\r\n",
      cap->n_preconditions,
      cap->n_trigger_sources);

  for (uint8_t i = 0; i < cap->n_host_conditions; i++)
  {
    const apex_activation_host_condition_binding_t* b =
        &cap->host_conditions[i];
    vcp("       host-cond: precond %u <- %s (param=%u auto=%u)\r\n",
        b->precondition_idx,
        host_cond_name(b->host_condition),
        b->condition_param,
        b->auto_trigger);
  }
  for (uint8_t i = 0; i < cap->n_gpio_bindings; i++)
  {
    const apex_activation_gpio_map_t* g = &cap->gpio_bindings[i];
    vcp("       gpio-bind: precond %u <- Pin %u (active_%s)\r\n",
        g->precondition_idx,
        g->pin,
        g->active_high ? "high" : "low");
  }
  /* v1 §6.3 optional timing tail: worst-case enable/disable durations. */
  if (cap->enable_time_ms || cap->disable_time_ms)
    vcp("       timing: enable=%ums disable=%ums\r\n",
        cap->enable_time_ms, cap->disable_time_ms);

  /* v1 §6.7: declare our display real estate. The device then pushes
   * DISPLAY_TEXT (advisory OSD strings) at its own cadence — surfaced via
   * on_act_display_text — replacing the v0 host-pulled PRECOND_INFO exchange. */
  apex_activation_host_send_display_info(
      &s_acthost, device_id,
      (uint8_t)(s_airframe ? HOST_APP_DISPLAY_CHARS_AIRFRAME : HOST_APP_DISPLAY_CHARS),
      (uint8_t)(s_airframe ? HOST_APP_DISPLAY_BANNERS_AIRFRAME : HOST_APP_DISPLAY_BANNERS));
  repl_async_end();
}

void on_act_status(void* user,
                   uint8_t device_id,
                   const apex_activation_status_t* st)
{
  (void)user;
  tracked_dev_t* d = dev_get_or_alloc(device_id);
  if (!d) return;

  bool state_changed = !(d->state == st->state) || (d->n_precond == 0);
  d->has_status = true;
  d->state = st->state;
  d->n_precond = st->n_preconditions;
  d->activations_remaining = st->activations_remaining;
  for (uint8_t i = 0;
       i < st->n_preconditions && i < APEX_ACTIVATION_MAX_PRECONDITIONS;
       i++)
  {
    d->precond_states[i] = st->precondition_states[i];
  }

  /* Log on every state change; preconditions inline so the walk is visible. */
  if (state_changed)
  {
    repl_async_begin();
    vcp("[host] dev %u STATUS state=%s remaining=%u",
        device_id,
        act_state_name(st->state),
        st->activations_remaining);
    if (st->fault_flags) vcp(" fault=0x%04x", st->fault_flags);
    for (uint8_t i = 0; i < st->n_preconditions; i++)
    {
      vcp(" p%u=%s", i, precond_state_name(st->precondition_states[i]));
    }
    vcp("\r\n");
    repl_async_end();
  }
}

/* ======================================================================== */
/* COMMAND transmission + lost-ACK retransmit (§7.2)                         */
/* ======================================================================== */

#define HOST_CMD_PENDING 4u

typedef struct
{
  bool in_use;
  uint8_t device_id;
  uint8_t command;
  uint8_t idx;
  uint8_t attempts;
  uint32_t sent_ms;
} pending_cmd_t;

static pending_cmd_t s_pending[HOST_CMD_PENDING];
bool s_retx = true;

static const char* cmd_name(uint8_t command)
{
  switch (command)
  {
    case APEX_ACT_CMD_START_PRECONDITION: return "START_PRECONDITION";
    case APEX_ACT_CMD_SET_ENABLED: return "SET_ENABLED";
    case APEX_ACT_CMD_SET_DISABLED: return "SET_DISABLED";
    case APEX_ACT_CMD_TRIGGER: return "TRIGGER";
    default: return "?";
  }
}

static void cmd_emit(uint8_t device_id, uint8_t command, uint8_t idx)
{
  switch (command)
  {
    case APEX_ACT_CMD_START_PRECONDITION:
      apex_activation_host_start_precondition(&s_acthost, device_id, idx);
      break;
    case APEX_ACT_CMD_SET_ENABLED:
      apex_activation_host_set_enabled(&s_acthost, device_id);
      break;
    case APEX_ACT_CMD_SET_DISABLED:
      apex_activation_host_set_disabled(&s_acthost, device_id);
      break;
    case APEX_ACT_CMD_TRIGGER:
      apex_activation_host_trigger(&s_acthost, device_id);
      break;
    default:
      break;
  }
}

/* One pending entry per (device, command); a fresh send restarts its attempts. */
void host_cmd_send(uint8_t device_id, uint8_t command, uint8_t precondition_idx)
{
  cmd_emit(device_id, command, precondition_idx);
  pending_cmd_t* slot = NULL;
  for (uint8_t i = 0; i < HOST_CMD_PENDING; i++)
  {
    pending_cmd_t* p = &s_pending[i];
    if (p->in_use && p->device_id == device_id && p->command == command)
    {
      slot = p;
      break;
    }
    if (!p->in_use && !slot) slot = p;
  }
  if (!slot) return; /* table full: this one goes out once */
  slot->in_use = true;
  slot->device_id = device_id;
  slot->command = command;
  slot->idx = precondition_idx;
  slot->attempts = 1;
  slot->sent_ms = HAL_GetTick();
}

static void cmd_acked(uint8_t device_id, uint8_t command)
{
  for (uint8_t i = 0; i < HOST_CMD_PENDING; i++)
  {
    pending_cmd_t* p = &s_pending[i];
    if (p->in_use && p->device_id == device_id && p->command == command) p->in_use = false;
  }
}

void host_cmd_tick(uint32_t now_ms)
{
  /* sent_ms can be newer than the tick's snapshot; read the clock here so the
   * elapsed time cannot wrap. */
  (void)now_ms;
  now_ms = HAL_GetTick();
  for (uint8_t i = 0; i < HOST_CMD_PENDING; i++)
  {
    pending_cmd_t* p = &s_pending[i];
    if (!p->in_use) continue;
    if (!s_retx)
    {
      p->in_use = false;
      continue;
    }
    if ((uint32_t)(now_ms - p->sent_ms) < HOST_CMD_RETX_MS) continue;
    repl_async_begin();
    if (p->attempts >= HOST_CMD_ATTEMPTS)
    {
      vcp("[host] dev %u never ACKed %s (%u attempts)\r\n", p->device_id, cmd_name(p->command),
          (unsigned)HOST_CMD_ATTEMPTS);
      p->in_use = false;
    }
    else
    {
      p->attempts++;
      p->sent_ms = now_ms;
      vcp("[host] no ACK for %s from dev %u -> retransmit %u/%u\r\n", cmd_name(p->command),
          p->device_id, p->attempts, (unsigned)HOST_CMD_ATTEMPTS);
      cmd_emit(p->device_id, p->command, p->idx);
    }
    repl_async_end();
  }
}

void on_act_ack(void* user,
                uint8_t device_id,
                const apex_activation_ack_t* ack)
{
  (void)user;
  cmd_acked(device_id, ack->acked_command);
  repl_async_begin();
  vcp("[host] dev %u ACK cmd=%u -> %s (state=%s)\r\n",
      device_id,
      ack->acked_command,
      ack_result_name(ack->result),
      act_state_name(ack->current_state));
  repl_async_end();
}

/* Map a DISPLAY_TEXT target byte to a compact OSD storage slot: precondition
 * lines 0x00..0x0F -> 0..15, banner lines 0xF0..0xFE -> 16..30; -1 if reserved. */
static int osd_target_slot(uint8_t target)
{
  if (target <= APEX_ACT_DISPLAY_TARGET_PRECOND_MAX) return (int)target;
  if (target >= APEX_ACT_DISPLAY_TARGET_BANNER_MIN &&
      target <= APEX_ACT_DISPLAY_TARGET_BANNER_MAX)
    return (int)APEX_ACT_DISPLAY_N_PRECOND_TARGETS +
           (int)(target - APEX_ACT_DISPLAY_TARGET_BANNER_MIN);
  return -1;
}

/* v1 §6.8: advisory DISPLAY_TEXT pushed by the device. `text` is NOT
 * NUL-terminated (points into the frame buffer); `target` is a precondition
 * line (0x00..0x0F) or a banner line (0xF0..0xFE); text_len 0 = target cleared.
 * We stash the latest per target (so `osd` can snapshot the current OSD) and
 * log it as it arrives. */
void on_act_display_text(void* user,
                         uint8_t device_id,
                         uint8_t target,
                         const char* text,
                         size_t text_len)
{
  (void)user;
  /* get_or_alloc, not lookup: a device re-enumerating already-validated re-pushes
   * its OSD the instant it reconnects, which can arrive before we've processed
   * its CAPABILITY/STATUS — allocate the slot here so no OSD line is dropped. */
  tracked_dev_t* d = dev_get_or_alloc(device_id);
  int slot = osd_target_slot(target);
  if (d && slot >= 0)
  {
    size_t n = (text && text_len) ? text_len : 0u;
    if (n > APEX_ACT_DISPLAY_CHAR_LIMIT_DEFAULT) n = APEX_ACT_DISPLAY_CHAR_LIMIT_DEFAULT;
    if (n) memcpy(d->osd[slot], text, n);
    d->osd[slot][n] = '\0'; /* empty string when cleared */
  }
  repl_async_begin();
  vcp("[host] dev %u DISPLAY_TEXT target=0x%02x \"%.*s\"\r\n",
      device_id, target, (int)text_len, (text && text_len) ? text : "");
  repl_async_end();
}

/* v1 §3.2.10: a device's PHYS_INFO (config-time query reply or unsolicited
 * in-flight update) decoded into host order. */
void on_phys_update(void* user,
                    uint8_t device_id,
                    const apex_phys_t* phys)
{
  (void)user;
  repl_async_begin();
  vcp("[host] dev %u PHYS mass=%ug cg=(%d,%d,%d)mm I=(%ld,%ld,%ld)g.cm2\r\n",
      device_id, phys->mass_grams,
      phys->cg_offset_x_mm, phys->cg_offset_y_mm, phys->cg_offset_z_mm,
      (long)phys->ixx, (long)phys->iyy, (long)phys->izz);
  repl_async_end();
}

/* ======================================================================== */
/* Auto-start                                                                */
/* ======================================================================== */

/* For each connected device, fire START_PRECONDITION when a precondition's
 * host-condition becomes satisfied (and the device declared auto_trigger). */
void auto_fire_preconditions(void)
{
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    tracked_dev_t* d = &s_devs[i];
    if (!d->in_use || !d->has_cap) continue;

    for (uint8_t j = 0; j < d->cap.n_host_conditions; j++)
    {
      const apex_activation_host_condition_binding_t* b =
          &d->cap.host_conditions[j];
      uint8_t idx = b->precondition_idx;
      if (idx >= APEX_ACTIVATION_MAX_PRECONDITIONS) continue;

      bool met = host_condition_met(b->host_condition, b->condition_param);
      uint16_t bit = (uint16_t)(1u << idx);

      if (!met)
      {
        /* airframe profile: one START per binding per session; default re-arms. */
        if (!s_airframe) d->start_sent_mask &= (uint16_t)~bit;
        continue;
      }
      if (!b->auto_trigger) continue; /* host would prompt the operator */
      if (d->start_sent_mask & bit) continue; /* already fired this arming */
      /* §7.4: wait for this session's first STATUS before acting on state. */
      if (!d->has_status) continue;

      uint8_t pstate = (idx < d->n_precond) ? d->precond_states[idx]
                                            : APEX_PRECOND_NOT_STARTED;
      if (pstate == APEX_PRECOND_NOT_STARTED)
      {
        repl_async_begin();
        vcp("[host] %s met -> START_PRECONDITION dev %u precond %u\r\n",
            host_cond_name(b->host_condition),
            d->device_id,
            idx);
        repl_async_end();
        host_cmd_send(d->device_id, APEX_ACT_CMD_START_PRECONDITION, idx);
        d->start_sent_mask |= bit;
      }
    }
  }
}
