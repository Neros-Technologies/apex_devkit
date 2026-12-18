/*
 * dev_config.c — the reference device's configurable profile: presets, the
 * `key=value` precondition form, validation, and the CAPABILITY it yields.
 * g_active is advertised; g_staged collects REPL edits until `apply`.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dev_state.h"

#include <string.h>

dev_profile_t g_active;
dev_profile_t g_staged;

/* Fixed v4 UUID for this firmware variant. */
static const uint8_t APP_UUID[16] = {
    0x5e, 0x70, 0x11, 0x4a, 0x9d, 0x2c, 0x4f, 0x88,
    0xb1, 0x33, 0x0c, 0x77, 0xe2, 0x41, 0x90, 0x06,
};

/* ------------------------------------------------------------------ */
/* Names                                                               */
/* ------------------------------------------------------------------ */

typedef struct {
  const char* name;
  uint8_t value;
} name_map_t;

static const name_map_t COND_NAMES[] = {
    {"none", APEX_ACT_PRECOND_NONE},
    {"hover", APEX_ACT_PRECOND_HOVER},
    {"alt_above", APEX_ACT_PRECOND_ALT_ABOVE},
    {"alt_below", APEX_ACT_PRECOND_ALT_BELOW},
    {"gps_fix", APEX_ACT_PRECOND_GPS_FIX},
    {"flying", APEX_ACT_PRECOND_PROPS_ON_FLYING},
    {"gnd", APEX_ACT_PRECOND_PROPS_ON_GROUND},
    {"throttle", APEX_ACT_PRECOND_PROPS_WITH_THROTTLE},
    {"flying_timer", APEX_ACT_PRECOND_PROPS_ON_FLYING_TIMER},
    {"custom", APEX_ACT_PRECOND_CUSTOM},
};

static const name_map_t SRC_NAMES[] = {
    {"timer", DEV_SRC_TIMER},
    {"gpio", DEV_SRC_GPIO},
    {"manual", DEV_SRC_MANUAL},
};

#define COUNT_OF(a) (sizeof(a) / sizeof((a)[0]))

static const char* map_name(const name_map_t* map, size_t n, uint8_t v)
{
  for (size_t i = 0; i < n; i++)
    if (map[i].value == v) return map[i].name;
  return "?";
}

static bool map_value(const name_map_t* map, size_t n, const char* s, uint8_t* out)
{
  for (size_t i = 0; i < n; i++)
  {
    if (strcmp(map[i].name, s) == 0)
    {
      *out = map[i].value;
      return true;
    }
  }
  return false;
}

const char* dev_src_name(uint8_t src)
{
  return map_name(SRC_NAMES, COUNT_OF(SRC_NAMES), src);
}

const char* dev_cond_name(uint8_t cond)
{
  return map_name(COND_NAMES, COUNT_OF(COND_NAMES), cond);
}

/* ------------------------------------------------------------------ */
/* Presets                                                             */
/* ------------------------------------------------------------------ */

static dev_precond_cfg_t* add_pre(dev_profile_t* p, const char* label, dev_src_t src,
                                  uint32_t ms, bool start_auto)
{
  dev_precond_cfg_t* pc = &p->pre[p->n++];
  memset(pc, 0, sizeof(*pc));
  strncpy(pc->label, label, DEV_LABEL_MAX);
  pc->src = (uint8_t)src;
  pc->ms = ms;
  pc->start_auto = start_auto;
  pc->pin = APEX_ACTIVATION_GPIO_PIN3;
  pc->active_high = true;
  pc->cond = APEX_ACT_PRECOND_NONE;
  return pc;
}

static void bind(dev_precond_cfg_t* pc, uint8_t cond, uint16_t param)
{
  pc->cond = cond;
  pc->param = param;
  pc->auto_trigger = true;
}

static void base(dev_profile_t* p)
{
  memset(p, 0, sizeof(*p));
  p->activations = 3;
  p->exec_ms = 1000;
}

/* The classic reference set: a local self-test plus two GPIO-backed
 * preconditions the host starts as its flight conditions come true. */
void dev_config_defaults(dev_profile_t* p)
{
  base(p);
  add_pre(p, "SLF", DEV_SRC_TIMER, 500, true);
  dev_precond_cfg_t* thr = add_pre(p, "THR", DEV_SRC_GPIO, 100, false);
  thr->pin = APEX_ACTIVATION_GPIO_PIN3;
  bind(thr, APEX_ACT_PRECOND_PROPS_WITH_THROTTLE, 5);
  dev_precond_cfg_t* fly = add_pre(p, "FLY", DEV_SRC_GPIO, 100, false);
  fly->pin = APEX_ACTIVATION_GPIO_PIN4;
  bind(fly, APEX_ACT_PRECOND_PROPS_ON_FLYING, 0);
}

const char* dev_config_preset_names(void)
{
  return "default|nogpio|selftest|none";
}

bool dev_config_preset(dev_profile_t* p, const char* name)
{
  if (strcmp(name, "default") == 0)
  {
    dev_config_defaults(p);
    return true;
  }
  if (strcmp(name, "nogpio") == 0)
  {
    /* `default`'s host conditions, validated by timers instead of Pin 3/4. */
    base(p);
    add_pre(p, "SLF", DEV_SRC_TIMER, 500, true);
    bind(add_pre(p, "THR", DEV_SRC_TIMER, 300, false), APEX_ACT_PRECOND_PROPS_WITH_THROTTLE, 5);
    bind(add_pre(p, "FLY", DEV_SRC_TIMER, 300, false), APEX_ACT_PRECOND_PROPS_ON_FLYING, 0);
    return true;
  }
  if (strcmp(name, "selftest") == 0)
  {
    base(p);
    add_pre(p, "SLF", DEV_SRC_TIMER, 500, true);
    return true;
  }
  if (strcmp(name, "none") == 0)
  {
    base(p); /* no preconditions: STANDBY -> READY on connect */
    return true;
  }
  return false;
}

/* ------------------------------------------------------------------ */
/* key=value parsing                                                   */
/* ------------------------------------------------------------------ */

static bool parse_u32(const char* s, uint32_t max, uint32_t* out)
{
  if (!s || !*s) return false;
  uint32_t v = 0;
  for (const char* p = s; *p; p++)
  {
    if (*p < '0' || *p > '9') return false;
    if (v > (0xFFFFFFFFu - 9u) / 10u) return false;
    v = v * 10u + (uint32_t)(*p - '0');
  }
  if (v > max) return false;
  *out = v;
  return true;
}

static bool set_label(dev_precond_cfg_t* pc, const char* v)
{
  size_t n = strlen(v);
  if (n == 0 || n > DEV_LABEL_MAX) return false;
  for (size_t i = 0; i < n; i++)
  {
    char c = v[i];
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return false;
    pc->label[i] = c;
  }
  pc->label[n] = '\0';
  return true;
}

bool dev_config_parse_pre(dev_precond_cfg_t* pc, int argc, char* argv[], const char** err)
{
  for (int i = 0; i < argc; i++)
  {
    char* eq = strchr(argv[i], '=');
    if (!eq)
    {
      *err = "expected key=value (label src ms pin level start cond param auto)";
      return false;
    }
    *eq = '\0';
    const char* k = argv[i];
    const char* v = eq + 1;
    uint32_t u = 0;
    uint8_t b = 0;
    if (strcmp(k, "label") == 0)
    {
      if (!set_label(pc, v))
      {
        *err = "label: 1..4 letters/digits";
        return false;
      }
    }
    else if (strcmp(k, "src") == 0)
    {
      if (!map_value(SRC_NAMES, COUNT_OF(SRC_NAMES), v, &b))
      {
        *err = "src: timer|gpio|manual";
        return false;
      }
      pc->src = b;
    }
    else if (strcmp(k, "ms") == 0)
    {
      if (!parse_u32(v, 600000u, &u))
      {
        *err = "ms: 0..600000";
        return false;
      }
      pc->ms = u;
    }
    else if (strcmp(k, "pin") == 0)
    {
      if (!parse_u32(v, 4u, &u) || u < 3u)
      {
        *err = "pin: 3|4";
        return false;
      }
      pc->pin = (uint8_t)u;
    }
    else if (strcmp(k, "level") == 0)
    {
      if (strcmp(v, "hi") == 0) pc->active_high = true;
      else if (strcmp(v, "lo") == 0) pc->active_high = false;
      else
      {
        *err = "level: hi|lo";
        return false;
      }
    }
    else if (strcmp(k, "start") == 0)
    {
      if (strcmp(v, "auto") == 0) pc->start_auto = true;
      else if (strcmp(v, "host") == 0) pc->start_auto = false;
      else
      {
        *err = "start: auto|host";
        return false;
      }
    }
    else if (strcmp(k, "cond") == 0)
    {
      if (!map_value(COND_NAMES, COUNT_OF(COND_NAMES), v, &b))
      {
        *err = "cond: none|gnd|throttle|flying|flying_timer|hover|alt_above|alt_below|gps_fix|custom";
        return false;
      }
      pc->cond = b;
    }
    else if (strcmp(k, "param") == 0)
    {
      if (!parse_u32(v, 65535u, &u))
      {
        *err = "param: 0..65535";
        return false;
      }
      pc->param = (uint16_t)u;
    }
    else if (strcmp(k, "auto") == 0)
    {
      if (!parse_u32(v, 1u, &u))
      {
        *err = "auto: 0|1";
        return false;
      }
      pc->auto_trigger = (u != 0u);
    }
    else
    {
      *err = "unknown key (label src ms pin level start cond param auto)";
      return false;
    }
  }
  return true;
}

bool dev_config_validate(const dev_profile_t* p, const char** err)
{
  if (p->n > DEV_MAX_PRECOND)
  {
    *err = "too many preconditions";
    return false;
  }
  if (p->activations == 0)
  {
    *err = "act: 1..254 or inf";
    return false;
  }
  for (uint8_t i = 0; i < p->n; i++)
  {
    const dev_precond_cfg_t* pc = &p->pre[i];
    if (pc->label[0] == '\0')
    {
      *err = "a precondition has no label";
      return false;
    }
    if (pc->src == DEV_SRC_GPIO && pc->pin != APEX_ACTIVATION_GPIO_PIN3 &&
        pc->pin != APEX_ACTIVATION_GPIO_PIN4)
    {
      *err = "gpio precondition needs pin=3 or pin=4";
      return false;
    }
    if (pc->start_auto && pc->cond != APEX_ACT_PRECOND_NONE)
    {
      *err = "start=auto cannot carry a host condition (use start=host or cond=none)";
      return false;
    }
  }
  return true;
}

bool dev_config_dirty(void)
{
  /* Profiles are built field by field over a memset, so padding compares equal. */
  return memcmp(&g_active, &g_staged, sizeof(g_active)) != 0;
}

/* ------------------------------------------------------------------ */
/* CAPABILITY                                                          */
/* ------------------------------------------------------------------ */

void dev_config_build_caps(const dev_profile_t* p, apex_activation_device_caps_t* caps)
{
  memset(caps, 0, sizeof(*caps));
  memcpy(caps->payload_type_uuid, APP_UUID, sizeof(caps->payload_type_uuid));
  caps->n_preconditions = p->n;
  /* Two trigger sources: the host's TRIGGER command and the B1 button. */
  caps->n_trigger_sources = 2;
  caps->trigger_source_categories[0] = APEX_TRIGGER_HOST_COMMAND;
  caps->trigger_source_categories[1] = APEX_TRIGGER_HARDWARE_INPUT;
  caps->initial_activations_remaining = p->activations;
  /* Timing tail (§6.3); a nonzero value makes that transition non-instant. */
  caps->enable_time_ms = p->enable_ms;
  caps->disable_time_ms = p->disable_ms;

  for (uint8_t i = 0; i < p->n; i++)
  {
    const dev_precond_cfg_t* pc = &p->pre[i];
    if (pc->start_auto) caps->auto_start_mask |= (uint16_t)(1u << i);
    if (pc->src == DEV_SRC_GPIO)
    {
      apex_activation_gpio_binding_t* g = &caps->gpio_bindings[caps->n_gpio_bindings++];
      g->precondition_idx = i;
      g->pin = pc->pin;
      g->active_high = pc->active_high;
      g->stable_ms = pc->ms;
    }
    /* Host-condition binding (§6.3): only host-started preconditions the host
     * evaluates against a flight condition are declared. */
    if (!pc->start_auto && pc->cond != APEX_ACT_PRECOND_NONE)
    {
      apex_activation_host_condition_binding_t* h =
          &caps->host_conditions[caps->n_host_conditions++];
      h->precondition_idx = i;
      h->host_condition = pc->cond;
      h->condition_param = pc->param;
      h->auto_trigger = pc->auto_trigger ? 1u : 0u;
    }
  }
}

/* ------------------------------------------------------------------ */
/* Listing                                                             */
/* ------------------------------------------------------------------ */

void dev_config_print(const char* which, const dev_profile_t* p)
{
  if (p->activations == APEX_ACT_ACTIVATIONS_UNLIMITED)
    vcp("#CFG %s n=%u act=inf exec=%u enable=%u disable=%u\r\n", which, p->n, p->exec_ms,
        p->enable_ms, p->disable_ms);
  else
    vcp("#CFG %s n=%u act=%u exec=%u enable=%u disable=%u\r\n", which, p->n, p->activations,
        p->exec_ms, p->enable_ms, p->disable_ms);
  for (uint8_t i = 0; i < p->n; i++)
  {
    const dev_precond_cfg_t* pc = &p->pre[i];
    vcp("#PRE %s %u label=%s src=%s", which, i, pc->label, dev_src_name(pc->src));
    if (pc->src == DEV_SRC_GPIO) vcp(" pin=%u level=%s", pc->pin, pc->active_high ? "hi" : "lo");
    if (pc->src != DEV_SRC_MANUAL) vcp(" ms=%lu", (unsigned long)pc->ms);
    vcp(" start=%s", pc->start_auto ? "auto" : "host");
    /* A condition staged on an auto-start precondition is shown too, so the
     * combination `apply` rejects is visible in the listing. */
    if (!pc->start_auto || pc->cond != APEX_ACT_PRECOND_NONE)
      vcp(" cond=%s param=%u auto=%u", dev_cond_name(pc->cond), pc->param,
          pc->auto_trigger ? 1u : 0u);
    vcp("\r\n");
  }
}
