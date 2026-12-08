/*
 * host_devtable.c — the tracked-device table: lookup, allocate, and
 * first-connected helpers over s_devs[].
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "host_state.h"

#include <string.h>

tracked_dev_t* dev_lookup(uint8_t device_id)
{
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    if (s_devs[i].in_use && s_devs[i].device_id == device_id) return &s_devs[i];
  }
  return NULL;
}

tracked_dev_t* dev_get_or_alloc(uint8_t device_id)
{
  tracked_dev_t* d = dev_lookup(device_id);
  if (d) return d;
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    if (!s_devs[i].in_use)
    {
      memset(&s_devs[i], 0, sizeof(s_devs[i]));
      s_devs[i].in_use = true;
      s_devs[i].device_id = device_id;
      return &s_devs[i];
    }
  }
  return NULL; /* table full */
}

tracked_dev_t* first_connected(void)
{
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    if (s_devs[i].in_use && s_devs[i].has_cap) return &s_devs[i];
  }
  return NULL;
}
