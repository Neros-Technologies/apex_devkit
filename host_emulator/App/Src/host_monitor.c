/*
 * host_monitor.c — monitor mode (`mon on`): machine-readable records for the
 * tools/ dashboard.
 *
 * Emits #RX/#TX (encoded frame hex, delimiter excluded), #ST (host model on
 * change), #MON (handshake), #DROP (counters). Format and parsing rules:
 * host_emulator/README.md, "Monitor mode".
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "host_state.h"

#include <string.h>

#include "apex/apex_core.h"

void mon_rx_reset(void)
{
  s_mon_rx_len = 0;
  s_mon_rx_ovf = false;
}

/* Filter by traffic_type without decoding: encoded offsets 1..3 are PV/TT/ID
 * verbatim (Core §3.1.6). Bit n passes type n (1..7); bit 0 = anything else. */
static bool mon_pass(const uint8_t* enc, size_t n)
{
  if (n < 4u) return true;
  uint8_t tt = enc[2];
  uint8_t bit = (tt <= 7u) ? tt : 0u;
  return ((s_mon_tt_mask >> bit) & 1u) != 0u;
}

static void mon_emit_hex_record(const char* tag, const uint8_t* p, size_t n)
{
  static const char hexd[] = "0123456789abcdef";
  char chunk[64]; /* vcp()'s 160-byte buffer can't hold a 528-char frame */
  repl_async_begin();
  vcp("%s ", tag);
  while (n)
  {
    size_t take = (n > sizeof chunk / 2u) ? sizeof chunk / 2u : n;
    for (size_t i = 0; i < take; i++)
    {
      chunk[2u * i]      = hexd[p[i] >> 4];
      chunk[2u * i + 1u] = hexd[p[i] & 0x0Fu];
    }
    vcp_bytes(chunk, (uint16_t)(2u * take));
    p += take;
    n -= take;
  }
  vcp_bytes("\r\n", 2);
  repl_async_end();
}

/* Accumulate raw RX bytes to the 0x00 delimiter, then emit; an oversize frame
 * is counted, not emitted truncated. */
static void mon_rx_byte(uint8_t c)
{
  if (!s_mon_rx_synced)
  {
    /* `mon on` landed mid-frame, or bytes were discarded (resync): drop bytes
     * until the next delimiter so the first #RX starts at a frame boundary
     * rather than a partial-frame tail that logs as a spurious crc/len error. */
    if (c == 0u) s_mon_rx_synced = true;
    return;
  }
  if (c != 0u)
  {
    if (s_mon_rx_len < sizeof s_mon_rx_buf) s_mon_rx_buf[s_mon_rx_len++] = c;
    else s_mon_rx_ovf = true;
    return;
  }
  if (s_mon_rx_ovf)
  {
    s_mon_rx_drops++;
  }
  else if (s_mon_rx_len)
  {
    if (mon_pass(s_mon_rx_buf, s_mon_rx_len))
      mon_emit_hex_record("#RX", s_mon_rx_buf, s_mon_rx_len);
    else
      s_mon_masked++;
  }
  mon_rx_reset();
}

void mon_rx_bytes(const uint8_t* p, size_t n)
{
  for (size_t i = 0; i < n; i++) mon_rx_byte(p[i]);
}

/* TX tap. The library's frame includes the trailing 0x00; strip it to match #RX. */
void mon_tx_frame(const uint8_t* bytes, size_t n)
{
  size_t body = (n && bytes[n - 1u] == 0u) ? n - 1u : n;
  if (body == 0) return;
  if (mon_pass(bytes, body))
    mon_emit_hex_record("#TX", bytes, body);
  else
    s_mon_masked++;
}

void mon_snapshot(mon_state_t* s)
{
  memset(s, 0, sizeof *s); /* deterministic padding for memcmp */
  s->armed       = s_armed ? 1u : 0u;
  s->thr         = s_throttle_pct;
  s->flight      = (uint8_t)s_flight_state;
  s->auto_on     = s_auto ? 1u : 0u;
  s->aout_manual = s_aout_manual ? 1u : 0u;
  s->gpio3 = s_gpio_manual[0] ? (s_gpio_manual_level[0] ? 1u : 0u) : 2u;
  s->gpio4 = s_gpio_manual[1] ? (s_gpio_manual_level[1] ? 1u : 0u) : 2u;
  s->run   = (s_run_step != RUN_IDLE) ? 1u : 0u;
  s->airframe = s_airframe ? 1u : 0u;
  s->hb    = s_hb ? 1u : 0u;
  s->warn  = s_warn;
  s->power = s_power_w;
  s->mv = s_aout_manual ? aout_count_to_mv(s_aout_manual_count) : aout_model_mv();
}

static const char* mon_gpio_str(uint8_t v)
{
  return (v == 2u) ? "auto" : (v ? "1" : "0");
}

/* Unbracketed: async callers wrap it, the `mon` command prints it synchronously.
 * `flight` is the wire value (Core §3.2.5). */
void mon_emit_state(const mon_state_t* s)
{
  vcp("#ST armed=%u thr=%u flight=%u power=%u auto=%u aout=%s mv=%u "
      "gpio3=%s gpio4=%s run=%u airframe=%u hb=%u warn=%02x\r\n",
      s->armed, s->thr, s->flight, s->power, s->auto_on,
      s->aout_manual ? "manual" : "auto", s->mv,
      mon_gpio_str(s->gpio3), mon_gpio_str(s->gpio4), s->run,
      s->airframe, s->hb, s->warn);
}

void mon_emit_hello(bool on)
{
  vcp("#MON %s board=%s proto=1 maxenc=%u mask=%02x\r\n",
      on ? "on" : "off", HOST_APP_BOARD_TAG,
      (unsigned)APEX_MAX_ENCODED_FRAME_LENGTH, s_mon_tt_mask);
}

static void mon_emit_drop(void)
{
  vcp("#DROP rx_ovf=%lu masked=%lu ring_ovf=%lu bp=%lu\r\n",
      (unsigned long)s_mon_rx_drops, (unsigned long)s_mon_masked,
      (unsigned long)s_mon_ring_ovf, (unsigned long)s_mon_bp);
}

/* End of tick: one #ST per host-model change (covers every mutator without
 * instrumenting each), plus a <=1 Hz #DROP while the counters move. */
void mon_tick(uint32_t now_ms)
{
  if (!s_mon_on) return;

  mon_state_t now;
  mon_snapshot(&now);
  if (memcmp(&now, &s_mon_last, sizeof now) != 0)
  {
    s_mon_last = now;
    repl_async_begin();
    mon_emit_state(&now);
    repl_async_end();
  }

  if ((s_mon_rx_drops != s_mon_reported_drops ||
       s_mon_masked != s_mon_reported_masked ||
       s_mon_ring_ovf != s_mon_reported_ring_ovf ||
       s_mon_bp != s_mon_reported_bp) &&
      (uint32_t)(now_ms - s_mon_drop_ms) >= 1000u)
  {
    s_mon_drop_ms = now_ms;
    s_mon_reported_drops = s_mon_rx_drops;
    s_mon_reported_masked = s_mon_masked;
    s_mon_reported_ring_ovf = s_mon_ring_ovf;
    s_mon_reported_bp = s_mon_bp;
    repl_async_begin();
    mon_emit_drop();
    repl_async_end();
  }
}
