/*
 * host_transport.c — APEX link transport (USART1): the core TX hook and the
 * RX-ring drain that feeds the host stack (and taps the monitor).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "host_state.h"

#include "usart.h"

#include "apex/apex_host.h"

void on_core_tx(void* user, const uint8_t* bytes, size_t n)
{
  (void)user;
  if (n == 0 || bytes == NULL) return;
  HAL_UART_Transmit(&huart1, (uint8_t*)bytes, (uint16_t)n, 50);
  if (s_mon_on) mon_tx_frame(bytes, n); /* after the wire write: wire has priority */
}

void drain_apex_rx(uint32_t now_ms)
{
  /* Deferred link-error recovery (set in HAL_UART_ErrorCallback): discard the
   * bytes buffered since the error, resync the drained counter to received so
   * the backlog is zero, and re-sync the monitor framer. Done here, in the main
   * loop, to avoid racing mon_rx_byte from the ISR. */
  if (s_apex_rx_reset_pending)
  {
    s_apex_rx_reset_pending = false;
    s_apex_rx_tail = s_apex_rx_head;
    g_apex_rx_total = s_apex_rx_recv;
    mon_rx_reset();
    s_mon_rx_synced = false;
    return;
  }

  uint16_t head = s_apex_rx_head;
  /* Lap-accurate pending bytes (recv is maintained in the ISR). The head/tail
   * positions alone cannot tell a full lap from an empty ring. */
  uint32_t backlog = s_apex_rx_recv - g_apex_rx_total;

  /* Hard overrun: the DMA wrote more than a whole ring ahead of the drain, so
   * unread bytes were overwritten (real APEX data loss). Count it, discard, and
   * let the framer re-sync on the next delimiter. */
  if (backlog > APEX_RX_RING_LEN)
  {
    s_mon_ring_ovf++;
    g_apex_rx_total = s_apex_rx_recv;
    s_apex_rx_tail = head;
    mon_rx_reset();
    s_mon_rx_synced = false;
    return;
  }

  if (head == s_apex_rx_tail) return;

  g_apex_rx_total +=
      (head > s_apex_rx_tail)
          ? (uint32_t)(head - s_apex_rx_tail)
          : (uint32_t)(APEX_RX_RING_LEN - s_apex_rx_tail + head);

  /* Tap: snapshot the up-to-32 most-recent raw bytes (ending at head) so the
   * diag can hexdump what we're actually receiving — valid COBS frames have a
   * 0x00 delimiter; garbage/baud-error looks like high-entropy noise. */
  {
    uint16_t avail = (head >= s_apex_rx_tail)
                         ? (uint16_t)(head - s_apex_rx_tail)
                         : (uint16_t)(APEX_RX_RING_LEN - s_apex_rx_tail + head);
    uint16_t take = avail > sizeof g_rxtap ? (uint16_t)sizeof g_rxtap : avail;
    uint16_t start =
        (uint16_t)((head + APEX_RX_RING_LEN - take) % APEX_RX_RING_LEN);
    for (uint16_t i = 0; i < take; i++)
      g_rxtap[i] = s_apex_rx[(start + i) % APEX_RX_RING_LEN];
    g_rxtap_len = (uint8_t)take;
  }

  /* Emit #RX before feeding the stack so a synchronous reply's #TX follows it.
   * Backpressure: when the drain has fallen more than half a ring behind, the
   * blocking hex emit on the shared VCP is what is holding it back — skip it so
   * the drain can catch up and avoid a hard overrun. The stack is still fed
   * below; only the monitor view drops frames (counted, and re-synced). */
  if (s_mon_on)
  {
    if (backlog > APEX_RX_RING_LEN / 2u)
    {
      s_mon_bp++;
      mon_rx_reset();
      s_mon_rx_synced = false;
    }
    else if (head > s_apex_rx_tail)
    {
      mon_rx_bytes(&s_apex_rx[s_apex_rx_tail], (size_t)(head - s_apex_rx_tail));
    }
    else
    {
      mon_rx_bytes(&s_apex_rx[s_apex_rx_tail],
                   (size_t)(APEX_RX_RING_LEN - s_apex_rx_tail));
      if (head > 0) mon_rx_bytes(&s_apex_rx[0], (size_t)head);
    }
  }
  else
  {
    /* Monitor off: keep tracking whether the stream sits on a frame boundary,
     * so `mon on` between frames reports the very next frame instead of
     * discarding it while waiting for a delimiter. */
    s_mon_rx_synced =
        (s_apex_rx[(head + APEX_RX_RING_LEN - 1u) % APEX_RX_RING_LEN] == 0u);
  }

  if (head > s_apex_rx_tail)
  {
    apex_host_feed_rx(&s_host,
                      &s_apex_rx[s_apex_rx_tail],
                      (size_t)(head - s_apex_rx_tail),
                      now_ms);
  }
  else
  {
    apex_host_feed_rx(&s_host,
                      &s_apex_rx[s_apex_rx_tail],
                      (size_t)(APEX_RX_RING_LEN - s_apex_rx_tail),
                      now_ms);
    if (head > 0)
    {
      apex_host_feed_rx(&s_host, &s_apex_rx[0], (size_t)head, now_ms);
    }
  }
  s_apex_rx_tail = head;
}
