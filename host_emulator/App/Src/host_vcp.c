/*
 * host_vcp.c — VCP output, the REPL async-output bracket, and the
 * enum-to-string helpers used across the verbose protocol log.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "host_state.h"

#include <stdio.h>

#include "usart.h"

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_host.h"

/* ======================================================================== */
/* VCP output                                                                */
/* ======================================================================== */

/* We avoid printf (newlib-nano's would drag in heap/locale machinery and need
 * _write retargeting); instead we format into a buffer with vsnprintf and push
 * the bytes to the VCP UART directly. Shared by the REPL and the verbose
 * protocol log — same VCP, blocking TX. */
__attribute__((format(printf, 1, 2))) void vcp(const char* fmt, ...)
{
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if ((size_t)n > sizeof(buf)) n = sizeof(buf);
  HAL_UART_Transmit(&huart2, (uint8_t*)buf, (uint16_t)n, 50);
}

void vcp_bytes(const char* s, uint16_t n)
{
  HAL_UART_Transmit(&huart2, (uint8_t*)s, n, 50);
}

/* ======================================================================== */
/* REPL async-output bracket                                                 */
/* ======================================================================== */

/* The VCP is shared between the line editor and unsolicited output — the 2 s
 * diag, protocol-event logs, and the `run` walk. Emitting those mid-keystroke
 * used to scribble over whatever the operator was typing and leave a stale or
 * missing prompt. Bracket every unsolicited emit between these two calls:
 * _begin() wipes the current "apex> <partial>" line, _end() reprints the
 * prompt followed by the in-progress input so the operator's half-typed
 * command reappears untouched below the log.
 *
 * Safe because the main loop is cooperative with blocking TX: no emit can
 * interrupt another, so the editor state (s_line/s_line_len) is stable across
 * a begin/…/end bracket. Synchronous command output (dispatch_line) is NOT
 * bracketed — it already runs right after the echoed newline and prints its
 * own trailing prompt. */
void repl_async_begin(void)
{
  vcp_bytes("\r\033[K", 4); /* CR, then ANSI erase-to-end-of-line */
}

void repl_async_end(void)
{
  vcp("apex> ");
  if (s_line_len) vcp_bytes(s_line, s_line_len); /* redraw half-typed input */
}

/* ======================================================================== */
/* Enum-to-string helpers (logging)                                          */
/* ======================================================================== */

const char* flight_state_name(uint8_t s)
{
  switch (s)
  {
    case APEX_FLIGHT_STATE_UNKNOWN:
      return "UNKNOWN";
    case APEX_FLIGHT_STATE_STANDBY:
      return "STANDBY";
    case APEX_FLIGHT_STATE_PROPS_ON_GND:
      return "PROPS_ON_GND";
    case APEX_FLIGHT_STATE_PROPS_ON_FLYING:
      return "PROPS_ON_FLYING";
    case APEX_FLIGHT_STATE_FAULT:
      return "FAULT";
    default:
      return "?";
  }
}

const char* act_state_name(uint8_t s)
{
  switch (s)
  {
    case APEX_ACTIVATION_STATE_STANDBY:
      return "STANDBY";
    case APEX_ACTIVATION_STATE_VALIDATING:
      return "VALIDATING";
    case APEX_ACTIVATION_STATE_READY:
      return "READY";
    case APEX_ACTIVATION_STATE_ENABLING:
      return "ENABLING";
    case APEX_ACTIVATION_STATE_ENABLED:
      return "ENABLED";
    case APEX_ACTIVATION_STATE_DISABLING:
      return "DISABLING";
    case APEX_ACTIVATION_STATE_EXECUTING:
      return "EXECUTING";
    case APEX_ACTIVATION_STATE_EXHAUSTED:
      return "EXHAUSTED";
    case APEX_ACTIVATION_STATE_FAULT:
      return "FAULT";
    default:
      return "?";
  }
}

const char* precond_state_name(uint8_t s)
{
  switch (s)
  {
    case APEX_PRECOND_NOT_STARTED:
      return "NotStarted";
    case APEX_PRECOND_RUNNING:
      return "Running";
    case APEX_PRECOND_VALID:
      return "Valid";
    case APEX_PRECOND_FAILED:
      return "Failed";
    default:
      return "?";
  }
}

const char* host_cond_name(uint8_t c)
{
  switch (c)
  {
    case APEX_ACT_PRECOND_NONE:
      return "NONE";
    case APEX_ACT_PRECOND_HOVER:
      return "HOVER";
    case APEX_ACT_PRECOND_ALT_ABOVE:
      return "ALT_ABOVE";
    case APEX_ACT_PRECOND_ALT_BELOW:
      return "ALT_BELOW";
    case APEX_ACT_PRECOND_GPS_FIX:
      return "GPS_FIX";
    case APEX_ACT_PRECOND_PROPS_ON_FLYING:
      return "PROPS_ON_FLYING";
    case APEX_ACT_PRECOND_PROPS_ON_GROUND:
      return "PROPS_ON_GROUND";
    case APEX_ACT_PRECOND_PROPS_WITH_THROTTLE:
      return "PROPS_WITH_THROTTLE";
    case APEX_ACT_PRECOND_PROPS_ON_FLYING_TIMER:
      return "PROPS_ON_FLYING_TIMER";
    case APEX_ACT_PRECOND_CUSTOM:
      return "CUSTOM";
    default:
      return "?";
  }
}

const char* ack_result_name(uint8_t r)
{
  switch (r)
  {
    case APEX_ACT_ACCEPTED:
      return "ACCEPTED";
    case APEX_ACT_REJECT_WRONG_STATE:
      return "REJECT_WRONG_STATE";
    case APEX_ACT_REJECT_BAD_INDEX:
      return "REJECT_BAD_INDEX";
    case APEX_ACT_REJECT_PRECONDITION:
      return "REJECT_PRECONDITION";
    case APEX_ACT_REJECT_NOT_SUPPORTED:
      return "REJECT_NOT_SUPPORTED";
    case APEX_ACT_REJECT_MALFORMED:
      return "REJECT_MALFORMED";
    case APEX_ACT_REJECT_BUSY:
      return "REJECT_BUSY";
    default:
      return "?";
  }
}

const char* dev_status_name(uint8_t s)
{
  switch (s)
  {
    case APEX_DEV_STATUS_UNKNOWN:
      return "UNKNOWN";
    case APEX_DEV_STATUS_PROVISIONAL:
      return "PROVISIONAL";
    case APEX_DEV_STATUS_CONNECTED:
      return "CONNECTED";
    case APEX_DEV_STATUS_EXPENDED:
      return "EXPENDED";
    case APEX_DEV_STATUS_FAULT:
      return "FAULT";
    default:
      return "?";
  }
}
