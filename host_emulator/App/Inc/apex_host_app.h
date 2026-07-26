/*
 * apex_host_app.h — APEX host emulator application layer.
 *
 * Emulates an APEX host (the drone/flight-controller side) walking through its
 * normal flight stages, so payload devices — primarily activation-class
 * devices — can be exercised for conformance. Driven interactively over a REPL
 * on the ST-Link VCP (USART2). See apex_host_app.c and the package README.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef APEX_HOST_APP_H
#define APEX_HOST_APP_H

#ifdef __cplusplus
extern "C"
{
#endif

  /* Bring up the APEX host + activation-host stack and start RX on both UARTs.
   * Call once after the HAL peripherals are initialized. */
  void apex_host_app_init(void);

  /* Pump the host stack, REPL, flight-stage walk, GPIO drive and analog out.
   * Call continuously from the main loop. */
  void apex_host_app_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* APEX_HOST_APP_H */
