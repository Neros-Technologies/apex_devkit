/*
 * apex_dev_app.h — APEX activation *device* application (NUCLEO-G071RB).
 *
 * The device-under-test counterpart to the host emulator: it advertises an
 * activation-class payload with three preconditions (a local self-test, a
 * PROPS_WITH_THROTTLE precond gated on connector Pin 3, and a PROPS_ON_FLYING
 * precond gated on Pin 4), validates them as the host walks the flight stages,
 * then accepts ENABLE + TRIGGER. It also samples the motor-current analog line
 * on PA4 (ADC) and logs it. Debug log on the ST-Link VCP (USART3).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef APEX_DEV_APP_H
#define APEX_DEV_APP_H

#ifdef __cplusplus
extern "C" {
#endif

void apex_dev_app_init(void);
void apex_dev_app_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* APEX_DEV_APP_H */
