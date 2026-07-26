/* gpio.h — pin map for the APEX reference device on NUCLEO-G071RB.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* On-board LD4 (green) — activation-state indicator. */
#define APEX_LED_GPIO_PORT GPIOA
#define APEX_LED_GPIO_PIN  GPIO_PIN_5

/* On-board user button B1 — HARDWARE_INPUT trigger source. ACTIVE-LOW on the
 * Nucleo-64 (external pull-up; pressed = GND): falling edge = press. */
#define APEX_BUTTON_GPIO_PORT GPIOC
#define APEX_BUTTON_GPIO_PIN  GPIO_PIN_13

/* APEX connector discrete-IO lines (Core §2: Pin 3 / Pin 4). This board plays
 * the payload, so they are INPUTS the host drives (pull-down: read low until
 * the host drives them high). Arduino D3 (PB3) / D4 (PB5). */
#define APEX_GPIO_PIN3_PORT GPIOB
#define APEX_GPIO_PIN3_PIN  GPIO_PIN_3
#define APEX_GPIO_PIN4_PORT GPIOB
#define APEX_GPIO_PIN4_PIN  GPIO_PIN_5

/* APEX connector Pin 1 (motor-current analog line) is read on ADC1_IN4
 * (PA4 = Arduino A2); see adc.h. */

void MX_GPIO_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __GPIO_H__ */
