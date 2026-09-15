/* gpio.h — pin map for the APEX host emulator on NUCLEO-G491RE.
 *
 * Identical pin assignments to the G071 build (the Arduino-header landing is the
 * same on both Nucleo-64 boards), so the App layer is unchanged. Only the Core
 * BSP differs (M4F clock tree, AF numbers, DMA/EXTI vectors).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* On-board LD2 (green) — activity heartbeat. */
#define APEX_LED_GPIO_PORT GPIOA
#define APEX_LED_GPIO_PIN  GPIO_PIN_5

/* On-board user button B1. On the Nucleo-64 it is ACTIVE-LOW (external
 * pull-up; pressed = GND), so we trigger on the falling edge. */
#define APEX_BUTTON_GPIO_PORT GPIOC
#define APEX_BUTTON_GPIO_PIN  GPIO_PIN_13

/* APEX connector discrete-IO lines (Core §2: Pin 3 / Pin 4). This board plays
 * the carrier, so they are push-pull OUTPUTS that the device under test reads.
 * Wire host D3 (PB3) -> device D3, host D4 (PB5) -> device D4, plus ground. */
#define APEX_GPIO_PIN3_PORT GPIOB
#define APEX_GPIO_PIN3_PIN  GPIO_PIN_3
#define APEX_GPIO_PIN4_PORT GPIOB
#define APEX_GPIO_PIN4_PIN  GPIO_PIN_5

/* APEX connector Pin 1 (motor-current analog line) is emulated on DAC1_OUT1
 * (PA4 = Arduino A2); see dac.h. */

void MX_GPIO_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __GPIO_H__ */
