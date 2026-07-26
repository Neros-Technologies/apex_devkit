/*
 * gpio.c — GPIO bring-up for the APEX reference device (NUCLEO-G071RB).
 *
 *   PA5   — LD4 (green LED) — activation-state indicator
 *   PC13  — B1 user button (ACTIVE-LOW; falling EXTI) — HARDWARE_INPUT trigger
 *   PB3   — APEX connector Pin 3 (input, pull-down) — host drives it
 *   PB5   — APEX connector Pin 4 (input, pull-down) — host drives it
 *   PC4/PC5 — USART1 (APEX UART to the host; configured in usart.c)
 *   PA2/PA3 — USART2 (ST-Link VCP debug log; configured in usart.c)
 *   PA4   — ADC1_IN4, motor-current analog input (configured in adc.c)
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "gpio.h"

void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* LD4 (PA5) — push-pull output, initially off. */
  HAL_GPIO_WritePin(APEX_LED_GPIO_PORT, APEX_LED_GPIO_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = APEX_LED_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(APEX_LED_GPIO_PORT, &GPIO_InitStruct);

  /* PB3 / PB5 — connector Pin 3 / Pin 4, inputs with pull-down (read low
   * until the host drives them high). */
  GPIO_InitStruct.Pin = APEX_GPIO_PIN3_PIN | APEX_GPIO_PIN4_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* B1 (PC13) — input, falling-edge interrupt (external pull-up on board). */
  GPIO_InitStruct.Pin = APEX_BUTTON_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(APEX_BUTTON_GPIO_PORT, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI4_15_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
}
