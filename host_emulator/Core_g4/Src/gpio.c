/*
 * gpio.c — GPIO bring-up for the APEX host emulator (NUCLEO-G491RE).
 *
 *   PA5   — LD2 (green LED, active high) — heartbeat
 *   PC13  — B1 user button (ACTIVE-LOW on Nucleo-64; falling-edge EXTI)
 *   PB3   — APEX connector Pin 3 drive (push-pull output, Arduino D3)
 *   PB5   — APEX connector Pin 4 drive (push-pull output, Arduino D4)
 *   PC4/PC5 — USART1 (APEX UART, Arduino D1/D0; configured in usart.c)
 *   PA2/PA3 — USART2 (ST-Link VCP REPL; configured in usart.c)
 *   PA4   — DAC1_OUT1, motor-current line (configured in dac.c)
 *
 * Identical to the G071 gpio.c except PC13 lands on EXTI15_10 (the G0 used the
 * grouped EXTI4_15 line).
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

  /* LD2 (PA5) — push-pull output, initially off. */
  HAL_GPIO_WritePin(APEX_LED_GPIO_PORT, APEX_LED_GPIO_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = APEX_LED_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(APEX_LED_GPIO_PORT, &GPIO_InitStruct);

  /* PB3 / PB5 — connector Pin 3 / Pin 4 drive lines, idle low. */
  HAL_GPIO_WritePin(APEX_GPIO_PIN3_PORT, APEX_GPIO_PIN3_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APEX_GPIO_PIN4_PORT, APEX_GPIO_PIN4_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = APEX_GPIO_PIN3_PIN | APEX_GPIO_PIN4_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(APEX_GPIO_PIN3_PORT, &GPIO_InitStruct);

  /* B1 (PC13) — input, falling-edge interrupt (board has an external
   * pull-up; pressed = low). */
  GPIO_InitStruct.Pin = APEX_BUTTON_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(APEX_BUTTON_GPIO_PORT, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}
