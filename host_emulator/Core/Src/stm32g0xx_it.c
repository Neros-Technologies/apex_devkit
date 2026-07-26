/* stm32g0xx_it.c — interrupt service routines (NUCLEO-G071RB).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "main.h"
#include "stm32g0xx_it.h"

#include "gpio.h"
#include "usart.h"

/* ---- Cortex-M0+ core handlers ---- */

void NMI_Handler(void)
{
  while (1) {
  }
}

void HardFault_Handler(void)
{
  while (1) {
  }
}

void SVC_Handler(void) {}

void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

/* ---- Peripheral handlers ---- */

void DMA1_Channel1_IRQHandler(void) /* USART1 RX (APEX) */
{
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
}

void DMA1_Channel2_3_IRQHandler(void) /* USART2 RX (VCP) */
{
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart1);
}

void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}

void EXTI4_15_IRQHandler(void) /* B1 user button on PC13 */
{
  HAL_GPIO_EXTI_IRQHandler(APEX_BUTTON_GPIO_PIN);
}
