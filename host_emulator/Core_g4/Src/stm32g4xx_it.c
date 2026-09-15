/* stm32g4xx_it.c — interrupt service routines (NUCLEO-G491RE).
 *
 * The M4 core adds the MemManage / BusFault / UsageFault / DebugMon fault
 * vectors the M0+ lacks; the peripheral vectors match usart.c/dma.c/gpio.c
 * (per-channel DMA, EXTI15_10 for PC13).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "main.h"
#include "stm32g4xx_it.h"

#include "gpio.h"
#include "usart.h"

/* ---- Cortex-M4 core handlers ---- */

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

void MemManage_Handler(void)
{
  while (1) {
  }
}

void BusFault_Handler(void)
{
  while (1) {
  }
}

void UsageFault_Handler(void)
{
  while (1) {
  }
}

void SVC_Handler(void) {}

void DebugMon_Handler(void) {}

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

void DMA1_Channel2_IRQHandler(void) /* USART2 RX (VCP) */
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

void EXTI15_10_IRQHandler(void) /* B1 user button on PC13 */
{
  HAL_GPIO_EXTI_IRQHandler(APEX_BUTTON_GPIO_PIN);
}
