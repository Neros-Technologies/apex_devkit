/*
 * dma.c — DMA1 controller init. USART1_RX uses DMA1_Channel1, USART2_RX uses
 * DMA1_Channel2 (the channel config + DMAMUX request mapping live in usart.c's
 * MspInit). MX_DMA_Init must run before the USART inits so the DMA clock and
 * channel interrupts are ready when the channels are configured.
 *
 * G4 vs G0: the G4 routes every DMA request through DMAMUX1 (its clock must be
 * enabled) and gives each DMA channel its own NVIC vector — the G0 grouped
 * channels 2 and 3 behind DMA1_Channel2_3_IRQn.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dma.h"

void MX_DMA_Init(void)
{
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* USART1_RX */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* USART2_RX (its own vector on the G4) */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
}
