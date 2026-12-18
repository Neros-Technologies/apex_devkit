/*
 * dma.c — GPDMA1 controller init. USART1_RX uses GPDMA1_Channel0, USART2_RX
 * uses GPDMA1_Channel1 (the channel + linked-list config lives in usart.c's
 * MspInit). MX_DMA_Init must run before the USART inits so the GPDMA clock and
 * channel interrupts are ready when the channels are configured.
 *
 * H5 vs G0/G4: the H5's GPDMA has no plain "circular" mode — a ring buffer is
 * a one-node circular linked list (see usart.c) — and every channel has its
 * own NVIC vector. Requests are selected per channel (no DMAMUX block).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dma.h"

void MX_DMA_Init(void)
{
  __HAL_RCC_GPDMA1_CLK_ENABLE();

  /* USART1_RX */
  HAL_NVIC_SetPriority(GPDMA1_Channel0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(GPDMA1_Channel0_IRQn);
  /* USART2_RX */
  HAL_NVIC_SetPriority(GPDMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);
}
