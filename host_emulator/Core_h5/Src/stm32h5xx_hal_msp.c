/* stm32h5xx_hal_msp.c — global MSP init. Peripheral-specific MSP handlers
 * (UART, DMA, DAC, GPIO) live next to their MX_*_Init code. The H5 has no
 * SYSCFG block; SBS (system block) takes its place, and PWR needs no clock
 * gate.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "main.h"

void HAL_MspInit(void)
{
  __HAL_RCC_SBS_CLK_ENABLE();
}
