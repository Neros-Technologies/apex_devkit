/* stm32g0xx_hal_msp.c — global MSP init. Peripheral-specific MSP handlers
 * (UART, DMA, DAC/ADC, GPIO) live next to their MX_*_Init code.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "main.h"

void HAL_MspInit(void)
{
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();
}
