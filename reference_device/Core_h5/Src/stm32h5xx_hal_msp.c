/* stm32h5xx_hal_msp.c — global MSP init. Peripheral MSP handlers live next
 * to their MX_*_Init code.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "main.h"

void HAL_MspInit(void)
{
  __HAL_RCC_SBS_CLK_ENABLE();
}
