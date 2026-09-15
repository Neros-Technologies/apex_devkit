/*
 * dac.c — DAC1 channel 1 (DAC1_OUT1 = PA4, Arduino A2) emulating the APEX
 * connector Pin-1 motor-current analog line. The STM32G491 has a real 12-bit
 * DAC (same PA4 landing as the G071), software-driven, output buffer on. Any
 * G4-only DAC_ChannelConfTypeDef fields (HighFrequency, DMADoubleDataMode,
 * SignedFormat) are left at their {0} defaults, which is the automatic/disabled
 * behaviour this DC-level use wants.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dac.h"

DAC_HandleTypeDef hdac1;

void MX_DAC1_Init(void)
{
  DAC_ChannelConfTypeDef sConfig = {0};

  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK) {
    Error_Handler();
  }

  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_DISABLE; /* pin only */
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
}

void HAL_DAC_MspInit(DAC_HandleTypeDef *dacHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if (dacHandle->Instance == DAC1) {
    __HAL_RCC_DAC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA4 ------> DAC1_OUT1 */
    GPIO_InitStruct.Pin = GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}

void HAL_DAC_MspDeInit(DAC_HandleTypeDef *dacHandle)
{
  if (dacHandle->Instance == DAC1) {
    __HAL_RCC_DAC1_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_4);
  }
}
