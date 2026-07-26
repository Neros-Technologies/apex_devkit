/*
 * adc.c — ADC1 channel 4 (PA4, Arduino A2) reading the APEX connector Pin-1
 * motor-current analog line (the host drives it from DAC1_OUT1, also PA4).
 *
 * Polled single conversion, 12-bit, no DMA. ADC kernel clock = PCLK/4
 * (64 MHz / 4 = 16 MHz). Init degrades gracefully: if anything fails the
 * device still boots and runs the activation flow; adc_read_mv() just returns
 * false (the analog read is a bonus, not a dependency).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "adc.h"

ADC_HandleTypeDef hadc1;
static bool s_adc_ok;

void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.LowPowerAutoPowerOff = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_79CYCLES_5;
  hadc1.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_79CYCLES_5;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_LOW;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) {
    return; /* leave s_adc_ok false; device still runs */
  }

  sConfig.Channel = ADC_CHANNEL_4; /* PA4 = ADC1_IN4 */
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
    return;
  }

  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) {
    return;
  }
  s_adc_ok = true;
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *adcHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if (adcHandle->Instance == ADC1) {
    __HAL_RCC_ADC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA4 ------> ADC1_IN4 */
    GPIO_InitStruct.Pin = GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}

bool adc_ready(void)
{
  return s_adc_ok;
}

bool adc_read_mv(uint16_t *mv_out)
{
  if (!s_adc_ok) return false;
  if (HAL_ADC_Start(&hadc1) != HAL_OK) return false;
  bool ok = (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK);
  uint32_t raw = ok ? HAL_ADC_GetValue(&hadc1) : 0;
  HAL_ADC_Stop(&hadc1);
  if (!ok) return false;
  /* 12-bit, Vref = 3.3 V. */
  if (mv_out) *mv_out = (uint16_t)(raw * 3300u / 4095u);
  return true;
}
