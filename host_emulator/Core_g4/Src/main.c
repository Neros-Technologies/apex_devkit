/*
 * main.c — APEX host emulator entry point (NUCLEO-G491RE / STM32G4).
 *
 * Brings up the G4 (clocks, peripherals) then hands off to the shared APEX host
 * application in apex_host_app.c — byte-for-byte the same App/ layer the G071
 * build uses; only this Core BSP differs (M4F clock tree, hard-float, AF7 UART
 * pins, per-channel DMA vectors).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "main.h"

#include "dac.h"
#include "dma.h"
#include "gpio.h"
#include "usart.h"

#include "apex_host_app.h"

void SystemClock_Config(void);

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init(); /* APEX link to the device under test */
  MX_USART2_UART_Init(); /* ST-Link VCP — REPL + log */
  MX_DAC1_Init();        /* motor-current analog line (PA4 / Arduino A2) */

  apex_host_app_init();

  while (1)
  {
    apex_host_app_tick();
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /* 170 MHz (the G491 maximum) requires Range 1 *boost* mode. Set it before
   * raising the clock. */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /* PLL from HSI16, no HSE dependency (Nucleo HSE bridges left as shipped):
   *   16 MHz /M(4) = 4 MHz  ->  xN(85) = 340 MHz VCO  ->  /R(2) = 170 MHz SYSCLK
   * VCO 340 MHz and PLL input 4 MHz are both within the G4 PLL limits. */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  /* 170 MHz at Range 1 boost -> 4 flash wait states. */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
    Error_Handler();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
