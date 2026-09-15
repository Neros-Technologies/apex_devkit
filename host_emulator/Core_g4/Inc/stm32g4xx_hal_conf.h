/* stm32g4xx_hal_conf.h — HAL configuration for the APEX devkit host emulator
 * (NUCLEO-G491RE). Derived from ST's stm32g4xx_hal_conf_template.h with only the
 * modules this firmware uses enabled — the same set as the G071 build's
 * stm32g0xx_hal_conf.h (ADC, CORTEX, DAC, DMA, EXTI, FLASH, GPIO, PWR, RCC,
 * UART), plus the G4-specific DATA_CACHE / PREFETCH system knobs.
 *
 * Copyright (c) 2018 STMicroelectronics. All rights reserved.
 * Licensed under the terms in the LICENSE file of ST's component; provided
 * AS-IS. Devkit adaptations: Copyright (c) 2026 Neros Technologies (MIT).
 */
#ifndef STM32G4xx_HAL_CONF_H
#define STM32G4xx_HAL_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

/* ########################## Module Selection ############################## */
#define HAL_MODULE_ENABLED
#define HAL_ADC_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_DAC_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_EXTI_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_UART_MODULE_ENABLED

/* ####################### Register Callbacks selection ##################### */
#define USE_HAL_ADC_REGISTER_CALLBACKS      0u
#define USE_HAL_DAC_REGISTER_CALLBACKS      0u
#define USE_HAL_UART_REGISTER_CALLBACKS     0u

/* ########################## Oscillator Values adaptation ####################*/
#if !defined(HSE_VALUE)
#define HSE_VALUE 24000000UL /*!< NUCLEO-G491RE ST-Link MCO (unused; HSI path). */
#endif
#if !defined(HSE_STARTUP_TIMEOUT)
#define HSE_STARTUP_TIMEOUT 100UL
#endif
#if !defined(HSI_VALUE)
#define HSI_VALUE 16000000UL /*!< Internal RC; the emulator's PLL source. */
#endif
#if !defined(HSI48_VALUE)
#define HSI48_VALUE 48000000UL
#endif
#if !defined(LSI_VALUE)
#define LSI_VALUE 32000UL
#endif
#if !defined(LSE_VALUE)
#define LSE_VALUE 32768UL
#endif
#if !defined(LSE_STARTUP_TIMEOUT)
#define LSE_STARTUP_TIMEOUT 5000UL
#endif
#if !defined(EXTERNAL_CLOCK_VALUE)
#define EXTERNAL_CLOCK_VALUE 12288000UL
#endif

/* ########################### System Configuration ######################### */
#define VDD_VALUE                    3300UL
#define TICK_INT_PRIORITY            ((1UL << __NVIC_PRIO_BITS) - 1UL)
#define USE_RTOS                     0U
#define PREFETCH_ENABLE              0U /* G4 default: ART/prefetch off. */
#define INSTRUCTION_CACHE_ENABLE     1U
#define DATA_CACHE_ENABLE            1U

#define USE_SPI_CRC                  0U

/* ########################## Assert Selection ############################## */
/* #define USE_FULL_ASSERT    1U */

/* Includes — only the enabled modules. */
#ifdef HAL_RCC_MODULE_ENABLED
#include "stm32g4xx_hal_rcc.h"
#endif
#ifdef HAL_GPIO_MODULE_ENABLED
#include "stm32g4xx_hal_gpio.h"
#endif
#ifdef HAL_DMA_MODULE_ENABLED
#include "stm32g4xx_hal_dma.h"
#endif
#ifdef HAL_CORTEX_MODULE_ENABLED
#include "stm32g4xx_hal_cortex.h"
#endif
#ifdef HAL_ADC_MODULE_ENABLED
#include "stm32g4xx_hal_adc.h"
#include "stm32g4xx_hal_adc_ex.h"
#endif
#ifdef HAL_DAC_MODULE_ENABLED
#include "stm32g4xx_hal_dac.h"
#endif
#ifdef HAL_EXTI_MODULE_ENABLED
#include "stm32g4xx_hal_exti.h"
#endif
#ifdef HAL_FLASH_MODULE_ENABLED
#include "stm32g4xx_hal_flash.h"
#endif
#ifdef HAL_PWR_MODULE_ENABLED
#include "stm32g4xx_hal_pwr.h"
#endif
#ifdef HAL_UART_MODULE_ENABLED
#include "stm32g4xx_hal_uart.h"
#endif

/* Exported macro */
#ifdef USE_FULL_ASSERT
#define assert_param(expr) ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))
void assert_failed(uint8_t *file, uint32_t line);
#else
#define assert_param(expr) ((void)0U)
#endif

#ifdef __cplusplus
}
#endif

#endif /* STM32G4xx_HAL_CONF_H */
