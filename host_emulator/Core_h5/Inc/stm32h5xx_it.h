/* stm32h5xx_it.h — interrupt handler declarations (NUCLEO-H533RE).
 *
 * Vector names differ from the G0/G4 builds: the H5's GPDMA gives each channel
 * its own vector (GPDMA1_Channel0/1), every EXTI line has its own vector
 * (EXTI13 for PC13), and the Cortex-M33 adds SecureFault.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __STM32H5xx_IT_H
#define __STM32H5xx_IT_H

#ifdef __cplusplus
extern "C" {
#endif

void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void SecureFault_Handler(void);
void SVC_Handler(void);
void DebugMon_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);
void GPDMA1_Channel0_IRQHandler(void);
void GPDMA1_Channel1_IRQHandler(void);
void USART1_IRQHandler(void);
void USART2_IRQHandler(void);
void EXTI13_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __STM32H5xx_IT_H */
