/* usart.h — USART1 (APEX link) and USART2 (ST-Link VCP) on the NUCLEO-H533RE.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart1; /* APEX UART (PB14/PB15 = Arduino D1/D0) */
extern UART_HandleTypeDef huart2; /* ST-Link VCP (PA2/PA3) — REPL / debug log */
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart2_rx;

void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */
