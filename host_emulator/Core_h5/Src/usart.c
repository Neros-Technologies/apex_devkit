/*
 * usart.c — USART1 (APEX, PB14/PB15 = Arduino D1/D0) and USART2 (ST-Link VCP,
 * PA2/PA3) on the NUCLEO-H533RE.
 *
 * Both run 115200 8N1. RX is DMA (idle-line ReceiveToIdle in the app, circular
 * ring); TX is blocking HAL_UART_Transmit. The RX rings are plain SRAM — the
 * H5's DCACHE only fronts external memory, so GPDMA and CPU are coherent here.
 *
 * H5 vs G0/G4: the APEX UART pins on this board's D0/D1 are PB15/PB14 on
 * USART1 alternate function AF4 (the VCP's PA2/PA3 stay AF7). The RX rings use
 * the GPDMA: HAL_UARTEx_ReceiveToIdle_DMA only wraps the ring when the channel
 * runs a *circular linked list*, so each RX channel gets a single self-linked
 * node whose source/destination/size the UART driver fills in at start.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "usart.h"

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart2_rx;

/* One linked-list node + queue per RX channel (32-bit aligned SRAM; the GPDMA
 * reads the node directly). */
static DMA_NodeTypeDef s_node_usart1_rx __attribute__((aligned(4)));
static DMA_QListTypeDef s_q_usart1_rx;
static DMA_NodeTypeDef s_node_usart2_rx __attribute__((aligned(4)));
static DMA_QListTypeDef s_q_usart2_rx;

static void uart_common_init(UART_HandleTypeDef *h, USART_TypeDef *inst)
{
  h->Instance = inst;
  h->Init.BaudRate = 115200;
  h->Init.WordLength = UART_WORDLENGTH_8B;
  h->Init.StopBits = UART_STOPBITS_1;
  h->Init.Parity = UART_PARITY_NONE;
  h->Init.Mode = UART_MODE_TX_RX;
  h->Init.HwFlowCtl = UART_HWCONTROL_NONE;
  h->Init.OverSampling = UART_OVERSAMPLING_16;
  h->Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  h->Init.ClockPrescaler = UART_PRESCALER_DIV1;
  h->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(h) != HAL_OK) {
    Error_Handler();
  }
  /* Plain (non-FIFO) mode, as on the G0/G4: one RX request per byte. */
  if (HAL_UARTEx_DisableFifoMode(h) != HAL_OK) {
    Error_Handler();
  }
}

void MX_USART1_UART_Init(void)
{
  uart_common_init(&huart1, USART1);
}

void MX_USART2_UART_Init(void)
{
  uart_common_init(&huart2, USART2);
}

/* Build a one-node circular queue for a peripheral->memory byte stream and
 * bind it to the channel. Addresses/size are 0 here: UART_Start_Receive_DMA
 * writes RDR, the ring base and the ring length into the head node before
 * HAL_DMAEx_List_Start_IT. */
static void rx_ring_dma_init(DMA_HandleTypeDef *hdma,
                             DMA_Channel_TypeDef *channel,
                             uint32_t request,
                             DMA_NodeTypeDef *node,
                             DMA_QListTypeDef *queue)
{
  DMA_NodeConfTypeDef cfg = {0};

  cfg.NodeType = DMA_GPDMA_LINEAR_NODE;
  cfg.Init.Request = request;
  cfg.Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
  cfg.Init.Direction = DMA_PERIPH_TO_MEMORY;
  cfg.Init.SrcInc = DMA_SINC_FIXED;
  cfg.Init.DestInc = DMA_DINC_INCREMENTED;
  cfg.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_BYTE;
  cfg.Init.DestDataWidth = DMA_DEST_DATAWIDTH_BYTE;
  cfg.Init.SrcBurstLength = 1;
  cfg.Init.DestBurstLength = 1;
  cfg.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT0;
  cfg.Init.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
  cfg.Init.Mode = DMA_NORMAL;
  cfg.TriggerConfig.TriggerPolarity = DMA_TRIG_POLARITY_MASKED;
  cfg.DataHandlingConfig.DataExchange = DMA_EXCHANGE_NONE;
  cfg.DataHandlingConfig.DataAlignment = DMA_DATA_RIGHTALIGN_ZEROPADDED;
  cfg.SrcAddress = 0;
  cfg.DstAddress = 0;
  cfg.DataSize = 0;
  if (HAL_DMAEx_List_BuildNode(&cfg, node) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_DMAEx_List_InsertNode_Tail(queue, node) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_DMAEx_List_SetCircularMode(queue) != HAL_OK) {
    Error_Handler();
  }

  hdma->Instance = channel;
  hdma->InitLinkedList.Priority = DMA_LOW_PRIORITY_LOW_WEIGHT;
  hdma->InitLinkedList.LinkStepMode = DMA_LSM_FULL_EXECUTION;
  hdma->InitLinkedList.LinkAllocatedPort = DMA_LINK_ALLOCATED_PORT0;
  hdma->InitLinkedList.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
  hdma->InitLinkedList.LinkedListMode = DMA_LINKEDLIST_CIRCULAR;
  if (HAL_DMAEx_List_Init(hdma) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_DMAEx_List_LinkQ(hdma, queue) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_DMA_ConfigChannelAttributes(hdma, DMA_CHANNEL_NPRIV) != HAL_OK) {
    Error_Handler();
  }
}

void HAL_UART_MspInit(UART_HandleTypeDef *uartHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if (uartHandle->Instance == USART1) {
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PB14 = USART1_TX, PB15 = USART1_RX (AF4) — Arduino D1/D0. */
    GPIO_InitStruct.Pin = GPIO_PIN_14 | GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP; /* idle-high RX when the peer is off */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_USART1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    rx_ring_dma_init(&hdma_usart1_rx, GPDMA1_Channel0, GPDMA1_REQUEST_USART1_RX,
                     &s_node_usart1_rx, &s_q_usart1_rx);
    __HAL_LINKDMA(uartHandle, hdmarx, hdma_usart1_rx);

    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  } else if (uartHandle->Instance == USART2) {
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA2 = USART2_TX, PA3 = USART2_RX (AF7) — wired to the ST-Link VCP. */
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    rx_ring_dma_init(&hdma_usart2_rx, GPDMA1_Channel1, GPDMA1_REQUEST_USART2_RX,
                     &s_node_usart2_rx, &s_q_usart2_rx);
    __HAL_LINKDMA(uartHandle, hdmarx, hdma_usart2_rx);

    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  }
}
