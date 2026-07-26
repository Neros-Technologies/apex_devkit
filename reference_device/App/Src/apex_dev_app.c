/*
 * apex_dev_app.c — APEX activation device for the NUCLEO-G071RB (board-b).
 *
 * The device-under-test for the host emulator. Advertises an activation-class
 * payload with three preconditions:
 *   [0] SELFTEST  — device-local, auto-starts, latches Valid after 500 ms.
 *   [1] THROTTLE  — host condition PROPS_WITH_THROTTLE (>=5%); GPIO-backed on
 *                   connector Pin 3 (PB3): validates when the host drives it high.
 *   [2] FLYING    — host condition PROPS_ON_FLYING; GPIO-backed on Pin 4 (PB5).
 * Two trigger sources: HOST_COMMAND and HARDWARE_INPUT (the B1 button).
 * Once all preconditions are Valid it goes READY; the host then ENABLEs and
 * TRIGGERs, and EXECUTING is a 1 s LED fast-blink. It also samples the
 * motor-current analog line (PA4 / ADC1) and logs the voltage.
 *
 * Transport: APEX UART on USART1 (PC4/PC5); debug log on USART2 (ST-Link VCP).
 * RX is DMA into a plain-SRAM ring (no cache on the M0+); TX is blocking.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "apex_dev_app.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "adc.h"
#include "gpio.h"
#include "main.h"
#include "usart.h"

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_device.h"

/* ------------------------------------------------------------------ */
/* Tunables                                                            */
/* ------------------------------------------------------------------ */

#define SELFTEST_MS        500u
#define EXECUTING_MS       1000u
#define BUTTON_DEBOUNCE_MS 50u
#define ADC_LOG_PERIOD_MS  1000u

#define PRECOND_SELFTEST 0u
#define PRECOND_THROTTLE 1u
#define PRECOND_FLYING   2u
#define N_PRECONDITIONS  3u

#define RX_RING_LEN (2u * APEX_V0_MAX_ENCODED_FRAME_LENGTH)
#define DMA_BUF __attribute__((aligned(4)))

/* Fixed v4 UUID for this firmware variant. */
static const uint8_t APP_UUID[16] = {
    0x5e, 0x70, 0x11, 0x4a, 0x9d, 0x2c, 0x4f, 0x88,
    0xb1, 0x33, 0x0c, 0x77, 0xe2, 0x41, 0x90, 0x06,
};

/* Per-precondition host-condition hints + OSD display strings. */
static const apex_activation_precond_info_t PRECOND_INFO[N_PRECONDITIONS] = {
    [PRECOND_SELFTEST] = {
        .host_condition = APEX_ACT_PRECOND_NONE,
        .condition_param = 0,
        .auto_trigger = 0,
        .str_not_started = "SLF PEND",
        .str_running = "SLF TST",
        .str_valid = "SLF OK",
        .str_failed = "SLF FAIL",
    },
    [PRECOND_THROTTLE] = {
        .host_condition = APEX_ACT_PRECOND_PROPS_WITH_THROTTLE,
        .condition_param = 5,
        .auto_trigger = 1,
        .str_not_started = "THR PEND",
        .str_running = "CHK THR",
        .str_valid = "THR OK",
        .str_failed = "THR FAIL",
    },
    [PRECOND_FLYING] = {
        .host_condition = APEX_ACT_PRECOND_PROPS_ON_FLYING,
        .condition_param = 0,
        .auto_trigger = 1,
        .str_not_started = "FLY PEND",
        .str_running = "CHK FLY",
        .str_valid = "FLY OK",
        .str_failed = "FLY FAIL",
    },
};

/* ------------------------------------------------------------------ */
/* State                                                               */
/* ------------------------------------------------------------------ */

static apex_device_t s_dev;
static apex_activation_device_t s_act;

static DMA_BUF uint8_t s_rx[RX_RING_LEN];
static volatile uint16_t s_rx_head;
static uint16_t s_rx_tail;

static volatile bool s_btn_raw;
static uint32_t s_btn_last_ms;

static uint32_t s_selftest_start_ms;
static bool s_selftest_done;
static uint32_t s_exec_start_ms;
static bool s_exec_pending;
static apex_activation_state_t s_last_state;
static uint32_t s_adc_last_ms;

/* ------------------------------------------------------------------ */
/* Debug log (USART2 / VCP, blocking)                                  */
/* ------------------------------------------------------------------ */

__attribute__((format(printf, 1, 2))) static void dbg(const char *fmt, ...)
{
  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if ((size_t)n > sizeof(buf)) n = sizeof(buf);
  HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 20);
}

/* ------------------------------------------------------------------ */
/* HAL ISR callbacks                                                   */
/* ------------------------------------------------------------------ */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART1) {
    s_rx_head = (uint16_t)(Size % RX_RING_LEN);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1) return;
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  HAL_UART_AbortReceive(huart);
  s_rx_head = 0;
  s_rx_tail = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx, RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == APEX_BUTTON_GPIO_PIN) {
    s_btn_raw = true;
  }
}

/* ------------------------------------------------------------------ */
/* apex device hooks                                                   */
/* ------------------------------------------------------------------ */

static volatile uint32_t g_apex_tx_total; /* diag: APEX bytes handed to TX */
static volatile uint32_t g_apex_tx_fail;  /* diag: HAL_UART_Transmit failures */

static void on_dev_tx(void *user, const uint8_t *bytes, size_t n)
{
  (void)user;
  if (n == 0 || bytes == NULL) return;
  if (HAL_UART_Transmit(&huart1, (uint8_t *)bytes, (uint16_t)n, 50) == HAL_OK)
    g_apex_tx_total += (uint32_t)n;
  else
    g_apex_tx_fail++;
}

static void on_dev_class_rx(void *user, const uint8_t *payload, size_t n)
{
  (void)user;
  apex_activation_device_on_rx(&s_act, payload, n);
}

static const char *state_name(apex_activation_state_t s)
{
  switch (s) {
    case APEX_ACTIVATION_STATE_STANDBY: return "STANDBY";
    case APEX_ACTIVATION_STATE_VALIDATING: return "VALIDATING";
    case APEX_ACTIVATION_STATE_READY: return "READY";
    case APEX_ACTIVATION_STATE_ENABLED: return "ENABLED";
    case APEX_ACTIVATION_STATE_EXECUTING: return "EXECUTING";
    case APEX_ACTIVATION_STATE_EXHAUSTED: return "EXHAUSTED";
    case APEX_ACTIVATION_STATE_FAULT: return "FAULT";
    default: return "?";
  }
}

static void on_act_state_change(void *user, apex_activation_state_t s)
{
  (void)user;
  dbg("[apex_dev] state -> %s\r\n", state_name(s));
  s_last_state = s;
  if (s == APEX_ACTIVATION_STATE_VALIDATING && s_selftest_start_ms == 0) {
    s_selftest_start_ms = HAL_GetTick();
    if (s_selftest_start_ms == 0) s_selftest_start_ms = 1;
  }
}

static void on_act_execute(void *user)
{
  (void)user;
  s_exec_start_ms = HAL_GetTick();
  if (s_exec_start_ms == 0) s_exec_start_ms = 1;
  s_exec_pending = true;
  dbg("[apex_dev] EXECUTING -- 1 s action\r\n");
}

static apex_status_t on_act_start_precondition(void *user, uint8_t idx)
{
  (void)user;
  dbg("[apex_dev] host started precond %u\r\n", idx);
  return APEX_OK;
}

/* Read the connector line for `pin`: Pin 3 -> PB3, Pin 4 -> PB5. */
static bool on_act_gpio_read(void *user, uint8_t pin)
{
  (void)user;
  if (pin == APEX_ACTIVATION_GPIO_PIN3) {
    return HAL_GPIO_ReadPin(APEX_GPIO_PIN3_PORT, APEX_GPIO_PIN3_PIN) == GPIO_PIN_SET;
  }
  if (pin == APEX_ACTIVATION_GPIO_PIN4) {
    return HAL_GPIO_ReadPin(APEX_GPIO_PIN4_PORT, APEX_GPIO_PIN4_PIN) == GPIO_PIN_SET;
  }
  return false;
}

/* ------------------------------------------------------------------ */
/* Polls                                                               */
/* ------------------------------------------------------------------ */

static void drain_rx(uint32_t now_ms)
{
  uint16_t head = s_rx_head;
  if (head == s_rx_tail) return;
  if (head > s_rx_tail) {
    apex_device_feed_rx(&s_dev, &s_rx[s_rx_tail], (size_t)(head - s_rx_tail), now_ms);
  } else {
    apex_device_feed_rx(&s_dev, &s_rx[s_rx_tail], (size_t)(RX_RING_LEN - s_rx_tail), now_ms);
    if (head > 0) apex_device_feed_rx(&s_dev, &s_rx[0], (size_t)head, now_ms);
  }
  s_rx_tail = head;
}

static void poll_button(uint32_t now_ms)
{
  if (!s_btn_raw) return;
  if (s_btn_last_ms != 0 && (uint32_t)(now_ms - s_btn_last_ms) < BUTTON_DEBOUNCE_MS) {
    s_btn_raw = false;
    return;
  }
  s_btn_raw = false;
  s_btn_last_ms = now_ms;
  dbg("[apex_dev] button -> trigger source 1\r\n");
  apex_activation_device_trigger(&s_act, 1);
}

static void poll_selftest(uint32_t now_ms)
{
  if (s_selftest_done) return;
  if (s_selftest_start_ms == 0) return;
  if ((uint32_t)(now_ms - s_selftest_start_ms) < SELFTEST_MS) return;
  dbg("[apex_dev] self-test passed; precond 0 -> Valid\r\n");
  apex_activation_device_set_precondition_state(&s_act, PRECOND_SELFTEST, APEX_PRECOND_VALID);
  s_selftest_done = true;
}

static void poll_executing(uint32_t now_ms)
{
  if (!s_exec_pending) return;
  if ((uint32_t)(now_ms - s_exec_start_ms) < EXECUTING_MS) return;
  dbg("[apex_dev] action complete\r\n");
  apex_activation_device_complete_execution(&s_act);
  s_exec_pending = false;
}

static void poll_adc(uint32_t now_ms)
{
  if ((uint32_t)(now_ms - s_adc_last_ms) < ADC_LOG_PERIOD_MS) return;
  s_adc_last_ms = now_ms;
  uint16_t mv = 0;
  adc_read_mv(&mv);
  dbg("[apex_dev] mv=%u apex_tx=%lu fail=%lu link=%d\r\n", mv,
      (unsigned long)g_apex_tx_total, (unsigned long)g_apex_tx_fail,
      (int)apex_device_link_state(&s_dev));
}

static void set_led(bool on)
{
  HAL_GPIO_WritePin(APEX_LED_GPIO_PORT, APEX_LED_GPIO_PIN,
                    on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void update_led(uint32_t now_ms)
{
  switch (s_last_state) {
    case APEX_ACTIVATION_STATE_VALIDATING: set_led((now_ms % 2000u) < 50u); break;
    case APEX_ACTIVATION_STATE_READY:      set_led((now_ms / 500u) & 1u); break;
    case APEX_ACTIVATION_STATE_ENABLED:    set_led(true); break;
    case APEX_ACTIVATION_STATE_EXECUTING:  set_led((now_ms / 100u) & 1u); break;
    default:                               set_led(false); break;
  }
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

void apex_dev_app_init(void)
{
  dbg("\r\n[apex_dev] boot, sysclk=%u Hz, adc=%s\r\n",
      (unsigned)HAL_RCC_GetSysClockFreq(), adc_ready() ? "ok" : "off");

  apex_device_cfg_t dcfg = {0};
  dcfg.device_class = APEX_TRAFFIC_ACTIVATION;
  dcfg.interface_flags = APEX_INTERFACE_FLAG_GPIO;
  dcfg.tx = on_dev_tx;
  dcfg.on_class_rx = on_dev_class_rx;
  apex_device_init(&s_dev, &dcfg);

  apex_activation_device_caps_t caps = {0};
  memcpy(caps.payload_type_uuid, APP_UUID, sizeof(caps.payload_type_uuid));
  caps.class_spec_version = 0;
  caps.n_preconditions = N_PRECONDITIONS;
  caps.n_trigger_sources = 2;
  caps.trigger_source_categories[0] = APEX_TRIGGER_HOST_COMMAND;
  caps.trigger_source_categories[1] = APEX_TRIGGER_HARDWARE_INPUT;
  caps.auto_start_mask = (1u << PRECOND_SELFTEST);
  caps.initial_activations_remaining = 3;
  caps.precond_info = PRECOND_INFO;

  /* GPIO-backed preconditions: throttle -> Pin 3, flying -> Pin 4. */
  caps.n_gpio_bindings = 2;
  caps.gpio_bindings[0].precondition_idx = PRECOND_THROTTLE;
  caps.gpio_bindings[0].pin = APEX_ACTIVATION_GPIO_PIN3;
  caps.gpio_bindings[0].active_high = true;
  caps.gpio_bindings[0].stable_ms = 100u;
  caps.gpio_bindings[1].precondition_idx = PRECOND_FLYING;
  caps.gpio_bindings[1].pin = APEX_ACTIVATION_GPIO_PIN4;
  caps.gpio_bindings[1].active_high = true;
  caps.gpio_bindings[1].stable_ms = 100u;

  apex_activation_device_hooks_t hooks = {0};
  hooks.on_state_change = on_act_state_change;
  hooks.on_execute = on_act_execute;
  hooks.on_start_precondition = on_act_start_precondition;
  hooks.gpio_read = on_act_gpio_read;
  apex_activation_device_init(&s_act, &s_dev, &caps, &hooks);

  s_last_state = APEX_ACTIVATION_STATE_STANDBY;

  s_rx_head = s_rx_tail = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx, RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

void apex_dev_app_tick(void)
{
  const uint32_t now_ms = HAL_GetTick();
  drain_rx(now_ms);
  poll_button(now_ms);
  poll_selftest(now_ms);
  poll_executing(now_ms);
  poll_adc(now_ms);
  apex_device_tick(&s_dev, now_ms);
  apex_activation_device_tick(&s_act, now_ms);
  update_led(now_ms);
}
