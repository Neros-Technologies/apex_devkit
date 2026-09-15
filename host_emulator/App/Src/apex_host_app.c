/*
 * apex_host_app.c — APEX host emulator for the NUCLEO-G071RB.
 *
 * Plays the role of an APEX *host* (the drone / flight controller) so payload
 * devices can be exercised for conformance. The focus is activation-class
 * devices: the emulator discovers a device, reads its CAPABILITY
 * (preconditions, GPIO bindings, host-condition bindings), walks the airframe
 * through its flight stages, and fires the matching host actions —
 * START_PRECONDITION, SET_ENABLED, TRIGGER — while logging everything
 * verbosely.
 *
 * It is the mirror image of the reference device (reference_device/); wire the
 * two together for an end-to-end loopback.
 *
 * Board: NUCLEO-G071RB (STM32G0). Transport:
 *   - APEX UART:  USART1 (PC4 TX / PC5 RX) at 115 200 bps, to the device.
 *   - REPL + log: USART2 (PA2 / PA3, ST-Link VCP) at 115 200 bps.
 * RX is DMA into plain-SRAM ring buffers (the M0+ has no cache) drained by the
 * main loop; TX is blocking.
 *
 * Outputs that emulate the airframe wiring:
 *   - Connector Pin 3 / Pin 4 discrete lines: PB3 / PB5 (push-pull). Asserted
 *     while a GPIO-backed precondition's host-condition holds.
 *   - Connector Pin 1 motor-current analog line: DAC1_OUT1 (PA4), a real
 *     hardware DAC, 0..3.3 V, tracking throttle by default.
 *
 * "Host conditions" (the logical flight states this walks through):
 *   PROPS_ON_GROUND     — FC armed, props at idle.
 *   PROPS_WITH_THROTTLE — FC armed and throttle >= the device's % threshold.
 *   PROPS_ON_FLYING     — HOST_STATE == PROPS_ON_FLYING.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */

#include "apex_host_app.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "dac.h"
#include "gpio.h"
#include "main.h"
#include "usart.h"

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_host.h"

/* ======================================================================== */
/* Tunables                                                                  */
/* ======================================================================== */

/* RX rings. Two max-encoded frames give the main loop slack to drain. */
#define APEX_RX_RING_LEN (2u * APEX_MAX_ENCODED_FRAME_LENGTH)
#define REPL_RX_RING_LEN 128u
#define REPL_LINE_MAX    96u

/* How many activation devices we keep full state for at once. Conformance runs
 * are typically one device; four is comfortable headroom without burning RAM.
 */
#define HOST_APP_MAX_TRACKED 4u

/* Motor-current analog line: DAC1_OUT1 (PA4), 12-bit. Reference is the 3.3 V
 * rail; the DAC code runs 0..4095 for 0..3.3 V. */
#define AOUT_VREF_MV    3300u
#define AOUT_FULL_COUNT 4095u

/* Motor-current-sense model. The line emulates a current-sense resistor + offset
 * amplifier: V = 0.3 V offset + 0.1 V per 200 W drawn (= 300 mV + 0.5 mV/W). So
 * the ~400 W takeoff threshold lands at ~500 mV. In `auto` mode the DAC tracks
 * the emulated power draw `s_power_w`; the flight stages set representative
 * power levels (and `power <W>` sets it directly). */
#define AOUT_OFFSET_MV    300u
#define AOUT_MV_PER_W_NUM 1u /* 0.5 mV/W = 1/2 */
#define AOUT_MV_PER_W_DEN 2u
#define TAKEOFF_POWER_W   400u
#define POWER_STANDBY_W   0u
#define POWER_GND_W       50u   /* armed, props at idle */
#define POWER_THROTTLE_W  250u  /* spooled up, below takeoff */
#define POWER_FLYING_W    500u  /* airborne, above the 400 W takeoff threshold */

/* Default throttle applied by the "throttle"/"flying" stages and `run`. */
#define HOST_APP_DEFAULT_THROTTLE 60u

/* `run` step dwell time. Generous so preconditions validate and STATUS (≥1 Hz)
 * refreshes between steps. */
#define RUN_STEP_MS 2500u
/* How long `run` waits for the device to reach READY / ENABLED before moving
 * on. */
#define RUN_WAIT_MS 6000u

/* ======================================================================== */
/* VCP output                                                                */
/* ======================================================================== */

/* We avoid printf (newlib-nano's would drag in heap/locale machinery and need
 * _write retargeting); instead we format into a buffer with vsnprintf and push
 * the bytes to the VCP UART directly. Shared by the REPL and the verbose
 * protocol log — same VCP, blocking TX. */
__attribute__((format(printf, 1, 2))) static void vcp(const char* fmt, ...)
{
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if ((size_t)n > sizeof(buf)) n = sizeof(buf);
  HAL_UART_Transmit(&huart2, (uint8_t*)buf, (uint16_t)n, 50);
}

static void vcp_bytes(const char* s, uint16_t n)
{
  HAL_UART_Transmit(&huart2, (uint8_t*)s, n, 50);
}

/* ======================================================================== */
/* Enum-to-string helpers (logging)                                          */
/* ======================================================================== */

static const char* flight_state_name(uint8_t s)
{
  switch (s)
  {
    case APEX_FLIGHT_STATE_UNKNOWN:
      return "UNKNOWN";
    case APEX_FLIGHT_STATE_STANDBY:
      return "STANDBY";
    case APEX_FLIGHT_STATE_PROPS_ON_GND:
      return "PROPS_ON_GND";
    case APEX_FLIGHT_STATE_PROPS_ON_FLYING:
      return "PROPS_ON_FLYING";
    case APEX_FLIGHT_STATE_FAULT:
      return "FAULT";
    default:
      return "?";
  }
}

static const char* act_state_name(uint8_t s)
{
  switch (s)
  {
    case APEX_ACTIVATION_STATE_STANDBY:
      return "STANDBY";
    case APEX_ACTIVATION_STATE_VALIDATING:
      return "VALIDATING";
    case APEX_ACTIVATION_STATE_READY:
      return "READY";
    case APEX_ACTIVATION_STATE_ENABLING:
      return "ENABLING";
    case APEX_ACTIVATION_STATE_ENABLED:
      return "ENABLED";
    case APEX_ACTIVATION_STATE_DISABLING:
      return "DISABLING";
    case APEX_ACTIVATION_STATE_EXECUTING:
      return "EXECUTING";
    case APEX_ACTIVATION_STATE_EXHAUSTED:
      return "EXHAUSTED";
    case APEX_ACTIVATION_STATE_FAULT:
      return "FAULT";
    default:
      return "?";
  }
}

static const char* precond_state_name(uint8_t s)
{
  switch (s)
  {
    case APEX_PRECOND_NOT_STARTED:
      return "NotStarted";
    case APEX_PRECOND_RUNNING:
      return "Running";
    case APEX_PRECOND_VALID:
      return "Valid";
    case APEX_PRECOND_FAILED:
      return "Failed";
    default:
      return "?";
  }
}

static const char* host_cond_name(uint8_t c)
{
  switch (c)
  {
    case APEX_ACT_PRECOND_NONE:
      return "NONE";
    case APEX_ACT_PRECOND_HOVER:
      return "HOVER";
    case APEX_ACT_PRECOND_ALT_ABOVE:
      return "ALT_ABOVE";
    case APEX_ACT_PRECOND_ALT_BELOW:
      return "ALT_BELOW";
    case APEX_ACT_PRECOND_GPS_FIX:
      return "GPS_FIX";
    case APEX_ACT_PRECOND_PROPS_ON_FLYING:
      return "PROPS_ON_FLYING";
    case APEX_ACT_PRECOND_PROPS_ON_GROUND:
      return "PROPS_ON_GROUND";
    case APEX_ACT_PRECOND_PROPS_WITH_THROTTLE:
      return "PROPS_WITH_THROTTLE";
    case APEX_ACT_PRECOND_PROPS_ON_FLYING_TIMER:
      return "PROPS_ON_FLYING_TIMER";
    case APEX_ACT_PRECOND_CUSTOM:
      return "CUSTOM";
    default:
      return "?";
  }
}

static const char* ack_result_name(uint8_t r)
{
  switch (r)
  {
    case APEX_ACT_ACCEPTED:
      return "ACCEPTED";
    case APEX_ACT_REJECT_WRONG_STATE:
      return "REJECT_WRONG_STATE";
    case APEX_ACT_REJECT_BAD_INDEX:
      return "REJECT_BAD_INDEX";
    case APEX_ACT_REJECT_PRECONDITION:
      return "REJECT_PRECONDITION";
    case APEX_ACT_REJECT_NOT_SUPPORTED:
      return "REJECT_NOT_SUPPORTED";
    case APEX_ACT_REJECT_MALFORMED:
      return "REJECT_MALFORMED";
    case APEX_ACT_REJECT_BUSY:
      return "REJECT_BUSY";
    default:
      return "?";
  }
}

static const char* dev_status_name(uint8_t s)
{
  switch (s)
  {
    case APEX_DEV_STATUS_UNKNOWN:
      return "UNKNOWN";
    case APEX_DEV_STATUS_PROVISIONAL:
      return "PROVISIONAL";
    case APEX_DEV_STATUS_CONNECTED:
      return "CONNECTED";
    case APEX_DEV_STATUS_EXPENDED:
      return "EXPENDED";
    case APEX_DEV_STATUS_FAULT:
      return "FAULT";
    default:
      return "?";
  }
}

/* ======================================================================== */
/* State                                                                     */
/* ======================================================================== */

static apex_host_t s_host;
static apex_activation_host_t s_acthost;

/* RX rings are plain SRAM buffers — the Cortex-M0+ has no data cache, so UART
 * DMA and the CPU are inherently coherent; no placement tricks are needed. */
#define DMA_BUF __attribute__((aligned(4)))

/* APEX RX ring (USART1). */
static DMA_BUF uint8_t s_apex_rx[APEX_RX_RING_LEN];
static volatile uint16_t s_apex_rx_head; /* ISR (HAL RxEvent) */
static uint16_t s_apex_rx_tail;          /* main loop */
static uint32_t g_apex_rx_total;         /* diag: total APEX bytes drained */
static uint8_t  g_rxtap[32];             /* diag: most-recent raw APEX RX bytes */
static uint8_t  g_rxtap_len;             /* diag: valid bytes in g_rxtap */

/* REPL RX ring (USART2, ST-Link VCP). */
static DMA_BUF uint8_t s_repl_rx[REPL_RX_RING_LEN];
static volatile uint16_t s_repl_rx_head;
static uint16_t s_repl_rx_tail;
static char s_line[REPL_LINE_MAX];
static uint16_t s_line_len;

/* Emulated host model. */
static bool s_armed;
static uint8_t s_throttle_pct; /* 0..100 */
static apex_flight_state_t s_flight_state = APEX_FLIGHT_STATE_STANDBY;
static bool s_auto = true; /* autonomous host-condition firing */
static bool s_diag_on;      /* periodic [diag] auto-print; off by default (`diag on`) */

/* Analog motor-current line (DAC1_OUT1, PA4). */
static bool s_aout_manual;           /* true: held at s_aout_manual_count */
static uint16_t s_aout_manual_count; /* DAC code 0..AOUT_FULL_COUNT */
static uint16_t s_power_w; /* emulated power draw (W); drives the auto current-sense line */

/* Manual GPIO override per connector pin (index 0 = Pin 3, 1 = Pin 4). */
static bool s_gpio_manual[2];
static bool s_gpio_manual_level[2];

/* Per-device activation state. */
typedef struct
{
  bool in_use;
  uint8_t device_id;
  bool has_cap;
  apex_activation_capability_t cap;
  apex_activation_state_t state;
  uint8_t n_precond;
  uint8_t precond_states[APEX_ACTIVATION_MAX_PRECONDITIONS];
  uint8_t activations_remaining;
  /* Bit i set once we've sent START_PRECONDITION for precond i while its
   * host-condition held; cleared when the condition drops, so a re-armed
   * condition re-fires. */
  uint16_t start_sent_mask;
  /* Latest OSD text pushed by the device via advisory DISPLAY_TEXT (§6.8),
   * indexed by display-target slot: 0..15 = precondition lines (targets
   * 0x00..0x0F), 16..30 = banner lines (0xF0..0xFE). Empty string = unset or
   * cleared. Surfaced on demand by the `osd` command. */
  char osd[APEX_ACT_DISPLAY_N_TARGETS][APEX_ACT_DISPLAY_CHAR_LIMIT_DEFAULT + 1u];
} tracked_dev_t;

static tracked_dev_t s_devs[HOST_APP_MAX_TRACKED];

/* `run` sequencer. */
typedef enum
{
  RUN_IDLE = 0,
  RUN_WAIT_DISCOVERY,
  RUN_STANDBY,
  RUN_GND,
  RUN_THROTTLE,
  RUN_FLYING,
  RUN_WAIT_READY,
  RUN_WAIT_ENABLED,
  RUN_DONE,
} run_step_t;

static run_step_t s_run_step;
static uint32_t s_run_step_ms;
static uint8_t s_run_dev; /* target device_id, 0 = first connected */

/* ======================================================================== */
/* REPL async-output bracket                                                 */
/* ======================================================================== */

/* The VCP is shared between the line editor and unsolicited output — the 2 s
 * diag, protocol-event logs, and the `run` walk. Emitting those mid-keystroke
 * used to scribble over whatever the operator was typing and leave a stale or
 * missing prompt. Bracket every unsolicited emit between these two calls:
 * _begin() wipes the current "apex> <partial>" line, _end() reprints the
 * prompt followed by the in-progress input so the operator's half-typed
 * command reappears untouched below the log.
 *
 * Safe because the main loop is cooperative with blocking TX: no emit can
 * interrupt another, so the editor state (s_line/s_line_len) is stable across
 * a begin/…/end bracket. Synchronous command output (dispatch_line) is NOT
 * bracketed — it already runs right after the echoed newline and prints its
 * own trailing prompt. */
static void repl_async_begin(void)
{
  vcp_bytes("\r\033[K", 4); /* CR, then ANSI erase-to-end-of-line */
}

static void repl_async_end(void)
{
  vcp("apex> ");
  if (s_line_len) vcp_bytes(s_line, s_line_len); /* redraw half-typed input */
}

/* ======================================================================== */
/* Forward decls                                                             */
/* ======================================================================== */

static void on_core_tx(void* user, const uint8_t* bytes, size_t n);
static void on_core_device_event(void* user,
                                 uint8_t device_id,
                                 apex_device_status_t status);
static void on_act_capability(void* user,
                              uint8_t device_id,
                              const apex_activation_capability_t* cap);
static void on_act_status(void* user,
                          uint8_t device_id,
                          const apex_activation_status_t* st);
static void on_act_ack(void* user,
                       uint8_t device_id,
                       const apex_activation_ack_t* ack);
static void on_act_display_text(void* user,
                                uint8_t device_id,
                                uint8_t target,
                                const char* text,
                                size_t text_len);
static void on_phys_update(void* user,
                           uint8_t device_id,
                           const apex_phys_t* phys);

static void drain_apex_rx(uint32_t now_ms);
static void drain_repl_rx(void);
static void dispatch_line(char* line);

static void apply_stage(const char* name);
static void push_host_state(void);
static void recompute_outputs(void);
static void update_aout(void);
static void drive_conn_pin(uint8_t pin_num, bool level);

static void auto_fire_preconditions(void);
static void run_tick(uint32_t now_ms);

static tracked_dev_t* dev_lookup(uint8_t device_id);
static tracked_dev_t* dev_get_or_alloc(uint8_t device_id);
static tracked_dev_t* first_connected(void);

static void print_diag(uint32_t now_ms);
static void print_osd(uint8_t device_id);

/* ======================================================================== */
/* HAL ISR callbacks                                                         */
/* ======================================================================== */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    s_apex_rx_head = (uint16_t)(Size % APEX_RX_RING_LEN);
  }
  else if (huart->Instance == USART2)
  {
    s_repl_rx_head = (uint16_t)(Size % REPL_RX_RING_LEN);
  }
}

/* A UART error (overrun/framing/noise — e.g. a floating line before the device
 * powers up) aborts the in-flight DMA reception. Clear, reset and re-arm so the
 * link recovers and power-on order does not matter. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  HAL_UART_AbortReceive(huart);

  if (huart->Instance == USART1)
  {
    s_apex_rx_head = 0;
    s_apex_rx_tail = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_apex_rx, APEX_RX_RING_LEN);
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
  }
  else if (huart->Instance == USART2)
  {
    s_repl_rx_head = 0;
    s_repl_rx_tail = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_repl_rx, REPL_RX_RING_LEN);
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
  }
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == APEX_BUTTON_GPIO_PIN)
  {
    /* Button: a convenience "advance" — kick off the auto walk if idle. The
     * main loop reads run state; setting the step here is a single-word write.
     */
    if (s_run_step == RUN_IDLE)
    {
      s_run_dev = 0;
      s_run_step_ms = HAL_GetTick();
      if (s_run_step_ms == 0) s_run_step_ms = 1;
      s_run_step = RUN_WAIT_DISCOVERY; /* wait for a device, then walk */
    }
  }
}

/* ======================================================================== */
/* Init                                                                      */
/* ======================================================================== */

static void print_banner(void)
{
  vcp("\r\n");
  vcp("=========================================================\r\n");
  vcp(" APEX host emulator  (NUCLEO-G071RB)\r\n");
  vcp(" sysclk=%u Hz   APEX=USART1 115200   REPL=this VCP\r\n",
      (unsigned)HAL_RCC_GetSysClockFreq());
  vcp(" Type 'help' for commands.\r\n");
  vcp("=========================================================\r\n");
}

void apex_host_app_init(void)
{
  /* Motor-current DAC: start at 0 V (motor idle). */
  HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
  HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0);

  /* Core host. Grant every interface so no device is rejected for asking. */
  apex_host_cfg_t hcfg = {0};
  hcfg.supported_interfaces =
      APEX_INTERFACE_FLAG_I2C | APEX_INTERFACE_FLAG_GPIO |
      APEX_INTERFACE_FLAG_USB | APEX_INTERFACE_FLAG_CVBS;
  hcfg.host_state_period_ms = 1000u; /* §3.2.5 floor */
  hcfg.tx = on_core_tx;
  hcfg.on_device_event = on_core_device_event;
  hcfg.on_phys_update = on_phys_update; /* v1: unsolicited/queried PHYS_INFO */
  apex_host_init(&s_host, &hcfg);
  apex_host_set_flight_state(&s_host, s_flight_state);

  /* Activation host — auto-registers the ACTIVATION class handler with the
   * core. */
  apex_activation_host_hooks_t ahooks = {0};
  ahooks.on_capability = on_act_capability;
  ahooks.on_status = on_act_status;
  ahooks.on_ack = on_act_ack;
  ahooks.on_display_text = on_act_display_text; /* v1: replaces PRECOND_INFO */
  apex_activation_host_init(&s_acthost, &s_host, &ahooks);

  /* Start both RX rings. */
  s_apex_rx_head = s_apex_rx_tail = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_apex_rx, APEX_RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);

  s_repl_rx_head = s_repl_rx_tail = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_repl_rx, REPL_RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);

  print_banner();
  vcp("apex> ");
}

/* ======================================================================== */
/* Main tick                                                                 */
/* ======================================================================== */

void apex_host_app_tick(void)
{
  const uint32_t now_ms = HAL_GetTick();

  drain_apex_rx(now_ms);
  drain_repl_rx();
  run_tick(now_ms);

  if (s_auto) auto_fire_preconditions();
  recompute_outputs();

  apex_host_tick(&s_host, now_ms);

  /* Periodic link-diagnostic snapshot. Off by default (it buries the protocol
   * and OSD logs); `diag on` enables the 2 s auto-print, `diag` prints one. */
  static uint32_t s_diag_ms;
  if (s_diag_on && (uint32_t)(now_ms - s_diag_ms) >= 2000u)
  {
    s_diag_ms = now_ms;
    repl_async_begin(); /* async context: preserve the operator's input line */
    print_diag(now_ms);
    repl_async_end();
  }

  /* LED heartbeat: 1 Hz so we can see the board is alive. */
  HAL_GPIO_WritePin(APEX_LED_GPIO_PORT,
                    APEX_LED_GPIO_PIN,
                    ((now_ms / 500u) & 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ======================================================================== */
/* APEX transport                                                            */
/* ======================================================================== */

static void on_core_tx(void* user, const uint8_t* bytes, size_t n)
{
  (void)user;
  if (n == 0 || bytes == NULL) return;
  HAL_UART_Transmit(&huart1, (uint8_t*)bytes, (uint16_t)n, 50);
}

static void drain_apex_rx(uint32_t now_ms)
{
  uint16_t head = s_apex_rx_head;
  if (head == s_apex_rx_tail) return;

  g_apex_rx_total +=
      (head > s_apex_rx_tail)
          ? (uint32_t)(head - s_apex_rx_tail)
          : (uint32_t)(APEX_RX_RING_LEN - s_apex_rx_tail + head);

  /* Tap: snapshot the up-to-32 most-recent raw bytes (ending at head) so the
   * diag can hexdump what we're actually receiving — valid COBS frames have a
   * 0x00 delimiter; garbage/baud-error looks like high-entropy noise. */
  {
    uint16_t avail = (head >= s_apex_rx_tail)
                         ? (uint16_t)(head - s_apex_rx_tail)
                         : (uint16_t)(APEX_RX_RING_LEN - s_apex_rx_tail + head);
    uint16_t take = avail > sizeof g_rxtap ? (uint16_t)sizeof g_rxtap : avail;
    uint16_t start =
        (uint16_t)((head + APEX_RX_RING_LEN - take) % APEX_RX_RING_LEN);
    for (uint16_t i = 0; i < take; i++)
      g_rxtap[i] = s_apex_rx[(start + i) % APEX_RX_RING_LEN];
    g_rxtap_len = (uint8_t)take;
  }

  if (head > s_apex_rx_tail)
  {
    apex_host_feed_rx(&s_host,
                      &s_apex_rx[s_apex_rx_tail],
                      (size_t)(head - s_apex_rx_tail),
                      now_ms);
  }
  else
  {
    apex_host_feed_rx(&s_host,
                      &s_apex_rx[s_apex_rx_tail],
                      (size_t)(APEX_RX_RING_LEN - s_apex_rx_tail),
                      now_ms);
    if (head > 0)
    {
      apex_host_feed_rx(&s_host, &s_apex_rx[0], (size_t)head, now_ms);
    }
  }
  s_apex_rx_tail = head;
}

/* ======================================================================== */
/* Device-table helpers                                                      */
/* ======================================================================== */

static tracked_dev_t* dev_lookup(uint8_t device_id)
{
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    if (s_devs[i].in_use && s_devs[i].device_id == device_id) return &s_devs[i];
  }
  return NULL;
}

static tracked_dev_t* dev_get_or_alloc(uint8_t device_id)
{
  tracked_dev_t* d = dev_lookup(device_id);
  if (d) return d;
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    if (!s_devs[i].in_use)
    {
      memset(&s_devs[i], 0, sizeof(s_devs[i]));
      s_devs[i].in_use = true;
      s_devs[i].device_id = device_id;
      return &s_devs[i];
    }
  }
  return NULL; /* table full */
}

static tracked_dev_t* first_connected(void)
{
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    if (s_devs[i].in_use && s_devs[i].has_cap) return &s_devs[i];
  }
  return NULL;
}

/* ======================================================================== */
/* Activation-host hooks                                                     */
/* ======================================================================== */

static void on_core_device_event(void* user,
                                 uint8_t device_id,
                                 apex_device_status_t status)
{
  (void)user;
  repl_async_begin();
  vcp("[host] device %u -> %s\r\n", device_id, dev_status_name(status));
  if (status == APEX_DEV_STATUS_FAULT || status == APEX_DEV_STATUS_EXPENDED)
  {
    /* Keep the slot for inspection but stop re-arming preconditions. */
    tracked_dev_t* d = dev_lookup(device_id);
    if (d) d->start_sent_mask = 0;
  }
  repl_async_end();
}

static void on_act_capability(void* user,
                              uint8_t device_id,
                              const apex_activation_capability_t* cap)
{
  (void)user;
  tracked_dev_t* d = dev_get_or_alloc(device_id);
  repl_async_begin();
  if (!d)
  {
    vcp("[host] device table full; ignoring dev %u\r\n", device_id);
    repl_async_end();
    return;
  }

  d->has_cap = true;
  d->cap = *cap;
  d->n_precond = cap->n_preconditions;
  d->start_sent_mask = 0; /* fresh session */

  vcp("[host] CAPABILITY from dev %u\r\n", device_id);
  vcp("       uuid=");
  for (int i = 0; i < 16; i++) vcp("%02x", cap->payload_type_uuid[i]);
  vcp("\r\n       preconditions=%u trigger_sources=%u\r\n",
      cap->n_preconditions,
      cap->n_trigger_sources);

  for (uint8_t i = 0; i < cap->n_host_conditions; i++)
  {
    const apex_activation_host_condition_binding_t* b =
        &cap->host_conditions[i];
    vcp("       host-cond: precond %u <- %s (param=%u auto=%u)\r\n",
        b->precondition_idx,
        host_cond_name(b->host_condition),
        b->condition_param,
        b->auto_trigger);
  }
  for (uint8_t i = 0; i < cap->n_gpio_bindings; i++)
  {
    const apex_activation_gpio_map_t* g = &cap->gpio_bindings[i];
    vcp("       gpio-bind: precond %u <- Pin %u (active_%s)\r\n",
        g->precondition_idx,
        g->pin,
        g->active_high ? "high" : "low");
  }
  /* v1 §6.3 optional timing tail: worst-case enable/disable durations. */
  if (cap->enable_time_ms || cap->disable_time_ms)
    vcp("       timing: enable=%ums disable=%ums\r\n",
        cap->enable_time_ms, cap->disable_time_ms);

  /* v1 §6.7: declare our display real estate. The device then pushes
   * DISPLAY_TEXT (advisory OSD strings) at its own cadence — surfaced via
   * on_act_display_text — replacing the v0 host-pulled PRECOND_INFO exchange. */
  apex_activation_host_send_display_info(&s_acthost, device_id,
                                         32u /* char_limit */,
                                         2u /* banner lines */);
  repl_async_end();
}

static void on_act_status(void* user,
                          uint8_t device_id,
                          const apex_activation_status_t* st)
{
  (void)user;
  tracked_dev_t* d = dev_get_or_alloc(device_id);
  if (!d) return;

  bool state_changed = !(d->state == st->state) || (d->n_precond == 0);
  d->state = st->state;
  d->n_precond = st->n_preconditions;
  d->activations_remaining = st->activations_remaining;
  for (uint8_t i = 0;
       i < st->n_preconditions && i < APEX_ACTIVATION_MAX_PRECONDITIONS;
       i++)
  {
    d->precond_states[i] = st->precondition_states[i];
  }

  /* Log on every state change; preconditions inline so the walk is visible. */
  if (state_changed)
  {
    repl_async_begin();
    vcp("[host] dev %u STATUS state=%s remaining=%u",
        device_id,
        act_state_name(st->state),
        st->activations_remaining);
    if (st->fault_flags) vcp(" fault=0x%04x", st->fault_flags);
    for (uint8_t i = 0; i < st->n_preconditions; i++)
    {
      vcp(" p%u=%s", i, precond_state_name(st->precondition_states[i]));
    }
    vcp("\r\n");
    repl_async_end();
  }
}

static void on_act_ack(void* user,
                       uint8_t device_id,
                       const apex_activation_ack_t* ack)
{
  (void)user;
  repl_async_begin();
  vcp("[host] dev %u ACK cmd=%u -> %s (state=%s)\r\n",
      device_id,
      ack->acked_command,
      ack_result_name(ack->result),
      act_state_name(ack->current_state));
  repl_async_end();
}

/* Map a DISPLAY_TEXT target byte to a compact OSD storage slot: precondition
 * lines 0x00..0x0F -> 0..15, banner lines 0xF0..0xFE -> 16..30; -1 if reserved. */
static int osd_target_slot(uint8_t target)
{
  if (target <= APEX_ACT_DISPLAY_TARGET_PRECOND_MAX) return (int)target;
  if (target >= APEX_ACT_DISPLAY_TARGET_BANNER_MIN &&
      target <= APEX_ACT_DISPLAY_TARGET_BANNER_MAX)
    return (int)APEX_ACT_DISPLAY_N_PRECOND_TARGETS +
           (int)(target - APEX_ACT_DISPLAY_TARGET_BANNER_MIN);
  return -1;
}

/* v1 §6.8: advisory DISPLAY_TEXT pushed by the device. `text` is NOT
 * NUL-terminated (points into the frame buffer); `target` is a precondition
 * line (0x00..0x0F) or a banner line (0xF0..0xFE); text_len 0 = target cleared.
 * We stash the latest per target (so `osd` can snapshot the current OSD) and
 * log it as it arrives. */
static void on_act_display_text(void* user,
                                uint8_t device_id,
                                uint8_t target,
                                const char* text,
                                size_t text_len)
{
  (void)user;
  /* get_or_alloc, not lookup: a device re-enumerating already-validated re-pushes
   * its OSD the instant it reconnects, which can arrive before we've processed
   * its CAPABILITY/STATUS — allocate the slot here so no OSD line is dropped. */
  tracked_dev_t* d = dev_get_or_alloc(device_id);
  int slot = osd_target_slot(target);
  if (d && slot >= 0)
  {
    size_t n = (text && text_len) ? text_len : 0u;
    if (n > APEX_ACT_DISPLAY_CHAR_LIMIT_DEFAULT) n = APEX_ACT_DISPLAY_CHAR_LIMIT_DEFAULT;
    if (n) memcpy(d->osd[slot], text, n);
    d->osd[slot][n] = '\0'; /* empty string when cleared */
  }
  repl_async_begin();
  vcp("[host] dev %u DISPLAY_TEXT target=0x%02x \"%.*s\"\r\n",
      device_id, target, (int)text_len, (text && text_len) ? text : "");
  repl_async_end();
}

/* v1 §3.2.10: a device's PHYS_INFO (config-time query reply or unsolicited
 * in-flight update) decoded into host order. */
static void on_phys_update(void* user,
                           uint8_t device_id,
                           const apex_phys_t* phys)
{
  (void)user;
  repl_async_begin();
  vcp("[host] dev %u PHYS mass=%ug cg=(%d,%d,%d)mm I=(%ld,%ld,%ld)g.cm2\r\n",
      device_id, phys->mass_grams,
      phys->cg_offset_x_mm, phys->cg_offset_y_mm, phys->cg_offset_z_mm,
      (long)phys->ixx, (long)phys->iyy, (long)phys->izz);
  repl_async_end();
}

/* ======================================================================== */
/* Host-condition evaluation + auto-start                                    */
/* ======================================================================== */

/* Is the named host condition currently satisfied by the emulated airframe? */
static bool host_condition_met(uint8_t cond, uint16_t param)
{
  switch (cond)
  {
    case APEX_ACT_PRECOND_PROPS_ON_GROUND:
      return s_armed;
    case APEX_ACT_PRECOND_PROPS_WITH_THROTTLE:
    {
      uint8_t thr = (param > 0u) ? (uint8_t)param : 1u;
      return s_armed && (s_throttle_pct >= thr);
    }
    case APEX_ACT_PRECOND_PROPS_ON_FLYING:
      return s_flight_state == APEX_FLIGHT_STATE_PROPS_ON_FLYING;
    default:
      /* HOVER / ALT_* / GPS_FIX / CUSTOM aren't evaluable from this simple
       * model — operator fires them by hand with `start`. */
      return false;
  }
}

/* For each connected device, fire START_PRECONDITION when a precondition's
 * host-condition becomes satisfied (and the device declared auto_trigger). */
static void auto_fire_preconditions(void)
{
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    tracked_dev_t* d = &s_devs[i];
    if (!d->in_use || !d->has_cap) continue;

    for (uint8_t j = 0; j < d->cap.n_host_conditions; j++)
    {
      const apex_activation_host_condition_binding_t* b =
          &d->cap.host_conditions[j];
      uint8_t idx = b->precondition_idx;
      if (idx >= APEX_ACTIVATION_MAX_PRECONDITIONS) continue;

      bool met = host_condition_met(b->host_condition, b->condition_param);
      uint16_t bit = (uint16_t)(1u << idx);

      if (!met)
      {
        d->start_sent_mask &= (uint16_t)~bit;
        continue;
      }
      if (!b->auto_trigger) continue; /* host would prompt the operator */
      if (d->start_sent_mask & bit) continue; /* already fired this arming */

      uint8_t pstate = (idx < d->n_precond) ? d->precond_states[idx]
                                            : APEX_PRECOND_NOT_STARTED;
      if (pstate == APEX_PRECOND_NOT_STARTED)
      {
        repl_async_begin();
        vcp("[host] %s met -> START_PRECONDITION dev %u precond %u\r\n",
            host_cond_name(b->host_condition),
            d->device_id,
            idx);
        repl_async_end();
        apex_activation_host_start_precondition(&s_acthost, d->device_id, idx);
        d->start_sent_mask |= bit;
      }
    }
  }
}

/* ======================================================================== */
/* Output drive: connector GPIO lines + analog out (PWM)                     */
/* ======================================================================== */

static void drive_conn_pin(uint8_t pin_num, bool level)
{
  GPIO_PinState s = level ? GPIO_PIN_SET : GPIO_PIN_RESET;
  if (pin_num == APEX_ACTIVATION_GPIO_PIN3)
  {
    HAL_GPIO_WritePin(APEX_GPIO_PIN3_PORT, APEX_GPIO_PIN3_PIN, s);
  }
  else if (pin_num == APEX_ACTIVATION_GPIO_PIN4)
  {
    HAL_GPIO_WritePin(APEX_GPIO_PIN4_PORT, APEX_GPIO_PIN4_PIN, s);
  }
}

/* Recompute the two connector discrete lines from device GPIO bindings: assert
 * a line (at its declared active level) while the precondition it backs has its
 * host-condition satisfied or is already Running. Manual `gpio` overrides win.
 */
static void recompute_outputs(void)
{
  /* desired[k]: should pin (k==0 -> Pin3, k==1 -> Pin4) be at its active level?
   */
  bool want_active[2] = {false, false};
  bool active_high[2] = {true, true};
  bool any_binding[2] = {false, false};

  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    tracked_dev_t* d = &s_devs[i];
    if (!d->in_use || !d->has_cap) continue;

    for (uint8_t g = 0; g < d->cap.n_gpio_bindings; g++)
    {
      const apex_activation_gpio_map_t* gb = &d->cap.gpio_bindings[g];
      int k = (gb->pin == APEX_ACTIVATION_GPIO_PIN3)   ? 0
              : (gb->pin == APEX_ACTIVATION_GPIO_PIN4) ? 1
                                                       : -1;
      if (k < 0) continue;
      any_binding[k] = true;
      active_high[k] = gb->active_high;

      /* Does this precondition's host-condition hold (or is it Running)? */
      bool cond_holds = false;
      for (uint8_t j = 0; j < d->cap.n_host_conditions; j++)
      {
        if (d->cap.host_conditions[j].precondition_idx == gb->precondition_idx)
        {
          cond_holds =
              host_condition_met(d->cap.host_conditions[j].host_condition,
                                 d->cap.host_conditions[j].condition_param);
          break;
        }
      }
      bool running =
          (gb->precondition_idx < d->n_precond) &&
          (d->precond_states[gb->precondition_idx] == APEX_PRECOND_RUNNING);
      if (cond_holds || running) want_active[k] = true;
    }
  }

  const uint8_t pin_num[2] = {APEX_ACTIVATION_GPIO_PIN3,
                              APEX_ACTIVATION_GPIO_PIN4};
  for (int k = 0; k < 2; k++)
  {
    if (s_gpio_manual[k])
    {
      drive_conn_pin(pin_num[k], s_gpio_manual_level[k]);
    }
    else if (any_binding[k])
    {
      /* logic level = active level when asserted, else the opposite. */
      bool level = want_active[k] ? active_high[k] : !active_high[k];
      drive_conn_pin(pin_num[k], level);
    }
    else
    {
      drive_conn_pin(pin_num[k], false); /* idle low when nothing uses it */
    }
  }

  update_aout();
}

/* Current-sense line voltage (mV) for the present power draw: the
 * offset-amp + sense-resistor model V = 300 mV + 0.5 mV/W. */
static uint16_t aout_model_mv(void)
{
  uint32_t mv = AOUT_OFFSET_MV +
                (uint32_t)s_power_w * AOUT_MV_PER_W_NUM / AOUT_MV_PER_W_DEN;
  return (uint16_t)(mv > AOUT_VREF_MV ? AOUT_VREF_MV : mv);
}

static void update_aout(void)
{
  uint16_t count;
  if (s_aout_manual)
  {
    count = s_aout_manual_count;
  }
  else
  {
    /* Auto: current-sense line follows the emulated power draw. */
    count = (uint16_t)((uint32_t)aout_model_mv() * AOUT_FULL_COUNT / AOUT_VREF_MV);
  }
  HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, count);
}

static uint16_t aout_count_to_mv(uint16_t count)
{
  return (uint16_t)((uint32_t)count * AOUT_VREF_MV / AOUT_FULL_COUNT);
}

/* ======================================================================== */
/* Flight-stage control                                                      */
/* ======================================================================== */

static void push_host_state(void)
{
  apex_host_set_flight_state(&s_host, s_flight_state);
  apex_host_send_host_state(&s_host); /* immediate, in addition to the 1 Hz */
}

/* Set the airframe to a logical stage and broadcast the new HOST_STATE. */
static void apply_stage(const char* name)
{
  /* Manual GPIO overrides are cleared whenever the stage changes, so the
   * auto-drive logic takes back over. */
  s_gpio_manual[0] = s_gpio_manual[1] = false;

  if (strcmp(name, "standby") == 0)
  {
    s_armed = false;
    s_throttle_pct = 0;
    s_power_w = POWER_STANDBY_W;
    s_flight_state = APEX_FLIGHT_STATE_STANDBY;
  }
  else if (strcmp(name, "gnd") == 0)
  {
    s_armed = true;
    s_throttle_pct = 0;
    s_power_w = POWER_GND_W;
    s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_GND;
  }
  else if (strcmp(name, "throttle") == 0)
  {
    s_armed = true;
    if (s_throttle_pct == 0) s_throttle_pct = HOST_APP_DEFAULT_THROTTLE;
    s_power_w = POWER_THROTTLE_W;
    s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_GND;
  }
  else if (strcmp(name, "flying") == 0)
  {
    s_armed = true;
    if (s_throttle_pct == 0) s_throttle_pct = HOST_APP_DEFAULT_THROTTLE;
    s_power_w = POWER_FLYING_W;
    s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_FLYING;
  }
  else
  {
    vcp("unknown stage '%s' (standby|gnd|throttle|flying)\r\n", name);
    return;
  }

  push_host_state();
  recompute_outputs();
  vcp("[stage] %s: armed=%u throttle=%u%% flight=%s\r\n",
      name,
      s_armed,
      s_throttle_pct,
      flight_state_name(s_flight_state));
}

/* ======================================================================== */
/* `run` — hands-free conformance walk                                       */
/* ======================================================================== */

static void run_tick(uint32_t now_ms)
{
  if (s_run_step == RUN_IDLE) return;

  /* Time-gated steps advance after RUN_STEP_MS; the wait steps poll device
   * state with a timeout. s_run_step_ms == 0 means "act now". */
  bool elapsed = (s_run_step_ms != 0) &&
                 ((uint32_t)(now_ms - s_run_step_ms) >= RUN_STEP_MS);

  tracked_dev_t* target =
      (s_run_dev != 0) ? dev_lookup(s_run_dev) : first_connected();

  switch (s_run_step)
  {
    case RUN_WAIT_DISCOVERY:
      /* Don't start the walk until a device has actually registered (sent its
       * CAPABILITY). Discovery is asynchronous and can lag a fresh boot by a
       * second or two; walking blind here is what made earlier runs report a
       * spurious "dev absent". 15 s ceiling so a truly-absent device still ends. */
      if (target)
      {
        repl_async_begin();
        vcp("[run] device %u present (state=%s) -> starting walk\r\n",
            target->device_id, act_state_name(target->state));
        repl_async_end();
        s_run_step = RUN_STANDBY;
        s_run_step_ms = 0;
      }
      else if (s_run_step_ms != 0 &&
               (uint32_t)(now_ms - s_run_step_ms) >= 15000u)
      {
        repl_async_begin();
        vcp("[run] no device discovered after 15 s; aborting\r\n");
        repl_async_end();
        s_run_step = RUN_IDLE;
      }
      break;

    case RUN_STANDBY:
      repl_async_begin();
      vcp("[run] === conformance walk start ===\r\n");
      apply_stage("standby");
      repl_async_end();
      s_run_step = RUN_GND;
      s_run_step_ms = now_ms ? now_ms : 1;
      break;

    case RUN_GND:
      if (!elapsed) break;
      repl_async_begin();
      apply_stage("gnd");
      repl_async_end();
      s_run_step = RUN_THROTTLE;
      s_run_step_ms = now_ms ? now_ms : 1;
      break;

    case RUN_THROTTLE:
      if (!elapsed) break;
      repl_async_begin();
      apply_stage("throttle");
      repl_async_end();
      s_run_step = RUN_FLYING;
      s_run_step_ms = now_ms ? now_ms : 1;
      break;

    case RUN_FLYING:
      if (!elapsed) break;
      repl_async_begin();
      apply_stage("flying");
      repl_async_end();
      s_run_step = RUN_WAIT_READY;
      s_run_step_ms = now_ms ? now_ms : 1;
      break;

    case RUN_WAIT_READY:
      if (target && target->state == APEX_ACTIVATION_STATE_READY)
      {
        repl_async_begin();
        vcp("[run] dev %u READY -> SET_ENABLED\r\n", target->device_id);
        repl_async_end();
        apex_activation_host_set_enabled(&s_acthost, target->device_id);
        s_run_step = RUN_WAIT_ENABLED;
        s_run_step_ms = now_ms ? now_ms : 1;
      }
      else if ((uint32_t)(now_ms - s_run_step_ms) >= RUN_WAIT_MS)
      {
        repl_async_begin();
        vcp("[run] timeout waiting for READY (dev %s, state=%s)\r\n",
            target ? "stuck" : "absent",
            target ? act_state_name(target->state) : "-");
        repl_async_end();
        s_run_step = RUN_DONE;
      }
      break;

    case RUN_WAIT_ENABLED:
      if (target && target->state == APEX_ACTIVATION_STATE_ENABLED)
      {
        repl_async_begin();
        vcp("[run] dev %u ENABLED -> TRIGGER\r\n", target->device_id);
        repl_async_end();
        apex_activation_host_trigger(&s_acthost, target->device_id);
        s_run_step = RUN_DONE;
        s_run_step_ms = now_ms ? now_ms : 1;
      }
      else if ((uint32_t)(now_ms - s_run_step_ms) >= RUN_WAIT_MS)
      {
        repl_async_begin();
        vcp("[run] timeout waiting for ENABLED (state=%s)\r\n",
            target ? act_state_name(target->state) : "-");
        repl_async_end();
        s_run_step = RUN_DONE;
      }
      break;

    case RUN_DONE:
      repl_async_begin();
      vcp("[run] === walk complete ===\r\n");
      repl_async_end();
      s_run_step = RUN_IDLE;
      break;

    default:
      s_run_step = RUN_IDLE;
      break;
  }
}

/* ======================================================================== */
/* REPL                                                                      */
/* ======================================================================== */

static bool parse_u32(const char* s, uint32_t* out)
{
  if (!s || !*s) return false;
  uint32_t v = 0;
  for (const char* p = s; *p; p++)
  {
    if (*p < '0' || *p > '9') return false;
    v = v * 10u + (uint32_t)(*p - '0');
  }
  *out = v;
  return true;
}

#define MAX_ARGS 6
static int tokenize(char* line, char* argv[], int max)
{
  int argc = 0;
  char* p = line;
  while (*p && argc < max)
  {
    while (*p == ' ' || *p == '\t') p++;
    if (!*p) break;
    argv[argc++] = p;
    while (*p && *p != ' ' && *p != '\t') p++;
    if (*p) *p++ = '\0';
  }
  return argc;
}

static void print_help(void)
{
  vcp("commands:\r\n"
      "  help                       this list\r\n"
      "  status                     host model + discovered devices\r\n");
  vcp("  stage <standby|gnd|throttle|flying>   set logical flight stage\r\n"
      "  arm | disarm               toggle FC armed\r\n");
  vcp("  throttle <pct>             set throttle 0..100\r\n"
      "  power <W>                  set motor power draw (current-sense line)\r\n");
  vcp("  flight <unknown|standby|gnd|flying|fault>   raw HOST_STATE\r\n"
      "  gpio <3|4> <0|1>           manually drive a connector line\r\n");
  vcp("  aout <mV> | aout raw <code> | aout auto   motor-current line\r\n"
      "                             (DAC1_OUT1 PA4, 0.3V+0.5mV/W; 'dac' alias)\r\n");
  vcp("  start <dev> <idx>          send START_PRECONDITION\r\n"
      "  enable <dev> | disable <dev> | trigger <dev>\r\n");
  vcp("  display <dev>              send HOST_DISPLAY_INFO (OSD real estate)\r\n"
      "  phys <dev>                 request PHYS_INFO (mass + inertia)\r\n");
  vcp("  osd [dev]                  show latest OSD strings (DISPLAY_TEXT)\r\n"
      "  diag [on|off]              link diag: snapshot, or toggle 2 s auto\r\n");
  vcp("  auto <on|off>              autonomous host-condition firing\r\n");
  vcp("  run [dev]                  hands-free full-stage walk\r\n"
      "  reset                      back to STANDBY / disarmed\r\n");
}

/* Link-diagnostic snapshot (raw APEX RX, framer stats, host slots, RX tap). No
 * async bracketing here — the periodic caller in the tick wraps it; the `diag`
 * command runs synchronously and lets dispatch print the trailing prompt. */
static void print_diag(uint32_t now_ms)
{
  uint8_t n = 0;
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
    if (s_devs[i].in_use) n++;
  vcp("[diag] apex_rx=%lu devs=%u core=%u | u1.RxState=0x%lx dma_ndtr=%lu/%u\r\n",
      (unsigned long)g_apex_rx_total, n,
      (unsigned)apex_host_device_count(&s_host),
      (unsigned long)huart1.RxState,
      (unsigned long)__HAL_DMA_GET_COUNTER(&hdma_usart1_rx),
      (unsigned)APEX_RX_RING_LEN);
  vcp("[diag] framer: ok=%lu cobs=%lu crc=%lu ver=%lu len=%lu\r\n",
      (unsigned long)s_host.framer.frames_ok,
      (unsigned long)s_host.framer.frames_dropped_cobs,
      (unsigned long)s_host.framer.frames_dropped_crc,
      (unsigned long)s_host.framer.frames_dropped_version,
      (unsigned long)s_host.framer.frames_dropped_length);
  vcp("[diag] slots:");
  for (int si = 0; si < APEX_HOST_MAX_DEVICES; si++)
  {
    const apex_host_device_slot_t* sl = &s_host.devices[si];
    if (sl->device_id != APEX_DEVICE_ID_UNASSIGNED)
      vcp(" [id=%u %s rx_age=%lums]", sl->device_id,
          dev_status_name(sl->status),
          (unsigned long)(now_ms - sl->last_rx_ms));
  }
  vcp("\r\n");
  vcp("[diag] rx_raw[%u]:", g_rxtap_len);
  for (uint8_t i = 0; i < g_rxtap_len; i++) vcp(" %02x", g_rxtap[i]);
  vcp("\r\n");
}

/* Snapshot the latest OSD strings a device has pushed via DISPLAY_TEXT. */
static void print_osd(uint8_t device_id)
{
  tracked_dev_t* d = dev_lookup(device_id);
  if (!d || !d->in_use)
  {
    vcp("osd: dev %u not tracked\r\n", device_id);
    return;
  }
  vcp("osd dev %u:\r\n", device_id);
  bool any = false;
  for (uint8_t i = 0; i < APEX_ACT_DISPLAY_N_PRECOND_TARGETS; i++)
  {
    if (d->osd[i][0])
    {
      vcp("  precond %u (0x%02x): \"%s\"\r\n", i, i, d->osd[i]);
      any = true;
    }
  }
  for (uint8_t i = 0; i < APEX_ACT_DISPLAY_N_BANNER_TARGETS; i++)
  {
    uint8_t slot = (uint8_t)(APEX_ACT_DISPLAY_N_PRECOND_TARGETS + i);
    if (d->osd[slot][0])
    {
      vcp("  banner %u (0x%02x): \"%s\"\r\n", i,
          (unsigned)(APEX_ACT_DISPLAY_TARGET_BANNER_MIN + i), d->osd[slot]);
      any = true;
    }
  }
  if (!any) vcp("  (no OSD text received yet)\r\n");
}

static void print_status(void)
{
  uint16_t mv = s_aout_manual ? aout_count_to_mv(s_aout_manual_count)
                              : aout_model_mv();

  vcp("host: armed=%u throttle=%u%% flight=%s auto=%s\r\n",
      s_armed,
      s_throttle_pct,
      flight_state_name(s_flight_state),
      s_auto ? "on" : "off");
  vcp("power: %u W (takeoff >= %u W -> %s)\r\n",
      s_power_w, TAKEOFF_POWER_W,
      (s_power_w >= TAKEOFF_POWER_W) ? "ABOVE" : "below");
  vcp("aout: %s %umV (PA4 DAC, sense model 0.3V + 0.5mV/W)  gpio: Pin3=%s Pin4=%s\r\n",
      s_aout_manual ? "manual" : "auto",
      mv,
      s_gpio_manual[0] ? (s_gpio_manual_level[0] ? "1*" : "0*") : "auto",
      s_gpio_manual[1] ? (s_gpio_manual_level[1] ? "1*" : "0*") : "auto");

  bool any = false;
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    tracked_dev_t* d = &s_devs[i];
    if (!d->in_use) continue;
    any = true;
    vcp("dev %u: state=%s remaining=%u preconds=%u\r\n",
        d->device_id,
        act_state_name(d->state),
        d->activations_remaining,
        d->n_precond);
    for (uint8_t j = 0; j < d->n_precond; j++)
    {
      vcp("       p%u=%s\r\n", j, precond_state_name(d->precond_states[j]));
    }
  }
  if (!any) vcp("dev:  (none discovered yet)\r\n");
}

static void dispatch_line(char* line)
{
  char* argv[MAX_ARGS];
  int argc = tokenize(line, argv, MAX_ARGS);
  if (argc == 0)
  {
    vcp("apex> ");
    return;
  }

  const char* cmd = argv[0];
  uint32_t a = 0, b = 0;

  if (strcmp(cmd, "help") == 0)
  {
    print_help();
  }
  else if (strcmp(cmd, "status") == 0)
  {
    print_status();
  }
  else if (strcmp(cmd, "stage") == 0 && argc >= 2)
  {
    apply_stage(argv[1]);
  }
  else if (strcmp(cmd, "arm") == 0)
  {
    s_armed = true;
    vcp("armed\r\n");
  }
  else if (strcmp(cmd, "disarm") == 0)
  {
    s_armed = false;
    vcp("disarmed\r\n");
  }
  else if (strcmp(cmd, "throttle") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    s_throttle_pct = (a > 100u) ? 100u : (uint8_t)a;
    vcp("throttle=%u%%\r\n", s_throttle_pct);
  }
  else if (strcmp(cmd, "power") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    s_power_w = (a > 60000u) ? 60000u : (uint16_t)a;
    vcp("power=%u W -> current-sense %umV (takeoff >= %u W: %s)\r\n",
        s_power_w, aout_model_mv(), TAKEOFF_POWER_W,
        (s_power_w >= TAKEOFF_POWER_W) ? "ABOVE" : "below");
  }
  else if (strcmp(cmd, "flight") == 0 && argc >= 2)
  {
    if (strcmp(argv[1], "unknown") == 0)
      s_flight_state = APEX_FLIGHT_STATE_UNKNOWN;
    else if (strcmp(argv[1], "standby") == 0)
      s_flight_state = APEX_FLIGHT_STATE_STANDBY;
    else if (strcmp(argv[1], "gnd") == 0)
      s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_GND;
    else if (strcmp(argv[1], "flying") == 0)
      s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_FLYING;
    else if (strcmp(argv[1], "fault") == 0)
      s_flight_state = APEX_FLIGHT_STATE_FAULT;
    else
    {
      vcp("bad flight state\r\n");
      goto prompt;
    }
    push_host_state();
    vcp("flight=%s\r\n", flight_state_name(s_flight_state));
  }
  else if (strcmp(cmd, "gpio") == 0 && argc >= 3 && parse_u32(argv[1], &a) &&
           parse_u32(argv[2], &b))
  {
    int k = (a == 3) ? 0 : (a == 4) ? 1 : -1;
    if (k < 0)
    {
      vcp("pin must be 3 or 4\r\n");
      goto prompt;
    }
    s_gpio_manual[k] = true;
    s_gpio_manual_level[k] = (b != 0);
    drive_conn_pin((uint8_t)a, s_gpio_manual_level[k]);
    vcp("gpio Pin%u=%u (manual)\r\n", (unsigned)a, s_gpio_manual_level[k]);
  }
  else if ((strcmp(cmd, "aout") == 0 || strcmp(cmd, "dac") == 0) && argc >= 2)
  {
    if (strcmp(argv[1], "auto") == 0)
    {
      s_aout_manual = false;
      vcp("aout auto (current-sense model, power-linked)\r\n");
    }
    else if (strcmp(argv[1], "raw") == 0 && argc >= 3 && parse_u32(argv[2], &a))
    {
      s_aout_manual = true;
      s_aout_manual_count =
          (a > AOUT_FULL_COUNT) ? AOUT_FULL_COUNT : (uint16_t)a;
      vcp("aout raw code=%u/%u (%umV)\r\n",
          s_aout_manual_count,
          (unsigned)AOUT_FULL_COUNT,
          aout_count_to_mv(s_aout_manual_count));
    }
    else if (parse_u32(argv[1], &a))
    {
      uint32_t mv = (a > AOUT_VREF_MV) ? AOUT_VREF_MV : a;
      s_aout_manual = true;
      s_aout_manual_count = (uint16_t)(mv * AOUT_FULL_COUNT / AOUT_VREF_MV);
      vcp("aout=%lumV (code %u/%u)\r\n",
          (unsigned long)mv,
          s_aout_manual_count,
          (unsigned)AOUT_FULL_COUNT);
    }
    else
    {
      vcp("usage: aout <mV> | aout raw <code> | aout auto | aout scale "
          "<mV>\r\n");
    }
  }
  else if (strcmp(cmd, "start") == 0 && argc >= 3 && parse_u32(argv[1], &a) &&
           parse_u32(argv[2], &b))
  {
    vcp("START_PRECONDITION dev %lu precond %lu\r\n",
        (unsigned long)a,
        (unsigned long)b);
    apex_activation_host_start_precondition(&s_acthost, (uint8_t)a, (uint8_t)b);
  }
  else if (strcmp(cmd, "enable") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("SET_ENABLED dev %lu\r\n", (unsigned long)a);
    apex_activation_host_set_enabled(&s_acthost, (uint8_t)a);
  }
  else if (strcmp(cmd, "disable") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("SET_DISABLED dev %lu\r\n", (unsigned long)a);
    apex_activation_host_set_disabled(&s_acthost, (uint8_t)a);
  }
  else if (strcmp(cmd, "trigger") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("TRIGGER dev %lu\r\n", (unsigned long)a);
    apex_activation_host_trigger(&s_acthost, (uint8_t)a);
  }
  else if (strcmp(cmd, "display") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("HOST_DISPLAY_INFO dev %lu (char_limit=32 banners=2)\r\n",
        (unsigned long)a);
    apex_activation_host_send_display_info(&s_acthost, (uint8_t)a, 32u, 2u);
  }
  else if (strcmp(cmd, "phys") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("PHYS_REQUEST dev %lu\r\n", (unsigned long)a);
    apex_host_request_phys(&s_host, (uint8_t)a);
  }
  else if (strcmp(cmd, "osd") == 0)
  {
    if (argc >= 2 && parse_u32(argv[1], &a))
    {
      print_osd((uint8_t)a);
    }
    else
    {
      bool any = false;
      for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
        if (s_devs[i].in_use) { print_osd(s_devs[i].device_id); any = true; }
      if (!any) vcp("osd: no devices tracked\r\n");
    }
  }
  else if (strcmp(cmd, "diag") == 0)
  {
    if (argc >= 2 && strcmp(argv[1], "on") == 0)
    {
      s_diag_on = true;
      vcp("diag periodic on (2 s)\r\n");
    }
    else if (argc >= 2 && strcmp(argv[1], "off") == 0)
    {
      s_diag_on = false;
      vcp("diag periodic off\r\n");
    }
    else
    {
      print_diag(HAL_GetTick()); /* one-shot snapshot */
    }
  }
  else if (strcmp(cmd, "auto") == 0 && argc >= 2)
  {
    s_auto = (strcmp(argv[1], "on") == 0);
    vcp("auto firing %s\r\n", s_auto ? "on" : "off");
  }
  else if (strcmp(cmd, "run") == 0)
  {
    s_run_dev = (argc >= 2 && parse_u32(argv[1], &a)) ? (uint8_t)a : 0;
    s_run_step = RUN_WAIT_DISCOVERY;
    s_run_step_ms = HAL_GetTick();
    if (s_run_step_ms == 0) s_run_step_ms = 1;
    vcp("run started (target dev %s); waiting for discovery...\r\n",
        s_run_dev ? "set" : "first");
    /* run_tick's own output is bracketed (repl_async_*), so fall through to a
     * normal prompt rather than leaving the line bare until discovery. */
  }
  else if (strcmp(cmd, "loopback") == 0)
  {
    /* USART1 self-test. Jumper THIS board's PC4<->PC5, then run `loopback`.
     * Transmit a known pattern out USART1_TX and watch the RX DMA counter.
     *   NDTR moves  -> this board's USART1 TX+RX+pins are all good, so the
     *                  fault is the cross-board wire or the OTHER board's pin.
     *   NDTR frozen -> this board's own USART1 pin path is dead (solder
     *                  bridge / wrong pin / AF not reaching the pad). */
    static const uint8_t pat[16] = {
      'A','P','E','X','L','O','O','P','B','A','C','K','\r','\n',0xAA,0x55};
    uint32_t ndtr_before = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    HAL_UART_Transmit(&huart1, (uint8_t *)pat, sizeof pat, 50);
    HAL_Delay(5);
    uint32_t ndtr_after = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    uint32_t got = (ndtr_before >= ndtr_after)
                       ? (ndtr_before - ndtr_after)
                       : (ndtr_before + APEX_RX_RING_LEN - ndtr_after);
    vcp("loopback: sent %u, rx-dma captured %lu (ndtr %lu->%lu) -> USART1 %s\r\n",
        (unsigned)sizeof pat, (unsigned long)got,
        (unsigned long)ndtr_before, (unsigned long)ndtr_after,
        got ? "PINS OK (fault is the wire or the other board)"
            : "DEAD on THIS board (solder bridge / pin)");
  }
  else if (strcmp(cmd, "reset") == 0)
  {
    s_aout_manual = false;
    s_auto = true;
    s_run_step = RUN_IDLE;
    apply_stage("standby");
  }
  else
  {
    vcp("unknown/!args: '%s' (try 'help')\r\n", cmd);
  }

prompt:
  vcp("apex> ");
}

static void drain_repl_rx(void)
{
  uint16_t head = s_repl_rx_head;
  while (s_repl_rx_tail != head)
  {
    uint8_t c = s_repl_rx[s_repl_rx_tail];
    s_repl_rx_tail = (uint16_t)((s_repl_rx_tail + 1u) % REPL_RX_RING_LEN);

    if (c == '\r' || c == '\n')
    {
      vcp_bytes("\r\n", 2);
      s_line[s_line_len] = '\0';
      if (s_line_len > 0)
      {
        dispatch_line(s_line);
      }
      else
      {
        vcp("apex> ");
      }
      s_line_len = 0;
    }
    else if (c == 0x08 || c == 0x7f)
    { /* backspace / DEL */
      if (s_line_len > 0)
      {
        s_line_len--;
        vcp_bytes("\b \b", 3);
      }
    }
    else if (c >= 0x20 && c < 0x7f)
    { /* printable */
      if (s_line_len < REPL_LINE_MAX - 1u)
      {
        s_line[s_line_len++] = (char)c;
        vcp_bytes((const char*)&c, 1); /* echo */
      }
    }
    /* other control bytes ignored */
  }
}
