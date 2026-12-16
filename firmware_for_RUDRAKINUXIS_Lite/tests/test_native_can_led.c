/**
 ******************************************************************************
 * @file           : test_native_can_led.c
 * @brief          : Native host C verification suite directly compiling and
 *                   executing Core/Src/canfd_interface.c and
 *                   Core/Src/safety_supervisor.c under MSVC with mocked STM32G4
 *                   FDCAN/TIM/GPIO registers.
 ******************************************************************************
 */

#define _CRT_SECURE_NO_WARNINGS
#define UNIT_TEST_HOST 1

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*============================================================================*/
/*                    MINIMAL STM32G4 HAL / LL HOST MOCKS                     */
/*============================================================================*/

typedef enum {
  HAL_OK = 0,
  HAL_ERROR = 1,
  HAL_BUSY = 2,
  HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

#define ENABLE 1U
#define DISABLE 0U

#define FDCAN_CCCR_INIT (1U << 0)

typedef struct {
  volatile uint32_t CCCR;
  volatile uint32_t IR;
} FDCAN_GlobalTypeDef;

static FDCAN_GlobalTypeDef mock_fdcan1_regs = {0};
#define FDCAN1 (&mock_fdcan1_regs)

#define FDCAN_CLOCK_DIV1 0U
#define FDCAN_FRAME_CLASSIC 0U
#define FDCAN_FRAME_FD_BRS 3U
#define FDCAN_MODE_NORMAL 0U
#define FDCAN_MODE_BUS_MONITORING 2U
#define FDCAN_MODE_INTERNAL_LOOPBACK 3U
#define FDCAN_TX_FIFO_OPERATION 0U
#define FDCAN_STANDARD_ID 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_OFF 0U
#define FDCAN_BRS_ON 0x00100000U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_FD_CAN 0x00200000U
#define FDCAN_NO_TX_EVENTS 0U
#define FDCAN_FILTER_RANGE 0U
#define FDCAN_FILTER_TO_RXFIFO0 1U
#define FDCAN_REJECT 2U
#define FDCAN_FILTER_REMOTE 0U
#define FDCAN_RX_FIFO0 0x40U
#define FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST (1U << 3)
#define HAL_FDCAN_ERROR_NONE 0U

#define FDCAN_DLC_BYTES_0 0U
#define FDCAN_DLC_BYTES_2 2U
#define FDCAN_DLC_BYTES_3 3U
#define FDCAN_DLC_BYTES_8 8U
#define FDCAN_DLC_BYTES_12 9U
#define FDCAN_DLC_BYTES_64 15U

typedef struct {
  uint32_t ClockDivider;
  uint32_t FrameFormat;
  uint32_t Mode;
  uint32_t AutoRetransmission;
  uint32_t TransmitPause;
  uint32_t ProtocolException;
  uint32_t NominalPrescaler;
  uint32_t NominalSyncJumpWidth;
  uint32_t NominalTimeSeg1;
  uint32_t NominalTimeSeg2;
  uint32_t DataPrescaler;
  uint32_t DataSyncJumpWidth;
  uint32_t DataTimeSeg1;
  uint32_t DataTimeSeg2;
  uint32_t StdFiltersNbr;
  uint32_t ExtFiltersNbr;
  uint32_t TxFifoQueueMode;
} FDCAN_InitTypeDef;

typedef struct {
  FDCAN_GlobalTypeDef *Instance;
  FDCAN_InitTypeDef Init;
} FDCAN_HandleTypeDef;

typedef struct {
  uint32_t IdType;
  uint32_t FilterIndex;
  uint32_t FilterType;
  uint32_t FilterConfig;
  uint32_t FilterID1;
  uint32_t FilterID2;
} FDCAN_FilterTypeDef;

typedef struct {
  uint32_t Identifier;
  uint32_t IdType;
  uint32_t TxFrameType;
  uint32_t DataLength;
  uint32_t ErrorStateIndicator;
  uint32_t BitRateSwitch;
  uint32_t FDFormat;
  uint32_t TxEventFifoControl;
  uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;

typedef struct {
  uint32_t Identifier;
  uint32_t IdType;
  uint32_t RxFrameType;
  uint32_t DataLength;
} FDCAN_RxHeaderTypeDef;

typedef struct {
  uint32_t LastErrorCode;
  uint32_t DataLastErrorCode;
  uint32_t Activity;
  uint32_t ErrorPassive;
  uint32_t Warning;
  uint32_t BusOff;
  uint32_t RxESIflag;
  uint32_t RxBRSflag;
  uint32_t RxFDFflag;
  uint32_t ProtocolException;
  uint32_t TDCvalue;
} FDCAN_ProtocolStatusTypeDef;

typedef struct {
  uint32_t TxErrorCnt;
  uint32_t RxErrorCnt;
  uint32_t RxErrorPassive;
  uint32_t ErrorLogging;
} FDCAN_ErrorCountersTypeDef;

#define CLEAR_BIT(REG, BIT) ((REG) &= ~(BIT))
#define __HAL_FDCAN_GET_FLAG(h, f) (((h)->Instance->IR & (f)) != 0U)
#define __HAL_FDCAN_CLEAR_FLAG(h, f) ((h)->Instance->IR &= ~(f))

/* Mock Hardware Queues & State */
static uint32_t mock_tick_ms = 0U;
static uint32_t mock_hw_tx_free = 3U;
static uint32_t mock_hw_tx_count = 0U;
static FDCAN_TxHeaderTypeDef mock_last_tx_hdr;
static uint8_t mock_last_tx_data[64];

typedef struct {
  FDCAN_RxHeaderTypeDef hdr;
  uint8_t data[64];
} mock_rx_slot_t;

static mock_rx_slot_t mock_rx_fifo[16];
static uint32_t mock_rx_head = 0U;
static uint32_t mock_rx_tail = 0U;
static FDCAN_ProtocolStatusTypeDef mock_psr = {0};
static FDCAN_ErrorCountersTypeDef mock_ecr = {0};
static uint32_t mock_hal_err = 0U;
static uint32_t mock_active_mode = FDCAN_MODE_NORMAL;

static uint32_t HAL_GetTick(void) { return mock_tick_ms; }

static void mock_push_rx(uint32_t id, uint32_t dlc, const uint8_t *data) {
  mock_rx_slot_t *s = &mock_rx_fifo[mock_rx_head & 15U];
  memset(s, 0, sizeof(*s));
  s->hdr.Identifier = id;
  s->hdr.IdType = FDCAN_STANDARD_ID;
  s->hdr.RxFrameType = FDCAN_DATA_FRAME;
  s->hdr.DataLength = dlc;
  if (data) {
    memcpy(s->data, data, 64);
  }
  mock_rx_head++;
}

static HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h) {
  mock_active_mode = h->Init.Mode;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_FDCAN_DeInit(FDCAN_HandleTypeDef *h) {
  (void)h;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h,
                                                const FDCAN_FilterTypeDef *f) {
  (void)h;
  (void)f;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,
                                                      uint32_t a, uint32_t b,
                                                      uint32_t c, uint32_t d) {
  (void)h;
  (void)a;
  (void)b;
  (void)c;
  (void)d;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) {
  h->Instance->CCCR &= ~FDCAN_CCCR_INIT;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h) {
  h->Instance->CCCR |= FDCAN_CCCR_INIT;
  return HAL_OK;
}
static uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h) {
  (void)h;
  return mock_hw_tx_free;
}
static HAL_StatusTypeDef
HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                              const FDCAN_TxHeaderTypeDef *hdr,
                              const uint8_t *data) {
  (void)h;
  if (mock_hw_tx_free == 0U) {
    return HAL_ERROR;
  }
  mock_hw_tx_free--;
  mock_hw_tx_count++;
  mock_last_tx_hdr = *hdr;
  memcpy(mock_last_tx_data, data, 64);

  /* In Internal Loopback mode, mirror transmitted frame straight into RX FIFO0
   */
  if (mock_active_mode == FDCAN_MODE_INTERNAL_LOOPBACK) {
    mock_push_rx(hdr->Identifier, hdr->DataLength, data);
  }
  return HAL_OK;
}
static uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h,
                                             uint32_t fifo) {
  (void)h;
  (void)fifo;
  return mock_rx_head - mock_rx_tail;
}
static HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,
                                                uint32_t fifo,
                                                FDCAN_RxHeaderTypeDef *hdr,
                                                uint8_t *data) {
  (void)h;
  (void)fifo;
  if (mock_rx_head == mock_rx_tail) {
    return HAL_ERROR;
  }
  mock_rx_slot_t *s = &mock_rx_fifo[mock_rx_tail & 15U];
  *hdr = s->hdr;
  memcpy(data, s->data, 64);
  mock_rx_tail++;
  return HAL_OK;
}
static HAL_StatusTypeDef
HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef *h,
                            FDCAN_ProtocolStatusTypeDef *p) {
  (void)h;
  *p = mock_psr;
  return HAL_OK;
}
static HAL_StatusTypeDef
HAL_FDCAN_GetErrorCounters(const FDCAN_HandleTypeDef *h,
                           FDCAN_ErrorCountersTypeDef *e) {
  (void)h;
  *e = mock_ecr;
  return HAL_OK;
}
static uint32_t HAL_FDCAN_GetError(const FDCAN_HandleTypeDef *h) {
  (void)h;
  return mock_hal_err;
}

/* Mock Safety Supervisor hardware dependencies */
#define CURRENT_MAX_PEAK_A 45.0f
#define CURRENT_SW_OCP_LIMIT_A 55.0f
#define CURRENT_SW_OCP_PERSIST_MS 5U
#define VBUS_OVP_THRESHOLD_V 26.5f
#define VBUS_UVLO_THRESHOLD_V 18.0f
#define TEMP_DERATING_START_C 85.0f
#define TEMP_CRITICAL_SHUTDOWN_C 105.0f
#define ROTOR_LOCK_TIMEOUT_MS 250U
#define THROTTLE_SIGNAL_TIMEOUT_MS 100U
#define NTC_NOMINAL_RESISTANCE_OHMS 10000.0f
#define NTC_NOMINAL_TEMP_KELVIN 298.15f
#define NTC_BETA_COEFFICIENT 3950.0f
#define NTC_PULLUP_RESISTOR_OHMS 10000.0f
#define ADC_FULL_SCALE_COUNTS 4095.0f
#define ADC_IDX_NTC 4U

static volatile uint16_t g_adc_regular_buffer[6] = {2000, 0, 0, 0, 2048, 0};
static int mock_led_green = 0;
static int mock_led_blue = 0;
static uint32_t mock_tim1_brk_flag = 0;
#define TIM1 NULL
static uint32_t LL_TIM_IsActiveFlag_BRK(void *t) {
  (void)t;
  return mock_tim1_brk_flag;
}
static void LL_TIM_ClearFlag_BRK(void *t) {
  (void)t;
  mock_tim1_brk_flag = 0;
}
#define LED1_GREEN_ON()                                                        \
  do {                                                                         \
    mock_led_green = 1;                                                        \
  } while (0)
#define LED1_GREEN_OFF()                                                       \
  do {                                                                         \
    mock_led_green = 0;                                                        \
  } while (0)
#define LED2_BLUE_ON()                                                         \
  do {                                                                         \
    mock_led_blue = 1;                                                         \
  } while (0)
#define LED2_BLUE_OFF()                                                        \
  do {                                                                         \
    mock_led_blue = 0;                                                         \
  } while (0)

typedef struct {
  struct {
    float alpha;
    float beta;
  } i_alphabeta;
  struct {
    float omega_elec_rad_s;
  } smo;
  float v_bus;
  float board_temp_c;
  float max_iq_allowed_a;
  float target_iq_a;
  bool is_armed;
  int state;
} mock_foc_t;
#define FOC_STATE_DISARMED 2
#define FOC_STATE_FAULT 7
static mock_foc_t g_foc = {.v_bus = 22.2f, .state = FOC_STATE_DISARMED};
static void FOC_Core_Fault_Trip(mock_foc_t *f) {
  f->is_armed = false;
  f->state = FOC_STATE_FAULT;
}
static void FOC_Core_Disarm(mock_foc_t *f) {
  f->is_armed = false;
  if (f->state != FOC_STATE_FAULT)
    f->state = FOC_STATE_DISARMED;
}

static struct {
  uint32_t last_packet_time_ms;
} g_dshot = {0};

/* Directly compile the literal C modules under test */
#include "../Core/Inc/canfd_interface.h"
#include "../Core/Src/canfd_interface.c"

#include "../Core/Inc/safety_supervisor.h"
#include "../Core/Src/safety_supervisor.c"

/* Mock chained 16-bit timers to verify double-read anti-tear timestamp logic */
static uint16_t mock_tim3_seq[4] = {0};
static uint16_t mock_tim4_seq[4] = {0};
static int mock_tim_idx = 0;
static uint32_t read_chained_timestamp_test(void) {
  uint32_t tim_hi, tim_lo;
  do {
    tim_hi = mock_tim4_seq[mock_tim_idx];
    tim_lo = mock_tim3_seq[mock_tim_idx];
    mock_tim_idx++;
  } while (tim_hi != mock_tim4_seq[mock_tim_idx]);
  return (tim_hi << 16U) | tim_lo;
}

static int g_passed = 0;
static int g_failed = 0;

static void check(const char *name, bool cond) {
  if (cond) {
    printf("  [PASS] %s\n", name);
    g_passed++;
  } else {
    printf("  [FAIL] %s\n", name);
    g_failed++;
  }
}

int main(void) {
  printf("\n=== Native C Verification: CANFD + LED FSM + Chained Timestamp "
         "===\n\n");

  /* 1. TX Ring Buffer & Overflow + Flush */
  check("CANFD_Init succeeds", CANFD_Init() == HAL_OK && g_can.is_online);
  mock_hw_tx_free = 0U; /* Simulate full hardware FIFO */
  bool all_queued = true;
  for (int i = 0; i < CANFD_TX_FIFO_SIZE; i++) {
    if (CANFD_TransmitTelemetry(24.0f, (float)i, 5000.0f, 40.0f, 0x03U) !=
        HAL_OK) {
      all_queued = false;
    }
  }
  check("TX ring buffer holds full 16 frames when HW FIFO busy",
        all_queued && CANFD_GetTxQueueCount() == CANFD_TX_FIFO_SIZE);

  bool extra_rejected =
      (CANFD_TransmitTelemetry(24.0f, 1.0f, 0.0f, 40.0f, 0U) == HAL_ERROR);
  check("17th frame dropped cleanly with tx_ovfs == 1",
        extra_rejected && g_can.stats.tx_ovfs == 1U);

  mock_hw_tx_free = 2U;
  CANFD_Poll();
  check("CANFD_Poll flushes 2 slots, leaves 14 queued",
        g_can.stats.tx_msgs == 2U && CANFD_GetTxQueueCount() == 14U);

  mock_hw_tx_free = 16U;
  CANFD_Poll();
  check("CANFD_Poll drains all remaining 14 frames",
        g_can.stats.tx_msgs == 16U && CANFD_GetTxQueueCount() == 0U);

  /* 2. Bus-Off Recovery & Error Stats + RX FIFO0 Loss */
  mock_tick_ms = 200U;
  mock_fdcan1_regs.CCCR |= FDCAN_CCCR_INIT;
  mock_fdcan1_regs.IR |= FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST;
  mock_psr.Warning = 1U;
  mock_psr.ErrorPassive = 1U;
  mock_psr.BusOff = 1U;
  mock_ecr.TxErrorCnt = 248U;
  mock_ecr.RxErrorCnt = 130U;
  CANFD_Poll();
  check("Bus-Off detected, stats captured, CCCR.INIT cleared for recovery",
        g_can.stats.bus_off_active && g_can.stats.bus_off_events == 1U &&
            g_can.stats.bus_off_recoveries == 1U &&
            (mock_fdcan1_regs.CCCR & FDCAN_CCCR_INIT) == 0U &&
            g_can.stats.rx_ovfs == 1U && g_can.stats.last_tec == 248U &&
            g_can.stats.last_rec == 130U);

  /* Clear Bus-Off and verify normal flush resumes */
  mock_psr.BusOff = 0U;
  mock_tick_ms = 350U;
  CANFD_Poll();
  check("Bus-Off clears cleanly after recovery", !g_can.stats.bus_off_active);

  /* 3. Multi-frame RX Drain + DLC check + Config dispatch */
  uint8_t bad_short[64] = {0x10, 0x27};
  uint8_t good_thr[64] = {0x88, 0x13, 0x01}; /* 5000 -> 0.50 throttle, arm=1 */
  uint8_t cfg_req[64] = {CAN_CFG_OP_REQ_TELEMETRY};
  mock_push_rx(CAN_ID_THROTTLE_CMD, FDCAN_DLC_BYTES_2, bad_short);
  mock_push_rx(CAN_ID_THROTTLE_CMD, FDCAN_DLC_BYTES_3, good_thr);
  mock_push_rx(CAN_ID_CONFIG_CMD, FDCAN_DLC_BYTES_2, cfg_req);
  bool rx_ok = CANFD_Process_Rx();
  check("Multi-frame RX drains 3 frames, rejects short DLC, decodes throttle & "
        "config",
        rx_ok && g_can.stats.rx_msgs == 3U && g_can.stats.rx_errs == 1U &&
            fabsf(g_can.target_throttle - 0.5f) < 0.001f &&
            g_can.arm_commanded && g_can.config_telemetry_req);

  /* 4. Loopback Self-Test, Listen-Only & Classic CAN Downgrade */
  check("Internal Loopback Self-Test passes and restores Normal mode",
        CANFD_RunLoopbackSelfTest() && g_can.op_mode == CANFD_OP_MODE_NORMAL);

  check("Listen-Only blocks TX queueing",
        CANFD_SetMode(CANFD_OP_MODE_LISTEN_ONLY) == HAL_OK &&
            CANFD_TransmitTelemetry(24.0f, 1.0f, 100.0f, 35.0f, 0U) ==
                HAL_ERROR);

  check("Classic CAN preset downgrades FD/BRS flags cleanly",
        CANFD_SetMode(CANFD_OP_MODE_NORMAL) == HAL_OK &&
            CANFD_SetBitratePreset(CANFD_BITRATE_CLASSIC_1M) == HAL_OK &&
            CANFD_TransmitTelemetry(24.0f, 1.0f, 100.0f, 35.0f, 0U) == HAL_OK &&
            mock_last_tx_hdr.FDFormat == FDCAN_CLASSIC_CAN &&
            mock_last_tx_hdr.BitRateSwitch == FDCAN_BRS_OFF);

  /* 5. Non-Blocking LED State Machine & Rollover Safety */
  mock_tick_ms = 0xFFFFFFF0U;
  Safety_Supervisor_Init();
  Safety_LED_TriggerPulse(SAFETY_LED_GREEN, SAFETY_LED_MODE_BLINK_FAST, 120U);

  /* Step across uint32_t tick rollover (0xFFFFFFF0 -> 0x00000090) */
  int green_toggles = 0;
  int prev_green = -1;
  for (int ms = 0; ms < 130; ms++) {
    mock_tick_ms++;
    Safety_Supervisor_Task_1kHz();
    if (ms < 120) {
      if (prev_green != -1 && prev_green != mock_led_green) {
        green_toggles++;
      }
      prev_green = mock_led_green;
    }
  }
  check(
      "Activity LED blinks across 32-bit tick rollover and reverts to solid ON",
      green_toggles >= 2 && mock_led_green == 1 &&
          g_safety.leds[SAFETY_LED_GREEN].pulse_remaining_ms == 0U);

  /* 6. Chained Timer Double-Read Anti-Tear Check */
  /* Read 1: TIM4=1, TIM3=0xFFFF -> rollover -> Read 2: TIM4=2, TIM3=0x0001 ->
   * Read 3: TIM4=2 */
  mock_tim4_seq[0] = 1U;
  mock_tim3_seq[0] = 0xFFFFU;
  mock_tim4_seq[1] = 2U;
  mock_tim3_seq[1] = 0x0001U;
  mock_tim4_seq[2] = 2U;
  mock_tim3_seq[2] = 0x0001U;
  mock_tim_idx = 0;
  uint32_t ts = read_chained_timestamp_test();
  check("Chained 32-bit timer double-read prevents torn MSB/LSB rollover",
        ts == 0x00020001UL);

  printf("\nResults: %d PASSED, %d FAILED\n\n", g_passed, g_failed);
  return (g_failed == 0) ? 0 : 1;
}
