/**
 ******************************************************************************
 * @file           : canfd_interface.c
 * @brief          : High-speed CAN FD / DroneCAN communication interface.
 *                   1 Mbps nominal / 5 Mbps data bit rate with BRS,
 *                   command parsing, and high-rate telemetry broadcast.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 RUDRAKINUXIS Project.
 * All rights reserved.
 *
 ******************************************************************************
 */

#include "canfd_interface.h"

/* Global CAN FD Controller Instance */
canfd_interface_t g_can;

/* Health check & Bus-Off recovery cadence */
#define CANFD_HEALTH_POLL_INTERVAL_MS (100U)
#define CANFD_BUSOFF_RECOVER_DELAY_MS (100U)
#define CANFD_SELFTEST_TIMEOUT_MS (10U)

typedef struct {
  const char *name;
  uint32_t frame_format;
  uint32_t nom_prescaler;
  uint32_t nom_sjw;
  uint32_t nom_tseg1;
  uint32_t nom_tseg2;
  uint32_t data_prescaler;
  uint32_t data_sjw;
  uint32_t data_tseg1;
  uint32_t data_tseg2;
} canfd_bitrate_cfg_t;

/*
 * Precalculated 170 MHz FDCAN Bit Timings (Sample Point = (1 + 12) / 17
 * = 76.47%):
 *  - 1M / 5M BRS  : Nom 170M / 10 / 17 = 1.0 Mbps, Data 170M / 2 / 17 = 5.0
 * Mbps
 *  - 1M / 2M BRS  : Nom 170M / 10 / 17 = 1.0 Mbps, Data 170M / 5 / 17 = 2.0
 * Mbps
 *  - 500k / 2M BRS: Nom 170M / 20 / 17 = 500 kbps, Data 170M / 5 / 17 = 2.0
 * Mbps
 *  - Classic 1M   : Nom 170M / 10 / 17 = 1.0 Mbps
 *  - Classic 500k : Nom 170M / 20 / 17 = 500 kbps
 */
static const canfd_bitrate_cfg_t s_bitrate_presets[CANFD_BITRATE_PRESET_COUNT] =
    {[CANFD_BITRATE_1M_5M_BRS] = {"1M/5M BRS", FDCAN_FRAME_FD_BRS, 10U, 4U, 12U,
                                  4U, 2U, 4U, 12U, 4U},
     [CANFD_BITRATE_1M_2M_BRS] = {"1M/2M BRS", FDCAN_FRAME_FD_BRS, 10U, 4U, 12U,
                                  4U, 5U, 4U, 12U, 4U},
     [CANFD_BITRATE_500K_2M_BRS] = {"500k/2M BRS", FDCAN_FRAME_FD_BRS, 20U, 4U,
                                    12U, 4U, 5U, 4U, 12U, 4U},
     [CANFD_BITRATE_CLASSIC_1M] = {"Classic 1M", FDCAN_FRAME_CLASSIC, 10U, 4U,
                                   12U, 4U, 10U, 4U, 12U, 4U},
     [CANFD_BITRATE_CLASSIC_500K] = {"Classic 500k", FDCAN_FRAME_CLASSIC, 20U,
                                     4U, 12U, 4U, 20U, 4U, 12U, 4U}};

static uint32_t CANFD_MapOpMode(canfd_op_mode_t mode) {
  switch (mode) {
  case CANFD_OP_MODE_LISTEN_ONLY:
    return FDCAN_MODE_BUS_MONITORING;
  case CANFD_OP_MODE_LOOPBACK:
    return FDCAN_MODE_INTERNAL_LOOPBACK;
  case CANFD_OP_MODE_NORMAL:
  default:
    return FDCAN_MODE_NORMAL;
  }
}

static HAL_StatusTypeDef CANFD_ApplyHardwareConfig(void) {
  canfd_bitrate_preset_t preset = g_can.bitrate_preset;
  if (preset >= CANFD_BITRATE_PRESET_COUNT) {
    preset = CANFD_BITRATE_1M_5M_BRS;
  }
  const canfd_bitrate_cfg_t *cfg = &s_bitrate_presets[preset];

  g_can.hfdcan.Instance = FDCAN1;
  g_can.hfdcan.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  g_can.hfdcan.Init.FrameFormat = cfg->frame_format;
  g_can.hfdcan.Init.Mode = CANFD_MapOpMode(g_can.op_mode);
  g_can.hfdcan.Init.AutoRetransmission = ENABLE;
  g_can.hfdcan.Init.TransmitPause = DISABLE;
  g_can.hfdcan.Init.ProtocolException = DISABLE;

  g_can.hfdcan.Init.NominalPrescaler = cfg->nom_prescaler;
  g_can.hfdcan.Init.NominalSyncJumpWidth = cfg->nom_sjw;
  g_can.hfdcan.Init.NominalTimeSeg1 = cfg->nom_tseg1;
  g_can.hfdcan.Init.NominalTimeSeg2 = cfg->nom_tseg2;

  g_can.hfdcan.Init.DataPrescaler = cfg->data_prescaler;
  g_can.hfdcan.Init.DataSyncJumpWidth = cfg->data_sjw;
  g_can.hfdcan.Init.DataTimeSeg1 = cfg->data_tseg1;
  g_can.hfdcan.Init.DataTimeSeg2 = cfg->data_tseg2;

  g_can.hfdcan.Init.StdFiltersNbr = 1U;
  g_can.hfdcan.Init.ExtFiltersNbr = 0U;
  g_can.hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;

  HAL_StatusTypeDef status = HAL_FDCAN_Init(&g_can.hfdcan);
  if (status != HAL_OK) {
    return status;
  }

  /* Route command & self-test IDs [0x200..0x203] into RX FIFO 0 */
  FDCAN_FilterTypeDef filter_config = {0};
  filter_config.IdType = FDCAN_STANDARD_ID;
  filter_config.FilterIndex = 0U;
  filter_config.FilterType = FDCAN_FILTER_RANGE;
  filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter_config.FilterID1 = CAN_ID_THROTTLE_CMD;
  filter_config.FilterID2 = CAN_ID_SELFTEST_CMD;

  status = HAL_FDCAN_ConfigFilter(&g_can.hfdcan, &filter_config);
  if (status != HAL_OK) {
    return status;
  }

  status =
      HAL_FDCAN_ConfigGlobalFilter(&g_can.hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                   FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
  if (status != HAL_OK) {
    return status;
  }

  status = HAL_FDCAN_Start(&g_can.hfdcan);
  g_can.is_online = (status == HAL_OK);

  return status;
}

uint8_t CANFD_DlcToBytes(uint32_t dlc_code) {
  static const uint8_t dlc_table[16] = {0U, 1U,  2U,  3U,  4U,  5U,  6U,  7U,
                                        8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

  /* HAL FDCAN_DLC_BYTES_x constants are shifted or unshifted depending on
   * register; mask low nibble */
  uint32_t code =
      (dlc_code > 0x0FU) ? ((dlc_code >> 16U) & 0x0FU) : (dlc_code & 0x0FU);
  return dlc_table[code];
}

uint16_t CANFD_GetTxQueueCount(void) {
  return (uint16_t)(g_can.tx_head - g_can.tx_tail);
}

const char *CANFD_GetBitratePresetName(canfd_bitrate_preset_t preset) {
  if (preset >= CANFD_BITRATE_PRESET_COUNT) {
    return "UNKNOWN";
  }
  return s_bitrate_presets[preset].name;
}

const char *CANFD_GetModeName(canfd_op_mode_t mode) {
  switch (mode) {
  case CANFD_OP_MODE_NORMAL:
    return "NORMAL";
  case CANFD_OP_MODE_LISTEN_ONLY:
    return "LISTEN_ONLY";
  case CANFD_OP_MODE_LOOPBACK:
    return "LOOPBACK";
  default:
    return "UNKNOWN";
  }
}

void CANFD_InstallCallbacks(canfd_rx_callback_t rx_cb,
                            canfd_tx_callback_t tx_cb,
                            canfd_err_callback_t err_cb) {
  g_can.rx_cb = rx_cb;
  g_can.tx_cb = tx_cb;
  g_can.err_cb = err_cb;
}

/**
 * @brief  Initializes FDCAN1 in CAN FD mode (1 Mbps nominal, 5 Mbps data bit
 * rate). Calculates exact bit timings for 170 MHz peripheral clock.
 */
HAL_StatusTypeDef CANFD_Init(void) {
  memset(&g_can, 0, sizeof(canfd_interface_t));
  g_can.op_mode = CANFD_OP_MODE_NORMAL;
  g_can.bitrate_preset = CANFD_BITRATE_1M_5M_BRS;

  return CANFD_ApplyHardwareConfig();
}

/**
 * @brief  Queues an arbitrary CAN / CAN FD frame into the software TX ring
 * buffer.
 */
bool CANFD_QueueTx(const FDCAN_TxHeaderTypeDef *header, const uint8_t *data) {
  if (!g_can.is_online || (header == NULL)) {
    return false;
  }

  /* Bus Monitoring (listen-only) cannot transmit frames */
  if (g_can.op_mode == CANFD_OP_MODE_LISTEN_ONLY) {
    return false;
  }

  if ((uint16_t)(g_can.tx_head - g_can.tx_tail) >= CANFD_TX_FIFO_SIZE) {
    g_can.stats.tx_ovfs++;
    return false;
  }

  uint16_t slot = g_can.tx_head & CANFD_TX_FIFO_MASK;
  canfd_tx_frame_t *frame = &g_can.tx_fifo[slot];
  frame->header = *header;

  /* Enforce Classic CAN compatibility when active preset is Classic CAN */
  canfd_bitrate_preset_t active_preset =
      (g_can.bitrate_preset < CANFD_BITRATE_PRESET_COUNT)
          ? g_can.bitrate_preset
          : CANFD_BITRATE_1M_5M_BRS;
  if (s_bitrate_presets[active_preset].frame_format == FDCAN_FRAME_CLASSIC) {
    frame->header.FDFormat = FDCAN_CLASSIC_CAN;
    frame->header.BitRateSwitch = FDCAN_BRS_OFF;
    if (CANFD_DlcToBytes(frame->header.DataLength) > 8U) {
      frame->header.DataLength = FDCAN_DLC_BYTES_8;
    }
  }

  uint8_t copy_len = CANFD_DlcToBytes(frame->header.DataLength);
  if (copy_len > 64U) {
    copy_len = 64U;
  }
  memset(frame->data, 0, sizeof(frame->data));
  if ((data != NULL) && (copy_len > 0U)) {
    memcpy(frame->data, data, copy_len);
  }

  g_can.tx_head++;
  return true;
}

/**
 * @brief  Flushes queued TX frames into FDCAN hardware TX FIFO/Queue.
 */
uint16_t CANFD_FlushTx(void) {
  if (!g_can.is_online || g_can.stats.bus_off_active) {
    return 0U;
  }

  uint16_t sent = 0U;
  while ((g_can.tx_tail != g_can.tx_head) &&
         (HAL_FDCAN_GetTxFifoFreeLevel(&g_can.hfdcan) > 0U)) {
    uint16_t slot = g_can.tx_tail & CANFD_TX_FIFO_MASK;
    canfd_tx_frame_t *frame = &g_can.tx_fifo[slot];

    if (HAL_FDCAN_AddMessageToTxFifoQ(&g_can.hfdcan, &frame->header,
                                      frame->data) != HAL_OK) {
      g_can.stats.tx_errs++;
      break;
    }

    g_can.tx_tail++;
    g_can.tx_packet_count++;
    g_can.stats.tx_msgs++;
    g_can.last_tx_time_ms = HAL_GetTick();
    sent++;

    if (g_can.tx_cb != NULL) {
      g_can.tx_cb(frame->header.Identifier,
                  CANFD_DlcToBytes(frame->header.DataLength));
    }
  }

  return sent;
}

/**
 * @brief  Periodic CAN service routine: flushes TX FIFO, tracks
 * errors/overflows, and triggers STM32G4 Bus-Off recovery when PSR.BO is
 * asserted.
 */
void CANFD_Poll(void) {
  if (!g_can.is_online) {
    return;
  }

  /* 1. Flush any software-buffered frames into hardware FIFO */
  (void)CANFD_FlushTx();

  /* 2. Check for RX FIFO0 hardware message-lost overflow */
  if (__HAL_FDCAN_GET_FLAG(&g_can.hfdcan, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) !=
      0U) {
    __HAL_FDCAN_CLEAR_FLAG(&g_can.hfdcan, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    g_can.stats.rx_ovfs++;
  }

  /* 3. Periodic protocol health & error counter sampling */
  uint32_t now_ms = HAL_GetTick();
  if ((now_ms - g_can.last_health_check_ms) < CANFD_HEALTH_POLL_INTERVAL_MS) {
    return;
  }
  g_can.last_health_check_ms = now_ms;

  FDCAN_ProtocolStatusTypeDef psr = {0};
  FDCAN_ErrorCountersTypeDef ecr = {0};
  if (HAL_FDCAN_GetProtocolStatus(&g_can.hfdcan, &psr) == HAL_OK) {
    g_can.stats.last_lec = (uint8_t)psr.LastErrorCode;
    g_can.stats.last_data_lec = (uint8_t)psr.DataLastErrorCode;

    bool warn_now = (psr.Warning != 0U);
    bool passive_now = (psr.ErrorPassive != 0U);
    bool busoff_now = (psr.BusOff != 0U);

    if (warn_now && !g_can.stats.error_warning_active) {
      g_can.stats.error_warning_events++;
    }
    if (passive_now && !g_can.stats.error_passive_active) {
      g_can.stats.error_passive_events++;
    }
    if (busoff_now && !g_can.stats.bus_off_active) {
      g_can.stats.bus_off_events++;
    }

    g_can.stats.error_warning_active = warn_now;
    g_can.stats.error_passive_active = passive_now;
    g_can.stats.bus_off_active = busoff_now;

    /* STM32G4 FDCAN requires software clearing CCCR.INIT to begin 129*11
     * recessive bit Bus-Off recovery */
    if (busoff_now && ((now_ms - g_can.last_busoff_recover_ms) >=
                       CANFD_BUSOFF_RECOVER_DELAY_MS)) {
      g_can.last_busoff_recover_ms = now_ms;
      CLEAR_BIT(g_can.hfdcan.Instance->CCCR, FDCAN_CCCR_INIT);
      g_can.stats.bus_off_recoveries++;
    }
  }

  if (HAL_FDCAN_GetErrorCounters(&g_can.hfdcan, &ecr) == HAL_OK) {
    g_can.stats.last_tec = (uint8_t)ecr.TxErrorCnt;
    g_can.stats.last_rec = (uint8_t)ecr.RxErrorCnt;
  }

  uint32_t err_flags = HAL_FDCAN_GetError(&g_can.hfdcan);
  g_can.stats.last_error_flags = err_flags;

  if ((err_flags != HAL_FDCAN_ERROR_NONE) || g_can.stats.bus_off_active) {
    if (g_can.err_cb != NULL) {
      g_can.err_cb(&g_can.stats);
    }
  }
}

/**
 * @brief  Transmits high-rate telemetry frame (voltage, current, RPM, temp,
 * status).
 */
HAL_StatusTypeDef CANFD_TransmitTelemetry(float vbus_v, float current_a,
                                          float rpm, float temp_c,
                                          uint8_t status) {
  if (!g_can.is_online || (g_can.op_mode == CANFD_OP_MODE_LISTEN_ONLY)) {
    return HAL_ERROR;
  }

  FDCAN_TxHeaderTypeDef tx_header = {0};
  tx_header.Identifier = CAN_ID_TELEMETRY_TX;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = FDCAN_DLC_BYTES_8;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_ON;
  tx_header.FDFormat = FDCAN_FD_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0U;

  can_telemetry_payload_t payload;
  payload.vbus_mv = (vbus_v > 0.0f) ? (uint16_t)(vbus_v * 1000.0f) : 0U;
  payload.current_ca = (int16_t)(current_a * 100.0f);
  payload.rpm_mech = (int16_t)rpm;
  payload.temperature_c = (int8_t)temp_c;
  payload.status_flags = status;

  if (!CANFD_QueueTx(&tx_header, (const uint8_t *)&payload)) {
    return HAL_ERROR;
  }

  /* Push immediately if hardware TX FIFO has room */
  if ((CANFD_FlushTx() == 0U) && (CANFD_GetTxQueueCount() == 0U)) {
    return HAL_ERROR;
  }

  return HAL_OK;
}

/**
 * @brief  Drains and processes incoming CAN FD messages in RX FIFO 0.
 */
bool CANFD_Process_Rx(void) {
  if (!g_can.is_online) {
    return false;
  }

  bool throttle_updated = false;
  uint16_t processed = 0U;

  while ((processed < CANFD_MAX_RX_BATCH) &&
         (HAL_FDCAN_GetRxFifoFillLevel(&g_can.hfdcan, FDCAN_RX_FIFO0) > 0U)) {
    FDCAN_RxHeaderTypeDef rx_header = {0};
    uint8_t rx_data[64] = {0};

    if (HAL_FDCAN_GetRxMessage(&g_can.hfdcan, FDCAN_RX_FIFO0, &rx_header,
                               rx_data) != HAL_OK) {
      g_can.stats.rx_errs++;
      break;
    }

    processed++;
    uint8_t payload_len = CANFD_DlcToBytes(rx_header.DataLength);
    g_can.rx_packet_count++;
    g_can.stats.rx_msgs++;
    g_can.last_rx_time_ms = HAL_GetTick();

    if (g_can.rx_cb != NULL) {
      g_can.rx_cb(rx_header.Identifier, rx_data, payload_len);
    }

    if ((rx_header.IdType != FDCAN_STANDARD_ID) ||
        (rx_header.RxFrameType != FDCAN_DATA_FRAME)) {
      continue;
    }

    if (rx_header.Identifier == CAN_ID_THROTTLE_CMD) {
      if (payload_len < 3U) {
        g_can.stats.rx_errs++;
        continue;
      }

      /*
       * Packet Layout:
       * Byte [0..1]: uint16_t throttle_command (0 to 10000 -> 0.0% to 100.0%)
       * Byte [2]:    uint8_t  arm_command (0 = Disarm, 1 = Arm)
       */
      uint16_t cmd_raw = (uint16_t)(rx_data[0] | ((uint16_t)rx_data[1] << 8U));
      uint8_t arm_cmd = rx_data[2];

      if (cmd_raw > 10000U) {
        cmd_raw = 10000U;
      }

      g_can.target_throttle = (float)cmd_raw / 10000.0f;
      g_can.arm_commanded = (arm_cmd == 1U);
      throttle_updated = true;
    } else if (rx_header.Identifier == CAN_ID_CONFIG_CMD) {
      if (payload_len < 1U) {
        g_can.stats.rx_errs++;
        continue;
      }

      switch (rx_data[0]) {
      case CAN_CFG_OP_REQ_TELEMETRY:
        g_can.config_telemetry_req = true;
        break;
      case CAN_CFG_OP_CLEAR_FAULTS:
        g_can.config_clear_faults_req = true;
        break;
      default:
        g_can.stats.rx_errs++;
        break;
      }
    }
  }

  return throttle_updated;
}

HAL_StatusTypeDef CANFD_SetMode(canfd_op_mode_t mode) {
  if (mode > CANFD_OP_MODE_LOOPBACK) {
    return HAL_ERROR;
  }

  g_can.is_online = false;
  (void)HAL_FDCAN_Stop(&g_can.hfdcan);
  (void)HAL_FDCAN_DeInit(&g_can.hfdcan);

  g_can.op_mode = mode;
  return CANFD_ApplyHardwareConfig();
}

HAL_StatusTypeDef CANFD_SetBitratePreset(canfd_bitrate_preset_t preset) {
  if (preset >= CANFD_BITRATE_PRESET_COUNT) {
    return HAL_ERROR;
  }

  g_can.is_online = false;
  (void)HAL_FDCAN_Stop(&g_can.hfdcan);
  (void)HAL_FDCAN_DeInit(&g_can.hfdcan);

  /* Discard stale TX frames built for previous framing */
  g_can.tx_head = 0U;
  g_can.tx_tail = 0U;

  g_can.bitrate_preset = preset;
  return CANFD_ApplyHardwareConfig();
}

bool CANFD_RunLoopbackSelfTest(void) {
  static const uint8_t test_pattern[8] = {0x52U, 0x55U, 0x44U, 0x52U,
                                          0xA5U, 0x5AU, 0x01U, 0xFEU};
  canfd_op_mode_t prev_mode = g_can.op_mode;
  bool passed = false;

  /* Clear queued normal traffic before toggling mode */
  g_can.tx_head = 0U;
  g_can.tx_tail = 0U;

  if (CANFD_SetMode(CANFD_OP_MODE_LOOPBACK) != HAL_OK) {
    (void)CANFD_SetMode(prev_mode);
    return false;
  }

  /* Drain any leftover frames in RX FIFO0 */
  FDCAN_RxHeaderTypeDef rx_header = {0};
  uint8_t rx_data[64] = {0};
  while (HAL_FDCAN_GetRxFifoFillLevel(&g_can.hfdcan, FDCAN_RX_FIFO0) > 0U) {
    if (HAL_FDCAN_GetRxMessage(&g_can.hfdcan, FDCAN_RX_FIFO0, &rx_header,
                               rx_data) != HAL_OK) {
      break;
    }
  }

  FDCAN_TxHeaderTypeDef tx_header = {0};
  tx_header.Identifier = CAN_ID_SELFTEST_CMD;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = FDCAN_DLC_BYTES_8;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_ON;
  tx_header.FDFormat = FDCAN_FD_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0U;

  if (CANFD_QueueTx(&tx_header, test_pattern) && (CANFD_FlushTx() == 1U)) {
    uint32_t start_ms = HAL_GetTick();
    while ((HAL_GetTick() - start_ms) <= CANFD_SELFTEST_TIMEOUT_MS) {
      if (HAL_FDCAN_GetRxFifoFillLevel(&g_can.hfdcan, FDCAN_RX_FIFO0) > 0U) {
        if (HAL_FDCAN_GetRxMessage(&g_can.hfdcan, FDCAN_RX_FIFO0, &rx_header,
                                   rx_data) == HAL_OK) {
          if ((rx_header.Identifier == CAN_ID_SELFTEST_CMD) &&
              (CANFD_DlcToBytes(rx_header.DataLength) == 8U) &&
              (memcmp(rx_data, test_pattern, sizeof(test_pattern)) == 0)) {
            passed = true;
            break;
          }
        }
      }
    }
  }

  (void)CANFD_SetMode(prev_mode);
  return passed;
}
