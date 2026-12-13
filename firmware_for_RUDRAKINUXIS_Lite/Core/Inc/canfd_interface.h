/**
 ******************************************************************************
 * @file           : canfd_interface.h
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

#ifndef __CANFD_INTERFACE_H
#define __CANFD_INTERFACE_H

#ifdef __cplusplus
extern "C" {
#endif

#ifndef UNIT_TEST_HOST
#include "main.h"
#endif

/* Standard CAN Message IDs */
#define CAN_ID_THROTTLE_CMD (0x200U)
#define CAN_ID_TELEMETRY_TX (0x201U)
#define CAN_ID_CONFIG_CMD (0x202U)
#define CAN_ID_SELFTEST_CMD (0x203U)

/* Config Command Opcodes (CAN_ID_CONFIG_CMD Byte 0) */
#define CAN_CFG_OP_REQ_TELEMETRY (0x01U)
#define CAN_CFG_OP_CLEAR_FAULTS (0x02U)

/* CAN FD Status Bitfield Flags */
#define CAN_STATUS_ARMED_BIT (1U << 0)
#define CAN_STATUS_CLOSED_LOOP_BIT (1U << 1)
#define CAN_STATUS_FAULT_BIT (1U << 2)
#define CAN_STATUS_OCP_BIT (1U << 3)
#define CAN_STATUS_OVP_BIT (1U << 4)
#define CAN_STATUS_UVLO_BIT (1U << 5)
#define CAN_STATUS_OTP_BIT (1U << 6)
#define CAN_STATUS_STALL_BIT (1U << 7)

/* Software TX Ring Buffer Size (must be power of 2) */
#define CANFD_TX_FIFO_SIZE (16U)
#define CANFD_TX_FIFO_MASK (CANFD_TX_FIFO_SIZE - 1U)
#define CANFD_MAX_RX_BATCH (32U)

/* Operating Modes */
typedef enum {
  CANFD_OP_MODE_NORMAL = 0,
  CANFD_OP_MODE_LISTEN_ONLY, /**< Bus Monitoring (Silent) mode */
  CANFD_OP_MODE_LOOPBACK     /**< Internal Loopback self-test mode */
} canfd_op_mode_t;

/* Supported 170 MHz FDCAN Bitrate Presets */
typedef enum {
  CANFD_BITRATE_1M_5M_BRS = 0, /**< 1 Mbps nominal / 5 Mbps data (BRS) */
  CANFD_BITRATE_1M_2M_BRS,     /**< 1 Mbps nominal / 2 Mbps data (BRS) */
  CANFD_BITRATE_500K_2M_BRS,   /**< 500 kbps nominal / 2 Mbps data (BRS) */
  CANFD_BITRATE_CLASSIC_1M,    /**< Classic CAN 1 Mbps (no FD/BRS) */
  CANFD_BITRATE_CLASSIC_500K,  /**< Classic CAN 500 kbps (no FD/BRS) */
  CANFD_BITRATE_PRESET_COUNT
} canfd_bitrate_preset_t;

/* Telemetry Payload Structure */
#if defined(_MSC_VER)
#pragma pack(push, 1)
typedef struct
#else
typedef struct __attribute__((packed))
#endif
{
  uint16_t vbus_mv;     /**< Bus Voltage in mV (e.g. 25200 = 25.20V) */
  int16_t current_ca;   /**< Bus Current in cA (e.g. 2700 = 27.00A) */
  int16_t rpm_mech;     /**< Mechanical RPM */
  int8_t temperature_c; /**< Board temperature (-40 to +125 C) */
  uint8_t status_flags; /**< Bitfield of status & fault states */
} can_telemetry_payload_t;
#if defined(_MSC_VER)
#pragma pack(pop)
#endif

/* Queued Software TX Frame */
typedef struct {
  FDCAN_TxHeaderTypeDef header;
  uint8_t data[64];
} canfd_tx_frame_t;

/* CAN Error & Health Statistics */
typedef struct {
  uint32_t tx_msgs;              /**< Successfully submitted TX frames */
  uint32_t tx_errs;              /**< Hardware TX submission failures */
  uint32_t tx_ovfs;              /**< Software TX FIFO overflow drops */
  uint32_t rx_msgs;              /**< Received valid CAN frames */
  uint32_t rx_errs;              /**< Malformed/error RX frames */
  uint32_t rx_ovfs;              /**< Hardware RX FIFO0 lost-message events */
  uint32_t bus_off_events;       /**< Bus-Off transition count */
  uint32_t bus_off_recoveries;   /**< Software Bus-Off recovery triggers */
  uint32_t error_warning_events; /**< Error-Warning (>=96 TEC/REC) events */
  uint32_t error_passive_events; /**< Error-Passive (>=128 TEC/REC) events */
  uint8_t last_tec;              /**< Last sampled Transmit Error Counter */
  uint8_t last_rec;              /**< Last sampled Receive Error Counter */
  uint8_t last_lec;              /**< Last Arbitration/Nominal Error Code */
  uint8_t last_data_lec;         /**< Last FD Data Phase Error Code */
  uint32_t last_error_flags;     /**< Last HAL FDCAN error flags */
  bool bus_off_active;           /**< True while controller is in Bus-Off */
  bool error_passive_active;     /**< True while controller is Error-Passive */
  bool error_warning_active;     /**< True while TEC or REC >= 96 */
} canfd_stats_t;

/* Optional Decoupled Event Callbacks */
typedef void (*canfd_rx_callback_t)(uint32_t id, const uint8_t *data,
                                    uint8_t len);
typedef void (*canfd_tx_callback_t)(uint32_t id, uint8_t len);
typedef void (*canfd_err_callback_t)(const canfd_stats_t *stats);

/* CAN Controller Handle */
typedef struct {
  FDCAN_HandleTypeDef hfdcan;
  uint32_t rx_packet_count;
  uint32_t tx_packet_count;
  uint32_t last_rx_time_ms;
  uint32_t last_tx_time_ms;
  uint32_t last_health_check_ms;
  uint32_t last_busoff_recover_ms;

  /* Command Decoded State */
  float target_throttle; /**< Decoded target throttle [0.0f, 1.0f] */
  bool arm_commanded;
  bool config_telemetry_req;
  bool config_clear_faults_req;
  bool is_online;

  /* Mode & Bitrate Configuration */
  canfd_op_mode_t op_mode;
  canfd_bitrate_preset_t bitrate_preset;

  /* Software TX Ring Buffer */
  canfd_tx_frame_t tx_fifo[CANFD_TX_FIFO_SIZE];
  volatile uint16_t tx_head;
  volatile uint16_t tx_tail;

  /* Diagnostics & Callbacks */
  canfd_stats_t stats;
  canfd_rx_callback_t rx_cb;
  canfd_tx_callback_t tx_cb;
  canfd_err_callback_t err_cb;
} canfd_interface_t;

extern canfd_interface_t g_can;

/*============================================================================*/
/*                      FUNCTION PROTOTYPES                                   */
/*============================================================================*/

/**
 * @brief  Initializes FDCAN1 in CAN FD mode (1 Mbps nominal, 5 Mbps data bit
 * rate).
 * @retval HAL_StatusTypeDef
 */
HAL_StatusTypeDef CANFD_Init(void);

/**
 * @brief  Queues an arbitrary CAN / CAN FD frame into the software TX ring
 * buffer and flushes immediately to available hardware TX FIFO slots.
 * @param  header Pointer to configured FDCAN TX header
 * @param  data   Pointer to payload bytes (up to 64 bytes)
 * @retval true if queued successfully, false if ring buffer is full or offline
 */
bool CANFD_QueueTx(const FDCAN_TxHeaderTypeDef *header, const uint8_t *data);

/**
 * @brief  Flushes pending frames from software TX ring buffer into FDCAN
 * hardware FIFO.
 * @retval Number of frames pushed to hardware FIFO
 */
uint16_t CANFD_FlushTx(void);

/**
 * @brief  Periodic CAN service routine: flushes TX FIFO, samples error
 * counters, tracks RX/TX overflows, and triggers automatic Bus-Off recovery.
 * @retval None
 */
void CANFD_Poll(void);

/**
 * @brief  Transmits high-rate telemetry frame (voltage, current, RPM, temp,
 * status).
 * @param  vbus_v     DC Bus voltage in Volts
 * @param  current_a  DC Bus current in Amperes
 * @param  rpm        Mechanical RPM
 * @param  temp_c     Board temperature in Celsius
 * @param  status     Bitfield status flags
 * @retval HAL_StatusTypeDef
 */
HAL_StatusTypeDef CANFD_TransmitTelemetry(float vbus_v, float current_a,
                                          float rpm, float temp_c,
                                          uint8_t status);

/**
 * @brief  Drains and processes incoming CAN FD messages from RX FIFO 0.
 * @retval true if a valid throttle command updated setpoints
 */
bool CANFD_Process_Rx(void);

/**
 * @brief  Changes FDCAN operating mode (Normal, Listen-Only, Internal
 * Loopback).
 * @param  mode Target operating mode
 * @retval HAL_StatusTypeDef
 */
HAL_StatusTypeDef CANFD_SetMode(canfd_op_mode_t mode);

/**
 * @brief  Changes FDCAN nominal/data bitrate using validated 170 MHz presets.
 * @param  preset Bitrate preset index
 * @retval HAL_StatusTypeDef
 */
HAL_StatusTypeDef CANFD_SetBitratePreset(canfd_bitrate_preset_t preset);

/**
 * @brief  Runs a non-destructive hardware Internal Loopback self-test.
 *         Verifies TX -> Filter -> RX FIFO0 path without driving the external
 * bus.
 * @retval true if test frame looped back with intact payload
 */
bool CANFD_RunLoopbackSelfTest(void);

/**
 * @brief  Returns current software TX ring buffer occupancy.
 * @retval Number of queued TX frames waiting to be sent
 */
uint16_t CANFD_GetTxQueueCount(void);

/**
 * @brief  Returns human-readable name for a bitrate preset.
 * @param  preset Bitrate preset enum
 * @retval Static string name
 */
const char *CANFD_GetBitratePresetName(canfd_bitrate_preset_t preset);

/**
 * @brief  Returns human-readable name for current operating mode.
 * @param  mode Operating mode enum
 * @retval Static string name
 */
const char *CANFD_GetModeName(canfd_op_mode_t mode);

/**
 * @brief  Converts HAL FDCAN DLC macro (FDCAN_DLC_BYTES_x) to byte length
 * [0..64].
 * @param  dlc_code HAL DataLength field
 * @retval Payload length in bytes
 */
uint8_t CANFD_DlcToBytes(uint32_t dlc_code);

/**
 * @brief  Registers optional decoupled callbacks for RX, TX, and error state
 * updates.
 */
void CANFD_InstallCallbacks(canfd_rx_callback_t rx_cb,
                            canfd_tx_callback_t tx_cb,
                            canfd_err_callback_t err_cb);

#ifdef __cplusplus
}
#endif

#endif /* __CANFD_INTERFACE_H */
