#pragma once
#include <stddef.h>
#include <stdint.h>
#include "protocol/rs485m_layout.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t rx_frames_ok;
  uint32_t rx_crc_err;
  uint32_t rx_len_err;
  uint32_t rx_sof_err;
  uint32_t rx_timeout_reset;
  uint32_t rx_overflow;
  uint32_t uart_ore;
  uint32_t uart_fe;
  uint32_t uart_ne;
  uint32_t uart_pe;
  uint32_t tx_frames;
  uint32_t tx_busy;
  uint32_t rsp_timeout;
  uint32_t rsp_busy;
  uint32_t retry_count;
} rs485_diag_t;

#ifndef DIAG_LAST_ERROR_T_DEFINED
#define DIAG_LAST_ERROR_T_DEFINED
typedef struct {
  uint32_t tick_ms;
  uint16_t code;
  uint8_t addr;
  uint8_t data0;
  uint8_t data1;
} diag_last_error_t;
#endif

typedef struct {
  uint8_t state;
  uint8_t flags;
  uint8_t enabled;
  uint8_t dir;
  uint8_t micro;
  uint8_t homed;
  uint8_t teach_mode;
  uint8_t warn;
  uint8_t zero_active;
  uint8_t zero_raw;
  uint8_t fault;
  uint8_t encoder_valid;
  uint8_t encoder_status;
  uint8_t encoder_ref_valid;
  uint8_t ext[4];
  uint16_t encoder_raw_angle;
  int32_t position_steps;
  uint32_t current_freq_hz;
  uint32_t target_freq_hz;
  uint32_t move_remaining_steps;
  uint32_t last_done_steps;
  int32_t encoder_total_counts;
  int32_t encoder_relative_counts;
  int32_t manual_steps_est;
  uint8_t slip_detect_enabled;
  uint32_t active_motion_id;
  uint32_t done_motion_id;
  int32_t motion_target_steps;
  uint8_t active_motion_cmd;
  uint8_t busy_reason;
} rs485m_status_t;

void CMD_Init(void);
void CMD_Poll(void);
void CMD_OnUartIrq(void);
const rs485_diag_t* CMD_GetDiag(void);
const diag_last_error_t* CMD_GetLastError(void);
void CMD_ClearDiag(void);
void CMD_ReportBoot(void);
void CMD_ReportZeroInit(uint8_t active, uint8_t raw);
void CMD_ReportZeroChange(uint8_t active, uint8_t raw);
void CMD_ReportMoveDone(uint32_t steps);
void CMD_ReportStatus(void);
#ifdef __cplusplus
}
#endif
