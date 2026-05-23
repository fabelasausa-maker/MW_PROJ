#pragma once
#include "stm32f1xx_hal.h"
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
  uint32_t home_start_count;
  uint32_t home_ok_count;
  uint32_t home_fail_count;
  uint32_t slip_warn_count;
  uint32_t slip_pi_count;
  uint32_t slip_fault_count;
  uint32_t slip_estop_count;
  uint32_t clear_fault_count;
  uint32_t move_start_count;
  uint32_t move_stop_count;
  uint32_t run_start_count;
  uint32_t set_enable_count;
} motor_diag_t;

typedef struct {
  uint8_t valid;
  uint32_t update_ms;
  rs485_diag_t comm;
  motor_diag_t motor;
  diag_last_error_t comm_last;
  diag_last_error_t motor_last;
  uint8_t home_phase_valid;
  uint8_t home_phase;
} rs485m_remote_diag_t;

typedef struct {
  uint8_t valid;
  uint32_t update_ms;
  uint8_t loaded_from_flash;
  uint8_t dirty;
  uint8_t dir;
  uint8_t micro;
  uint8_t slip_detect_enabled;
  uint32_t cruise_hz;
  uint32_t start_hz;
  uint32_t acc_hz_per_s;
  uint32_t dec_hz_per_s;
  uint32_t short_threshold_steps;
  uint32_t short_cruise_hz;
  uint32_t short_start_hz;
  uint32_t short_acc_hz_per_s;
  uint32_t short_dec_hz_per_s;
  uint32_t home_release_hz;
  uint32_t home_fast_hz;
  uint32_t home_backoff_hz;
  uint32_t home_slow_hz;
  uint32_t home_timeout_ms;
  uint32_t flash_addr;
  uint16_t save_defer_ms;
} rs485m_remote_cfg_t;


typedef enum {
  RS485M_REQ_STATE_EMPTY = 0u,
  RS485M_REQ_STATE_PENDING,
  RS485M_REQ_STATE_DONE,
  RS485M_REQ_STATE_TIMEOUT,
  RS485M_REQ_STATE_UART_ERROR
} rs485m_req_state_t;

typedef struct {
  uint32_t req_id;
  uint8_t seq;
  uint8_t state;
  uint8_t addr;
  uint8_t cmd;
  uint8_t result;
  uint8_t busy_reason;
  uint8_t motion_cmd;
  uint8_t reserved0;
  uint32_t submit_ms;
  uint32_t finish_ms;
  uint32_t motion_id;
  int32_t target_steps;
} rs485m_req_info_t;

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

typedef struct {
  uint8_t addr;
  uint8_t online;
  uint8_t last_result;
  uint8_t last_cmd;
  uint32_t last_update_ms;
  rs485m_status_t status;
} rs485m_node_cache_t;

void RS485M_Init(UART_HandleTypeDef *huart);
void RS485M_Task(void);
void RS485M_OnUartIrq(UART_HandleTypeDef *huart);

int RS485M_RequestStatus(uint8_t addr);
int RS485M_SetEnable(uint8_t addr, uint8_t enable);
int RS485M_SetDir(uint8_t addr, uint8_t dir);
int RS485M_SetMicro(uint8_t addr, uint8_t micro);
int RS485M_SetMotion(uint8_t addr,
                       uint32_t cruise_hz,
                       uint32_t start_hz,
                       uint32_t acc_hz_per_s,
                       uint32_t dec_hz_per_s,
                       uint32_t short_threshold_steps,
                       uint32_t short_cruise_hz,
                       uint32_t short_start_hz,
                       uint32_t short_acc_hz_per_s,
                       uint32_t short_dec_hz_per_s);
int RS485M_SetHomeMotion(uint8_t addr,
                         uint32_t release_hz,
                         uint32_t fast_hz,
                         uint32_t backoff_hz,
                         uint32_t slow_hz,
                         uint32_t timeout_ms);
int RS485M_MoveRelative(uint8_t addr, int32_t delta_steps);
int RS485M_MoveAbsolute(uint8_t addr, int32_t target_steps);
int RS485M_Run(uint8_t addr, uint8_t run);
int RS485M_Home(uint8_t addr);
int RS485M_Stop(uint8_t addr);
int RS485M_EStop(uint8_t addr);
int RS485M_ClearFault(uint8_t addr);
int RS485M_SetPosition(uint8_t addr, int32_t pos_steps);
int RS485M_SyncPosFromEncoder(uint8_t addr);
int RS485M_SetTeachMode(uint8_t addr, uint8_t mode);
int RS485M_SetFreq(uint8_t addr, uint32_t hz);
int RS485M_SetRpm(uint8_t addr, uint32_t rpm);
int RS485M_SetSlipDetect(uint8_t addr, uint8_t enable);
int RS485M_WaitIdle(uint32_t timeout_ms);
int RS485M_WaitResponse(uint8_t addr, uint8_t cmd, uint32_t timeout_ms, uint8_t *result_out);

const rs485m_node_cache_t* RS485M_GetNode(uint8_t addr);
uint8_t RS485M_IsBusy(void);
void RS485M_DeferAllPolls(uint16_t ms);
uint8_t RS485M_GetWaitingAddr(void);

const rs485_diag_t* RS485M_GetDiag(void);
void RS485M_GetLocalStaleStats(uint32_t *unexpected_out, uint32_t *seq_mismatch_out);
const diag_last_error_t* RS485M_GetLastError(void);
void RS485M_ClearDiag(void);

int RS485M_RequestDiag(uint8_t addr);
int RS485M_ClearDiagRemote(uint8_t addr);
const rs485m_remote_diag_t* RS485M_GetRemoteDiag(uint8_t addr);
int RS485M_RequestCfg(uint8_t addr);
int RS485M_SaveCfgRemote(uint8_t addr);
int RS485M_Shake(uint8_t addr, uint32_t amp_steps, uint32_t peak_hz, uint32_t duration_ms);
const rs485m_remote_cfg_t* RS485M_GetRemoteCfg(uint8_t addr);


uint32_t RS485M_GetLastSubmitReqId(void);
const rs485m_req_info_t* RS485M_GetActiveReq(void);
const rs485m_req_info_t* RS485M_GetLastReq(void);
int RS485M_GetReqInfo(uint32_t req_id, rs485m_req_info_t *out);

#ifdef __cplusplus
}
#endif
