#pragma once
#include <stdint.h>
#include "main.h"
#include "tim.h"
#include "protocol/rs485m_layout.h"
#ifdef __cplusplus
extern "C" {
#endif

/* 节点地址约定：0x00 为 X 轴，0x11 为 Z 轴。 */
#ifndef MOTOR_NODE_CODE_X
#define MOTOR_NODE_CODE_X         0x00u
#endif

#ifndef MOTOR_NODE_CODE_Z
#define MOTOR_NODE_CODE_Z         0x11u
#endif

#ifndef MOTOR_ENCODER_POLL_MS
#define MOTOR_ENCODER_POLL_MS     5u
#endif

#ifndef MOTOR_ENCODER_REVERSE
#define MOTOR_ENCODER_REVERSE     0u
#endif

#ifndef MOTOR_FULL_STEPS_PER_REV
#define MOTOR_FULL_STEPS_PER_REV  200u
#endif

#ifndef MOTOR_X_DEFAULT_MICRO
#define MOTOR_X_DEFAULT_MICRO     16u
#endif

#ifndef MOTOR_Z_DEFAULT_MICRO
#define MOTOR_Z_DEFAULT_MICRO     8u
#endif

#ifndef MOTOR_X_DEFAULT_ENABLE
#define MOTOR_X_DEFAULT_ENABLE    0u
#endif

#ifndef MOTOR_Z_DEFAULT_ENABLE
#define MOTOR_Z_DEFAULT_ENABLE    0u
#endif

#ifndef MOTOR_X_DEFAULT_SLIP_DETECT
#define MOTOR_X_DEFAULT_SLIP_DETECT 0u
#endif

#ifndef MOTOR_Z_DEFAULT_SLIP_DETECT
#define MOTOR_Z_DEFAULT_SLIP_DETECT 0u
#endif

/* DIR与机械坐标约定：当前接线 B2=红、B1=蓝、A1=黑、A2=绿。
 * DIR=0 为逆时针，定义为机械负向；DIR=1 为顺时针，定义为机械正向。
 * 回零完成后机械坐标清零；若继续按 DIR=0 移动，position_steps 可变为负数。 */
#ifndef MOTOR_X_HOME_DIR
#define MOTOR_X_HOME_DIR          0u
#endif

#ifndef MOTOR_Z_HOME_DIR
#define MOTOR_Z_HOME_DIR          0u
#endif

#ifndef MOTOR_X_HOME_FAST_HZ
#define MOTOR_X_HOME_FAST_HZ      29000u
#endif

#ifndef MOTOR_Z_HOME_FAST_HZ
/* Z 轴快速找零默认提到 20000Hz；最高回零测试速度由从板运行时上限允许到 28000Hz。 */
#define MOTOR_Z_HOME_FAST_HZ      29000u
#endif

#ifndef MOTOR_X_HOME_RELEASE_HZ
#define MOTOR_X_HOME_RELEASE_HZ   3200u
#endif

#ifndef MOTOR_Z_HOME_RELEASE_HZ
#define MOTOR_Z_HOME_RELEASE_HZ   4200u
#endif

#ifndef MOTOR_X_HOME_SLOW_HZ
#define MOTOR_X_HOME_SLOW_HZ      1300u
#endif

#ifndef MOTOR_Z_HOME_SLOW_HZ
#define MOTOR_Z_HOME_SLOW_HZ      2200u
#endif

#ifndef MOTOR_X_HOME_BACKOFF_HZ
#define MOTOR_X_HOME_BACKOFF_HZ   1600u
#endif

#ifndef MOTOR_Z_HOME_BACKOFF_HZ
#define MOTOR_Z_HOME_BACKOFF_HZ   3000u
#endif

#ifndef MOTOR_X_HOME_TIMEOUT_MS
#define MOTOR_X_HOME_TIMEOUT_MS   14000u
#endif

#ifndef MOTOR_Z_HOME_TIMEOUT_MS
#define MOTOR_Z_HOME_TIMEOUT_MS   20000u
#endif

#ifndef MOTOR_X_DEFAULT_CRUISE_HZ
#define MOTOR_X_DEFAULT_CRUISE_HZ 6400u
#endif

#ifndef MOTOR_Z_DEFAULT_CRUISE_HZ
/* Z 轴稳妥版：巡航 12000Hz，起步 500Hz，加减速 25000Hz/s。
   这组值主要改善未压零位时 SEEK_FAST 前段拖沓的问题。 */
#define MOTOR_Z_DEFAULT_CRUISE_HZ 12000u
#endif

#ifndef MOTOR_X_DEFAULT_START_HZ
#define MOTOR_X_DEFAULT_START_HZ  130u
#endif

#ifndef MOTOR_Z_DEFAULT_START_HZ
#define MOTOR_Z_DEFAULT_START_HZ  500u
#endif

#ifndef MOTOR_X_DEFAULT_ACC_HZPS
#define MOTOR_X_DEFAULT_ACC_HZPS  7000u
#endif

#ifndef MOTOR_Z_DEFAULT_ACC_HZPS
#define MOTOR_Z_DEFAULT_ACC_HZPS  25000u
#endif

#ifndef MOTOR_X_DEFAULT_DEC_HZPS
#define MOTOR_X_DEFAULT_DEC_HZPS  7000u
#endif

#ifndef MOTOR_Z_DEFAULT_DEC_HZPS
#define MOTOR_Z_DEFAULT_DEC_HZPS  25000u
#endif

#ifndef MOTOR_X_SHORT_MOVE_THRESHOLD_STEPS
#define MOTOR_X_SHORT_MOVE_THRESHOLD_STEPS 800u
#endif

#ifndef MOTOR_Z_SHORT_MOVE_THRESHOLD_STEPS
#define MOTOR_Z_SHORT_MOVE_THRESHOLD_STEPS 800u
#endif

#ifndef MOTOR_X_SHORT_CRUISE_HZ
#define MOTOR_X_SHORT_CRUISE_HZ 2600u
#endif

#ifndef MOTOR_Z_SHORT_CRUISE_HZ
#define MOTOR_Z_SHORT_CRUISE_HZ 3600u
#endif

#ifndef MOTOR_X_SHORT_START_HZ
#define MOTOR_X_SHORT_START_HZ 100u
#endif

#ifndef MOTOR_Z_SHORT_START_HZ
#define MOTOR_Z_SHORT_START_HZ 100u
#endif

#ifndef MOTOR_X_SHORT_ACC_HZPS
#define MOTOR_X_SHORT_ACC_HZPS 6000u
#endif

#ifndef MOTOR_Z_SHORT_ACC_HZPS
#define MOTOR_Z_SHORT_ACC_HZPS 7000u
#endif

#ifndef MOTOR_X_SHORT_DEC_HZPS
#define MOTOR_X_SHORT_DEC_HZPS 6000u
#endif

#ifndef MOTOR_Z_SHORT_DEC_HZPS
#define MOTOR_Z_SHORT_DEC_HZPS 7000u
#endif

#ifndef MOTOR_X_SLIP_WARN_THRESHOLD_COUNTS
#define MOTOR_X_SLIP_WARN_THRESHOLD_COUNTS   96u
#endif

#ifndef MOTOR_Z_SLIP_WARN_THRESHOLD_COUNTS
#define MOTOR_Z_SLIP_WARN_THRESHOLD_COUNTS   64u
#endif

#ifndef MOTOR_X_SLIP_PI_THRESHOLD_COUNTS
#define MOTOR_X_SLIP_PI_THRESHOLD_COUNTS     160u
#endif

#ifndef MOTOR_Z_SLIP_PI_THRESHOLD_COUNTS
#define MOTOR_Z_SLIP_PI_THRESHOLD_COUNTS     96u
#endif

#ifndef MOTOR_X_SLIP_FAULT_THRESHOLD_COUNTS
#define MOTOR_X_SLIP_FAULT_THRESHOLD_COUNTS  320u
#endif

#ifndef MOTOR_Z_SLIP_FAULT_THRESHOLD_COUNTS
#define MOTOR_Z_SLIP_FAULT_THRESHOLD_COUNTS  160u
#endif

#ifndef MOTOR_X_SLIP_ESTOP_THRESHOLD_COUNTS
#define MOTOR_X_SLIP_ESTOP_THRESHOLD_COUNTS  640u
#endif

#ifndef MOTOR_Z_SLIP_ESTOP_THRESHOLD_COUNTS
#define MOTOR_Z_SLIP_ESTOP_THRESHOLD_COUNTS  320u
#endif

#ifndef MOTOR_X_SLIP_PI_HOLD_MS
#define MOTOR_X_SLIP_PI_HOLD_MS     60u
#endif

#ifndef MOTOR_Z_SLIP_PI_HOLD_MS
#define MOTOR_Z_SLIP_PI_HOLD_MS     40u
#endif

#ifndef MOTOR_X_SLIP_RECOVER_MS
#define MOTOR_X_SLIP_RECOVER_MS     80u
#endif

#ifndef MOTOR_Z_SLIP_RECOVER_MS
#define MOTOR_Z_SLIP_RECOVER_MS     80u
#endif

#ifndef MOTOR_X_SLIP_PI_MAX_PCT
#define MOTOR_X_SLIP_PI_MAX_PCT     60u
#endif

#ifndef MOTOR_Z_SLIP_PI_MAX_PCT
#define MOTOR_Z_SLIP_PI_MAX_PCT     70u
#endif

#ifndef MOTOR_X_SLIP_PI_INTEGRAL_DIV
#define MOTOR_X_SLIP_PI_INTEGRAL_DIV 192u
#endif

#ifndef MOTOR_Z_SLIP_PI_INTEGRAL_DIV
#define MOTOR_Z_SLIP_PI_INTEGRAL_DIV 128u
#endif

#ifndef MOTOR_SLIP_CONTROL_MIN_HZ
#define MOTOR_SLIP_CONTROL_MIN_HZ   80u
#endif

#ifndef MOTOR_ENCODER_CHECKPOINT_DIV
#define MOTOR_ENCODER_CHECKPOINT_DIV 4u
#endif

#ifndef MOTOR_ZERO_FILTER_MS
#define MOTOR_ZERO_FILTER_MS 3u
#endif

#ifndef MOTOR_X_HOME_OFFSET_STEPS
#define MOTOR_X_HOME_OFFSET_STEPS 0
#endif

#ifndef MOTOR_Z_HOME_OFFSET_STEPS
#define MOTOR_Z_HOME_OFFSET_STEPS 0
#endif


typedef struct {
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
} motor_persist_cfg_t;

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

/* 运行状态：禁用、空闲、连续运行、定位运动、回零、故障。 */
typedef enum {
  MOTOR_STATE_DISABLED   = 0u,
  MOTOR_STATE_IDLE       = 1u,
  MOTOR_STATE_CONTINUOUS = 2u,
  MOTOR_STATE_MOVE       = 3u,
  MOTOR_STATE_HOMING     = 4u,
  MOTOR_STATE_FAULT      = 5u,
  MOTOR_STATE_SHAKE      = 6u
} motor_state_id_t;

typedef enum {
  MOTOR_FAULT_NONE         = 0u,
  MOTOR_FAULT_HOME_TIMEOUT = 1u,
  MOTOR_FAULT_ENCODER_SLIP = 2u
} motor_fault_bits_t;

/* 告警位：区分一般失步提示、编码器异常和 PI 降速正在生效。 */
#define MOTOR_WARN_NONE             0x00u
#define MOTOR_WARN_SLIP_ALERT       0x01u
#define MOTOR_WARN_ENCODER_ERROR    0x02u
#define MOTOR_WARN_SLIP_PI_ACTIVE   0x04u
#define MOTOR_WARN_SLIP_SLOWDOWN    MOTOR_WARN_SLIP_PI_ACTIVE

/* 失步分级：0 无告警，1 仅预警，2 已进入 PI 降速修正。 */
#define MOTOR_SLIP_LEVEL_NONE       0x00u
#define MOTOR_SLIP_LEVEL_WARN       0x01u
#define MOTOR_SLIP_LEVEL_PI         0x02u

typedef struct {
  uint8_t node_id;
  uint8_t state;
  uint8_t enabled;
  uint8_t dir;
  uint8_t micro;
  uint8_t homed;
  uint8_t teach_mode;
  uint8_t warn;
  uint8_t zero_raw;
  uint8_t zero_active;
  uint8_t fault;
  uint8_t encoder_valid;
  uint8_t encoder_status;
  uint8_t encoder_ref_valid;
  uint8_t slip_detect_enabled;
  uint16_t encoder_raw_angle;
  /* slip_level / slip_correction_pct / slip_error_counts
     用于把失步分级、当前降速百分比和当前误差直接上报给主板。 */
  uint8_t slip_level;
  uint8_t slip_correction_pct;
  uint16_t slip_error_counts;
  uint32_t cruise_freq_hz;
  uint32_t start_freq_hz;
  uint32_t acc_hz_per_s;
  uint32_t dec_hz_per_s;
  uint32_t current_freq_hz;
  uint32_t target_freq_hz;
  uint32_t move_remaining_steps;
  uint32_t last_done_steps;
  int32_t position_steps;
  int32_t encoder_total_counts;
  int32_t encoder_relative_counts;
  int32_t manual_steps_est;
  uint32_t active_motion_id;
  uint32_t done_motion_id;
  int32_t motion_target_steps;
  uint8_t active_motion_cmd;
  uint8_t busy_reason;
  uint32_t uptime_ms;
} motor_state_t;

void Motor_Init(void);
void Motor_Tick1ms(void);
void Motor_TaskBackground(void);
void Motor_OnTimIrq(TIM_HandleTypeDef *htim);
void Motor_OnTimUpdateIrqFast(void);

void Motor_SetEnable(uint8_t en);
void Motor_SetDir(uint8_t dir);
void Motor_SetMicro(uint8_t micro);
int  Motor_SetFreq(uint32_t hz);
int  Motor_SetRpm(uint32_t rpm);
int  Motor_SetMotion(uint32_t cruise_hz,
                     uint32_t start_hz,
                     uint32_t acc_hz_per_s,
                     uint32_t dec_hz_per_s,
                     uint32_t short_threshold_steps,
                     uint32_t short_cruise_hz,
                     uint32_t short_start_hz,
                     uint32_t short_acc_hz_per_s,
                     uint32_t short_dec_hz_per_s);
int  Motor_SetHomeMotion(uint32_t release_hz,
                         uint32_t fast_hz,
                         uint32_t backoff_hz,
                         uint32_t slow_hz,
                         uint32_t timeout_ms);
int  Motor_StartContinuous(void);
void Motor_Stop(void);
void Motor_EStop(void);
int  Motor_MoveSteps(uint32_t steps);
int  Motor_MoveRelative(int32_t delta_steps);
int  Motor_MoveTo(int32_t target_steps);
int  Motor_StartHome(void);
int  Motor_StartShake(uint32_t amp_steps, uint32_t peak_hz, uint32_t duration_ms);
void Motor_ClearFault(void);
int  Motor_SetPosition(int32_t pos_steps);
int  Motor_SyncPositionFromEncoder(void);
int  Motor_SetTeachMode(uint8_t mode);
void Motor_SetSlipDetectEnabled(uint8_t enable);
uint8_t Motor_ReadNodeId(void);
uint8_t Motor_IsSlipSlowdownActive(void);
uint8_t Motor_IsSlipDetectEnabled(void);
uint8_t Motor_GetHomePhase(void);
const motor_diag_t* Motor_GetDiag(void);
const diag_last_error_t* Motor_GetLastError(void);
void Motor_ClearDiag(void);
const motor_persist_cfg_t* Motor_GetPersistCfg(void);
uint8_t Motor_WasLoadedFromFlash(void);
uint8_t Motor_IsConfigDirty(void);
int Motor_SaveConfigNow(void);


uint8_t Motor_IsZeroRaw(void);
uint8_t Motor_IsZeroActive(void);
const motor_state_t* Motor_GetState(void);
void Motor_ClearMoveDoneFlag(void);

#ifdef __cplusplus
}
#endif
