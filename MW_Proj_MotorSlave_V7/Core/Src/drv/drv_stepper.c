#include "drv/drv_stepper.h"
#include <limits.h>
#include <string.h>
#include <stddef.h>

#define MOTOR_EN_ACTIVE_LOW      1u
#define ZERO_ACTIVE_HIGH         1u
#define STEP_FREQ_MIN_HZ         1u
#define STEP_FREQ_MAX_HZ         38000u
#define AS5600_ADDR_7BIT         0x36u
#define AS5600_REG_STATUS        0x0Bu
#define AS5600_REG_RAW_ANGLE_H   0x0Cu
#define AS5600_MAGNET_DETECTED   0x20u
#define AS5600_COUNTS_PER_TURN   4096
#define MOTOR_CFG_STORE_MAGIC        0x31474643u  /* 'CFG1' */
#define MOTOR_CFG_STORE_VERSION      0x00020000u
#define MOTOR_CFG_SAVE_DEFER_MS      500u
#define MOTOR_FLASH_SIZE_REG_ADDR    0x1FFFF7E0u

typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t length;
  uint32_t crc32;
  uint8_t micro;        /* 真实微步值：4/8/16/32 */
  uint8_t slip_detect;  /* 0=关闭失步检测，1=开启失步检测 */
  uint8_t dir;          /* 0/1，默认方向配置 */
  uint8_t reserved0;
} motor_cfg_store_t;

typedef enum {
  HOME_PHASE_IDLE = 0u,
  HOME_PHASE_RELEASE,
  HOME_PHASE_SEEK_FAST,
  HOME_PHASE_BACKOFF,
  HOME_PHASE_SEEK_SLOW
} home_phase_t;

typedef enum {
  SHAKE_PHASE_IDLE = 0u,
  SHAKE_PHASE_TO_POS,
  SHAKE_PHASE_TO_NEG,
  SHAKE_PHASE_RETURN_CENTER
} shake_phase_t;

typedef struct {
  uint8_t active;
  uint8_t leg_done;
  uint8_t stop_requested;
  shake_phase_t phase;
  int32_t center_steps;
  int32_t left_steps;
  int32_t right_steps;
  uint32_t stop_ms;
  uint32_t peak_hz;
} motor_shake_ctx_t;

typedef struct {
  /* 这组参数由轴配置表在上电时加载，
     同一套固件可按拨码复用到 X/Z 两块从板。 */
  uint8_t default_enable;
  uint8_t default_slip_detect;
  uint8_t default_micro;
  /* DIR与机械坐标约定：
     1) 电机线序按本项目实物接线固定为 B2=红、B1=蓝、A1=黑、A2=绿。
     2) DIR=0 表示逆时针旋转，并定义为机械负向移动，position_steps 减少。
     3) DIR=1 表示顺时针旋转，并定义为机械正向移动，position_steps 增加。
     4) home_dir 保存找零方向对应的实际 DIR 引脚电平；当前 X/Z 默认 home_dir=0，
        因此逻辑 DIR=0 时 PB13 输出低电平，逻辑 DIR=1 时 PB13 输出高电平。 */
  uint8_t home_dir;
  uint32_t home_release_hz;
  uint32_t home_fast_hz;
  uint32_t home_slow_hz;
  uint32_t home_backoff_hz;
  uint32_t home_timeout_ms;
  uint32_t cruise_hz;
  uint32_t start_hz;
  uint32_t acc_hz_per_s;
  uint32_t dec_hz_per_s;
  uint32_t short_move_threshold_steps;
  uint32_t short_cruise_hz;
  uint32_t short_start_hz;
  uint32_t short_acc_hz_per_s;
  uint32_t short_dec_hz_per_s;
  uint32_t slip_warn_threshold_counts;
  uint32_t slip_pi_threshold_counts;
  uint32_t slip_fault_threshold_counts;
  uint32_t slip_estop_threshold_counts;
  uint16_t slip_pi_hold_ms;
  uint16_t slip_recover_ms;
  uint8_t slip_pi_max_pct;
  uint16_t slip_pi_integral_div;
  int32_t home_offset_steps;
} motor_axis_profile_t;

static volatile motor_state_t s_motor;
static volatile uint8_t s_step_level = 0u;
static volatile uint32_t s_move_total_steps = 0u;
static volatile home_phase_t s_home_phase = HOME_PHASE_IDLE;
static volatile uint32_t s_home_deadline_ms = 0u;
static volatile uint32_t s_motion_peak_hz = 0u;
static volatile uint32_t s_motion_stop_hz = 0u;
static volatile uint32_t s_motion_accel_steps = 0u;
static volatile uint32_t s_motion_decel_steps = 0u;
static volatile uint8_t s_soft_stop_pending = 0u;
static volatile uint8_t s_move_short_profile = 0u;
static volatile uint32_t s_move_profile_cruise_hz = 0u;
static volatile uint32_t s_move_profile_start_hz = 0u;
static volatile uint32_t s_move_profile_acc_hz_per_s = 0u;
static volatile uint32_t s_move_profile_dec_hz_per_s = 0u;
static volatile uint32_t s_encoder_next_poll_ms = 0u;
static volatile int32_t s_encoder_home_counts = 0;
static volatile uint16_t s_encoder_last_raw = 0u;
static volatile uint8_t s_encoder_ready = 0u;
static volatile uint16_t s_encoder_slip_ms = 0u;
static volatile uint16_t s_encoder_recover_ms = 0u;
static volatile uint8_t s_slip_pi_active = 0u;
static volatile uint32_t s_slip_limit_hz = 0u;
static volatile int32_t s_slip_integral_acc = 0;
static volatile int32_t s_encoder_checkpoint_pos_steps = 0;
static volatile int32_t s_encoder_checkpoint_counts = 0;
static volatile uint16_t s_slip_last_error_counts = 0u;
static volatile uint8_t s_teach_resume_enable = 0u;
static volatile uint8_t s_zero_filter_init = 0u;
static volatile uint8_t s_zero_filter_sample = 0u;
static volatile uint8_t s_zero_filter_state = 0u;
static volatile uint16_t s_zero_filter_count = 0u;
static motor_axis_profile_t s_axis = {0};
static motor_diag_t s_motor_diag = {0};
static diag_last_error_t s_motor_last_error = {0};
static uint32_t s_motion_seq = 0u;
static uint8_t s_cfg_loaded_from_flash = 0u;
static uint8_t s_cfg_dirty = 0u;
static uint32_t s_cfg_save_deadline_ms = 0u;
static motor_persist_cfg_t s_persist_view;
static uint8_t s_cfg_default_dir = 0u;
static volatile motor_shake_ctx_t s_shake = {0};

static void motor_plan_move_profile(uint32_t total_steps);
static void motor_arm_motion(uint8_t dir, uint8_t state, uint32_t target_hz);
static void motor_motion_start(uint8_t cmd, int32_t target_steps);
static void motor_motion_complete(void);
static void motor_motion_cancel(void);
static uint8_t motor_is_running(void);

#define MOTOR_ERR_HOME_TIMEOUT  0x0201u
#define MOTOR_ERR_SLIP_WARN     0x0202u
#define MOTOR_ERR_SLIP_PI       0x0203u
#define MOTOR_ERR_SLIP_FAULT    0x0204u
#define MOTOR_ERR_SLIP_ESTOP    0x0205u

static uint8_t tick_reached32(uint32_t now, uint32_t deadline)
{
  return ((int32_t)(now - deadline) >= 0) ? 1u : 0u;
}

static uint32_t motor_next_motion_id(void)
{
  s_motion_seq++;
  if (s_motion_seq == 0u) s_motion_seq = 1u;
  return s_motion_seq;
}

static void motor_motion_start(uint8_t cmd, int32_t target_steps)
{
  s_motor.active_motion_id = motor_next_motion_id();
  s_motor.active_motion_cmd = cmd;
  s_motor.motion_target_steps = target_steps;
  s_motor.busy_reason = RS485M_BUSY_NONE;
}

static void motor_motion_complete(void)
{
  if (s_motor.active_motion_id != 0u) {
    s_motor.done_motion_id = s_motor.active_motion_id;
  }
  s_motor.active_motion_id = 0u;
  s_motor.active_motion_cmd = 0u;
  s_motor.busy_reason = RS485M_BUSY_NONE;
}

static void motor_motion_cancel(void)
{
  s_motor.active_motion_id = 0u;
  s_motor.active_motion_cmd = 0u;
  s_motor.busy_reason = RS485M_BUSY_NONE;
}

static uint32_t motor_crc32(const void *data, uint32_t len)
{
  const uint8_t *p = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFu;
  uint32_t i;
  uint8_t j;

  for (i = 0u; i < len; ++i) {
    crc ^= p[i];
    for (j = 0u; j < 8u; ++j) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return crc ^ 0xFFFFFFFFu;
}

static uint32_t motor_flash_size_kb(void)
{
  return (uint32_t)(*(volatile const uint16_t *)MOTOR_FLASH_SIZE_REG_ADDR);
}

static uint32_t motor_flash_page_size(void)
{
  uint32_t kb = motor_flash_size_kb();
  return (kb > 128u) ? 2048u : 1024u;
}

static uint32_t motor_flash_addr(void)
{
  uint32_t kb = motor_flash_size_kb();
  uint32_t page = motor_flash_page_size();
  return FLASH_BASE + (kb * 1024u) - page;
}

static void motor_cfg_mark_dirty(void)
{
  s_cfg_dirty = 1u;
  s_cfg_save_deadline_ms = HAL_GetTick() + MOTOR_CFG_SAVE_DEFER_MS;
}

static int motor_cfg_build(motor_cfg_store_t *st)
{
  if (st == NULL) return -1;
  memset(st, 0, sizeof(*st));
  st->magic = MOTOR_CFG_STORE_MAGIC;
  st->version = MOTOR_CFG_STORE_VERSION;
  st->length = (uint32_t)sizeof(*st);
  /* Flash 只保存非速度类设备配置；运动速度由源码默认值和临时串口命令决定。 */
  st->micro = s_motor.micro;
  st->slip_detect = s_motor.slip_detect_enabled;
  st->dir = s_motor.dir;
  st->crc32 = motor_crc32(&st->micro, (uint32_t)(sizeof(*st) - offsetof(motor_cfg_store_t, micro)));
  return 0;
}

static uint8_t motor_micro_is_valid(uint8_t micro)
{
  return (micro == 4u || micro == 8u || micro == 16u || micro == 32u) ? 1u : 0u;
}

static uint8_t motor_micro_to_ms1(uint8_t micro)
{
  return (micro == 8u || micro == 32u) ? 1u : 0u;
}

static uint8_t motor_micro_to_ms2(uint8_t micro)
{
  return (micro == 16u || micro == 32u) ? 1u : 0u;
}

static int motor_cfg_apply(const motor_cfg_store_t *st)
{
  uint32_t crc;
  if (st == NULL) return -1;
  if (st->magic != MOTOR_CFG_STORE_MAGIC) return -2;
  if (st->version != MOTOR_CFG_STORE_VERSION) return -3;
  if (st->length != (uint32_t)sizeof(*st)) return -4;
  crc = motor_crc32(&st->micro, (uint32_t)(sizeof(*st) - offsetof(motor_cfg_store_t, micro)));
  if (crc != st->crc32) return -5;
  if (!motor_micro_is_valid(st->micro)) return -6;

  /* 只应用 Flash 中的非速度类配置，速度始终保持源码默认值。 */
  s_axis.default_micro = st->micro;
  s_axis.default_slip_detect = st->slip_detect ? 1u : 0u;
  s_cfg_default_dir = st->dir ? 1u : 0u;
  return 0;
}

static int motor_cfg_flash_load(void)
{
  const motor_cfg_store_t *st = (const motor_cfg_store_t *)motor_flash_addr();
  return motor_cfg_apply(st);
}

static int motor_cfg_flash_save(void)
{
  HAL_StatusTypeDef hs;
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0u;
  uint32_t addr = motor_flash_addr();
  uint32_t i;
  const uint32_t *src;
  motor_cfg_store_t st;

  if (motor_cfg_build(&st) != 0) return -1;
  hs = HAL_FLASH_Unlock();
  if (hs != HAL_OK) return -2;

  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = addr;
  erase.NbPages = 1u;
  hs = HAL_FLASHEx_Erase(&erase, &page_error);
  if (hs != HAL_OK) {
    HAL_FLASH_Lock();
    return -3;
  }

  src = (const uint32_t *)&st;
  for (i = 0u; i < (uint32_t)(sizeof(st) / 4u); ++i) {
    hs = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + i * 4u, src[i]);
    if (hs != HAL_OK) {
      HAL_FLASH_Lock();
      return -4;
    }
  }

  HAL_FLASH_Lock();
  s_cfg_dirty = 0u;
  return 0;
}

void Motor_TaskBackground(void)
{
  if (s_cfg_dirty && tick_reached32(HAL_GetTick(), s_cfg_save_deadline_ms)) {
    /* Flash 擦写会阻塞取指和中断响应，运动中只保持 dirty，停止后再保存。 */
    if (motor_is_running()) return;
    (void)motor_cfg_flash_save();
  }
}

static uint8_t dip_pin_level(GPIO_TypeDef *port, uint16_t pin)
{
  return ((port->IDR & (uint32_t)pin) != 0u) ? 1u : 0u;
}

uint8_t Motor_ReadNodeId(void)
{
  uint8_t pa2 = dip_pin_level(DIP1_GPIO_Port, DIP1_Pin);
  uint8_t pa3 = dip_pin_level(DIP2_GPIO_Port, DIP2_Pin);

  /* 拨码规则：
     DIP1=PA2，DIP2=PA3，OFF 读高、ON 读低。
     因此 OFF/OFF=0x11，ON/ON=0x00。 */
  return (uint8_t)((pa2 ? 0x10u : 0x00u) |
                   (pa3 ? 0x01u : 0x00u));
}

static void motor_load_axis_profile(uint8_t node_id)
{
  if (node_id == MOTOR_NODE_CODE_Z) {
    s_axis.default_enable = MOTOR_Z_DEFAULT_ENABLE;
    s_axis.default_slip_detect = MOTOR_Z_DEFAULT_SLIP_DETECT;
    s_axis.default_micro = MOTOR_Z_DEFAULT_MICRO;
    s_axis.home_dir = MOTOR_Z_HOME_DIR;
    s_axis.home_release_hz = MOTOR_Z_HOME_RELEASE_HZ;
    s_axis.home_fast_hz = MOTOR_Z_HOME_FAST_HZ;
    s_axis.home_slow_hz = MOTOR_Z_HOME_SLOW_HZ;
    s_axis.home_backoff_hz = MOTOR_Z_HOME_BACKOFF_HZ;
    s_axis.home_timeout_ms = MOTOR_Z_HOME_TIMEOUT_MS;
    s_axis.cruise_hz = MOTOR_Z_DEFAULT_CRUISE_HZ;
    s_axis.start_hz = MOTOR_Z_DEFAULT_START_HZ;
    s_axis.acc_hz_per_s = MOTOR_Z_DEFAULT_ACC_HZPS;
    s_axis.dec_hz_per_s = MOTOR_Z_DEFAULT_DEC_HZPS;
    s_axis.short_move_threshold_steps = MOTOR_Z_SHORT_MOVE_THRESHOLD_STEPS;
    s_axis.short_cruise_hz = MOTOR_Z_SHORT_CRUISE_HZ;
    s_axis.short_start_hz = MOTOR_Z_SHORT_START_HZ;
    s_axis.short_acc_hz_per_s = MOTOR_Z_SHORT_ACC_HZPS;
    s_axis.short_dec_hz_per_s = MOTOR_Z_SHORT_DEC_HZPS;
    s_axis.slip_warn_threshold_counts = MOTOR_Z_SLIP_WARN_THRESHOLD_COUNTS;
    s_axis.slip_pi_threshold_counts = MOTOR_Z_SLIP_PI_THRESHOLD_COUNTS;
    s_axis.slip_fault_threshold_counts = MOTOR_Z_SLIP_FAULT_THRESHOLD_COUNTS;
    s_axis.slip_estop_threshold_counts = MOTOR_Z_SLIP_ESTOP_THRESHOLD_COUNTS;
    s_axis.slip_pi_hold_ms = MOTOR_Z_SLIP_PI_HOLD_MS;
    s_axis.slip_recover_ms = MOTOR_Z_SLIP_RECOVER_MS;
    s_axis.slip_pi_max_pct = MOTOR_Z_SLIP_PI_MAX_PCT;
    s_axis.slip_pi_integral_div = MOTOR_Z_SLIP_PI_INTEGRAL_DIV;
    s_axis.home_offset_steps = MOTOR_Z_HOME_OFFSET_STEPS;
  } else {
    s_axis.default_enable = MOTOR_X_DEFAULT_ENABLE;
    s_axis.default_slip_detect = MOTOR_X_DEFAULT_SLIP_DETECT;
    s_axis.default_micro = MOTOR_X_DEFAULT_MICRO;
    s_axis.home_dir = MOTOR_X_HOME_DIR;
    s_axis.home_release_hz = MOTOR_X_HOME_RELEASE_HZ;
    s_axis.home_fast_hz = MOTOR_X_HOME_FAST_HZ;
    s_axis.home_slow_hz = MOTOR_X_HOME_SLOW_HZ;
    s_axis.home_backoff_hz = MOTOR_X_HOME_BACKOFF_HZ;
    s_axis.home_timeout_ms = MOTOR_X_HOME_TIMEOUT_MS;
    s_axis.cruise_hz = MOTOR_X_DEFAULT_CRUISE_HZ;
    s_axis.start_hz = MOTOR_X_DEFAULT_START_HZ;
    s_axis.acc_hz_per_s = MOTOR_X_DEFAULT_ACC_HZPS;
    s_axis.dec_hz_per_s = MOTOR_X_DEFAULT_DEC_HZPS;
    s_axis.short_move_threshold_steps = MOTOR_X_SHORT_MOVE_THRESHOLD_STEPS;
    s_axis.short_cruise_hz = MOTOR_X_SHORT_CRUISE_HZ;
    s_axis.short_start_hz = MOTOR_X_SHORT_START_HZ;
    s_axis.short_acc_hz_per_s = MOTOR_X_SHORT_ACC_HZPS;
    s_axis.short_dec_hz_per_s = MOTOR_X_SHORT_DEC_HZPS;
    s_axis.slip_warn_threshold_counts = MOTOR_X_SLIP_WARN_THRESHOLD_COUNTS;
    s_axis.slip_pi_threshold_counts = MOTOR_X_SLIP_PI_THRESHOLD_COUNTS;
    s_axis.slip_fault_threshold_counts = MOTOR_X_SLIP_FAULT_THRESHOLD_COUNTS;
    s_axis.slip_estop_threshold_counts = MOTOR_X_SLIP_ESTOP_THRESHOLD_COUNTS;
    s_axis.slip_pi_hold_ms = MOTOR_X_SLIP_PI_HOLD_MS;
    s_axis.slip_recover_ms = MOTOR_X_SLIP_RECOVER_MS;
    s_axis.slip_pi_max_pct = MOTOR_X_SLIP_PI_MAX_PCT;
    s_axis.slip_pi_integral_div = MOTOR_X_SLIP_PI_INTEGRAL_DIV;
    s_axis.home_offset_steps = MOTOR_X_HOME_OFFSET_STEPS;
  }
}

static uint8_t tick_reached(uint32_t now, uint32_t deadline)
{
  return ((int32_t)(now - deadline) >= 0) ? 1u : 0u;
}

static inline void motor_gpio_write_fast(GPIO_TypeDef *port, uint16_t pin, uint8_t high)
{
  port->BSRR = high ? (uint32_t)pin : ((uint32_t)pin << 16u);
}

static inline uint8_t motor_gpio_read_fast(GPIO_TypeDef *port, uint16_t pin)
{
  return ((port->IDR & (uint32_t)pin) != 0u) ? 1u : 0u;
}

static void step_pin_write(uint8_t high)
{
  motor_gpio_write_fast(STEP_GPIO_Port, STEP_Pin, high);
}

static uint8_t motor_is_running(void)
{
  return (s_motor.state == MOTOR_STATE_CONTINUOUS ||
          s_motor.state == MOTOR_STATE_MOVE ||
          s_motor.state == MOTOR_STATE_HOMING ||
          s_motor.state == MOTOR_STATE_SHAKE) ? 1u : 0u;
}

static uint32_t clamp_freq(uint32_t hz)
{
  if (hz < STEP_FREQ_MIN_HZ) hz = STEP_FREQ_MIN_HZ;
  if (hz > STEP_FREQ_MAX_HZ) hz = STEP_FREQ_MAX_HZ;
  return hz;
}

static uint32_t ramp_step_from_rate(uint32_t hz_per_s)
{
  uint32_t step = hz_per_s / 1000u;
  return (step == 0u) ? 1u : step;
}

static uint64_t square_u32(uint32_t v)
{
  return (uint64_t)v * (uint64_t)v;
}

static uint32_t isqrt_u64(uint64_t value)
{
  uint64_t bit = 1ull << 62;
  uint64_t result = 0u;

  while (bit > value) bit >>= 2;

  while (bit != 0u) {
    if (value >= result + bit) {
      value -= result + bit;
      result = (result >> 1) + bit;
    } else {
      result >>= 1;
    }
    bit >>= 2;
  }

  if (result > (uint64_t)UINT32_MAX) return UINT32_MAX;
  return (uint32_t)result;
}

static uint32_t steps_between_speeds(uint32_t from_hz, uint32_t to_hz, uint32_t rate_hz_per_s)
{
  uint64_t from2 = square_u32(from_hz);
  uint64_t to2 = square_u32(to_hz);
  uint64_t diff = (from2 > to2) ? (from2 - to2) : (to2 - from2);
  uint64_t den;
  uint64_t steps;

  if (rate_hz_per_s == 0u) return UINT32_MAX;

  den = 2ull * (uint64_t)rate_hz_per_s;
  steps = (diff + den - 1ull) / den;
  if (steps > (uint64_t)UINT32_MAX) return UINT32_MAX;
  return (uint32_t)steps;
}

static uint32_t motor_done_steps(void)
{
  if (s_move_total_steps <= s_motor.move_remaining_steps) return 0u;
  return s_move_total_steps - s_motor.move_remaining_steps;
}

static void motor_apply_dir_output(uint8_t logical_dir)
{
  /* 协议DIR与机械坐标：
     - 本项目接线固定为 B2=红、B1=蓝、A1=黑、A2=绿。
     - DIR=0：低电平，逆时针，机械负向，position_steps 减少。
     - DIR=1：高电平，顺时针，机械正向，position_steps 增加。
     - 回零完成后机械坐标为 0；继续按 DIR=0 移动时，坐标允许变为负数。
     - 主板保留用户虚拟坐标，用于串口/HMI输入显示与本机械坐标之间的方向映射。 */
  uint8_t hw_dir = logical_dir ? (uint8_t)!s_axis.home_dir : s_axis.home_dir;
  motor_gpio_write_fast(DIR_GPIO_Port, DIR_Pin, hw_dir);
}

static void motor_apply_micro_outputs(uint8_t micro)
{
  motor_gpio_write_fast(MS1_GPIO_Port, MS1_Pin, motor_micro_to_ms1(micro));
  motor_gpio_write_fast(MS2_GPIO_Port, MS2_Pin, motor_micro_to_ms2(micro));
}

static uint32_t motor_entry_freq(uint32_t target_hz)
{
  uint32_t start_hz = s_motor.start_freq_hz;

  if (start_hz > target_hz) start_hz = target_hz;
  return clamp_freq(start_hz);
}

static uint32_t motor_entry_freq_with_start(uint32_t target_hz, uint32_t start_hz)
{
  if (start_hz > target_hz) start_hz = target_hz;
  return clamp_freq(start_hz);
}

static void motor_clear_move_profile_selection(void)
{
  s_move_short_profile = 0u;
  s_move_profile_cruise_hz = s_motor.cruise_freq_hz;
  s_move_profile_start_hz = s_motor.start_freq_hz;
  s_move_profile_acc_hz_per_s = s_motor.acc_hz_per_s;
  s_move_profile_dec_hz_per_s = s_motor.dec_hz_per_s;
}

static void motor_select_move_profile(uint32_t total_steps)
{
  s_move_short_profile = 0u;
  s_move_profile_cruise_hz = s_motor.cruise_freq_hz;
  s_move_profile_start_hz = s_motor.start_freq_hz;
  s_move_profile_acc_hz_per_s = s_motor.acc_hz_per_s;
  s_move_profile_dec_hz_per_s = s_motor.dec_hz_per_s;

  /* 小于阈值的短移动仍走梯形/三角形框架，只是切到更保守的一组参数。 */
  if (s_axis.short_move_threshold_steps != 0u &&
      total_steps <= s_axis.short_move_threshold_steps) {
    s_move_short_profile = 1u;
    s_move_profile_cruise_hz = s_axis.short_cruise_hz;
    s_move_profile_start_hz = s_axis.short_start_hz;
    s_move_profile_acc_hz_per_s = s_axis.short_acc_hz_per_s;
    s_move_profile_dec_hz_per_s = s_axis.short_dec_hz_per_s;
  }

  s_move_profile_cruise_hz = clamp_freq(s_move_profile_cruise_hz);
  s_move_profile_start_hz = motor_entry_freq_with_start(s_move_profile_cruise_hz, s_move_profile_start_hz);
  if (s_move_profile_acc_hz_per_s == 0u) s_move_profile_acc_hz_per_s = 1u;
  if (s_move_profile_dec_hz_per_s == 0u) s_move_profile_dec_hz_per_s = 1u;
}

static uint32_t motor_move_acc_hzps(void)
{
  return (s_move_profile_acc_hz_per_s == 0u) ? 1u : s_move_profile_acc_hz_per_s;
}

static uint32_t motor_move_dec_hzps(void)
{
  return (s_move_profile_dec_hz_per_s == 0u) ? 1u : s_move_profile_dec_hz_per_s;
}

static uint32_t motor_micro_divisor(uint8_t micro)
{
  switch (micro) {
    case 4u:  return 4u;
    case 8u:  return 8u;
    case 16u: return 16u;
    case 32u: return 32u;
    default:  return 8u;
  }
}

static uint32_t motor_rpm_to_hz(uint32_t rpm)
{
  uint64_t pulses_per_rev = (uint64_t)MOTOR_FULL_STEPS_PER_REV *
                            (uint64_t)motor_micro_divisor(s_motor.micro);
  uint64_t hz;

  if (rpm == 0u) return 0u;
  hz = ((uint64_t)rpm * pulses_per_rev + 30ull) / 60ull;
  if (hz > (uint64_t)UINT32_MAX) return UINT32_MAX;
  return (uint32_t)hz;
}

static int32_t motor_expected_encoder_counts(int32_t position_steps)
{
  int64_t num = (int64_t)position_steps * (int64_t)AS5600_COUNTS_PER_TURN;
  int64_t den = (int64_t)MOTOR_FULL_STEPS_PER_REV * (int64_t)motor_micro_divisor(s_motor.micro);

  if (den <= 0) return 0;
  if (num >= 0) return (int32_t)((num + (den / 2)) / den);
  return (int32_t)((num - (den / 2)) / den);
}

static int32_t motor_encoder_counts_to_steps(int32_t encoder_counts)
{
  int64_t num = (int64_t)encoder_counts *
                (int64_t)MOTOR_FULL_STEPS_PER_REV *
                (int64_t)motor_micro_divisor(s_motor.micro);
  int64_t den = (int64_t)AS5600_COUNTS_PER_TURN;

  if (den <= 0) return 0;
  if (num >= 0) return (int32_t)((num + (den / 2)) / den);
  return (int32_t)((num - (den / 2)) / den);
}

static uint32_t motor_abs_delta_u32(int32_t delta)
{
  return (delta >= 0) ? (uint32_t)delta : (uint32_t)(-(int64_t)delta);
}

static uint32_t motor_encoder_checkpoint_steps(void)
{
  uint32_t divisor = MOTOR_ENCODER_CHECKPOINT_DIV;
  uint32_t steps = MOTOR_FULL_STEPS_PER_REV * motor_micro_divisor(s_motor.micro);

  if (divisor == 0u) divisor = 1u;
  steps /= divisor;
  return (steps == 0u) ? 1u : steps;
}

static void motor_reset_encoder_slip_monitor(void);

static void motor_reset_encoder_checkpoints(void)
{
  s_encoder_checkpoint_pos_steps = s_motor.position_steps;
  s_encoder_checkpoint_counts = s_motor.encoder_relative_counts;
}

static void motor_invalidate_encoder_reference(void)
{
  s_motor.encoder_ref_valid = 0u;
  s_motor.manual_steps_est = 0;
}

static void motor_set_encoder_error_warn(uint8_t active)
{
  if (active) s_motor.warn |= MOTOR_WARN_ENCODER_ERROR;
  else        s_motor.warn &= (uint8_t)~MOTOR_WARN_ENCODER_ERROR;
}

static void motor_refresh_manual_steps_est(void)
{
  if (!s_motor.encoder_ref_valid) {
    s_motor.manual_steps_est = 0;
    return;
  }

  /* 手动示教或失能后手动转轴时，
     用编码器累计值换算出一个“估算步数坐标”。 */
  s_motor.manual_steps_est = motor_encoder_counts_to_steps(s_motor.encoder_relative_counts);
}

static uint16_t motor_clamp_slip_error_u16(uint32_t error_counts)
{
  return (error_counts > 0xFFFFu) ? 0xFFFFu : (uint16_t)error_counts;
}

static void motor_set_slip_alert_warn(uint8_t active)
{
  if (active) s_motor.warn |= MOTOR_WARN_SLIP_ALERT;
  else        s_motor.warn &= (uint8_t)~MOTOR_WARN_SLIP_ALERT;
}

static void motor_set_slip_pi_warn(uint8_t active)
{
  if (active) s_motor.warn |= MOTOR_WARN_SLIP_PI_ACTIVE;
  else        s_motor.warn &= (uint8_t)~MOTOR_WARN_SLIP_PI_ACTIVE;
}

static void motor_update_slip_telemetry(uint8_t level, uint16_t error_counts, uint8_t correction_pct)
{
  s_motor.slip_level = level;
  s_motor.slip_error_counts = error_counts;
  s_motor.slip_correction_pct = correction_pct;
  s_slip_last_error_counts = error_counts;
}

static void motor_clear_slip_slowdown(void)
{
  /* 清掉失步监视的运行时痕迹，
     让下一次运动重新从“无告警”开始评估。 */
  s_slip_pi_active = 0u;
  s_slip_limit_hz = 0u;
  s_slip_integral_acc = 0;
  s_encoder_slip_ms = 0u;
  s_encoder_recover_ms = 0u;
  motor_set_slip_alert_warn(0u);
  motor_set_slip_pi_warn(0u);
  motor_update_slip_telemetry(MOTOR_SLIP_LEVEL_NONE, 0u, 0u);
}

static void motor_disable_slip_detection_runtime(void)
{
  /* 关闭失步监督时，立即清掉 PI 降速、失步告警和计时痕迹，
     后续仍保留编码器采样，但不再据此触发降速或停机。 */
  motor_clear_slip_slowdown();
  motor_reset_encoder_slip_monitor();
  motor_reset_encoder_checkpoints();
}

static uint32_t motor_apply_runtime_limit(uint32_t hz)
{
  hz = clamp_freq(hz);
  if (s_slip_pi_active) {
    /* PI 只允许往下拉速度上限，不允许往上冲。 */
    uint32_t limit = clamp_freq(s_slip_limit_hz);
    if (hz > limit) hz = limit;
  }
  return hz;
}

static uint32_t motor_calc_slip_limit_hz(uint32_t base_hz, uint8_t correction_pct)
{
  uint32_t min_hz = MOTOR_SLIP_CONTROL_MIN_HZ;
  uint32_t limited;

  base_hz = clamp_freq(base_hz);
  if (correction_pct == 0u) return base_hz;
  if (correction_pct >= 100u) correction_pct = 100u;
  if (min_hz > base_hz) min_hz = base_hz;

  limited = (uint32_t)(((uint64_t)base_hz * (uint64_t)(100u - correction_pct)) / 100ull);
  if (limited >= base_hz && base_hz > min_hz) limited = base_hz - 1u;
  if (limited < min_hz) limited = min_hz;
  return clamp_freq(limited);
}

static void motor_reset_encoder_slip_monitor(void)
{
  s_encoder_slip_ms = 0u;
  s_encoder_recover_ms = 0u;
}

static uint32_t motor_slip_reference_hz(void)
{
  uint32_t ref_hz = s_motor.current_freq_hz;

  if (ref_hz == 0u) ref_hz = s_motor.target_freq_hz;
  if (ref_hz == 0u) ref_hz = s_motion_peak_hz;
  if (ref_hz == 0u) ref_hz = s_motor.cruise_freq_hz;
  return clamp_freq(ref_hz);
}

static uint8_t motor_compute_slip_correction_pct(uint32_t error_counts)
{
  uint32_t pi_threshold = s_axis.slip_pi_threshold_counts;
  uint32_t fault_threshold = s_axis.slip_fault_threshold_counts;
  uint32_t range = (fault_threshold > pi_threshold) ? (fault_threshold - pi_threshold) : 1u;
  uint32_t over = (error_counts > pi_threshold) ? (error_counts - pi_threshold) : 0u;
  uint32_t p_pct;
  uint32_t i_div = s_axis.slip_pi_integral_div ? s_axis.slip_pi_integral_div : 1u;
  uint32_t i_pct;
  uint32_t total_pct;

  p_pct = (over * (uint32_t)s_axis.slip_pi_max_pct) / range;
  if (p_pct > (uint32_t)s_axis.slip_pi_max_pct) p_pct = (uint32_t)s_axis.slip_pi_max_pct;

  if (s_slip_integral_acc <= 0) i_pct = 0u;
  else                          i_pct = (uint32_t)s_slip_integral_acc / i_div;
  if (i_pct > (uint32_t)s_axis.slip_pi_max_pct) i_pct = (uint32_t)s_axis.slip_pi_max_pct;

  total_pct = p_pct + i_pct;
  if (total_pct > (uint32_t)s_axis.slip_pi_max_pct) total_pct = (uint32_t)s_axis.slip_pi_max_pct;
  return (uint8_t)total_pct;
}

static void motor_apply_slip_pi(uint32_t error_counts)
{
  uint32_t over = (error_counts > s_axis.slip_pi_threshold_counts) ?
                  (error_counts - s_axis.slip_pi_threshold_counts) : 0u;
  uint32_t ref_hz;
  uint8_t correction_pct;

  if (over > 0u) {
    if (s_slip_integral_acc < (INT32_MAX - (int32_t)over)) s_slip_integral_acc += (int32_t)over;
    else                                                   s_slip_integral_acc = INT32_MAX;
  }

  /* PI 修正只改变运行上限，不修改 position_steps 主坐标。 */
  correction_pct = motor_compute_slip_correction_pct(error_counts);
  ref_hz = motor_slip_reference_hz();
  s_slip_limit_hz = motor_calc_slip_limit_hz(ref_hz, correction_pct);
  s_slip_pi_active = (correction_pct > 0u) ? 1u : 0u;
  motor_set_slip_alert_warn(1u);
  motor_set_slip_pi_warn(s_slip_pi_active);
  motor_update_slip_telemetry(s_slip_pi_active ? MOTOR_SLIP_LEVEL_PI : MOTOR_SLIP_LEVEL_WARN,
                              motor_clamp_slip_error_u16(error_counts),
                              correction_pct);
}

static void motor_release_slip_pi(uint32_t error_counts)
{
  uint32_t decay = s_axis.slip_pi_integral_div / 16u;
  uint32_t ref_hz;
  uint8_t correction_pct;
  uint16_t error_u16 = motor_clamp_slip_error_u16(error_counts);

  if (decay == 0u) decay = 1u;
  if (s_slip_integral_acc > (int32_t)decay) s_slip_integral_acc -= (int32_t)decay;
  else                                      s_slip_integral_acc = 0;

  correction_pct = motor_compute_slip_correction_pct(error_counts);
  if (correction_pct > 0u) {
    ref_hz = motor_slip_reference_hz();
    s_slip_limit_hz = motor_calc_slip_limit_hz(ref_hz, correction_pct);
    s_slip_pi_active = 1u;
    motor_set_slip_alert_warn(1u);
    motor_set_slip_pi_warn(1u);
    motor_update_slip_telemetry(MOTOR_SLIP_LEVEL_PI, error_u16, correction_pct);
    return;
  }

  /* 误差已经回到可接受区间后，逐步释放降速限制。 */
  s_slip_pi_active = 0u;
  s_slip_limit_hz = 0u;
  motor_set_slip_pi_warn(0u);

  if (error_counts >= s_axis.slip_warn_threshold_counts) {
    motor_set_slip_alert_warn(1u);
    motor_update_slip_telemetry(MOTOR_SLIP_LEVEL_WARN, error_u16, 0u);
    s_encoder_recover_ms = 0u;
  } else {
    if (s_encoder_recover_ms < 0xFFFFu) s_encoder_recover_ms++;
    if (s_encoder_recover_ms >= s_axis.slip_recover_ms) {
      motor_set_slip_alert_warn(0u);
      motor_update_slip_telemetry(MOTOR_SLIP_LEVEL_NONE, 0u, 0u);
      s_encoder_recover_ms = 0u;
    } else {
      motor_set_slip_alert_warn(1u);
      motor_update_slip_telemetry(MOTOR_SLIP_LEVEL_WARN, 0u, 0u);
    }
  }
}

static void motor_note_slip_warn(uint32_t error_counts)
{
  /* 小误差区只保留告警，不主动改速度。 */
  motor_set_slip_alert_warn(1u);
  motor_set_slip_pi_warn(0u);
  if (!s_slip_pi_active) {
    s_slip_limit_hz = 0u;
  }
  motor_update_slip_telemetry(MOTOR_SLIP_LEVEL_WARN,
                              motor_clamp_slip_error_u16(error_counts),
                              s_slip_pi_active ? s_motor.slip_correction_pct : 0u);
}

static void motor_clear_slip_if_recovered(void)
{
  if (s_slip_pi_active) {
    motor_release_slip_pi(0u);
    return;
  }

  if ((s_motor.warn & MOTOR_WARN_SLIP_ALERT) == 0u && s_motor.slip_level == MOTOR_SLIP_LEVEL_NONE) {
    return;
  }

  if (s_encoder_recover_ms < 0xFFFFu) s_encoder_recover_ms++;
  if (s_encoder_recover_ms >= s_axis.slip_recover_ms) {
    motor_set_slip_alert_warn(0u);
    motor_set_slip_pi_warn(0u);
    motor_update_slip_telemetry(MOTOR_SLIP_LEVEL_NONE, 0u, 0u);
    s_encoder_recover_ms = 0u;
  } else {
    motor_note_slip_warn(0u);
  }
}

static void motor_align_encoder_reference_to_position(void)
{
  int32_t expected;

  if (!s_motor.encoder_valid) {
    motor_invalidate_encoder_reference();
    return;
  }

  expected = motor_expected_encoder_counts(s_motor.position_steps);
  s_encoder_home_counts = s_motor.encoder_total_counts - expected;
  s_motor.encoder_relative_counts = s_motor.encoder_total_counts - s_encoder_home_counts;
  s_motor.encoder_ref_valid = 1u;
  motor_refresh_manual_steps_est();
  motor_reset_encoder_checkpoints();
}

static void timer_apply_freq(uint32_t step_hz)
{
  uint32_t clk = 1000000u;
  uint32_t irq_hz = clamp_freq(step_hz) * 2u;
  uint32_t arrp1;

  if (irq_hz < 2u) irq_hz = 2u;
  arrp1 = clk / irq_hz;
  if (arrp1 < 2u) arrp1 = 2u;
  if (arrp1 > 65535u) arrp1 = 65535u;

  __HAL_TIM_DISABLE(&htim2);
  __HAL_TIM_SET_AUTORELOAD(&htim2, (uint16_t)(arrp1 - 1u));
  __HAL_TIM_SET_COUNTER(&htim2, 0u);
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
  __HAL_TIM_ENABLE(&htim2);
}

static void timer_stop(void)
{
  __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE);
  __HAL_TIM_DISABLE(&htim2);
}

static void motor_refresh_zero(void)
{
  uint8_t raw = motor_gpio_read_fast(ZERO_IN_GPIO_Port, ZERO_IN_Pin);
  uint8_t active = ZERO_ACTIVE_HIGH ? raw : (uint8_t)!raw;
  uint16_t filter_ms = MOTOR_ZERO_FILTER_MS;

  s_motor.zero_raw = raw;

  if (!s_zero_filter_init) {
    s_zero_filter_init = 1u;
    s_zero_filter_sample = active;
    s_zero_filter_state = active;
    s_zero_filter_count = 0u;
  } else if (active == s_zero_filter_state) {
    s_zero_filter_sample = active;
    s_zero_filter_count = 0u;
  } else {
    if (active != s_zero_filter_sample) {
      s_zero_filter_sample = active;
      s_zero_filter_count = 1u;
    } else if (s_zero_filter_count < 0xFFFFu) {
      s_zero_filter_count++;
    }

    if (filter_ms == 0u || s_zero_filter_count >= filter_ms) {
      s_zero_filter_state = s_zero_filter_sample;
      s_zero_filter_count = 0u;
    }
  }

  s_motor.zero_active = s_zero_filter_state;
}

static void motor_apply_enable_output(uint8_t en)
{
  if (MOTOR_EN_ACTIVE_LOW) {
    motor_gpio_write_fast(EN_GPIO_Port, EN_Pin, (uint8_t)!en);
  } else {
    motor_gpio_write_fast(EN_GPIO_Port, EN_Pin, en);
  }
}

static void motor_update_rest_state(void)
{
  if (s_motor.fault != MOTOR_FAULT_NONE) {
    s_motor.state = MOTOR_STATE_FAULT;
  } else if (!s_motor.enabled) {
    s_motor.state = MOTOR_STATE_DISABLED;
  } else {
    s_motor.state = MOTOR_STATE_IDLE;
  }
}

static void motor_clear_profile(void)
{
  s_motor.move_remaining_steps = 0u;
  s_move_total_steps = 0u;
  s_motion_peak_hz = 0u;
  s_motion_stop_hz = 0u;
  s_motion_accel_steps = 0u;
  s_motion_decel_steps = 0u;
  s_soft_stop_pending = 0u;
  s_home_phase = HOME_PHASE_IDLE;
  s_shake.active = 0u;
  s_shake.leg_done = 0u;
  s_shake.stop_requested = 0u;
  s_shake.phase = SHAKE_PHASE_IDLE;
  s_shake.center_steps = 0;
  s_shake.left_steps = 0;
  s_shake.right_steps = 0;
  s_shake.stop_ms = 0u;
  s_shake.peak_hz = 0u;
  motor_clear_move_profile_selection();
  motor_reset_encoder_slip_monitor();
}

static void motor_stop_hw(void)
{
  timer_stop();
  s_step_level = 0u;
  step_pin_write(0u);
  s_motor.current_freq_hz = 0u;
  s_motor.target_freq_hz = 0u;
}

static void motor_stop_immediate(uint8_t capture_progress, uint8_t update_rest)
{
  if (capture_progress && (s_motor.state == MOTOR_STATE_MOVE || s_motor.state == MOTOR_STATE_SHAKE)) {
    s_motor.last_done_steps = motor_done_steps();
  }

  motor_stop_hw();
  motor_clear_profile();

  if (update_rest) {
    motor_clear_slip_slowdown();
    motor_update_rest_state();
  }
}

static void motor_finish_soft_stop(void)
{
  motor_stop_immediate(1u, 1u);
}

static void motor_finish_move_complete(void)
{
  s_motor.last_done_steps = s_move_total_steps;
  motor_motion_complete();
  motor_stop_immediate(0u, 1u);
}

static void motor_finish_shake_leg_hold(void)
{
  s_motor.last_done_steps = s_move_total_steps;
  motor_stop_hw();
  s_motor.move_remaining_steps = 0u;
  s_move_total_steps = 0u;
  s_motion_peak_hz = 0u;
  s_motion_stop_hz = 0u;
  s_motion_accel_steps = 0u;
  s_motion_decel_steps = 0u;
  s_soft_stop_pending = 0u;
  s_home_phase = HOME_PHASE_IDLE;
  motor_clear_move_profile_selection();
  s_shake.leg_done = 1u;
}

static uint32_t motor_shake_start_hz(uint32_t peak_hz)
{
  uint32_t start_hz = peak_hz / 6u;
  if (start_hz < 120u) start_hz = 120u;
  if (start_hz > peak_hz) start_hz = peak_hz;
  return clamp_freq(start_hz);
}

static uint32_t motor_shake_rate_hzps(uint32_t peak_hz)
{
  uint32_t rate = peak_hz * 20u;
  if (rate < 12000u) rate = 12000u;
  if (rate > 80000u) rate = 80000u;
  return rate;
}

static void motor_set_move_profile_runtime(uint32_t cruise_hz, uint32_t start_hz, uint32_t acc_hzps, uint32_t dec_hzps)
{
  motor_clear_move_profile_selection();
  s_move_profile_cruise_hz = clamp_freq(cruise_hz);
  s_move_profile_start_hz = clamp_freq(start_hz);
  if (s_move_profile_start_hz > s_move_profile_cruise_hz) s_move_profile_start_hz = s_move_profile_cruise_hz;
  s_move_profile_acc_hz_per_s = (acc_hzps == 0u) ? 1u : acc_hzps;
  s_move_profile_dec_hz_per_s = (dec_hzps == 0u) ? 1u : dec_hzps;
}

static int motor_begin_profiled_move(int32_t delta_steps, uint8_t state)
{
  uint32_t steps;
  uint8_t dir;

  if (delta_steps == 0 || delta_steps == INT32_MIN) return -1;
  if (delta_steps > 0) {
    dir = 1u;
    steps = (uint32_t)delta_steps;
  } else {
    dir = 0u;
    steps = (uint32_t)(-delta_steps);
  }

  s_motor.last_done_steps = 0u;
  s_motor.move_remaining_steps = steps;
  s_move_total_steps = steps;
  s_home_phase = HOME_PHASE_IDLE;
  motor_plan_move_profile(steps);
  motor_arm_motion(dir, state, s_motion_peak_hz);
  return 0;
}

static int motor_shake_start_leg_to(int32_t target_steps)
{
  int64_t delta = (int64_t)target_steps - (int64_t)s_motor.position_steps;
  uint32_t peak_hz = s_shake.peak_hz;
  if (delta > (int64_t)INT32_MAX || delta < (int64_t)INT32_MIN) return -1;
  motor_set_move_profile_runtime(peak_hz,
                                 motor_shake_start_hz(peak_hz),
                                 motor_shake_rate_hzps(peak_hz),
                                 motor_shake_rate_hzps(peak_hz));
  s_shake.leg_done = 0u;
  return motor_begin_profiled_move((int32_t)delta, MOTOR_STATE_SHAKE);
}

static void motor_shake_finish_idle(void)
{
  motor_motion_complete();
  s_shake.active = 0u;
  s_shake.leg_done = 0u;
  s_shake.stop_requested = 0u;
  s_shake.phase = SHAKE_PHASE_IDLE;
  motor_clear_move_profile_selection();
  motor_update_rest_state();
}

static void motor_shake_process_advance(void)
{
  int rc;

  if (!s_shake.active || !s_shake.leg_done) return;
  s_shake.leg_done = 0u;

  if (s_shake.stop_requested && s_shake.phase != SHAKE_PHASE_RETURN_CENTER) {
    if (s_motor.position_steps == s_shake.center_steps) {
      motor_shake_finish_idle();
      return;
    }
    s_shake.phase = SHAKE_PHASE_RETURN_CENTER;
    rc = motor_shake_start_leg_to(s_shake.center_steps);
    if (rc != 0) {
      motor_stop_immediate(0u, 1u);
    }
    return;
  }

  switch (s_shake.phase) {
    case SHAKE_PHASE_TO_POS:
      s_shake.phase = SHAKE_PHASE_TO_NEG;
      rc = motor_shake_start_leg_to(s_shake.left_steps);
      break;

    case SHAKE_PHASE_TO_NEG:
      s_shake.phase = SHAKE_PHASE_TO_POS;
      rc = motor_shake_start_leg_to(s_shake.right_steps);
      break;

    case SHAKE_PHASE_RETURN_CENTER:
      motor_shake_finish_idle();
      return;

    case SHAKE_PHASE_IDLE:
    default:
      motor_shake_finish_idle();
      return;
  }

  if (rc != 0) {
    motor_stop_immediate(0u, 1u);
  }
}

static void motor_enter_fault_now(uint8_t fault_bit, uint8_t capture_progress)
{
  motor_motion_cancel();
  motor_stop_immediate(capture_progress, 0u);
  motor_clear_slip_slowdown();
  if (fault_bit == MOTOR_FAULT_ENCODER_SLIP) {
    /* 大失步或极端失步后，当前位置基准不再可信。 */
    s_motor.homed = 0u;
  }
  s_motor.fault |= fault_bit;
  s_motor.state = MOTOR_STATE_FAULT;
}

static void motor_enter_fault(uint8_t fault_bit)
{
  motor_enter_fault_now(fault_bit, 1u);
}

static void motor_enter_fault_estop(uint8_t fault_bit)
{
  motor_enter_fault_now(fault_bit, 0u);
}

static uint32_t motor_plan_move_peak_hz(uint32_t total_steps)
{
  uint32_t cruise_hz = clamp_freq(s_move_profile_cruise_hz);
  uint32_t start_hz = motor_entry_freq_with_start(cruise_hz, s_move_profile_start_hz);
  uint32_t accel_steps;
  uint32_t decel_steps;
  uint64_t peak_sq;
  uint64_t den;
  uint32_t peak_hz;

  if (total_steps == 0u) return start_hz;

  accel_steps = steps_between_speeds(start_hz, cruise_hz, motor_move_acc_hzps());
  decel_steps = steps_between_speeds(cruise_hz, start_hz, motor_move_dec_hzps());
  if ((uint64_t)accel_steps + (uint64_t)decel_steps <= (uint64_t)total_steps) {
    return cruise_hz;
  }

  den = (uint64_t)motor_move_acc_hzps() + (uint64_t)motor_move_dec_hzps();
  peak_sq = square_u32(start_hz);
  if (den != 0u) {
    peak_sq += (2ull * (uint64_t)total_steps *
                (uint64_t)motor_move_acc_hzps() *
                (uint64_t)motor_move_dec_hzps()) / den;
  }

  peak_hz = isqrt_u64(peak_sq);
  if (peak_hz < start_hz) peak_hz = start_hz;
  if (peak_hz > cruise_hz) peak_hz = cruise_hz;
  return peak_hz;
}

static void motor_plan_move_profile(uint32_t total_steps)
{
  uint32_t peak_hz = motor_plan_move_peak_hz(total_steps);
  uint32_t stop_hz = motor_entry_freq_with_start(peak_hz, s_move_profile_start_hz);

  s_motion_peak_hz = peak_hz;
  s_motion_stop_hz = stop_hz;
  s_motion_accel_steps = steps_between_speeds(stop_hz, peak_hz, motor_move_acc_hzps());
  s_motion_decel_steps = steps_between_speeds(peak_hz, stop_hz, motor_move_dec_hzps());
}

static void motor_arm_motion(uint8_t dir, uint8_t state, uint32_t target_hz)
{
  target_hz = motor_apply_runtime_limit(target_hz);
  uint32_t entry_hz;

  if (state == MOTOR_STATE_MOVE || state == MOTOR_STATE_SHAKE) entry_hz = motor_entry_freq_with_start(target_hz, s_move_profile_start_hz);
  else                           entry_hz = motor_entry_freq(target_hz);

  s_motor.dir = dir ? 1u : 0u;
  motor_apply_dir_output(s_motor.dir);

  s_step_level = 0u;
  step_pin_write(0u);
  s_soft_stop_pending = 0u;
  s_motor.current_freq_hz = entry_hz;
  s_motor.target_freq_hz = target_hz;
  s_motor.state = state;

  timer_apply_freq(entry_hz);
}

static void motor_start_nonmove(uint8_t dir, uint8_t state, uint32_t target_hz)
{
  s_motor.move_remaining_steps = 0u;
  s_move_total_steps = 0u;
  motor_clear_move_profile_selection();
  s_motion_peak_hz = clamp_freq(target_hz);
  s_motion_stop_hz = motor_entry_freq(s_motion_peak_hz);
  s_motion_accel_steps = 0u;
  s_motion_decel_steps = 0u;
  motor_arm_motion(dir, state, s_motion_peak_hz);
}

static uint32_t motor_home_seek_fast_target_hz(void)
{
  /* 回零快找零速度只由 home_fast_hz 决定。
     XMO/ZMO 只负责普通运动和短行程运动，不再间接影响回零速度。 */
  return clamp_freq(s_axis.home_fast_hz);
}

static void motor_start_home_phase(home_phase_t phase)
{
  s_home_phase = phase;
  /* 回零固定走四段：
     脱离零位 -> 快找零 -> 回退 -> 慢找零。 */
  switch (phase) {
    case HOME_PHASE_RELEASE:
      motor_start_nonmove(1u, MOTOR_STATE_HOMING, s_axis.home_release_hz);
      break;
    case HOME_PHASE_SEEK_FAST:
      motor_start_nonmove(0u, MOTOR_STATE_HOMING, motor_home_seek_fast_target_hz());
      break;
    case HOME_PHASE_BACKOFF:
      motor_start_nonmove(1u, MOTOR_STATE_HOMING, s_axis.home_backoff_hz);
      break;
    case HOME_PHASE_SEEK_SLOW:
      motor_start_nonmove(0u, MOTOR_STATE_HOMING, s_axis.home_slow_hz);
      break;
    default:
      break;
  }
}

static uint32_t motor_desired_freq_move(void)
{
  uint32_t steps_done = motor_done_steps();
  uint32_t steps_left = s_motor.move_remaining_steps;
  uint32_t desired_hz;

  if (s_soft_stop_pending) {
    return motor_apply_runtime_limit(s_motion_stop_hz);
  }

  if (steps_left <= (s_motion_decel_steps + 1u)) {
    return motor_apply_runtime_limit(s_motion_stop_hz);
  }

  if (steps_done < s_motion_accel_steps || s_motor.current_freq_hz < s_motion_peak_hz) {
    desired_hz = s_motion_peak_hz;
  } else {
    desired_hz = s_motion_peak_hz;
  }

  return motor_apply_runtime_limit(desired_hz);
}

static uint32_t motor_desired_freq_stream(void)
{
  if (s_soft_stop_pending) {
    return motor_apply_runtime_limit(s_motion_stop_hz);
  }

  return motor_apply_runtime_limit(s_motion_peak_hz);
}

static void as5600_delay(void)
{
  volatile uint32_t i;
  for (i = 0u; i < 24u; ++i) {
    __NOP();
  }
}

static void as5600_scl(uint8_t high)
{
  motor_gpio_write_fast(AS5600_SCL_GPIO_Port, AS5600_SCL_Pin, high);
  as5600_delay();
}

static void as5600_sda(uint8_t high)
{
  motor_gpio_write_fast(AS5600_SDA_GPIO_Port, AS5600_SDA_Pin, high);
  as5600_delay();
}

static uint8_t as5600_sda_read(void)
{
  return motor_gpio_read_fast(AS5600_SDA_GPIO_Port, AS5600_SDA_Pin);
}

static void as5600_i2c_start(void)
{
  as5600_sda(1u);
  as5600_scl(1u);
  as5600_sda(0u);
  as5600_scl(0u);
}

static void as5600_i2c_stop(void)
{
  as5600_sda(0u);
  as5600_scl(1u);
  as5600_sda(1u);
}

static uint8_t as5600_i2c_write_byte(uint8_t data)
{
  uint8_t mask;
  uint8_t ack;

  for (mask = 0x80u; mask != 0u; mask >>= 1) {
    as5600_sda((data & mask) ? 1u : 0u);
    as5600_scl(1u);
    as5600_scl(0u);
  }

  as5600_sda(1u);
  as5600_scl(1u);
  ack = (uint8_t)!as5600_sda_read();
  as5600_scl(0u);
  return ack;
}

static uint8_t as5600_i2c_read_byte(uint8_t ack)
{
  uint8_t i;
  uint8_t data = 0u;

  as5600_sda(1u);
  for (i = 0u; i < 8u; ++i) {
    data <<= 1;
    as5600_scl(1u);
    if (as5600_sda_read()) data |= 1u;
    as5600_scl(0u);
  }

  as5600_sda(ack ? 0u : 1u);
  as5600_scl(1u);
  as5600_scl(0u);
  as5600_sda(1u);
  return data;
}

static uint8_t as5600_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
  uint8_t i;

  if (buf == NULL || len == 0u) return 0u;

  as5600_i2c_start();
  if (!as5600_i2c_write_byte((uint8_t)(AS5600_ADDR_7BIT << 1))) goto fail;
  if (!as5600_i2c_write_byte(reg)) goto fail;

  as5600_i2c_start();
  if (!as5600_i2c_write_byte((uint8_t)((AS5600_ADDR_7BIT << 1) | 1u))) goto fail;

  for (i = 0u; i < len; ++i) {
    buf[i] = as5600_i2c_read_byte((i + 1u) < len ? 1u : 0u);
  }

  as5600_i2c_stop();
  return 1u;

fail:
  as5600_i2c_stop();
  return 0u;
}

static void motor_refresh_encoder(void)
{
  uint8_t buf[3];
  uint16_t raw;
  int32_t delta;

  if (!tick_reached(s_motor.uptime_ms, s_encoder_next_poll_ms)) return;
  s_encoder_next_poll_ms = s_motor.uptime_ms + MOTOR_ENCODER_POLL_MS;

  if (!as5600_read_regs(AS5600_REG_STATUS, buf, 3u)) {
    s_motor.encoder_valid = 0u;
    /* 只要编码器读失败，就同步让参考坐标失效。 */
    motor_invalidate_encoder_reference();
    motor_set_encoder_error_warn(1u);
    s_encoder_ready = 0u;
    return;
  }

  s_motor.encoder_status = buf[0];
  raw = (uint16_t)(((uint16_t)(buf[1] & 0x0Fu) << 8) | (uint16_t)buf[2]);
  s_motor.encoder_raw_angle = raw;

  if ((buf[0] & AS5600_MAGNET_DETECTED) == 0u) {
    s_motor.encoder_valid = 0u;
    /* 磁场丢失时继续沿用旧参考会很危险，直接清掉。 */
    motor_invalidate_encoder_reference();
    motor_set_encoder_error_warn(1u);
    s_encoder_ready = 0u;
    return;
  }

  s_motor.encoder_valid = 1u;
  motor_set_encoder_error_warn(0u);

  if (!s_encoder_ready) {
    s_encoder_last_raw = raw;
    s_encoder_ready = 1u;
  } else {
    delta = (int32_t)raw - (int32_t)s_encoder_last_raw;
    if (delta > (AS5600_COUNTS_PER_TURN / 2)) delta -= AS5600_COUNTS_PER_TURN;
    if (delta < -(AS5600_COUNTS_PER_TURN / 2)) delta += AS5600_COUNTS_PER_TURN;
#if MOTOR_ENCODER_REVERSE
    delta = -delta;
#endif
    s_motor.encoder_total_counts += delta;
    s_encoder_last_raw = raw;
  }

  s_motor.encoder_relative_counts = s_motor.encoder_total_counts - s_encoder_home_counts;
  motor_refresh_manual_steps_est();
}

static void motor_handle_encoder_error_sample(uint32_t error_counts, uint8_t checkpoint_sample)
{
  /* 失步处理分四级：
     小误差只报警
     中误差进入 PI 降速
     大误差停机进 FAULT
     极端误差直接 ESTOP */
  if (error_counts >= s_axis.slip_estop_threshold_counts) {
    motor_enter_fault_estop(MOTOR_FAULT_ENCODER_SLIP);
    return;
  }

  if (error_counts >= s_axis.slip_fault_threshold_counts) {
    motor_enter_fault(MOTOR_FAULT_ENCODER_SLIP);
    return;
  }

  if (error_counts >= s_axis.slip_pi_threshold_counts) {
    s_encoder_recover_ms = 0u;
    motor_set_slip_alert_warn(1u);

    if (checkpoint_sample || s_slip_pi_active) {
      /* 1/4 圈检查点一旦命中中误差，直接进入 PI 判定。 */
      s_encoder_slip_ms = s_axis.slip_pi_hold_ms;
    } else if (s_encoder_slip_ms < 0xFFFFu) {
      s_encoder_slip_ms++;
    }

    if (s_encoder_slip_ms >= s_axis.slip_pi_hold_ms) {
      motor_apply_slip_pi(error_counts);
    } else {
      motor_note_slip_warn(error_counts);
    }
    return;
  }

  s_encoder_slip_ms = 0u;

  if (error_counts >= s_axis.slip_warn_threshold_counts) {
    s_encoder_recover_ms = 0u;
    if (s_slip_pi_active) {
      motor_release_slip_pi(error_counts);
    } else {
      motor_note_slip_warn(error_counts);
    }
    return;
  }

  motor_clear_slip_if_recovered();
}

static void motor_check_encoder_slip(void)
{
  int32_t expected;
  int32_t error;

  if (!s_motor.encoder_valid ||
      !s_motor.encoder_ref_valid ||
      !s_motor.slip_detect_enabled ||
      !motor_is_running()) {
    motor_clear_slip_slowdown();
    motor_reset_encoder_checkpoints();
    return;
  }

  if (!s_motor.homed && !s_slip_pi_active) {
    motor_clear_slip_slowdown();
    motor_reset_encoder_checkpoints();
    return;
  }

  expected = motor_expected_encoder_counts(s_motor.position_steps);
  error = s_motor.encoder_relative_counts - expected;
  if (error < 0) error = -error;

  motor_handle_encoder_error_sample((uint32_t)error, 0u);
}

static void motor_check_encoder_checkpoint(void)
{
  int32_t delta_steps;
  int32_t expected_delta;
  int32_t actual_delta;
  int32_t error;
  uint32_t checkpoint_steps;

  if (!s_motor.encoder_valid ||
      !s_motor.encoder_ref_valid ||
      !s_motor.slip_detect_enabled ||
      !motor_is_running()) {
    motor_reset_encoder_checkpoints();
    return;
  }

  if (!s_motor.homed && !s_slip_pi_active) {
    motor_reset_encoder_checkpoints();
    return;
  }

  checkpoint_steps = motor_encoder_checkpoint_steps();
  delta_steps = s_motor.position_steps - s_encoder_checkpoint_pos_steps;
  if (motor_abs_delta_u32(delta_steps) < checkpoint_steps) {
    return;
  }

  actual_delta = s_motor.encoder_relative_counts - s_encoder_checkpoint_counts;
  expected_delta = motor_expected_encoder_counts(delta_steps);
  error = actual_delta - expected_delta;
  if (error < 0) error = -error;

  s_encoder_checkpoint_pos_steps = s_motor.position_steps;
  s_encoder_checkpoint_counts = s_motor.encoder_relative_counts;

  motor_handle_encoder_error_sample((uint32_t)error, 1u);
}

static void motor_update_ramp(void)
{
  uint32_t desired;
  uint32_t step;
  uint32_t next_hz;
  uint32_t acc_hzps;
  uint32_t dec_hzps;

  if (!motor_is_running()) return;

  if (s_motor.state == MOTOR_STATE_MOVE || s_motor.state == MOTOR_STATE_SHAKE) desired = motor_desired_freq_move();
  else                                    desired = motor_desired_freq_stream();

  desired = clamp_freq(desired);
  s_motor.target_freq_hz = desired;

  next_hz = s_motor.current_freq_hz;
  if (s_motor.state == MOTOR_STATE_MOVE || s_motor.state == MOTOR_STATE_SHAKE) {
    acc_hzps = motor_move_acc_hzps();
    dec_hzps = motor_move_dec_hzps();
  } else {
    acc_hzps = s_motor.acc_hz_per_s;
    dec_hzps = s_motor.dec_hz_per_s;
  }

  if (next_hz < desired) {
    step = ramp_step_from_rate(acc_hzps);
    next_hz += step;
    if (next_hz > desired) next_hz = desired;
  } else if (next_hz > desired) {
    step = ramp_step_from_rate(dec_hzps);
    if (next_hz > desired + step) next_hz -= step;
    else next_hz = desired;
  }

  next_hz = clamp_freq(next_hz);
  if (next_hz != s_motor.current_freq_hz) {
    s_motor.current_freq_hz = next_hz;
    timer_apply_freq(next_hz);
  }

  if (s_soft_stop_pending && s_motor.current_freq_hz <= s_motion_stop_hz) {
    motor_finish_soft_stop();
  }
}

static void motor_apply_dir_no_dirty(uint8_t dir)
{
  s_motor.dir = dir ? 1u : 0u;
  motor_apply_dir_output(s_motor.dir);
  s_cfg_default_dir = s_motor.dir;
}

static void motor_apply_micro_no_dirty(uint8_t micro)
{
  if (!motor_micro_is_valid(micro)) return;
  s_motor.micro = micro;
  /* 初始化阶段应用微步配置时只同步硬件输出，不标记 Flash dirty。
     运行中用户通过串口修改微步仍由 Motor_SetMicro() 负责标记 dirty。 */
  s_motor.homed = 0u;
  motor_invalidate_encoder_reference();
  motor_clear_slip_slowdown();
  motor_reset_encoder_slip_monitor();
  motor_apply_micro_outputs(micro);
  s_axis.default_micro = s_motor.micro;
}

static void motor_apply_slip_detect_no_dirty(uint8_t enable)
{
  s_motor.slip_detect_enabled = enable ? 1u : 0u;
  if (!s_motor.slip_detect_enabled) {
    motor_disable_slip_detection_runtime();
  } else {
    /* 初始化阶段打开失步检测时重新对齐监督状态，不标记 Flash dirty。 */
    motor_clear_slip_slowdown();
    motor_reset_encoder_slip_monitor();
    motor_reset_encoder_checkpoints();
  }
  s_axis.default_slip_detect = s_motor.slip_detect_enabled;
}

void Motor_Init(void)
{
  s_motor.node_id = Motor_ReadNodeId();
  motor_load_axis_profile(s_motor.node_id);
  s_cfg_loaded_from_flash = 0u;
  s_cfg_dirty = 0u;
  s_cfg_save_deadline_ms = 0u;
  s_cfg_default_dir = 0u;
  if (motor_cfg_flash_load() == 0) {
    s_cfg_loaded_from_flash = 1u;
  }
  s_motor.state = MOTOR_STATE_DISABLED;
  s_motor.enabled = 0u;
  s_motor.dir = 0u;
  s_motor.micro = 0u;
  s_motor.homed = 0u;
  s_motor.teach_mode = 0u;
  s_motor.warn = MOTOR_WARN_NONE;
  s_motor.zero_raw = 0u;
  s_motor.zero_active = 0u;
  s_motor.fault = MOTOR_FAULT_NONE;
  s_motor.encoder_valid = 0u;
  s_motor.encoder_status = 0u;
  s_motor.encoder_ref_valid = 0u;
  s_motor.slip_detect_enabled = 0u;
  s_motor.encoder_raw_angle = 0u;
  s_motor.slip_level = MOTOR_SLIP_LEVEL_NONE;
  s_motor.slip_correction_pct = 0u;
  s_motor.slip_error_counts = 0u;
  s_motor.cruise_freq_hz = s_axis.cruise_hz;
  s_motor.start_freq_hz = s_axis.start_hz;
  s_motor.acc_hz_per_s = s_axis.acc_hz_per_s;
  s_motor.dec_hz_per_s = s_axis.dec_hz_per_s;
  s_motor.current_freq_hz = 0u;
  s_motor.target_freq_hz = 0u;
  s_motor.move_remaining_steps = 0u;
  s_motor.last_done_steps = 0u;
  s_motor.position_steps = 0;
  s_motor.encoder_total_counts = 0;
  s_motor.encoder_relative_counts = 0;
  s_motor.manual_steps_est = 0;
  s_motor.uptime_ms = 0u;

  s_step_level = 0u;
  s_move_total_steps = 0u;
  s_home_phase = HOME_PHASE_IDLE;
  s_home_deadline_ms = 0u;
  s_motion_peak_hz = 0u;
  s_motion_stop_hz = 0u;
  s_motion_accel_steps = 0u;
  s_motion_decel_steps = 0u;
  s_soft_stop_pending = 0u;
  s_move_short_profile = 0u;
  s_move_profile_cruise_hz = s_motor.cruise_freq_hz;
  s_move_profile_start_hz = s_motor.start_freq_hz;
  s_move_profile_acc_hz_per_s = s_motor.acc_hz_per_s;
  s_move_profile_dec_hz_per_s = s_motor.dec_hz_per_s;
  s_encoder_next_poll_ms = 0u;
  s_encoder_home_counts = 0;
  s_encoder_last_raw = 0u;
  s_encoder_ready = 0u;
  s_encoder_slip_ms = 0u;
  s_encoder_recover_ms = 0u;
  s_slip_pi_active = 0u;
  s_slip_limit_hz = 0u;
  s_slip_integral_acc = 0;
  s_encoder_checkpoint_pos_steps = 0;
  s_encoder_checkpoint_counts = 0;
  s_slip_last_error_counts = 0u;
  s_teach_resume_enable = 0u;
  s_zero_filter_init = 0u;
  s_zero_filter_sample = 0u;
  s_zero_filter_state = 0u;
  s_zero_filter_count = 0u;

  step_pin_write(0u);
  as5600_scl(1u);
  as5600_sda(1u);
  Motor_SetEnable(s_axis.default_enable);
  motor_apply_dir_no_dirty(s_cfg_default_dir);
  motor_apply_micro_no_dirty(s_axis.default_micro);
  motor_apply_slip_detect_no_dirty(s_axis.default_slip_detect);
  /* 上电加载/应用持久化配置不属于用户新修改，不能触发延时保存。 */
  s_cfg_dirty = 0u;
  s_cfg_save_deadline_ms = 0u;
  timer_stop();
  motor_refresh_zero();
  motor_refresh_encoder();
}

void Motor_Tick1ms(void)
{
  s_motor.uptime_ms++;
  motor_refresh_zero();
  motor_refresh_encoder();
  /* 先做大刻度检查，再做连续误差检查，
     这样长距离累计偏差更容易被及时发现。 */
  motor_check_encoder_checkpoint();
  motor_check_encoder_slip();

  if (s_motor.state == MOTOR_STATE_HOMING && s_home_phase != HOME_PHASE_IDLE) {
    if (tick_reached(s_motor.uptime_ms, s_home_deadline_ms)) {
      motor_enter_fault(MOTOR_FAULT_HOME_TIMEOUT);
      return;
    }

    switch (s_home_phase) {
      case HOME_PHASE_RELEASE:
        if (!s_motor.zero_active) {
          motor_stop_immediate(0u, 0u);
          motor_start_home_phase(HOME_PHASE_SEEK_FAST);
        }
        break;

      case HOME_PHASE_SEEK_FAST:
        if (s_motor.zero_active) {
          motor_stop_immediate(0u, 0u);
          motor_start_home_phase(HOME_PHASE_BACKOFF);
        }
        break;

      case HOME_PHASE_BACKOFF:
        if (!s_motor.zero_active) {
          motor_stop_immediate(0u, 0u);
          motor_start_home_phase(HOME_PHASE_SEEK_SLOW);
        }
        break;

      case HOME_PHASE_SEEK_SLOW:
        if (s_motor.zero_active) {
          motor_stop_immediate(0u, 1u);
          s_motor.homed = 1u;
          s_motor.position_steps = s_axis.home_offset_steps;
          s_motor.last_done_steps = 0u;
          if (s_motor.encoder_valid) {
            motor_align_encoder_reference_to_position();
          } else {
            motor_invalidate_encoder_reference();
          }
          motor_reset_encoder_slip_monitor();
          motor_reset_encoder_checkpoints();
          s_motor_diag.home_ok_count++;
          motor_motion_complete();
        }
        break;

      default:
        break;
    }
  }

  if (s_motor.state == MOTOR_STATE_SHAKE && s_shake.active) {
    if (!s_shake.stop_requested && tick_reached(s_motor.uptime_ms, s_shake.stop_ms)) {
      s_shake.stop_requested = 1u;
    }
    if (s_shake.leg_done) {
      motor_shake_process_advance();
    }
  }

  motor_update_ramp();
}

static void motor_auto_enable_for_motion(void)
{
  if (!s_motor.enabled) {
    Motor_SetEnable(1u);
  }
}

void Motor_SetEnable(uint8_t en)
{
  s_motor_diag.set_enable_count++;
  if (s_motor.teach_mode) {
    s_motor.teach_mode = 0u;
    s_teach_resume_enable = en ? 1u : 0u;
  }

  if (!en) {
    Motor_EStop();
    s_motor.homed = 0u;
  }

  s_motor.enabled = en ? 1u : 0u;
  motor_apply_enable_output(s_motor.enabled);

  motor_update_rest_state();
}

void Motor_SetDir(uint8_t dir)
{
  uint8_t next;
  if (motor_is_running()) return;
  next = dir ? 1u : 0u;
  if (s_motor.dir == next) return;
  s_motor.dir = next;
  motor_apply_dir_output(s_motor.dir);
  s_cfg_default_dir = s_motor.dir;
  motor_cfg_mark_dirty();
}

void Motor_SetMicro(uint8_t micro)
{
  if (motor_is_running()) return;
  if (!motor_micro_is_valid(micro)) return;
  if (s_motor.micro == micro) return;
  s_motor.micro = micro;
  /* 微步切换后，原来的主坐标和编码器参考都不再可靠。 */
  s_motor.homed = 0u;
  motor_invalidate_encoder_reference();
  motor_clear_slip_slowdown();
  motor_reset_encoder_slip_monitor();
  motor_apply_micro_outputs(micro);
  s_axis.default_micro = s_motor.micro;
  motor_cfg_mark_dirty();
}

int Motor_SetFreq(uint32_t hz)
{
  return Motor_SetMotion(hz,
                         s_motor.start_freq_hz,
                         s_motor.acc_hz_per_s,
                         s_motor.dec_hz_per_s,
                         s_axis.short_move_threshold_steps,
                         s_axis.short_cruise_hz,
                         s_axis.short_start_hz,
                         s_axis.short_acc_hz_per_s,
                         s_axis.short_dec_hz_per_s);
}

int Motor_SetRpm(uint32_t rpm)
{
  uint32_t hz = motor_rpm_to_hz(rpm);

  if (hz == 0u) return -1;
  return Motor_SetFreq(hz);
}

int Motor_SetMotion(uint32_t cruise_hz,
                    uint32_t start_hz,
                    uint32_t acc_hz_per_s,
                    uint32_t dec_hz_per_s,
                    uint32_t short_threshold_steps,
                    uint32_t short_cruise_hz,
                    uint32_t short_start_hz,
                    uint32_t short_acc_hz_per_s,
                    uint32_t short_dec_hz_per_s)
{
  if (cruise_hz < STEP_FREQ_MIN_HZ || cruise_hz > STEP_FREQ_MAX_HZ) return -1;
  if (start_hz < STEP_FREQ_MIN_HZ || start_hz > STEP_FREQ_MAX_HZ) return -1;
  if (start_hz > cruise_hz) return -1;
  if (acc_hz_per_s == 0u || dec_hz_per_s == 0u) return -1;

  if (short_threshold_steps != 0u) {
    if (short_cruise_hz < STEP_FREQ_MIN_HZ || short_cruise_hz > STEP_FREQ_MAX_HZ) return -1;
    if (short_start_hz < STEP_FREQ_MIN_HZ || short_start_hz > STEP_FREQ_MAX_HZ) return -1;
    if (short_start_hz > short_cruise_hz) return -1;
    if (short_acc_hz_per_s == 0u || short_dec_hz_per_s == 0u) return -1;
  }

  s_motor.cruise_freq_hz = cruise_hz;
  s_motor.start_freq_hz = start_hz;
  s_motor.acc_hz_per_s = acc_hz_per_s;
  s_motor.dec_hz_per_s = dec_hz_per_s;
  s_axis.cruise_hz = cruise_hz;
  s_axis.start_hz = start_hz;
  s_axis.acc_hz_per_s = acc_hz_per_s;
  s_axis.dec_hz_per_s = dec_hz_per_s;
  s_axis.short_move_threshold_steps = short_threshold_steps;
  s_axis.short_cruise_hz = short_cruise_hz;
  s_axis.short_start_hz = short_start_hz;
  s_axis.short_acc_hz_per_s = short_acc_hz_per_s;
  s_axis.short_dec_hz_per_s = short_dec_hz_per_s;
  /* 速度类参数只作 RAM 临时调试，不写入 Flash。 */

  if (motor_is_running()) {
    if (s_motor.state == MOTOR_STATE_MOVE || s_motor.state == MOTOR_STATE_SHAKE) {
      motor_select_move_profile(s_move_total_steps);
      motor_plan_move_profile(s_move_total_steps);
      if (s_soft_stop_pending || s_motor.move_remaining_steps <= (s_motion_decel_steps + 1u)) {
        s_motor.target_freq_hz = s_motion_stop_hz;
      } else {
        s_motor.target_freq_hz = s_motion_peak_hz;
      }
    } else if (s_motor.state == MOTOR_STATE_CONTINUOUS) {
      s_motion_peak_hz = clamp_freq(s_motor.cruise_freq_hz);
      s_motion_stop_hz = motor_entry_freq(s_motion_peak_hz);
      if (!s_soft_stop_pending) {
        s_motor.target_freq_hz = s_motion_peak_hz;
      }
    }
  }
  return 0;
}

int Motor_SetHomeMotion(uint32_t release_hz,
                        uint32_t fast_hz,
                        uint32_t backoff_hz,
                        uint32_t slow_hz,
                        uint32_t timeout_ms)
{
  if (motor_is_running()) return -3;

  if (release_hz < STEP_FREQ_MIN_HZ || release_hz > STEP_FREQ_MAX_HZ) return -1;
  if (fast_hz < STEP_FREQ_MIN_HZ || fast_hz > STEP_FREQ_MAX_HZ) return -1;
  if (backoff_hz < STEP_FREQ_MIN_HZ || backoff_hz > STEP_FREQ_MAX_HZ) return -1;
  if (slow_hz < STEP_FREQ_MIN_HZ || slow_hz > STEP_FREQ_MAX_HZ) return -1;
  if (timeout_ms < 1000u) return -1;

  s_axis.home_release_hz = release_hz;
  s_axis.home_fast_hz = fast_hz;
  s_axis.home_backoff_hz = backoff_hz;
  s_axis.home_slow_hz = slow_hz;
  s_axis.home_timeout_ms = timeout_ms;

  /* 回零速度只作 RAM 临时调试，不写入 Flash。 */
  return 0;
}

int Motor_StartContinuous(void)
{
  if (s_motor.fault != MOTOR_FAULT_NONE) return -4;
  if (s_motor.teach_mode) return -3;
  if (motor_is_running()) return -3;

  /* 连续运行属于手动调试常用动作：允许未回零启动，并自动补上使能与失步监督。 */
  motor_auto_enable_for_motion();
  Motor_SetSlipDetectEnabled(1u);

  s_motor.last_done_steps = 0u;
  s_home_phase = HOME_PHASE_IDLE;
  s_motor_diag.run_start_count++;
  motor_motion_start(RS485M_CMD_RUN, s_motor.position_steps);
  motor_start_nonmove(s_motor.dir, MOTOR_STATE_CONTINUOUS, s_motor.cruise_freq_hz);
  return 0;
}

void Motor_Stop(void)
{
  if (!motor_is_running()) {
    motor_update_rest_state();
    return;
  }

  motor_motion_cancel();
  s_motor_diag.move_stop_count++;
  s_soft_stop_pending = 1u;
  s_home_phase = HOME_PHASE_IDLE;
  s_motor.target_freq_hz = s_motion_stop_hz;

  if (s_motor.current_freq_hz <= s_motion_stop_hz) {
    motor_finish_soft_stop();
  }
}

void Motor_EStop(void)
{
  motor_motion_cancel();
  motor_stop_immediate(1u, 1u);
}

int Motor_MoveSteps(uint32_t steps)
{
  if (steps == 0u) return -1;
  if (steps > (uint32_t)INT32_MAX) return -1;
  return Motor_MoveRelative(s_motor.dir ? (int32_t)steps : -(int32_t)steps);
}

int Motor_MoveRelative(int32_t delta_steps)
{
  uint32_t steps;
  int64_t target;

  /* 相对移动：delta_steps 表示“从当前机械坐标再移动多少步”。
   * delta_steps > 0：机械正向，DIR=1，顺时针，position_steps 增加。
   * delta_steps < 0：机械负向，DIR=0，逆时针，position_steps 减少。 */
  if (s_motor.fault != MOTOR_FAULT_NONE) return -4;
  if (s_motor.teach_mode) return -3;
  if (motor_is_running()) return -3;
  if (delta_steps == 0 || delta_steps == INT32_MIN) return -1;
  target = (int64_t)s_motor.position_steps + (int64_t)delta_steps;
  if (target > (int64_t)INT32_MAX || target < (int64_t)INT32_MIN) return -1;

  motor_auto_enable_for_motion();
  steps = (delta_steps > 0) ? (uint32_t)delta_steps : (uint32_t)(-delta_steps);
  s_motor_diag.move_start_count++;
  motor_select_move_profile(steps);
  motor_motion_start(RS485M_CMD_MOVE_REL, (int32_t)target);
  return motor_begin_profiled_move(delta_steps, MOTOR_STATE_MOVE);
}

int Motor_MoveTo(int32_t target_steps)
{
  int64_t delta;

  /* 绝对移动：target_steps 是目标机械坐标。
   * 方向由“目标机械坐标 - 当前机械坐标”决定：差值为正用 DIR=1，差值为负用 DIR=0。
   *
   * 当目标位置等于当前位置时，MOVE_ABS 应当视为“已经到位”的幂等成功操作，
   * 不能继续下传给 Motor_MoveRelative(0)，否则会被相对移动的 0 步保护误判为 BAD_ARG。
   * 但故障、示教模式、运行中这些真实异常仍需优先返回错误，避免掩盖状态问题。 */
  if (s_motor.fault != MOTOR_FAULT_NONE) return -4;
  if (s_motor.teach_mode) return -3;
  if (motor_is_running()) return -3;

  delta = (int64_t)target_steps - (int64_t)s_motor.position_steps;
  if (delta > (int64_t)INT32_MAX || delta < (int64_t)INT32_MIN) return -1;

  if (delta == 0) {
    motor_motion_start(RS485M_CMD_MOVE_ABS, target_steps);
    motor_motion_complete();
    motor_update_rest_state();
    return 0;
  }

  motor_auto_enable_for_motion();
  s_motor_diag.move_start_count++;
  motor_select_move_profile((delta > 0) ? (uint32_t)delta : (uint32_t)(-delta));
  motor_motion_start(RS485M_CMD_MOVE_ABS, target_steps);
  return motor_begin_profiled_move((int32_t)delta, MOTOR_STATE_MOVE);
}

int Motor_StartShake(uint32_t amp_steps, uint32_t peak_hz, uint32_t duration_ms)
{
  int rc;

  if (s_motor.node_id != MOTOR_NODE_CODE_X) return -1;
  if (s_motor.fault != MOTOR_FAULT_NONE) return -4;
  if (s_motor.teach_mode) return -3;
  if (motor_is_running()) return -3;
  if (amp_steps == 0u || amp_steps > (uint32_t)INT32_MAX / 2u) return -1;
  if (peak_hz < STEP_FREQ_MIN_HZ || peak_hz > STEP_FREQ_MAX_HZ) return -1;
  if (duration_ms == 0u) return -1;

  motor_auto_enable_for_motion();
  s_motor_diag.move_start_count++;
  s_motor.last_done_steps = 0u;
  s_home_phase = HOME_PHASE_IDLE;
  s_shake.active = 1u;
  s_shake.leg_done = 0u;
  s_shake.stop_requested = 0u;
  s_shake.phase = SHAKE_PHASE_TO_POS;
  s_shake.center_steps = s_motor.position_steps;
  s_shake.left_steps = s_motor.position_steps - (int32_t)amp_steps;
  s_shake.right_steps = s_motor.position_steps + (int32_t)amp_steps;
  s_shake.stop_ms = s_motor.uptime_ms + duration_ms;
  s_shake.peak_hz = clamp_freq(peak_hz);
  motor_motion_start(RS485M_CMD_SHAKE, s_shake.center_steps);

  rc = motor_shake_start_leg_to(s_shake.right_steps);
  if (rc != 0) {
    motor_motion_cancel();
    motor_clear_profile();
    motor_update_rest_state();
    return rc;
  }
  return 0;
}

int Motor_StartHome(void)
{
  if (s_motor.fault != MOTOR_FAULT_NONE) return -4;
  if (s_motor.teach_mode) return -3;
  if (motor_is_running()) return -3;

  if (!s_motor.enabled) {
    /* HOME 自带自动使能，便于独立调试。 */
    Motor_SetEnable(1u);
  }

  motor_clear_slip_slowdown();
  s_motor_diag.home_start_count++;
  s_motor.homed = 0u;
  s_motor.last_done_steps = 0u;
  s_home_deadline_ms = s_motor.uptime_ms + s_axis.home_timeout_ms;
  motor_motion_start(RS485M_CMD_HOME, 0);

  if (s_motor.zero_active) {
    motor_start_home_phase(HOME_PHASE_RELEASE);
  } else {
    motor_start_home_phase(HOME_PHASE_SEEK_FAST);
  }
  return 0;
}

void Motor_ClearFault(void)
{
  s_motor_diag.clear_fault_count++;
  s_motor.fault = MOTOR_FAULT_NONE;
  Motor_EStop();
}

void Motor_SetSlipDetectEnabled(uint8_t enable)
{
  uint8_t next = enable ? 1u : 0u;
  if (s_motor.slip_detect_enabled == next) return;
  s_motor.slip_detect_enabled = next;
  if (!s_motor.slip_detect_enabled) {
    motor_disable_slip_detection_runtime();
  } else {
    /* 重新打开监督后，从当前逻辑坐标重新对齐检查点，
       避免把关闭期间积累的历史差值直接当成新失步。 */
    motor_clear_slip_slowdown();
    motor_reset_encoder_slip_monitor();
    motor_reset_encoder_checkpoints();
  }
  s_axis.default_slip_detect = s_motor.slip_detect_enabled;
  motor_cfg_mark_dirty();
}

int Motor_SetPosition(int32_t pos_steps)
{
  if (motor_is_running()) return -3;
  s_motor.position_steps = pos_steps;
  s_motor.homed = 1u;
  motor_clear_slip_slowdown();
  motor_align_encoder_reference_to_position();
  motor_reset_encoder_slip_monitor();
  return 0;
}

int Motor_SyncPositionFromEncoder(void)
{
  if (motor_is_running()) return -3;
  if (!s_motor.encoder_valid || !s_motor.encoder_ref_valid) return -6;

  s_motor.position_steps = s_motor.manual_steps_est;
  s_motor.homed = 1u;
  motor_clear_slip_slowdown();
  motor_align_encoder_reference_to_position();
  motor_reset_encoder_slip_monitor();
  return 0;
}

int Motor_SetTeachMode(uint8_t mode)
{
  int rc;

  if (motor_is_running()) return -3;
  if (s_motor.fault != MOTOR_FAULT_NONE) return -4;

  switch (mode) {
    case 0u:
      if (!s_motor.teach_mode) return 0;
      s_motor.teach_mode = 0u;
      motor_clear_slip_slowdown();
      /* 退出并丢弃手动位置时，明确让 homed 失效，要求重新回零。 */
      s_motor.homed = 0u;
      motor_invalidate_encoder_reference();
      s_encoder_home_counts = s_motor.encoder_total_counts;
      s_motor.encoder_relative_counts = 0;
      motor_reset_encoder_slip_monitor();
      s_motor.enabled = s_teach_resume_enable ? 1u : 0u;
      motor_apply_enable_output(s_motor.enabled);
      motor_update_rest_state();
      return 0;

    case 1u:
      if (s_motor.teach_mode) return 0;
      s_teach_resume_enable = s_motor.enabled ? 1u : 0u;
      motor_clear_slip_slowdown();
      motor_reset_encoder_slip_monitor();
      /* 示教模式下自动失能，但保留现有零点参考与编码器跟踪。 */
      s_motor.teach_mode = 1u;
      s_motor.enabled = 0u;
      motor_apply_enable_output(0u);
      motor_update_rest_state();
      return 0;

    case 2u:
      if (!s_motor.teach_mode) {
        return Motor_SyncPositionFromEncoder();
      }
      rc = Motor_SyncPositionFromEncoder();
      if (rc != 0) return rc;
      s_motor.teach_mode = 0u;
      s_motor.enabled = s_teach_resume_enable ? 1u : 0u;
      motor_apply_enable_output(s_motor.enabled);
      motor_update_rest_state();
      return 0;

    default:
      return -1;
  }
}

static void motor_on_step_timer_update(void)
{
  if (!motor_is_running()) return;

  s_step_level ^= 1u;
  step_pin_write(s_step_level);

  if (s_step_level != 0u) {
    /* 机械坐标更新规则：DIR=1 正向加一，DIR=0 负向减一。 */
    if (s_motor.dir) s_motor.position_steps++;
    else             s_motor.position_steps--;

    if ((s_motor.state == MOTOR_STATE_MOVE || s_motor.state == MOTOR_STATE_SHAKE) && s_motor.move_remaining_steps > 0u) {
      s_motor.move_remaining_steps--;
      if (s_motor.move_remaining_steps == 0u) {
        if (s_motor.state == MOTOR_STATE_SHAKE) {
          motor_finish_shake_leg_hold();
        } else {
          motor_finish_move_complete();
        }
      }
    }
  }
}

void Motor_OnTimUpdateIrqFast(void)
{
  motor_on_step_timer_update();
}

void Motor_OnTimIrq(TIM_HandleTypeDef *htim)
{
  if (htim == NULL || htim->Instance != TIM2) return;
  if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) != RESET) {
    __HAL_TIM_CLEAR_IT(htim, TIM_IT_UPDATE);
  }
  motor_on_step_timer_update();
}

uint8_t Motor_IsZeroRaw(void) { return s_motor.zero_raw; }
uint8_t Motor_IsZeroActive(void) { return s_motor.zero_active; }
uint8_t Motor_IsSlipSlowdownActive(void) { return s_slip_pi_active; }
uint8_t Motor_IsSlipDetectEnabled(void) { return s_motor.slip_detect_enabled; }

const motor_persist_cfg_t* Motor_GetPersistCfg(void)
{
  uint32_t now = HAL_GetTick();
  memset(&s_persist_view, 0, sizeof(s_persist_view));
  s_persist_view.loaded_from_flash = s_cfg_loaded_from_flash;
  s_persist_view.dirty = s_cfg_dirty;
  s_persist_view.dir = s_motor.dir;
  s_persist_view.micro = s_motor.micro;
  s_persist_view.slip_detect_enabled = s_motor.slip_detect_enabled;
  s_persist_view.cruise_hz = s_axis.cruise_hz;
  s_persist_view.start_hz = s_axis.start_hz;
  s_persist_view.acc_hz_per_s = s_axis.acc_hz_per_s;
  s_persist_view.dec_hz_per_s = s_axis.dec_hz_per_s;
  s_persist_view.short_threshold_steps = s_axis.short_move_threshold_steps;
  s_persist_view.short_cruise_hz = s_axis.short_cruise_hz;
  s_persist_view.short_start_hz = s_axis.short_start_hz;
  s_persist_view.short_acc_hz_per_s = s_axis.short_acc_hz_per_s;
  s_persist_view.short_dec_hz_per_s = s_axis.short_dec_hz_per_s;
  s_persist_view.home_release_hz = s_axis.home_release_hz;
  s_persist_view.home_fast_hz = s_axis.home_fast_hz;
  s_persist_view.home_backoff_hz = s_axis.home_backoff_hz;
  s_persist_view.home_slow_hz = s_axis.home_slow_hz;
  s_persist_view.home_timeout_ms = s_axis.home_timeout_ms;
  s_persist_view.flash_addr = motor_flash_addr();
  if (s_cfg_dirty && !tick_reached32(now, s_cfg_save_deadline_ms)) {
    s_persist_view.save_defer_ms = (uint16_t)(s_cfg_save_deadline_ms - now);
  } else {
    s_persist_view.save_defer_ms = 0u;
  }
  return &s_persist_view;
}

uint8_t Motor_WasLoadedFromFlash(void)
{
  return s_cfg_loaded_from_flash;
}

uint8_t Motor_IsConfigDirty(void)
{
  return s_cfg_dirty;
}

int Motor_SaveConfigNow(void)
{
  if (motor_is_running()) return -3; /* 运动中禁止显式保存，协议层返回 BUSY。 */
  return motor_cfg_flash_save();
}
const motor_state_t* Motor_GetState(void) { return (const motor_state_t*)&s_motor; }
void Motor_ClearMoveDoneFlag(void) {}

uint8_t Motor_GetHomePhase(void)
{
  return (uint8_t)s_home_phase;
}

const motor_diag_t* Motor_GetDiag(void)
{
  return &s_motor_diag;
}

const diag_last_error_t* Motor_GetLastError(void)
{
  return &s_motor_last_error;
}

void Motor_ClearDiag(void)
{
  memset(&s_motor_diag, 0, sizeof(s_motor_diag));
  memset(&s_motor_last_error, 0, sizeof(s_motor_last_error));
}
