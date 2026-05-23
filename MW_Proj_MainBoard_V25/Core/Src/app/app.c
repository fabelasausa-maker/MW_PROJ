#include "app/app.h"
#include "app/app_cmd.h"
#include "app/app_workflow.h"
#include "drv/drv_pump.h"
#include "drv/drv_sensors.h"
#include "drv/drv_valve.h"
#include "bsp/bsp_board.h"
#include "svc/svc_hmi.h"
#include "svc/svc_log.h"
#include "svc/svc_params.h"
#include "svc/svc_rs485_master.h"
#include "svc/svc_voice.h"
#include "usart.h"
#include <string.h>

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

static volatile uint32_t g_ms = 0u;
static volatile uint8_t g_tick10 = 0u;
static sensors_t g_sns;
static uint8_t g_level_prev_valid = 0u;
static uint8_t g_level_prev = 0u;
static uint8_t g_fg_prev_valid = 0u;
static uint8_t g_fg_prev = 0u;
static uint16_t g_run_led_elapsed_ms = 0u;
static uint16_t g_run_led_phase_ms = 0u;
static uint8_t g_run_led_boot_phase = 1u;

#define AXIS_RECOVERY_DELAY_MS   2000u
#define RUN_LED_BOOT_MS          2000u
#define RUN_LED_BOOT_BLINK_MS    100u
#define RUN_LED_HEARTBEAT_MS     1000u
#define RUN_LED_HEARTBEAT_ON_MS  100u
#define LIQ_FULL_VALVE_OFF_DELAY_MS   300u
#define ZERO_HOME_LATCH_X_TIMEOUT_MS   8000u
#define ZERO_HOME_LATCH_Z_TIMEOUT_MS  12000u
#define ZERO_HOME_LATCH_RETRY_DELAY_MS  200u
#define ZERO_HOME_LATCH_RETRY_MAX        3u

/* APP层坐标规则与 app_cmd.c 保持一致：
 * 机械坐标以回零点为 0；DIR=0 为机械负向，DIR=1 为机械正向。
 * 这里的 0/1 只控制用户虚拟坐标与机械坐标的映射，不改变从板 DIR 定义。 */
#define APP_AXIS_USER_SIGN_X           1u  /* 当前默认1：用户正方向与机械方向相反，用于兼容旧版方向效果 */
#define APP_AXIS_USER_SIGN_Z           1u  /* 当前默认1：用户正方向与机械方向相反，用于兼容旧版方向效果 */
#define Z_XHOME_SAFE_MAX_MAJOR        4u
#define Z_XHOME_PREP_TARGET_MAJOR     3u

typedef enum {
  AXIS_RECOVERY_IDLE = 0u,
  AXIS_RECOVERY_WAIT,
  AXIS_RECOVERY_CLEAR,
  AXIS_RECOVERY_HOME
} axis_recovery_stage_t;

typedef enum {
  AXIS_BOOT_HOME_WAIT_ONLINE = 0u,
  AXIS_BOOT_HOME_RUN,
  AXIS_BOOT_HOME_DONE
} axis_boot_home_stage_t;

typedef struct {
  uint8_t seen;
  uint8_t online;
  uint8_t state;
  uint8_t enabled;
  uint8_t homed;
  uint8_t fault;
  uint8_t slip_detect_enabled;
} axis_snapshot_t;

static axis_snapshot_t g_axis_snapshot[2];

typedef struct {
  uint8_t retry_used;
  uint8_t limit_reported;
  axis_recovery_stage_t stage;
  uint32_t deadline_ms;
} axis_recovery_t;

typedef struct {
  uint8_t done;
} axis_boot_home_t;

static axis_recovery_t g_axis_recovery[2];
static axis_boot_home_t g_axis_boot[2];
static axis_boot_home_stage_t g_axis_boot_home = AXIS_BOOT_HOME_WAIT_ONLINE;
static uint8_t g_x_home_safe_pending = 0u;
static app_diag_t g_app_diag;
typedef struct {
  uint8_t active;
  uint8_t valves_closed;
  uint32_t valve_deadline_ms;
} liquid_full_trip_t;

static liquid_full_trip_t g_liq_full_trip;

static uint32_t app_axis_major_tick_steps(uint8_t micro_code);

typedef struct {
  uint8_t active;
  uint8_t setpos_sent;
  uint8_t retry_count;
  uint32_t setpos_req_id;
  uint32_t deadline_ms;
  uint32_t retry_due_ms;
} axis_zero_home_latch_t;

static axis_zero_home_latch_t g_zero_home[2];

static axis_zero_home_latch_t* app_zero_home_slot(uint8_t addr)
{
  if (addr == RS485M_NODE_X) return &g_zero_home[0];
  if (addr == RS485M_NODE_Z) return &g_zero_home[1];
  return NULL;
}

static uint8_t app_axis_zero_sensor_homed(const rs485m_node_cache_t *node)
{
  uint32_t major;
  int32_t pos;

  if (node == NULL || !node->online) return 0u;
  if (!node->status.zero_active) return 0u;
  if (node->status.state != RS485M_STATE_IDLE) return 0u;
  major = app_axis_major_tick_steps(node->status.micro);
  if (major == 0u) return 0u;
  pos = node->status.position_steps;
  if (pos < 0) pos = -pos;
  return ((uint32_t)pos <= (major / 2u + 1u)) ? 1u : 0u;
}

uint8_t APP_AxisIsEffectivelyHomed(uint8_t addr)
{
  const rs485m_node_cache_t *node = RS485M_GetNode(addr);
  if (node == NULL || !node->online) return 0u;
  if (node->status.homed) return 1u;
  return app_axis_zero_sensor_homed(node);
}

void APP_RequestAxisZeroHomeLatch(uint8_t addr)
{
  axis_zero_home_latch_t *slot = app_zero_home_slot(addr);
  if (slot == NULL) return;
  memset(slot, 0, sizeof(*slot));
  slot->active = 1u;
  slot->deadline_ms = HAL_GetTick() + ((addr == RS485M_NODE_X) ? ZERO_HOME_LATCH_X_TIMEOUT_MS : ZERO_HOME_LATCH_Z_TIMEOUT_MS);
}

void APP_CancelAxisZeroHomeLatch(uint8_t addr)
{
  axis_zero_home_latch_t *slot = app_zero_home_slot(addr);
  if (slot == NULL) return;
  memset(slot, 0, sizeof(*slot));
}

static void app_axis_zero_home_retry_or_fail(uint8_t addr, axis_zero_home_latch_t *slot, const char *reason)
{
  if (slot == NULL) return;

  if (slot->retry_count < ZERO_HOME_LATCH_RETRY_MAX) {
    slot->retry_count++;
    slot->setpos_sent = 0u;
    slot->setpos_req_id = 0u;
    slot->retry_due_ms = HAL_GetTick() + ZERO_HOME_LATCH_RETRY_DELAY_MS;
    LOG_Printf("EVT ZERO-LATCH %s RETRY %u/%u addr=0x%02X\r\n",
               (reason != NULL) ? reason : "FAIL",
               (unsigned)slot->retry_count,
               (unsigned)ZERO_HOME_LATCH_RETRY_MAX,
               addr);
    return;
  }

  LOG_Printf("ERR ZERO-LATCH %s addr=0x%02X\r\n",
             (reason != NULL) ? reason : "FAIL",
             addr);
  memset(slot, 0, sizeof(*slot));
}

static void app_axis_zero_home_task(uint8_t addr)
{
  axis_zero_home_latch_t *slot = app_zero_home_slot(addr);
  const rs485m_node_cache_t *node = RS485M_GetNode(addr);
  uint32_t now = HAL_GetTick();
  int rc;

  if (slot == NULL || !slot->active) return;
  if (node == NULL || !node->online) {
    LOG_Printf("ERR ZERO-LATCH OFFLINE addr=0x%02X\r\n", addr);
    memset(slot, 0, sizeof(*slot));
    return;
  }
  if (node->status.homed) {
    memset(slot, 0, sizeof(*slot));
    return;
  }
  if ((int32_t)(now - slot->deadline_ms) >= 0) {
    LOG_Printf("ERR ZERO-LATCH DEADLINE addr=0x%02X\r\n", addr);
    memset(slot, 0, sizeof(*slot));
    return;
  }

  if (slot->setpos_sent) {
    rs485m_req_info_t req;

    rc = RS485M_GetReqInfo(slot->setpos_req_id, &req);
    if (rc != 0) {
      app_axis_zero_home_retry_or_fail(addr, slot, "REQMISS");
      return;
    }

    if (req.state == RS485M_REQ_STATE_PENDING) {
      return;
    }

    if (req.state == RS485M_REQ_STATE_DONE && req.result == RS485M_RES_OK) {
      LOG_Printf("EVT ZERO-LATCH SETPOS-OK addr=0x%02X req=%lu seq=%u\r\n",
                 addr,
                 (unsigned long)req.req_id,
                 (unsigned)req.seq);
      memset(slot, 0, sizeof(*slot));
      return;
    }

    app_axis_zero_home_retry_or_fail(addr, slot, "SETPOS");
    return;
  }

  if ((int32_t)(now - slot->retry_due_ms) < 0) return;
  if (!app_axis_zero_sensor_homed(node)) return;
  if (RS485M_IsBusy()) return;

  rc = RS485M_SetPosition(addr, 0);
  if (rc == 0) {
    slot->setpos_sent = 1u;
    slot->setpos_req_id = RS485M_GetLastSubmitReqId();
    LOG_Printf("EVT ZERO-LATCH SETPOS addr=0x%02X req=%lu\r\n",
               addr,
               (unsigned long)slot->setpos_req_id);
  } else if (rc != -2) {
    app_axis_zero_home_retry_or_fail(addr, slot, "SEND");
  }
}


static void app_run_led_task(void)
{
  if (APP_IsSoakActive()) {
    BSP_RunLed_Set(1u);
    return;
  }

  if (g_run_led_boot_phase) {
    BSP_RunLed_Set((((g_run_led_phase_ms / RUN_LED_BOOT_BLINK_MS) & 1u) == 0u) ? 1u : 0u);

    if (++g_run_led_elapsed_ms >= RUN_LED_BOOT_MS) {
      g_run_led_boot_phase = 0u;
      g_run_led_phase_ms = 0u;
      BSP_RunLed_Set(1u);
      return;
    }

    g_run_led_phase_ms++;
    return;
  }

  BSP_RunLed_Set((g_run_led_phase_ms < RUN_LED_HEARTBEAT_ON_MS) ? 1u : 0u);
  g_run_led_phase_ms++;
  if (g_run_led_phase_ms >= RUN_LED_HEARTBEAT_MS) {
    g_run_led_phase_ms = 0u;
  }
}

static void app_report_all_states(void)
{
  g_app_diag.init_reports++;
  CMD_ReportInitState(Sensors_GetFullWater(),
                      (uint16_t)(Pump_GetFixedDuty(PUMP_M1_FEED) / 10u),
                      Pump_IsRunning(PUMP_M1_FEED),
                      (uint16_t)(Pump_GetFixedDuty(PUMP_M2_WASTE) / 10u),
                      Pump_IsRunning(PUMP_M2_WASTE),
                      Valve_GetState(VALVE_CH1),
                      Valve_GetState(VALVE_CH2),
                      Valve_GetState(VALVE_CH3));
  CMD_ReportFgState(Sensors_GetPE3(), BSP_PE3_GetRaw());
}

static axis_snapshot_t* app_axis_snapshot(uint8_t addr)
{
  if (addr == RS485M_NODE_X) return &g_axis_snapshot[0];
  if (addr == RS485M_NODE_Z) return &g_axis_snapshot[1];
  return NULL;
}

static axis_recovery_t* app_axis_recovery(uint8_t addr)
{
  if (addr == RS485M_NODE_X) return &g_axis_recovery[0];
  if (addr == RS485M_NODE_Z) return &g_axis_recovery[1];
  return NULL;
}

static axis_boot_home_t* app_axis_boot(uint8_t addr)
{
  if (addr == RS485M_NODE_X) return &g_axis_boot[0];
  if (addr == RS485M_NODE_Z) return &g_axis_boot[1];
  return NULL;
}

static void app_axis_snapshot_store(axis_snapshot_t *snap, const rs485m_node_cache_t *node)
{
  if (snap == NULL || node == NULL) return;
  snap->seen = 1u;
  snap->online = node->online;
  snap->state = node->status.state;
  snap->enabled = node->status.enabled;
  snap->homed = node->status.homed;
  snap->fault = node->status.fault;
  snap->slip_detect_enabled = node->status.slip_detect_enabled;
}

static void app_axis_report_if_changed(uint8_t addr)
{
  axis_snapshot_t *snap = app_axis_snapshot(addr);
  const rs485m_node_cache_t *node = RS485M_GetNode(addr);
  uint8_t changed;

  if (snap == NULL || node == NULL) return;

  if (!snap->seen) {
    if (node->online) {
      g_app_diag.init_reports++;
      CMD_ReportAxisInit(addr, node);
      app_axis_snapshot_store(snap, node);
    }
    return;
  }

  changed = 0u;
  if (snap->online != node->online) changed = 1u;
  else if (node->online) {
    if (snap->state != node->status.state) changed = 1u;
    if (snap->enabled != node->status.enabled) changed = 1u;
    if (snap->homed != node->status.homed) changed = 1u;
    if (snap->fault != node->status.fault) changed = 1u;
    if (snap->slip_detect_enabled != node->status.slip_detect_enabled) changed = 1u;
  }

  if (changed) {
    if (snap->online && !node->online) g_app_diag.axis_offline_count++;
    g_app_diag.state_change_reports++;
    CMD_ReportAxisEvent(addr, node);
    app_axis_snapshot_store(snap, node);
  }
}

static uint8_t app_axis_is_stall_fault(const rs485m_node_cache_t *node)
{
  if (node == NULL || !node->online) return 0u;
  return ((node->status.fault & RS485M_FAULT_ENCODER_SLIP) != 0u) ? 1u : 0u;
}

static uint8_t app_axis_is_healthy(uint8_t addr, const rs485m_node_cache_t *node)
{
  if (node == NULL || !node->online) return 0u;
  return (node->status.fault == RS485M_FAULT_NONE &&
          APP_AxisIsEffectivelyHomed(addr) &&
          node->status.state == RS485M_STATE_IDLE) ? 1u : 0u;
}

static uint8_t app_axis_is_boot_healthy(const rs485m_node_cache_t *node)
{
  if (node == NULL || !node->online) return 0u;
  return (node->status.fault == RS485M_FAULT_NONE &&
          node->status.homed &&
          node->status.state == RS485M_STATE_IDLE) ? 1u : 0u;
}

static uint32_t app_axis_micro_divisor(uint8_t micro)
{
  switch (micro) {
    case 4u:  return 4u;
    case 8u:  return 8u;
    case 16u: return 16u;
    case 32u: return 32u;
    default:  return 8u;
  }
}

static uint32_t app_axis_major_tick_steps(uint8_t micro_code)
{
  return 100u * app_axis_micro_divisor(micro_code);
}

static int32_t app_axis_user_sign(uint8_t addr)
{
  /* 与 app_cmd.c 保持一致：宏值 0 表示同向，1 表示反向。 */
  if (addr == RS485M_NODE_X) return APP_AXIS_USER_SIGN_X ? -1 : 1;
  if (addr == RS485M_NODE_Z) return APP_AXIS_USER_SIGN_Z ? -1 : 1;
  return 1;
}

static int32_t app_axis_user_to_machine(uint8_t addr, int32_t user_steps)
{
  int64_t v = (int64_t)user_steps * (int64_t)app_axis_user_sign(addr);
  if (v > INT32_MAX) v = INT32_MAX;
  if (v < INT32_MIN) v = INT32_MIN;
  return (int32_t)v;
}
static uint8_t app_z_in_major_window(const rs485m_node_cache_t *z, uint32_t major_min, uint32_t major_max)
{
  int64_t user_steps;
  int64_t min_steps;
  int64_t max_steps;
  uint32_t major_steps;

  if (z == NULL || !z->online) return 0u;

  major_steps = app_axis_major_tick_steps(z->status.micro);
  user_steps = (int64_t)z->status.position_steps * (int64_t)app_axis_user_sign(RS485M_NODE_Z);
  min_steps = (int64_t)major_min * (int64_t)major_steps;
  max_steps = (int64_t)major_max * (int64_t)major_steps;

  return (user_steps >= min_steps && user_steps <= max_steps) ? 1u : 0u;
}

static uint8_t app_z_allows_x_home(const rs485m_node_cache_t *z)
{
  return (app_axis_is_healthy(RS485M_NODE_Z, z) && app_z_in_major_window(z, 0u, Z_XHOME_SAFE_MAX_MAJOR)) ? 1u : 0u;
}

static int32_t app_z_xhome_prep_target_machine(const rs485m_node_cache_t *z)
{
  uint32_t major_steps;
  int64_t user_steps;

  if (z == NULL) return 0;
  major_steps = app_axis_major_tick_steps(z->status.micro);
  user_steps = (int64_t)Z_XHOME_PREP_TARGET_MAJOR * (int64_t)major_steps;
  if (user_steps > INT32_MAX) user_steps = INT32_MAX;
  return app_axis_user_to_machine(RS485M_NODE_Z, (int32_t)user_steps);
}

static void app_try_prepare_z_for_x_home(uint8_t report_event)
{
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  int rc;

  if (z == NULL || !z->online) return;
  if (!app_axis_is_healthy(RS485M_NODE_Z, z)) return;
  if (app_z_in_major_window(z, 0u, Z_XHOME_SAFE_MAX_MAJOR)) return;

  rc = RS485M_MoveAbsolute(RS485M_NODE_Z, app_z_xhome_prep_target_machine(z));
  if (rc == 0 && report_event) {
    CMD_ReportAxisAuto(RS485M_NODE_Z, "XHOME-SAFE-ZP3");
  }
}

static void app_x_home_safe_task(void)
{
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  int rc;

  if (g_x_home_safe_pending == 0u) return;

  if (x == NULL || z == NULL || !x->online || !z->online) {
    CMD_ReportAxisAuto(RS485M_NODE_X, "XHOME-SAFE-OFFLINE");
    g_x_home_safe_pending = 0u;
    return;
  }

  if (x->status.state == RS485M_STATE_HOMING) {
    g_x_home_safe_pending = 0u;
    return;
  }

  if (x->status.fault != RS485M_FAULT_NONE) {
    CMD_ReportAxisAuto(RS485M_NODE_X, "XHOME-SAFE-XFAULT");
    g_x_home_safe_pending = 0u;
    return;
  }

  if (app_z_allows_x_home(z)) {
    rc = RS485M_Home(RS485M_NODE_X);
    if (rc == 0) {
      CMD_ReportAxisAuto(RS485M_NODE_X, "HOME");
      g_x_home_safe_pending = 0u;
    }
    return;
  }

  if (z->status.fault != RS485M_FAULT_NONE) {
    rc = RS485M_ClearFault(RS485M_NODE_Z);
    if (rc == 0) {
      CMD_ReportAxisAuto(RS485M_NODE_Z, "XHOME-SAFE-CLEAR");
    }
    return;
  }

  if (!APP_AxisIsEffectivelyHomed(RS485M_NODE_Z)) {
    if (z->status.state != RS485M_STATE_HOMING) {
      rc = RS485M_Home(RS485M_NODE_Z);
      if (rc == 0) {
        CMD_ReportAxisAuto(RS485M_NODE_Z, "XHOME-SAFE-HOME");
      }
    }
    return;
  }

  if (z->status.state != RS485M_STATE_IDLE) {
    return;
  }

  if (!app_z_in_major_window(z, 0u, Z_XHOME_SAFE_MAX_MAJOR)) {
    rc = RS485M_MoveAbsolute(RS485M_NODE_Z, app_z_xhome_prep_target_machine(z));
    if (rc == 0) {
      CMD_ReportAxisAuto(RS485M_NODE_Z, "XHOME-SAFE-ZP3");
    }
    return;
  }
}

static uint8_t app_axis_home_permitted(uint8_t addr)
{
  if (addr == RS485M_NODE_X) {
    return app_z_allows_x_home(RS485M_GetNode(RS485M_NODE_Z));
  }
  return 1u;
}

static void app_axis_boot_home_axis(uint8_t addr)
{
  axis_boot_home_t *boot = app_axis_boot(addr);
  const rs485m_node_cache_t *node = RS485M_GetNode(addr);
  int rc;

  if (boot == NULL || node == NULL || !node->online || boot->done) return;

  if (app_axis_is_boot_healthy(node)) {
    CMD_ReportAxisAuto(addr, "OK");
    boot->done = 1u;
    return;
  }

  if (!node->status.enabled) {
    rc = RS485M_SetEnable(addr, 1u);
    if (rc == 0) {
      g_app_diag.boot_home_cmds++;
      CMD_ReportAxisAuto(addr, "ENABLE");
    }
    return;
  }

  if (node->status.fault != RS485M_FAULT_NONE) {
    rc = RS485M_ClearFault(addr);
    if (rc == 0) {
      g_app_diag.boot_home_cmds++;
      CMD_ReportAxisAuto(addr, "CLEAR");
    }
    return;
  }

  if (addr == RS485M_NODE_X && !app_axis_home_permitted(addr)) {
    app_try_prepare_z_for_x_home(1u);
    return;
  }

  if (node->status.state != RS485M_STATE_HOMING) {
    rc = RS485M_Home(addr);
    if (rc == 0) {
      g_app_diag.boot_home_cmds++;
      CMD_ReportAxisAuto(addr, "HOME");
    }
  }
}

static void app_axis_boot_home_task(void)
{
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  axis_boot_home_t *boot_x = app_axis_boot(RS485M_NODE_X);
  axis_boot_home_t *boot_z = app_axis_boot(RS485M_NODE_Z);

  switch (g_axis_boot_home) {
    case AXIS_BOOT_HOME_WAIT_ONLINE:
      if (x != NULL && z != NULL && x->online && z->online) {
        memset(g_axis_boot, 0, sizeof(g_axis_boot));
        g_axis_boot_home = AXIS_BOOT_HOME_RUN;
      }
      break;

    case AXIS_BOOT_HOME_RUN:
      if (x == NULL || z == NULL || !x->online || !z->online) {
        memset(g_axis_boot, 0, sizeof(g_axis_boot));
        g_axis_boot_home = AXIS_BOOT_HOME_WAIT_ONLINE;
        break;
      }

      app_axis_boot_home_axis(RS485M_NODE_Z);
      app_axis_boot_home_axis(RS485M_NODE_X);

      if (boot_x != NULL && boot_z != NULL && boot_x->done && boot_z->done) {
        g_axis_boot_home = AXIS_BOOT_HOME_DONE;
      }
      break;

    case AXIS_BOOT_HOME_DONE:
    default:
      break;
  }
}

static void app_axis_recovery_reset(axis_recovery_t *recovery)
{
  if (recovery == NULL) return;
  recovery->stage = AXIS_RECOVERY_IDLE;
  recovery->deadline_ms = 0u;
}

static void app_axis_recovery_task(uint8_t addr)
{
  axis_recovery_t *recovery = app_axis_recovery(addr);
  const rs485m_node_cache_t *node = RS485M_GetNode(addr);
  uint8_t stall_fault;
  int rc;

  if (recovery == NULL || node == NULL) return;

  if (app_axis_is_healthy(addr, node)) {
    if (recovery->stage != AXIS_RECOVERY_IDLE) {
      CMD_ReportAxisRecovery(addr, "OK");
    }
    recovery->retry_used = 0u;
    recovery->limit_reported = 0u;
    app_axis_recovery_reset(recovery);
    return;
  }

  if (!node->online) return;

  stall_fault = app_axis_is_stall_fault(node);

  switch (recovery->stage) {
    case AXIS_RECOVERY_IDLE:
      if (stall_fault) {
        if (!recovery->retry_used) {
          recovery->retry_used = 1u;
          recovery->limit_reported = 0u;
          recovery->stage = AXIS_RECOVERY_WAIT;
          recovery->deadline_ms = HAL_GetTick() + AXIS_RECOVERY_DELAY_MS;
          CMD_ReportAxisRecovery(addr, "WAIT2S");
        } else if (!recovery->limit_reported) {
          recovery->limit_reported = 1u;
          CMD_ReportAxisRecovery(addr, "LIMIT");
        }
      }
      break;

    case AXIS_RECOVERY_WAIT:
      if ((int32_t)(HAL_GetTick() - recovery->deadline_ms) < 0) {
        break;
      }

      if (node->status.fault != RS485M_FAULT_NONE) {
        rc = RS485M_ClearFault(addr);
        if (rc == 0) {
          g_app_diag.recovery_cmds++;
          recovery->stage = AXIS_RECOVERY_CLEAR;
          CMD_ReportAxisRecovery(addr, "CLEAR");
        }
      } else if (app_axis_home_permitted(addr)) {
        rc = RS485M_Home(addr);
        if (rc == 0) {
          g_app_diag.recovery_cmds++;
          recovery->stage = AXIS_RECOVERY_HOME;
          CMD_ReportAxisRecovery(addr, "HOME");
        }
      } else if (addr == RS485M_NODE_X) {
        app_try_prepare_z_for_x_home(1u);
      }
      break;

    case AXIS_RECOVERY_CLEAR:
      if (node->status.fault != RS485M_FAULT_NONE) {
        if (!stall_fault) {
          CMD_ReportAxisRecovery(addr, "FAIL");
          app_axis_recovery_reset(recovery);
        }
        break;
      }

      if (app_axis_home_permitted(addr)) {
        rc = RS485M_Home(addr);
        if (rc == 0) {
          g_app_diag.recovery_cmds++;
          recovery->stage = AXIS_RECOVERY_HOME;
          CMD_ReportAxisRecovery(addr, "HOME");
        }
      } else if (addr == RS485M_NODE_X) {
        app_try_prepare_z_for_x_home(1u);
      }
      break;

    case AXIS_RECOVERY_HOME:
      if (node->status.fault != RS485M_FAULT_NONE) {
        CMD_ReportAxisRecovery(addr, "FAIL");
        app_axis_recovery_reset(recovery);
        break;
      }

      if (APP_AxisIsEffectivelyHomed(addr) && node->status.state == RS485M_STATE_IDLE) {
        CMD_ReportAxisRecovery(addr, "OK");
        recovery->retry_used = 0u;
        recovery->limit_reported = 0u;
        app_axis_recovery_reset(recovery);
      }
      break;

    default:
      app_axis_recovery_reset(recovery);
      break;
  }
}

void APP_Init(void)
{
  BSP_InitSafeState();
  LOG_Init();
  Valve_Init();
  Pump_Init();
  Sensors_Init();
  HMI_Init();
  VOICE_Init();
  PARAM_Init();
  memset(g_axis_snapshot, 0, sizeof(g_axis_snapshot));
  memset(g_axis_recovery, 0, sizeof(g_axis_recovery));
  memset(g_axis_boot, 0, sizeof(g_axis_boot));
  memset(&g_app_diag, 0, sizeof(g_app_diag));
  memset(&g_liq_full_trip, 0, sizeof(g_liq_full_trip));
  APP_Workflow_ClearState();
  g_run_led_elapsed_ms = 0u;
  g_run_led_phase_ms = 0u;
  g_run_led_boot_phase = 1u;
  g_axis_boot_home = AXIS_BOOT_HOME_WAIT_ONLINE;
  RS485M_Init(&huart2);
  CMD_Init(&huart3, &huart1);
  APP_Workflow_Init();
}

static uint8_t app_is_waste_full_state(uint8_t level_sw, uint8_t raw)
{
  /* 现场口径：调试串口打印为“EVT LEVEL PC3=0 RAW=1”时表示废液满。 */
  return ((level_sw == 0u) && (raw == 1u)) ? 1u : 0u;
}

static void app_liq_full_trip_start(uint8_t level_sw, uint8_t raw)
{
  Pump_Stop(PUMP_M1_FEED);
  Pump_Stop(PUMP_M2_WASTE);

  if (g_liq_full_trip.active == 0u) {
    g_liq_full_trip.active = 1u;
    g_liq_full_trip.valves_closed = 0u;
    g_liq_full_trip.valve_deadline_ms = HAL_GetTick() + LIQ_FULL_VALVE_OFF_DELAY_MS;
    g_app_diag.waste_full_trip_count++;
    CMD_ReportWasteFullAction("PUMPS-OFF", level_sw, raw);
  }
}

static void app_liq_full_trip_task(void)
{
  uint8_t level_sw = Sensors_GetFullWater();
  uint8_t raw = BSP_FullWater_GetRaw();

  if (!app_is_waste_full_state(level_sw, raw)) {
    g_liq_full_trip.active = 0u;
    g_liq_full_trip.valves_closed = 0u;
    g_liq_full_trip.valve_deadline_ms = 0u;
    return;
  }

  Pump_Stop(PUMP_M1_FEED);
  Pump_Stop(PUMP_M2_WASTE);

  if (!g_liq_full_trip.active) {
    app_liq_full_trip_start(level_sw, raw);
    return;
  }

  if (!g_liq_full_trip.valves_closed && (int32_t)(HAL_GetTick() - g_liq_full_trip.valve_deadline_ms) >= 0) {
    Valve_AllOff();
    g_liq_full_trip.valves_closed = 1u;
    CMD_ReportWasteFullAction("VALVES-OFF", level_sw, raw);
  } else if (g_liq_full_trip.valves_closed) {
    /* 废液持续满位期间，保持三阀关闭，避免手动误开。 */
    Valve_AllOff();
  }
}




int APP_RequestXHomeSafe(void)
{
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);

  if (x == NULL || z == NULL || !x->online || !z->online) return -1;
  g_x_home_safe_pending = 1u;
  app_x_home_safe_task();
  return 0;
}

void APP_CancelAutoHome(void)
{
  g_x_home_safe_pending = 0u;
  if (g_axis_boot_home != AXIS_BOOT_HOME_DONE) {
    g_app_diag.auto_home_cancel_count++;
    memset(g_axis_boot, 0, sizeof(g_axis_boot));
    g_axis_boot_home = AXIS_BOOT_HOME_DONE;
  }
}

void APP_Tick1ms(void)
{
  g_ms++;
  app_run_led_task();
  Pump_Task1ms();
  if ((g_ms % 10u) == 0u) {
    g_tick10 = 1u;
  }
}

void APP_Loop(void)
{
  if (g_tick10) {
    uint8_t now;

    g_tick10 = 0u;
    Sensors_Poll10ms(&g_sns);
    HMI_Task10ms();
    VOICE_Task10ms();

    now = Sensors_GetFullWater();
    if (!g_level_prev_valid) {
      uint8_t raw = BSP_FullWater_GetRaw();
      g_level_prev_valid = 1u;
      g_level_prev = now;
      app_report_all_states();
      if (app_is_waste_full_state(now, raw)) {
        CMD_ReportLevelChange(now, raw);
        app_liq_full_trip_start(now, raw);
      }
    } else if (now != g_level_prev) {
      uint8_t raw = BSP_FullWater_GetRaw();
      g_level_prev = now;
      CMD_ReportLevelChange(now, raw);
      if (app_is_waste_full_state(now, raw)) {
        app_liq_full_trip_start(now, raw);
      }
    }

    now = Sensors_GetPE3();
    if (!g_fg_prev_valid) {
      g_fg_prev_valid = 1u;
      g_fg_prev = now;
    } else if (now != g_fg_prev) {
      g_fg_prev = now;
      CMD_ReportFgState(now, BSP_PE3_GetRaw());
    }
  }

  CMD_Task();
  RS485M_Task();
  PARAM_Task();
  app_liq_full_trip_task();
  APP_Workflow_Task();
  app_axis_zero_home_task(RS485M_NODE_X);
  app_axis_zero_home_task(RS485M_NODE_Z);
  app_x_home_safe_task();
  app_axis_boot_home_task();
  app_axis_report_if_changed(RS485M_NODE_X);
  app_axis_report_if_changed(RS485M_NODE_Z);

  /* 工作流运行期间暂停自动故障恢复，避免恢复任务抢占RS485并打乱流程状态机。
   * 等工作流完全退出、泵阀由流程确认关闭后，再允许自动恢复接管。 */
  if (!APP_IsWorkflowActive()) {
    app_axis_recovery_task(RS485M_NODE_X);
    app_axis_recovery_task(RS485M_NODE_Z);
  }
}

const app_diag_t* APP_GetDiag(void)
{
  return &g_app_diag;
}

void APP_ClearDiag(void)
{
  memset(&g_app_diag, 0, sizeof(g_app_diag));
  memset(&g_liq_full_trip, 0, sizeof(g_liq_full_trip));
  APP_Workflow_ClearState();
}
