#include "app/app_workflow.h"
#include "app/app.h"
#include "app/app_cmd.h"
#include "drv/drv_pump.h"
#include "drv/drv_sensors.h"
#include "drv/drv_valve.h"
#include "bsp/bsp_board.h"
#include "svc/svc_params.h"
#include "svc/svc_rs485_master.h"
#include <limits.h>
#include <stdio.h>
#include <string.h>

#define WF_RS485_DEFER_MS              120u
#define WF_STATUS_POLL_MS              150u
#define WF_MOVE_CMD_RETRY_MS           200u
#define WF_OFFLINE_GRACE_MS           3000u
#define WF_STATUS_STALE_MS            5000u
#define WF_MOTION_STATUS_FRESH_MS      500u
#define WF_MOTION_NO_PROGRESS_MS      3000u
#define WF_MOTION_HARD_LIMIT_MULT        3u
#define WF_ABORT_STOP_RETRY_MS           80u
#define WF_HOME_CMD_MAX_RETRY             3u  /* HOME命令被BUSY/UART异常拒绝时最多重试次数 */

#define DRAIN_VALVE_DELAY_MS         500u
#define DRAIN_Z_RETURN_DELAY_MS      500u
#define DRAIN_X_TIMEOUT_MS          10000u
#define DRAIN_Z_TIMEOUT_MS          12000u
#define DRAIN_Z_RETURN_TIMEOUT_MS   12000u
#define DRAIN_Z_RETURN_MAJOR10         30u
#define DRAIN_WASTE_PERCENT          100u

#define ROW_WASH_Z_TIMEOUT_MS        12000u
#define ROW_WASH_Z_RETURN_TIMEOUT_MS 12000u
#define PLATE_X_TIMEOUT_MS           10000u
#define PLATE_ROWS_MAX                  12u
#define PLATE_LOOPS_MAX                 10u
#define ROW_WASH_WASTE_LEAD_MS         200u
#define SHAKE_X_TIMEOUT_MS           10000u
#define SHAKE_Z_TIMEOUT_MS           12000u
#define SHAKE_REQ_TIMEOUT_MS          1500u
#define SHAKE_X_CENTER_MAX_RETRY       3u
#define SHAKE_X_CENTER_BUSY_TIMEOUT_MS 5000u  /* XPM585返回BUSY时，先观察/等待X轴真正空闲再重发 */
#define SEQ_PRE_SHAKE_SYNC_STABLE_MS   500u  /* 进入SK前要求X/Z状态连续稳定一小段时间 */
#define SEQ_PRE_BASP_SYNC_STABLE_MS    500u
#define SEQ_PRE_BASP_SYNC_TIMEOUT_MS  5000u
#define SEQ_PRE_BASP_RETRY_MS          200u

#define WF_SHAKE_START_ERR_ACTIVE       (-2)
#define WF_SHAKE_START_ERR_LEVEL        (-3)
#define WF_SHAKE_START_ERR_CFG          (-4)
#define WF_SHAKE_START_ERR_X_READY      (-5)
#define WF_SHAKE_START_ERR_Z_READY      (-6)
#define WF_SHAKE_START_ERR_AMP          (-7)
#define SHAKE_CENTER_X_MM10           5850u  /* SK 固定以 XPM585.0 为振板中心 */
#define SHAKE_Z_SAFE_MAJOR10            30u  /* SK 安全高度固定为 ZP3.0 */
#define SOAK_HOME_TIMEOUT_MS         22000u  /* SOAK阶段等待X/Z两轴回零的总超时 */
#define BFILL_X_TIMEOUT_MS           20000u
#define BFILL_Z_TIMEOUT_MS           12000u
#define BFILL_Z_SAFE_TIMEOUT_MS      20000u  /* BFILL回安全高度状态查询总超时，ACK丢失后也允许继续确认 */
#define BFILL_POST_ASP_MS              500u
#define BFILL_Z_SAFE_MAJOR10            30u
#define BFILL_ACTUAL_UL_MULT             2u
#define BFILL_WASTE_PERCENT           100u
#define BFILL_Z_MOVE_MAX_RETRY          3u   /* Z轴MOVE_ABS被BUSY/超时拒绝时最多重试次数 */
#define BFILL_HOME_TIMEOUT_MS         30000u  /* BFILL末尾等待X/Z两轴回零的总超时 */
#define WF_XHOME_SAFE_MAX_MAJOR10       40u   /* 工作流内发XH前，Z必须在ZP0.0~ZP4.0安全窗口 */
#define WF_XHOME_PREP_MAJOR10           30u   /* Z不在安全窗口时，先移到ZP3.0再允许XH */
#define BFILL_P100_TOTAL_UL_PER_S     4500u  /* P100 实测总流量约 4.5mL/s，用于 >400uL */
#define BFILL_LAYOUT_A12_NEEDLES        12u  /* A12=12针，对应 8 行 */
#define BFILL_LAYOUT_A8_NEEDLES          8u  /* A8=8针，对应 12 行 */
#define BFILL_LAYOUT_A12_ROWS            8u
#define BFILL_LAYOUT_A8_ROWS            12u
#define BFILL_ROW_STEP_MM10            900u  /* 行距恢复为 XMM90 的旧口径：90.0mm */
#define BASP_LAYOUT_A12_CENTER_MM10   5780   /* A12 第一行孔中心：XPM578.0 */
#define BASP_LAYOUT_A8_CENTER_MM10    5350   /* A8 第一行孔中心：XPM535.0 */
#define BASP_ROW_STEP_MM10             900   /* BASP 行距：XMM90.0 */
#define BASP_DOUBLE_OFFSET_MM10        140   /* 双点吸：中心前后各 14.0mm，避免撞壁 */
#define BASP_TRIPLE_OFFSET_MM10        160   /* 三点吸：中心前后各 16.0mm，较原 17.0mm 保守 */
#define BASP_Z_SAFE_MAJOR10             30u  /* 跨行移动安全高度：ZPM30.0 */
#define BASP_Z_SHIFT_MAJOR10           135u  /* 同孔点位切换高度：ZPM135.0 */
#define BASP_Z_ASP_MAJOR10             148u  /* 吸液高度：ZPM148.0 */
#define BASP_POINTS_MAX                  3u
#define BASP_X_TIMEOUT_MS            20000u
#define BASP_Z_TIMEOUT_MS            12000u
#define BASP_HOME_TIMEOUT_MS        30000u  /* 单独BASP收尾等待X/Z两轴回零的总超时 */
#define BASP_HOME_SUBMIT_DELAY_MS       80u  /* ZH 提交后，短延时再提交 XH */
#define BASP_WASTE_PERCENT            100u
#define SEQ_FINAL_HOME_SUBMIT_DELAY_MS  80u  /* 最终回安全位：ZH 提交后短延时再提交 XH */
#define SEQ_FINAL_SAFE_TIMEOUT_MS    30000u  /* 最终 X/Z 回零总超时 */
#define SEQ_PRE_SHAKE_SYNC_TIMEOUT_MS 1500u  /* BFILL/SOAK 后进入振板前，刷新一次 X/Z 状态缓存 */
#define SEQ_MAX_CYCLES                  5u  /* SEQ 第一版限制 1~5 次，避免误输入导致长时间运行 */

/* 工作流坐标规则：
 * 内部流程目标仍可按用户虚拟坐标编写，再统一转换到机械坐标。
 * 当前默认 1，用户正方向与机械方向相反，用于兼容旧版方向效果。 */
#define WF_AXIS_USER_SIGN_X            1u  /* 当前默认1：用户正方向与机械方向相反，用于兼容旧版方向效果 */
#define WF_AXIS_USER_SIGN_Z            1u  /* 当前默认1：用户正方向与机械方向相反，用于兼容旧版方向效果 */

typedef enum {
  WF_KIND_NONE = 0u,
  WF_KIND_DRAIN,
  WF_KIND_ROW_WASH,
  WF_KIND_PLATE_WASH,
  WF_KIND_SHAKE,
  WF_KIND_SOAK,
  WF_KIND_BATCH_FILL,
  WF_KIND_BATCH_ASPIRATE,
  WF_KIND_SEQUENCE,
  WF_KIND_ABORT_STOP
} workflow_kind_t;

typedef enum {
  DRAIN_STEP_IDLE = 0u,
  DRAIN_STEP_X_SEND,
  DRAIN_STEP_X_WAIT,
  DRAIN_STEP_Z_AND_WASTE_START,
  DRAIN_STEP_WAIT_VALVE_DELAY,
  DRAIN_STEP_RUN_FEED,
  DRAIN_STEP_WAIT_Z_RETURN_DELAY,
  DRAIN_STEP_Z_RETURN_SEND,
  DRAIN_STEP_Z_RETURN_WAIT,
  DRAIN_STEP_DONE
} drain_step_t;

typedef enum {
  ROW_STEP_IDLE = 0u,
  ROW_STEP_Z_SEND,
  ROW_STEP_Z_WAIT,
  ROW_STEP_WASTE_ON,
  ROW_STEP_WASTE_LEAD_WAIT,
  ROW_STEP_VALVE_AND_FEED_ON,
  ROW_STEP_RUN_BOTH_WAIT,
  ROW_STEP_FEED_OFF_WAIT_WASTE,
  ROW_STEP_A0,
  ROW_STEP_Z_RETURN_SEND,
  ROW_STEP_Z_RETURN_WAIT,
  ROW_STEP_DONE
} row_step_t;

typedef enum {
  PW_STEP_IDLE = 0u,
  PW_STEP_X_START_SEND,
  PW_STEP_X_START_WAIT,
  PW_STEP_ROW_START,
  PW_STEP_ROW_RUN,
  PW_STEP_X_NEXT_SEND,
  PW_STEP_X_NEXT_WAIT,
  PW_STEP_DONE
} plate_step_t;

typedef enum {
  SHAKE_STEP_IDLE = 0u,
  SHAKE_STEP_Z_SAFE_SEND,
  SHAKE_STEP_Z_SAFE_WAIT,
  SHAKE_STEP_X_CENTER_SEND,
  SHAKE_STEP_X_CENTER_ACK_WAIT,
  SHAKE_STEP_X_CENTER_BUSY_WAIT,
  SHAKE_STEP_X_CENTER_WAIT,
  SHAKE_STEP_RUN_SEND,
  SHAKE_STEP_RUN_ACK_WAIT,
  SHAKE_STEP_RUN_WAIT,
  SHAKE_STEP_SETTLE,
  SHAKE_STEP_DONE
} shake_step_t;

typedef enum {
  SOAK_STEP_IDLE = 0u,
  SOAK_STEP_HOME_SEND,
  SOAK_STEP_HOME_WAIT,
  SOAK_STEP_TIMER_WAIT,
  SOAK_STEP_DONE
} soak_step_t;

typedef enum {
  BFILL_STEP_IDLE = 0u,
  BFILL_STEP_PREP,
  BFILL_STEP_X_SEND,
  BFILL_STEP_X_WAIT,
  BFILL_STEP_Z_TARGET_SEND,      /* 直接给Z轴下发目标加液高度 */
  BFILL_STEP_Z_TARGET_ACK_WAIT,  /* 等待目标加液高度MOVE_ABS请求返回OK；TIMEOUT交给状态查询接管 */
  BFILL_STEP_Z_TARGET_WAIT,      /* 等待Z实际到达目标加液高度，到位后再开阀开泵计时 */
  BFILL_STEP_FILL_WAIT,
  BFILL_STEP_POST_ASP_WAIT,
  BFILL_STEP_Z_SAFE_SEND,
  BFILL_STEP_Z_SAFE_ACK_WAIT,
  BFILL_STEP_Z_SAFE_WAIT,
  BFILL_STEP_NEXT_ROW,
  BFILL_STEP_HOME_X_SEND,
  BFILL_STEP_HOME_Z_SEND,
  BFILL_STEP_HOME_WAIT,
  BFILL_STEP_DONE
} bfill_step_t;

typedef enum {
  BASP_STEP_IDLE = 0u,
  BASP_STEP_PREP,
  BASP_STEP_WASTE_ON,
  BASP_STEP_X_POINT_SEND,
  BASP_STEP_X_POINT_WAIT,
  BASP_STEP_Z_ASP_SEND,
  BASP_STEP_Z_ASP_WAIT,
  BASP_STEP_ASP_WAIT,
  BASP_STEP_Z_SHIFT_SEND,
  BASP_STEP_Z_SHIFT_WAIT,
  BASP_STEP_Z_SAFE_SEND,
  BASP_STEP_Z_SAFE_WAIT,
  BASP_STEP_NEXT_POINT_OR_ROW,
  BASP_STEP_HOME_Z_SEND,
  BASP_STEP_HOME_X_SEND,
  BASP_STEP_WAIT_HOME,
  BASP_STEP_W_OFF,
  BASP_STEP_A0,
  BASP_STEP_DONE
} basp_step_t;

typedef enum {
  SEQ_STEP_IDLE = 0u,
  SEQ_STEP_DR_START,
  SEQ_STEP_DR_WAIT,
  SEQ_STEP_BFILL_START,
  SEQ_STEP_BFILL_WAIT,
  SEQ_STEP_SOAK_START,
  SEQ_STEP_SOAK_WAIT,
  SEQ_STEP_PRE_SHAKE_SYNC,
  SEQ_STEP_SHAKE_START,
  SEQ_STEP_SHAKE_WAIT,
  SEQ_STEP_PRE_BASP_SYNC,
  SEQ_STEP_BASP_START,
  SEQ_STEP_BASP_WAIT,
  SEQ_STEP_NEXT_CYCLE_CHECK,
  SEQ_STEP_FINAL_SAFE_START,
  SEQ_STEP_FINAL_SAFE_WAIT,
  SEQ_STEP_DONE,
  SEQ_STEP_ERROR
} seq_step_t;

typedef struct {
  uint8_t active;
  uint8_t valves_closed;
  drain_step_t step;
  int32_t x_target_machine;
  int32_t z_target_machine;
  int32_t z_return_machine;
  uint32_t step_enter_ms;
  uint32_t deadline_ms;
  uint32_t next_action_ms;
  uint32_t next_poll_ms;
  uint32_t next_cmd_retry_ms;
} drain_flow_t;

typedef struct {
  uint8_t active;
  uint8_t emit_events;
  row_step_t step;
  int32_t z_target_machine;
  int32_t z_return_machine;
  uint32_t step_enter_ms;
  uint32_t deadline_ms;
  uint32_t next_action_ms;
  uint32_t next_poll_ms;
  uint32_t next_cmd_retry_ms;
} row_wash_flow_t;

typedef struct {
  uint8_t active;
  plate_step_t step;
  char layout_code[4];
  uint8_t rows;
  uint8_t loops;
  uint8_t row_index;
  uint8_t loop_index;
  int32_t x_start_machine;
  int32_t x_target_machine;
  uint32_t step_enter_ms;
  uint32_t deadline_ms;
  uint32_t next_poll_ms;
  uint32_t next_cmd_retry_ms;
} plate_wash_flow_t;

typedef struct {
  uint8_t active;
  shake_step_t step;
  uint8_t level;                 /* 0=弱，1=中，2=强 */
  app_shake_cfg_t cfg;           /* 本次振板使用的固定档位参数 */
  int32_t center_machine;
  int32_t z_safe_machine;
  uint32_t settle_deadline_ms;
  uint32_t step_enter_ms;
  uint32_t deadline_ms;
  uint32_t next_poll_ms;
  uint32_t next_cmd_retry_ms;
  uint32_t x_center_req_id;        /* X移动到振板中心的MOVE_ABS请求ID */
  uint8_t x_center_retry_count;    /* X移动到振板中心被BUSY/UART_ERROR拒绝后的重试次数 */
  uint8_t x_center_ack_lost;       /* XPM585 ACK超时后交给状态查询接管 */
  uint32_t req_id;
  uint32_t run_start_ms;          /* SHAKE命令提交时间，用于ACK丢失后按振板时长继续观察 */
  uint8_t ack_lost;               /* SHAKE响应超时/丢失后进入状态观察，不立即中止SEQ */
  uint8_t motion_seen;            /* 观察期内是否看到X轴进入SHAKE/MOVE或偏离中心 */
} shake_flow_t;

typedef struct {
  uint8_t active;
  soak_step_t step;
  uint16_t soak_time_t10;        /* 本次 SO 命令指定的浸泡时间 */
  uint8_t x_home_sent;
  uint8_t z_home_sent;
  uint8_t x_home_accepted;
  uint8_t z_home_accepted;
  uint8_t x_home_retry_count;
  uint8_t z_home_retry_count;
  uint32_t x_home_req_id;
  uint32_t z_home_req_id;
  uint32_t deadline_ms;
  uint32_t step_enter_ms;
  uint32_t next_poll_ms;
  uint32_t next_z_poll_ms;
  uint32_t next_cmd_retry_ms;
  uint32_t next_z_home_retry_ms;
} soak_flow_t;

typedef struct {
  uint8_t active;
  bfill_step_t step;
  uint8_t row_index;
  uint8_t valve_index;
  int32_t x_target_machine;
  int32_t z_target_machine;
  int32_t z_safe_machine;
  uint32_t step_enter_ms;
  uint32_t deadline_ms;
  uint32_t next_action_ms;
  uint32_t next_poll_ms;
  uint32_t next_cmd_retry_ms;
  uint32_t z_move_req_id;          /* 当前Z轴MOVE_ABS请求ID，用于确认从板是否真正返回OK */
  uint8_t z_move_retry_count;      /* Z轴MOVE_ABS因BUSY/UART异常后的重试次数；ACK超时改由状态查询接管 */
  uint8_t x_home_sent;             /* BFILL末尾XH命令已提交 */
  uint8_t z_home_sent;             /* BFILL末尾ZH命令已提交 */
  uint8_t x_home_accepted;         /* BFILL末尾XH已被从板确认接受，或ACK超时后由状态接管 */
  uint8_t z_home_accepted;         /* BFILL末尾ZH已被从板确认接受，或ACK超时后由状态接管 */
  uint8_t x_home_done;             /* BFILL末尾X轴回零完成事件已记录 */
  uint8_t z_home_done;             /* BFILL末尾Z轴回零完成事件已记录 */
  uint8_t x_home_retry_count;
  uint8_t z_home_retry_count;
  uint8_t resume_waste_on;
  uint32_t x_home_req_id;
  uint32_t z_home_req_id;
  uint32_t next_home_x_retry_ms;
  uint32_t next_home_z_retry_ms;
  uint32_t next_z_poll_ms;
  uint32_t resume_fill_remaining_ms;
} batch_fill_flow_t;

typedef struct {
  uint8_t active;
  uint8_t final_home_enable;      /* 1=单步BASP结束后回零收尾；0=SEQ中间轮只完成吸液并返回总流程 */
  basp_step_t step;
  uint8_t row_index;
  uint8_t point_index;
  uint8_t z_home_sent;
  uint8_t x_home_sent;
  uint8_t z_home_accepted;
  uint8_t x_home_accepted;
  uint8_t z_home_done;
  uint8_t x_home_done;
  uint8_t z_home_retry_count;
  uint8_t x_home_retry_count;
  uint8_t resume_waste_on;
  uint32_t z_home_req_id;
  uint32_t x_home_req_id;
  uint32_t next_home_z_retry_ms;
  uint32_t next_home_x_retry_ms;
  int32_t x_target_machine;
  int32_t z_safe_machine;
  int32_t z_shift_machine;
  int32_t z_asp_machine;
  uint32_t step_enter_ms;
  uint32_t deadline_ms;
  uint32_t next_action_ms;
  uint32_t next_poll_ms;
  uint32_t next_z_poll_ms;
  uint32_t next_cmd_retry_ms;
  uint32_t resume_asp_remaining_ms;
} batch_aspirate_flow_t;

typedef struct {
  uint8_t active;
  seq_step_t step;
  uint8_t current_cycle;       /* 当前第几轮，1..total_cycles */
  uint8_t total_cycles;        /* 总洗板次数，第一版限制 1..5 */
  uint8_t subflow_done;        /* DR/BFILL/SOAK/SHAKE/BASP 子流程完成后置位 */
  uint8_t final_z_home_sent;
  uint8_t final_x_home_sent;
  uint8_t final_z_home_accepted;
  uint8_t final_x_home_accepted;
  uint8_t final_z_home_done;
  uint8_t final_x_home_done;
  uint8_t final_z_home_retry_count;
  uint8_t final_x_home_retry_count;
  uint32_t final_z_home_req_id;
  uint32_t final_x_home_req_id;
  uint32_t final_z_home_retry_ms;
  uint32_t final_x_home_retry_ms;
  uint32_t step_enter_ms;
  uint32_t deadline_ms;
  uint32_t final_x_submit_ms;
  uint32_t next_poll_ms;
  uint32_t final_z_next_poll_ms;
  uint32_t final_x_next_poll_ms;
  uint32_t pre_sk_stable_since_ms;
  uint8_t pre_sk_stable_seen;
  uint32_t pre_basp_stable_since_ms;
  uint32_t pre_basp_next_retry_ms;
  int pre_basp_last_rc;
  uint8_t pre_basp_stable_seen;
  uint32_t next_cmd_retry_ms;
} sequence_flow_t;

typedef struct {
  uint8_t active;
  uint8_t need_x_stop;
  uint8_t need_z_stop;
  uint8_t x_stop_sent;
  uint8_t z_stop_sent;
  uint8_t home_after_stop;
  uint8_t home_started;
  uint8_t x_home_sent;
  uint8_t z_home_sent;
  uint8_t x_home_accepted;
  uint8_t z_home_accepted;
  uint8_t x_home_done;
  uint8_t z_home_done;
  uint8_t x_home_retry_count;
  uint8_t z_home_retry_count;
  uint32_t x_home_req_id;
  uint32_t z_home_req_id;
  uint32_t next_home_x_retry_ms;
  uint32_t next_home_z_retry_ms;
  uint32_t next_poll_ms;
  uint32_t next_z_poll_ms;
  uint32_t deadline_ms;
  uint32_t step_enter_ms;
  uint32_t next_cmd_ms;
  char proc[8];
} abort_stop_flow_t;

typedef struct {
  uint8_t active;
  uint8_t need_x_stop;
  uint8_t need_z_stop;
  uint8_t x_stop_sent;
  uint8_t z_stop_sent;
  uint32_t next_cmd_ms;
  uint32_t paused_at_ms;
} workflow_pause_t;

typedef struct {
  workflow_kind_t kind;
  uint8_t paused;
  uint32_t start_ms;
  drain_flow_t drain;
  row_wash_flow_t row;
  plate_wash_flow_t plate;
  shake_flow_t shake;
  soak_flow_t soak;
  batch_fill_flow_t bfill;
  batch_aspirate_flow_t basp;
  sequence_flow_t seq;
  abort_stop_flow_t abort_stop;
  workflow_pause_t pause;
} workflow_ctx_t;

typedef struct {
  const char *code;
  app_plate_layout_cfg_t cfg;
} plate_layout_t;

typedef struct {
  uint8_t active;
  uint8_t addr;
  uint8_t cmd;
  uint32_t motion_id;
  int32_t target_steps;
  int32_t last_position_steps;
  uint32_t last_remaining_steps;
  uint32_t start_ms;
  uint32_t last_progress_ms;
} wf_motion_watch_t;

static workflow_ctx_t s_wf;
static app_row_wash_cfg_t s_row_cfg = { 148u, 90u, 20u, 80u, 70u, 30u };
static app_shake_cfg_t s_shake_cfg = { 10u, 4000u, 20u, 3u };
static app_soak_cfg_t s_soak_cfg = { 100u, 30u };

/* SK 三档参数：0=弱，1=中，2=强。单位：幅度0.1mm，时间0.1s。
 * SKC0/SKC1/SKC2 只修改 RAM，不写 Flash；调好后再固化到这里。 */
static app_shake_cfg_t s_shake_level_cfg[3] = {
  { 36u, 4200u,  90u, 3u },  /* SK0：弱，3.6mm / 4200Hz / 9.0s / 0.3s */
  { 50u, 5400u, 105u, 3u },  /* SK1：中，5.0mm / 5400Hz / 10.5s / 0.3s */
  { 65u, 6600u, 120u, 4u }   /* SK2：强，6.5mm / 6600Hz / 12.0s / 0.4s */
};
static app_drain_cfg_t s_drain_cfg = { 1600u, 2150u, 1u, 80u, 100u, 50u };
static plate_layout_t s_layout_a12 = { "A12", { 5850, 900u, 890u } };
static plate_layout_t s_layout_a8  = { "A8",  { 5400, 900u, 890u } };
static app_batch_fill_plan_t s_bfill_plan;
static app_batch_aspirate_plan_t s_basp_plan;
static app_seq_cfg_t s_seq_cfg;
static uint32_t s_xhome_safe_z_poll_ms = 0u;
static wf_motion_watch_t s_motion_watch[RS485M_NODE_COUNT];

static void wf_emit_event(const char *proc, const char *stage);

static const char* wf_kind_name(workflow_kind_t kind)
{
  switch (kind) {
    case WF_KIND_DRAIN:      return "DR";
    case WF_KIND_ROW_WASH:   return "RW";
    case WF_KIND_PLATE_WASH: return "PW";
    case WF_KIND_SHAKE:      return "SK";
    case WF_KIND_SOAK:       return "SO";
    case WF_KIND_BATCH_FILL: return "BFILL";
    case WF_KIND_BATCH_ASPIRATE: return "BASP";
    case WF_KIND_SEQUENCE:   return "SEQ";
    case WF_KIND_ABORT_STOP: return "ABORT";
    default:                 return "WF";
  }
}

static const char* wf_current_proc_name(void)
{
  return wf_kind_name(s_wf.kind);
}

static uint32_t wf_axis_micro_divisor(uint8_t micro)
{
  switch (micro) {
    case 4u:  return 4u;
    case 8u:  return 8u;
    case 16u: return 16u;
    case 32u: return 32u;
    default:  return 8u;
  }
}

static uint32_t wf_axis_major_tick_steps(uint8_t micro_code)
{
  return 100u * wf_axis_micro_divisor(micro_code);
}

static int32_t wf_axis_user_sign(uint8_t addr)
{
  /* 工作流也使用同一套用户虚拟坐标规则：
   * 0=用户正向同机械正向，1=用户正向反机械正向。 */
  if (addr == RS485M_NODE_X) return WF_AXIS_USER_SIGN_X ? -1 : 1;
  if (addr == RS485M_NODE_Z) return WF_AXIS_USER_SIGN_Z ? -1 : 1;
  return 1;
}

static int32_t wf_axis_user_to_machine(uint8_t addr, int32_t user_steps)
{
  int64_t v = (int64_t)user_steps * (int64_t)wf_axis_user_sign(addr);
  if (v > INT32_MAX) v = INT32_MAX;
  if (v < INT32_MIN) v = INT32_MIN;
  return (int32_t)v;
}

static int32_t wf_axis_mm10_to_machine_abs(uint8_t addr, const rs485m_node_cache_t *node, int32_t mm10)
{
  int32_t micro;
  int64_t user_steps;

  if (node == NULL || mm10 < 0) return 0;
  micro = (int32_t)wf_axis_micro_divisor(node->status.micro);
  if (micro <= 0) return 0;

  if (addr == RS485M_NODE_X) {
    user_steps = (((int64_t)mm10 * (int64_t)micro) + 10) / 20;
  } else if (addr == RS485M_NODE_Z) {
    user_steps = (int64_t)mm10 * (int64_t)micro;
  } else {
    return 0;
  }

  if (user_steps > INT32_MAX) user_steps = INT32_MAX;
  return wf_axis_user_to_machine(addr, (int32_t)user_steps);
}

static int32_t wf_axis_mm10_to_machine_delta(uint8_t addr, const rs485m_node_cache_t *node, int32_t mm10)
{
  int32_t micro;
  int64_t user_steps;
  int sign = 1;

  if (node == NULL) return 0;
  if (mm10 < 0) {
    sign = -1;
    mm10 = -mm10;
  }
  micro = (int32_t)wf_axis_micro_divisor(node->status.micro);
  if (micro <= 0) return 0;

  if (addr == RS485M_NODE_X) {
    user_steps = (((int64_t)mm10 * (int64_t)micro) + 10) / 20;
  } else if (addr == RS485M_NODE_Z) {
    user_steps = (int64_t)mm10 * (int64_t)micro;
  } else {
    return 0;
  }

  if (sign < 0) user_steps = -user_steps;
  if (user_steps > INT32_MAX) user_steps = INT32_MAX;
  if (user_steps < INT32_MIN) user_steps = INT32_MIN;
  return wf_axis_user_to_machine(addr, (int32_t)user_steps);
}

static int32_t wf_axis_major10_to_machine_abs(uint8_t addr, const rs485m_node_cache_t *node, uint16_t major10)
{
  uint64_t user_steps;
  if (node == NULL) return 0;
  user_steps = (uint64_t)major10 * (uint64_t)wf_axis_major_tick_steps(node->status.micro);
  user_steps /= 10u;
  if (user_steps > (uint64_t)INT32_MAX) user_steps = (uint64_t)INT32_MAX;
  return wf_axis_user_to_machine(addr, (int32_t)user_steps);
}

static uint32_t wf_axis_target_tolerance_steps(uint8_t addr, const rs485m_node_cache_t *node)
{
  uint32_t tol;
  uint32_t min_tol;

  if (node == NULL) return 1u;
  tol = wf_axis_micro_divisor(node->status.micro);
  min_tol = (addr == RS485M_NODE_Z) ? 160u : 32u;
  if (tol < min_tol) tol = min_tol;
  return (tol == 0u) ? 1u : tol;
}

static uint8_t wf_axis_reached_target(uint8_t addr, const rs485m_node_cache_t *node, int32_t target_machine)
{
  int64_t diff;
  if (node == NULL) return 0u;
  diff = (int64_t)node->status.position_steps - (int64_t)target_machine;
  if (diff < 0) diff = -diff;
  return (diff <= (int64_t)wf_axis_target_tolerance_steps(addr, node)) ? 1u : 0u;
}

static uint8_t wf_axis_motion_stopped(const rs485m_node_cache_t *node)
{
  if (node == NULL) return 0u;

  /*
   * 从板有时已经物理停止并刷新了位置，但状态字仍短暂保持 MOVE，
   * 或 MOVE_ABS 的 ACK 丢失后主板通过后续 ZQ/XQ 才拿到状态。
   * 因此流程到位判断不能只依赖 state==IDLE。
   */
  if (node->status.state == RS485M_STATE_IDLE) return 1u;
  if (node->status.move_remaining_steps == 0u) return 1u;
  if (node->status.current_freq_hz == 0u && node->status.target_freq_hz == 0u) return 1u;
  return 0u;
}

static wf_motion_watch_t* wf_motion_watch_for(uint8_t addr)
{
  if (addr == RS485M_NODE_X) return &s_motion_watch[0];
  if (addr == RS485M_NODE_Z) return &s_motion_watch[1];
  return NULL;
}

static uint32_t wf_abs_i32_diff(int32_t a, int32_t b)
{
  int64_t diff = (int64_t)a - (int64_t)b;
  if (diff < 0) diff = -diff;
  if (diff > (int64_t)0xFFFFFFFFu) return 0xFFFFFFFFu;
  return (uint32_t)diff;
}

static void wf_motion_watch_start(uint8_t addr, uint8_t cmd, int32_t target_steps, uint32_t now)
{
  wf_motion_watch_t *w = wf_motion_watch_for(addr);
  const rs485m_node_cache_t *node = RS485M_GetNode(addr);

  if (w == NULL) return;
  memset(w, 0, sizeof(*w));
  w->active = 1u;
  w->addr = addr;
  w->cmd = cmd;
  w->target_steps = target_steps;
  w->start_ms = now;
  w->last_progress_ms = now;
  if (node != NULL) {
    w->last_position_steps = node->status.position_steps;
    w->last_remaining_steps = node->status.move_remaining_steps;
    if (node->status.active_motion_id != 0u &&
        node->status.motion_target_steps == target_steps) {
      w->motion_id = node->status.active_motion_id;
    }
  }
}

static uint8_t wf_motion_target_matches(uint8_t addr, const rs485m_node_cache_t *node, int32_t target_steps)
{
  if (node == NULL) return 0u;
  return (wf_abs_i32_diff(node->status.motion_target_steps, target_steps) <=
          wf_axis_target_tolerance_steps(addr, node)) ? 1u : 0u;
}

static uint8_t wf_motion_done_by_id(uint8_t addr, const rs485m_node_cache_t *node, int32_t target_steps)
{
  wf_motion_watch_t *w = wf_motion_watch_for(addr);

  if (node == NULL || w == NULL || w->active == 0u) return 0u;
  if (w->target_steps != target_steps) return 0u;

  if (w->motion_id == 0u &&
      node->status.active_motion_id != 0u &&
      wf_motion_target_matches(addr, node, target_steps)) {
    w->motion_id = node->status.active_motion_id;
  }

  if (w->motion_id == 0u &&
      node->status.done_motion_id != 0u &&
      wf_motion_target_matches(addr, node, target_steps)) {
    w->motion_id = node->status.done_motion_id;
  }

  return (w->motion_id != 0u && node->status.done_motion_id == w->motion_id) ? 1u : 0u;
}

static uint8_t wf_axis_wait_done(uint8_t addr, const rs485m_node_cache_t *node, int32_t target_machine)
{
  if (node == NULL) return 0u;
  if (node->status.fault != RS485M_FAULT_NONE) return 0u;
  if (!wf_axis_reached_target(addr, node, target_machine)) return 0u;
  if (!wf_axis_motion_stopped(node)) return 0u;
  if (wf_motion_done_by_id(addr, node, target_machine)) {
    wf_motion_watch_t *w = wf_motion_watch_for(addr);
    if (w != NULL) w->active = 0u;
    return 1u;
  }
  if (node->status.active_motion_id == 0u) return 1u;
  return 0u;
}

static uint8_t wf_motion_wait_timed_out(uint8_t addr,
                                        const rs485m_node_cache_t *node,
                                        int32_t target_machine,
                                        uint32_t now,
                                        uint32_t step_enter_ms,
                                        uint32_t base_timeout_ms)
{
  wf_motion_watch_t *w = wf_motion_watch_for(addr);
  uint32_t hard_ms;
  uint8_t fresh;

  if (base_timeout_ms == 0u) base_timeout_ms = WF_MOTION_NO_PROGRESS_MS;
  hard_ms = base_timeout_ms * WF_MOTION_HARD_LIMIT_MULT;
  if (hard_ms < base_timeout_ms) hard_ms = base_timeout_ms;
  if ((uint32_t)(now - step_enter_ms) >= hard_ms) return 1u;
  if (node == NULL || w == NULL) return 0u;

  if (w->active == 0u || w->addr != addr || w->target_steps != target_machine) {
    wf_motion_watch_start(addr, RS485M_CMD_MOVE_ABS, target_machine, step_enter_ms);
    w = wf_motion_watch_for(addr);
    if (w == NULL) return 0u;
  }

  if (wf_axis_wait_done(addr, node, target_machine)) return 0u;

  fresh = ((uint32_t)(now - node->last_update_ms) <= WF_MOTION_STATUS_FRESH_MS) ? 1u : 0u;
  if (fresh) {
    uint32_t old_dist = wf_abs_i32_diff(w->last_position_steps, target_machine);
    uint32_t new_dist = wf_abs_i32_diff(node->status.position_steps, target_machine);

    if (node->status.move_remaining_steps < w->last_remaining_steps ||
        new_dist < old_dist ||
        node->status.position_steps != w->last_position_steps ||
        (node->status.active_motion_id != 0u && node->status.active_motion_id != w->motion_id)) {
      w->last_progress_ms = now;
      w->last_position_steps = node->status.position_steps;
      w->last_remaining_steps = node->status.move_remaining_steps;
      if (node->status.active_motion_id != 0u &&
          wf_motion_target_matches(addr, node, target_machine)) {
        w->motion_id = node->status.active_motion_id;
      }
    }

    if ((uint32_t)(now - w->last_progress_ms) >= WF_MOTION_NO_PROGRESS_MS) return 1u;
  }

  return 0u;
}

static uint8_t wf_axis_at_home_position(uint8_t addr, const rs485m_node_cache_t *node)
{
  /* homed 字段只表示“坐标参考有效”，不能代表“当前就在零点”。
   * 工作流判断 HOME 是否真正完成时，必须要求当前位置接近 0 且轴已停止。 */
  if (node == NULL || !node->online) return 0u;
  if (node->status.fault != RS485M_FAULT_NONE) return 0u;
  if (!wf_axis_reached_target(addr, node, 0)) return 0u;
  return wf_axis_motion_stopped(node);
}

static uint8_t wf_axis_has_motion_reference(uint8_t addr, const rs485m_node_cache_t *node)
{
  /* APP_AxisIsEffectivelyHomed() 表示“已有坐标参考”。
   * 刚完成 HOME 的瞬间，状态缓存里的 homed 标志可能还没刷新，
   * 但位置已经接近 0 且轴已停止；此时也允许作为后续绝对定位参考。 */
  if (APP_AxisIsEffectivelyHomed(addr)) return 1u;
  return wf_axis_at_home_position(addr, node);
}

static uint8_t wf_axis_is_healthy(uint8_t addr, const rs485m_node_cache_t *node)
{
  if (node == NULL || !node->online) return 0u;
  if (node->status.fault != RS485M_FAULT_NONE) return 0u;

  if (!wf_axis_has_motion_reference(addr, node)) return 0u;
  return wf_axis_motion_stopped(node);
}

static uint8_t wf_axis_status_fresh(const rs485m_node_cache_t *node, uint32_t now, uint32_t max_age_ms)
{
  if (node == NULL || !node->online) return 0u;
  return ((uint32_t)(now - node->last_update_ms) <= max_age_ms) ? 1u : 0u;
}

static uint8_t wf_axis_ready_for_subflow_start(uint8_t addr, const rs485m_node_cache_t *node, uint32_t now)
{
  if (!wf_axis_status_fresh(node, now, WF_MOTION_STATUS_FRESH_MS)) return 0u;
  return wf_axis_is_healthy(addr, node);
}

static uint8_t wf_axis_ready_for_motion_cmd(uint8_t addr, const rs485m_node_cache_t *node)
{
  /* 用于“马上要下发新的 MOVE_ABS/HOME 之前”的严格就绪判断。
   * wf_axis_motion_stopped() 会兼容状态缓存滞后，而这里必须更保守，
   * 防止刚刚 HOME/MOVE 结束、从板内部仍返回 BUSY 时立刻下发下一条运动命令。 */
  if (node == NULL || !node->online) return 0u;
  if (node->status.fault != RS485M_FAULT_NONE) return 0u;
  if (!wf_axis_has_motion_reference(addr, node)) return 0u;
  if (node->status.state != RS485M_STATE_IDLE) return 0u;
  if (node->status.current_freq_hz != 0u || node->status.target_freq_hz != 0u) return 0u;
  if (node->status.move_remaining_steps != 0u) return 0u;
  return 1u;
}

static uint8_t wf_is_waste_full_state(uint8_t level_sw, uint8_t raw)
{
  return ((level_sw == 0u) && (raw == 1u)) ? 1u : 0u;
}

static void wf_set_pump_percent_and_report(pump_id_t id, uint16_t pct)
{
  Pump_SetDuty(id, (uint16_t)(pct * 10u));
  if (pct == 0u) Pump_Stop(id);
  else Pump_StartFixed(id);
  CMD_ReportPumpState(id,
                      (uint16_t)(Pump_GetFixedDuty(id) / 10u),
                      Pump_IsRunning(id),
                      Pump_GetCompare(id));
}

static void wf_valves_all_off_and_report(void)
{
  Valve_AllOff();
  CMD_ReportValveState(Valve_GetState(VALVE_CH1),
                       Valve_GetState(VALVE_CH2),
                       Valve_GetState(VALVE_CH3));
}

static void wf_valve_set_and_report(uint8_t valve_index, uint8_t on)
{
  valve_ch_t ch;
  switch (valve_index) {
    case 1u: ch = VALVE_CH1; break;
    case 2u: ch = VALVE_CH2; break;
    case 3u: ch = VALVE_CH3; break;
    default: return;
  }
  Valve_Set(ch, on ? 1u : 0u);
  CMD_ReportValveState(Valve_GetState(VALVE_CH1),
                       Valve_GetState(VALVE_CH2),
                       Valve_GetState(VALVE_CH3));
}

static void wf_defer_polls(void)
{
  RS485M_DeferAllPolls(WF_RS485_DEFER_MS);
}

static uint8_t wf_link_problem(const rs485m_node_cache_t *node, uint32_t now, uint32_t step_enter_ms)
{
  uint32_t quiet_ms;
  if (node == NULL) return 1u;
  quiet_ms = (uint32_t)(now - step_enter_ms);
  if (quiet_ms < WF_OFFLINE_GRACE_MS) return 0u;
  return ((uint32_t)(now - node->last_update_ms) > WF_STATUS_STALE_MS) ? 1u : 0u;
}

static void wf_status_poll(uint8_t addr, uint32_t now, uint32_t *next_poll_ms)
{
  if (next_poll_ms == NULL) return;
  if ((int32_t)(now - *next_poll_ms) < 0) return;
  if (RS485M_IsBusy()) return;
  wf_defer_polls();
  if (RS485M_RequestStatus(addr) == 0) {
    *next_poll_ms = now + WF_STATUS_POLL_MS;
  }
}

static int wf_try_move_abs(uint8_t addr, int32_t target_machine)
{
  int rc;
  if (RS485M_IsBusy()) return -2;
  wf_defer_polls();
  rc = RS485M_MoveAbsolute(addr, target_machine);
  if (rc == 0) {
    wf_motion_watch_start(addr, RS485M_CMD_MOVE_ABS, target_machine, HAL_GetTick());
  }
  return rc;
}

static int wf_try_home(uint8_t addr)
{
  int rc;
  if (RS485M_IsBusy()) return -2;
  wf_defer_polls();
  rc = RS485M_Home(addr);
  if (rc == 0) {
    wf_motion_watch_start(addr, RS485M_CMD_HOME, 0, HAL_GetTick());
  }
  return rc;
}

static uint8_t wf_axis_can_accept_home(const rs485m_node_cache_t *node)
{
  if (node == NULL || !node->online) return 0u;
  if (node->status.fault != RS485M_FAULT_NONE) return 0u;
  if (node->status.state == RS485M_STATE_HOMING) return 1u;
  return wf_axis_motion_stopped(node);
}

static uint8_t wf_z_in_safe_major10_window(const rs485m_node_cache_t *z, uint16_t max_major10)
{
  int64_t user_steps;
  int64_t max_steps;
  uint32_t major_steps;

  if (z == NULL || !z->online) return 0u;
  if (z->status.fault != RS485M_FAULT_NONE) return 0u;
  major_steps = wf_axis_major_tick_steps(z->status.micro);
  user_steps = (int64_t)z->status.position_steps * (int64_t)wf_axis_user_sign(RS485M_NODE_Z);
  max_steps = ((int64_t)max_major10 * (int64_t)major_steps) / 10;
  return (user_steps >= 0 && user_steps <= max_steps) ? 1u : 0u;
}

static uint8_t wf_z_allows_x_home(const rs485m_node_cache_t *z)
{
  if (z == NULL || !z->online) return 0u;
  if (z->status.fault != RS485M_FAULT_NONE) return 0u;
  if (!APP_AxisIsEffectivelyHomed(RS485M_NODE_Z)) return 0u;
  if (!wf_axis_motion_stopped(z)) return 0u;
  return wf_z_in_safe_major10_window(z, WF_XHOME_SAFE_MAX_MAJOR10);
}

static int wf_prepare_z_before_x_home(uint32_t now, const char *proc, const char *axis_label)
{
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  int rc;
  char stage[48];

  if (z == NULL || !z->online) return -1;
  if (z->status.fault != RS485M_FAULT_NONE) return -1;

  if (wf_z_allows_x_home(z)) return 1;

  /* 工作流内所有 XH 都先复用主程序的安全思想：
   * Z 轴必须处于 ZP0.0~ZP4.0 的安全窗口，且已经停止。
   * 如果 Z 不在安全窗口，则先移动到 ZP3.0；待状态查询确认安全后再允许 XH。 */
  wf_status_poll(RS485M_NODE_Z, now, &s_xhome_safe_z_poll_ms);

  if (!APP_AxisIsEffectivelyHomed(RS485M_NODE_Z)) return 0;
  if (!wf_axis_motion_stopped(z)) return 0;
  if (RS485M_IsBusy()) return 0;

  wf_defer_polls();
  rc = RS485M_MoveAbsolute(RS485M_NODE_Z,
                           wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, WF_XHOME_PREP_MAJOR10));
  if (rc == 0) {
    snprintf(stage, sizeof(stage), "%s_ZSAFE_ZP3", (axis_label != NULL) ? axis_label : "XH");
    wf_emit_event((proc != NULL) ? proc : "WF", stage);
    s_xhome_safe_z_poll_ms = now + WF_STATUS_POLL_MS;
    return 0;
  }

  if (rc == -2) return 0;
  return -1;
}

static void wf_outputs_stop_and_report(void)
{
  wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
  wf_set_pump_percent_and_report(PUMP_M2_WASTE, 0u);
  wf_valves_all_off_and_report();
}

static uint8_t wf_layout_is_a12(const char *code)
{
  if (code == NULL || !((code[0] == 'A') || (code[0] == 'a'))) return 0u;
  if (code[1] == '1' && code[2] == '2' && code[3] == '\0') return 1u;
  if (code[1] == '1' && code[2] == '\0') return 1u; /* 兼容旧 A1 */
  return 0u;
}

static uint8_t wf_layout_is_a8(const char *code)
{
  if (code == NULL || !((code[0] == 'A') || (code[0] == 'a'))) return 0u;
  if (code[1] == '8' && code[2] == '\0') return 1u;
  if (code[1] == '2' && code[2] == '\0') return 1u; /* 兼容旧 A2 */
  return 0u;
}

static const plate_layout_t* wf_find_layout(const char *code)
{
  if (wf_layout_is_a12(code)) return &s_layout_a12;
  if (wf_layout_is_a8(code)) return &s_layout_a8;
  return NULL;
}

static plate_layout_t* wf_find_layout_mutable(const char *code)
{
  if (wf_layout_is_a12(code)) return &s_layout_a12;
  if (wf_layout_is_a8(code)) return &s_layout_a8;
  return NULL;
}

static int wf_layout_index_from_code(const char *code)
{
  if (wf_layout_is_a12(code)) return 0;
  if (wf_layout_is_a8(code)) return 1;
  return -1;
}

static uint8_t wf_layout_max_rows(uint8_t layout_index)
{
  return (layout_index == 1u) ? BFILL_LAYOUT_A8_ROWS : BFILL_LAYOUT_A12_ROWS;
}

static uint8_t wf_bfill_layout_needles(uint8_t layout_index)
{
  return (layout_index == 1u) ? BFILL_LAYOUT_A8_NEEDLES : BFILL_LAYOUT_A12_NEEDLES;
}

static int32_t wf_basp_first_center_mm10(uint8_t layout_index)
{
  return (layout_index == 1u) ? BASP_LAYOUT_A8_CENTER_MM10 : BASP_LAYOUT_A12_CENTER_MM10;
}

static int32_t wf_basp_row_center_mm10(uint8_t layout_index, uint8_t row_index)
{
  return wf_basp_first_center_mm10(layout_index) + ((int32_t)row_index * (int32_t)BASP_ROW_STEP_MM10);
}

static uint8_t wf_basp_build_points(uint8_t mode, int32_t center_mm10, int32_t points_mm10[BASP_POINTS_MAX])
{
  if (points_mm10 == NULL) return 0u;

  if (mode == 0u) {
    points_mm10[0] = center_mm10;
    return 1u;
  }

  if (mode == 1u) {
    /* 双点吸不吸中心，只吸前端+后端；偏移缩小到 14.0mm，避免误差撞壁。 */
    points_mm10[0] = center_mm10 - (int32_t)BASP_DOUBLE_OFFSET_MM10;
    points_mm10[1] = center_mm10 + (int32_t)BASP_DOUBLE_OFFSET_MM10;
    return 2u;
  }

  if (mode == 2u) {
    /* 三点吸顺序：中心 -> 前端 -> 后端；偏移 16.0mm，比原 17.0mm 保守。 */
    points_mm10[0] = center_mm10;
    points_mm10[1] = center_mm10 - (int32_t)BASP_TRIPLE_OFFSET_MM10;
    points_mm10[2] = center_mm10 + (int32_t)BASP_TRIPLE_OFFSET_MM10;
    return 3u;
  }

  return 0u;
}

static uint16_t wf_bfill_p100_time_t10(uint8_t layout_index, uint16_t ul_per_hole)
{
  /* >400uL 时按 P100 总流量计算运行时间。单位：0.1s，进一法取整，避免少加。 */
  uint32_t needles = (uint32_t)wf_bfill_layout_needles(layout_index);
  uint32_t total_ul = (uint32_t)ul_per_hole * needles;
  uint32_t numerator = total_ul * 10u;
  uint32_t t10 = (numerator + BFILL_P100_TOTAL_UL_PER_S - 1u) / BFILL_P100_TOTAL_UL_PER_S;
  if (t10 == 0u) t10 = 1u;
  if (t10 > 65535u) t10 = 65535u;
  return (uint16_t)t10;
}

static uint8_t wf_rowmask_to_list(uint16_t rowmask, uint8_t max_rows, uint8_t *rows, uint8_t *count)
{
  uint8_t i;
  uint8_t n = 0u;
  uint16_t valid_mask;

  if (rows == NULL || count == NULL || max_rows == 0u || max_rows > 12u) return 0u;
  valid_mask = (uint16_t)((1u << max_rows) - 1u);
  if ((rowmask & (uint16_t)(~valid_mask)) != 0u) return 0u;

  for (i = 0u; i < max_rows; ++i) {
    if ((rowmask & (uint16_t)(1u << i)) != 0u) {
      rows[n++] = i;
    }
  }
  *count = n;
  return (n > 0u) ? 1u : 0u;
}

static uint8_t wf_bfill_lookup_table(uint8_t layout_index, uint16_t ul, uint16_t *z_major10, uint8_t *pump_pct, uint16_t *fill_time_t10, uint8_t *overflow_mode)
{
  typedef struct { uint16_t ul; uint16_t z; uint8_t p; uint16_t t; } bfill_pt_t;
  static const bfill_pt_t s_tbl_a1[] = {
    {  50u, 132u,  30u,  3u },
    { 100u, 119u,  40u,  4u },
    { 150u, 106u,  60u,  5u },
    { 200u,  93u,  60u,  6u },
    { 250u,  80u,  80u,  7u },
    { 300u,  67u,  80u,  8u },
    { 350u,  54u,  80u, 10u },
    { 400u,  45u,  80u, 11u }
  };
  static const bfill_pt_t s_tbl_a2[] = {
    {  50u, 132u,  30u,  2u },
    { 100u, 119u,  40u,  3u },
    { 150u, 106u,  60u,  3u },
    { 200u,  93u,  60u,  4u },
    { 250u,  80u,  80u,  5u },
    { 300u,  67u,  80u,  6u },
    { 350u,  54u,  80u,  7u },
    { 400u,  45u,  80u,  8u }
  };
  const bfill_pt_t *tbl = (layout_index == 1) ? s_tbl_a2 : s_tbl_a1;
  uint8_t i;

  if (z_major10 == NULL || pump_pct == NULL || fill_time_t10 == NULL || overflow_mode == NULL) return 0u;
  if (ul == 0u) return 0u;
  if (ul > 400u) {
    *z_major10 = 45u;
    *pump_pct = 100u;
    *fill_time_t10 = wf_bfill_p100_time_t10(layout_index, ul);
    *overflow_mode = 1u;
    return 1u;
  }
  for (i = 0u; i < (uint8_t)(sizeof(s_tbl_a1) / sizeof(s_tbl_a1[0])); ++i) {
    if (tbl[i].ul == ul) {
      *z_major10 = tbl[i].z;
      *pump_pct = tbl[i].p;
      *fill_time_t10 = tbl[i].t;
      *overflow_mode = 0u;
      return 1u;
    }
  }
  return 0u;
}

static uint8_t wf_bfill_volume_supported(uint8_t layout_index, uint16_t ul_per_hole)
{
  uint16_t z_major10;
  uint16_t tmp_z_major10;
  uint16_t fill_time_t10;
  uint16_t actual_ul_per_hole;
  uint8_t pump_pct;
  uint8_t overflow_mode;

  if (ul_per_hole == 0u) return 0u;

  /* BFILL 的 Z 高度按用户输入 UL 查表，泵速/时间按 ACTUL=UL*2 查表。
   * SEQ 启动前也必须用同一套规则预校验，避免先执行 DR 后到 BFILL 才失败。 */
  if (!wf_bfill_lookup_table(layout_index, ul_per_hole,
                             &z_major10, &pump_pct, &fill_time_t10, &overflow_mode)) {
    return 0u;
  }

  actual_ul_per_hole = (ul_per_hole > (uint16_t)(65535u / BFILL_ACTUAL_UL_MULT)) ?
                       65535u : (uint16_t)(ul_per_hole * BFILL_ACTUAL_UL_MULT);
  if (!wf_bfill_lookup_table(layout_index, actual_ul_per_hole,
                             &tmp_z_major10, &pump_pct, &fill_time_t10, &overflow_mode)) {
    return 0u;
  }

  return 1u;
}

static void bfill_reset(batch_fill_flow_t *b)
{
  if (b == NULL) return;
  memset(b, 0, sizeof(*b));
}

static void basp_reset(batch_aspirate_flow_t *b)
{
  if (b == NULL) return;
  memset(b, 0, sizeof(*b));
}

static uint8_t wf_row_cfg_valid(const app_row_wash_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->feed_pct > 100u || cfg->waste_pct > 100u) return 0u;
  if (cfg->z_major10 == 0u || cfg->z_return_major10 == 0u) return 0u;
  if (cfg->feed_time_t10 == 0u || cfg->waste_time_t10 == 0u) return 0u;
  return 1u;
}

static uint8_t wf_plate_layout_cfg_valid(const app_plate_layout_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->x_start_mm10 < 0) return 0u;
  if (cfg->step_even_mm10 == 0u || cfg->step_odd_mm10 == 0u) return 0u;
  return 1u;
}

static uint8_t wf_shake_cfg_valid(const app_shake_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  /* 振板配置限幅：避免串口误输入导致 X 轴振幅过大或速度过高。 */
  if (cfg->amp_mm10 == 0u || cfg->amp_mm10 > 70u) return 0u;          /* 0.1~7.0mm */
  if (cfg->speed_hz < 500u || cfg->speed_hz > 12000u) return 0u;      /* 500~12000Hz */
  if (cfg->shake_time_t10 == 0u || cfg->shake_time_t10 > 300u) return 0u; /* 0.1~30.0s */
  if (cfg->settle_time_t10 > 100u) return 0u;                         /* 0~10.0s */
  return 1u;
}

static uint8_t wf_soak_cfg_valid(const app_soak_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->soak_time_t10 == 0u) return 0u;
  if (cfg->z_safe_major10 == 0u) return 0u;
  return 1u;
}

static uint8_t wf_drain_cfg_valid(const app_drain_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->x_target_mm10 == 0u || cfg->z_work_mm10 == 0u) return 0u;
  if (cfg->valve_index < 1u || cfg->valve_index > 3u) return 0u;
  if (cfg->feed_pct > 100u || cfg->waste_pct > 100u) return 0u;
  if (cfg->feed_time_t10 == 0u) return 0u;
  return 1u;
}

static void wf_load_config_from_params(void)
{
  app_row_wash_cfg_t row_cfg;
  app_shake_cfg_t shake_cfg;
  app_soak_cfg_t soak_cfg;
  app_drain_cfg_t drain_cfg;
  app_plate_layout_cfg_t plate_cfg;

  if (PARAM_GetRowWashConfig(&row_cfg) == 0 && wf_row_cfg_valid(&row_cfg)) {
    s_row_cfg = row_cfg;
  }
  if (PARAM_GetShakeConfig(&shake_cfg) == 0 && wf_shake_cfg_valid(&shake_cfg)) {
    s_shake_cfg = shake_cfg;
  }
  if (PARAM_GetSoakConfig(&soak_cfg) == 0 && wf_soak_cfg_valid(&soak_cfg)) {
    s_soak_cfg = soak_cfg;
  }
  if (PARAM_GetDrainConfig(&drain_cfg) == 0 && wf_drain_cfg_valid(&drain_cfg)) {
    s_drain_cfg = drain_cfg;
  }
  if (PARAM_GetPlateLayout(0u, &plate_cfg) == 0 && wf_plate_layout_cfg_valid(&plate_cfg)) {
    s_layout_a12.cfg = plate_cfg;
  }
  if (PARAM_GetPlateLayout(1u, &plate_cfg) == 0 && wf_plate_layout_cfg_valid(&plate_cfg)) {
    s_layout_a8.cfg = plate_cfg;
  }
}

static void wf_restore_shake_motion_best_effort(void)
{
  /* 新版 SK 改为由 X 从板本地执行连续振荡，
     不再临时覆写 X 轴常规运动参数。这里保留空函数，
     让中止路径继续统一复用。 */
}

static void wf_emit_event(const char *proc, const char *stage)
{
  CMD_ReportProcEvent(proc, stage);
}

static void wf_emit_abort(const char *proc, const char *reason)
{
  CMD_ReportProcAbort(proc, reason);
}

static uint8_t wf_axis_can_receive_stop(const rs485m_node_cache_t *node)
{
  /* STOP 是安全短命令；流程异常中止时，只要轴在线就分时补发 STOP，避免状态缓存滞后导致漏停。 */
  return (node != NULL && node->online) ? 1u : 0u;
}

static void wf_abort_outputs_common(void)
{
  /* 中止流程先立即停泵阀，轴 STOP 交给 abort-stop 状态分时发送，避免 RS485 busy 时漏发某一轴。 */
  wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
  wf_set_pump_percent_and_report(PUMP_M2_WASTE, 0u);
  wf_valves_all_off_and_report();
}

static void wf_reset_all(void)
{
  memset(&s_wf, 0, sizeof(s_wf));
  memset(s_motion_watch, 0, sizeof(s_motion_watch));
}

static uint8_t wf_sequence_active(void)
{
  return (s_wf.kind == WF_KIND_SEQUENCE && s_wf.seq.active != 0u) ? 1u : 0u;
}

static void wf_sequence_mark_subflow_done(void)
{
  if (wf_sequence_active()) {
    s_wf.seq.subflow_done = 1u;
  }
}

static void wf_finish_or_sequence_continue(void)
{
  if (wf_sequence_active()) {
    wf_sequence_mark_subflow_done();
  } else {
    wf_reset_all();
  }
}

static void row_reset(row_wash_flow_t *r)
{
  if (r == NULL) return;
  memset(r, 0, sizeof(*r));
}

static int row_start(row_wash_flow_t *r, uint8_t emit_events)
{
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  if (r == NULL || z == NULL) return -1;
  row_reset(r);
  r->active = 1u;
  r->emit_events = emit_events;
  r->step = ROW_STEP_Z_SEND;
  r->z_target_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, s_row_cfg.z_major10);
  r->z_return_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, s_row_cfg.z_return_major10);
  r->next_cmd_retry_ms = HAL_GetTick();
  r->next_poll_ms = HAL_GetTick();
  if (emit_events) wf_emit_event("RW", "START");
  return 0;
}

static void wf_abort_current(const char *reason)
{
  const char *proc = wf_current_proc_name();
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  abort_stop_flow_t abort_flow;

  wf_restore_shake_motion_best_effort();
  wf_abort_outputs_common();
  wf_emit_abort(proc, reason);

  memset(&abort_flow, 0, sizeof(abort_flow));
  abort_flow.active = 1u;
  abort_flow.need_x_stop = wf_axis_can_receive_stop(x);
  abort_flow.need_z_stop = wf_axis_can_receive_stop(z);
  abort_flow.next_cmd_ms = HAL_GetTick();
  snprintf(abort_flow.proc, sizeof(abort_flow.proc), "%s", proc);

  wf_reset_all();
  s_wf.kind = WF_KIND_ABORT_STOP;
  s_wf.abort_stop = abort_flow;
}

static uint32_t wf_remaining_ms(uint32_t now, uint32_t due_ms)
{
  return ((int32_t)(due_ms - now) > 0) ? (uint32_t)(due_ms - now) : 1u;
}

static void wf_shift_time_ms(uint32_t *value, uint32_t delta_ms)
{
  if (value != NULL && *value != 0u) {
    *value += delta_ms;
  }
}

static void wf_shift_all_timers(uint32_t delta_ms)
{
  wf_shift_time_ms(&s_wf.start_ms, delta_ms);

  wf_shift_time_ms(&s_wf.drain.step_enter_ms, delta_ms);
  wf_shift_time_ms(&s_wf.drain.deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.drain.next_action_ms, delta_ms);
  wf_shift_time_ms(&s_wf.drain.next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.drain.next_cmd_retry_ms, delta_ms);

  wf_shift_time_ms(&s_wf.row.step_enter_ms, delta_ms);
  wf_shift_time_ms(&s_wf.row.deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.row.next_action_ms, delta_ms);
  wf_shift_time_ms(&s_wf.row.next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.row.next_cmd_retry_ms, delta_ms);

  wf_shift_time_ms(&s_wf.plate.step_enter_ms, delta_ms);
  wf_shift_time_ms(&s_wf.plate.deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.plate.next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.plate.next_cmd_retry_ms, delta_ms);

  wf_shift_time_ms(&s_wf.shake.settle_deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.shake.step_enter_ms, delta_ms);
  wf_shift_time_ms(&s_wf.shake.deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.shake.next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.shake.next_cmd_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.shake.run_start_ms, delta_ms);

  wf_shift_time_ms(&s_wf.soak.deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.soak.step_enter_ms, delta_ms);
  wf_shift_time_ms(&s_wf.soak.next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.soak.next_z_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.soak.next_cmd_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.soak.next_z_home_retry_ms, delta_ms);

  wf_shift_time_ms(&s_wf.bfill.step_enter_ms, delta_ms);
  wf_shift_time_ms(&s_wf.bfill.deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.bfill.next_action_ms, delta_ms);
  wf_shift_time_ms(&s_wf.bfill.next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.bfill.next_cmd_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.bfill.next_home_x_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.bfill.next_home_z_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.bfill.next_z_poll_ms, delta_ms);

  wf_shift_time_ms(&s_wf.basp.step_enter_ms, delta_ms);
  wf_shift_time_ms(&s_wf.basp.deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.basp.next_action_ms, delta_ms);
  wf_shift_time_ms(&s_wf.basp.next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.basp.next_z_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.basp.next_cmd_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.basp.next_home_z_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.basp.next_home_x_retry_ms, delta_ms);

  wf_shift_time_ms(&s_wf.seq.step_enter_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.deadline_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.final_z_home_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.final_x_home_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.final_x_submit_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.final_z_next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.final_x_next_poll_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.pre_sk_stable_since_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.pre_basp_stable_since_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.pre_basp_next_retry_ms, delta_ms);
  wf_shift_time_ms(&s_wf.seq.next_cmd_retry_ms, delta_ms);
}

static void wf_pause_prepare_drain(uint32_t now)
{
  drain_flow_t *d = &s_wf.drain;
  if (d->active == 0u) return;

  switch (d->step) {
    case DRAIN_STEP_X_WAIT:
      d->step = DRAIN_STEP_X_SEND;
      d->next_cmd_retry_ms = now;
      break;
    case DRAIN_STEP_WAIT_VALVE_DELAY:
    case DRAIN_STEP_RUN_FEED:
    case DRAIN_STEP_WAIT_Z_RETURN_DELAY:
      d->valves_closed = 1u;
      d->step = DRAIN_STEP_Z_AND_WASTE_START;
      d->next_cmd_retry_ms = now;
      break;
    case DRAIN_STEP_Z_RETURN_WAIT:
      d->step = DRAIN_STEP_Z_RETURN_SEND;
      d->next_cmd_retry_ms = now;
      break;
    default:
      break;
  }
}

static void wf_pause_prepare_row(uint32_t now)
{
  row_wash_flow_t *r = &s_wf.row;
  if (r->active == 0u) return;

  switch (r->step) {
    case ROW_STEP_Z_WAIT:
      r->step = ROW_STEP_Z_SEND;
      r->next_cmd_retry_ms = now;
      break;
    case ROW_STEP_WASTE_LEAD_WAIT:
    case ROW_STEP_RUN_BOTH_WAIT:
    case ROW_STEP_FEED_OFF_WAIT_WASTE:
      r->step = ROW_STEP_WASTE_ON;
      r->next_cmd_retry_ms = now;
      break;
    case ROW_STEP_Z_RETURN_WAIT:
      r->step = ROW_STEP_Z_RETURN_SEND;
      r->next_cmd_retry_ms = now;
      break;
    default:
      break;
  }
}

static void wf_pause_prepare_plate(uint32_t now)
{
  plate_wash_flow_t *p = &s_wf.plate;
  if (p->active == 0u) return;

  if (p->step == PW_STEP_X_START_WAIT) {
    p->step = PW_STEP_X_START_SEND;
    p->next_cmd_retry_ms = now;
  } else if (p->step == PW_STEP_X_NEXT_WAIT) {
    p->step = PW_STEP_X_NEXT_SEND;
    p->next_cmd_retry_ms = now;
  }
}

static void wf_pause_prepare_shake(uint32_t now)
{
  shake_flow_t *s = &s_wf.shake;
  uint32_t duration_ms;
  uint32_t remaining_ms;

  if (s->active == 0u) return;

  switch (s->step) {
    case SHAKE_STEP_Z_SAFE_WAIT:
      s->step = SHAKE_STEP_Z_SAFE_SEND;
      s->next_cmd_retry_ms = now;
      break;
    case SHAKE_STEP_X_CENTER_ACK_WAIT:
    case SHAKE_STEP_X_CENTER_BUSY_WAIT:
    case SHAKE_STEP_X_CENTER_WAIT:
      s->x_center_req_id = 0u;
      s->x_center_ack_lost = 0u;
      s->step = SHAKE_STEP_X_CENTER_SEND;
      s->next_cmd_retry_ms = now;
      break;
    case SHAKE_STEP_RUN_ACK_WAIT:
    case SHAKE_STEP_RUN_WAIT:
      duration_ms = (uint32_t)s->cfg.shake_time_t10 * 100u;
      remaining_ms = wf_remaining_ms(now, s->run_start_ms + duration_ms);
      s->cfg.shake_time_t10 = (uint16_t)((remaining_ms + 99u) / 100u);
      if (s->cfg.shake_time_t10 == 0u) s->cfg.shake_time_t10 = 1u;
      s->req_id = 0u;
      s->ack_lost = 0u;
      s->motion_seen = 0u;
      s->run_start_ms = 0u;
      s->step = SHAKE_STEP_X_CENTER_SEND;
      s->next_cmd_retry_ms = now;
      break;
    default:
      break;
  }
}

static void wf_pause_prepare_soak(uint32_t now)
{
  soak_flow_t *s = &s_wf.soak;
  if (s->active == 0u) return;

  if (s->step == SOAK_STEP_HOME_WAIT) {
    s->x_home_sent = 0u;
    s->z_home_sent = 0u;
    s->x_home_accepted = 0u;
    s->z_home_accepted = 0u;
    s->x_home_req_id = 0u;
    s->z_home_req_id = 0u;
    s->next_cmd_retry_ms = now;
    s->next_z_home_retry_ms = now;
    s->next_poll_ms = now;
    s->next_z_poll_ms = now;
    s->step = SOAK_STEP_HOME_SEND;
  }
}

static void wf_pause_prepare_bfill(uint32_t now)
{
  batch_fill_flow_t *b = &s_wf.bfill;
  if (b->active == 0u) return;

  if (b->step >= BFILL_STEP_X_SEND && b->step <= BFILL_STEP_NEXT_ROW) {
    b->resume_waste_on = 1u;
  }

  switch (b->step) {
    case BFILL_STEP_X_WAIT:
      b->step = BFILL_STEP_X_SEND;
      b->next_cmd_retry_ms = now;
      break;
    case BFILL_STEP_Z_TARGET_ACK_WAIT:
    case BFILL_STEP_Z_TARGET_WAIT:
      b->z_move_req_id = 0u;
      b->z_move_retry_count = 0u;
      b->step = BFILL_STEP_Z_TARGET_SEND;
      b->next_cmd_retry_ms = now;
      break;
    case BFILL_STEP_FILL_WAIT:
      b->resume_fill_remaining_ms = wf_remaining_ms(now, b->next_action_ms);
      b->deadline_ms = now + BFILL_Z_TIMEOUT_MS;
      b->step_enter_ms = now;
      b->next_poll_ms = now;
      b->step = BFILL_STEP_Z_TARGET_WAIT;
      break;
    case BFILL_STEP_Z_SAFE_ACK_WAIT:
    case BFILL_STEP_Z_SAFE_WAIT:
      b->z_move_req_id = 0u;
      b->z_move_retry_count = 0u;
      b->step = BFILL_STEP_Z_SAFE_SEND;
      b->next_cmd_retry_ms = now;
      break;
    case BFILL_STEP_HOME_X_SEND:
    case BFILL_STEP_HOME_Z_SEND:
    case BFILL_STEP_HOME_WAIT:
      b->x_home_sent = 0u;
      b->z_home_sent = 0u;
      b->x_home_accepted = 0u;
      b->z_home_accepted = 0u;
      b->x_home_done = 0u;
      b->z_home_done = 0u;
      b->x_home_req_id = 0u;
      b->z_home_req_id = 0u;
      b->next_home_x_retry_ms = now;
      b->next_home_z_retry_ms = now;
      b->next_poll_ms = now;
      b->next_z_poll_ms = now;
      b->deadline_ms = now + BFILL_HOME_TIMEOUT_MS;
      b->step_enter_ms = now;
      b->step = BFILL_STEP_HOME_X_SEND;
      break;
    default:
      break;
  }
}

static void wf_pause_prepare_basp(uint32_t now)
{
  batch_aspirate_flow_t *b = &s_wf.basp;
  if (b->active == 0u) return;

  if (b->step >= BASP_STEP_Z_SAFE_SEND && b->step <= BASP_STEP_NEXT_POINT_OR_ROW) {
    b->resume_waste_on = 1u;
  }

  switch (b->step) {
    case BASP_STEP_Z_SAFE_WAIT:
      b->step = BASP_STEP_Z_SAFE_SEND;
      b->next_cmd_retry_ms = now;
      break;
    case BASP_STEP_X_POINT_WAIT:
      b->step = BASP_STEP_X_POINT_SEND;
      b->next_cmd_retry_ms = now;
      break;
    case BASP_STEP_Z_ASP_WAIT:
      b->step = BASP_STEP_Z_ASP_SEND;
      b->next_cmd_retry_ms = now;
      break;
    case BASP_STEP_ASP_WAIT:
      b->resume_asp_remaining_ms = wf_remaining_ms(now, b->next_action_ms);
      b->deadline_ms = now + BASP_Z_TIMEOUT_MS;
      b->step_enter_ms = now;
      b->next_poll_ms = now;
      b->step = BASP_STEP_Z_ASP_WAIT;
      break;
    case BASP_STEP_Z_SHIFT_WAIT:
      b->step = BASP_STEP_Z_SHIFT_SEND;
      b->next_cmd_retry_ms = now;
      break;
    case BASP_STEP_HOME_Z_SEND:
    case BASP_STEP_HOME_X_SEND:
    case BASP_STEP_WAIT_HOME:
      b->z_home_sent = 0u;
      b->x_home_sent = 0u;
      b->z_home_accepted = 0u;
      b->x_home_accepted = 0u;
      b->z_home_done = 0u;
      b->x_home_done = 0u;
      b->z_home_req_id = 0u;
      b->x_home_req_id = 0u;
      b->next_home_z_retry_ms = now;
      b->next_home_x_retry_ms = now;
      b->next_poll_ms = now;
      b->next_z_poll_ms = now;
      b->deadline_ms = now + BASP_HOME_TIMEOUT_MS;
      b->step_enter_ms = now;
      b->step = BASP_STEP_HOME_Z_SEND;
      break;
    default:
      break;
  }
}

static void wf_pause_prepare_sequence(uint32_t now)
{
  sequence_flow_t *q = &s_wf.seq;
  if (q->active == 0u) return;

  if (q->step == SEQ_STEP_FINAL_SAFE_WAIT) {
    q->step = SEQ_STEP_FINAL_SAFE_START;
    q->next_cmd_retry_ms = now;
  }
}

static void wf_pause_prepare_context(uint32_t now)
{
  wf_pause_prepare_drain(now);
  wf_pause_prepare_row(now);
  wf_pause_prepare_plate(now);
  wf_pause_prepare_shake(now);
  wf_pause_prepare_soak(now);
  wf_pause_prepare_bfill(now);
  wf_pause_prepare_basp(now);
  wf_pause_prepare_sequence(now);
}

static void wf_pause_stop_task(void)
{
  workflow_pause_t *p = &s_wf.pause;
  uint32_t now = HAL_GetTick();

  if (p->active == 0u) return;
  wf_defer_polls();
  if (RS485M_IsBusy()) return;

  if (p->need_x_stop && !p->x_stop_sent) {
    if ((int32_t)(now - p->next_cmd_ms) >= 0) {
      if (RS485M_Stop(RS485M_NODE_X) == 0) {
        p->x_stop_sent = 1u;
      }
      p->next_cmd_ms = now + WF_ABORT_STOP_RETRY_MS;
    }
    return;
  }

  if (p->need_z_stop && !p->z_stop_sent) {
    if ((int32_t)(now - p->next_cmd_ms) >= 0) {
      if (RS485M_Stop(RS485M_NODE_Z) == 0) {
        p->z_stop_sent = 1u;
      }
      p->next_cmd_ms = now + WF_ABORT_STOP_RETRY_MS;
    }
  }
}

static void wf_resume_force_due_now(uint32_t now)
{
  if (s_wf.drain.active) {
    s_wf.drain.next_poll_ms = now;
  }
  if (s_wf.row.active) {
    s_wf.row.next_poll_ms = now;
  }
  if (s_wf.plate.active) {
    s_wf.plate.next_poll_ms = now;
  }
  if (s_wf.shake.active) {
    s_wf.shake.next_poll_ms = now;
  }
  if (s_wf.soak.active) {
    s_wf.soak.next_poll_ms = now;
    s_wf.soak.next_z_poll_ms = now;
  }
  if (s_wf.bfill.active) {
    s_wf.bfill.next_poll_ms = now;
    s_wf.bfill.next_z_poll_ms = now;
  }
  if (s_wf.basp.active) {
    s_wf.basp.next_poll_ms = now;
    s_wf.basp.next_z_poll_ms = now;
  }
  if (s_wf.seq.active) {
    s_wf.seq.next_poll_ms = now;
    s_wf.seq.final_z_next_poll_ms = now;
    s_wf.seq.final_x_next_poll_ms = now;
  }
}

static uint8_t bfill_z_move_retry(batch_fill_flow_t *b,
                                     uint32_t now,
                                     bfill_step_t retry_step,
                                     const char *stage_prefix,
                                     const char *abort_reason)
{
  char stage[48];

  if (b == NULL) return 0u;

  if (b->z_move_retry_count < BFILL_Z_MOVE_MAX_RETRY) {
    b->z_move_retry_count++;
    b->z_move_req_id = 0u;
    b->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
    b->step = retry_step;
    snprintf(stage, sizeof(stage), "%s RETRY %u/%u",
             stage_prefix,
             (unsigned)b->z_move_retry_count,
             (unsigned)BFILL_Z_MOVE_MAX_RETRY);
    wf_emit_event("BFILL", stage);
    return 1u;
  }

  wf_abort_current(abort_reason);
  return 0u;
}

static uint8_t wf_axis_home_done(uint8_t addr, const rs485m_node_cache_t *node)
{
  return wf_axis_at_home_position(addr, node);
}

static uint8_t wf_axis_home_observed(uint8_t addr, const rs485m_node_cache_t *node)
{
  if (node == NULL || !node->online) return 0u;
  if (node->status.fault != RS485M_FAULT_NONE) return 0u;
  if (node->status.state == RS485M_STATE_HOMING) return 1u;
  return wf_axis_home_done(addr, node);
}

static int wf_home_retry_or_fail(uint8_t *sent,
                                 uint32_t *req_id,
                                 uint8_t *retry_count,
                                 uint32_t *retry_due_ms,
                                 uint32_t now,
                                 const char *proc,
                                 const char *axis_label,
                                 const char *reason)
{
  char stage[48];

  if (sent == NULL || req_id == NULL || retry_count == NULL ||
      retry_due_ms == NULL || proc == NULL || axis_label == NULL) return -1;

  if (*retry_count < WF_HOME_CMD_MAX_RETRY) {
    *retry_count = (uint8_t)(*retry_count + 1u);
    *sent = 0u;
    *req_id = 0u;
    *retry_due_ms = now + WF_MOVE_CMD_RETRY_MS;
    snprintf(stage, sizeof(stage), "%s_%s_RETRY %u/%u",
             axis_label,
             (reason != NULL) ? reason : "ACK",
             (unsigned)*retry_count,
             (unsigned)WF_HOME_CMD_MAX_RETRY);
    wf_emit_event(proc, stage);
    return 0;
  }

  return -1;
}

static int wf_home_cmd_task(uint8_t addr,
                            const rs485m_node_cache_t *node,
                            uint8_t *sent,
                            uint8_t *accepted,
                            uint32_t *req_id,
                            uint8_t *retry_count,
                            uint32_t *retry_due_ms,
                            uint32_t now,
                            const char *proc,
                            const char *axis_label)
{
  rs485m_req_info_t req;
  int rc;
  char stage[48];

  if (sent == NULL || accepted == NULL || req_id == NULL ||
      retry_count == NULL || retry_due_ms == NULL ||
      proc == NULL || axis_label == NULL) return -1;

  if (*accepted) return 1;

  /* 如果状态缓存显示该轴已经有效回零且停止，就不要重复发送 HOME。
   * 这用于避免 BFILL 收尾已回零后，SOAK 阶段再次下发 XH/ZH。 */
  if (wf_axis_home_done(addr, node)) {
    *sent = 1u;
    *accepted = 1u;
    *req_id = 0u;
    return 1;
  }

  if (addr == RS485M_NODE_X) {
    rc = wf_prepare_z_before_x_home(now, proc, axis_label);
    if (rc < 0) return -1;
    if (rc == 0) return 0;
  }

  if (!*sent) {
    if ((int32_t)(now - *retry_due_ms) < 0) return 0;

    rc = wf_try_home(addr);
    if (rc == 0) {
      *sent = 1u;
      *req_id = RS485M_GetLastSubmitReqId();
      snprintf(stage, sizeof(stage), "%s req=%lu",
               axis_label,
               (unsigned long)*req_id);
      wf_emit_event(proc, stage);
      return 0;
    }

    if (rc == -2) return 0;
    return wf_home_retry_or_fail(sent, req_id, retry_count, retry_due_ms, now, proc, axis_label, "SUBMIT");
  }

  if (*req_id == 0u || RS485M_GetReqInfo(*req_id, &req) != 0) {
    return wf_home_retry_or_fail(sent, req_id, retry_count, retry_due_ms, now, proc, axis_label, "REQ");
  }

  if (req.state == RS485M_REQ_STATE_PENDING) return 0;

  if (req.state == RS485M_REQ_STATE_DONE && req.result == RS485M_RES_OK) {
    *accepted = 1u;
    snprintf(stage, sizeof(stage), "%s_ACK_OK seq=%u",
             axis_label,
             (unsigned)req.seq);
    wf_emit_event(proc, stage);
    return 1;
  }

  if (req.state == RS485M_REQ_STATE_DONE && req.result == RS485M_RES_BUSY) {
    if (wf_axis_home_observed(addr, node)) {
      *accepted = 1u;
      snprintf(stage, sizeof(stage), "%s_BUSY_POLL", axis_label);
      wf_emit_event(proc, stage);
      return 1;
    }
    return wf_home_retry_or_fail(sent, req_id, retry_count, retry_due_ms, now, proc, axis_label, "BUSY");
  }

  if (req.state == RS485M_REQ_STATE_TIMEOUT) {
    /* HOME 与 MOVE_ABS/SHAKE 类似：ACK 超时并不一定表示从板没有收到命令。
     * 现场表现常见为“轴已经开始回零/已经回到零点，但主板没有收到 HOME ACK”。
     * 因此 HOME ACK 超时后不再盲目重发多次，避免重复 HOME 和误报 XHACK/ZHACK；
     * 改为交给后续状态查询接管，最终以“位置接近 0 且停止”作为完成条件。
     * 如果命令确实没有被从板接收，HOME_WAIT 会在总超时后报 XHTIMEOUT/ZHTIMEOUT。 */
    *accepted = 1u;
    snprintf(stage, sizeof(stage), "%s_ACKTO_POLL", axis_label);
    wf_emit_event(proc, stage);
    return 1;
  }

  if (req.state == RS485M_REQ_STATE_UART_ERROR) {
    return wf_home_retry_or_fail(sent, req_id, retry_count, retry_due_ms, now, proc, axis_label, "UART");
  }

  return -1;
}


static uint8_t row_task(row_wash_flow_t *r)
{
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  uint32_t now = HAL_GetTick();
  int rc;
  char stage[32];

  if (r == NULL || !r->active) return 1u;
  wf_defer_polls();

  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) {
    wf_abort_current("FULL");
    return 2u;
  }
  if (z != NULL && z->status.fault != RS485M_FAULT_NONE) {
    wf_abort_current("ZFAULT");
    return 2u;
  }

  switch (r->step) {
    case ROW_STEP_Z_SEND:
      if ((int32_t)(now - r->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, r->z_target_machine);
        r->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          r->deadline_ms = now + ROW_WASH_Z_TIMEOUT_MS;
          r->next_poll_ms = now;
          r->step_enter_ms = now;
          r->step = ROW_STEP_Z_WAIT;
          if (r->emit_events) {
            snprintf(stage, sizeof(stage), "ZP%u.%u", (unsigned)(s_row_cfg.z_major10 / 10u), (unsigned)(s_row_cfg.z_major10 % 10u));
            wf_emit_event("RW", stage);
          }
        }
      }
      break;

    case ROW_STEP_Z_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, r->z_target_machine, now, r->step_enter_ms, ROW_WASH_Z_TIMEOUT_MS)) {
        wf_abort_current("ZTIMEOUT");
        return 2u;
      }
      if (wf_link_problem(z, now, r->step_enter_ms)) {
        wf_abort_current("ZOFFLINE");
        return 2u;
      }
      wf_status_poll(RS485M_NODE_Z, now, &r->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_Z, z, r->z_target_machine)) {
        r->step = ROW_STEP_WASTE_ON;
      }
      break;

    case ROW_STEP_WASTE_ON:
      wf_set_pump_percent_and_report(PUMP_M2_WASTE, s_row_cfg.waste_pct);
      if (r->emit_events) {
        snprintf(stage, sizeof(stage), "W%u", (unsigned)s_row_cfg.waste_pct);
        wf_emit_event("RW", stage);
      }
      r->deadline_ms = now + ((uint32_t)s_row_cfg.waste_time_t10 * 100u);
      r->next_action_ms = now + ROW_WASH_WASTE_LEAD_MS;
      r->step = ROW_STEP_WASTE_LEAD_WAIT;
      break;

    case ROW_STEP_WASTE_LEAD_WAIT:
      if ((int32_t)(now - r->next_action_ms) >= 0) {
        r->step = ROW_STEP_VALVE_AND_FEED_ON;
      }
      break;

    case ROW_STEP_VALVE_AND_FEED_ON:
      Valve_Set(VALVE_CH1, 1u);
      CMD_ReportValveState(Valve_GetState(VALVE_CH1),
                           Valve_GetState(VALVE_CH2),
                           Valve_GetState(VALVE_CH3));
      if (r->emit_events) wf_emit_event("RW", "V11");
      wf_set_pump_percent_and_report(PUMP_M1_FEED, s_row_cfg.feed_pct);
      if (r->emit_events) {
        snprintf(stage, sizeof(stage), "P%u", (unsigned)s_row_cfg.feed_pct);
        wf_emit_event("RW", stage);
      }
      r->next_action_ms = now + ((uint32_t)s_row_cfg.feed_time_t10 * 100u);
      r->step = ROW_STEP_RUN_BOTH_WAIT;
      break;

    case ROW_STEP_RUN_BOTH_WAIT:
      if ((int32_t)(now - r->next_action_ms) >= 0) {
        wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
        r->step = ROW_STEP_FEED_OFF_WAIT_WASTE;
      }
      break;

    case ROW_STEP_FEED_OFF_WAIT_WASTE:
      if ((int32_t)(now - r->deadline_ms) >= 0) {
        r->step = ROW_STEP_A0;
      }
      break;

    case ROW_STEP_A0:
      wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
      wf_set_pump_percent_and_report(PUMP_M2_WASTE, 0u);
      wf_valves_all_off_and_report();
      if (r->emit_events) wf_emit_event("RW", "A0");
      r->next_cmd_retry_ms = now;
      r->step = ROW_STEP_Z_RETURN_SEND;
      break;

    case ROW_STEP_Z_RETURN_SEND:
      if ((int32_t)(now - r->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, r->z_return_machine);
        r->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          r->deadline_ms = now + ROW_WASH_Z_RETURN_TIMEOUT_MS;
          r->next_poll_ms = now;
          r->step_enter_ms = now;
          r->step = ROW_STEP_Z_RETURN_WAIT;
          if (r->emit_events) {
            snprintf(stage, sizeof(stage), "ZP%u.%u", (unsigned)(s_row_cfg.z_return_major10 / 10u), (unsigned)(s_row_cfg.z_return_major10 % 10u));
            wf_emit_event("RW", stage);
          }
        }
      }
      break;

    case ROW_STEP_Z_RETURN_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, r->z_return_machine, now, r->step_enter_ms, ROW_WASH_Z_RETURN_TIMEOUT_MS)) {
        wf_abort_current("ZRETTIMEOUT");
        return 2u;
      }
      if (wf_link_problem(z, now, r->step_enter_ms)) {
        wf_abort_current("ZOFFLINE");
        return 2u;
      }
      wf_status_poll(RS485M_NODE_Z, now, &r->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_Z, z, r->z_return_machine)) {
        r->step = ROW_STEP_DONE;
      }
      break;

    case ROW_STEP_DONE:
      r->active = 0u;
      if (r->emit_events) wf_emit_event("RW", "DONE");
      return 1u;

    case ROW_STEP_IDLE:
    default:
      r->active = 0u;
      return 1u;
  }

  return 0u;
}

uint8_t APP_IsDrainActive(void)
{
  return (s_wf.kind == WF_KIND_DRAIN && s_wf.drain.active) ? 1u : 0u;
}

uint8_t APP_IsWorkflowActive(void)
{
  return (s_wf.kind != WF_KIND_NONE) ? 1u : 0u;
}

uint8_t APP_IsWorkflowPaused(void)
{
  return (s_wf.paused != 0u) ? 1u : 0u;
}

static const char* wf_seq_stage_name(seq_step_t step)
{
  switch (step) {
    case SEQ_STEP_DR_START:
    case SEQ_STEP_DR_WAIT:          return "DR";
    case SEQ_STEP_BFILL_START:
    case SEQ_STEP_BFILL_WAIT:       return "BFILL";
    case SEQ_STEP_SOAK_START:
    case SEQ_STEP_SOAK_WAIT:        return "SOAK";
    case SEQ_STEP_PRE_SHAKE_SYNC:
    case SEQ_STEP_SHAKE_START:
    case SEQ_STEP_SHAKE_WAIT:       return "SK";
    case SEQ_STEP_PRE_BASP_SYNC:
    case SEQ_STEP_BASP_START:
    case SEQ_STEP_BASP_WAIT:        return "BASP";
    case SEQ_STEP_NEXT_CYCLE_CHECK: return "NEXT";
    case SEQ_STEP_FINAL_SAFE_START:
    case SEQ_STEP_FINAL_SAFE_WAIT:  return "FINAL";
    case SEQ_STEP_DONE:             return "DONE";
    case SEQ_STEP_ERROR:            return "ERROR";
    default:                        return "SEQ";
  }
}

static const char* wf_bfill_step_name(bfill_step_t step)
{
  switch (step) {
    case BFILL_STEP_PREP:              return "PREP";
    case BFILL_STEP_X_SEND:
    case BFILL_STEP_X_WAIT:            return "X";
    case BFILL_STEP_Z_TARGET_SEND:
    case BFILL_STEP_Z_TARGET_ACK_WAIT:
    case BFILL_STEP_Z_TARGET_WAIT:     return "ZTARGET";
    case BFILL_STEP_FILL_WAIT:         return "FILL";
    case BFILL_STEP_POST_ASP_WAIT:     return "POST";
    case BFILL_STEP_Z_SAFE_SEND:
    case BFILL_STEP_Z_SAFE_ACK_WAIT:
    case BFILL_STEP_Z_SAFE_WAIT:       return "ZSAFE";
    case BFILL_STEP_NEXT_ROW:          return "NEXT";
    case BFILL_STEP_HOME_X_SEND:
    case BFILL_STEP_HOME_Z_SEND:
    case BFILL_STEP_HOME_WAIT:         return "HOME";
    case BFILL_STEP_DONE:              return "DONE";
    default:                           return "IDLE";
  }
}

static const char* wf_basp_step_name(basp_step_t step)
{
  switch (step) {
    case BASP_STEP_PREP:          return "PREP";
    case BASP_STEP_WASTE_ON:      return "WASTE";
    case BASP_STEP_X_POINT_SEND:
    case BASP_STEP_X_POINT_WAIT:  return "XPOINT";
    case BASP_STEP_Z_ASP_SEND:
    case BASP_STEP_Z_ASP_WAIT:    return "ZASP";
    case BASP_STEP_ASP_WAIT:      return "ASP";
    case BASP_STEP_Z_SHIFT_SEND:
    case BASP_STEP_Z_SHIFT_WAIT:  return "ZSHIFT";
    case BASP_STEP_Z_SAFE_SEND:
    case BASP_STEP_Z_SAFE_WAIT:   return "ZSAFE";
    case BASP_STEP_NEXT_POINT_OR_ROW: return "NEXT";
    case BASP_STEP_HOME_Z_SEND:
    case BASP_STEP_HOME_X_SEND:
    case BASP_STEP_WAIT_HOME:     return "HOME";
    case BASP_STEP_W_OFF:         return "W0";
    case BASP_STEP_A0:            return "A0";
    case BASP_STEP_DONE:          return "DONE";
    default:                      return "IDLE";
  }
}

static const char* wf_stage_name(void)
{
  if (s_wf.bfill.active) return "BFILL";
  if (s_wf.basp.active) return "BASP";
  if (s_wf.soak.active) return "SOAK";
  if (s_wf.shake.active) return "SK";
  if (s_wf.drain.active) return "DR";
  if (s_wf.row.active) return "RW";
  if (s_wf.plate.active) return "PW";
  if (s_wf.seq.active) return wf_seq_stage_name(s_wf.seq.step);
  return wf_kind_name(s_wf.kind);
}

static const char* wf_substep_name(void)
{
  if (s_wf.bfill.active) return wf_bfill_step_name(s_wf.bfill.step);
  if (s_wf.basp.active) return wf_basp_step_name(s_wf.basp.step);
  if (s_wf.soak.active) {
    switch (s_wf.soak.step) {
      case SOAK_STEP_HOME_SEND:
      case SOAK_STEP_HOME_WAIT:  return "HOME";
      case SOAK_STEP_TIMER_WAIT: return "TIMER";
      case SOAK_STEP_DONE:       return "DONE";
      default:                   return "IDLE";
    }
  }
  if (s_wf.shake.active) {
    switch (s_wf.shake.step) {
      case SHAKE_STEP_Z_SAFE_SEND:
      case SHAKE_STEP_Z_SAFE_WAIT:       return "ZSAFE";
      case SHAKE_STEP_X_CENTER_SEND:
      case SHAKE_STEP_X_CENTER_ACK_WAIT:
      case SHAKE_STEP_X_CENTER_BUSY_WAIT:
      case SHAKE_STEP_X_CENTER_WAIT:     return "XCENTER";
      case SHAKE_STEP_RUN_SEND:
      case SHAKE_STEP_RUN_ACK_WAIT:
      case SHAKE_STEP_RUN_WAIT:          return "RUN";
      case SHAKE_STEP_SETTLE:            return "SETTLE";
      case SHAKE_STEP_DONE:              return "DONE";
      default:                           return "IDLE";
    }
  }
  if (s_wf.seq.active) return wf_seq_stage_name(s_wf.seq.step);
  return "-";
}

static char wf_current_row_char(void)
{
  const app_batch_fill_plan_t *fill_plan = APP_GetBatchFillPlan();
  const app_batch_aspirate_plan_t *asp_plan = APP_GetBatchAspiratePlan();

  if (s_wf.bfill.active && fill_plan != NULL && s_wf.bfill.row_index < fill_plan->row_count) {
    return (char)('A' + fill_plan->rows[s_wf.bfill.row_index]);
  }
  if (s_wf.basp.active && asp_plan != NULL && s_wf.basp.row_index < asp_plan->row_count) {
    return (char)('A' + asp_plan->rows[s_wf.basp.row_index]);
  }
  return '\0';
}

static uint32_t wf_current_remaining_ms(uint32_t now)
{
  if (s_wf.soak.active && s_wf.soak.step == SOAK_STEP_TIMER_WAIT) {
    return wf_remaining_ms(now, s_wf.soak.deadline_ms);
  }
  if (s_wf.bfill.active) {
    if (s_wf.bfill.step == BFILL_STEP_FILL_WAIT) return wf_remaining_ms(now, s_wf.bfill.next_action_ms);
    if (s_wf.bfill.resume_fill_remaining_ms != 0u) return s_wf.bfill.resume_fill_remaining_ms;
  }
  if (s_wf.basp.active) {
    if (s_wf.basp.step == BASP_STEP_ASP_WAIT) return wf_remaining_ms(now, s_wf.basp.next_action_ms);
    if (s_wf.basp.resume_asp_remaining_ms != 0u) return s_wf.basp.resume_asp_remaining_ms;
  }
  if (s_wf.shake.active) {
    if (s_wf.shake.step == SHAKE_STEP_RUN_WAIT || s_wf.shake.step == SHAKE_STEP_RUN_ACK_WAIT) {
      return wf_remaining_ms(now, s_wf.shake.run_start_ms + ((uint32_t)s_wf.shake.cfg.shake_time_t10 * 100u));
    }
    if (s_wf.shake.step == SHAKE_STEP_SETTLE) return wf_remaining_ms(now, s_wf.shake.settle_deadline_ms);
  }
  if (s_wf.drain.active) {
    if (s_wf.drain.step == DRAIN_STEP_RUN_FEED ||
        s_wf.drain.step == DRAIN_STEP_WAIT_VALVE_DELAY ||
        s_wf.drain.step == DRAIN_STEP_WAIT_Z_RETURN_DELAY) {
      return wf_remaining_ms(now, s_wf.drain.next_action_ms);
    }
  }
  if (s_wf.row.active) {
    if (s_wf.row.step == ROW_STEP_WASTE_LEAD_WAIT ||
        s_wf.row.step == ROW_STEP_RUN_BOTH_WAIT) {
      return wf_remaining_ms(now, s_wf.row.next_action_ms);
    }
    if (s_wf.row.step == ROW_STEP_FEED_OFF_WAIT_WASTE) {
      return wf_remaining_ms(now, s_wf.row.deadline_ms);
    }
  }
  return 0u;
}

void APP_WorkflowFormatStatus(char *buf, uint16_t len)
{
  const char *state;
  char row_text[12] = "";
  char rem_text[24] = "";
  char row = '\0';
  uint32_t rem_ms;

  if (buf == NULL || len == 0u) return;
  buf[0] = '\0';

  if (s_wf.kind == WF_KIND_NONE) {
    snprintf(buf, len, "WF IDLE");
    return;
  }

  if (s_wf.kind == WF_KIND_ABORT_STOP) {
    snprintf(buf, len, "WF ABORTING");
    return;
  }

  state = (s_wf.paused != 0u) ? "PAUSED" : "RUNNING";
  row = wf_current_row_char();
  if (row != '\0') {
    snprintf(row_text, sizeof(row_text), " ROW=%c", row);
  }
  rem_ms = wf_current_remaining_ms(HAL_GetTick());
  if (rem_ms != 0u) {
    snprintf(rem_text, sizeof(rem_text), " REM_MS=%lu", (unsigned long)rem_ms);
  }

  snprintf(buf, len, "WF %s KIND=%s STEP=%s%s SUB=%s%s",
           state,
           wf_kind_name(s_wf.kind),
           wf_stage_name(),
           row_text,
           wf_substep_name(),
           rem_text);
}

int APP_WorkflowPause(void)
{
  const rs485m_node_cache_t *x;
  const rs485m_node_cache_t *z;
  uint32_t now;

  if (s_wf.kind == WF_KIND_NONE) return -1;
  if (s_wf.kind == WF_KIND_ABORT_STOP) return -3;
  if (s_wf.paused != 0u) return -2;

  now = HAL_GetTick();
  x = RS485M_GetNode(RS485M_NODE_X);
  z = RS485M_GetNode(RS485M_NODE_Z);

  wf_restore_shake_motion_best_effort();
  wf_pause_prepare_context(now);
  wf_abort_outputs_common();

  memset(&s_wf.pause, 0, sizeof(s_wf.pause));
  s_wf.pause.active = 1u;
  s_wf.pause.need_x_stop = wf_axis_can_receive_stop(x);
  s_wf.pause.need_z_stop = wf_axis_can_receive_stop(z);
  s_wf.pause.next_cmd_ms = now;
  s_wf.pause.paused_at_ms = now;
  s_wf.paused = 1u;

  wf_emit_event("WF", "PAUSED");
  wf_pause_stop_task();
  return 0;
}

int APP_WorkflowResume(void)
{
  uint32_t now;
  uint32_t delta_ms;

  if (s_wf.kind == WF_KIND_NONE || s_wf.paused == 0u) return -1;
  if ((s_wf.pause.need_x_stop && !s_wf.pause.x_stop_sent) ||
      (s_wf.pause.need_z_stop && !s_wf.pause.z_stop_sent)) {
    wf_pause_stop_task();
    return -2;
  }

  now = HAL_GetTick();
  delta_ms = now - s_wf.pause.paused_at_ms;
  wf_shift_all_timers(delta_ms);
  memset(&s_wf.pause, 0, sizeof(s_wf.pause));
  s_wf.paused = 0u;
  wf_resume_force_due_now(now);
  wf_emit_event("WF", "RESUMED");
  return 0;
}

int APP_WorkflowStop(void)
{
  const rs485m_node_cache_t *x;
  const rs485m_node_cache_t *z;
  abort_stop_flow_t stop_flow;
  uint32_t now;

  if (s_wf.kind == WF_KIND_NONE) {
    wf_abort_outputs_common();
    return -1;
  }

  now = HAL_GetTick();
  x = RS485M_GetNode(RS485M_NODE_X);
  z = RS485M_GetNode(RS485M_NODE_Z);

  wf_restore_shake_motion_best_effort();
  wf_abort_outputs_common();

  memset(&stop_flow, 0, sizeof(stop_flow));
  stop_flow.active = 1u;
  stop_flow.need_x_stop = wf_axis_can_receive_stop(x);
  stop_flow.need_z_stop = wf_axis_can_receive_stop(z);
  stop_flow.home_after_stop = 1u;
  stop_flow.next_cmd_ms = now;
  snprintf(stop_flow.proc, sizeof(stop_flow.proc), "WF");

  wf_reset_all();
  APP_CancelAutoHome();
  s_wf.kind = WF_KIND_ABORT_STOP;
  s_wf.abort_stop = stop_flow;
  wf_emit_event("WF", "STOPPING");
  return 0;
}

void APP_AbortDrain(const char *reason)
{
  if (!APP_IsDrainActive()) return;
  wf_abort_current(reason);
}

void APP_AbortWorkflow(const char *reason)
{
  if (!APP_IsWorkflowActive()) return;
  wf_abort_current(reason);
}

int APP_SetRowWashConfig(const app_row_wash_cfg_t *cfg)
{
  if (APP_IsWorkflowActive()) return -2;
  if (!wf_row_cfg_valid(cfg)) return -1;
  if (PARAM_SetRowWashConfig(cfg) != 0) return -1;
  s_row_cfg = *cfg;
  return 0;
}

const app_row_wash_cfg_t* APP_GetRowWashConfig(void)
{
  return &s_row_cfg;
}

int APP_SetPlateLayoutConfig(const char *layout_code, const app_plate_layout_cfg_t *cfg)
{
  plate_layout_t *layout = wf_find_layout_mutable(layout_code);
  int index = wf_layout_index_from_code(layout_code);

  if (APP_IsWorkflowActive()) return -2;
  if (layout == NULL || index < 0) return -1;
  if (!wf_plate_layout_cfg_valid(cfg)) return -1;
  if (PARAM_SetPlateLayout((uint8_t)index, cfg) != 0) return -1;
  layout->cfg = *cfg;
  return 0;
}

int APP_GetPlateLayoutConfig(const char *layout_code, app_plate_layout_cfg_t *cfg)
{
  const plate_layout_t *layout = wf_find_layout(layout_code);
  if (layout == NULL || cfg == NULL) return -1;
  *cfg = layout->cfg;
  return 0;
}

int APP_SetShakeConfig(const app_shake_cfg_t *cfg)
{
  if (APP_IsWorkflowActive()) return -2;
  if (!wf_shake_cfg_valid(cfg)) return -1;
  if (PARAM_SetShakeConfig(cfg) != 0) return -1;
  s_shake_cfg = *cfg;
  return 0;
}

const app_shake_cfg_t* APP_GetShakeConfig(void)
{
  return &s_shake_cfg;
}

int APP_SetShakeLevelConfig(uint8_t level, const app_shake_cfg_t *cfg)
{
  if (APP_IsWorkflowActive()) return -2;
  if (level > 2u) return -1;
  if (!wf_shake_cfg_valid(cfg)) return -1;

  /* 三档振板参数只作为调试 RAM 参数，不保存 Flash。 */
  s_shake_level_cfg[level] = *cfg;
  return 0;
}

const app_shake_cfg_t* APP_GetShakeLevelConfig(uint8_t level)
{
  if (level > 2u) return NULL;
  return &s_shake_level_cfg[level];
}

int APP_SetSoakConfig(const app_soak_cfg_t *cfg)
{
  app_soak_cfg_t fixed;

  if (APP_IsWorkflowActive()) return -2;
  if (cfg == NULL || cfg->soak_time_t10 == 0u) return -1;
  fixed = *cfg;
  /* SO 的 Z 安全高度不再由串口配置，统一固定为 ZP3.0。 */
  fixed.z_safe_major10 = BFILL_Z_SAFE_MAJOR10;
  if (!wf_soak_cfg_valid(&fixed)) return -1;
  if (PARAM_SetSoakConfig(&fixed) != 0) return -1;
  s_soak_cfg = fixed;
  return 0;
}

const app_soak_cfg_t* APP_GetSoakConfig(void)
{
  return &s_soak_cfg;
}

int APP_SetDrainConfig(const app_drain_cfg_t *cfg)
{
  if (APP_IsWorkflowActive()) return -2;
  if (!wf_drain_cfg_valid(cfg)) return -1;
  if (PARAM_SetDrainConfig(cfg) != 0) return -1;
  s_drain_cfg = *cfg;
  return 0;
}

const app_drain_cfg_t* APP_GetDrainConfig(void)
{
  return &s_drain_cfg;
}

const app_batch_fill_plan_t* APP_GetBatchFillPlan(void)
{
  return (s_bfill_plan.valid != 0u) ? &s_bfill_plan : NULL;
}

const app_batch_aspirate_plan_t* APP_GetBatchAspiratePlan(void)
{
  return (s_basp_plan.valid != 0u) ? &s_basp_plan : NULL;
}

const app_seq_cfg_t* APP_GetSequenceConfig(void)
{
  return (s_seq_cfg.valid != 0u) ? &s_seq_cfg : NULL;
}

int APP_RequestSequence(const app_seq_cfg_t *cfg)
{
  const plate_layout_t *layout;
  uint8_t rows[12];
  uint8_t count = 0u;
  int layout_index;
  uint8_t max_rows;

  /* SEQ参数校验，并启动自动流程状态机。
   * 当前版本已经接入 DR/BFILL/SO/SK/BASP，并在最后一轮吸液后执行真实最终回安全位。 */
  if (cfg == NULL) return -1;
  if (APP_IsWorkflowActive()) return -2;

  layout = wf_find_layout(cfg->layout_code);
  if (layout == NULL) return -4;
  if (cfg->rowmask == 0u) return -5;
  if (cfg->ul_per_hole == 0u || cfg->ul_per_hole > 5000u) return -6;
  if (cfg->liquid_id > 2u) return -7;
  if (cfg->clean_mode > 2u) return -8;
  if (cfg->soak_time_s > 3600u) return -9;
  if ((cfg->clean_mode == 0u || cfg->clean_mode == 2u) && cfg->soak_time_s == 0u) return -9;
  if (cfg->shake_level > 2u) return -10;
  if (cfg->asp_mode > 2u) return -11;
  if (cfg->asp_time_s == 0u || cfg->asp_time_s > 3600u) return -12;
  if (cfg->cycles == 0u || cfg->cycles > SEQ_MAX_CYCLES) return -13;

  layout_index = wf_layout_index_from_code(layout->code);
  if (layout_index < 0) return -4;
  if (!wf_bfill_volume_supported((uint8_t)layout_index, cfg->ul_per_hole)) return -6;
  max_rows = wf_layout_max_rows((uint8_t)layout_index);
  if (!wf_rowmask_to_list(cfg->rowmask, max_rows, rows, &count)) return -5;

  memset(&s_seq_cfg, 0, sizeof(s_seq_cfg));
  s_seq_cfg = *cfg;
  strncpy(s_seq_cfg.layout_code, layout->code, sizeof(s_seq_cfg.layout_code) - 1u);
  s_seq_cfg.layout_code[sizeof(s_seq_cfg.layout_code) - 1u] = '\0';
  s_seq_cfg.valid = 1u;

  wf_reset_all();
  APP_CancelAutoHome();
  s_wf.kind = WF_KIND_SEQUENCE;
  s_wf.start_ms = HAL_GetTick();
  s_wf.seq.active = 1u;
  s_wf.seq.current_cycle = 1u;
  s_wf.seq.total_cycles = s_seq_cfg.cycles;
  s_wf.seq.step = SEQ_STEP_DR_START;
  s_wf.seq.step_enter_ms = HAL_GetTick();
  wf_emit_event("SEQ", "START");

  return 0;
}

static int wf_start_batch_aspirate_core(const char *layout_code, uint16_t rowmask, uint8_t mode, uint16_t point_time_s, uint8_t standalone, uint8_t final_home_enable)
{
  const plate_layout_t *layout = wf_find_layout(layout_code);
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  batch_aspirate_flow_t *b = &s_wf.basp;
  uint8_t rows[12];
  uint8_t count = 0u;
  uint8_t i;
  uint8_t j;
  int layout_index;
  uint8_t max_rows;
  uint8_t point_count;
  int32_t center_mm10;
  int32_t points_mm10[BASP_POINTS_MAX];

  /* BASP核心入口：单步模式保留原来的回零收尾；SEQ中间轮只完成吸液并返回总流程。 */
  if (standalone && APP_IsWorkflowActive()) return -2;
  if (layout == NULL) return -4;
  if (rowmask == 0u) return -5;
  if (mode > 2u) return -6;
  if (point_time_s == 0u || point_time_s > 3600u) return -7;
  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) return -3;
  if (!wf_axis_is_healthy(RS485M_NODE_X, x) || !wf_axis_is_healthy(RS485M_NODE_Z, z)) return -1;

  layout_index = wf_layout_index_from_code(layout->code);
  if (layout_index < 0) return -4;
  max_rows = wf_layout_max_rows((uint8_t)layout_index);
  if (!wf_rowmask_to_list(rowmask, max_rows, rows, &count)) return -5;

  point_count = wf_basp_build_points(mode, wf_basp_first_center_mm10((uint8_t)layout_index), points_mm10);
  if (point_count == 0u) return -6;

  memset(&s_basp_plan, 0, sizeof(s_basp_plan));
  s_basp_plan.valid = 1u;
  strncpy(s_basp_plan.layout_code, layout->code, sizeof(s_basp_plan.layout_code) - 1u);
  s_basp_plan.rowmask = rowmask;
  s_basp_plan.mode = mode;
  s_basp_plan.point_time_s = point_time_s;
  s_basp_plan.row_count = count;
  s_basp_plan.point_count = point_count;
  s_basp_plan.z_safe_major10 = BASP_Z_SAFE_MAJOR10;
  s_basp_plan.z_shift_major10 = BASP_Z_SHIFT_MAJOR10;
  s_basp_plan.z_asp_major10 = BASP_Z_ASP_MAJOR10;

  for (i = 0u; i < count; ++i) {
    s_basp_plan.rows[i] = rows[i];
    center_mm10 = wf_basp_row_center_mm10((uint8_t)layout_index, rows[i]);
    point_count = wf_basp_build_points(mode, center_mm10, points_mm10);
    if (point_count == 0u) return -6;
    for (j = 0u; j < point_count; ++j) {
      s_basp_plan.x_targets_mm10[i][j] = points_mm10[j];
    }
  }

  if (standalone) {
    wf_reset_all();
    APP_CancelAutoHome();
    s_wf.kind = WF_KIND_BATCH_ASPIRATE;
    s_wf.start_ms = HAL_GetTick();
  }
  basp_reset(b);
  b->active = 1u;
  b->final_home_enable = (final_home_enable != 0u) ? 1u : 0u;
  b->step = BASP_STEP_PREP;
  b->step_enter_ms = HAL_GetTick();
  b->next_cmd_retry_ms = HAL_GetTick();
  b->next_poll_ms = HAL_GetTick();

  return 0;
}

int APP_RequestBatchAspirate(const char *layout_code, uint16_t rowmask, uint8_t mode, uint16_t point_time_s)
{
  return wf_start_batch_aspirate_core(layout_code, rowmask, mode, point_time_s, 1u, 1u);
}

static int wf_start_batch_fill_core(const char *layout_code, uint16_t rowmask, uint16_t ul_per_hole, uint8_t liquid_id, uint8_t standalone)
{
  const plate_layout_t *layout = wf_find_layout(layout_code);
  batch_fill_flow_t *b = &s_wf.bfill;
  uint8_t rows[12];
  uint8_t count = 0u;
  uint8_t i;
  uint16_t z_major10 = 0u;
  uint16_t fill_time_t10 = 0u;
  uint8_t pump_pct = 0u;
  uint8_t overflow_mode = 0u;
  uint16_t actual_ul_per_hole = 0u;
  uint16_t tmp_z_major10 = 0u;
  uint8_t tmp_pump_pct = 0u;
  uint16_t tmp_fill_time_t10 = 0u;
  uint8_t tmp_overflow_mode = 0u;
  int layout_index;
  uint8_t max_rows;

  if (standalone && APP_IsWorkflowActive()) return -2;
  if (layout == NULL) return -4;
  if (rowmask == 0u) return -5;
  if (ul_per_hole == 0u || ul_per_hole > 5000u) return -7;
  if (liquid_id > 2u) return -6;
  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) return -3;
  if (!wf_axis_is_healthy(RS485M_NODE_X, RS485M_GetNode(RS485M_NODE_X)) ||
      !wf_axis_is_healthy(RS485M_NODE_Z, RS485M_GetNode(RS485M_NODE_Z))) return -1;
  layout_index = wf_layout_index_from_code(layout->code);
  if (layout_index < 0) return -4;
  if (!wf_bfill_volume_supported((uint8_t)layout_index, ul_per_hole)) return -7;
  max_rows = wf_layout_max_rows((uint8_t)layout_index);
  if (!wf_rowmask_to_list(rowmask, max_rows, rows, &count)) return -5;

  /*
   * V13 BFILL：Z高度按用户设置的加液量查表；泵占空比/正式计时时间按 2 倍液量查表。
   * 实际流程为：X到行 -> Z直接到目标加液高度 -> 开阀开泵 -> 正式计时。
   */
  if (!wf_bfill_lookup_table((uint8_t)layout_index, ul_per_hole, &z_major10, &tmp_pump_pct, &tmp_fill_time_t10, &tmp_overflow_mode)) return -7;
  actual_ul_per_hole = (ul_per_hole > (uint16_t)(65535u / BFILL_ACTUAL_UL_MULT)) ?
                       65535u : (uint16_t)(ul_per_hole * BFILL_ACTUAL_UL_MULT);
  if (!wf_bfill_lookup_table((uint8_t)layout_index, actual_ul_per_hole, &tmp_z_major10, &pump_pct, &fill_time_t10, &overflow_mode)) return -7;

  memset(&s_bfill_plan, 0, sizeof(s_bfill_plan));
  s_bfill_plan.valid = 1u;
  strncpy(s_bfill_plan.layout_code, layout->code, sizeof(s_bfill_plan.layout_code) - 1u);
  s_bfill_plan.rowmask = rowmask;
  s_bfill_plan.ul_per_hole = ul_per_hole;
  s_bfill_plan.liquid_id = liquid_id;
  s_bfill_plan.row_count = count;
  s_bfill_plan.z_target_major10 = z_major10;
  s_bfill_plan.pump_pct = pump_pct;
  s_bfill_plan.fill_time_t10 = fill_time_t10;
  s_bfill_plan.overflow_mode = overflow_mode;
  for (i = 0u; i < count; ++i) {
    s_bfill_plan.rows[i] = rows[i];
    /* BFILL 始终生成绝对 XPM 目标，不受 DR 结束位置影响。
       内部用 mm10 保存；当前串口轴命令已恢复为 mm 口径，
       因此默认 5850(mm10) 对应手动命令 XPM585。 */
    s_bfill_plan.x_targets_mm10[i] = layout->cfg.x_start_mm10 + ((int32_t)rows[i] * (int32_t)BFILL_ROW_STEP_MM10);
  }

  if (standalone) {
    wf_reset_all();
    APP_CancelAutoHome();
    s_wf.kind = WF_KIND_BATCH_FILL;
    s_wf.start_ms = HAL_GetTick();
  }
  bfill_reset(b);
  b->active = 1u;
  b->step = BFILL_STEP_PREP;
  b->step_enter_ms = HAL_GetTick();
  return 0;
}

int APP_RequestBatchFill(const char *layout_code, uint16_t rowmask, uint16_t ul_per_hole, uint8_t liquid_id)
{
  return wf_start_batch_fill_core(layout_code, rowmask, ul_per_hole, liquid_id, 1u);
}


static const char* wf_shake_start_error_reason(int rc)
{
  switch (rc) {
    case WF_SHAKE_START_ERR_ACTIVE:  return "SK_ACTIVE";
    case WF_SHAKE_START_ERR_LEVEL:   return "SK_LEVEL";
    case WF_SHAKE_START_ERR_CFG:     return "SK_CFG";
    case WF_SHAKE_START_ERR_X_READY: return "SK_X_NOT_READY";
    case WF_SHAKE_START_ERR_Z_READY: return "SK_Z_NOT_READY";
    case WF_SHAKE_START_ERR_AMP:     return "SK_AMP0";
    default:                         return "SEQSHAKE";
  }
}

static int wf_start_shake_core(uint8_t level, uint8_t standalone)
{
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  shake_flow_t *s = &s_wf.shake;
  const app_shake_cfg_t *cfg;
  int32_t delta_machine;
  char stage[32];

  if (standalone && APP_IsWorkflowActive()) return WF_SHAKE_START_ERR_ACTIVE;
  if (level > 2u) return WF_SHAKE_START_ERR_LEVEL;
  cfg = &s_shake_level_cfg[level];
  if (!wf_shake_cfg_valid(cfg)) return WF_SHAKE_START_ERR_CFG;
  if (!wf_axis_is_healthy(RS485M_NODE_X, x)) return WF_SHAKE_START_ERR_X_READY;
  if (!wf_axis_is_healthy(RS485M_NODE_Z, z)) return WF_SHAKE_START_ERR_Z_READY;
  delta_machine = wf_axis_mm10_to_machine_delta(RS485M_NODE_X, x, (int32_t)cfg->amp_mm10);
  if (delta_machine < 0) delta_machine = -delta_machine;
  if (delta_machine == 0) return WF_SHAKE_START_ERR_AMP;

  if (standalone) {
    wf_reset_all();
    APP_CancelAutoHome();
    s_wf.kind = WF_KIND_SHAKE;
    s_wf.start_ms = HAL_GetTick();
  }
  memset(s, 0, sizeof(*s));
  s->active = 1u;
  s->level = level;
  s->cfg = *cfg;
  s->center_machine = wf_axis_mm10_to_machine_abs(RS485M_NODE_X, x, (int32_t)SHAKE_CENTER_X_MM10);
  s->z_safe_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, SHAKE_Z_SAFE_MAJOR10);
  s->step = wf_z_in_safe_major10_window(z, SHAKE_Z_SAFE_MAJOR10) ? SHAKE_STEP_X_CENTER_SEND : SHAKE_STEP_Z_SAFE_SEND;
  s->next_cmd_retry_ms = HAL_GetTick();
  s->next_poll_ms = HAL_GetTick();
  snprintf(stage, sizeof(stage), "START L=%u", (unsigned)level);
  wf_emit_event("SK", stage);
  return 0;
}

int APP_RequestShake(uint8_t level)
{
  return wf_start_shake_core(level, 1u);
}


static int wf_start_soak_core(uint16_t soak_time_t10, uint8_t standalone)
{
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  soak_flow_t *s = &s_wf.soak;
  char stage[32];

  if (standalone && APP_IsWorkflowActive()) return -2;
  if (soak_time_t10 == 0u) return -1;
  if (!wf_axis_can_accept_home(x) || !wf_axis_can_accept_home(z)) return -1;

  if (standalone) {
    wf_reset_all();
    APP_CancelAutoHome();
    s_wf.kind = WF_KIND_SOAK;
    s_wf.start_ms = HAL_GetTick();
  }
  memset(s, 0, sizeof(*s));
  s->active = 1u;
  s->soak_time_t10 = soak_time_t10;
  s->step = SOAK_STEP_HOME_SEND;
  s->next_cmd_retry_ms = HAL_GetTick();
  s->next_z_home_retry_ms = HAL_GetTick();
  s->next_poll_ms = HAL_GetTick();
  s->next_z_poll_ms = HAL_GetTick();
  snprintf(stage, sizeof(stage), "START T%u.%u",
           (unsigned)(soak_time_t10 / 10u),
           (unsigned)(soak_time_t10 % 10u));
  wf_emit_event("SO", stage);
  return 0;
}

int APP_RequestSoak(uint16_t soak_time_t10)
{
  return wf_start_soak_core(soak_time_t10, 1u);
}


uint8_t APP_IsSoakActive(void)
{
  return (s_wf.kind == WF_KIND_SOAK && s_wf.soak.active) ? 1u : 0u;
}

static int wf_start_drain_core(uint8_t standalone)
{
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  drain_flow_t *d = &s_wf.drain;

  if (standalone && APP_IsWorkflowActive()) return -2;
  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) return -3;
  if (!wf_axis_is_healthy(RS485M_NODE_X, x) || !wf_axis_is_healthy(RS485M_NODE_Z, z)) return -1;
  if (!wf_drain_cfg_valid(&s_drain_cfg)) return -1;

  if (standalone) {
    wf_reset_all();
    APP_CancelAutoHome();
    s_wf.kind = WF_KIND_DRAIN;
    s_wf.start_ms = HAL_GetTick();
  }
  memset(d, 0, sizeof(*d));
  d->active = 1u;
  d->step = DRAIN_STEP_X_SEND;
  d->valves_closed = 1u;
  d->x_target_machine = wf_axis_mm10_to_machine_abs(RS485M_NODE_X, x, s_drain_cfg.x_target_mm10);
  d->z_target_machine = wf_axis_mm10_to_machine_abs(RS485M_NODE_Z, z, s_drain_cfg.z_work_mm10);
  d->z_return_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, DRAIN_Z_RETURN_MAJOR10);
  d->next_cmd_retry_ms = HAL_GetTick();
  d->next_poll_ms = HAL_GetTick();
  wf_emit_event("DR", "START");
  return 0;
}

int APP_RequestDrain(void)
{
  return wf_start_drain_core(1u);
}


int APP_RequestRowWash(void)
{
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  if (APP_IsWorkflowActive()) return -2;
  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) return -3;
  if (!wf_axis_is_healthy(RS485M_NODE_Z, z)) return -1;

  wf_reset_all();
  APP_CancelAutoHome();
  s_wf.kind = WF_KIND_ROW_WASH;
  s_wf.start_ms = HAL_GetTick();
  return row_start(&s_wf.row, 1u);
}

int APP_RequestPlateWash(const char *layout_code, uint8_t rows, uint8_t loops)
{
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  const plate_layout_t *layout = wf_find_layout(layout_code);
  plate_wash_flow_t *p = &s_wf.plate;
  char stage[48];
  int layout_index;
  uint8_t max_rows;

  if (APP_IsWorkflowActive()) return -2;
  if (layout == NULL) return -4;
  layout_index = wf_layout_index_from_code(layout->code);
  if (layout_index < 0) return -4;
  max_rows = wf_layout_max_rows((uint8_t)layout_index);
  if (rows == 0u || rows > max_rows || rows > PLATE_ROWS_MAX || loops == 0u || loops > PLATE_LOOPS_MAX) return -5;
  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) return -3;
  if (!wf_axis_is_healthy(RS485M_NODE_X, x) || !wf_axis_is_healthy(RS485M_NODE_Z, z)) return -1;

  wf_reset_all();
  APP_CancelAutoHome();
  s_wf.kind = WF_KIND_PLATE_WASH;
  s_wf.start_ms = HAL_GetTick();
  memset(p, 0, sizeof(*p));
  p->active = 1u;
  p->step = PW_STEP_X_START_SEND;
  strncpy(p->layout_code, layout->code, sizeof(p->layout_code) - 1u);
  p->rows = rows;
  p->loops = loops;
  p->row_index = 0u;
  p->loop_index = 0u;
  p->x_start_machine = wf_axis_mm10_to_machine_abs(RS485M_NODE_X, x, layout->cfg.x_start_mm10);
  p->x_target_machine = p->x_start_machine;
  p->next_cmd_retry_ms = HAL_GetTick();
  p->next_poll_ms = HAL_GetTick();
  snprintf(stage, sizeof(stage), "START %s ROWS=%u LOOPS=%u", layout->code, (unsigned)rows, (unsigned)loops);
  wf_emit_event("PW", stage);
  return 0;
}

static void shake_task(void)
{
  shake_flow_t *s = &s_wf.shake;
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  uint32_t now = HAL_GetTick();
  int32_t amp_machine;
  uint32_t duration_ms;
  int rc;
  char stage[48];

  if (!s->active) return;
  wf_defer_polls();

  if (x != NULL && x->status.fault != RS485M_FAULT_NONE) { wf_abort_current("XFAULT"); return; }
  if (z != NULL && z->status.fault != RS485M_FAULT_NONE) { wf_abort_current("ZFAULT"); return; }

  amp_machine = wf_axis_mm10_to_machine_delta(RS485M_NODE_X, x, (int32_t)s->cfg.amp_mm10);
  if (amp_machine < 0) amp_machine = -amp_machine;
  if (amp_machine == 0) { wf_abort_current("AMP0"); return; }
  duration_ms = (uint32_t)s->cfg.shake_time_t10 * 100u;
  if (duration_ms == 0u) { wf_abort_current("TIME0"); return; }

  switch (s->step) {
    case SHAKE_STEP_Z_SAFE_SEND:
      if ((int32_t)(now - s->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, s->z_safe_machine);
        s->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          s->deadline_ms = now + SHAKE_Z_TIMEOUT_MS;
          s->next_poll_ms = now;
          s->step_enter_ms = now;
          s->step = SHAKE_STEP_Z_SAFE_WAIT;
          wf_emit_event("SK", "ZP3.0");
        }
      }
      break;

    case SHAKE_STEP_Z_SAFE_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, s->z_safe_machine, now, s->step_enter_ms, SHAKE_Z_TIMEOUT_MS)) { wf_abort_current("ZTIMEOUT"); return; }
      if (wf_link_problem(z, now, s->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &s->next_poll_ms);
      if (wf_z_in_safe_major10_window(z, SHAKE_Z_SAFE_MAJOR10) && wf_axis_motion_stopped(z)) {
        s->next_cmd_retry_ms = now;
        s->step = SHAKE_STEP_X_CENTER_SEND;
      }
      break;

    case SHAKE_STEP_X_CENTER_SEND:
      if ((int32_t)(now - s->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_X, s->center_machine);
        s->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          s->x_center_req_id = RS485M_GetLastSubmitReqId();
          s->x_center_ack_lost = 0u;
          s->deadline_ms = now + SHAKE_REQ_TIMEOUT_MS;
          s->next_poll_ms = now;
          s->step_enter_ms = now;
          s->step = SHAKE_STEP_X_CENTER_ACK_WAIT;
          wf_emit_event("SK", "XPM585.0");
        }
      }
      break;

    case SHAKE_STEP_X_CENTER_ACK_WAIT: {
      rs485m_req_info_t req;
      if (RS485M_GetReqInfo(s->x_center_req_id, &req) == 0) {
        if (req.state == RS485M_REQ_STATE_PENDING) {
          if ((int32_t)(now - s->deadline_ms) < 0) break;
          /* XPM585 的 ACK 丢失时，不立即失败。MOVE_ABS 可能已经被从板接收，
           * 转入状态查询等待 X 实际到达振板中心。 */
          s->x_center_ack_lost = 1u;
          s->deadline_ms = now + SHAKE_X_TIMEOUT_MS;
          s->next_poll_ms = now;
          s->step_enter_ms = now;
          s->step = SHAKE_STEP_X_CENTER_WAIT;
          wf_emit_event("SK", "XCENTER_ACKTO_POLL");
          break;
        }
        if (req.state == RS485M_REQ_STATE_DONE) {
          if (req.result == RS485M_RES_OK) {
            s->deadline_ms = now + SHAKE_X_TIMEOUT_MS;
            s->next_poll_ms = now;
            s->step_enter_ms = now;
            s->step = SHAKE_STEP_X_CENTER_WAIT;
            wf_emit_event("SK", "XCENTER_ACK_OK");
            break;
          }
          if (req.result == RS485M_RES_BUSY) {
            /* XPM585 返回 BUSY 时，通常是上一条 XH/MOVE 刚结束或本次移动已经在执行。
             * 不要连续硬重发并误中止，先转状态查询：
             *   - 如果 X 已经在去 XPM585 或最终到位，继续流程；
             *   - 如果 X 真正空闲但仍未到目标，再重新发送一次 XPM585。 */
            s->x_center_ack_lost = 1u;
            s->deadline_ms = now + SHAKE_X_CENTER_BUSY_TIMEOUT_MS;
            s->next_poll_ms = now;
            s->step_enter_ms = now;
            s->step = SHAKE_STEP_X_CENTER_BUSY_WAIT;
            wf_emit_event("SK", "XCENTER_BUSY_POLL");
            break;
          }
          wf_abort_current("SK_X_CENTER_ACK");
          return;
        }
        if (req.state == RS485M_REQ_STATE_TIMEOUT) {
          s->x_center_ack_lost = 1u;
          s->deadline_ms = now + SHAKE_X_TIMEOUT_MS;
          s->next_poll_ms = now;
          s->step_enter_ms = now;
          s->step = SHAKE_STEP_X_CENTER_WAIT;
          wf_emit_event("SK", "XCENTER_ACKTO_POLL");
          break;
        }
        if (req.state == RS485M_REQ_STATE_UART_ERROR) {
          if (s->x_center_retry_count < SHAKE_X_CENTER_MAX_RETRY) {
            s->x_center_retry_count++;
            s->x_center_req_id = 0u;
            s->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
            s->step = SHAKE_STEP_X_CENTER_SEND;
            snprintf(stage, sizeof(stage), "XCENTER_UART RETRY %u/%u",
                     (unsigned)s->x_center_retry_count,
                     (unsigned)SHAKE_X_CENTER_MAX_RETRY);
            wf_emit_event("SK", stage);
            break;
          }
          wf_abort_current("SK_X_CENTER_UART");
          return;
        }
      }
      if ((int32_t)(now - s->deadline_ms) >= 0) {
        s->x_center_ack_lost = 1u;
        s->deadline_ms = now + SHAKE_X_TIMEOUT_MS;
        s->next_poll_ms = now;
        s->step_enter_ms = now;
        s->step = SHAKE_STEP_X_CENTER_WAIT;
        wf_emit_event("SK", "XCENTER_ACKTO_POLL");
      }
      break;
    }

    case SHAKE_STEP_X_CENTER_BUSY_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_X, x, s->center_machine, now, s->step_enter_ms, SHAKE_X_CENTER_BUSY_TIMEOUT_MS)) {
        if (x != NULL) {
          snprintf(stage, sizeof(stage), "XCENTER_BUSY_WAIT CUR=%ld TGT=%ld",
                   (long)x->status.position_steps,
                   (long)s->center_machine);
          wf_emit_event("SK", stage);
        }
        wf_abort_current("SK_X_CENTER_BUSY_TIMEOUT");
        return;
      }
      if (wf_link_problem(x, now, s->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &s->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_X, x, s->center_machine)) {
        wf_emit_event("SK", "XCENTER_BUSY_DONE");
        s->next_cmd_retry_ms = now;
        s->step = SHAKE_STEP_RUN_SEND;
        break;
      }
      /* 如果 X 已经真正空闲但并未到 XPM585，说明之前的 MOVE_ABS 确实没有生效；
       * 此时再重发，而不是在 BUSY 响应后立刻连续重发。 */
      if (wf_axis_ready_for_motion_cmd(RS485M_NODE_X, x) &&
          (uint32_t)(now - s->step_enter_ms) >= WF_MOVE_CMD_RETRY_MS) {
        s->x_center_req_id = 0u;
        s->next_cmd_retry_ms = now;
        s->step = SHAKE_STEP_X_CENTER_SEND;
        wf_emit_event("SK", "XCENTER_BUSY_READY_RETRY");
      }
      break;

    case SHAKE_STEP_X_CENTER_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_X, x, s->center_machine, now, s->step_enter_ms, SHAKE_X_TIMEOUT_MS)) {
        if (x != NULL) {
          snprintf(stage, sizeof(stage), "XWAIT CUR=%ld TGT=%ld",
                   (long)x->status.position_steps,
                   (long)s->center_machine);
          wf_emit_event("SK", stage);
        }
        wf_abort_current("SK_X_CENTER_TIMEOUT");
        return;
      }
      if (wf_link_problem(x, now, s->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &s->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_X, x, s->center_machine)) {
        if (s->x_center_ack_lost) wf_emit_event("SK", "XCENTER_ACK_LOST_DONE");
        s->next_cmd_retry_ms = now;
        s->step = SHAKE_STEP_RUN_SEND;
      }
      break;

    case SHAKE_STEP_RUN_SEND:
      if ((int32_t)(now - s->next_cmd_retry_ms) >= 0) {
        if (RS485M_IsBusy()) break;
        wf_defer_polls();
        rc = RS485M_Shake(RS485M_NODE_X, (uint32_t)amp_machine, s->cfg.speed_hz, duration_ms);
        s->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          wf_motion_watch_start(RS485M_NODE_X, RS485M_CMD_SHAKE, s->center_machine, now);
          s->req_id = RS485M_GetLastSubmitReqId();
          s->run_start_ms = now;
          s->ack_lost = 0u;
          s->motion_seen = 0u;
          s->deadline_ms = now + SHAKE_REQ_TIMEOUT_MS;
          s->step = SHAKE_STEP_RUN_ACK_WAIT;
          snprintf(stage, sizeof(stage), "RUN A=%u.%u V=%lu T=%u.%u",
                   (unsigned)(s->cfg.amp_mm10 / 10u),
                   (unsigned)(s->cfg.amp_mm10 % 10u),
                   (unsigned long)s->cfg.speed_hz,
                   (unsigned)(s->cfg.shake_time_t10 / 10u),
                   (unsigned)(s->cfg.shake_time_t10 % 10u));
          wf_emit_event("SK", stage);
        }
      }
      break;

    case SHAKE_STEP_RUN_ACK_WAIT: {
      rs485m_req_info_t req;
      if (RS485M_GetReqInfo(s->req_id, &req) == 0) {
        if (req.state == RS485M_REQ_STATE_PENDING) {
          if ((int32_t)(now - s->deadline_ms) < 0) break;
          /* SHAKE 与 MOVE_ABS 类似：ACK 超时可能只是响应包丢失，
           * 从板实际上已经收到并开始振板。此时不能直接中止 SEQ，
           * 转入状态观察，等待振板时长结束后再判断 X 是否停回中心。 */
          s->ack_lost = 1u;
          s->deadline_ms = s->run_start_ms + duration_ms + 2500u;
          s->step_enter_ms = now;
          s->next_poll_ms = now;
          s->step = SHAKE_STEP_RUN_WAIT;
          wf_emit_event("SK", "XSHK_ACKTO_OBS");
          break;
        }
        if (req.state == RS485M_REQ_STATE_DONE) {
          if (req.result != RS485M_RES_OK) { wf_abort_current("XSHKACK"); return; }
          s->ack_lost = 0u;
          s->deadline_ms = s->run_start_ms + duration_ms + 2500u;
          s->step_enter_ms = now;
          s->next_poll_ms = now;
          s->step = SHAKE_STEP_RUN_WAIT;
          break;
        }
        if (req.state == RS485M_REQ_STATE_TIMEOUT) {
          s->ack_lost = 1u;
          s->deadline_ms = s->run_start_ms + duration_ms + 2500u;
          s->step_enter_ms = now;
          s->next_poll_ms = now;
          s->step = SHAKE_STEP_RUN_WAIT;
          wf_emit_event("SK", "XSHK_ACKTO_OBS");
          break;
        }
        if (req.state == RS485M_REQ_STATE_UART_ERROR) { wf_abort_current("XSHK_UART"); return; }
      }
      if ((int32_t)(now - s->deadline_ms) >= 0) {
        s->ack_lost = 1u;
        s->deadline_ms = s->run_start_ms + duration_ms + 2500u;
        s->step_enter_ms = now;
        s->next_poll_ms = now;
        s->step = SHAKE_STEP_RUN_WAIT;
        wf_emit_event("SK", "XSHK_ACKTO_OBS");
      }
      break;
    }

    case SHAKE_STEP_RUN_WAIT:
      if ((int32_t)(now - s->deadline_ms) >= 0) { wf_abort_current("XSHKTIMEOUT"); return; }
      if (wf_link_problem(x, now, s->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &s->next_poll_ms);
      if (x != NULL) {
        if (x->status.state == RS485M_STATE_SHAKE ||
            x->status.state == RS485M_STATE_MOVE ||
            x->status.current_freq_hz != 0u ||
            x->status.target_freq_hz != 0u ||
            x->status.move_remaining_steps != 0u ||
            !wf_axis_reached_target(RS485M_NODE_X, x, s->center_machine)) {
          if (s->motion_seen == 0u) {
            s->motion_seen = 1u;
            if (s->ack_lost) wf_emit_event("SK", "XSHK_MOTION_SEEN");
          }
        }
      }
      /* 不允许振板命令刚提交后因为缓存仍在中心而立即完成。
       * 至少等待配置的振板时长，再判断 X 是否已经停回中心。 */
      if ((uint32_t)(now - s->run_start_ms) < duration_ms) break;
      if (wf_axis_wait_done(RS485M_NODE_X, x, s->center_machine)) {
        if (s->ack_lost && s->motion_seen == 0u) {
          wf_emit_event("SK", "XSHK_ACK_LOST_DONE");
        }
        s->settle_deadline_ms = now + ((uint32_t)s->cfg.settle_time_t10 * 100u);
        s->step = SHAKE_STEP_SETTLE;
        wf_emit_event("SK", "CENTER XPM585.0");
      }
      break;

    case SHAKE_STEP_SETTLE:
      if ((int32_t)(now - s->settle_deadline_ms) >= 0) {
        s->step = SHAKE_STEP_DONE;
      }
      break;

    case SHAKE_STEP_DONE:
      s->active = 0u;
      wf_emit_event("SK", "DONE");
      wf_finish_or_sequence_continue();
      break;

    case SHAKE_STEP_IDLE:
    default:
      wf_reset_all();
      break;
  }
}

static void soak_task(void)
{
  soak_flow_t *s = &s_wf.soak;
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  uint32_t now = HAL_GetTick();
  uint8_t x_done;
  uint8_t z_done;
  int rc;
  char stage[32];

  if (!s->active) return;
  wf_defer_polls();

  if (x != NULL && x->status.fault != RS485M_FAULT_NONE) { wf_abort_current("XFAULT"); return; }
  if (z != NULL && z->status.fault != RS485M_FAULT_NONE) { wf_abort_current("ZFAULT"); return; }

  switch (s->step) {
    case SOAK_STEP_HOME_SEND:
      /* 浸泡开始先停进液泵、废液泵和全部电磁阀。
       * XH/ZH 不再只看“请求提交成功”，而是跟踪 req_id：
       * DONE+OK 才认为从板接受；BUSY/UART/ACK超时按重试或状态查询接管。 */
      wf_outputs_stop_and_report();
      s->deadline_ms = now + SOAK_HOME_TIMEOUT_MS;
      s->step_enter_ms = now;
      s->next_cmd_retry_ms = now;
      s->next_z_home_retry_ms = now;
      s->next_poll_ms = now;
      s->next_z_poll_ms = now;
      s->step = SOAK_STEP_HOME_WAIT;
      wf_emit_event("SO", "HOME_START");
      break;

    case SOAK_STEP_HOME_WAIT:
      x_done = wf_axis_home_done(RS485M_NODE_X, x);
      z_done = wf_axis_home_done(RS485M_NODE_Z, z);

      if ((int32_t)(now - s->deadline_ms) >= 0) {
        wf_abort_current(x_done ? "ZHTIMEOUT" : "XHTIMEOUT");
        return;
      }
      if (wf_link_problem(x, now, s->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      if (wf_link_problem(z, now, s->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }

      wf_status_poll(RS485M_NODE_X, now, &s->next_poll_ms);
      wf_status_poll(RS485M_NODE_Z, now, &s->next_z_poll_ms);

      /* 先判断 X/Z 是否已经回零并停止。
       * 如果 BFILL 等前序流程已经完成 XH/ZH，这里直接开始计时，
       * 不再重复发送 HOME。 */
      if (x_done && z_done) {
        s->x_home_sent = 1u;
        s->z_home_sent = 1u;
        s->x_home_accepted = 1u;
        s->z_home_accepted = 1u;
        s->deadline_ms = now + ((uint32_t)s->soak_time_t10 * 100u);
        s->step = SOAK_STEP_TIMER_WAIT;
        wf_emit_event("SO", "XH_ZH_ALREADY_DONE");
        snprintf(stage, sizeof(stage), "T%u.%u",
                 (unsigned)(s->soak_time_t10 / 10u),
                 (unsigned)(s->soak_time_t10 % 10u));
        wf_emit_event("SO", stage);
        break;
      }

      if (!x_done) {
      rc = wf_home_cmd_task(RS485M_NODE_X, x,
                            &s->x_home_sent,
                            &s->x_home_accepted,
                            &s->x_home_req_id,
                            &s->x_home_retry_count,
                            &s->next_cmd_retry_ms,
                            now,
                            "SO",
                            "XH");
      if (rc < 0) { wf_abort_current("XHACK"); return; }
      } else {
        s->x_home_sent = 1u;
        s->x_home_accepted = 1u;
      }

      if (!z_done) {
      rc = wf_home_cmd_task(RS485M_NODE_Z, z,
                            &s->z_home_sent,
                            &s->z_home_accepted,
                            &s->z_home_req_id,
                            &s->z_home_retry_count,
                            &s->next_z_home_retry_ms,
                            now,
                            "SO",
                            "ZH");
      if (rc < 0) { wf_abort_current("ZHACK"); return; }
      } else {
        s->z_home_sent = 1u;
        s->z_home_accepted = 1u;
      }

      x_done = wf_axis_home_done(RS485M_NODE_X, x);
      z_done = wf_axis_home_done(RS485M_NODE_Z, z);
      if (x_done && z_done) {
        s->deadline_ms = now + ((uint32_t)s->soak_time_t10 * 100u);
        s->step = SOAK_STEP_TIMER_WAIT;
        wf_emit_event("SO", "XH_ZH_DONE");
        snprintf(stage, sizeof(stage), "T%u.%u",
                 (unsigned)(s->soak_time_t10 / 10u),
                 (unsigned)(s->soak_time_t10 % 10u));
        wf_emit_event("SO", stage);
      }
      break;

    case SOAK_STEP_TIMER_WAIT:
      /* 浸泡倒计时期间继续刷新 X/Z 状态缓存。
       * 前序 HOME 已完成后，缓存里的 state 可能还短暂停留在 HOMING/MOVE；
       * 若不刷新，SOAK 结束后 SK 启动可能误判轴未就绪。 */
      wf_status_poll(RS485M_NODE_X, now, &s->next_poll_ms);
      wf_status_poll(RS485M_NODE_Z, now, &s->next_z_poll_ms);
      if ((int32_t)(now - s->deadline_ms) >= 0) {
        s->step = SOAK_STEP_DONE;
      }
      break;

    case SOAK_STEP_DONE:
      s->active = 0u;
      wf_emit_event("SO", "DONE");
      wf_finish_or_sequence_continue();
      break;

    case SOAK_STEP_IDLE:
    default:
      wf_reset_all();
      break;
  }
}

static void drain_task(void)
{
  drain_flow_t *d = &s_wf.drain;
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  uint32_t now = HAL_GetTick();
  int rc;

  if (!d->active) return;

  wf_defer_polls();

  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) { wf_abort_current("FULL"); return; }
  if (x != NULL && x->status.fault != RS485M_FAULT_NONE) { wf_abort_current("XFAULT"); return; }
  if (z != NULL && z->status.fault != RS485M_FAULT_NONE) { wf_abort_current("ZFAULT"); return; }

  switch (d->step) {
    case DRAIN_STEP_X_SEND:
      if ((int32_t)(now - d->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_X, d->x_target_machine);
        d->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          d->deadline_ms = now + DRAIN_X_TIMEOUT_MS;
          d->next_poll_ms = now;
          d->step_enter_ms = now;
          d->step = DRAIN_STEP_X_WAIT;
          wf_emit_event("DR", "XPOS");
        }
      }
      break;

    case DRAIN_STEP_X_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_X, x, d->x_target_machine, now, d->step_enter_ms, DRAIN_X_TIMEOUT_MS)) { wf_abort_current("XTIMEOUT"); return; }
      if (wf_link_problem(x, now, d->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &d->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_X, x, d->x_target_machine)) {
        d->next_cmd_retry_ms = now;
        d->step = DRAIN_STEP_Z_AND_WASTE_START;
      }
      break;

    case DRAIN_STEP_Z_AND_WASTE_START:
      if ((int32_t)(now - d->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, d->z_target_machine);
        d->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          wf_set_pump_percent_and_report(PUMP_M2_WASTE, s_drain_cfg.waste_pct);
          {
            char stage[16];
            snprintf(stage, sizeof(stage), "W%u", (unsigned)s_drain_cfg.waste_pct);
            wf_emit_event("DR", stage);
          }
          d->deadline_ms = now + DRAIN_Z_TIMEOUT_MS;
          d->next_poll_ms = now;
          d->step_enter_ms = now;
          d->next_action_ms = now + DRAIN_VALVE_DELAY_MS;
          d->step = DRAIN_STEP_WAIT_VALVE_DELAY;
          wf_emit_event("DR", "ZWORK");
        }
      }
      break;

    case DRAIN_STEP_WAIT_VALVE_DELAY:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, d->z_target_machine, now, d->step_enter_ms, DRAIN_Z_TIMEOUT_MS)) { wf_abort_current("ZTIMEOUT"); return; }
      if (wf_link_problem(z, now, d->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &d->next_poll_ms);
      if ((int32_t)(now - d->next_action_ms) >= 0) {
        wf_valve_set_and_report(s_drain_cfg.valve_index, 1u);
        d->valves_closed = 0u;
        wf_emit_event("DR", "VALVE-ON");
        wf_set_pump_percent_and_report(PUMP_M1_FEED, s_drain_cfg.feed_pct);
        d->next_action_ms = now + ((uint32_t)s_drain_cfg.feed_time_t10 * 100u);
        d->step = DRAIN_STEP_RUN_FEED;
        wf_emit_event("DR", "P-ON");
      }
      break;

    case DRAIN_STEP_RUN_FEED:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, d->z_target_machine, now, d->step_enter_ms, DRAIN_Z_TIMEOUT_MS)) { wf_abort_current("ZTIMEOUT"); return; }
      if (wf_link_problem(z, now, d->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &d->next_poll_ms);
      if ((int32_t)(now - d->next_action_ms) >= 0) {
        wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
        wf_emit_event("DR", "P0");
        if (!d->valves_closed) {
          wf_valve_set_and_report(s_drain_cfg.valve_index, 0u);
          d->valves_closed = 1u;
          wf_emit_event("DR", "VALVE-OFF");
        }
        d->next_action_ms = now + DRAIN_Z_RETURN_DELAY_MS;
        d->step = DRAIN_STEP_WAIT_Z_RETURN_DELAY;
      }
      break;

    case DRAIN_STEP_WAIT_Z_RETURN_DELAY:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, d->z_target_machine, now, d->step_enter_ms, DRAIN_Z_TIMEOUT_MS)) { wf_abort_current("ZTIMEOUT"); return; }
      if (wf_link_problem(z, now, d->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &d->next_poll_ms);
      if ((int32_t)(now - d->next_action_ms) >= 0) {
        d->next_cmd_retry_ms = now;
        d->step = DRAIN_STEP_Z_RETURN_SEND;
      }
      break;

    case DRAIN_STEP_Z_RETURN_SEND:
      if ((int32_t)(now - d->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, d->z_return_machine);
        d->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          d->deadline_ms = now + DRAIN_Z_RETURN_TIMEOUT_MS;
          d->next_poll_ms = now;
          d->step_enter_ms = now;
          d->step = DRAIN_STEP_Z_RETURN_WAIT;
          wf_emit_event("DR", "ZP3");
        }
      }
      break;

    case DRAIN_STEP_Z_RETURN_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, d->z_return_machine, now, d->step_enter_ms, DRAIN_Z_RETURN_TIMEOUT_MS)) { wf_abort_current("ZRETTIMEOUT"); return; }
      if (wf_link_problem(z, now, d->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &d->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_Z, z, d->z_return_machine)) {
        wf_set_pump_percent_and_report(PUMP_M2_WASTE, 0u);
        wf_emit_event("DR", "W0");
        d->step = DRAIN_STEP_DONE;
      }
      break;

    case DRAIN_STEP_DONE:
      d->active = 0u;
      wf_emit_event("DR", "DONE");
      wf_finish_or_sequence_continue();
      break;

    case DRAIN_STEP_IDLE:
    default:
      wf_reset_all();
      break;
  }
}

static void plate_log_row_event(const char *verb, const plate_wash_flow_t *p, int16_t move_mm10)
{
  char stage[64];
  if (verb == NULL || p == NULL) return;
  if (move_mm10 >= 0) {
    snprintf(stage, sizeof(stage), "LOOP=%u ROW=%u %s XMM%u",
             (unsigned)(p->loop_index + 1u),
             (unsigned)(p->row_index + 1u),
             verb,
             (unsigned)((uint16_t)move_mm10));
  } else {
    snprintf(stage, sizeof(stage), "LOOP=%u ROW=%u %s",
             (unsigned)(p->loop_index + 1u),
             (unsigned)(p->row_index + 1u),
             verb);
  }
  wf_emit_event("PW", stage);
}

static void plate_task(void)
{
  plate_wash_flow_t *p = &s_wf.plate;
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const plate_layout_t *layout = wf_find_layout(p->layout_code);
  uint32_t now = HAL_GetTick();
  int rc;
  uint16_t delta_mm10;
  int32_t delta_machine;

  if (!p->active) return;
  if (layout == NULL) { wf_abort_current("LAYOUT"); return; }

  wf_defer_polls();
  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) { wf_abort_current("FULL"); return; }
  if (x != NULL && x->status.fault != RS485M_FAULT_NONE) { wf_abort_current("XFAULT"); return; }

  switch (p->step) {
    case PW_STEP_X_START_SEND:
      if ((int32_t)(now - p->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_X, p->x_target_machine);
        p->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          p->deadline_ms = now + PLATE_X_TIMEOUT_MS;
          p->next_poll_ms = now;
          p->step_enter_ms = now;
          p->step = PW_STEP_X_START_WAIT;
          plate_log_row_event("XSTART", p, -1);
        }
      }
      break;

    case PW_STEP_X_START_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_X, x, p->x_target_machine, now, p->step_enter_ms, PLATE_X_TIMEOUT_MS)) { wf_abort_current("XTIMEOUT"); return; }
      if (wf_link_problem(x, now, p->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &p->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_X, x, p->x_target_machine)) {
        p->step = PW_STEP_ROW_START;
      }
      break;

    case PW_STEP_ROW_START:
      plate_log_row_event("ROW", p, -1);
      if (row_start(&s_wf.row, 0u) != 0) { wf_abort_current("ROWSTART"); return; }
      p->step = PW_STEP_ROW_RUN;
      break;

    case PW_STEP_ROW_RUN:
      rc = row_task(&s_wf.row);
      if (rc == 2u) return; /* row_task 已经中止整个流程 */
      if (rc == 1u) {
        if ((uint8_t)(p->row_index + 1u) >= p->rows) {
          if ((uint8_t)(p->loop_index + 1u) >= p->loops) {
            p->step = PW_STEP_DONE;
          } else {
            p->loop_index++;
            p->row_index = 0u;
            p->x_target_machine = p->x_start_machine;
            p->next_cmd_retry_ms = now;
            p->step = PW_STEP_X_START_SEND;
            plate_log_row_event("NEXT-LOOP", p, -1);
          }
        } else {
          delta_mm10 = ((p->row_index & 0x01u) == 0u) ? layout->cfg.step_even_mm10 : layout->cfg.step_odd_mm10;
          delta_machine = wf_axis_mm10_to_machine_delta(RS485M_NODE_X, x, (int32_t)delta_mm10);
          p->x_target_machine += delta_machine;
          p->next_cmd_retry_ms = now;
          p->step = PW_STEP_X_NEXT_SEND;
          plate_log_row_event("XSTEP", p, (int16_t)delta_mm10);
        }
      }
      break;

    case PW_STEP_X_NEXT_SEND:
      if ((int32_t)(now - p->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_X, p->x_target_machine);
        p->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          p->deadline_ms = now + PLATE_X_TIMEOUT_MS;
          p->next_poll_ms = now;
          p->step_enter_ms = now;
          p->step = PW_STEP_X_NEXT_WAIT;
        }
      }
      break;

    case PW_STEP_X_NEXT_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_X, x, p->x_target_machine, now, p->step_enter_ms, PLATE_X_TIMEOUT_MS)) { wf_abort_current("XTIMEOUT"); return; }
      if (wf_link_problem(x, now, p->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &p->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_X, x, p->x_target_machine)) {
        p->row_index++;
        p->step = PW_STEP_ROW_START;
      }
      break;

    case PW_STEP_DONE:
      wf_emit_event("PW", "DONE");
      wf_reset_all();
      break;

    case PW_STEP_IDLE:
    default:
      wf_reset_all();
      break;
  }
}

static void bfill_task(void)
{
  batch_fill_flow_t *b = &s_wf.bfill;
  const app_batch_fill_plan_t *plan = APP_GetBatchFillPlan();
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  uint32_t now = HAL_GetTick();
  uint32_t fill_ms;
  int rc;
  rs485m_req_info_t req;
  char stage[64];

  if (!b->active || plan == NULL) {
    wf_reset_all();
    return;
  }

  wf_defer_polls();

  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) { wf_abort_current("FULL"); return; }
  if (x != NULL && x->status.fault != RS485M_FAULT_NONE) { wf_abort_current("XFAULT"); return; }
  if (z != NULL && z->status.fault != RS485M_FAULT_NONE) { wf_abort_current("ZFAULT"); return; }

  if (b->resume_waste_on != 0u) {
    wf_set_pump_percent_and_report(PUMP_M2_WASTE, BFILL_WASTE_PERCENT);
    wf_emit_event("BFILL", "W100 RESUME");
    b->resume_waste_on = 0u;
  }

  switch (b->step) {
    case BFILL_STEP_PREP:
      b->row_index = 0u;
      b->valve_index = (uint8_t)(plan->liquid_id + 1u);
      b->z_target_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, plan->z_target_major10);
      b->z_safe_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, BFILL_Z_SAFE_MAJOR10);
      wf_set_pump_percent_and_report(PUMP_M2_WASTE, BFILL_WASTE_PERCENT);
      snprintf(stage, sizeof(stage), "START %s ROWS=%u UL=%u ACTUL=%u LIQ=%u ZPM%u.0 P=%u T=%u.%u OF=%u",
               plan->layout_code,
               (unsigned)plan->row_count,
               (unsigned)plan->ul_per_hole,
               (unsigned)(plan->ul_per_hole * BFILL_ACTUAL_UL_MULT),
               (unsigned)plan->liquid_id,
               (unsigned)plan->z_target_major10,
               (unsigned)plan->pump_pct,
               (unsigned)(plan->fill_time_t10 / 10u),
               (unsigned)(plan->fill_time_t10 % 10u),
               (unsigned)plan->overflow_mode);
      wf_emit_event("BFILL", stage);
      b->next_cmd_retry_ms = now;
      b->next_poll_ms = now;
      b->step = BFILL_STEP_X_SEND;
      break;

    case BFILL_STEP_X_SEND:
      if (b->row_index >= plan->row_count) {
        b->step = BFILL_STEP_DONE;
        break;
      }
      if ((int32_t)(now - b->next_cmd_retry_ms) >= 0) {
        b->x_target_machine = wf_axis_mm10_to_machine_abs(RS485M_NODE_X, x, plan->x_targets_mm10[b->row_index]);
        rc = wf_try_move_abs(RS485M_NODE_X, b->x_target_machine);
        b->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          b->deadline_ms = now + BFILL_X_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BFILL_STEP_X_WAIT;
          snprintf(stage, sizeof(stage), "ROW=%c XPM%ld.%ld",
                   (char)('A' + plan->rows[b->row_index]),
                   (long)(plan->x_targets_mm10[b->row_index] / 10),
                   (long)(plan->x_targets_mm10[b->row_index] % 10));
          wf_emit_event("BFILL", stage);
        }
      }
      break;

    case BFILL_STEP_X_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_X, x, b->x_target_machine, now, b->step_enter_ms, BFILL_X_TIMEOUT_MS)) { wf_abort_current("XTIMEOUT"); return; }
      if (wf_link_problem(x, now, b->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &b->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_X, x, b->x_target_machine)) {
        b->next_cmd_retry_ms = now;
        b->next_poll_ms = now;
        b->z_move_req_id = 0u;
        b->z_move_retry_count = 0u;
        b->step = BFILL_STEP_Z_TARGET_SEND;
      }
      break;

    case BFILL_STEP_Z_TARGET_SEND:
      if ((int32_t)(now - b->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, b->z_target_machine);
        b->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          b->z_move_req_id = RS485M_GetLastSubmitReqId();
          snprintf(stage, sizeof(stage), "ZPM%u.0", (unsigned)plan->z_target_major10);
          wf_emit_event("BFILL", stage);
          b->deadline_ms = now + BFILL_Z_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BFILL_STEP_Z_TARGET_ACK_WAIT;
        }
      }
      break;

    case BFILL_STEP_Z_TARGET_ACK_WAIT:
      if (b->z_move_req_id == 0u || RS485M_GetReqInfo(b->z_move_req_id, &req) != 0) {
        if (bfill_z_move_retry(b, now, BFILL_STEP_Z_TARGET_SEND, "ZTARGET", "ZTARGET_REQ")) break;
        return;
      }
      if (req.state == RS485M_REQ_STATE_PENDING) {
        if ((int32_t)(now - b->deadline_ms) >= 0) {
          /* MOVE_ABS ACK可能丢失，但从板已经开始运动；不要立即重发，转为状态查询接管。 */
          wf_emit_event("BFILL", "ZTARGET_ACKTO_POLL");
          b->deadline_ms = now + BFILL_Z_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BFILL_STEP_Z_TARGET_WAIT;
        }
        break;
      }
      if (req.state == RS485M_REQ_STATE_DONE && req.result == RS485M_RES_OK) {
        b->z_move_req_id = 0u;
        b->z_move_retry_count = 0u;
        b->deadline_ms = now + BFILL_Z_TIMEOUT_MS;
        b->next_poll_ms = now;
        b->step_enter_ms = now;
        b->step = BFILL_STEP_Z_TARGET_WAIT;
        break;
      }
      if (req.state == RS485M_REQ_STATE_DONE && req.result == RS485M_RES_BUSY) {
        wf_emit_event("BFILL", "ZTARGET_BUSY_POLL");
        b->deadline_ms = now + BFILL_Z_TIMEOUT_MS;
        b->next_poll_ms = now;
        b->step_enter_ms = now;
        b->step = BFILL_STEP_Z_TARGET_WAIT;
        break;
      }
      if (req.state == RS485M_REQ_STATE_TIMEOUT) {
        /* 主站超时不代表MOVE_ABS未执行，先通过ZQ确认实际位置。 */
        wf_emit_event("BFILL", "ZTARGET_ACKTO_POLL");
        b->deadline_ms = now + BFILL_Z_TIMEOUT_MS;
        b->next_poll_ms = now;
        b->step_enter_ms = now;
        b->step = BFILL_STEP_Z_TARGET_WAIT;
        break;
      }
      if (req.state == RS485M_REQ_STATE_UART_ERROR) {
        if (bfill_z_move_retry(b, now, BFILL_STEP_Z_TARGET_SEND, "ZTARGET_UART", "ZTARGET_UART")) break;
        return;
      }
      wf_abort_current("ZTARGET_ACK");
      return;

    case BFILL_STEP_Z_TARGET_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, b->z_target_machine, now, b->step_enter_ms, BFILL_Z_TIMEOUT_MS)) { wf_abort_current("ZTARGET_TIMEOUT"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &b->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_Z, z, b->z_target_machine)) {
        wf_valve_set_and_report(b->valve_index, 1u);
        snprintf(stage, sizeof(stage), "V%u1", (unsigned)b->valve_index);
        wf_emit_event("BFILL", stage);

        if (plan->pump_pct > 0u) {
          wf_set_pump_percent_and_report(PUMP_M1_FEED, plan->pump_pct);
          snprintf(stage, sizeof(stage), "P%u", (unsigned)plan->pump_pct);
          wf_emit_event("BFILL", stage);
        }

        fill_ms = (b->resume_fill_remaining_ms != 0u) ?
                  b->resume_fill_remaining_ms :
                  ((uint32_t)plan->fill_time_t10 * 100u);
        b->resume_fill_remaining_ms = 0u;
        if (fill_ms > 0u) {
          snprintf(stage, sizeof(stage), "TSTART %lu.%lu",
                   (unsigned long)(fill_ms / 1000u),
                   (unsigned long)((fill_ms % 1000u) / 100u));
          wf_emit_event("BFILL", stage);
          b->next_action_ms = now + fill_ms;
        } else {
          b->next_action_ms = now;
        }
        b->z_move_req_id = 0u;
        b->z_move_retry_count = 0u;
        b->step = BFILL_STEP_FILL_WAIT;
      }
      break;

    case BFILL_STEP_FILL_WAIT:
      if ((int32_t)(now - b->next_action_ms) >= 0) {
        wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
        wf_valve_set_and_report(b->valve_index, 0u);
        snprintf(stage, sizeof(stage), "V%u0", (unsigned)b->valve_index);
        wf_emit_event("BFILL", "P0");
        wf_emit_event("BFILL", stage);
        b->next_action_ms = now + BFILL_POST_ASP_MS;
        b->step = BFILL_STEP_POST_ASP_WAIT;
      }
      break;

    case BFILL_STEP_POST_ASP_WAIT:
      if ((int32_t)(now - b->next_action_ms) >= 0) {
        b->next_cmd_retry_ms = now;
        b->next_poll_ms = now;
        b->z_move_req_id = 0u;
        b->z_move_retry_count = 0u;
        b->step = BFILL_STEP_Z_SAFE_SEND;
      }
      break;

    case BFILL_STEP_Z_SAFE_SEND:
      if ((int32_t)(now - b->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, b->z_safe_machine);
        b->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          b->z_move_req_id = RS485M_GetLastSubmitReqId();
          b->deadline_ms = now + BFILL_Z_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BFILL_STEP_Z_SAFE_ACK_WAIT;
          wf_emit_event("BFILL", "ZSAFE_SEND ZPM30.0");
        }
      }
      break;

    case BFILL_STEP_Z_SAFE_ACK_WAIT:
      if (b->z_move_req_id == 0u || RS485M_GetReqInfo(b->z_move_req_id, &req) != 0) {
        if (bfill_z_move_retry(b, now, BFILL_STEP_Z_SAFE_SEND, "ZSAFE", "ZSAFE_REQ")) break;
        return;
      }
      if (req.state == RS485M_REQ_STATE_PENDING) {
        if ((int32_t)(now - b->deadline_ms) >= 0) {
          /* Z回安全高度的MOVE_ABS ACK也可能丢失；不要误中止，交给状态查询确认安全高度。 */
          wf_emit_event("BFILL", "ZSAFE_ACKTO_POLL");
          b->deadline_ms = now + BFILL_Z_SAFE_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BFILL_STEP_Z_SAFE_WAIT;
        }
        break;
      }
      if (req.state == RS485M_REQ_STATE_DONE && req.result == RS485M_RES_OK) {
        b->z_move_req_id = 0u;
        b->z_move_retry_count = 0u;
        b->deadline_ms = now + BFILL_Z_SAFE_TIMEOUT_MS;
        b->next_poll_ms = now;
        b->step_enter_ms = now;
        b->step = BFILL_STEP_Z_SAFE_WAIT;
        break;
      }
      if (req.state == RS485M_REQ_STATE_DONE && req.result == RS485M_RES_BUSY) {
        wf_emit_event("BFILL", "ZSAFE_BUSY_POLL");
        b->deadline_ms = now + BFILL_Z_SAFE_TIMEOUT_MS;
        b->next_poll_ms = now;
        b->step_enter_ms = now;
        b->step = BFILL_STEP_Z_SAFE_WAIT;
        break;
      }
      if (req.state == RS485M_REQ_STATE_TIMEOUT) {
        wf_emit_event("BFILL", "ZSAFE_ACKTO_POLL");
        b->deadline_ms = now + BFILL_Z_SAFE_TIMEOUT_MS;
        b->next_poll_ms = now;
        b->step_enter_ms = now;
        b->step = BFILL_STEP_Z_SAFE_WAIT;
        break;
      }
      if (req.state == RS485M_REQ_STATE_UART_ERROR) {
        if (bfill_z_move_retry(b, now, BFILL_STEP_Z_SAFE_SEND, "ZSAFE_UART", "ZSAFE_UART")) break;
        return;
      }
      wf_abort_current("ZSAFE_ACK");
      return;

    case BFILL_STEP_Z_SAFE_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, b->z_safe_machine, now, b->step_enter_ms, BFILL_Z_SAFE_TIMEOUT_MS)) { wf_abort_current("ZSAFE_TIMEOUT"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &b->next_poll_ms);
      /* 收尾阶段只要求 Z 已离开孔位并进入安全窗口，不再死等 ZPM30.0 的精确坐标。 */
      if (wf_z_in_safe_major10_window(z, BFILL_Z_SAFE_MAJOR10) && wf_axis_motion_stopped(z)) {
        b->z_move_req_id = 0u;
        b->z_move_retry_count = 0u;
        wf_emit_event("BFILL", "ZSAFE_DONE");
        b->step = BFILL_STEP_NEXT_ROW;
      }
      break;

    case BFILL_STEP_NEXT_ROW:
      if ((uint8_t)(b->row_index + 1u) >= plan->row_count) {
        /* 最后一行加液后，Z 已经到安全位置；先停废液泵并关闭泵阀，
         * 再按 XH -> ZH 的顺序发送回零命令。两个轴都确认回零后，才认为 BFILL 完成。
         * 单独 BFILL 和 SEQ 内部 BFILL 共用该收尾逻辑。 */
        wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
        wf_set_pump_percent_and_report(PUMP_M2_WASTE, 0u);
        wf_valves_all_off_and_report();
        wf_emit_event("BFILL", "W0");
        b->x_home_sent = 0u;
        b->z_home_sent = 0u;
        b->x_home_accepted = 0u;
        b->z_home_accepted = 0u;
        b->x_home_done = 0u;
        b->z_home_done = 0u;
        b->x_home_retry_count = 0u;
        b->z_home_retry_count = 0u;
        b->x_home_req_id = 0u;
        b->z_home_req_id = 0u;
        b->next_home_x_retry_ms = now;
        b->next_home_z_retry_ms = now;
        b->deadline_ms = now + BFILL_HOME_TIMEOUT_MS;
        b->step_enter_ms = now;
        b->next_poll_ms = now;
        b->next_z_poll_ms = now;
        b->step = BFILL_STEP_HOME_X_SEND;
        wf_emit_event("BFILL", "HOME_START");
      } else {
        b->row_index++;
        b->next_cmd_retry_ms = now;
        b->next_poll_ms = now;
        b->z_move_req_id = 0u;
        b->z_move_retry_count = 0u;
        b->step = BFILL_STEP_X_SEND;
      }
      break;

    case BFILL_STEP_HOME_X_SEND:
      if ((int32_t)(now - b->deadline_ms) >= 0) { wf_abort_current("XHTIMEOUT"); return; }
      if (wf_link_problem(x, now, b->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &b->next_poll_ms);
      rc = wf_home_cmd_task(RS485M_NODE_X, x,
                            &b->x_home_sent,
                            &b->x_home_accepted,
                            &b->x_home_req_id,
                            &b->x_home_retry_count,
                            &b->next_home_x_retry_ms,
                            now,
                            "BFILL",
                            "XH");
      if (rc < 0) { wf_abort_current("XHACK"); return; }
      if (b->x_home_accepted) {
        b->step = BFILL_STEP_HOME_Z_SEND;
      }
      break;

    case BFILL_STEP_HOME_Z_SEND:
      if ((int32_t)(now - b->deadline_ms) >= 0) { wf_abort_current("ZHTIMEOUT"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &b->next_z_poll_ms);
      rc = wf_home_cmd_task(RS485M_NODE_Z, z,
                            &b->z_home_sent,
                            &b->z_home_accepted,
                            &b->z_home_req_id,
                            &b->z_home_retry_count,
                            &b->next_home_z_retry_ms,
                            now,
                            "BFILL",
                            "ZH");
      if (rc < 0) { wf_abort_current("ZHACK"); return; }
      if (b->z_home_accepted) {
        b->step = BFILL_STEP_HOME_WAIT;
      }
      break;

    case BFILL_STEP_HOME_WAIT:
      if ((int32_t)(now - b->deadline_ms) >= 0) {
        if (!wf_axis_home_done(RS485M_NODE_X, x)) { wf_abort_current("XHTIMEOUT"); return; }
        wf_abort_current("ZHTIMEOUT");
        return;
      }
      if (wf_link_problem(x, now, b->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &b->next_poll_ms);
      wf_status_poll(RS485M_NODE_Z, now, &b->next_z_poll_ms);

      if (!b->x_home_done && wf_axis_home_done(RS485M_NODE_X, x)) {
        b->x_home_done = 1u;
        wf_emit_event("BFILL", "XH_DONE");
      }
      if (!b->z_home_done && wf_axis_home_done(RS485M_NODE_Z, z)) {
        b->z_home_done = 1u;
        wf_emit_event("BFILL", "ZH_DONE");
      }
      if (b->x_home_done && b->z_home_done) {
        wf_emit_event("BFILL", "XH_ZH_DONE");
        b->step = BFILL_STEP_DONE;
      }
      break;

    case BFILL_STEP_DONE:
      wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
      wf_set_pump_percent_and_report(PUMP_M2_WASTE, 0u);
      wf_valves_all_off_and_report();
      b->active = 0u;
      wf_emit_event("BFILL", "DONE");
      wf_finish_or_sequence_continue();
      break;

    case BFILL_STEP_IDLE:
    default:
      wf_reset_all();
      break;
  }
}


static void basp_task(void)
{
  batch_aspirate_flow_t *b = &s_wf.basp;
  const app_batch_aspirate_plan_t *plan = APP_GetBatchAspiratePlan();
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  uint32_t now = HAL_GetTick();
  uint32_t hold_ms;
  int rc;
  char stage[80];

  if (!b->active || plan == NULL) {
    wf_reset_all();
    return;
  }

  wf_defer_polls();

  if (wf_is_waste_full_state(Sensors_GetFullWater(), BSP_FullWater_GetRaw())) { wf_abort_current("FULL"); return; }
  if (x != NULL && x->status.fault != RS485M_FAULT_NONE) { wf_abort_current("XFAULT"); return; }
  if (z != NULL && z->status.fault != RS485M_FAULT_NONE) { wf_abort_current("ZFAULT"); return; }

  if (b->resume_waste_on != 0u) {
    wf_set_pump_percent_and_report(PUMP_M2_WASTE, BASP_WASTE_PERCENT);
    wf_emit_event("BASP", "W100 RESUME");
    b->resume_waste_on = 0u;
  }

  switch (b->step) {
    case BASP_STEP_PREP:
      b->row_index = 0u;
      b->point_index = 0u;
      b->z_safe_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, plan->z_safe_major10);
      b->z_shift_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, plan->z_shift_major10);
      b->z_asp_machine = wf_axis_major10_to_machine_abs(RS485M_NODE_Z, z, plan->z_asp_major10);
      snprintf(stage, sizeof(stage), "START %s ROWS=%u MODE=%u POINTS=%u T=%us",
               plan->layout_code,
               (unsigned)plan->row_count,
               (unsigned)plan->mode,
               (unsigned)plan->point_count,
               (unsigned)plan->point_time_s);
      wf_emit_event("BASP", stage);
      b->step = BASP_STEP_WASTE_ON;
      break;

    case BASP_STEP_WASTE_ON:
      wf_set_pump_percent_and_report(PUMP_M2_WASTE, BASP_WASTE_PERCENT);
      snprintf(stage, sizeof(stage), "W%u", (unsigned)BASP_WASTE_PERCENT);
      wf_emit_event("BASP", stage);
      b->next_cmd_retry_ms = now;
      b->next_poll_ms = now;
      b->step = BASP_STEP_Z_SAFE_SEND;
      break;

    case BASP_STEP_Z_SAFE_SEND:
      if ((int32_t)(now - b->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, b->z_safe_machine);
        b->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          b->deadline_ms = now + BASP_Z_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BASP_STEP_Z_SAFE_WAIT;
          snprintf(stage, sizeof(stage), "ZPM%u.0", (unsigned)plan->z_safe_major10);
          wf_emit_event("BASP", stage);
        }
      }
      break;

    case BASP_STEP_Z_SAFE_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, b->z_safe_machine, now, b->step_enter_ms, BASP_Z_TIMEOUT_MS)) { wf_abort_current("ZSAFETIMEOUT"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &b->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_Z, z, b->z_safe_machine)) {
        b->next_cmd_retry_ms = now;
        b->next_poll_ms = now;
        b->step = (b->row_index >= plan->row_count) ? BASP_STEP_DONE : BASP_STEP_X_POINT_SEND;
      }
      break;

    case BASP_STEP_X_POINT_SEND:
      if (b->row_index >= plan->row_count || b->point_index >= plan->point_count) {
        b->step = BASP_STEP_NEXT_POINT_OR_ROW;
        break;
      }
      if ((int32_t)(now - b->next_cmd_retry_ms) >= 0) {
        b->x_target_machine = wf_axis_mm10_to_machine_abs(RS485M_NODE_X, x, plan->x_targets_mm10[b->row_index][b->point_index]);
        rc = wf_try_move_abs(RS485M_NODE_X, b->x_target_machine);
        b->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          b->deadline_ms = now + BASP_X_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BASP_STEP_X_POINT_WAIT;
          snprintf(stage, sizeof(stage), "ROW=%c P=%u XPM%ld.%ld",
                   (char)('A' + plan->rows[b->row_index]),
                   (unsigned)(b->point_index + 1u),
                   (long)(plan->x_targets_mm10[b->row_index][b->point_index] / 10),
                   (long)(plan->x_targets_mm10[b->row_index][b->point_index] % 10));
          wf_emit_event("BASP", stage);
        }
      }
      break;

    case BASP_STEP_X_POINT_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_X, x, b->x_target_machine, now, b->step_enter_ms, BASP_X_TIMEOUT_MS)) { wf_abort_current("XTIMEOUT"); return; }
      if (wf_link_problem(x, now, b->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &b->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_X, x, b->x_target_machine)) {
        b->next_cmd_retry_ms = now;
        b->next_poll_ms = now;
        b->step = BASP_STEP_Z_ASP_SEND;
      }
      break;

    case BASP_STEP_Z_ASP_SEND:
      if ((int32_t)(now - b->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, b->z_asp_machine);
        b->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          b->deadline_ms = now + BASP_Z_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BASP_STEP_Z_ASP_WAIT;
          snprintf(stage, sizeof(stage), "ZPM%u.0", (unsigned)plan->z_asp_major10);
          wf_emit_event("BASP", stage);
        }
      }
      break;

    case BASP_STEP_Z_ASP_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, b->z_asp_machine, now, b->step_enter_ms, BASP_Z_TIMEOUT_MS)) { wf_abort_current("ZASPTIMEOUT"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &b->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_Z, z, b->z_asp_machine)) {
        hold_ms = (b->resume_asp_remaining_ms != 0u) ?
                  b->resume_asp_remaining_ms :
                  ((uint32_t)plan->point_time_s * 1000u);
        b->resume_asp_remaining_ms = 0u;
        b->next_action_ms = now + hold_ms;
        snprintf(stage, sizeof(stage), "ASP ROW=%c P=%u T=%lu.%lus",
                 (char)('A' + plan->rows[b->row_index]),
                 (unsigned)(b->point_index + 1u),
                 (unsigned long)(hold_ms / 1000u),
                 (unsigned long)((hold_ms % 1000u) / 100u));
        wf_emit_event("BASP", stage);
        b->step = BASP_STEP_ASP_WAIT;
      }
      break;

    case BASP_STEP_ASP_WAIT:
      if ((int32_t)(now - b->next_action_ms) >= 0) {
        b->step = BASP_STEP_NEXT_POINT_OR_ROW;
      }
      break;

    case BASP_STEP_NEXT_POINT_OR_ROW:
      if ((uint8_t)(b->point_index + 1u) < plan->point_count) {
        b->point_index++;
        b->next_cmd_retry_ms = now;
        b->next_poll_ms = now;
        b->step = BASP_STEP_Z_SHIFT_SEND;
      } else {
        b->point_index = 0u;
        b->row_index++;
        if (b->row_index >= plan->row_count) {
          b->next_cmd_retry_ms = now;
          b->next_poll_ms = now;
          b->step = BASP_STEP_Z_SAFE_SEND;
        } else {
          b->next_cmd_retry_ms = now;
          b->next_poll_ms = now;
          b->step = BASP_STEP_Z_SAFE_SEND;
        }
      }
      break;

    case BASP_STEP_Z_SHIFT_SEND:
      if ((int32_t)(now - b->next_cmd_retry_ms) >= 0) {
        rc = wf_try_move_abs(RS485M_NODE_Z, b->z_shift_machine);
        b->next_cmd_retry_ms = now + WF_MOVE_CMD_RETRY_MS;
        if (rc == 0) {
          b->deadline_ms = now + BASP_Z_TIMEOUT_MS;
          b->next_poll_ms = now;
          b->step_enter_ms = now;
          b->step = BASP_STEP_Z_SHIFT_WAIT;
          snprintf(stage, sizeof(stage), "ZPM%u.0", (unsigned)plan->z_shift_major10);
          wf_emit_event("BASP", stage);
        }
      }
      break;

    case BASP_STEP_Z_SHIFT_WAIT:
      if (wf_motion_wait_timed_out(RS485M_NODE_Z, z, b->z_shift_machine, now, b->step_enter_ms, BASP_Z_TIMEOUT_MS)) { wf_abort_current("ZSHIFTTIMEOUT"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &b->next_poll_ms);
      if (wf_axis_wait_done(RS485M_NODE_Z, z, b->z_shift_machine)) {
        b->next_cmd_retry_ms = now;
        b->next_poll_ms = now;
        b->step = BASP_STEP_X_POINT_SEND;
      }
      break;

    case BASP_STEP_DONE:
      /* 所有吸液点完成后，Z 已在 ZPM30 安全高度。
       * 单步BASP：继续执行原来的 ZH/XH 收尾；
       * SEQ中间轮：不做最终回零，只关闭废液泵/阀门并返回SEQ循环。 */
      if (b->final_home_enable == 0u) {
        wf_set_pump_percent_and_report(PUMP_M2_WASTE, 0u);
        wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
        wf_valves_all_off_and_report();
        b->active = 0u;
        wf_emit_event("BASP", "W0");
        wf_emit_event("BASP", "A0");
        wf_emit_event("BASP", "DONE-NOHOME");
        wf_finish_or_sequence_continue();
      } else {
        b->z_home_sent = 0u;
        b->x_home_sent = 0u;
        b->z_home_accepted = 0u;
        b->x_home_accepted = 0u;
        b->z_home_done = 0u;
        b->x_home_done = 0u;
        b->z_home_retry_count = 0u;
        b->x_home_retry_count = 0u;
        b->z_home_req_id = 0u;
        b->x_home_req_id = 0u;
        b->next_home_z_retry_ms = now;
        b->next_home_x_retry_ms = now;
        b->next_cmd_retry_ms = now;
        b->next_action_ms = now;
        b->next_poll_ms = now;
        b->next_z_poll_ms = now;
        b->deadline_ms = now + BASP_HOME_TIMEOUT_MS;
        b->step_enter_ms = now;
        b->step = BASP_STEP_HOME_Z_SEND;
      }
      break;

    case BASP_STEP_HOME_Z_SEND:
      /* 单独BASP收尾：ZH/XH 都使用 req_id 跟踪，避免把“提交成功”当成“从板接受”。 */
      if ((int32_t)(now - b->deadline_ms) >= 0) { wf_abort_current("ZHTIMEOUT"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_Z, now, &b->next_z_poll_ms);
      rc = wf_home_cmd_task(RS485M_NODE_Z, z,
                            &b->z_home_sent,
                            &b->z_home_accepted,
                            &b->z_home_req_id,
                            &b->z_home_retry_count,
                            &b->next_home_z_retry_ms,
                            now,
                            "BASP",
                            "ZH");
      if (rc < 0) { wf_abort_current("ZHACK"); return; }
      if (b->z_home_accepted) {
        b->next_action_ms = now + BASP_HOME_SUBMIT_DELAY_MS;
        b->step = BASP_STEP_HOME_X_SEND;
      }
      break;

    case BASP_STEP_HOME_X_SEND:
      if ((int32_t)(now - b->deadline_ms) >= 0) { wf_abort_current("XHTIMEOUT"); return; }
      if ((int32_t)(now - b->next_action_ms) < 0) break;
      if (wf_link_problem(x, now, b->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      wf_status_poll(RS485M_NODE_X, now, &b->next_poll_ms);
      rc = wf_home_cmd_task(RS485M_NODE_X, x,
                            &b->x_home_sent,
                            &b->x_home_accepted,
                            &b->x_home_req_id,
                            &b->x_home_retry_count,
                            &b->next_home_x_retry_ms,
                            now,
                            "BASP",
                            "XH");
      if (rc < 0) { wf_abort_current("XHACK"); return; }
      if (b->x_home_accepted) {
        b->step = BASP_STEP_WAIT_HOME;
      }
      break;

    case BASP_STEP_WAIT_HOME:
      if ((int32_t)(now - b->deadline_ms) >= 0) {
        wf_abort_current(b->x_home_done ? "ZHTIMEOUT" : "XHTIMEOUT");
        return;
      }
      if (wf_link_problem(x, now, b->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }
      if (wf_link_problem(z, now, b->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }

      if (!b->x_home_done) {
        wf_status_poll(RS485M_NODE_X, now, &b->next_poll_ms);
        if (APP_AxisIsEffectivelyHomed(RS485M_NODE_X) && wf_axis_motion_stopped(x)) {
          b->x_home_done = 1u;
          wf_emit_event("BASP", "XH_DONE");
        }
      }
      if (!b->z_home_done) {
        wf_status_poll(RS485M_NODE_Z, now, &b->next_z_poll_ms);
        if (APP_AxisIsEffectivelyHomed(RS485M_NODE_Z) && wf_axis_motion_stopped(z)) {
          b->z_home_done = 1u;
          wf_emit_event("BASP", "ZH_DONE");
        }
      }

      if (b->x_home_done && b->z_home_done) {
        b->next_cmd_retry_ms = now;
        b->step = BASP_STEP_W_OFF;
        wf_emit_event("BASP", "XH_ZH_DONE");
      }
      break;

    case BASP_STEP_W_OFF:
      wf_set_pump_percent_and_report(PUMP_M2_WASTE, 0u);
      wf_emit_event("BASP", "W0");
      b->step = BASP_STEP_A0;
      break;

    case BASP_STEP_A0:
      wf_set_pump_percent_and_report(PUMP_M1_FEED, 0u);
      wf_valves_all_off_and_report();
      b->active = 0u;
      wf_emit_event("BASP", "A0");
      wf_emit_event("BASP", "DONE");
      wf_finish_or_sequence_continue();
      break;

    case BASP_STEP_IDLE:
    default:
      wf_reset_all();
      break;
  }
}

static void wf_abort_stop_home_task(abort_stop_flow_t *a, uint32_t now)
{
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  int rc;

  if (a == NULL) return;

  if (a->home_started == 0u) {
    a->home_started = 1u;
    a->deadline_ms = now + SEQ_FINAL_SAFE_TIMEOUT_MS;
    a->step_enter_ms = now;
    a->next_home_z_retry_ms = now;
    a->next_home_x_retry_ms = now + SEQ_FINAL_HOME_SUBMIT_DELAY_MS;
    a->next_poll_ms = now;
    a->next_z_poll_ms = now;
    wf_emit_event(a->proc, "HOME_START");
  }

  if ((int32_t)(now - a->deadline_ms) >= 0) {
    wf_emit_event(a->proc, "STOPPED HOME_TIMEOUT");
    wf_reset_all();
    return;
  }

  if (x != NULL && x->status.fault != RS485M_FAULT_NONE) {
    wf_emit_event(a->proc, "STOPPED XFAULT");
    wf_reset_all();
    return;
  }
  if (z != NULL && z->status.fault != RS485M_FAULT_NONE) {
    wf_emit_event(a->proc, "STOPPED ZFAULT");
    wf_reset_all();
    return;
  }

  wf_status_poll(RS485M_NODE_Z, now, &a->next_z_poll_ms);
  wf_status_poll(RS485M_NODE_X, now, &a->next_poll_ms);

  if (!a->z_home_accepted) {
    rc = wf_home_cmd_task(RS485M_NODE_Z, z,
                          &a->z_home_sent,
                          &a->z_home_accepted,
                          &a->z_home_req_id,
                          &a->z_home_retry_count,
                          &a->next_home_z_retry_ms,
                          now,
                          a->proc,
                          "ZH");
    if (rc < 0) {
      wf_emit_event(a->proc, "STOPPED ZH_FAIL");
      wf_reset_all();
      return;
    }
  }

  if (a->z_home_accepted && !a->x_home_accepted &&
      (int32_t)(now - a->next_home_x_retry_ms) >= 0) {
    rc = wf_home_cmd_task(RS485M_NODE_X, x,
                          &a->x_home_sent,
                          &a->x_home_accepted,
                          &a->x_home_req_id,
                          &a->x_home_retry_count,
                          &a->next_home_x_retry_ms,
                          now,
                          a->proc,
                          "XH");
    if (rc < 0) {
      wf_emit_event(a->proc, "STOPPED XH_FAIL");
      wf_reset_all();
      return;
    }
  }

  if (!a->z_home_done && wf_axis_home_done(RS485M_NODE_Z, z)) {
    a->z_home_done = 1u;
    wf_emit_event(a->proc, "ZH_DONE");
  }
  if (!a->x_home_done && wf_axis_home_done(RS485M_NODE_X, x)) {
    a->x_home_done = 1u;
    wf_emit_event(a->proc, "XH_DONE");
  }

  if (a->z_home_done && a->x_home_done) {
    wf_emit_event(a->proc, "STOPPED");
    wf_reset_all();
  }
}

static void abort_stop_task(void)
{
  abort_stop_flow_t *a = &s_wf.abort_stop;
  uint32_t now = HAL_GetTick();

  if (a == NULL || !a->active) {
    wf_reset_all();
    return;
  }

  wf_defer_polls();

  if (!a->need_x_stop && !a->need_z_stop) {
    if (a->home_after_stop) {
      wf_abort_stop_home_task(a, now);
      return;
    }
    wf_reset_all();
    return;
  }

  if (RS485M_IsBusy()) return;

  if (a->need_x_stop && !a->x_stop_sent) {
    if ((int32_t)(now - a->next_cmd_ms) >= 0) {
      if (RS485M_Stop(RS485M_NODE_X) == 0) {
        a->x_stop_sent = 1u;
        a->next_cmd_ms = now + WF_ABORT_STOP_RETRY_MS;
        wf_emit_event(a->proc, "XSTOP");
      } else {
        a->next_cmd_ms = now + WF_ABORT_STOP_RETRY_MS;
      }
    }
    return;
  }

  if (a->need_z_stop && !a->z_stop_sent) {
    if ((int32_t)(now - a->next_cmd_ms) >= 0) {
      if (RS485M_Stop(RS485M_NODE_Z) == 0) {
        a->z_stop_sent = 1u;
        a->next_cmd_ms = now + WF_ABORT_STOP_RETRY_MS;
        wf_emit_event(a->proc, "ZSTOP");
      } else {
        a->next_cmd_ms = now + WF_ABORT_STOP_RETRY_MS;
      }
    }
    return;
  }

  if (a->home_after_stop) {
    wf_abort_stop_home_task(a, now);
    return;
  }

  wf_emit_event(a->proc, "ABORT-STOP-DONE");
  wf_reset_all();
}


static void sequence_final_safe_task(void)
{
  sequence_flow_t *q = &s_wf.seq;
  const rs485m_node_cache_t *x = RS485M_GetNode(RS485M_NODE_X);
  const rs485m_node_cache_t *z = RS485M_GetNode(RS485M_NODE_Z);
  uint32_t now = HAL_GetTick();
  int rc;

  if (q == NULL || !q->active) {
    wf_reset_all();
    return;
  }

  wf_defer_polls();

  if ((int32_t)(now - q->deadline_ms) >= 0) {
    wf_abort_current("SEQSAFE_TO");
    return;
  }
  if (x != NULL && x->status.fault != RS485M_FAULT_NONE) { wf_abort_current("XFAULT"); return; }
  if (z != NULL && z->status.fault != RS485M_FAULT_NONE) { wf_abort_current("ZFAULT"); return; }
  if (wf_link_problem(z, now, q->step_enter_ms)) { wf_abort_current("ZOFFLINE"); return; }
  if (wf_link_problem(x, now, q->step_enter_ms)) { wf_abort_current("XOFFLINE"); return; }

  /* 最终收尾也走统一 HOME req_id 跟踪：
   * 只有 DONE+OK、或者 ACK超时后状态已显示 HOMING/已回零，才认为该 HOME 被接管。
   * XH 由 wf_home_cmd_task() 内部统一做 Z 安全窗口检查。 */
  if (!q->final_z_home_accepted) {
    wf_status_poll(RS485M_NODE_Z, now, &q->final_z_next_poll_ms);
    rc = wf_home_cmd_task(RS485M_NODE_Z, z,
                          &q->final_z_home_sent,
                          &q->final_z_home_accepted,
                          &q->final_z_home_req_id,
                          &q->final_z_home_retry_count,
                          &q->final_z_home_retry_ms,
                          now,
                          "SEQ",
                          "FINAL_ZH");
    if (rc < 0) { wf_abort_current("ZHACK"); return; }
    if (q->final_z_home_accepted) {
      q->final_x_submit_ms = now + SEQ_FINAL_HOME_SUBMIT_DELAY_MS;
    }
  }

  if (q->final_z_home_accepted && !q->final_x_home_accepted &&
      (int32_t)(now - q->final_x_submit_ms) >= 0) {
    wf_status_poll(RS485M_NODE_X, now, &q->final_x_next_poll_ms);
    rc = wf_home_cmd_task(RS485M_NODE_X, x,
                          &q->final_x_home_sent,
                          &q->final_x_home_accepted,
                          &q->final_x_home_req_id,
                          &q->final_x_home_retry_count,
                          &q->final_x_home_retry_ms,
                          now,
                          "SEQ",
                          "FINAL_XH");
    if (rc < 0) { wf_abort_current("XHACK"); return; }
  }

  if (!q->final_z_home_done) {
    wf_status_poll(RS485M_NODE_Z, now, &q->final_z_next_poll_ms);
    if (wf_axis_home_done(RS485M_NODE_Z, z)) {
      q->final_z_home_done = 1u;
      wf_emit_event("SEQ", "FINAL ZH_DONE");
    }
  }

  if (!q->final_x_home_done) {
    wf_status_poll(RS485M_NODE_X, now, &q->final_x_next_poll_ms);
    if (wf_axis_home_done(RS485M_NODE_X, x)) {
      q->final_x_home_done = 1u;
      wf_emit_event("SEQ", "FINAL XH_DONE");
    }
  }

  if (q->final_z_home_done && q->final_x_home_done) {
    q->step = SEQ_STEP_DONE;
  }
}


static void seq_emit_cycle_event(const char *stage)
{
  char msg[40];
  if (stage == NULL) return;
  snprintf(msg, sizeof(msg), "%u/%u %s",
           (unsigned)s_wf.seq.current_cycle,
           (unsigned)s_wf.seq.total_cycles,
           stage);
  wf_emit_event("SEQ", msg);
}

static const char* seq_basp_start_error_reason(int rc)
{
  switch (rc) {
    case -1: return "AXIS_NOT_READY";
    case -2: return "ACTIVE";
    case -3: return "FULL";
    case -4: return "LAYOUT";
    case -5: return "ROWMASK";
    case -6: return "MODE";
    case -7: return "TIME";
    default: return "FAIL";
  }
}

static void seq_emit_axis_diag(const char *tag, uint8_t addr, uint32_t now)
{
  const rs485m_node_cache_t *node = RS485M_GetNode(addr);
  const char *axis = (addr == RS485M_NODE_X) ? "X" : "Z";
  char stage[192];

  if (tag == NULL) tag = "SEQ";
  if (node == NULL) {
    snprintf(stage, sizeof(stage), "%s_%s NODE=NULL", tag, axis);
    wf_emit_event("SEQ", stage);
    return;
  }

  snprintf(stage, sizeof(stage),
           "%s_%s ON=%u AGE=%lu ST=%u FLT=%u HOM=%u POS=%ld REM=%lu AID=%lu DID=%lu MTGT=%ld BR=%u",
           tag,
           axis,
           (unsigned)node->online,
           (unsigned long)(now - node->last_update_ms),
           (unsigned)node->status.state,
           (unsigned)node->status.fault,
           (unsigned)node->status.homed,
           (long)node->status.position_steps,
           (unsigned long)node->status.move_remaining_steps,
           (unsigned long)node->status.active_motion_id,
           (unsigned long)node->status.done_motion_id,
           (long)node->status.motion_target_steps,
           (unsigned)node->status.busy_reason);
  wf_emit_event("SEQ", stage);
}

static void seq_abort_basp_start(int rc, const char *reason)
{
  uint32_t now = HAL_GetTick();
  char msg[48];

  seq_emit_axis_diag("SEQBASP", RS485M_NODE_X, now);
  seq_emit_axis_diag("SEQBASP", RS485M_NODE_Z, now);
  snprintf(msg, sizeof(msg), "SEQBASP RC=%d %s",
           rc,
           (reason != NULL) ? reason : seq_basp_start_error_reason(rc));
  wf_abort_current(msg);
}

/* SEQ 顶层只编排大工艺段；每段内部仍由原有非阻塞子状态机处理轴、泵、阀。 */
static void seq_enter_step(sequence_flow_t *q, seq_step_t step)
{
  uint32_t now;
  seq_step_t prev;
  if (q == NULL) return;
  now = HAL_GetTick();
  prev = q->step;
  q->step = step;
  q->step_enter_ms = now;
  q->next_poll_ms = now;
  q->final_x_next_poll_ms = now;
  q->final_z_next_poll_ms = now;
  if (step == SEQ_STEP_PRE_SHAKE_SYNC) {
    q->pre_sk_stable_seen = 0u;
    q->pre_sk_stable_since_ms = 0u;
  }
  if (step == SEQ_STEP_PRE_BASP_SYNC) {
    q->pre_basp_stable_seen = 0u;
    q->pre_basp_stable_since_ms = 0u;
    if (prev != SEQ_STEP_BASP_START && prev != SEQ_STEP_PRE_BASP_SYNC) {
      q->pre_basp_last_rc = 0;
      q->pre_basp_next_retry_ms = now;
      q->deadline_ms = now + SEQ_PRE_BASP_SYNC_TIMEOUT_MS;
      wf_emit_event("SEQ", "PRE_BASP_SYNC");
    }
  } else if (step == SEQ_STEP_BASP_START) {
    q->pre_basp_next_retry_ms = now;
    if (q->deadline_ms == 0u) {
      q->deadline_ms = now + SEQ_PRE_BASP_SYNC_TIMEOUT_MS;
    }
  }
}

static seq_step_t seq_step_after_bfill(void)
{
  /* clean_mode: 0=浸泡，1=振板，2=浸+振。
   * 仅振板模式跳过 SOAK，因此 BFILL 后先做一次 X/Z 状态同步，
   * 避免刚 HOME 完成但缓存未刷新就误报 SK_X_NOT_READY。 */
  return (s_seq_cfg.clean_mode == 1u) ? SEQ_STEP_PRE_SHAKE_SYNC : SEQ_STEP_SOAK_START;
}

static seq_step_t seq_step_after_soak(void)
{
  /* 仅浸泡模式跳过振板，直接进入吸液；其余模式进入 SK 前也同步一次状态。 */
  return (s_seq_cfg.clean_mode == 0u) ? SEQ_STEP_PRE_BASP_SYNC : SEQ_STEP_PRE_SHAKE_SYNC;
}

static void seq_run_wait_step(sequence_flow_t *q, void (*task_fn)(void), seq_step_t next_step)
{
  if (q == NULL || task_fn == NULL) return;

  task_fn();
  if (!wf_sequence_active()) return;

  if (q->subflow_done) {
    q->subflow_done = 0u;
    seq_enter_step(q, next_step);
  }
}

static void seq_start_drain_step(sequence_flow_t *q)
{
  if (q == NULL) return;
  q->subflow_done = 0u;
  if (wf_start_drain_core(0u) == 0) {
    wf_emit_event("SEQ", "DR START");
    seq_enter_step(q, SEQ_STEP_DR_WAIT);
  } else {
    wf_abort_current("SEQDR");
  }
}

static void seq_start_bfill_step(sequence_flow_t *q)
{
  if (q == NULL) return;
  q->subflow_done = 0u;
  if (wf_start_batch_fill_core(s_seq_cfg.layout_code,
                               s_seq_cfg.rowmask,
                               s_seq_cfg.ul_per_hole,
                               s_seq_cfg.liquid_id,
                               0u) == 0) {
    seq_emit_cycle_event("BFILL START");
    seq_enter_step(q, SEQ_STEP_BFILL_WAIT);
  } else {
    wf_abort_current("SEQBFILL");
  }
}

static void seq_start_soak_step(sequence_flow_t *q)
{
  uint16_t soak_time_t10;
  if (q == NULL) return;

  q->subflow_done = 0u;
  soak_time_t10 = (uint16_t)(s_seq_cfg.soak_time_s * 10u);
  if (wf_start_soak_core(soak_time_t10, 0u) == 0) {
    seq_emit_cycle_event("SOAK START");
    seq_enter_step(q, SEQ_STEP_SOAK_WAIT);
  } else {
    wf_abort_current("SEQSOAK");
  }
}

static void seq_pre_shake_sync_step(sequence_flow_t *q)
{
  const rs485m_node_cache_t *x;
  const rs485m_node_cache_t *z;
  uint32_t now;

  if (q == NULL) return;
  now = HAL_GetTick();

  /* 进入振板前主动刷新 X/Z 状态，并要求状态稳定一小段时间。
   * clean_mode=1 会跳过 SOAK，BFILL 回零后立即进入 SK；如果只看旧缓存，
   * 容易在从板刚结束 HOME 时马上下发 XPM585，导致 BUSY 或 XTIMEOUT。 */
  wf_status_poll(RS485M_NODE_X, now, &q->final_x_next_poll_ms);
  wf_status_poll(RS485M_NODE_Z, now, &q->final_z_next_poll_ms);

  x = RS485M_GetNode(RS485M_NODE_X);
  z = RS485M_GetNode(RS485M_NODE_Z);

  if (wf_axis_ready_for_motion_cmd(RS485M_NODE_X, x) &&
      wf_axis_ready_for_motion_cmd(RS485M_NODE_Z, z)) {
    if (q->pre_sk_stable_seen == 0u) {
      q->pre_sk_stable_seen = 1u;
      q->pre_sk_stable_since_ms = now;
      wf_emit_event("SEQ", "PRE_SK_SYNC_STABLE");
      return;
    }
    if ((uint32_t)(now - q->pre_sk_stable_since_ms) >= SEQ_PRE_SHAKE_SYNC_STABLE_MS) {
      wf_emit_event("SEQ", "PRE_SK_SYNC_DONE");
      seq_enter_step(q, SEQ_STEP_SHAKE_START);
      return;
    }
  } else {
    q->pre_sk_stable_seen = 0u;
    q->pre_sk_stable_since_ms = 0u;
  }

  if ((uint32_t)(now - q->step_enter_ms) >= SEQ_PRE_SHAKE_SYNC_TIMEOUT_MS) {
    x = RS485M_GetNode(RS485M_NODE_X);
    z = RS485M_GetNode(RS485M_NODE_Z);
    if (!wf_axis_ready_for_motion_cmd(RS485M_NODE_X, x)) {
      wf_abort_current("SK_X_NOT_READY");
    } else if (!wf_axis_ready_for_motion_cmd(RS485M_NODE_Z, z)) {
      wf_abort_current("SK_Z_NOT_READY");
    } else {
      wf_abort_current("SK_SYNC");
    }
  }
}

static void seq_start_shake_step(sequence_flow_t *q)
{
  int rc;
  if (q == NULL) return;

  q->subflow_done = 0u;
  rc = wf_start_shake_core(s_seq_cfg.shake_level, 0u);
  if (rc == 0) {
    seq_emit_cycle_event("SHAKE START");
    seq_enter_step(q, SEQ_STEP_SHAKE_WAIT);
  } else {
    wf_abort_current(wf_shake_start_error_reason(rc));
  }
}

static void seq_pre_basp_sync_step(sequence_flow_t *q)
{
  const rs485m_node_cache_t *x;
  const rs485m_node_cache_t *z;
  uint32_t now;

  if (q == NULL) return;
  now = HAL_GetTick();
  if (q->deadline_ms == 0u) {
    q->deadline_ms = now + SEQ_PRE_BASP_SYNC_TIMEOUT_MS;
  }

  wf_status_poll(RS485M_NODE_X, now, &q->final_x_next_poll_ms);
  wf_status_poll(RS485M_NODE_Z, now, &q->final_z_next_poll_ms);

  x = RS485M_GetNode(RS485M_NODE_X);
  z = RS485M_GetNode(RS485M_NODE_Z);

  if (wf_axis_ready_for_subflow_start(RS485M_NODE_X, x, now) &&
      wf_axis_ready_for_subflow_start(RS485M_NODE_Z, z, now)) {
    if (q->pre_basp_stable_seen == 0u) {
      q->pre_basp_stable_seen = 1u;
      q->pre_basp_stable_since_ms = now;
      wf_emit_event("SEQ", "PRE_BASP_SYNC_STABLE");
      return;
    }
    if ((uint32_t)(now - q->pre_basp_stable_since_ms) >= SEQ_PRE_BASP_SYNC_STABLE_MS) {
      if ((int32_t)(now - q->pre_basp_next_retry_ms) < 0) return;
      wf_emit_event("SEQ", "PRE_BASP_SYNC_DONE");
      seq_enter_step(q, SEQ_STEP_BASP_START);
      return;
    }
  } else {
    q->pre_basp_stable_seen = 0u;
    q->pre_basp_stable_since_ms = 0u;
  }

  if ((int32_t)(now - q->deadline_ms) >= 0) {
    seq_abort_basp_start((q->pre_basp_last_rc != 0) ? q->pre_basp_last_rc : -1,
                         "READY_TIMEOUT");
  }
}

static void seq_start_basp_step(sequence_flow_t *q)
{
  uint32_t now;
  int rc;
  char stage[48];

  if (q == NULL) return;
  now = HAL_GetTick();

  if (q->deadline_ms == 0u) {
    q->deadline_ms = now + SEQ_PRE_BASP_SYNC_TIMEOUT_MS;
  }
  if ((int32_t)(now - q->deadline_ms) >= 0) {
    seq_abort_basp_start((q->pre_basp_last_rc != 0) ? q->pre_basp_last_rc : -1,
                         "START_TIMEOUT");
    return;
  }

  wf_status_poll(RS485M_NODE_X, now, &q->final_x_next_poll_ms);
  wf_status_poll(RS485M_NODE_Z, now, &q->final_z_next_poll_ms);
  if ((int32_t)(now - q->pre_basp_next_retry_ms) < 0) return;

  q->subflow_done = 0u;
  rc = wf_start_batch_aspirate_core(s_seq_cfg.layout_code,
                                    s_seq_cfg.rowmask,
                                    s_seq_cfg.asp_mode,
                                    s_seq_cfg.asp_time_s,
                                    0u,
                                    0u);
  if (rc == 0) {
    seq_emit_cycle_event("BASP START");
    seq_enter_step(q, SEQ_STEP_BASP_WAIT);
    return;
  }

  q->pre_basp_last_rc = rc;
  if (rc == -1) {
    snprintf(stage, sizeof(stage), "PRE_BASP_RETRY RC=%d", rc);
    wf_emit_event("SEQ", stage);
    q->pre_basp_next_retry_ms = now + SEQ_PRE_BASP_RETRY_MS;
    seq_enter_step(q, SEQ_STEP_PRE_BASP_SYNC);
    return;
  }

  seq_abort_basp_start(rc, seq_basp_start_error_reason(rc));
}

static void seq_next_cycle_or_final(sequence_flow_t *q)
{
  char msg[48];
  if (q == NULL) return;

  if (q->current_cycle < q->total_cycles) {
    q->current_cycle++;
    snprintf(msg, sizeof(msg), "NEXT %u/%u",
             (unsigned)q->current_cycle,
             (unsigned)q->total_cycles);
    wf_emit_event("SEQ", msg);
    seq_enter_step(q, SEQ_STEP_BFILL_START);
  } else {
    seq_enter_step(q, SEQ_STEP_FINAL_SAFE_START);
  }
}

static void seq_start_final_safe_step(sequence_flow_t *q)
{
  if (q == NULL) return;

  q->final_z_home_sent = 0u;
  q->final_x_home_sent = 0u;
  q->final_z_home_accepted = 0u;
  q->final_x_home_accepted = 0u;
  q->final_z_home_done = 0u;
  q->final_x_home_done = 0u;
  q->final_z_home_retry_count = 0u;
  q->final_x_home_retry_count = 0u;
  q->final_z_home_req_id = 0u;
  q->final_x_home_req_id = 0u;
  q->step_enter_ms = HAL_GetTick();
  q->deadline_ms = q->step_enter_ms + SEQ_FINAL_SAFE_TIMEOUT_MS;
  q->final_x_submit_ms = q->step_enter_ms + SEQ_FINAL_HOME_SUBMIT_DELAY_MS;
  q->final_z_home_retry_ms = q->step_enter_ms;
  q->final_x_home_retry_ms = q->step_enter_ms;
  q->next_cmd_retry_ms = q->step_enter_ms;
  q->next_poll_ms = q->step_enter_ms;
  q->final_z_next_poll_ms = q->step_enter_ms;
  q->final_x_next_poll_ms = q->step_enter_ms;
  wf_outputs_stop_and_report();
  wf_emit_event("SEQ", "FINAL_SAFE START");
  q->step = SEQ_STEP_FINAL_SAFE_WAIT;
}

static void sequence_task(void)
{
  sequence_flow_t *q = &s_wf.seq;

  if (q == NULL || !q->active) {
    wf_reset_all();
    return;
  }

  switch (q->step) {
    case SEQ_STEP_DR_START:
      seq_start_drain_step(q);
      break;

    case SEQ_STEP_DR_WAIT:
      seq_run_wait_step(q, drain_task, SEQ_STEP_BFILL_START);
      break;

    case SEQ_STEP_BFILL_START:
      seq_start_bfill_step(q);
      break;

    case SEQ_STEP_BFILL_WAIT:
      seq_run_wait_step(q, bfill_task, seq_step_after_bfill());
      break;

    case SEQ_STEP_SOAK_START:
      seq_start_soak_step(q);
      break;

    case SEQ_STEP_SOAK_WAIT:
      seq_run_wait_step(q, soak_task, seq_step_after_soak());
      break;

    case SEQ_STEP_PRE_SHAKE_SYNC:
      seq_pre_shake_sync_step(q);
      break;

    case SEQ_STEP_SHAKE_START:
      seq_start_shake_step(q);
      break;

    case SEQ_STEP_SHAKE_WAIT:
      seq_run_wait_step(q, shake_task, SEQ_STEP_PRE_BASP_SYNC);
      break;

    case SEQ_STEP_PRE_BASP_SYNC:
      seq_pre_basp_sync_step(q);
      break;

    case SEQ_STEP_BASP_START:
      seq_start_basp_step(q);
      break;

    case SEQ_STEP_BASP_WAIT:
      seq_run_wait_step(q, basp_task, SEQ_STEP_NEXT_CYCLE_CHECK);
      break;

    case SEQ_STEP_NEXT_CYCLE_CHECK:
      seq_next_cycle_or_final(q);
      break;

    case SEQ_STEP_FINAL_SAFE_START:
      seq_start_final_safe_step(q);
      break;

    case SEQ_STEP_FINAL_SAFE_WAIT:
      sequence_final_safe_task();
      break;

    case SEQ_STEP_DONE:
      wf_outputs_stop_and_report();
      wf_emit_event("SEQ", "DONE");
      wf_reset_all();
      break;

    case SEQ_STEP_ERROR:
    case SEQ_STEP_IDLE:
    default:
      wf_abort_current("SEQFRAME");
      break;
  }
}


void APP_Workflow_Init(void)
{
  wf_load_config_from_params();
  memset(&s_bfill_plan, 0, sizeof(s_bfill_plan));
  memset(&s_basp_plan, 0, sizeof(s_basp_plan));
  wf_reset_all();
}

void APP_Workflow_ClearState(void)
{
  wf_reset_all();
}

void APP_Workflow_Task(void)
{
  if (s_wf.paused != 0u) {
    wf_pause_stop_task();
    return;
  }

  switch (s_wf.kind) {
    case WF_KIND_DRAIN:
      drain_task();
      break;
    case WF_KIND_ROW_WASH:
      if (row_task(&s_wf.row) == 1u && s_wf.kind == WF_KIND_ROW_WASH) {
        wf_reset_all();
      }
      break;
    case WF_KIND_PLATE_WASH:
      plate_task();
      break;
    case WF_KIND_SHAKE:
      shake_task();
      break;
    case WF_KIND_SOAK:
      soak_task();
      break;
    case WF_KIND_BATCH_FILL:
      bfill_task();
      break;
    case WF_KIND_BATCH_ASPIRATE:
      basp_task();
      break;
    case WF_KIND_SEQUENCE:
      sequence_task();
      break;
    case WF_KIND_ABORT_STOP:
      abort_stop_task();
      break;
    case WF_KIND_NONE:
    default:
      break;
  }
}
