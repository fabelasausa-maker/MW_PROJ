#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t z_major10;          /* 洗板工作高度，单位 0.1 */
  uint8_t  feed_pct;           /* 进水泵占空比 0~100 */
  uint16_t feed_time_t10;      /* 进水时间，单位 0.1s */
  uint8_t  waste_pct;          /* 废水泵占空比 0~100 */
  uint16_t waste_time_t10;     /* 废水时间，单位 0.1s */
  uint16_t z_return_major10;   /* 回退高度，单位 0.1 */
} app_row_wash_cfg_t;

typedef struct {
  int32_t  x_start_mm10;
  uint16_t step_even_mm10;
  uint16_t step_odd_mm10;
} app_plate_layout_cfg_t;

typedef struct {
  uint16_t amp_mm10;            /* 振板幅度，单位 0.1mm，以当前位置为中心做机械正负向摆动 */
  uint32_t speed_hz;            /* 振板时临时下发给 X 轴的巡航频率 */
  uint16_t shake_time_t10;      /* 振板总时间，单位 0.1s */
  uint16_t settle_time_t10;     /* 振后稳定等待，单位 0.1s */
} app_shake_cfg_t;

typedef struct {
  uint16_t soak_time_t10;       /* 浸泡时间，单位 0.1s */
  uint16_t z_safe_major10;      /* 兼容旧配置字段；SO/SK 默认固定使用 ZP3.0 */
} app_soak_cfg_t;


typedef struct {
  uint16_t x_target_mm10;       /* DR X 目标位置，单位 0.1mm */
  uint16_t z_work_mm10;         /* DR Z 工作位置，单位 0.1mm */
  uint8_t  valve_index;         /* DR 使用阀号，1~3 */
  uint8_t  feed_pct;            /* DR 进水泵占空比 0~100 */
  uint8_t  waste_pct;           /* DR 废液泵占空比 0~100；DRC 第 6 个参数可选 */
  uint16_t feed_time_t10;       /* DR 进水泵运行时间，单位 0.1s */
} app_drain_cfg_t;

typedef struct {
  uint8_t valid;
  char     layout_code[4];      /* A8=8针/12行，A12=12针/8行；兼容旧 A1/A2 */
  uint16_t rowmask;             /* 行位掩码：A8 支持 bit0~bit11，A12 支持 bit0~bit7 */
  uint16_t ul_per_hole;         /* 每孔目标加液量，单位 uL */
  uint8_t  liquid_id;           /* 清洗液编号，0/1/2 对应 V1/V2/V3 */
  uint8_t  row_count;           /* 解析出的有效行数 */
  uint8_t  rows[12];            /* 0=A, 1=B ... 11=L */
  int32_t  x_targets_mm10[12];  /* 每一行对应的 X 绝对目标，单位 0.1mm */
  uint16_t z_target_major10;    /* BFILL加液高度，按手动ZPM口径；145对应ZPM145.0 */
  uint8_t  pump_pct;            /* 加液泵占空比 */
  uint16_t fill_time_t10;       /* 实际加液时间，单位0.1s；新版BFILL按2倍目标液量换算 */
  uint8_t  overflow_mode;       /* 0=普通表驱动；1=>400uL：ZPM45+P100 流量时间 */
} app_batch_fill_plan_t;

typedef struct {
  uint8_t  valid;
  char     layout_code[4];      /* A8=8针/12行，A12=12针/8行；兼容旧 A1/A2 */
  uint16_t rowmask;             /* 行位掩码：A8 支持 bit0~bit11，A12 支持 bit0~bit7 */
  uint8_t  mode;                /* 0=单点吸，1=双点吸，2=三点吸 */
  uint16_t point_time_s;        /* 每个吸液点的吸液时间，单位 s */
  uint8_t  row_count;           /* 解析出的有效行数 */
  uint8_t  rows[12];            /* 0=A, 1=B ... 11=L */
  uint8_t  point_count;         /* 每行吸液点数：1/2/3 */
  int32_t  x_targets_mm10[12][3]; /* 每行每点的 X 绝对目标，单位 0.1mm */
  uint16_t z_safe_major10;      /* 跨行安全高度，默认 ZPM30 */
  uint16_t z_shift_major10;     /* 同孔点位切换高度，默认 ZPM135 */
  uint16_t z_asp_major10;       /* 吸液高度，默认 ZPM148 */
} app_batch_aspirate_plan_t;


typedef struct {
  uint8_t  valid;               /* 1=最近一次 SEQ 参数已通过解析和基础校验 */
  char     layout_code[4];      /* A8=8针/12行，A12=12针/8行 */
  uint16_t rowmask;             /* 行位掩码：A8 支持 bit0~bit11，A12 支持 bit0~bit7 */
  uint16_t ul_per_hole;         /* 每孔目标加液量，单位 uL */
  uint8_t  liquid_id;           /* 清洗液编号，0/1/2 对应 V1/V2/V3 */
  uint8_t  clean_mode;          /* 清洗方式：0浸泡，1振板，2浸+振 */
  uint16_t soak_time_s;         /* 每轮整体浸泡时间，单位 s */
  uint8_t  shake_level;         /* 振板档位：0弱/1中/2强 */
  uint8_t  asp_mode;            /* 吸液模式：0单点，1双点，2三点 */
  uint16_t asp_time_s;          /* 每个吸液点吸液时间，单位 s */
  uint8_t  cycles;              /* 洗板次数：DR只执行一次，BFILL/SO/SK/BASP循环执行 */
} app_seq_cfg_t;

typedef struct {
  uint32_t init_reports;
  uint32_t state_change_reports;
  uint32_t boot_home_cmds;
  uint32_t recovery_cmds;
  uint32_t auto_home_cancel_count;
  uint32_t axis_offline_count;
  uint32_t waste_full_trip_count;
} app_diag_t;

void APP_Init(void);
void APP_Loop(void);
void APP_Tick1ms(void);
void APP_CancelAutoHome(void);
int APP_RequestXHomeSafe(void);
int APP_RequestDrain(void);
uint8_t APP_IsDrainActive(void);
void APP_AbortDrain(const char *reason);
uint8_t APP_IsWorkflowActive(void);
uint8_t APP_IsWorkflowPaused(void);
int APP_WorkflowPause(void);
int APP_WorkflowResume(void);
int APP_WorkflowStop(void);
void APP_WorkflowFormatStatus(char *buf, uint16_t len);
void APP_AbortWorkflow(const char *reason);
int APP_SetRowWashConfig(const app_row_wash_cfg_t *cfg);
const app_row_wash_cfg_t* APP_GetRowWashConfig(void);
int APP_SetPlateLayoutConfig(const char *layout_code, const app_plate_layout_cfg_t *cfg);
int APP_GetPlateLayoutConfig(const char *layout_code, app_plate_layout_cfg_t *cfg);
int APP_SetShakeConfig(const app_shake_cfg_t *cfg);
const app_shake_cfg_t* APP_GetShakeConfig(void);
int APP_SetShakeLevelConfig(uint8_t level, const app_shake_cfg_t *cfg);
const app_shake_cfg_t* APP_GetShakeLevelConfig(uint8_t level);
int APP_SetSoakConfig(const app_soak_cfg_t *cfg);
const app_soak_cfg_t* APP_GetSoakConfig(void);
int APP_SetDrainConfig(const app_drain_cfg_t *cfg);
const app_drain_cfg_t* APP_GetDrainConfig(void);
int APP_RequestRowWash(void);
int APP_RequestPlateWash(const char *layout_code, uint8_t rows, uint8_t loops);
int APP_RequestShake(uint8_t level);
int APP_RequestSoak(uint16_t soak_time_t10);
uint8_t APP_IsSoakActive(void);
int APP_RequestBatchFill(const char *layout_code, uint16_t rowmask, uint16_t ul_per_hole, uint8_t liquid_id);
const app_batch_fill_plan_t* APP_GetBatchFillPlan(void);
int APP_RequestBatchAspirate(const char *layout_code, uint16_t rowmask, uint8_t mode, uint16_t point_time_s);
const app_batch_aspirate_plan_t* APP_GetBatchAspiratePlan(void);
int APP_RequestSequence(const app_seq_cfg_t *cfg);
const app_seq_cfg_t* APP_GetSequenceConfig(void);
void APP_RequestAxisZeroHomeLatch(uint8_t addr);
void APP_CancelAxisZeroHomeLatch(uint8_t addr);
uint8_t APP_AxisIsEffectivelyHomed(uint8_t addr);
const app_diag_t* APP_GetDiag(void);
void APP_ClearDiag(void);

/* 内部流程引擎：当前用于自动排液流程 DR。 */
void APP_Workflow_Init(void);
void APP_Workflow_Task(void);
void APP_Workflow_ClearState(void);

#ifdef __cplusplus
}
#endif
