#pragma once
#include <stdint.h>
#include "app/app.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PARAM_X_TABLE_SIZE  12u

typedef struct {
  uint32_t steps_per_9_5;
} motion_calib_t;

typedef struct {
  uint32_t v_min;
  uint32_t v_max;
  uint32_t acc;
  uint32_t dec;
} motion_limits_t;

/* 参数模块：
 * 1) 上电从 Flash 最后一页读取主板参数；
 * 2) 参数变更后先标记 dirty，再在后台延时写回，避免一条命令擦写一次；
 * 3) 当前持久化内容：steps_per_9_5、LimitsA、X 表位表。 */
void PARAM_Init(void);
void PARAM_Task(void);
const motion_calib_t* PARAM_Calib(void);
const motion_limits_t* PARAM_LimitsA(void);
void PARAM_SetStepsPer95(uint32_t steps);
uint8_t PARAM_WasLoadedFromFlash(void);
uint8_t PARAM_IsDirty(void);
uint32_t PARAM_GetSaveDelayMs(void);
uint32_t PARAM_GetSaveRemainingMs(void);
uint32_t PARAM_GetFlashAddr(void);
int PARAM_SaveNow(void);

uint8_t PARAM_XTableSize(void);
uint8_t PARAM_XTableIsValid(uint8_t index);
int PARAM_XTableGet(uint8_t index, int32_t *steps);
int PARAM_XTableSet(uint8_t index, int32_t steps);
int PARAM_GetRowWashConfig(app_row_wash_cfg_t *cfg);
int PARAM_SetRowWashConfig(const app_row_wash_cfg_t *cfg);
int PARAM_GetPlateLayout(uint8_t index, app_plate_layout_cfg_t *cfg);
int PARAM_SetPlateLayout(uint8_t index, const app_plate_layout_cfg_t *cfg);
int PARAM_GetShakeConfig(app_shake_cfg_t *cfg);
int PARAM_SetShakeConfig(const app_shake_cfg_t *cfg);
int PARAM_GetSoakConfig(app_soak_cfg_t *cfg);
int PARAM_SetSoakConfig(const app_soak_cfg_t *cfg);
int PARAM_GetDrainConfig(app_drain_cfg_t *cfg);
int PARAM_SetDrainConfig(const app_drain_cfg_t *cfg);

#ifdef __cplusplus
}
#endif
