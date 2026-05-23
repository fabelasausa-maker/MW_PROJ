#pragma once
#include <stdint.h>
#include "app/app.h"
#ifdef __cplusplus
extern "C" {
#endif

/* 自动流程引擎。当前承载 DR 排液流程，后续可继续扩展其他工艺流程。 */
void APP_Workflow_Init(void);
void APP_Workflow_Task(void);
void APP_Workflow_ClearState(void);

/* 洗板原语/整板洗板流程。 */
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
uint8_t APP_IsWorkflowActive(void);
uint8_t APP_IsWorkflowPaused(void);
int APP_WorkflowPause(void);
int APP_WorkflowResume(void);
int APP_WorkflowStop(void);
void APP_WorkflowFormatStatus(char *buf, uint16_t len);
void APP_AbortWorkflow(const char *reason);

#ifdef __cplusplus
}
#endif
