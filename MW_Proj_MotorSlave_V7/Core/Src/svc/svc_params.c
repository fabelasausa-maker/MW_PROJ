/* 兼容占位文件：保留参数接口供共享代码编译使用，但当前从板没有运行时参数存储。 */

#include "svc/svc_params.h"
static motion_calib_t g_cal = {0};
static motion_limits_t g_lim = {0};
void PARAM_Init(void){}
const motion_calib_t* PARAM_Calib(void){return &g_cal;}
const motion_limits_t* PARAM_LimitsA(void){return &g_lim;}
void PARAM_SetStepsPer95(uint32_t steps){(void)steps;}
