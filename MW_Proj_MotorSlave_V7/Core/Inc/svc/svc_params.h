#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct { uint32_t reserved; } motion_calib_t;
typedef struct { uint32_t reserved; } motion_limits_t;
void PARAM_Init(void);
const motion_calib_t* PARAM_Calib(void);
const motion_limits_t* PARAM_LimitsA(void);
void PARAM_SetStepsPer95(uint32_t steps);
#ifdef __cplusplus
}
#endif
