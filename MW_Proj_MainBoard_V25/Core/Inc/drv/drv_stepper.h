#pragma once
#include <stdint.h>
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { AXIS_A = 0, AXIS_P = 1 } axis_id_t;

typedef struct {
  uint32_t v_min;   /* step/s */
  uint32_t v_max;   /* step/s */
  uint32_t acc;     /* step/s^2, reserved */
  uint32_t dec;     /* step/s^2, reserved */
} stepper_profile_t;

typedef void (*stepper_done_cb_t)(axis_id_t axis);

void Stepper_Init(void);

/*
 * Legacy module kept only for reference.
 * It is excluded from the MW_Proj build on the new mainboard.
 * On the new board PB5 is LED4, not a stepper TIM channel.
 */
int  Stepper_MoveSteps(axis_id_t axis, uint8_t dir, uint32_t steps, const stepper_profile_t *prof, stepper_done_cb_t cb);
void Stepper_Abort(axis_id_t axis);
void Stepper_Tick1ms(void);
uint8_t Stepper_IsBusy(axis_id_t axis);

int  Stepper_StartContinuous(axis_id_t axis, uint8_t dir, uint32_t step_hz);
void Stepper_Stop(axis_id_t axis);

/* Default STEP frequency used by discrete step commands. */
int      Stepper_SetMoveHz(axis_id_t axis, uint32_t hz);   /* valid range: 1~25000 Hz */
uint32_t Stepper_GetMoveHz(axis_id_t axis);
uint32_t Stepper_GetActiveHz(void);                        /* current TIM3 output base frequency, 0 when idle */

/* TIM3 update ISR entry, called from stm32f1xx_it.c when this legacy module is used. */
void Stepper_OnTimUpdateIrq(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif
