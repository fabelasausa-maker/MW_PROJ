#include "drv/drv_stepper.h"
#include "bsp/bsp_board.h"
#include "tim.h"

/*
 * 当前硬件映射（按你最新改线）：
 * - X 轴：PB4 / TIM3_CH1
 * - Z 轴：PB5 / TIM3_CH2
 *
 * 因为 CH1/CH2 共用 TIM3 基频，所以这里采用“单活动轴”策略：
 * 任一时刻只允许一个轴发 STEP 脉冲。这样可以避免 X/Z 互相改频率。
 */
static volatile uint8_t s_busyA = 0u;
static volatile uint8_t s_busyP = 0u;
static volatile int8_t  s_active_axis = -1;   /* -1=空闲，0=X，1=Z */
static volatile uint8_t s_continuous = 0u;    /* 1=连续运行，0=按步数运行 */
static volatile uint32_t s_steps_rem = 0u;
static volatile uint32_t s_active_hz = 0u;
static uint32_t s_move_hz_a = 500u;
static uint32_t s_move_hz_p = 500u;
static stepper_done_cb_t s_done_cb = 0;

static uint32_t tim_clk_hz(void)
{
  return 72000000UL;
}

static uint32_t axis_to_channel(axis_id_t axis)
{
  return (axis == AXIS_A) ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
}

static void axis_enable(axis_id_t axis, uint8_t en)
{
  if(axis == AXIS_A) BSP_AxisA_En(en);
  else               BSP_AxisP_En(en);
}

static void axis_set_dir(axis_id_t axis, uint8_t dir)
{
  if(axis == AXIS_A) BSP_AxisA_Dir(dir);
  else               BSP_AxisP_Dir(dir);
}

static void axis_set_busy(axis_id_t axis, uint8_t busy)
{
  if(axis == AXIS_A) s_busyA = busy;
  else               s_busyP = busy;
}

static void axis_stop_hw(axis_id_t axis)
{
  HAL_TIM_PWM_Stop(&htim3, axis_to_channel(axis));
  axis_enable(axis, 0u);
  axis_set_busy(axis, 0u);
  s_active_hz = 0u;
}

static void step_pwm_set_hz(uint32_t hz)
{
  if(hz < 1u) hz = 1u;
  if(hz > 25000u) hz = 25000u;

  uint32_t clk = tim_clk_hz();
  uint32_t psc = 0u;
  uint32_t arrp1 = clk / hz;

  if(arrp1 < 2u) arrp1 = 2u;

  if(arrp1 > 65535u){
    psc = arrp1 / 65535u;
    if(psc > 65535u) psc = 65535u;
    arrp1 = clk / (hz * (psc + 1u));
    if(arrp1 < 2u) arrp1 = 2u;
    if(arrp1 > 65535u) arrp1 = 65535u;
  }

  htim3.Instance->PSC = (uint16_t)psc;
  htim3.Instance->ARR = (uint16_t)(arrp1 - 1u);
  htim3.Instance->CCR1 = (uint16_t)(arrp1 / 2u);
  htim3.Instance->CCR2 = (uint16_t)(arrp1 / 2u);
  htim3.Instance->EGR = TIM_EGR_UG;
  s_active_hz = clk / ((psc + 1u) * arrp1);
}

uint8_t Stepper_IsBusy(axis_id_t axis)
{
  return (axis == AXIS_A) ? s_busyA : s_busyP;
}

void Stepper_Init(void)
{
  s_busyA = 0u;
  s_busyP = 0u;
  s_active_axis = -1;
  s_continuous = 0u;
  s_steps_rem = 0u;
  s_active_hz = 0u;
  s_move_hz_a = 500u;
  s_move_hz_p = 500u;
  s_done_cb = 0;

  BSP_AxisA_En(0u);
  BSP_AxisP_En(0u);

  HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_2);
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
  __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_UPDATE);

  /*
   * 这里手动打开 TIM3 全局中断，避免 CubeMX 没有勾选 NVIC 时导致计步不生效。
   * 如果你后面再次用 CubeMX 生成，建议也在 NVIC 里把 TIM3 global interrupt 勾上。
   */
  HAL_NVIC_SetPriority(TIM3_IRQn, 1u, 0u);
  HAL_NVIC_EnableIRQ(TIM3_IRQn);
}

int Stepper_StartContinuous(axis_id_t axis, uint8_t dir, uint32_t step_hz)
{
  if(step_hz < 1u) return -2;
  if(s_active_axis >= 0) return -1;

  axis_set_dir(axis, dir);
  axis_enable(axis, 1u);
  step_pwm_set_hz(step_hz);

  s_continuous = 1u;
  s_steps_rem = 0u;
  s_done_cb = 0;
  s_active_axis = (int8_t)axis;
  axis_set_busy(axis, 1u);

  __HAL_TIM_SET_COUNTER(&htim3, 0u);
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
  HAL_TIM_PWM_Start(&htim3, axis_to_channel(axis));
  return 0;
}

void Stepper_Stop(axis_id_t axis)
{
  if(axis == AXIS_A && s_active_axis == AXIS_P) return;
  if(axis == AXIS_P && s_active_axis == AXIS_A) return;

  axis_stop_hw(axis);
  s_active_axis = -1;
  s_continuous = 0u;
  s_steps_rem = 0u;
  s_done_cb = 0;
}

int Stepper_MoveSteps(axis_id_t axis, uint8_t dir, uint32_t steps, const stepper_profile_t *prof, stepper_done_cb_t cb)
{
  uint32_t hz = (axis == AXIS_A) ? s_move_hz_a : s_move_hz_p;

  if(steps == 0u) return -2;
  if(s_active_axis >= 0) return -1;

  if(prof && prof->v_max >= 1u) hz = prof->v_max;

  axis_set_dir(axis, dir);
  axis_enable(axis, 1u);
  step_pwm_set_hz(hz);

  s_continuous = 0u;
  s_steps_rem = steps;
  s_done_cb = cb;
  s_active_axis = (int8_t)axis;
  axis_set_busy(axis, 1u);

  __HAL_TIM_SET_COUNTER(&htim3, 0u);
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
  HAL_TIM_PWM_Start(&htim3, axis_to_channel(axis));
  return 0;
}

void Stepper_Abort(axis_id_t axis)
{
  Stepper_Stop(axis);
}

int Stepper_SetMoveHz(axis_id_t axis, uint32_t hz)
{
  if(hz < 1u || hz > 25000u) return -1;
  if(axis == AXIS_A) s_move_hz_a = hz;
  else               s_move_hz_p = hz;
  return 0;
}

uint32_t Stepper_GetMoveHz(axis_id_t axis)
{
  return (axis == AXIS_A) ? s_move_hz_a : s_move_hz_p;
}

uint32_t Stepper_GetActiveHz(void)
{
  return s_active_hz;
}

void Stepper_Tick1ms(void)
{
  /* 当前版本先保留恒速方案，后续如果要做加减速，再在这里按 1ms 改频率。 */
}

void Stepper_OnTimUpdateIrq(TIM_HandleTypeDef *htim)
{
  axis_id_t axis;

  if(htim == 0 || htim->Instance != TIM3) return;
  if(s_active_axis < 0) return;
  if(s_continuous) return;
  if(s_steps_rem == 0u) return;

  s_steps_rem--;
  if(s_steps_rem != 0u) return;

  axis = (axis_id_t)s_active_axis;
  axis_stop_hw(axis);
  s_active_axis = -1;

  if(s_done_cb){
    stepper_done_cb_t cb = s_done_cb;
    s_done_cb = 0;
    cb(axis);
  }
}
