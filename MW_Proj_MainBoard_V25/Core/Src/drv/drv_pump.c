#include "drv/drv_pump.h"
#include "tim.h"

/*
 * 新主板泵 PWM：
 * 1. 进水泵 M1 = TIM3_CH1(PA6)；废水泵 M2 = TIM3_CH2(PA7)。
 * 2. 进水泵外部硬件为低电平有效；废水泵外部硬件为高电平有效。
 * 3. 两路都保持 PWM1，占空比命令层统一按 0%~100% 理解。
 * 4. 具体有效电平由 TIM3 各通道极性分别决定：
 *    - CH1 / FEED  = LOW polarity
 *    - CH2 / WASTE = HIGH polarity
 */
#define PUMP_DUTY_MAX         1000u
#define M1_DEFAULT_DUTY_1000  0u
#define M2_DEFAULT_DUTY_1000  0u

typedef struct {
  pump_id_t id;
  uint32_t  channel;
  volatile uint8_t  run;
  volatile uint16_t duty;
  const char *name;
} pump_slot_t;

static pump_slot_t s_pumps[] = {
  { PUMP_M1_FEED,  TIM_CHANNEL_1, 0u, M1_DEFAULT_DUTY_1000, "FEED"  },
  { PUMP_M2_WASTE, TIM_CHANNEL_2, 0u, M2_DEFAULT_DUTY_1000, "WASTE" },
};

static pump_slot_t* pump_slot(pump_id_t id)
{
  uint32_t i;
  for (i = 0u; i < (uint32_t)(sizeof(s_pumps) / sizeof(s_pumps[0])); ++i) {
    if (s_pumps[i].id == id) return &s_pumps[i];
  }
  return NULL;
}

static uint16_t clamp_duty(uint16_t duty_0_1000)
{
  if (duty_0_1000 > PUMP_DUTY_MAX) duty_0_1000 = PUMP_DUTY_MAX;
  return duty_0_1000;
}

static uint16_t duty_to_ccr(uint16_t duty_0_1000)
{
  uint32_t arrp1;
  uint32_t ccr;

  duty_0_1000 = clamp_duty(duty_0_1000);
  arrp1 = (uint32_t)htim3.Instance->ARR + 1u;
  ccr = (arrp1 * duty_0_1000) / 1000u;
  if (ccr > arrp1) ccr = arrp1;
  return (uint16_t)ccr;
}

const char* Pump_Name(pump_id_t id)
{
  pump_slot_t *slot = pump_slot(id);
  return (slot != NULL) ? slot->name : "UNKNOWN";
}

void Pump_Init(void)
{
  uint32_t i;
  for (i = 0u; i < (uint32_t)(sizeof(s_pumps) / sizeof(s_pumps[0])); ++i) {
    s_pumps[i].run = 0u;
    __HAL_TIM_SET_COMPARE(&htim3, s_pumps[i].channel, 0u);
    HAL_TIM_PWM_Start(&htim3, s_pumps[i].channel);
  }
}

void Pump_StartFixed(pump_id_t id)
{
  pump_slot_t *slot = pump_slot(id);

  if (slot == NULL) return;
  if (slot->duty == 0u) {
    Pump_Stop(id);
    return;
  }

  __HAL_TIM_SET_COMPARE(&htim3, slot->channel, duty_to_ccr(slot->duty));
  slot->run = 1u;
}

void Pump_Start(pump_id_t id)
{
  Pump_StartFixed(id);
}

void Pump_Stop(pump_id_t id)
{
  pump_slot_t *slot = pump_slot(id);
  if (slot == NULL) return;
  __HAL_TIM_SET_COMPARE(&htim3, slot->channel, 0u);
  slot->run = 0u;
}

void Pump_SetDuty(pump_id_t id, uint16_t duty_0_1000)
{
  pump_slot_t *slot = pump_slot(id);
  if (slot == NULL) return;
  slot->duty = clamp_duty(duty_0_1000);
  if (slot->run) {
    if (slot->duty == 0u) Pump_Stop(id);
    else __HAL_TIM_SET_COMPARE(&htim3, slot->channel, duty_to_ccr(slot->duty));
  }
}

void Pump_Task1ms(void)
{
  /* 当前为固定 PWM，无 1ms 周期任务。 */
}

uint8_t Pump_IsRunning(pump_id_t id)
{
  pump_slot_t *slot = pump_slot(id);
  return (slot != NULL) ? slot->run : 0u;
}

uint16_t Pump_GetFixedDuty(pump_id_t id)
{
  pump_slot_t *slot = pump_slot(id);
  return (slot != NULL) ? slot->duty : 0u;
}

uint16_t Pump_GetDuty(pump_id_t id)
{
  return Pump_GetFixedDuty(id);
}

uint16_t Pump_GetAppliedDuty(pump_id_t id)
{
  return Pump_GetFixedDuty(id);
}

uint16_t Pump_GetCompare(pump_id_t id)
{
  pump_slot_t *slot = pump_slot(id);
  if (slot == NULL) return 0u;
  return (uint16_t)__HAL_TIM_GET_COMPARE(&htim3, slot->channel);
}

uint8_t Pump_GetChannelEnabled(pump_id_t id)
{
  return Pump_IsRunning(id);
}
