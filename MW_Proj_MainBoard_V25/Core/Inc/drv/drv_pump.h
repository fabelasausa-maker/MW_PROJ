#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 新主板当前启用 2 路泵 PWM：
 * - M1 / PUMP_M1_FEED  = PA6 / TIM3_CH1，进水泵
 * - M2 / PUMP_M2_WASTE = PA7 / TIM3_CH2，废水泵
 * 泵 PWM 外部硬件极性：
 * - 进水泵 M1：低电平有效，低电平导通，高电平关闭。
 * - 废水泵 M2：高电平有效，高电平导通，低电平关闭。
 * 命令层仍统一按 0%~100% 固定占空比方式调速。
 */
typedef enum {
  PUMP_M1_FEED  = 1,
  PUMP_M2_WASTE = 2,
} pump_id_t;

void Pump_Init(void);
void Pump_StartFixed(pump_id_t id);
void Pump_Start(pump_id_t id);
void Pump_Stop(pump_id_t id);
void Pump_SetDuty(pump_id_t id, uint16_t duty_0_1000);
void Pump_Task1ms(void);
const char* Pump_Name(pump_id_t id);

uint8_t  Pump_IsRunning(pump_id_t id);
uint16_t Pump_GetFixedDuty(pump_id_t id);
uint16_t Pump_GetDuty(pump_id_t id);
uint16_t Pump_GetAppliedDuty(pump_id_t id);
uint16_t Pump_GetCompare(pump_id_t id);
uint8_t  Pump_GetChannelEnabled(pump_id_t id);

#ifdef __cplusplus
}
#endif
