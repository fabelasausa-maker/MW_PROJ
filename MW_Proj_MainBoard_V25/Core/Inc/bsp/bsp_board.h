#pragma once
#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 液位极性：1 表示 GPIO 为高时判定触发；0 表示 GPIO 为低时判定触发 */
#ifndef BSP_FULLWATER_ACTIVE_HIGH
#define BSP_FULLWATER_ACTIVE_HIGH 0
#endif

/* FG/光耦类输入极性：当前按高电平有效处理。 */
#ifndef BSP_PE_ACTIVE_HIGH
#define BSP_PE_ACTIVE_HIGH 1
#endif

void BSP_InitSafeState(void);

static inline void BSP_GpioWriteFast(GPIO_TypeDef *port, uint16_t pin, uint8_t high)
{
  port->BSRR = high ? (uint32_t)pin : ((uint32_t)pin << 16u);
}

static inline uint8_t BSP_GpioReadFast(GPIO_TypeDef *port, uint16_t pin)
{
  return ((port->IDR & (uint32_t)pin) != 0u) ? 1u : 0u;
}

static inline void BSP_RunLed_Set(uint8_t on)
{
  BSP_GpioWriteFast(LED4_GPIO_Port, LED4_Pin, on);
}

static inline void BSP_RunLed_Toggle(void)
{
  LED4_GPIO_Port->ODR ^= (uint32_t)LED4_Pin;
}

static inline void BSP_Valve1_Set(uint8_t on)
{
  BSP_GpioWriteFast(VALVE1_GPIO_Port, VALVE1_Pin, on);
}

static inline void BSP_Valve2_Set(uint8_t on)
{
  BSP_GpioWriteFast(VALVE2_GPIO_Port, VALVE2_Pin, on);
}

static inline void BSP_Valve3_Set(uint8_t on)
{
  BSP_GpioWriteFast(VALVE3_GPIO_Port, VALVE3_Pin, on);
}

static inline void BSP_ValveAll_Off(void)
{
  VALVE1_GPIO_Port->BSRR = ((uint32_t)(VALVE1_Pin | VALVE2_Pin | VALVE3_Pin) << 16u);
}

/* 新主板第三路 24V 低边输出复用为出水阀安全态控制。 */
static inline void BSP_OutWater_Set(uint8_t on)
{
  BSP_Valve3_Set(on);
}

/* 旧步进接口仅保留空实现，避免历史遗留模块误触发新主板引脚。 */
static inline void BSP_AxisA_Dir(uint8_t dir)   { (void)dir; }
static inline void BSP_AxisA_EnRaw(uint8_t lv)  { (void)lv; }
static inline void BSP_AxisA_En(uint8_t en)     { (void)en; }
static inline void BSP_AxisP_Dir(uint8_t dir)   { (void)dir; }
static inline void BSP_AxisP_EnRaw(uint8_t lv)  { (void)lv; }
static inline void BSP_AxisP_En(uint8_t en)     { (void)en; }

static inline uint8_t BSP_FullWater_GetRaw(void)
{
  return BSP_GpioReadFast(LIQ_LEVEL_GPIO_Port, LIQ_LEVEL_Pin);
}

static inline uint8_t BSP_FullWater_IsAsserted(void)
{
  uint8_t v = BSP_FullWater_GetRaw();
  return BSP_FULLWATER_ACTIVE_HIGH ? v : (uint8_t)!v;
}

static inline uint8_t BSP_FG_GetRaw(void)
{
  return BSP_GpioReadFast(FG_GPIO_Port, FG_Pin);
}

static inline uint8_t BSP_PE1_GetRaw(void) { return 0u; }
static inline uint8_t BSP_PE2_GetRaw(void) { return 0u; }
static inline uint8_t BSP_PE3_GetRaw(void) { return BSP_FG_GetRaw(); }

static inline uint8_t BSP_PE_IsAsserted(uint8_t raw)
{
  return BSP_PE_ACTIVE_HIGH ? raw : (uint8_t)!raw;
}

#ifdef __cplusplus
}
#endif
