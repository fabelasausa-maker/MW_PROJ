#pragma once
#include "main.h"
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#ifndef BSP_ZERO_ACTIVE_HIGH
#define BSP_ZERO_ACTIVE_HIGH 1
#endif
#ifndef BSP_EN_ACTIVE_LOW
#define BSP_EN_ACTIVE_LOW 1
#endif
void BSP_InitSafeState(void);
static inline uint8_t BSP_ZeroRaw(void)
{
  return ((ZERO_IN_GPIO_Port->IDR & (uint32_t)ZERO_IN_Pin) != 0u) ? 1u : 0u;
}
static inline uint8_t BSP_ZeroActive(void)
{
  uint8_t raw = BSP_ZeroRaw();
  return BSP_ZERO_ACTIVE_HIGH ? raw : (uint8_t)!raw;
}
#ifdef __cplusplus
}
#endif
