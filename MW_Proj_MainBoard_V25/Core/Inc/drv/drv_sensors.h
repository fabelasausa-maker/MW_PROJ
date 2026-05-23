#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t fullwater;
  uint8_t pe1, pe2, pe3;
} sensors_t;

void Sensors_Init(void);
void Sensors_Poll10ms(sensors_t *out); // 周期性调用（当前按 10ms）
const sensors_t* Sensors_GetLatest(void); // 获取最近一次消抖后的状态
uint8_t Sensors_GetFullWater(void);       // L1
uint8_t Sensors_GetPE1(void);             // K1
uint8_t Sensors_GetPE2(void);             // K2
uint8_t Sensors_GetPE3(void);             // K3

#ifdef __cplusplus
}
#endif
