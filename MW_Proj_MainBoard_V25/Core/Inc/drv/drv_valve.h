#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  VALVE_CH1 = 1,
  VALVE_CH2 = 2,
  VALVE_CH3 = 3
} valve_ch_t;

void Valve_Init(void);
void Valve_AllOff(void);
void Valve_Set(valve_ch_t ch, uint8_t on);
uint8_t Valve_GetState(valve_ch_t ch);

#ifdef __cplusplus
}
#endif
