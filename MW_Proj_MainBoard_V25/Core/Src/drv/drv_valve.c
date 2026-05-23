/* 新主板三阀驱动：维护三路阀的当前状态，供液路控制和串口调试读取。 */

#include "drv/drv_valve.h"
#include "bsp/bsp_board.h"

static uint8_t s_v1 = 0u;
static uint8_t s_v2 = 0u;
static uint8_t s_v3 = 0u;

void Valve_Init(void)
{
  Valve_AllOff();
}

void Valve_AllOff(void)
{
  BSP_ValveAll_Off();
  s_v1 = 0u;
  s_v2 = 0u;
  s_v3 = 0u;
}

void Valve_Set(valve_ch_t ch, uint8_t on)
{
  uint8_t v = on ? 1u : 0u;

  switch (ch) {
    case VALVE_CH1:
      BSP_Valve1_Set(v);
      s_v1 = v;
      break;
    case VALVE_CH2:
      BSP_Valve2_Set(v);
      s_v2 = v;
      break;
    case VALVE_CH3:
      BSP_Valve3_Set(v);
      s_v3 = v;
      break;
    default:
      break;
  }
}

uint8_t Valve_GetState(valve_ch_t ch)
{
  switch (ch) {
    case VALVE_CH1: return s_v1;
    case VALVE_CH2: return s_v2;
    case VALVE_CH3: return s_v3;
    default:        return 0u;
  }
}
