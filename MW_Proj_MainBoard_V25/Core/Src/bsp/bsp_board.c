/* 板级安全态：主板上电或复位后，先把阀和出水相关输出拉回安全状态。 */

#include "bsp/bsp_board.h"

void BSP_InitSafeState(void)
{
  BSP_RunLed_Set(0);
  BSP_Valve1_Set(0);
  BSP_Valve2_Set(0);
  BSP_OutWater_Set(0);
}
