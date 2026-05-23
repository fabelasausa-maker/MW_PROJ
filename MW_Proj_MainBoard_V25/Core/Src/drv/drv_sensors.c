#include "drv/drv_sensors.h"
#include "bsp/bsp_board.h"

static sensors_t s_last = {0};

static uint8_t db2(uint8_t prev, uint8_t now, uint8_t *cnt){
  if(now != prev){
    if((*cnt) < 2u) (*cnt)++;
    if((*cnt) >= 2u){ *cnt = 0u; return now; }
  }else{
    *cnt = 0u;
  }
  return prev;
}

void Sensors_Init(void){
  s_last.fullwater = 0u;
  s_last.pe1 = 0u;
  s_last.pe2 = 0u;
  s_last.pe3 = 0u;
}

void Sensors_Poll10ms(sensors_t *out){
  static uint8_t c_fw=0,c1=0,c2=0,c3=0;
  static uint8_t fw=0,p1=0,p2=0,p3=0;

  uint8_t fw_now = BSP_FullWater_IsAsserted();
  uint8_t p1_now = BSP_PE_IsAsserted(BSP_PE1_GetRaw());
  uint8_t p2_now = BSP_PE_IsAsserted(BSP_PE2_GetRaw());
  uint8_t p3_now = BSP_PE_IsAsserted(BSP_PE3_GetRaw());

  fw = db2(fw, fw_now, &c_fw);
  p1 = db2(p1, p1_now, &c1);
  p2 = db2(p2, p2_now, &c2);
  p3 = db2(p3, p3_now, &c3);

  s_last.fullwater = fw;
  s_last.pe1 = p1;
  s_last.pe2 = p2;
  s_last.pe3 = p3;

  if(out){
    *out = s_last;
  }
}

const sensors_t* Sensors_GetLatest(void){
  return &s_last;
}

uint8_t Sensors_GetFullWater(void){ return s_last.fullwater; }
uint8_t Sensors_GetPE1(void){ return s_last.pe1; }
uint8_t Sensors_GetPE2(void){ return s_last.pe2; }
uint8_t Sensors_GetPE3(void){ return s_last.pe3; }
