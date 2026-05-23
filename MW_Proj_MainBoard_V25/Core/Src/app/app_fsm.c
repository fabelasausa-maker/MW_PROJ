#include "app/app_fsm.h"
#include "bsp/bsp_board.h"
#include "drv/drv_valve.h"
#include "drv/drv_stepper.h"

static void enter_fault(app_ctx_t *ctx){
  ctx->st = ST_FAULT;
  Valve_AllOff();
  Stepper_Abort(AXIS_A);
  Stepper_Abort(AXIS_P);
  BSP_OutWater_Set(0);
}

void APP_FSM_Init(app_ctx_t *ctx){
  ctx->st = ST_BOOT;
  ctx->ms = 0;
  ctx->fault_fullwater = 0;
  ctx->st = ST_IDLE;
}

void APP_FSM_Tick1ms(app_ctx_t *ctx){
  ctx->ms++;
}

void APP_FSM_OnEvent(app_ctx_t *ctx, app_evt_t e){
  switch(ctx->st){
    case ST_IDLE:
      if(e==EVT_FULLWATER){ ctx->fault_fullwater = 1; enter_fault(ctx); }
      else if(e==EVT_HOME){ ctx->st = ST_HOMING; }
      else if(e==EVT_START){ ctx->st = ST_RUNNING; }
      break;

    case ST_HOMING:
      if(e==EVT_HOME_DONE){ ctx->st = ST_READY; }
      if(e==EVT_FULLWATER){ ctx->fault_fullwater = 1; enter_fault(ctx); }
      break;

    case ST_READY:
      if(e==EVT_START){ ctx->st = ST_RUNNING; }
      if(e==EVT_FULLWATER){ ctx->fault_fullwater = 1; enter_fault(ctx); }
      break;

    case ST_RUNNING:
      if(e==EVT_STOP){ ctx->st = ST_IDLE; }
      if(e==EVT_PAUSE){ ctx->st = ST_PAUSED; }
      if(e==EVT_FULLWATER){ ctx->fault_fullwater = 1; enter_fault(ctx); }
      break;

    case ST_PAUSED:
      if(e==EVT_RESUME){ ctx->st = ST_RUNNING; }
      if(e==EVT_STOP){ ctx->st = ST_IDLE; }
      if(e==EVT_FULLWATER){ ctx->fault_fullwater = 1; enter_fault(ctx); }
      break;

    case ST_FAULT:
      if(e==EVT_CLEAR_FAULT){
        ctx->fault_fullwater = 0;
        ctx->st = ST_IDLE;
      }
      break;

    default:
      break;
  }
}
