#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  ST_BOOT = 0,
  ST_IDLE,
  ST_HOMING,
  ST_READY,
  ST_RUNNING,
  ST_PAUSED,
  ST_FAULT,
  ST_MAINT
} app_state_t;

typedef enum {
  EVT_NONE = 0,
  EVT_START,
  EVT_STOP,
  EVT_PAUSE,
  EVT_RESUME,
  EVT_FULLWATER,
  EVT_CLEAR_FAULT,
  EVT_HOME,
  EVT_HOME_DONE
} app_evt_t;

typedef struct {
  app_state_t st;
  uint32_t ms;
  uint8_t fault_fullwater;
} app_ctx_t;

void APP_FSM_Init(app_ctx_t *ctx);
void APP_FSM_Tick1ms(app_ctx_t *ctx);
void APP_FSM_OnEvent(app_ctx_t *ctx, app_evt_t e);

#ifdef __cplusplus
}
#endif
