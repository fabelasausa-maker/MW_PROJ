#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  APP_EVT_NONE = 0,

  /* 轴控制 */
  APP_EVT_CMD_SET_X_EN,       /* arg: 0/1 */
  APP_EVT_CMD_SET_Z_EN,       /* arg: 0/1 */
  APP_EVT_CMD_SET_X_DIR,      /* arg: 0/1 */
  APP_EVT_CMD_SET_Z_DIR,      /* arg: 0/1 */
  APP_EVT_CMD_MOVE_X_UNITS,   /* arg: 单位数，当前 1 单位 = 9.5mm 标定 */
  APP_EVT_CMD_MOVE_Z_UNITS,   /* arg: 单位数，当前与 X 共用同一标定 */
  APP_EVT_CMD_SET_X_FREQ,     /* arg: Hz，默认用于 SX */
  APP_EVT_CMD_SET_Z_FREQ,     /* arg: Hz，默认用于 SZ */

  /* 急停：立即停止电机/泵并清空队列 */
  APP_EVT_CMD_ABORT_ALL,      /* arg: 0 */

  /* 阀选择：0=全关，1/2/3=对应阀 */
  APP_EVT_CMD_VALVE_SEL,      /* arg: 0/1/2/3 */

  /* 泵开关 */
  APP_EVT_CMD_P1_CTRL,        /* arg: 0/1 -> M1 */
  APP_EVT_CMD_P2_CTRL,        /* arg: 0/1 -> M2 */

  /* 泵定时运行（10ms tick） */
  APP_EVT_CMD_P1_RUN_TICKS,   /* arg: ticks -> M1 */
  APP_EVT_CMD_P2_RUN_TICKS,   /* arg: ticks -> M2 */

  /* 泵占空比设置，内部单位 0~1000 */
  APP_EVT_CMD_P1_SET_DUTY,    /* arg: duty_0_1000 */
  APP_EVT_CMD_P2_SET_DUTY,    /* arg: duty_0_1000 */

} app_event_id_t;

typedef struct {
  app_event_id_t id;
  uint32_t arg;
} app_event_t;

void APPQ_Init(void);
uint8_t APPQ_Push(app_event_t e);  /* 1=ok, 0=full */
uint8_t APPQ_Pop(app_event_t *e);  /* 1=ok, 0=empty */
uint8_t APPQ_Peek(app_event_t *e); /* 1=ok, 0=empty（不出队） */
void    APPQ_Clear(void);
uint8_t APPQ_Count(void);

#ifdef __cplusplus
}
#endif
