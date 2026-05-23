#include "app/app.h"
#include "app/app_cmd.h"
#include "drv/drv_stepper.h"

#define LED_BOOT_BLINK_MS      3000u
#define LED_BLINK_PERIOD_MS    250u
#define LED_RUN_BLINK_MS       300u
#define LED_FAULT_BLINK_MS     80u

static uint32_t s_led_tick = 0u;
static uint8_t s_led_level = 0u;
static void led_write(uint8_t on)
{
  s_led_level = on ? 1u : 0u;
  HAL_GPIO_WritePin(LED_DBG_GPIO_Port, LED_DBG_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void led_toggle(void)
{
  led_write((uint8_t)!s_led_level);
}

static uint8_t motor_is_active(void)
{
  const motor_state_t *m = Motor_GetState();

  return (m->state == MOTOR_STATE_CONTINUOUS ||
          m->state == MOTOR_STATE_MOVE ||
          m->state == MOTOR_STATE_HOMING ||
          m->state == MOTOR_STATE_SHAKE) ? 1u : 0u;
}

void APP_Init(void)
{
  Motor_Init();
  CMD_Init();
  CMD_ReportBoot();
  led_write(0u);
}

void APP_Tick1ms(void)
{
  uint8_t active;

  Motor_Tick1ms();
  active = motor_is_active();

  s_led_tick++;
  if (Motor_GetState()->fault != MOTOR_FAULT_NONE || Motor_IsSlipSlowdownActive()) {
    if ((s_led_tick % LED_FAULT_BLINK_MS) == 0u) {
      led_toggle();
    }
  } else if (active) {
    if ((s_led_tick % LED_RUN_BLINK_MS) == 0u) {
      led_toggle();
    }
  } else if (s_led_tick <= LED_BOOT_BLINK_MS) {
    if ((s_led_tick % LED_BLINK_PERIOD_MS) == 0u) {
      led_toggle();
    }
  } else {
    led_write(0u);
  }
}

void APP_Loop(void)
{
  CMD_Poll();
  Motor_TaskBackground();
}
