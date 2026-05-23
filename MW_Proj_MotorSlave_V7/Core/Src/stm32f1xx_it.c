#include "main.h"
#include "stm32f1xx_it.h"
#include "app/app.h"
#include "app/app_cmd.h"
#include "drv/drv_stepper.h"
#include "usart.h"

extern UART_HandleTypeDef huart3;

void NMI_Handler(void) { while (1) {} }
void HardFault_Handler(void) { while (1) {} }
void MemManage_Handler(void) { while (1) {} }
void BusFault_Handler(void) { while (1) {} }
void UsageFault_Handler(void) { while (1) {} }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
  HAL_IncTick();
  APP_Tick1ms();
}

void TIM2_IRQHandler(void)
{
  if ((TIM2->SR & TIM_SR_UIF) != 0u) {
    TIM2->SR = (uint16_t)~TIM_SR_UIF;
    Motor_OnTimUpdateIrqFast();
  }
}

void DMA1_Channel2_IRQHandler(void)
{
  if (huart3.hdmatx != NULL) {
    HAL_DMA_IRQHandler(huart3.hdmatx);
  }
}

void USART3_IRQHandler(void)
{
  CMD_OnUartIrq();
}
