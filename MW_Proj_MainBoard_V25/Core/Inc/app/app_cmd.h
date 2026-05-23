#pragma once
#include "stm32f1xx_hal.h"
#include "svc/svc_rs485_master.h"
#include "drv/drv_pump.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 新主板当前串口分工：
 * 1. USART2 (PA2/PA3 + PA1 RE/DE) = RS485 电机从板总线
 * 2. USART3 (PB10/PB11, H1 4Pin)   = 本地 ASCII 调试口
 * 3. USART1 (PA9/PA10)             = 串口屏 / HMI 命令口（DMA + IDLE）
 * 4. UART4 当前在这版固件里保留，未承载命令口
 */
void CMD_Init(UART_HandleTypeDef *debug_huart, UART_HandleTypeDef *screen_huart);
void CMD_OnUartIrq(UART_HandleTypeDef *huart);
void CMD_Task(void);

void CMD_ReportInitState(uint8_t level_sw,
                         uint16_t feed_pct,
                         uint8_t feed_run,
                         uint16_t waste_pct,
                         uint8_t waste_run,
                         uint8_t v1,
                         uint8_t v2,
                         uint8_t v3);
void CMD_ReportLevelChange(uint8_t level_sw, uint8_t raw);
void CMD_ReportWasteFullAction(const char *stage, uint8_t level_sw, uint8_t raw);
void CMD_ReportProcEvent(const char *proc, const char *stage);
void CMD_ReportProcAbort(const char *proc, const char *reason);
void CMD_ReportDrainEvent(const char *stage);
void CMD_ReportDrainAbort(const char *reason);
void CMD_ReportPumpState(pump_id_t id, uint16_t pump_pct, uint8_t pump_run, uint16_t compare);
void CMD_ReportValveState(uint8_t v1, uint8_t v2, uint8_t v3);
void CMD_ReportFgState(uint8_t active, uint8_t raw);
void CMD_ReportAxisInit(uint8_t addr, const rs485m_node_cache_t *node);
void CMD_ReportAxisEvent(uint8_t addr, const rs485m_node_cache_t *node);
void CMD_ReportAxisAuto(uint8_t addr, const char *stage);
void CMD_ReportAxisRecovery(uint8_t addr, const char *stage);

#ifdef __cplusplus
}
#endif
