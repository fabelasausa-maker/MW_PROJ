/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

void Error_Handler(void);

/* 实际电机V4电路对应引脚。
 * 电机线序：B2=红、B1=蓝、A1=黑、A2=绿。
 * 坐标方向约定：DIR=0 为逆时针并定义为机械负向；DIR=1 为顺时针并定义为机械正向。 */
#define RS485_REDE_Pin GPIO_PIN_4
#define RS485_REDE_GPIO_Port GPIOA

#define DIP1_Pin GPIO_PIN_2
#define DIP1_GPIO_Port GPIOA
#define DIP2_Pin GPIO_PIN_3
#define DIP2_GPIO_Port GPIOA

#define MS2_Pin GPIO_PIN_5
#define MS2_GPIO_Port GPIOA
#define MS1_Pin GPIO_PIN_6
#define MS1_GPIO_Port GPIOA

#define STEP_Pin GPIO_PIN_11
#define STEP_GPIO_Port GPIOA
#define LED_DBG_Pin GPIO_PIN_12
#define LED_DBG_GPIO_Port GPIOA

#define EN_Pin GPIO_PIN_12
#define EN_GPIO_Port GPIOB
#define DIR_Pin GPIO_PIN_13
#define DIR_GPIO_Port GPIOB
#define ZERO_IN_Pin GPIO_PIN_14
#define ZERO_IN_GPIO_Port GPIOB
#define AS5600_SCL_Pin GPIO_PIN_6
#define AS5600_SCL_GPIO_Port GPIOB
#define AS5600_SDA_Pin GPIO_PIN_7
#define AS5600_SDA_GPIO_Port GPIOB

/* 兼容旧工程残留宏，避免无关文件编译报错 */
#define VALVE1_Pin EN_Pin
#define VALVE1_GPIO_Port EN_GPIO_Port
#define VALVE2_Pin DIR_Pin
#define VALVE2_GPIO_Port DIR_GPIO_Port
#define VALVE3_Pin ZERO_IN_Pin
#define VALVE3_GPIO_Port ZERO_IN_GPIO_Port
#define FULLWATER_IN1_Pin ZERO_IN_Pin
#define FULLWATER_IN1_GPIO_Port ZERO_IN_GPIO_Port
#define EN_A_Pin EN_Pin
#define EN_A_GPIO_Port EN_GPIO_Port
#define DIR_A_Pin DIR_Pin
#define DIR_A_GPIO_Port DIR_GPIO_Port
#define EN_P_Pin EN_Pin
#define EN_P_GPIO_Port EN_GPIO_Port
#define DIR_P_Pin DIR_Pin
#define DIR_P_GPIO_Port DIR_GPIO_Port
#define POS1_Pin ZERO_IN_Pin
#define POS1_GPIO_Port ZERO_IN_GPIO_Port
#define POS2_Pin ZERO_IN_Pin
#define POS2_GPIO_Port ZERO_IN_GPIO_Port
#define POS3_Pin ZERO_IN_Pin
#define POS3_GPIO_Port ZERO_IN_GPIO_Port

#ifdef __cplusplus
}
#endif

#endif
