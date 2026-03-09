/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <math.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define CS1_ACCEL_Pin GPIO_PIN_4
#define CS1_ACCEL_GPIO_Port GPIOA
#define INT1_ACCEL_Pin GPIO_PIN_4
#define INT1_ACCEL_GPIO_Port GPIOC
#define INT1_GRYO_Pin GPIO_PIN_5
#define INT1_GRYO_GPIO_Port GPIOC
#define RS485_CR_Pin GPIO_PIN_13
#define RS485_CR_GPIO_Port GPIOB
#define CS1_GYRO_Pin GPIO_PIN_0
#define CS1_GYRO_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/**
 * @brief 电机数量
 */
#define MOTOR_COUNT              4

/**
 * @brief 四轮全向移动平台参数
 */
#define ROBOT_RADIUS             0.3f      ///< 机器人中心到轮子的距离 (米)
#define WHEEL_RADIUS             0.0635f   ///< 轮子半径 (米)
#define GEAR_RATIO               19.0f     ///< 电机减速比 19:1
#define RPM_TO_MS                (2.0f * 3.14159f * WHEEL_RADIUS / 60.0f) ///< RPM转换为m/s
#define MS_TO_RPM                ((60.0f / (2.0f * 3.14159f * WHEEL_RADIUS)) * GEAR_RATIO) ///< m/s转换为电机RPM

/**
 * @brief 速度限制参数
 */
#define MAX_LINEAR_ACCELERATION  6.0f      ///< 最大线加速度 (m/s²)
#define MAX_ANGULAR_ACCELERATION 6.0f      ///< 最大角加速度 (rad/s²)
#define MAX_LINEAR_VELOCITY      6.0f      ///< 最大线速度 (m/s)
#define MAX_ANGULAR_VELOCITY     10.0f     ///< 最大角速度 (rad/s)

/**
 * @brief C620电调CAN通信相关ID定义
 */
#define C620_FEEDBACK_ID_BASE    0x201     ///< 反馈报文基础ID (0x201-0x204)
#define C620_CONTROL_ID_1_4      0x200     ///< 控制报文ID (电机1-4)

/**
 * @brief UART控制帧参数
 */
#define UART_RX_BUFFER_SIZE      64        ///< UART接收缓冲区大小
#define CONTROL_FRAME_HEADER     0xAA      ///< 控制帧帧头
#define CONTROL_FRAME_SIZE       35        ///< 控制帧大小(字节): 1B帧头 + 8*4B浮点数 + 2B CRC16

/**
 * @brief RS485方向控制宏
 */
#define RS485_RX_MODE()  HAL_GPIO_WritePin(RS485_CR_GPIO_Port, RS485_CR_Pin, GPIO_PIN_RESET)
#define RS485_TX_MODE()  HAL_GPIO_WritePin(RS485_CR_GPIO_Port, RS485_CR_Pin, GPIO_PIN_SET)

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
