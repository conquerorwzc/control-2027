/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
/* ==== 飞镖控制板 V1.2 (STM32F405RGT6) 实际使用的引脚 ==== */
#define IMU_CS_Pin GPIO_PIN_12           /* SPI2_NSS -> ICM-42688-P CS */
#define IMU_CS_GPIO_Port GPIOB
#define IMU_INT1_Pin GPIO_PIN_0          /* ICM-42688-P INT1 */
#define IMU_INT1_GPIO_Port GPIOB
#define IMU_INT2_Pin GPIO_PIN_1          /* ICM-42688-P INT2 */
#define IMU_INT2_GPIO_Port GPIOB
#define HEAD_CTRL_Pin GPIO_PIN_3         /* PB3 HeadControl -> H1 pin1, 直接送到镖头 */
#define HEAD_CTRL_GPIO_Port GPIOB
#define BJT_CTRL_Pin GPIO_PIN_5          /* PB5 BJT_Control -> 拉低 Q1(AO3401) 栅极, 给镖头供 Vhead(+5V) */
#define BJT_CTRL_GPIO_Port GPIOB

/* ==== 以下为 C 板(STM32F407IGHx) 遗留定义 ====
 * 飞镖板没有这些端口/器件, 仅用于让未被调用的 CubeMX 初始化代码保持可编译。
 * 新代码请不要使用。 */
#define MAG_RST_Pin GPIO_PIN_6
#define MAG_RST_GPIO_Port GPIOG
#define IMU_TEMP_Pin GPIO_PIN_6
#define IMU_TEMP_GPIO_Port GPIOF
#define LED_R_Pin GPIO_PIN_12
#define LED_R_GPIO_Port GPIOH
#define INT_MAG_Pin GPIO_PIN_3
#define INT_MAG_GPIO_Port GPIOG
#define INT_MAG_EXTI_IRQn EXTI3_IRQn
#define LED_G_Pin GPIO_PIN_11
#define LED_G_GPIO_Port GPIOH
#define LED_B_Pin GPIO_PIN_10
#define LED_B_GPIO_Port GPIOH
#define BUZZER_Pin GPIO_PIN_14
#define BUZZER_GPIO_Port GPIOD
#define KEY_Pin GPIO_PIN_0
#define KEY_GPIO_Port GPIOA
#define ACC_CS_Pin GPIO_PIN_4
#define ACC_CS_GPIO_Port GPIOA
#define INT_ACC_Pin GPIO_PIN_4
#define INT_ACC_GPIO_Port GPIOC
#define INT_ACC_EXTI_IRQn EXTI4_IRQn
#define INT_GYRO_Pin GPIO_PIN_5
#define INT_GYRO_GPIO_Port GPIOC
#define INT_GYRO_EXTI_IRQn EXTI9_5_IRQn
#define SERVO_Pin GPIO_PIN_9
#define SERVO_GPIO_Port GPIOE
#define GYRO_CS_Pin GPIO_PIN_0
#define GYRO_CS_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
