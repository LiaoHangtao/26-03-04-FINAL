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
#include "stm32f1xx_hal.h"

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
#define Alarm_LED1_Pin GPIO_PIN_13
#define Alarm_LED1_GPIO_Port GPIOC
#define Alarm_LED2_Pin GPIO_PIN_14
#define Alarm_LED2_GPIO_Port GPIOC
#define Alarm_buzzer_Pin GPIO_PIN_15
#define Alarm_buzzer_GPIO_Port GPIOC
#define ADC_Pin GPIO_PIN_0
#define ADC_GPIO_Port GPIOA
#define ADCA1_Pin GPIO_PIN_1
#define ADCA1_GPIO_Port GPIOA
#define ADCA2_Pin GPIO_PIN_2
#define ADCA2_GPIO_Port GPIOA
#define ADCA3_Pin GPIO_PIN_3
#define ADCA3_GPIO_Port GPIOA
#define ADCA4_Pin GPIO_PIN_4
#define ADCA4_GPIO_Port GPIOA
#define ADCA5_Pin GPIO_PIN_5
#define ADCA5_GPIO_Port GPIOA
#define ADCA6_Pin GPIO_PIN_6
#define ADCA6_GPIO_Port GPIOA
#define ADCA7_Pin GPIO_PIN_7
#define ADCA7_GPIO_Port GPIOA
#define Alarm_LED3_Pin GPIO_PIN_0
#define Alarm_LED3_GPIO_Port GPIOB
#define STBY_Pin GPIO_PIN_1
#define STBY_GPIO_Port GPIOB
#define Alarm_LED4_Pin GPIO_PIN_2
#define Alarm_LED4_GPIO_Port GPIOB
#define CSB1_Accel_Pin GPIO_PIN_12
#define CSB1_Accel_GPIO_Port GPIOB
#define CSB2_Gyro_Pin GPIO_PIN_8
#define CSB2_Gyro_GPIO_Port GPIOA
#define Motor_AIN2_Pin GPIO_PIN_9
#define Motor_AIN2_GPIO_Port GPIOA
#define Motor_AIN1_Pin GPIO_PIN_10
#define Motor_AIN1_GPIO_Port GPIOA
#define Motor_BIN1_Pin GPIO_PIN_11
#define Motor_BIN1_GPIO_Port GPIOA
#define Motor_BIN2_Pin GPIO_PIN_12
#define Motor_BIN2_GPIO_Port GPIOA
#define Encoder2_A_Pin GPIO_PIN_15
#define Encoder2_A_GPIO_Port GPIOA
#define Encoder2_B_Pin GPIO_PIN_3
#define Encoder2_B_GPIO_Port GPIOB
#define Encoder1_A_Pin GPIO_PIN_4
#define Encoder1_A_GPIO_Port GPIOB
#define Encoder1_B_Pin GPIO_PIN_5
#define Encoder1_B_GPIO_Port GPIOB
#define PWMA_Pin GPIO_PIN_8
#define PWMA_GPIO_Port GPIOB
#define PWMB_Pin GPIO_PIN_9
#define PWMB_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
