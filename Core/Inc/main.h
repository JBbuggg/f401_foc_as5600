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
typedef struct {
    float Kp;
    float Ki;
    float Ts;           // Sampling time (เช่น 0.0001 สำหรับ 10kHz)
    float integral;     // ค่าสะสม Error
    float out_max;      // ขีดจำกัดสูงสุด (มักจะสัมพันธ์กับ Vbus)

} PI_Controller;

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float Ts;           // Sampling time (เช่น 0.0001 สำหรับ 10kHz)
    float integral;     // ค่าสะสม Error
    float out_max;      // ขีดจำกัดสูงสุด (มักจะสัมพันธ์กับ Vbus)
    float last_error;
} PID_Controller;

typedef enum {
	TORQUE_CONTROL_MODE,
	SPEED_CONTROL_MODE,
	POSITION_CONTROL_MODE,
	CAL_ENCODER,
	UNKNOW_CONTROL_MODE
} CONTROL_MODE;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */



/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_Pin GPIO_PIN_13
#define LED_GPIO_Port GPIOC
#define BTN_Pin GPIO_PIN_0
#define BTN_GPIO_Port GPIOA
#define DC_CAL_Pin GPIO_PIN_2
#define DC_CAL_GPIO_Port GPIOB
#define GAIN_Pin GPIO_PIN_10
#define GAIN_GPIO_Port GPIOB
#define M_PWM_Pin GPIO_PIN_12
#define M_PWM_GPIO_Port GPIOB
#define M_OC_Pin GPIO_PIN_13
#define M_OC_GPIO_Port GPIOB
#define OC_ADJ_Pin GPIO_PIN_14
#define OC_ADJ_GPIO_Port GPIOB
#define EN_GATE_Pin GPIO_PIN_15
#define EN_GATE_GPIO_Port GPIOB
#define CAN_CS_Pin GPIO_PIN_15
#define CAN_CS_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
