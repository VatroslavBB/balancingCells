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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Precharge_Fault_Pin GPIO_PIN_13
#define Precharge_Fault_GPIO_Port GPIOC
#define Overcurrent_Fault_Pin GPIO_PIN_15
#define Overcurrent_Fault_GPIO_Port GPIOC
#define SPI2_MOSI_Pin GPIO_PIN_1
#define SPI2_MOSI_GPIO_Port GPIOC
#define Charger_Fault_Pin GPIO_PIN_0
#define Charger_Fault_GPIO_Port GPIOA
#define Current_Sense_30_Pin GPIO_PIN_1
#define Current_Sense_30_GPIO_Port GPIOA
#define Slave_Fault_Pin GPIO_PIN_2
#define Slave_Fault_GPIO_Port GPIOA
#define SPI1_CS_Pin GPIO_PIN_3
#define SPI1_CS_GPIO_Port GPIOA
#define SPI2_CS_Pin GPIO_PIN_4
#define SPI2_CS_GPIO_Port GPIOA
#define MAX22530AWE_INT_Pin GPIO_PIN_4
#define MAX22530AWE_INT_GPIO_Port GPIOC
#define HV_Precharge_Pin GPIO_PIN_5
#define HV_Precharge_GPIO_Port GPIOC
#define AIR_L_Pin GPIO_PIN_0
#define AIR_L_GPIO_Port GPIOB
#define Current_Sense_350_Pin GPIO_PIN_1
#define Current_Sense_350_GPIO_Port GPIOB
#define DualSPI_SCK_Pin GPIO_PIN_2
#define DualSPI_SCK_GPIO_Port GPIOB
#define AIR_H_Pin GPIO_PIN_10
#define AIR_H_GPIO_Port GPIOB
#define Charger_State_Pin GPIO_PIN_12
#define Charger_State_GPIO_Port GPIOB
#define AIR_L_Mech_State_Pin GPIO_PIN_6
#define AIR_L_Mech_State_GPIO_Port GPIOC
#define AIR_H_Mech_State_Pin GPIO_PIN_7
#define AIR_H_Mech_State_GPIO_Port GPIOC
#define LED_Green_Pin GPIO_PIN_8
#define LED_Green_GPIO_Port GPIOC
#define LED_Blue_Pin GPIO_PIN_8
#define LED_Blue_GPIO_Port GPIOA
#define LED_Yellow_Pin GPIO_PIN_9
#define LED_Yellow_GPIO_Port GPIOA
#define BMS_Re_Mech_state_Pin GPIO_PIN_10
#define BMS_Re_Mech_state_GPIO_Port GPIOA
#define Fan_PWM_Pin GPIO_PIN_11
#define Fan_PWM_GPIO_Port GPIOA
#define Precharge_Mech_State_Pin GPIO_PIN_12
#define Precharge_Mech_State_GPIO_Port GPIOA
#define DualSPI_HOLD_Pin GPIO_PIN_12
#define DualSPI_HOLD_GPIO_Port GPIOC
#define DualSPI_NW_Pin GPIO_PIN_7
#define DualSPI_NW_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
