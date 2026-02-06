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
extern uint16_t holding_registers[50];
extern uint16_t input_registers[50];
extern uint16_t coils[20];
extern uint8_t Inputs_Database[25];
extern uint8_t SLAVEID;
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
#define TX_EN_Pin GPIO_PIN_14
#define TX_EN_GPIO_Port GPIOE
#define ANN_EN_Pin GPIO_PIN_15
#define ANN_EN_GPIO_Port GPIOE
#define BUTTON_Pin GPIO_PIN_12
#define BUTTON_GPIO_Port GPIOB
#define BUTTON1_Pin GPIO_PIN_13
#define BUTTON1_GPIO_Port GPIOB
#define BUTTON2_Pin GPIO_PIN_14
#define BUTTON2_GPIO_Port GPIOB
#define Q8_Pin GPIO_PIN_15
#define Q8_GPIO_Port GPIOB
#define Q16_Pin GPIO_PIN_8
#define Q16_GPIO_Port GPIOD
#define Q7_Pin GPIO_PIN_9
#define Q7_GPIO_Port GPIOD
#define Q15_Pin GPIO_PIN_10
#define Q15_GPIO_Port GPIOD
#define Q6_Pin GPIO_PIN_11
#define Q6_GPIO_Port GPIOD
#define Q14_Pin GPIO_PIN_12
#define Q14_GPIO_Port GPIOD
#define Q5_Pin GPIO_PIN_13
#define Q5_GPIO_Port GPIOD
#define Q13_Pin GPIO_PIN_14
#define Q13_GPIO_Port GPIOD
#define Q4_Pin GPIO_PIN_15
#define Q4_GPIO_Port GPIOD
#define Q3_Pin GPIO_PIN_6
#define Q3_GPIO_Port GPIOC
#define Q2_Pin GPIO_PIN_7
#define Q2_GPIO_Port GPIOC
#define Q12_Pin GPIO_PIN_8
#define Q12_GPIO_Port GPIOC
#define Q11_Pin GPIO_PIN_9
#define Q11_GPIO_Port GPIOC
#define Q1_Pin GPIO_PIN_8
#define Q1_GPIO_Port GPIOA
#define Q10_Pin GPIO_PIN_15
#define Q10_GPIO_Port GPIOA
#define Q9_Pin GPIO_PIN_10
#define Q9_GPIO_Port GPIOC
#define D16_Pin GPIO_PIN_11
#define D16_GPIO_Port GPIOC
#define D15_Pin GPIO_PIN_12
#define D15_GPIO_Port GPIOC
#define D8_Pin GPIO_PIN_0
#define D8_GPIO_Port GPIOD
#define D7_Pin GPIO_PIN_1
#define D7_GPIO_Port GPIOD
#define D14_Pin GPIO_PIN_2
#define D14_GPIO_Port GPIOD
#define D13_Pin GPIO_PIN_3
#define D13_GPIO_Port GPIOD
#define D6_Pin GPIO_PIN_4
#define D6_GPIO_Port GPIOD
#define D12_Pin GPIO_PIN_5
#define D12_GPIO_Port GPIOD
#define D5_Pin GPIO_PIN_6
#define D5_GPIO_Port GPIOD
#define D11_Pin GPIO_PIN_7
#define D11_GPIO_Port GPIOD
#define D10_Pin GPIO_PIN_3
#define D10_GPIO_Port GPIOB
#define D4_Pin GPIO_PIN_5
#define D4_GPIO_Port GPIOB
#define D3_Pin GPIO_PIN_8
#define D3_GPIO_Port GPIOB
#define D2_Pin GPIO_PIN_9
#define D2_GPIO_Port GPIOB
#define D1_Pin GPIO_PIN_0
#define D1_GPIO_Port GPIOE
#define D9_Pin GPIO_PIN_1
#define D9_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
