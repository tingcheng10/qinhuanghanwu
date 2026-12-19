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
#define JOYSTICK_NUM 4

#define JOYSTICK_DEADZONE 5

#define SEND_CYCLE 50u
#define KEY_LEFT1   0u
#define KEY_LEFT2   1u
#define KEY_RIGHT1   2u
#define KEY_RIGHT2   3u
#define KEY_A    4u
#define KEY_B    5u
#define KEY_HOME 6u
#define KEY_CTRL 7u
#define VR1 8u
#define VR2 9u
#define K 1


#define CMD_CONTROL        0x01
#define CMD_CTRL           0x02
#define CMD_MIDST          0x03
#define CMD_PARALLEL_UP    0x04
#define CMD_PARALLEL_DOWN  0x05


#define KEY_NUM 10
#define RC_FRAME_LEN 12

#define S3_V 20
#define S4_V 10
#define WZ_W 50

#define SPEED 80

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

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
