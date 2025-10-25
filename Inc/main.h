/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2023 STMicroelectronics.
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

#include "stm32f4xx_ll_dma.h"
#include "stm32f4xx_ll_usart.h"
#include "stm32f4xx_ll_rcc.h"
#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_cortex.h"
#include "stm32f4xx_ll_system.h"
#include "stm32f4xx_ll_utils.h"
#include "stm32f4xx_ll_pwr.h"
#include "stm32f4xx_ll_gpio.h"

#include "stm32f4xx_ll_exti.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mytype.h"
#include "can.h"
#include "psk_ps.h"
#include "stdlib.h"
#include "stdio.h"
#include "string.h"
#include "odometer.h"
#include "control.h"
#include "bsp_button.h"
#include "stm32f4xx_it.h"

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
#define CS1_Pin GPIO_PIN_4
#define CS1_GPIO_Port GPIOE
#define rest_Pin GPIO_PIN_7
#define rest_GPIO_Port GPIOI
#define switch_Pin GPIO_PIN_6
#define switch_GPIO_Port GPIOI
#define Q2_Pin GPIO_PIN_9
#define Q2_GPIO_Port GPIOI
#define CS3_Pin GPIO_PIN_0
#define CS3_GPIO_Port GPIOF
#define POWER_L2_Pin GPIO_PIN_3
#define POWER_L2_GPIO_Port GPIOH
#define CS2_Pin GPIO_PIN_1
#define CS2_GPIO_Port GPIOF
#define POWER_R1_Pin GPIO_PIN_4
#define POWER_R1_GPIO_Port GPIOH
#define POWER_R2_Pin GPIO_PIN_5
#define POWER_R2_GPIO_Port GPIOH
#define Q1_Pin GPIO_PIN_10
#define Q1_GPIO_Port GPIOF
#define CS4_Pin GPIO_PIN_2
#define CS4_GPIO_Port GPIOC
#define LeftCrash1_Pin GPIO_PIN_1
#define LeftCrash1_GPIO_Port GPIOA
#define LeftCrash_Pin GPIO_PIN_4
#define LeftCrash_GPIO_Port GPIOA
#define RihtCrash1_Pin GPIO_PIN_2
#define RihtCrash1_GPIO_Port GPIOA
#define RihtCrash_Pin GPIO_PIN_5
#define RihtCrash_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */
    typedef struct
    {
        uint16_t reserve;
        uint16_t my_addr;
        uint16_t other_addr;
    } data_in_flash_t;
    extern data_in_flash_t data_in_flash;
	extern float pos_cmd[3],vel_cmd[3];
	extern int CorrectFlag;
	extern int LanchFlag;//�����ķ�����?
	extern int ZoneXDirec; //�������жϱ�־ sjj.change
    extern int Sent_Accumulation;
		extern int Flag11;
	
	
#define J4310UP  1.33
#define J4310DOWN  0
#define UP3508 2000
#define DOWN3508  -290000
#define SPEED    7000
		
#define ZONEBLUE
// #define ZONERED
		
#define ZONEBLUE_DIRC 1
#define ZONERED_DIRC -1

#define PutClawUp M3508TargetPos[0]=UP3508;M3508TargetPos[1]=-UP3508
#define PutClawDown M3508TargetPos[0]=DOWN3508;M3508TargetPos[1]=-DOWN3508  //sjj.change

#define PutClawDownButNotAll M3508TargetPos[0]=DOWN3508 * 0.8;M3508TargetPos[1]=-DOWN3508 * 0.8

#define Open_BackGate M3508TargetSpd[3] = 8000;pos_cmd[0] = J4310UP
#define Close_BackGate M3508TargetSpd[3] = 0;pos_cmd[0] = J4310DOWN
#define Send_BallOut Servo_Set_Angle_L(175);HAL_Delay(1000);Servo_Set_Angle_L(100);Open_BackGate
#define Servo_Down Servo_Set_Angle_L(100)
		

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
