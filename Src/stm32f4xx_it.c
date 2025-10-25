/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    stm32f4xx_it.c
 * @brief   Interrupt Service Routines.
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

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */
#include "pid.h"
#include "bsp_can.h"
#include "psk_ps.h"
#include "control.h"
#include "DL_LN3X.h"
#include "AS5047.h"
#include "FS_IA6.h"
#include "odometer.h"
#include "arm.h"
#include "laser.h"
/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
uint32_t MailFull = 0;
int Crash[4] = {0, 0, 0, 0};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint64_t ticks_ms;
/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern SPI_HandleTypeDef hspi4;
extern TIM_HandleTypeDef htim13;
extern TIM_HandleTypeDef htim14;
/* USER CODE BEGIN EV */
int EnableMotor1 = 0;
int EnableMotor2 = 0;

float PostureOutManully = 0;
float T_Manully = 0;
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
 * @brief This function handles Non maskable interrupt.
 */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
 * @brief This function handles Hard fault interrupt.
 */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
 * @brief This function handles Memory management fault.
 */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
 * @brief This function handles Pre-fetch fault, memory access fault.
 */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
 * @brief This function handles Undefined instruction or illegal state.
 */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
 * @brief This function handles Debug monitor.
 */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
 * @brief This function handles System tick timer.
 */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */
  ticks_ms++;
  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
 * @brief This function handles DMA1 stream6 global interrupt.
 */
void DMA1_Stream6_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream6_IRQn 0 */

  /* USER CODE END DMA1_Stream6_IRQn 0 */

  /* USER CODE BEGIN DMA1_Stream6_IRQn 1 */

  /* USER CODE END DMA1_Stream6_IRQn 1 */
}

/**
 * @brief This function handles CAN1 RX0 interrupts.
 */
void CAN1_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN1_RX0_IRQn 0 */

  /* USER CODE END CAN1_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX0_IRQn 1 */

  /* USER CODE END CAN1_RX0_IRQn 1 */
}

/**
 * @brief This function handles TIM8 update interrupt and TIM13 global interrupt.
 */
void TIM8_UP_TIM13_IRQHandler(void)
{
  /* USER CODE BEGIN TIM8_UP_TIM13_IRQn 0 */

  /* USER CODE END TIM8_UP_TIM13_IRQn 0 */
  HAL_TIM_IRQHandler(&htim13);
  /* USER CODE BEGIN TIM8_UP_TIM13_IRQn 1 */
  Crash[0] = HAL_GPIO_ReadPin(LeftCrash_GPIO_Port, LeftCrash_Pin);
  Crash[1] = HAL_GPIO_ReadPin(RihtCrash_GPIO_Port, RihtCrash_Pin);
  Crash[2] = HAL_GPIO_ReadPin(LeftCrash1_GPIO_Port, LeftCrash1_Pin);
  Crash[3] = HAL_GPIO_ReadPin(RihtCrash1_GPIO_Port, RihtCrash1_Pin);
  if (MoveMode == COORDINATEABS)
  {
    if (myabs(TargetXAbs - odometer_data.x) < 5 && myabs(TargetYAbs - odometer_data.y) < 5 && myabs(odometer_data.yaw - T) < 0.5)
    {
      YawArriveFlag++;
    }
    else
    {
      YawArriveFlag = 0;
    }
  }
  else if (MoveMode == SPIN)
  {
    if (myabs(odometer_data.yaw - TargetYaw) < 0.5)
    {
      YawArriveFlag++;
    }
    else
    {
      YawArriveFlag = 0;
    }
  }
  if (MoveMode == STOP)
  {
    YawArriveFlag = 0;
  }
  /* USER CODE END TIM8_UP_TIM13_IRQn 1 */
}

/**
 * @brief This function handles TIM8 trigger and commutation interrupts and TIM14 global interrupt.
 */
void TIM8_TRG_COM_TIM14_IRQHandler(void)
{
  /* USER CODE BEGIN TIM8_TRG_COM_TIM14_IRQn 0 */
  if (__HAL_TIM_GET_FLAG(&htim14, TIM_FLAG_UPDATE))
  {
    //		Blue=HAL_GPIO_ReadPin(Blue_GPIO_Port,Blue_Pin);
    MailFull++;
    key_sacn();
    if (MailFull % 4 == 0)
    {
      if (Sw[3] == -1)
      {
        MoveMode = STOP;
        M3508TargetSpd[3] = 0;
      }



      if(MoveMode != SPECIAL_AREA2)     // 不处于二区手动控制状态，才照之前的逻辑，分自动控制（如坐标，停止等），否则，进入二区手动专用逻辑
      {
        if (control_stat.channel[2] == 0 && control_stat.channel[3] == 0 && control_stat.channel[0] == 0)
        {
          switch (MoveMode)
          {
          case STOP:
            chassis_calculate(0, 0, 0);
            break;
          case SPIN:
            Spin_Control();
            break;
          case STRAIGHT:
            staright_odometer();
            break;
          case COORDINATEABS:
            coordinate_odometer_abs();    // 你不推遥杆
            break;
          }
        }
        else
        {
          // channel[2]: Vx
          // channel[3]: Vy
          // channel[0]: Vw
          if (Sw[2] == -1)
          {
            int InputVx = control_stat.channel[2];
            int InputVy = control_stat.channel[3];

            float MoveAngle = atan2(InputVy, InputVx);
            if ((MoveAngle > PI / 4 && MoveAngle < 3 * PI / 4) || (MoveAngle < -PI / 4 && MoveAngle > -3 * PI / 4))
              InputVx = 0;
            else
              InputVy = 0;

            drive_speed_calculate(InputVx, InputVy, control_stat.channel[0]);
          }
          else      // 大地坐标系手控移动
          {
            int InputVx = control_stat.channel[2];
            int InputVy = control_stat.channel[3];

            float MoveAngle = atan2(InputVy, InputVx);
            if ((MoveAngle > PI / 4 && MoveAngle < 3 * PI / 4) || (MoveAngle < -PI / 4 && MoveAngle > -3 * PI / 4))
              InputVx = 0;
            else
              InputVy = 0;
						
						if(InputVx < 165 && InputVx > -165)
						{
							InputVx = 0;
						}
						if(InputVy < 165 && InputVy > -165)
						{
							InputVy = 0;
						}

            drive_speed_calculate(cos(odometer_data.yaw / 180 * PI) * InputVx + sin(odometer_data.yaw / 180 * PI) * InputVy,
                                  sin(-odometer_data.yaw / 180 * PI) * InputVx + cos(odometer_data.yaw / 180 * PI) * InputVy,
                                  control_stat.channel[0]);
          }
        }
      }
      else    // 采用二区特有逻辑
      {
        if (MoveMode == STOP)   // 如果急停了，直接清零速度，并且不执行下列代码
        {
          chassis_calculate(0, 0, 0);
          goto BREAK;
        }
        Area2_ManullyControl();
      }
      
      BREAK:
      for (int i = 0; i < 4; i++)
        set_moto_data(i, SteerTargetAngle[i], DriveTargetSpeed[i]);
      m3508_speed_control_1_4(); // 3505鈥旓拷??0鈥旓拷??4
    }
    if (MailFull % 4 == 1)
    {
      ctrl_motor2(&hcan2, 0x101, pos_cmd[0], vel_cmd[0]); // 0
    }
    if (MailFull % 4 == 2)
    {
      if (EnableMotor1 != 0)
      {
        ctrl_motor2(&hcan2, 0x102, pos_cmd[1], vel_cmd[1]); // 1
      }
      LeftM3508_angle_control();
      StretchM3508_angle_control();
      m3508_speed_control_5_8(); // 3508鈥旓拷??5鈥旓拷??8
    }
    if (MailFull % 4 == 3)
    {
      if (EnableMotor2 != 0)
      {
        ctrl_motor2(&hcan2, 0x103, pos_cmd[2], vel_cmd[2]); // 2
      }
      LeftM3508_angle_control();
      StretchM3508_angle_control();
      m3508_speed_control_5_8(); // 3508鈥旓拷??5鈥旓拷??8
    }
  }
  /* USER CODE END TIM8_TRG_COM_TIM14_IRQn 0 */
  HAL_TIM_IRQHandler(&htim14);
  /* USER CODE BEGIN TIM8_TRG_COM_TIM14_IRQn 1 */

  /* USER CODE END TIM8_TRG_COM_TIM14_IRQn 1 */
}

/**
 * @brief This function handles DMA2 stream1 global interrupt.
 */
void DMA2_Stream1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream1_IRQn 0 */

  /* USER CODE END DMA2_Stream1_IRQn 0 */

  /* USER CODE BEGIN DMA2_Stream1_IRQn 1 */

  /* USER CODE END DMA2_Stream1_IRQn 1 */
}

/**
 * @brief This function handles CAN2 RX0 interrupts.
 */
void CAN2_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN2_RX0_IRQn 0 */

  /* USER CODE END CAN2_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan2);
  /* USER CODE BEGIN CAN2_RX0_IRQn 1 */

  /* USER CODE END CAN2_RX0_IRQn 1 */
}

/**
 * @brief This function handles DMA2 stream6 global interrupt.
 */
void DMA2_Stream6_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream6_IRQn 0 */

  /* USER CODE END DMA2_Stream6_IRQn 0 */

  /* USER CODE BEGIN DMA2_Stream6_IRQn 1 */

  /* USER CODE END DMA2_Stream6_IRQn 1 */
}

/**
 * @brief This function handles USART6 global interrupt.
 */
void USART6_IRQHandler(void)
{
  /* USER CODE BEGIN USART6_IRQn 0 */
  /* USER CODE END USART6_IRQn 0 */
  /* USER CODE BEGIN USART6_IRQn 1 */
  LL_USART_ClearFlag_IDLE(USART6);
  ln3x_receice_idle_dma();
  /* USER CODE END USART6_IRQn 1 */
}

/**
 * @brief This function handles UART7 global interrupt.
 */
void UART7_IRQHandler(void)
{
  /* USER CODE BEGIN UART7_IRQn 0 */

  /* USER CODE END UART7_IRQn 0 */
  /* USER CODE BEGIN UART7_IRQn 1 */
  if (LL_USART_IsActiveFlag_RXNE(UART7))
  {
    LL_USART_ClearFlag_RXNE(UART7);
    laser_handler(LL_USART_ReceiveData8(UART7));
    // recive_controller(LL_USART_ReceiveData8(UART7));
    // ln3x_receice(LL_USART_ReceiveData8(UART7));
  }
  //  USER_UART_IRQHandler(&huart7);
  /* USER CODE END UART7_IRQn 1 */
}

/**
 * @brief This function handles UART8 global interrupt.
 */
void UART8_IRQHandler(void)
{
  /* USER CODE BEGIN UART8_IRQn 0 */

  /* USER CODE END UART8_IRQn 0 */
  /* USER CODE BEGIN UART8_IRQn 1 */
  LL_USART_ClearFlag_IDLE(UART8);
  odometer_receice_idle_dma();

  /* USER CODE END UART8_IRQn 1 */
}

/**
 * @brief This function handles SPI4 global interrupt.
 */
void SPI4_IRQHandler(void)
{
  /* USER CODE BEGIN SPI4_IRQn 0 */

  /* USER CODE END SPI4_IRQn 0 */
  HAL_SPI_IRQHandler(&hspi4);
  /* USER CODE BEGIN SPI4_IRQn 1 */

  /* USER CODE END SPI4_IRQn 1 */
}

/* USER CODE BEGIN 1 */
uint64_t get_ticks_ms(void)
{
  return ticks_ms;
}
/* USER CODE END 1 */
