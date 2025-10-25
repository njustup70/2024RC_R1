/*
 * @Author: scy
 * @Date: 2024-03-24 20:08:00
 * @LastEditors: scy
 * @LastEditTime: 2024-03-24 20:17:31
 * @FilePath: \MDK-ARMf:\Intelligent Car\competition item\Robocon\chassis\BSP\Inc\arm.h
 * @Description: 
 */
#ifndef __ARM_H
#define __ARM_H
#include "main.h"


typedef union
{
  uint8_t bytes[4]; // 32λ������ռ��4�ֽ�
  float Value;
} Coordinate_u;

extern Coordinate_u CoordinateXU;
extern Coordinate_u CoordinateYU;
extern  __IO uint8_t ArmFlag;
extern uint8_t RecieveData[15];
extern uint8_t SendData[15];
//void USER_UART_IRQHandler(UART_HandleTypeDef *huart);
//void USAR_UART_IDLECallback(UART_HandleTypeDef *huart);
void TransSenData(int recieve, int complete);
#endif