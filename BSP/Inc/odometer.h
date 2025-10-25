/*
 * @Author: scy
 * @Date: 2023-12-29 14:06:23
 * @LastEditors: scy
 * @LastEditTime: 2023-12-29 15:57:46
 * @FilePath: \MDK-ARMf:\Intelligent Car\competition item\Robocon\RoboconR1 (12.29)\BSP\Inc\odometer.h
 * @Description:
 */
#ifndef __ODOMETER_H_
#define __ODOMETER_H_

#pragma pack(2)
typedef struct
{
    uint16_t frame_head;
    float yaw;
    float pith;
    float roll;
    float x;
    float y;
    float yaw_speed;
    uint16_t frame_tail;
} odometer_s;
#pragma pack()
#define OdometerData_Length sizeof(odometer_s)

extern odometer_s odometer_data;

extern float Odemeter_Data[6];
// void odometer_data(void);
void odometer_receice_idle_dma_init(void);
void odometer_receice_idle_dma(void);
void update_odometer(char a,float value);
#endif
