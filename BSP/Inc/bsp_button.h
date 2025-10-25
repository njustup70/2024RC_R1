/*
 * @Author: scy
 * @Date: 2024-02-25 14:14:46
 * @LastEditors: scy
 * @LastEditTime: 2024-02-25 17:13:37
 * @FilePath: \MDK-ARMf:\Intelligent Car\competition item\Robocon\RoboconR2\BSP\Inc\bsp_button.h
 * @Description:
 */
#ifndef _BSP_BUTTON_H
#define _BSP_BUTTON_H
#include "main.h"
#define KEY_L_1 14
#define KEY_L_2 12
#define KEY_L_3 9
#define KEY_L_4 7
#define KEY_L_5 4
#define KEY_L_6 0
#define KEY_L_7 1
#define KEY_R_1 15
#define KEY_R_2 13
#define KEY_R_3 10
#define KEY_R_4 8
#define KEY_R_5 5
#define KEY_R_6 3
#define KEY_R_7 2

typedef __IO struct
{
    uint8_t state;
	uint8_t flag;
    uint8_t times;
	uint8_t last_times;
}Key;
extern Key KeyScanCode[16];
extern int Sw[4];
void key_sacn(void);
void key_init(void);
int is_sw_down(char SW);
int is_sw_up(char SW);
int get_sw(char SW);
#endif
