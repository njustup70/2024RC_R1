/*
 * @Author: scy
 * @Date: 2024-02-25 14:14:46
 * @LastEditors: scy
 * @LastEditTime: 2024-06-02 21:09:06
 * @FilePath: \MDK-ARMf:\Intelligent Car\competition item\Robocon\chassis(R1)\BSP\Src\bsp_button.c
 * @Description:
 */
#include "bsp_button.h"
Key KeyScanCode[16];
int Sw[4];

/**
 * @description: 第i位按�?的状�?
 * @param {uint8_t} i 第i�?
 * @return {*}0：按�?�?按下 1：按�?�?按下
 */
uint8_t key_read(uint8_t i)
{
	return (control_stat.channel[5] >> i) & 0x0001;
}


void key_sacn(void)
{
	for (int i = 0; i < 16; i++)
	{
		KeyScanCode[i].state = key_read(i);
		if (KeyScanCode[i].state == 0 && KeyScanCode[i].flag == 0)
		{
			KeyScanCode[i].flag = 1;
			KeyScanCode[i].last_times = KeyScanCode[i].times;
			KeyScanCode[i].times += 1;
		}
	}
	Sw[0]=get_sw('A');
	Sw[1]=get_sw('B');
	Sw[2]=get_sw('C');
	Sw[3]=get_sw('D');
}


void key_init(void)
{
	for (int i = 0; i < 16; i++)
	{
		KeyScanCode[i].state = 1;
		KeyScanCode[i].flag = 0;
		control_stat.channel[5] = 0xffff;
	}
}


#define SWITCH_A_BIT (1 << 5)
#define SWITCH_B_BIT (1 << 2)
#define SWITCH_C_BIT (1 << 1)
#define SWITCH_A_BIT_N (1 << 4)
#define SWITCH_B_BIT_N (1 << 3)
#define SWITCH_C_BIT_N (0)
#define SWITCH_D_BIT_N (0)
#define SWITCH_D_BIT (1 << 0)

int is_sw_up(char SW)
{
  if(SW=='A')
	return (!(control_stat.channel[4] & SWITCH_A_BIT));
  if(SW=='B')
	return (!(control_stat.channel[4] & SWITCH_B_BIT));
  if(SW=='C')
	return (!(control_stat.channel[4] & SWITCH_C_BIT));
  if(SW=='D')
	return (!(control_stat.channel[4] & SWITCH_D_BIT));
}

int is_sw_down(char SW)
{
	if(SW=='A')
	return (!(control_stat.channel[4] & SWITCH_A_BIT_N));
  if(SW=='B')
	return (!(control_stat.channel[4] & SWITCH_B_BIT_N));
  if(SW=='C')
	return (!is_sw_up(SW));
  if(SW=='D')
	return (!is_sw_up(SW));
}

int get_sw(char SW)
{
	return (is_sw_up(SW)-is_sw_down(SW));
}
// int16_t key_scan_code = 0xffff;
// char *key_name[] = {
// 	"KEY_L_LEFT",
// 	"KEY_L_RIGHT",
// 	"KEY_R_LEFT",
// 	"KEY_R_RIGHT",
// 	"KEY_L_DOWN",
// 	"KEY_R_DOWN",
// 	"KEY_N_POWER",
// 	"KEY_L_UP",
// 	"KEY_R_UP",
// 	"KEY_N_SYS",
// 	"KEY_N_MDL",
// 	"KEY_E_NOUSE",
// 	"KEY_N_RTN",
// 	"KEY_N_DOWN",
// 	"KEY_N_ENT",
// 	"KEY_N_UP",
// };

// void key_scan(void)
// {
// 	// static uint16_t j;
// 	// static uint32_t pin[] = {KEY2_Pin, KEY1_Pin, KEY0_Pin};
// 	// static GPIO_TypeDef *port[] = {KEY2_GPIO_Port, KEY1_GPIO_Port, KEY0_GPIO_Port};
// 	// key_scan_code = 0;
// 	// for (j = 0; j < 3; j++)
// 	// {
// 	// 	key_scan_code <<= 1;
// 	// 	key_scan_code += LL_GPIO_IsInputPinSet(port[j], pin[j]);
// 	// }
// 	// key_scan_code = GPIOB->IDR;
// }

// /**
//  * @brief : �����ص�����, index �����±�
//  * @note  :
//  * @param {void} *button
//  */
// __weak void key44callback(void *button)
// {
// 	// volatile uint32_t index;
// 	// PressEvent btn_event_val;

// 	// btn_event_val = get_button_event((struct Button *)button);
// 	// index = ((struct Button *)button)->func_para;

// 	// switch (btn_event_val)
// 	// {
// 	// case PRESS_DOWN:

// 	// 	switch (index)
// 	// 	{
// 	// 	case 0:
// 	// 		break;
// 	// 	case 1:
// 	// 		break;
// 	// 	case 2:
// 	// 		break;
// 	// 	}
// 	// 	break;
// 	// case PRESS_UP:
// 	// 	switch (index)
// 	// 	{
// 	// 	case 0:
// 	// 		break;
// 	// 	case 1:
// 	// 		break;
// 	// 	case 2:
// 	// 		break;
// 	// 	}
// 	// 	break;
// 	// case LONG_PRESS_START:
// 	// 	switch (index)
// 	// 	{
// 	// 	case 6:
// 	// 		break;
// 	// 	}
// 	// 	break;
// 	// }
// 	// if ((key_scan_code | (~0xc0)) == 0)
// 	// {
// 	// 	// __disable_irq();
// 	// 	// __NVIC_SystemReset();
// 	// }
// 	// return;
// }
// void my_button_init(void)
// {
// 	int8_t i;
// 	memset(keys, 0, sizeof(keys));
// 	for (i = 0; i < 16; i++)
// 	{
// 		button_init(keys + i, key_read, i);
// 		button_attach(keys + i, PRESS_DOWN, key44callback);
// 		button_attach(keys + i, PRESS_UP, key44callback);
// 		// button_attach(keys+i, PRESS_REPEAT, key44callback);
// 		// button_attach(keys + i, SINGLE_CLICK, key44callback);
// 		// button_attach(keys + i, DOUBLE_CLICK, key44callback);
// 		button_attach(keys + i, LONG_PRESS_START, key44callback);
// 		// button_attach(keys+i, LONG_PRESS_HOLD, key44callback);
// 		button_start(keys + i);
// 	}
// }
