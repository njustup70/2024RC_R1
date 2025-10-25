/*
 * @Author: scy
 * @Date: 2024-02-25 11:29:06
 * @LastEditors: scy
 * @LastEditTime: 2024-06-02 21:57:08
 * @FilePath: \MDK-ARMf:\Intelligent Car\competition item\Robocon\chassis(R1)\BSP\Src\bsp_can.c
 * @Description:
 */
#include "bsp_can.h"
uint8_t motor_data[8] = {0};	   // 要发送的电机信息
uint8_t j4310_motor_data[8] = {0}; // 要发送的J4310电机信息
moto_measure_t motor_3508[8];

Motor_Inf motor_j4310[3];
int float_to_uint(float x, float x_min, float x_max, int bits)
{
	/// Converts a float to an unsigned int, given range and number of bits ///
	float span = x_max - x_min;
	float offset = x_min;
	return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
	/// converts unsigned int to float, given range and number of bits ///
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/**
 * @description: 接收过滤器（全部接收）
 * @param {CAN_HandleTypeDef} *_hcan使用的CAN
 * @return {*}无
 */
void my_can_filter_init_recv_all(CAN_HandleTypeDef *_hcan)
{
	if (_hcan == &hcan2)
	{
		HAL_CAN_ActivateNotification(_hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
	}
	else
	{
		CAN_FilterTypeDef CAN_FilterConfigStructure;

		CAN_FilterConfigStructure.FilterBank = 0;
		CAN_FilterConfigStructure.FilterMode = CAN_FILTERMODE_IDMASK;
		CAN_FilterConfigStructure.FilterScale = CAN_FILTERSCALE_32BIT;
		CAN_FilterConfigStructure.FilterIdHigh = 0x0000;
		CAN_FilterConfigStructure.FilterIdLow = 0x0000;
		CAN_FilterConfigStructure.FilterMaskIdHigh = 0x0000;
		CAN_FilterConfigStructure.FilterMaskIdLow = 0x0000;
		CAN_FilterConfigStructure.FilterFIFOAssignment = CAN_FilterFIFO0;
		CAN_FilterConfigStructure.SlaveStartFilterBank = 14;
		CAN_FilterConfigStructure.FilterActivation = ENABLE;

		if (HAL_CAN_ConfigFilter(_hcan, &CAN_FilterConfigStructure) != HAL_OK)
		{
			Error_Handler();
		}
		CAN_FilterConfigStructure.FilterBank = 14;
		if (HAL_CAN_ConfigFilter(_hcan, &CAN_FilterConfigStructure) != HAL_OK)
		{
			Error_Handler();
		}
		HAL_CAN_ActivateNotification(_hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
	}
}

/**
 * @description: 发送电机控制信息
 * @param {CAN_HandleTypeDef} *hcan使用的CAN
 * @param {int16_t} M2006Pos M2006电机的角度
 * @param {int16_t} M3508Spd M3508的速度
 * @return {*}无
 */
void set_moto_data(uint8_t MotorId, int16_t M2006Pos, int16_t M3508Spd)
{
	CAN_TxHeaderTypeDef CAN_TX;
	uint32_t TX_MAILBOX;
	motor_data[0] = M2006Pos >> 8;
	motor_data[1] = M2006Pos;
	motor_data[2] = M3508Spd >> 8;
	motor_data[3] = M3508Spd;
	CAN_TX.DLC = 0x08;
	CAN_TX.ExtId = 0x0000;
	CAN_TX.StdId = MotorId;	   // 标准帧ID
	CAN_TX.IDE = CAN_ID_STD;   // 标准帧
	CAN_TX.RTR = CAN_RTR_DATA; // 数据帧
	CAN_TX.TransmitGlobalTime = DISABLE;

	while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
		;

	HAL_CAN_AddTxMessage(&hcan1, &CAN_TX, motor_data, &TX_MAILBOX);
}
void get_moto_measure(moto_measure_t *ptr, uint8_t *Data)
{
	ptr->last_angle = ptr->angle;
	ptr->angle = (uint16_t)(Data[0] << 8 | Data[1]);
	ptr->real_current = (int16_t)(Data[2] << 8 | Data[3]);
	ptr->speed_rpm = ptr->real_current; // 这里是因为两种电调对应位不一样的信息
	ptr->given_current = (int16_t)(Data[4] << 8 | Data[5]) / -5;
	ptr->hall = Data[6];
	if (ptr->angle - ptr->last_angle > 4096)
		ptr->round_cnt--;
	else if (ptr->angle - ptr->last_angle < -4096)
		ptr->round_cnt++;
	ptr->total_angle = ptr->round_cnt * 8192 + ptr->angle - ptr->offset_angle;
}

/*this function should be called after system+can init */
void get_moto_offset(moto_measure_t *ptr, uint8_t *Data)
{
	ptr->angle = (uint16_t)(Data[0] << 8 | Data[1]);
	ptr->offset_angle = ptr->angle;
}

#define ABS(x) ((x > 0) ? (x) : (-x))
/**
 *@bref 电机上电角度=0， 之后用这个函数更新3510电机的相对开机后（为0）的相对角度。
 */
void get_total_angle(moto_measure_t *p)
{

	int res1, res2, delta;
	if (p->angle < p->last_angle)
	{											// 可能的情况
		res1 = p->angle + 8192 - p->last_angle; // 正转，delta=+
		res2 = p->angle - p->last_angle;		// 反转	delta=-
	}
	else
	{											// angle > last
		res1 = p->angle - 8192 - p->last_angle; // 反转	delta -
		res2 = p->angle - p->last_angle;		// 正转	delta +
	}
	// 不管正反转，肯定是转的角度小的那个是真的
	if (ABS(res1) < ABS(res2))
		delta = res1;
	else
		delta = res2;

	p->total_angle += delta;
	p->last_angle = p->angle;
}

uint8_t motor_current_data[8] = {0};
void set_single_motor(uint8_t motor, int16_t iq1)
{
	motor_current_data[(motor << 1) + 0] = iq1 >> 8;
	motor_current_data[(motor << 1) + 1] = iq1;
}
void set_moto_current(CAN_HandleTypeDef *hcan, s16 iq1, s16 iq2, s16 iq3, s16 iq4)
{
	CAN_TxHeaderTypeDef CAN_TX;
	uint32_t TX_MAILBOX;
	// 手册有说明，该段表示1-2号继电器得电，45-48号继电器得电。
	motor_current_data[0] = iq1 >> 8;
	motor_current_data[1] = iq1;
	motor_current_data[2] = iq2 >> 8;
	motor_current_data[3] = iq2;
	motor_current_data[4] = iq3 >> 8;
	motor_current_data[5] = iq3;
	motor_current_data[6] = iq4 >> 8;
	motor_current_data[7] = iq4;

	CAN_TX.DLC = 0x08;
	CAN_TX.ExtId = 0x0000;
	CAN_TX.StdId = 0x200;	   // 标准帧ID
	CAN_TX.IDE = CAN_ID_STD;   // 标准帧
	CAN_TX.RTR = CAN_RTR_DATA; // 数据帧
	CAN_TX.TransmitGlobalTime = DISABLE;

	HAL_CAN_AddTxMessage(hcan, &CAN_TX, motor_current_data, &TX_MAILBOX);
}

void set_moto_current_id5_8(CAN_HandleTypeDef *hcan, s16 iq1, s16 iq2, s16 iq3, s16 iq4)
{
	CAN_TxHeaderTypeDef CAN_TX;
	uint32_t TX_MAILBOX;
	// 手册有说明，该段表示1-2号继电器得电，45-48号继电器得电。
	motor_current_data[0] = iq1 >> 8;
	motor_current_data[1] = iq1;
	motor_current_data[2] = iq2 >> 8;
	motor_current_data[3] = iq2;
	motor_current_data[4] = iq3 >> 8;
	motor_current_data[5] = iq3;
	motor_current_data[6] = iq4 >> 8;
	motor_current_data[7] = iq4;

	CAN_TX.DLC = 0x08;
	CAN_TX.ExtId = 0x0000;
	CAN_TX.StdId = 0x1FF;	   // 标准帧ID
	CAN_TX.IDE = CAN_ID_STD;   // 标准帧
	CAN_TX.RTR = CAN_RTR_DATA; // 数据帧
	CAN_TX.TransmitGlobalTime = DISABLE;

	HAL_CAN_AddTxMessage(hcan, &CAN_TX, motor_current_data, &TX_MAILBOX);
}

void start_motor(CAN_HandleTypeDef *hcan, uint16_t id)
{

	CAN_TxHeaderTypeDef CAN_TX;
	uint32_t TX_MAILBOX;

	CAN_TX.DLC = 0x08;
	CAN_TX.ExtId = 0x0000;
	CAN_TX.StdId = id;		   // 标准帧ID
	CAN_TX.IDE = CAN_ID_STD;   // 标准帧
	CAN_TX.RTR = CAN_RTR_DATA; // 数据帧
	CAN_TX.TransmitGlobalTime = DISABLE;
	j4310_motor_data[0] = 0xFF;
	j4310_motor_data[1] = 0xFF;
	j4310_motor_data[2] = 0xFF;
	j4310_motor_data[3] = 0xFF;
	j4310_motor_data[4] = 0xFF;
	j4310_motor_data[5] = 0xFF;
	j4310_motor_data[6] = 0xFF;
	j4310_motor_data[7] = 0xFC;
	HAL_CAN_AddTxMessage(hcan, &CAN_TX, j4310_motor_data, &TX_MAILBOX);
}
// CAN发送
void ctrl_motor2(CAN_HandleTypeDef *hcan, uint16_t id, float _pos, float _vel)
{
	uint8_t *pbuf, *vbuf;
	pbuf = (uint8_t *)&_pos;
	vbuf = (uint8_t *)&_vel;

	CAN_TxHeaderTypeDef CAN_TX;
	uint32_t TX_MAILBOX;

	CAN_TX.DLC = 0x08;
	CAN_TX.ExtId = 0x0000;
	CAN_TX.StdId = id;		   // 标准帧ID
	CAN_TX.IDE = CAN_ID_STD;   // 标准帧
	CAN_TX.RTR = CAN_RTR_DATA; // 数据帧
	CAN_TX.TransmitGlobalTime = DISABLE;
	j4310_motor_data[0] = *pbuf;
	j4310_motor_data[1] = *(pbuf + 1);
	j4310_motor_data[2] = *(pbuf + 2);
	j4310_motor_data[3] = *(pbuf + 3);
	j4310_motor_data[4] = *vbuf;
	j4310_motor_data[5] = *(vbuf + 1);
	j4310_motor_data[6] = *(vbuf + 2);
	j4310_motor_data[7] = *(vbuf + 3);
	//	while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0)
	HAL_CAN_AddTxMessage(hcan, &CAN_TX, j4310_motor_data, &TX_MAILBOX);
}

/*CAN接收*/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *_hcan)
{

	CAN_RxHeaderTypeDef RxMessage;
	uint8_t Data[8];

	RxMessage.DLC = 2;
	RxMessage.StdId = 0x00;
	RxMessage.ExtId = 0x0000;
	RxMessage.IDE = CAN_ID_EXT;
	RxMessage.RTR = CAN_RTR_DATA;
	if (_hcan == &hcan1)
	{
		if (HAL_CAN_GetState(_hcan) != RESET)
		{
			HAL_CAN_GetRxMessage(_hcan, CAN_RX_FIFO0, &RxMessage, Data);
			switch (RxMessage.StdId)
			{
			case 0x205:
			{
				motor_3508[4].msg_cnt++ <= 50 ? get_moto_offset(&motor_3508[4], Data) : get_moto_measure(&motor_3508[4], Data);
			}
			break;
			case 0x206:
			{
				motor_3508[5].msg_cnt++ <= 50 ? get_moto_offset(&motor_3508[5], Data) : get_moto_measure(&motor_3508[5], Data);
			}
			break;
			case 0x207:
			{
				motor_3508[6].msg_cnt++ <= 50 ? get_moto_offset(&motor_3508[6], Data) : get_moto_measure(&motor_3508[6], Data);
			}
			break;
			case 0x208:
				{
					motor_3508[7].msg_cnt++ <= 50 ? get_moto_offset(&motor_3508[7], Data) : get_moto_measure(&motor_3508[7], Data);
				}
			break;
			}
		}
	}
if (_hcan == &hcan2)
{
		if (HAL_CAN_GetState(_hcan) != RESET)
		{
			HAL_CAN_GetRxMessage(_hcan, CAN_RX_FIFO0, &RxMessage, Data);
			switch (RxMessage.StdId)
			{
			case 0:
				motor_j4310[0].id = (Data[0]) & 0x0F;
				motor_j4310[0].state = (Data[0]) >> 4;
				motor_j4310[0].p_int = (Data[1] << 8) | Data[2];
				motor_j4310[0].v_int = (Data[3] << 4) | (Data[4] >> 4);
				motor_j4310[0].t_int = ((Data[4] & 0xF) << 8) | Data[5];
				motor_j4310[0].pos = uint_to_float(motor_j4310[0].p_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
				motor_j4310[0].vel = uint_to_float(motor_j4310[0].v_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
				motor_j4310[0].toq = uint_to_float(motor_j4310[0].t_int, T_MIN, T_MAX, 12); // (-18.0,18.0)
				motor_j4310[0].Tmos = (float)(Data[6]);
				motor_j4310[0].Tcoil = (float)(Data[7]);
				break;
			case 1:
				motor_j4310[1].id = (Data[0]) & 0x0F;
				motor_j4310[1].state = (Data[0]) >> 4;
				motor_j4310[1].p_int = (Data[1] << 8) | Data[2];
				motor_j4310[1].v_int = (Data[3] << 4) | (Data[4] >> 4);
				motor_j4310[1].t_int = ((Data[4] & 0xF) << 8) | Data[5];
				motor_j4310[1].pos = uint_to_float(motor_j4310[1].p_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
				motor_j4310[1].vel = uint_to_float(motor_j4310[1].v_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
				motor_j4310[1].toq = uint_to_float(motor_j4310[1].t_int, T_MIN, T_MAX, 12); // (-18.0,18.0)
				motor_j4310[1].Tmos = (float)(Data[6]);
				motor_j4310[1].Tcoil = (float)(Data[7]);
				break;
			case 2:
				motor_j4310[2].id = (Data[0]) & 0x0F;
				motor_j4310[2].state = (Data[0]) >> 4;
				motor_j4310[2].p_int = (Data[1] << 8) | Data[2];
				motor_j4310[2].v_int = (Data[3] << 4) | (Data[4] >> 4);
				motor_j4310[2].t_int = ((Data[4] & 0xF) << 8) | Data[5];
				motor_j4310[2].pos = uint_to_float(motor_j4310[2].p_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
				motor_j4310[2].vel = uint_to_float(motor_j4310[2].v_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
				motor_j4310[2].toq = uint_to_float(motor_j4310[2].t_int, T_MIN, T_MAX, 12); // (-18.0,18.0)
				motor_j4310[2].Tmos = (float)(Data[6]);
				motor_j4310[2].Tcoil = (float)(Data[7]);
				break;
			case 0x201:
			{
				motor_3508[0].msg_cnt++ <= 50 ? get_moto_offset(&motor_3508[0], Data) : get_moto_measure(&motor_3508[0], Data);
			}
			break;
			case 0x202:
			{
				motor_3508[1].msg_cnt++ <= 50 ? get_moto_offset(&motor_3508[1], Data) : get_moto_measure(&motor_3508[1], Data);
			}
			break;
			case 0x203:
			{
				motor_3508[2].msg_cnt++ <= 50 ? get_moto_offset(&motor_3508[2], Data) : get_moto_measure(&motor_3508[2], Data);
			}
			break;
			case 0x204:
			{
				motor_3508[3].msg_cnt++ <= 50 ? get_moto_offset(&motor_3508[3], Data) : get_moto_measure(&motor_3508[3], Data);
			}
			break;
			}
		}
	}
}
