/*
 * @Author: scy
 * @Date: 2024-02-25 11:29:06
 * @LastEditors: scy
 * @LastEditTime: 2024-03-20 16:31:01
 * @FilePath: \MDK-ARMf:\Intelligent Car\competition item\Robocon\chassis\BSP\Inc\bsp_can.h
 * @Description: 
 */
#ifndef __BSP_CAN
#define __BSP_CAN
#include "stm32f4xx_hal.h"
#include "main.h"
#include "mytype.h"
#include "can.h"

 #define P_MIN -12.5f
 #define P_MAX 12.5f
 #define V_MIN -30.0f
 #define V_MAX 30.0f
 #define KP_MIN 0.0f
 #define KP_MAX 500.0f
 #define KD_MIN 0.0f
 #define KD_MAX 5.0f
 #define T_MIN -10.0f
 #define T_MAX 10.0f
#define FILTER_BUF_LEN 5
typedef struct
{
	int16_t speed_rpm;
	int16_t real_current;
	int16_t given_current;
	uint8_t hall;
	uint16_t angle;		 // abs angle range:[0,8191]
	uint16_t last_angle; // abs angle range:[0,8191]
	uint16_t offset_angle;
	int32_t round_cnt;
	int32_t total_angle;
	u8 buf_idx;
	u16 angle_buf[FILTER_BUF_LEN];
	u16 fited_angle;
	u32 msg_cnt;
} moto_measure_t;

typedef struct{
	int id;
	int state;
	int p_int;
	int v_int;
	int t_int;
	int kp_int;
	int kd_int;
	float pos;
	float vel;
	float toq;
	float Kp;
	float Kd;
	float Tmos;
	float Tcoil;
}Motor_Inf;

extern moto_measure_t motor_3508[8];

void start_motor(CAN_HandleTypeDef* hcan,uint16_t id);
void ctrl_motor2(CAN_HandleTypeDef* hcan,uint16_t id, float _pos, float _vel);
void my_can_filter_init_recv_all(CAN_HandleTypeDef *_hcan);
void set_moto_data(uint8_t MotorId, int16_t M2006Pos, int16_t M3508Spd);
void set_moto_current(CAN_HandleTypeDef *hcan, s16 iq1, s16 iq2, s16 iq3, s16 iq4);
void set_moto_current_id5_8(CAN_HandleTypeDef *hcan, s16 iq1, s16 iq2, s16 iq3, s16 iq4);
#endif
