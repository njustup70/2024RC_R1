/******************************************************************************
/// @brief
/// @copyright Copyright (c) 2017 <dji-innovations, Corp. RM Dept.>
/// @license MIT License
/// Permission is hereby granted, free of charge, to any person obtaining a copy
/// of this software and associated documentation files (the "Software"), to deal
/// in the Software without restriction,including without limitation the rights
/// to use, copy, modify, merge, publish, distribute, sublicense,and/or sell
/// copies of the Software, and to permit persons to whom the Software is furnished
/// to do so,subject to the following conditions:
///
/// The above copyright notice and this permission notice shall be included in
/// all copies or substantial portions of the Software.
///
/// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
/// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
/// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
/// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
/// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
/// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
/// THE SOFTWARE.
*******************************************************************************/

#include "can.h"
#include "J4310_can.h"


moto_measure_t moto_chassis[4] = {0};//4 chassis moto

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

int float_to_uint(float x, float x_min, float x_max, int bits){
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
    }
    
    
float uint_to_float(int x_int, float x_min, float x_max, int bits){
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
    }


void get_total_angle(moto_measure_t *p);
void get_moto_offset(moto_measure_t *ptr, CAN_HandleTypeDef* hcan);

/*******************************************************************************************
  * @Func		my_can_filter_init
  * @Brief    CAN1和CAN2滤波器配置
  * @Param		CAN_HandleTypeDef* hcan
  * @Retval		None
  * @Date     2015/11/30
 *******************************************************************************************/
//void my_can_filter_init_recv_all(CAN_HandleTypeDef* _hcan)
//{
//	//can1 &can2 use same filter config
//	CAN_FilterConfTypeDef		CAN_FilterConfigStructure;
//	static CanTxMsgTypeDef		Tx1Message;
//	static CanRxMsgTypeDef 		Rx1Message;


//	CAN_FilterConfigStructure.FilterNumber = 0;
//	CAN_FilterConfigStructure.FilterMode = CAN_FILTERMODE_IDMASK;
//	CAN_FilterConfigStructure.FilterScale = CAN_FILTERSCALE_32BIT;
//	CAN_FilterConfigStructure.FilterIdHigh = 0x0000;
//	CAN_FilterConfigStructure.FilterIdLow = 0x0000;
//	CAN_FilterConfigStructure.FilterMaskIdHigh = 0x0000;
//	CAN_FilterConfigStructure.FilterMaskIdLow = 0x0000;
//	CAN_FilterConfigStructure.FilterFIFOAssignment = CAN_FilterFIFO0;
//	CAN_FilterConfigStructure.BankNumber = 14;//can1(0-13)和can2(14-27)分别得到一半的filter
//	CAN_FilterConfigStructure.FilterActivation = ENABLE;

//	if(HAL_CAN_ConfigFilter(_hcan, &CAN_FilterConfigStructure) != HAL_OK)
//	{
//		//err_deadloop(); //show error!
//	}


//	if(_hcan == &hcan1){
//		_hcan->pTxMsg = &Tx1Message;
//		_hcan->pRxMsg = &Rx1Message;
//	}


//}

uint32_t FlashTimer;
/*******************************************************************************************
  * @Func			void HAL_CAN_RxCpltCallback(CAN_HandleTypeDef* _hcan)
  * @Brief    HAL库中标准的CAN接收完成回调函数，需要在此处理通过CAN总线接收到的数据
  * @Param		
  * @Retval		None 
  * @Date     2015/11/24
 *******************************************************************************************/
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
Motor_Inf cmd,mtr;

//void HAL_CAN_RxCpltCallback(CAN_HandleTypeDef* _hcan)
//{
//	if(HAL_GetTick() - FlashTimer>500){
//			
//		HAL_GPIO_TogglePin(LED1_GPIO_Port,LED1_Pin);
//		FlashTimer = HAL_GetTick();
//		
//	}

//	//ignore can1 or can2.
//	switch(_hcan->pRxMsg->StdId){
//		case 0:
//			// feedback of motor,Modify this value if you setting a different Master ID
//				mtr.id = (_hcan->pRxMsg->Data[0])&0x0F;
//				mtr.state = (_hcan->pRxMsg->Data[0])>>4;
//			  mtr.p_int=(_hcan->pRxMsg->Data[1]<<8)|_hcan->pRxMsg->Data[2];
//				mtr.v_int=(_hcan->pRxMsg->Data[3]<<4)|(_hcan->pRxMsg->Data[4]>>4);
//				mtr.t_int=((_hcan->pRxMsg->Data[4]&0xF)<<8)|_hcan->pRxMsg->Data[5];
//				mtr.pos = uint_to_float(mtr.p_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
//				mtr.vel = uint_to_float(mtr.v_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
//				mtr.toq = uint_to_float(mtr.t_int, T_MIN, T_MAX, 12);  // (-18.0,18.0)
//				mtr.Tmos = (float)(_hcan->pRxMsg->Data[6]);
//				mtr.Tcoil = (float)(_hcan->pRxMsg->Data[7]);
//			break;
//		case 1:
//			// control command,for mit monitor bus,Modify this value if you setting a different ESC ID
//			  cmd.p_int = (_hcan->pRxMsg->Data[0]<<8)|_hcan->pRxMsg->Data[1];
//        cmd.v_int = (_hcan->pRxMsg->Data[2]<<4)|(_hcan->pRxMsg->Data[3]>>4);
//        cmd.kp_int = ((_hcan->pRxMsg->Data[3]&0xF)<<8)|_hcan->pRxMsg->Data[4];
//        cmd.kd_int = (_hcan->pRxMsg->Data[5]<<4)|(_hcan->pRxMsg->Data[6]>>4);
//        cmd.t_int = ((_hcan->pRxMsg->Data[6]&0xF)<<8)|_hcan->pRxMsg->Data[7];
//				cmd.pos = uint_to_float(cmd.p_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
//				cmd.vel = uint_to_float(cmd.v_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
//        cmd.Kp = uint_to_float(cmd.kp_int, KP_MIN, KP_MAX, 12); // (0,500.0)
//        cmd.Kd = uint_to_float(cmd.kd_int, KD_MIN, KD_MAX, 12); // (0,5.0)
//				cmd.toq = uint_to_float(cmd.t_int, T_MIN, T_MAX, 12);  // (-18.0,18.0)
//					break;
//		case 0x101:
//			// control command monitoring,for PV mode,Modify this value if you setting a different ESC ID
//				memcpy(&cmd.pos,&_hcan->pRxMsg->Data[0],4);
//				memcpy(&cmd.vel,&_hcan->pRxMsg->Data[4],4);
//					break;
//		case 0x201:
//			// control command monitoring,for V mode,Modify this value if you setting a different ESC ID
//				memcpy(&cmd.vel,&_hcan->pRxMsg->Data[0],4);
//					break;
//		default: break;
//		
//	}
//		
//	/*#### add enable can it again to solve can receive only one ID problem!!!####**/
//	__HAL_CAN_ENABLE_IT(&hcan1, CAN_IT_FMP0);


//}

///*******************************************************************************************
//  * @Func			void get_moto_measure(moto_measure_t *ptr, CAN_HandleTypeDef* hcan)
//  * @Brief    接收3508电机通过CAN发过来的信息
//  * @Param		
//  * @Retval		None
//  * @Date     2015/11/24
// *******************************************************************************************/
//void get_moto_measure(moto_measure_t *ptr, CAN_HandleTypeDef* hcan)
//{

//	ptr->last_angle = ptr->angle;
//	ptr->angle = (uint16_t)(hcan->pRxMsg->Data[0]<<8 | hcan->pRxMsg->Data[1]) ;
//	ptr->speed_rpm  = (int16_t)(hcan->pRxMsg->Data[2]<<8 | hcan->pRxMsg->Data[3]);
//	ptr->real_current = (hcan->pRxMsg->Data[4]<<8 | hcan->pRxMsg->Data[5])*5.f/16384.f;

//	ptr->hall = hcan->pRxMsg->Data[6];
//	
//	
//	if(ptr->angle - ptr->last_angle > 4096)
//		ptr->round_cnt --;
//	else if (ptr->angle - ptr->last_angle < -4096)
//		ptr->round_cnt ++;
//	ptr->total_angle = ptr->round_cnt * 8192 + ptr->angle - ptr->offset_angle;
//}

///*this function should be called after system+can init */
//void get_moto_offset(moto_measure_t *ptr, CAN_HandleTypeDef* hcan)
//{
//	ptr->angle = (uint16_t)(hcan->pRxMsg->Data[0]<<8 | hcan->pRxMsg->Data[1]) ;
//	ptr->offset_angle = ptr->angle;
//}

//#define ABS(x)	( (x>0) ? (x) : (-x) )
///**
//*@bref 电机上电角度=0， 之后用这个函数更新3510电机的相对开机后（为0）的相对角度。
//	*/
//void get_total_angle(moto_measure_t *p){
//	
//	int res1, res2, delta;
//	if(p->angle < p->last_angle){			//可能的情况
//		res1 = p->angle + 8192 - p->last_angle;	//正转，delta=+
//		res2 = p->angle - p->last_angle;				//反转	delta=-
//	}else{	//angle > last
//		res1 = p->angle - 8192 - p->last_angle ;//反转	delta -
//		res2 = p->angle - p->last_angle;				//正转	delta +
//	}
//	//不管正反转，肯定是转的角度小的那个是真的
//	if(ABS(res1)<ABS(res2))
//		delta = res1;
//	else
//		delta = res2;

//	p->total_angle += delta;
//	p->last_angle = p->angle;
//}

//void set_moto_current(CAN_HandleTypeDef* hcan, s16 iq1, s16 iq2, s16 iq3, s16 iq4){

//	hcan->pTxMsg->StdId = 0x300;
//	hcan->pTxMsg->IDE = CAN_ID_STD;
//	hcan->pTxMsg->RTR = CAN_RTR_DATA;
//	hcan->pTxMsg->DLC = 0x08;
//	hcan->pTxMsg->Data[0] = (iq1 >> 8);
//	hcan->pTxMsg->Data[1] = iq1;
//	hcan->pTxMsg->Data[2] = (iq2 >> 8);
//	hcan->pTxMsg->Data[3] = iq2;
//	hcan->pTxMsg->Data[4] = iq3 >> 8;
//	hcan->pTxMsg->Data[5] = iq3;
//	hcan->pTxMsg->Data[6] = iq4 >> 8;
//	hcan->pTxMsg->Data[7] = iq4;
//	
//	HAL_CAN_Transmit(hcan, 100);
//}	

void ctrl_motor(CAN_HandleTypeDef* hcan,uint16_t id, float _pos, float _vel, float _KP, float _KD, float _torq)
{
  uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	pos_tmp = float_to_uint(_pos, P_MIN, P_MAX, 16);
  vel_tmp = float_to_uint(_vel, V_MIN, V_MAX, 12);
	kp_tmp  = float_to_uint(_KP, KP_MIN, KP_MAX, 12);
	kd_tmp  = float_to_uint(_KD, KD_MIN, KD_MAX, 12);
  tor_tmp = float_to_uint(_torq, T_MIN, T_MAX, 12);
	
	hcan->pTxMsg->StdId = id;
	hcan->pTxMsg->IDE = CAN_ID_STD;
	hcan->pTxMsg->RTR = CAN_RTR_DATA;
	hcan->pTxMsg->DLC = 0x08;
	hcan->pTxMsg->Data[0] = (pos_tmp >> 8);
	hcan->pTxMsg->Data[1] = pos_tmp;
	hcan->pTxMsg->Data[2] = (vel_tmp >> 4);
	hcan->pTxMsg->Data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	hcan->pTxMsg->Data[4] = kp_tmp;
	hcan->pTxMsg->Data[5] = (kd_tmp >> 4);
	hcan->pTxMsg->Data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	hcan->pTxMsg->Data[7] = tor_tmp;
	
	HAL_CAN_Transmit(hcan, 100);
}	

void ctrl_motor2(CAN_HandleTypeDef* hcan,uint16_t id, float _pos, float _vel)
{
	uint8_t *pbuf,*vbuf;
	pbuf=(uint8_t*)&_pos;
	vbuf=(uint8_t*)&_vel;
	
	hcan->pTxMsg->StdId = id;
	hcan->pTxMsg->IDE = CAN_ID_STD;
	hcan->pTxMsg->RTR = CAN_RTR_DATA;
	hcan->pTxMsg->DLC = 0x08;
	hcan->pTxMsg->Data[0] = *pbuf;
	hcan->pTxMsg->Data[1] = *(pbuf+1);
	hcan->pTxMsg->Data[2] = *(pbuf+2);
	hcan->pTxMsg->Data[3] = *(pbuf+3);
	hcan->pTxMsg->Data[4] = *vbuf;
	hcan->pTxMsg->Data[5] = *(vbuf+1);
	hcan->pTxMsg->Data[6] = *(vbuf+2);
	hcan->pTxMsg->Data[7] = *(vbuf+3);
	
	HAL_CAN_Transmit(hcan, 100);
}	

void ctrl_motor3(CAN_HandleTypeDef* hcan,uint16_t id, float _vel)
{
uint8_t *vbuf;
	vbuf=(uint8_t*)&_vel;
	
	hcan->pTxMsg->StdId = id;
	hcan->pTxMsg->IDE = CAN_ID_STD;
	hcan->pTxMsg->RTR = CAN_RTR_DATA;
	hcan->pTxMsg->DLC = 0x04;
	hcan->pTxMsg->Data[0] = *vbuf;
	hcan->pTxMsg->Data[1] = *(vbuf+1);
	hcan->pTxMsg->Data[2] = *(vbuf+2);
	hcan->pTxMsg->Data[3] = *(vbuf+3);
	
	HAL_CAN_Transmit(hcan, 100);
}	

void start_motor(CAN_HandleTypeDef* hcan,uint16_t id)
{
	hcan->pTxMsg->StdId = id;
	hcan->pTxMsg->IDE = CAN_ID_STD;
	hcan->pTxMsg->RTR = CAN_RTR_DATA;
	hcan->pTxMsg->DLC = 0x08;
	hcan->pTxMsg->Data[0] = 0xFF;
	hcan->pTxMsg->Data[1] = 0xFF;
	hcan->pTxMsg->Data[2] = 0xFF;
	hcan->pTxMsg->Data[3] = 0xFF;
	hcan->pTxMsg->Data[4] = 0xFF;
	hcan->pTxMsg->Data[5] = 0xFF;
	hcan->pTxMsg->Data[6] = 0xFF;
	hcan->pTxMsg->Data[7] = 0xFC;
	
	HAL_CAN_Transmit(hcan, 100);
}	

void lock_motor(CAN_HandleTypeDef* hcan,uint16_t id)
{
	hcan->pTxMsg->StdId = id;
	hcan->pTxMsg->IDE = CAN_ID_STD;
	hcan->pTxMsg->RTR = CAN_RTR_DATA;
	hcan->pTxMsg->DLC = 0x08;
	hcan->pTxMsg->Data[0] = 0xFF;
	hcan->pTxMsg->Data[1] = 0xFF;
	hcan->pTxMsg->Data[2] = 0xFF;
	hcan->pTxMsg->Data[3] = 0xFF;
	hcan->pTxMsg->Data[4] = 0xFF;
	hcan->pTxMsg->Data[5] = 0xFF;
	hcan->pTxMsg->Data[6] = 0xFF;
	hcan->pTxMsg->Data[7] = 0xFD;
	
	HAL_CAN_Transmit(hcan, 100);
}	

