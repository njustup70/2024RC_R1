/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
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

/*
       注意！

       注意！

       注意！
       为避免注释乱码，请使用中文（Chinese GB2312 Simplied）配置来编写本文件
       为避免注释乱码，请使用中文（Chinese GB2312 Simplied）配置来编写本文件
       为避免注释乱码，请使用中文（Chinese GB2312 Simplied）配置来编写本文件
       为避免注释乱码，请使用中文（Chinese GB2312 Simplied）配置来编写本文件

       Attention!

       Attention!

       Attention!
       To Avoid Misatke in Anootion, Please Use （Chinese GB2312 Simplied）Configuration For Coding
       To Avoid Misatke in Anootion, Please Use （Chinese GB2312 Simplied）Configuration For Coding
       To Avoid Misatke in Anootion, Please Use （Chinese GB2312 Simplied）Configuration For Coding
       To Avoid Misatke in Anootion, Please Use （Chinese GB2312 Simplied）Configuration For Coding
*/

// 	 ┏┓　　　┏┓
// ┏┛┻━━━┛┻┓
// ┃　　　　　　　┃ 　
// ┃　　　━　　　┃
// ┃　┳┛　┗┳　┃
// ┃　　　　　　　┃
// ┃　　　┻　　　┃
// ┃　　　　　　　┃
// ┗━┓　　　┏━┛
//     ┃　　　┃ 神兽保佑　　　　　　　　
// 		 ┃　　　┃ 代码无BUG！
// 		 ┃　　　┗━━━┓
// 		 ┃　　　　　　　┣┓
// 		 ┃　　　　　　　┏┛
// 		 ┗┓┓┏━┳┓┏┛
// 			 ┃┫┫　┃┫┫
// 			 ┗┻┛　┗┻┛

////////////////////////////////////////////////////////////////////
//                          _ooOoo_                               //
//                         o8888888o                              //
//                         88" . "88                              //
//                         (| ^_^ |)                              //
//                         O\  =  /O                              //
//                      ____/`---'\____                           //
//                    .'  \\|     |//  `.                         //
//                   /  \\|||  :  |||//  \                        //
//                  /  _||||| -:- |||||-  \                       //
//                  |   | \\\  -  /// |   |                       //
//                  | \_|  ''\---/''  |   |                       //
//                  \  .-\__  `-`  ___/-. /                       //
//                ___`. .'  /--.--\  `. . ___                     //
//              ."" '<  `.___\_<|>_/___.'  >'"".                  //
//            | | :  `- \`.;`\ _ /`;.`/ - ` : | |                 //
//            \  \ `-.   \_ __\ /__ _/   .-` /  /                 //
//      ========`-.____`-.___\_____/___.-`____.-'========         //
//                           `=---='                              //
//      ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^        //
//         佛祖保佑       永无BUG     永不修改                     //
////////////////////////////////////////////////////////////////////


/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pid.h"
#include "bsp_can.h"
#include "psk_ps.h"
#include "FS_IA6.h"
#include "DL_LN3X.h"
#include "AS5047.h"
#include "Control.h"
#include "arm.h"
#include "laser.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t __debug = 0;
data_in_flash_t data_in_flash;
data_in_flash_t data_to_flash = {.my_addr = 0x4d73,
                                 .other_addr = 0x6784};
int movenum = 0;

float pos_cmd[3], vel_cmd[3] = {2, 2, 2};   // Pos_cmd采用弧度制，请勿给大角度！！！
// 对于向内转，【1】 应该给1.57， 【2】 应该给-1.57

int CorrectFlag = 0;
int GraspPostionX[16] = {0};
int GraspPostionY[16] = {0};

int Start_Area2 = 0; // 是否开启二区专用模式 的标志位

int ZoneXDirec = 1;
int PlaceSeedBias = 0;
int GraspSeedBais = 0;
int FirstGraspBias = 0;

int Sent_Accumulation = 0;
int Sent_Accu_Flag = 0;
int Flag11 = 0;

//蓄力相关定义
bool isCharging = false; // 是否正在蓄力
uint32_t  speedIncrease= 0; // 蓄力开始的时间

int LanchFlag = 0; // 二区的发射标志
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
// ! https://github.com/0x1abin/MultiTimer    -----------------------------------------------*/

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int LaunchSpeed1[16] = {0};
int LaunchSpeed2[16] = {0};
int LauchAngle[16] = {0};

void launch_speed_init(void)
{
  for (int i = 0; i < 16; i++)
  {
    switch (i)
    {
    case KEY_L_1:
      LaunchSpeed1[KEY_L_1] = 200;
      LaunchSpeed2[KEY_L_1] = 3600;
      LauchAngle[KEY_L_1] = 41;
      break;
    case KEY_L_2:
      LaunchSpeed1[KEY_L_2] = 200;
      LaunchSpeed2[KEY_L_2] = 3550;
      LauchAngle[KEY_L_2] = 37;
      break;
    case KEY_L_3:
      LaunchSpeed1[KEY_L_3] = 200;
      LaunchSpeed2[KEY_L_3] = 3400;
      LauchAngle[KEY_L_3] = 33;
      break;
    case KEY_L_4:
      LaunchSpeed1[KEY_L_4] = 200;
      LaunchSpeed2[KEY_L_4] = 3500;
      LauchAngle[KEY_L_4] = 29;
      break;
    case KEY_L_5:
      LaunchSpeed1[KEY_L_5] = 200;
      LaunchSpeed2[KEY_L_5] = 3500;
      LauchAngle[KEY_L_5] = 23;
      break;
    case KEY_L_6:
      LaunchSpeed1[KEY_L_6] = 200;
      LaunchSpeed2[KEY_L_6] = 3300;
      LauchAngle[KEY_L_6] = 18;
      break;
    case KEY_L_7:
      LaunchSpeed1[KEY_L_7] = 200;
      LaunchSpeed2[KEY_L_7] = 2500;
      LauchAngle[KEY_L_7] = 0;
      break;
    case KEY_R_1:
      LaunchSpeed1[KEY_R_1] = 200;
      LaunchSpeed2[KEY_R_1] = 3450;
      LauchAngle[KEY_R_1] = 49;
      break;
    case KEY_R_2:
      LaunchSpeed1[KEY_R_2] = 200;
      LaunchSpeed2[KEY_R_2] = 3350;
      LauchAngle[KEY_R_2] = 45;
      break;
    case KEY_R_3:
      LaunchSpeed1[KEY_R_3] = 200;
      LaunchSpeed2[KEY_R_3] = 3300;
      LauchAngle[KEY_R_3] = 41;
      break;
    case KEY_R_4:
      LaunchSpeed1[KEY_R_4] = 200;
      LaunchSpeed2[KEY_R_4] = 3150;
      LauchAngle[KEY_R_4] = 35;
      break;
    case KEY_R_5:
      LaunchSpeed1[KEY_R_5] = 200;
      LaunchSpeed2[KEY_R_5] = 3200;
      LauchAngle[KEY_R_5] = 27;
      break;
    case KEY_R_6:
      LaunchSpeed1[KEY_R_6] = 200;
      LaunchSpeed2[KEY_R_6] = 3200;
      LauchAngle[KEY_R_6] = 21;
      break;
    case KEY_R_7:
      LaunchSpeed1[KEY_R_7] = 0;
      LaunchSpeed2[KEY_R_7] = 0;
      LauchAngle[KEY_R_7] = 0;
      break;
    }
  }
}

void grasp_position_init(void)
{
  for (int i = 0; i < 16; i++)
  {
    switch (i)
    {
    // 靠近3区位置的球的坐标
    case KEY_L_1:
      GraspPostionX[KEY_L_1] = ZoneXDirec * (-1100);
      GraspPostionY[KEY_L_1] = 6400;
      break;
    case KEY_L_2:
      GraspPostionX[KEY_L_2] = ZoneXDirec * (-1600);
      GraspPostionY[KEY_L_2] = 6400;
      break;
    case KEY_L_3:
      GraspPostionX[KEY_L_3] = ZoneXDirec * (-2100);
      GraspPostionY[KEY_L_3] = 6400;
      break;
    case KEY_L_4:
      GraspPostionX[KEY_L_4] = ZoneXDirec * (-2600);
      GraspPostionY[KEY_L_4] = 6400;
      break;
    case KEY_L_5:
      GraspPostionX[KEY_L_5] = ZoneXDirec * (-3100);
      GraspPostionY[KEY_L_5] = 6400;
      break;
    case KEY_L_6:
      GraspPostionX[KEY_L_6] = ZoneXDirec * (-3600);
      GraspPostionY[KEY_L_6] = 6400;
      break;
    case KEY_L_7:
      GraspPostionX[KEY_L_7] = ZoneXDirec * (-3600);
      GraspPostionX[KEY_L_7] = 6400;
      break;

    // 靠近1区球的坐标（nonvalid）
    case KEY_R_1:
      GraspPostionX[KEY_R_1] = ZoneXDirec * (-1100);
      GraspPostionY[KEY_R_1] = 5900;
      break;
    case KEY_R_2:
      LaunchSpeed1[KEY_R_2] = ZoneXDirec * (-1100);
      LaunchSpeed2[KEY_R_2] = 3350;
      LauchAngle[KEY_R_2] = 45;
      break;
    case KEY_R_3:
      LaunchSpeed1[KEY_R_3] = ZoneXDirec * (-1100);
      LaunchSpeed2[KEY_R_3] = 3300;
      LauchAngle[KEY_R_3] = 41;
      break;
    case KEY_R_4:
      LaunchSpeed1[KEY_R_4] = ZoneXDirec * (-1100);
      LaunchSpeed2[KEY_R_4] = 3150;
      LauchAngle[KEY_R_4] = 35;
      break;
    case KEY_R_5:
      LaunchSpeed1[KEY_R_5] = ZoneXDirec * (-1100);
      LaunchSpeed2[KEY_R_5] = 3200;
      LauchAngle[KEY_R_5] = 27;
      break;
    case KEY_R_6:
      LaunchSpeed1[KEY_R_6] = ZoneXDirec * (-1100);
      LaunchSpeed2[KEY_R_6] = 3200;
      LauchAngle[KEY_R_6] = 21;
      break;
    case KEY_R_7:
      LaunchSpeed1[KEY_R_7] = ZoneXDirec * (-1100);
      LaunchSpeed2[KEY_R_7] = 0;
      LauchAngle[KEY_R_7] = 0;
      break;
    }
  }
}

void config_flash_data(void)
{
  // ! 鍐欓厤缃?淇★???????,璋冭瘯鏃跺皢__debug 璁句负9(鎿﹂櫎鍚庡啓锟??????)  1(浠呭啓锟??????)
  if (__debug && __debug < 10)
  {
    HAL_FLASH_Unlock();
    HAL_FLASH_OB_Unlock();
    if (__debug > 5)
      FLASH_Erase_Sector(FLASH_SECTOR_23, FLASH_VOLTAGE_RANGE_3); // 0x081e 0000 - 0x081f ffff
    HAL_Delay(20);
    for (int i = 0; i < sizeof(data_to_flash); i++)
    {
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, 0x081e0012 + i, *((uint8_t *)&data_to_flash + i));
      HAL_Delay(20);
    }
    HAL_FLASH_Lock();
    HAL_FLASH_OB_Lock();
  }
  // ! 璇籉LASH 涓?鐨勯厤缃?淇℃伅
  memcpy((uint8_t *)&data_in_flash, (void *)0x081e0012, sizeof(data_in_flash));

  // * 鍐欒皟璇曢仴鎺у櫒鍦板潃 灏哶_debug 璁句负10 (璇婚厤缃?淇℃伅鍚庡啓鍏?)
  if (__debug >= 10)
  {
    ln3x_set_addr(data_in_flash.my_addr);
    HAL_Delay(200);

    ln3x_reset();
    HAL_Delay(1000);
  }

  ln3x_read_inf(0x01);
  HAL_Delay(10);
}

void my_init(void)
{
  key_init();
  launch_speed_init();
  grasp_position_init();
  // 锟??????鍚疌AN1
  my_can_filter_init_recv_all(&hcan1);
  HAL_CAN_Start(&hcan1);

  // 锟????鍚疌AN2
  my_can_filter_init_recv_all(&hcan2);
  HAL_CAN_Start(&hcan2);

  // 閬ユ帶鍣ㄦ帴鏀跺垵濮嬪寲
  LL_USART_Enable(USART6); // controller
  ln3x_receice_idle_dma_init();

  // 閲岀▼璁℃帴鏀跺垵濮嬪寲
  LL_USART_Enable(UART8); // controller
  odometer_receice_idle_dma_init();

  //  __HAL_UART_ENABLE_IT(&huart7, UART_IT_IDLE);
  //  HAL_UART_Receive_DMA(&huart7, (uint8_t *)RecieveData, 30);
  //
  LL_USART_Enable(UART7);
  LL_USART_EnableIT_RXNE(UART7);
  set_address(0x80);
  run_laser();
  (void)Distance;

  // TIM14瀹氭椂涓?鏂?锟??????鍚?锛?5ms锟??????
  HAL_TIM_Base_Start_IT(&htim14);
  HAL_TIM_Base_Start_IT(&htim13);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);
}

void config_paramater(void)
{
  for (int i = 0; i < 4; i++)
  {
    // 3508閫熷害鐜疨ID
    PID_struct_init(&PidDriveMotoSpeed[i], POSITION_PID, 10000, 10000,
                    7.f, 0.15f, 0.5f);
    // 2006閫熷害鐜疨ID
    PID_struct_init(&PidSteerMotoSpeed[i], POSITION_PID, 10000, 10000,
                    5.0f, 0.08f, 1.5f);
    // 2006浣嶇疆鐜疨ID
    PID_struct_init(&PidSteerMotoAngle[i], POSITION_PID, 10000, 10000,
                    20.f, 0.2f, 5.0f);
    // 杩愬姩鏂瑰悜绾犲亸PID
    PID_struct_init(&PidStaright, POSITION_PID, 4000, 4000, 28, 1, 0);
    // X鍧愭爣鎺у埗PID
    PID_struct_init(&PidCoordinateX, POSITION_PID, 2000, 2000, 20, 0, 0);
    // Y鍧愭爣鎺у埗PID
    PID_struct_init(&PidCoordinateY, POSITION_PID, 2000, 2000, 20, 0, 0);
    // 濮匡拷?锟芥帶鍒禤ID
    PID_struct_init(&PidPosture, POSITION_PID, 8500, 8500, 320, 0, 9);

    // 专供 二区手操 进行姿态锁定的PID
    PID_struct_init(&PidManullyArea2Posture, POSITION_PID, 2400, 2400, 2, 0, 0.1); // 24

    for (int i = 0; i < 4; i++)
    {
      PID_struct_init(&PidM3508Spd[i], POSITION_PID, 10000, 10000,
                      10.f, 0.0f, 0.0f);
    }

    PID_struct_init(&PidM3508Spd[4], POSITION_PID, 10000, 10000,
                    2.f, 0.15f, 0.5f);
    PID_struct_init(&PidM3508Spd[5], POSITION_PID, 10000, 10000,
                    2.f, 0.15f, 0.5f);
    PID_struct_init(&PidM3508Spd[6], POSITION_PID, 10000, 10000,
                    2.f, 0.15f, 0.5f);
    PID_struct_init(&PidM3508Spd[7], POSITION_PID, 10000, 10000,
                    2.f, 0.0f, 0.0f);

    PID_struct_init(&PidM3508Pos[0], POSITION_PID, 3000, 3000,
                    1.f, 0.2f, 10.0f);
    PID_struct_init(&PidM3508Pos[1], POSITION_PID, 3000, 3000,
                    1.f, 0.2f, 10.0f);

    PID_struct_init(&PidM3508Pos[2], POSITION_PID, 3000, 3000,
                    1.f, 0.2f, 10.0f);
    PID_struct_init(&PidM3508Pos[3], POSITION_PID, 3000, 3000,
                    1.f, 0.2f, 10.0f);

    PID_struct_init(&PidGrasp2006Spd, POSITION_PID, 10000, 10000,
                    5.0f, 0.08f, 1.5f);
    // 2006浣嶇疆鐜疨ID
    PID_struct_init(&PidGrasp2006Pos, POSITION_PID, 5000, 5000,
                    0.f, 0.f, 0.f);
  }
}

/*
函数名：夹爪去初始化
输入参数：无
返回值：无
*/
void Claws_Deinit()
{
  // 最先让3508抬升
  M3508TargetPos[0] = 0;		// Ascent Them
  M3508TargetPos[1] = 0;
  HAL_Delay(250);
  
  // 先让 dm电机 向内归位
  pos_cmd[1] = 1.57;
  pos_cmd[2] = -1.57;
	HAL_Delay(750);

  // 再让3508收回
  M3508TargetPos[2] = -10000;
  M3508TargetPos[3] = 10000;
	HAL_Delay(750);
}

/*
函数名：夹爪初始化
输入参数：无
返回值：无
*/
void Claws_Init()
{
  // 先让3508伸出来
	M3508TargetPos[2] = -108000;		// Stretch Claws
  M3508TargetPos[3] = 108000;	
	HAL_Delay(1000);
	
  // 再让 dm电机 向外展开
	EnableMotor1 = 1;		// After stretched, Make claws horizontal.
	EnableMotor2 = 1;
  pos_cmd[1] = 0;
  pos_cmd[2] = 0;
	HAL_Delay(1000);
	
  // 最后让3508放下来
	M3508TargetPos[0] = -290000;		// Decent Them
  M3508TargetPos[1] = 290000;	
	
	HAL_Delay(1000);
}

/*
函数名：抓取+提升稻苗
输入参数：无
返回值：无
*/
void Grasp_Lift_Seed() //
{
  HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(Q2_GPIO_Port, Q2_Pin, GPIO_PIN_SET);
  HAL_Delay(1000);
  PutClawUp;
  HAL_Delay(1300);
}

/*
函数名：放置秧苗

注意事项：由于以蓝区为基准，TargX应小于0

输入参数：第一个目标位置X， 第一个目标位置Y（以蓝区为基准，为红区时（若输入ZONEDIREC=-1），会自动翻转）
X_diff：第一排到第二排的差值，一般为-240
返回值：无
*/
void Place_Seed(int TargX, int TargY, int X_diff, int ZoneXDirec)
{
  move(ZoneXDirec * TargX, TargY, SPEED, 1); // 走到第一排放置区

  PutClawDownButNotAll; // 放下夹爪，但没完全放

  HAL_Delay(1000);

  if (ZoneXDirec == ZONEBLUE_DIRC) // 蓝区时，Q2爪优先放开
  {
    HAL_GPIO_WritePin(Q2_GPIO_Port, Q2_Pin, GPIO_PIN_RESET);
  }
  else // 红区时，Q1爪优先
  {
    HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_RESET);
  }

  move(ZoneXDirec * (TargX + X_diff), TargY + 500, SPEED, 1); // 走到第二排放置区

  if (ZoneXDirec == ZONEBLUE_DIRC) // 红区时，Q1爪后放
  {
    HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_RESET);
  }
  else // 蓝区时，Q2爪后放
  {
    HAL_GPIO_WritePin(Q2_GPIO_Port, Q2_Pin, GPIO_PIN_RESET);
  }

  HAL_Delay(6); //  等待6毫秒，避免调用move函数导致时序冒险
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

  /* USER CODE BEGIN 1 */
  // HAL_Delay(2000);
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART6_UART_Init();
  MX_TIM14_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_UART7_Init();
  MX_SPI4_Init();
  MX_UART8_Init();
  MX_TIM13_Init();
  MX_TIM5_Init();
  MX_TIM12_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(2000);
  my_init();

  // select zone
  if (HAL_GPIO_ReadPin(switch_GPIO_Port, switch_Pin) == 1)
  {
    ZoneXDirec = ZONEBLUE_DIRC;
    PlaceSeedBias = 0;
    GraspSeedBais = 25;
    FirstGraspBias = 5;
  }
  else
  {
    ZoneXDirec = ZONERED_DIRC;
    PlaceSeedBias = -40;
    GraspSeedBais = 20;
    FirstGraspBias = 30;
  }

  config_paramater();
  config_flash_data();
  start_motor(&hcan2, 0x101);
  HAL_Delay(200);
  start_motor(&hcan2, 0x102);
  HAL_Delay(200);
  start_motor(&hcan2, 0x103);

  Servo_Set_Angle_L(100);

  // sjj.change(for safe)

  //	HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_SET);
  //  HAL_GPIO_WritePin(Q2_GPIO_Port, Q2_Pin, GPIO_PIN_SET);

  // If the Laser is still OFF, Keep on sending signal;
  //	while(!LaserEnabled)
  //	{
  //		run_laser();
  //	}

  // if laser is working ,A bebe.
  HAL_Delay(10000);
  HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1, 1000);
  HAL_Delay(3000);
  HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    for (int i = 0; i < 16; i++)
    {
      if ((KeyScanCode[i].flag) == 1)
      {
        int Area = (int)(odometer_data.y / 4000); // 每个区域的宽度大概是4000左右
        switch (Area)
        {
          ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        case 0: // 一区
        {
          switch (i)
          {
            case KEY_L_1: // 一区所有动作（一键全部完成）
            {
              Claws_Init();
              /*---------------------夹1-------------------*/
              move(ZoneXDirec * -1375 + FirstGraspBias, 600, SPEED, 0.5); // 走到跟前
              HAL_Delay(10);

              CorrectFlag = 1;                                         // 启用触碰开关
              move(ZoneXDirec * -1360 + FirstGraspBias, 200, SPEED, 5); // 走上前去，直到碰撞开关撞上边界

              Grasp_Lift_Seed(); // 夹取并提升秧苗

              /*---------------------放1-------------------*/
              Place_Seed(-1230 + PlaceSeedBias, 2390, -240, ZoneXDirec); // 放置秧苗    // 第一个参数越负，放苗越靠近中轴线

              /*---------------------夹2-------------------*/
              move(ZoneXDirec * -2370 + GraspSeedBais, 3050, SPEED, 0.1); // 走到跟前
              HAL_Delay(6);

              CorrectFlag = 1;                                         // 启用触碰开关
              move(ZoneXDirec * -2375 + GraspSeedBais, 200, SPEED, 5); // 走上前去，直到碰撞开关撞上边界

              Grasp_Lift_Seed(); // 夹取并提升秧苗

              /*---------------------放2-------------------*/
              Place_Seed(-2240 + PlaceSeedBias, 2390, -260, ZoneXDirec); // 放置秧苗

              /*---------------------夹3-------------------*/
              move(ZoneXDirec * -3370 + GraspSeedBais, 3050, SPEED, 0.1); // 走到跟前
              HAL_Delay(6);

              CorrectFlag = 1;                                         // 启用触碰开关
              move(ZoneXDirec * -3375 + GraspSeedBais, 200, SPEED, 5); // 走上前去，直到碰撞开关撞上边界

              Grasp_Lift_Seed(); // 夹取并提升秧苗

              /*---------------------放3-------------------*/
              Place_Seed(-3240 + PlaceSeedBias, 2390, -260, ZoneXDirec); // 放置秧苗

              /*---------------------去二区-------------------*/
              HAL_Delay(500);
							move_rate(ZoneXDirec * (-3240 + PlaceSeedBias), 3250, SPEED, 0.5, 0.8);
							
              move_rate(ZoneXDirec * -370, 3250, SPEED, 5, 0.85);    // 这一句
              HAL_Delay(6);

              move_rate(ZoneXDirec * -170, 1800, SPEED, 5, 0.85);
              HAL_Delay(6);

              HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_SET);
              HAL_GPIO_WritePin(Q2_GPIO_Port, Q2_Pin, GPIO_PIN_SET);
              PutClawUp;

              move_rate(ZoneXDirec * 750, 4330, SPEED, 10, 0.85);
              HAL_Delay(6);

              M3508TargetSpd[0] = 150; // 启动摩擦轮
              M3508TargetSpd[1] = 2250;
              M3508TargetSpd[2] = 2250;

              Start_Area2 = 1; // 撞墙之后，启动二区专用模式
              MoveMode = SPECIAL_AREA2;

              Open_BackGate;
            }
            break;

            case KEY_L_2: //	手动启动激光
            {
              run_laser();
            }
            break;

            case KEY_L_3: //	一区重试
            {
              update_odometer('X', 0);
              update_odometer('Y', 0);

              Start_Area2 = 0;
              MoveMode = COORDINATEABS;
            }
            break;

            case KEY_L_4:   // 二区重试
            {
              update_odometer('X', 0);
              update_odometer('Y', 5200);

              Start_Area2 = 1;
              MoveMode = SPECIAL_AREA2;
            }
            break;

            case KEY_L_5:   // 夹爪 去初始化
            {
              Claws_Deinit();
            }
            break;

            case KEY_L_6:   // 夹爪 初始化
            {
              Claws_Init();
            }
            break;

            case KEY_L_7:   // 从远往回夹
            {
              Claws_Init();
              /*---------------------夹1-------------------*/

              move(ZoneXDirec * -3370 + GraspSeedBais, 1000, SPEED, 0.1); // 走到跟前
              HAL_Delay(6);

              CorrectFlag = 1;                                         // 启用触碰开关
              move(ZoneXDirec * -3375 + GraspSeedBais, 200, SPEED, 5); // 走上前去，直到碰撞开关撞上边界

              Grasp_Lift_Seed(); // 夹取并提升秧苗
              /*---------------------放1-------------------*/
              Place_Seed(-3230 + PlaceSeedBias, 2390, -240, ZoneXDirec); // 放置秧苗    // 第一个参数越负，放苗越靠近中轴线

              /*---------------------夹2-------------------*/
              move(ZoneXDirec * -2370 + GraspSeedBais, 3050, SPEED, 0.1); // 走到跟前
              HAL_Delay(6);

              CorrectFlag = 1;                                         // 启用触碰开关
              move(ZoneXDirec * -2375 + GraspSeedBais, 200, SPEED, 5); // 走上前去，直到碰撞开关撞上边界

              Grasp_Lift_Seed(); // 夹取并提升秧苗

              /*---------------------放2-------------------*/
              Place_Seed(-2230 + PlaceSeedBias, 2390, -240, ZoneXDirec); // 放置秧苗

              /*---------------------夹3-------------------*/
              move(ZoneXDirec * -1375 + FirstGraspBias, 3050, SPEED, 0.5); // 走到跟前
              HAL_Delay(10);

              CorrectFlag = 1;                                         // 启用触碰开关
              move(ZoneXDirec * -1360 + FirstGraspBias, 200, SPEED, 5); // 走上前去，直到碰撞开关撞上边界

              Grasp_Lift_Seed(); // 夹取并提升秧苗

              /*---------------------放3-------------------*/
              Place_Seed(-1230 + PlaceSeedBias, 2390, -240, ZoneXDirec); // 放置秧苗
              
              /*---------------------去二区-------------------*/
              HAL_Delay(500);
              move(ZoneXDirec * -370, 3250, SPEED, 0.05);    // 这一句
              HAL_Delay(6);

              move_rate(ZoneXDirec * -170, 1800, SPEED, 5, 0.9);
              HAL_Delay(6);

              HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_SET);
              HAL_GPIO_WritePin(Q2_GPIO_Port, Q2_Pin, GPIO_PIN_SET);
              PutClawUp;

              move_rate(ZoneXDirec * 750, 4330, SPEED, 10, 0.9);
              HAL_Delay(6);

              M3508TargetSpd[0] = 150; // 启动摩擦轮
              M3508TargetSpd[1] = 2250;
              M3508TargetSpd[2] = 2250;

              Start_Area2 = 1; // 撞墙之后，启动二区专用模式
              MoveMode = SPECIAL_AREA2;

              Open_BackGate;
            }
            break;

            default: break;
          }
        }
        break;

          ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
          // Area_2
        case 1:
        {
          if (Start_Area2 == 1)
          {
            MoveMode = SPECIAL_AREA2;
          }

          if (i == KEY_L_2)
          {
            run_laser();
          }

          else if(i == KEY_L_3) //	一区重试
          {
            update_odometer('X', 0);
            update_odometer('Y', 0);

            Start_Area2 = 0;
            MoveMode = COORDINATEABS;
          }

          else if(i == KEY_L_4) //	二区重试
          {
            update_odometer('X', 0);
            update_odometer('Y', 5200);

            Start_Area2 = 1;
            MoveMode = SPECIAL_AREA2;
          }

          else if(i == KEY_L_5) //	夹爪 去初始化
          {
            Claws_Deinit();
          }

          else if(i == KEY_L_6) //	夹爪 初始化
          {
            Claws_Init();
          }

          else if (i == KEY_R_1)    // 开屁股
          {
            Open_BackGate;
            M3508TargetSpd[0] = 150; // 启动摩擦轮
            M3508TargetSpd[1] = 2250;
            M3508TargetSpd[2] = 2250;

            Start_Area2 = 1; // 撞墙之后，启动二区专用模式
            MoveMode = SPECIAL_AREA2;
          }

          else if (i == KEY_R_2)    // 关屁股
          {
            Close_BackGate;
          }

          else if (i == KEY_R_3) 
          {
            Send_BallOut; // 发射球
          } 
          
          else if (i == KEY_R_4)    // 高速发射
          {
            M3508TargetSpd[0] = 200; // 启动摩擦轮
            M3508TargetSpd[1] = 3000;
            M3508TargetSpd[2] = 3000;
          }


          else if (i == KEY_R_5)    // 低速发射
          {
            M3508TargetSpd[0] = 150; // 启动摩擦轮
            M3508TargetSpd[1] = 2250;
            M3508TargetSpd[2] = 2250;
          }

          else
          {
          }
        }
        break;

          ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
          // Area3
        case 2:
        {
          if (i == 1)
          {
            M3508TargetSpd[0] = 200;
            M3508TargetSpd[1] = 3000;
            M3508TargetSpd[2] = 3000;
            M3508TargetSpd[3] = 8000;
            pos_cmd[0] = J4310UP;
          }
          else if (i == 2)
          {
            M3508TargetSpd[0] = 0;
            M3508TargetSpd[1] = 0;
            M3508TargetSpd[2] = 0;
            M3508TargetSpd[3] = 0;
            pos_cmd[0] = J4310DOWN;
          }
          else if (i == KEY_L_1)
          {
            M3508TargetSpd[3] = 8000;
            pos_cmd[0] = J4310UP;
            move_abs(100, 10500, 'y');
            move_abs(100, 10000, 'x');
          }
          else if (i == KEY_L_2)
          {
            //							turn_angle(90);
            T = 90;
            move_abs(-3500, 9000, 'x');
            M3508TargetSpd[0] = 1500;
            M3508TargetSpd[1] = 500;
            M3508TargetSpd[2] = 500;
            Servo_Set_Angle_L(175);
            HAL_Delay(2000);
            Servo_Set_Angle_L(100);
          }
        }
        break;
        }
        KeyScanCode[i].flag = 0;
      }
      else if(KeyScanCode[KEY_R_3].flag == 0)
			{
        Sent_Accu_Flag ++;
				if (Sent_Accumulation > 0 || Sent_Accu_Flag > 1000000)
        {
          Sent_Accumulation = 0;
          Sent_Accu_Flag = 0;
        }
			}

      
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 8;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
   */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
