/*
 * @Author: scy
 * @Date: 2023-12-30 12:59:25
 * @LastEditors: scy
 * @LastEditTime: 2024-01-01 14:50:00
 * @FilePath: \MDK-ARMf:\Intelligent Car\competition item\Robocon\RoboconR2\BSP\Inc\control.h
 * @Description:
 */
#ifndef __CONTROL_H
#define __CONTROL_H
#include "pid.h"
#include "bsp_can.h"
#include "FS_IA6.h"
#include "math.h"
#include "AS5047.h"
#include "math.h"
#define PI 3.1415926
#define RADIUS 0.425	  	// �?�?心距
#define MAXREMOTE 950 		// 遥感最大数�?
#define MAXRPM 5000
// 减速前最大转速（0~8911）M3508减速比19�?1，减速后最大转速为469rpm

#define STOP 0
#define SPIN 1
#define STRAIGHT 2
#define COORDINATE 3
#define COORDINATEABS 4
#define SPECIAL_AREA2 5
#define AUTOMAXSPEED 2000

typedef struct
{
	//	chassis_drive_motor_s ChassisDriveMotor[4];		// 驱动电机
	//	chassis_steer_motor_s ChassisSteerMotor[4];		// �?动电�?
	float vx;
	float vy;
	float vw;
	float DriveTargetSpeed[4]; // 驱动电机的目标转速（�?/分钟、减速比前）
	float SteerTargetAngle[4]; // �?动电机的�?标�?�度�?0~360°�?
	float SteerAngle[4];	   // �?动电机的当前角度
	float ChassisYaw;		   // 陀螺仪的�?�度信息
	float ChassisPitch;
	float ChassisRoll;
} chassis_handle_s;
extern int LaserWaitFlag;
extern int LaserEnabled;
extern float T ;
extern int16_t DriveTargetSpeed[4];
extern int16_t SteerTargetSpeed[4];
extern int16_t SteerTargetAngle[4];
extern int ControlMode;

extern int MoveMode;
extern float RemoteAngle;
extern float TargetSpeed;
extern float TargetAngle;
extern float TargetX;
extern float TargetY;

extern float TargetXAbs;
extern float TargetYAbs;
extern uint8_t YawArriveFlag;
extern float TargetYaw;
extern int32_t M3508TargetPos[4];
extern int32_t M3508TargetSpd[4];
extern float CoordinateX;
extern float CoordinateY;
extern float TestFlag;
void m3508_speed_control(void);
void m2006_speed_control(void);
void m2006_angle_control(void);
void set_angle(int16_t angle);
void set_speed(int16_t SpeedOne, int16_t SpeedTow, int16_t SpeedThree, int16_t SpeedFour);
void drive_speed_calculate(float ChassisVx, float ChassisVy, float ChassisVw);
void chassis_calculate(float ChassisVx, float ChassisVy, float ChassisVw);
void Spin_Control(void);
void turn_angle(int angle);
void turn_angle_Area2(int angle);
void staright_odometer(void);
void coordinate_odometer(void);
void coordinate_move(float x, float y);
void coordinate_move_increment(float x, float y);
void coordinate_odometer_abs(void);
void move_abs(float x, float y,char EarlierDer);
void move(float x,float y,int Speed,float k);
void move_two(float x, float y, int Speed, float k);
void move_two_rate(float x, float y, int Speed, float k, float slow_rate);
void move_rate(float x, float y, int Speed, float k, float rate);
extern float Vx_FromWorld2Local(int Vx, int Vy, int Vw);
extern float Vy_FromWorld2Local(int Vx, int Vy, int Vw);
extern float Vw_FromWorld2Local(int Vx, int Vy, int Vw);
void Area2_ManullyControl();

void m3508_speed_control_1_4(void);
void LeftM3508_angle_control(void);
void StretchM3508_angle_control(void);
void m3508_speed_control_5_8(void);
void Servo_Set_Angle_L(float angle);
void grasp_ball(int Speed1, int Speed2, int Yaw);
#endif
