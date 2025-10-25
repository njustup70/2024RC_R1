/*
 * @Author: scy
 * @Date: 2024-02-25 11:29:06
 * @LastEditors: scy
 * @LastEditTime: 2024-06-09 21:36:59
 * @FilePath: \MDK-ARMf:\Intelligent Car\competition item\Robocon\chassis(R1)\BSP\Src\control.c
 * @Description:
 */
#include "control.h"
#include "string.h"
#include "FS_IA6.h"
#include "math.h"
#include "AS5047.h"
#include "pid.h"
#include "psk_ps.h"
#include "tim.h"
#include "laser.h"
// #include "math.h"
int LaserWaitFlag = 0;						// åœ¨æ¿€å…‰çº æ­£åæ ‡æ—¶ç­‰å¾…æ¿€å…‰åæ ‡æ›´æ–°åå†æ›´æ–°å…¨åœºå®šä½åæ ?  ä¸?0æ—¶æ ‡å¿—æ¿€å…‰æ•°æ?æ›´æ–°
int LaserEnabled = 0;						// æ¿€å…‰æ˜¯å¦å¯åŠ?
int16_t DriveTargetSpeed[4] = {0, 0, 0, 0}; // é©±åŠ¨ç”µæœºé€Ÿåº¦
int16_t SteerTargetSpeed[4] = {0, 0, 0, 0}; // è½?åŠ¨ç”µæœºé€Ÿåº¦
int16_t SteerTargetAngle[4] = {0, 0, 0, 0}; // è½?åŠ¨ç”µæœºç›®æ ‡è?’åº¦
int16_t DriveDirection[4] = {0, 0, 0, 0};	// é©±åŠ¨ç”µæœºé€Ÿåº¦æ–¹å‘ï¼?1ä¸ºæ?£è½¬ï¼?-1ä¸ºåè½?ï¼?

float SteerAngle[4];						  // é¥æ„Ÿè®¡ç®—å‡ºçš„è§’åº¦(å¼§åº¦åˆ?)
float LastSteerTargetAngle[4] = {0, 0, 0, 0}; // ä¸Šæ?¡é¥æ„Ÿè?¡ç®—å‡ºçš„è§’åº¦(å¼§åº¦åˆ?)
int ControlMode = 0;						  // åº•ç›˜æ§åˆ¶æ¨¡å¼
int MoveMode = 0;							  // åº•ç›˜è¿åŠ¨æ¨¡å¼

float TargetSpeed = 0; // åº•ç›˜è¿åŠ¨ç›?æ ‡é€Ÿåº¦
float TargetAngle = 0; // åº•ç›˜è¿åŠ¨ç›?æ ‡ç›´çº¿è?’åº¦
float NowAngle = 0;	   // åº•ç›˜è¿åŠ¨ç›´çº¿è§’åº¦
float NowYaw;		   // åº•ç›˜å½“å‰åèˆªè§?
float TargetX = 0;	   // åº•ç›˜ç›?æ ‡Xå¢é‡åæ ‡
float TargetY = 0;	   // åº•ç›˜ç›?æ ‡Yå¢é‡åæ ‡
float CoordinateX = 0;
float CoordinateY = 0;
float PostureTarget = 0;

float TargetXAbs = 0;
float TargetYAbs = 0;
float TargetYaw = 0;
int32_t M3508TargetSpd[4]; // å‘å°„æ‘©æ“¦è½?ä¼ é€å¸¦ç”µæœº
int32_t M3508TargetPos[4]; // æŠ?å‡æœºæ„å’Œä¼¸ç¼©è£…ç½®
uint8_t YawArriveFlag = 0; // åèˆªè§’ç»ˆæ­¢åˆ¤æ–?æ ‡å¿—ä½?

float T = 0;
float TestFlag = 0;
/**
 * @description: åº•ç›˜é©±åŠ¨ç”µæœºé€Ÿåº¦ã€è?’åº¦è®¡ç®—
 * @paramï¼šåº•ç›˜çš„ä¸‰ä¸ªé€Ÿåº¦vx,vy,vw(0~1000)
 * @returnï¼šæ— ï¼Œç›´æ¥æ”¹å˜DriveTargetSpeedã€SteerTargetAngle
 */
void drive_speed_calculate(float ChassisVx, float ChassisVy, float ChassisVw)
{
	float k = 0;
	int Deviation = 1;
	k = MAXRPM / sqrt(pow(MAXREMOTE - MAXREMOTE * RADIUS * sin(PI / 4), 2) + pow(MAXREMOTE - MAXREMOTE * RADIUS * cos(PI / 4), 2));
	float x[4], y[4];
	x[0] = ChassisVx + ChassisVw * RADIUS * sin(PI / 4);
	y[0] = ChassisVy + ChassisVw * RADIUS * cos(PI / 4);

	x[1] = ChassisVx + ChassisVw * RADIUS * sin(PI / 4);
	y[1] = ChassisVy - ChassisVw * RADIUS * cos(PI / 4);

	x[2] = ChassisVx - ChassisVw * RADIUS * sin(PI / 4);
	y[2] = ChassisVy + ChassisVw * RADIUS * cos(PI / 4);

	x[3] = ChassisVx - ChassisVw * RADIUS * sin(PI / 4);
	y[3] = ChassisVy - ChassisVw * RADIUS * cos(PI / 4);
	if ((ChassisVx == 0) && (ChassisVy == 0) && (ChassisVw == 0))
	{
		for (int i = 0; i < 4; i++)
		{
			SteerAngle[i] = LastSteerTargetAngle[i];
		}
	}
	else // è®¡ç®—è§’åº¦ï¼?-180~180ï¼?
	{
		for (int i = 0; i < 4; i++)
		{
			SteerAngle[i] = atan2(y[i], x[i]);
		}
	}
	for (int i = 0; i < 4; i++)
	{
		if (SteerAngle[i] - LastSteerTargetAngle[i] > PI / 2)
		{
			SteerAngle[i] = fmodf(SteerAngle[i] - PI, 2 * PI);
			DriveDirection[i] = -1;
		}
		else if (SteerAngle[i] - LastSteerTargetAngle[i] < -PI / 2)
		{
			SteerAngle[i] = fmodf(SteerAngle[i] + PI, 2 * PI);
			DriveDirection[i] = -1;
		}
		else
		{
			DriveDirection[i] = 1;
		}
	}
	for (int i = 0; i < 4; i++)
	{
		LastSteerTargetAngle[i] = SteerAngle[i];
		if (SteerAngle[i] < 0)
		{
			SteerAngle[i] += 2 * PI;
		}
		SteerAngle[i] = SteerAngle[i] * 180 / PI;
		SteerTargetAngle[i] = SteerAngle[i] * 45.51;
		DriveTargetSpeed[i] = sqrt(pow(x[i], 2) + pow(y[i], 2)) * k * DriveDirection[i];
	}
}
/**
 * @description: åº•ç›˜é©±åŠ¨ç”µæœºé€Ÿåº¦ã€è?’åº¦è®¡ç®—(è‡?åŠ?)
 * @paramï¼šåº•ç›˜çš„ä¸‰ä¸ªé€Ÿåº¦vx,vy,vw(0~1000)
 * @returnï¼šæ— ï¼Œç›´æ¥æ”¹å˜DriveTargetSpeedã€SteerTargetAngle
 */
void chassis_calculate(float ChassisVx, float ChassisVy, float ChassisVw)
{
	int Deviation = 1;
	float x[4], y[4];
	x[0] = ChassisVx + ChassisVw * RADIUS * sin(PI / 4);
	y[0] = ChassisVy + ChassisVw * RADIUS * cos(PI / 4);

	x[1] = ChassisVx + ChassisVw * RADIUS * sin(PI / 4);
	y[1] = ChassisVy - ChassisVw * RADIUS * cos(PI / 4);

	x[2] = ChassisVx - ChassisVw * RADIUS * sin(PI / 4);
	y[2] = ChassisVy + ChassisVw * RADIUS * cos(PI / 4);

	x[3] = ChassisVx - ChassisVw * RADIUS * sin(PI / 4);
	y[3] = ChassisVy - ChassisVw * RADIUS * cos(PI / 4);
	if ((ChassisVx == 0) && (ChassisVy == 0) && (ChassisVw == 0))
	{
		for (int i = 0; i < 4; i++)
		{
			SteerAngle[i] = LastSteerTargetAngle[i];
		}
	}
	else // è®¡ç®—è§’åº¦ï¼?-180~180ï¼?
	{
		for (int i = 0; i < 4; i++)
		{
			SteerAngle[i] = atan2(y[i], x[i]);
		}
	}
	for (int i = 0; i < 4; i++)
	{
		if (SteerAngle[i] - LastSteerTargetAngle[i] > PI / 2)
		{
			SteerAngle[i] = fmodf(SteerAngle[i] - PI, 2 * PI);
			DriveDirection[i] = -1;
		}
		else if (SteerAngle[i] - LastSteerTargetAngle[i] < -PI / 2)
		{
			SteerAngle[i] = fmodf(SteerAngle[i] + PI, 2 * PI);
			DriveDirection[i] = -1;
		}
		else
		{
			DriveDirection[i] = 1;
		}
	}
	for (int i = 0; i < 4; i++)
	{
		LastSteerTargetAngle[i] = SteerAngle[i];
		if (SteerAngle[i] < 0)
		{
			SteerAngle[i] += 2 * PI;
		}
		SteerAngle[i] = SteerAngle[i] * 180 / PI;
		SteerTargetAngle[i] = SteerAngle[i] * 45.51;
		DriveTargetSpeed[i] = sqrt(pow(x[i], 2) + pow(y[i], 2)) * DriveDirection[i];
	}
	//	// è®¡ç®—è§’åº¦
	//	for (int i = 0; i < 4; i++)
	//	{
	//		SteerAngle[i] = atan2(y[i], x[i]);
	//		if (SteerAngle[i] < 0)
	//		{
	//			SteerAngle[i] += 2 * PI;
	//		}
	//	}
	//	for (int i = 0; i < 4; i++)
	//	{
	//		SteerAngle[i] = SteerAngle[i] * 180 / PI;
	//		SteerTargetAngle[i] = SteerAngle[i] * 45.51;
	//		// è½?é€Ÿè?¡ç®—
	//		DriveTargetSpeed[i] = sqrt(pow(x[i], 2) + pow(y[i], 2));
	//	}
}

void Area2_ManullyControl()
{
	if (Sw[2] == -1)      // ³µÌå×ø±êÏµÊÖ¿ØÒÆ¶¯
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
        else      // ´óµØ×ø±êÏµÊÖ¿ØÒÆ¶¯
        {
          int InputVx = control_stat.channel[2];
          int InputVy = control_stat.channel[3];

          float MoveAngle = atan2(InputVy, InputVx);
          if ((MoveAngle > PI / 4 && MoveAngle < 3 * PI / 4) || (MoveAngle < -PI / 4 && MoveAngle > -3 * PI / 4))
            InputVx = 0;
          else
            InputVy = 0;

		// if(InputVx < 550 && InputVx > -550)
		// {
		// 	InputVx = 0;
		// }
		// if(InputVy < 550 && InputVy > -550)
		// {
		// 	InputVy = 0;
		// }

        // float PostureOutManully = posture_angle_pid_calc(&PidManullyArea2Posture, T, odometer_data.yaw);

        // drive_speed_calculate(cos(odometer_data.yaw / 180 * PI) * InputVx + sin(odometer_data.yaw / 180 * PI) * InputVy,
		// 						sin(-odometer_data.yaw / 180 * PI) * InputVx + cos(odometer_data.yaw / 180 * PI) * InputVy,
		// 						PostureOutManully);
		drive_speed_calculate(cos(odometer_data.yaw / 180 * PI) * InputVx + sin(odometer_data.yaw / 180 * PI) * InputVy,
                                sin(-odometer_data.yaw / 180 * PI) * InputVx + cos(odometer_data.yaw / 180 * PI) * InputVy,
                                control_stat.channel[0]);
        }
}




/**de
 * @descrip/tion: é‡Œç¨‹è®¡æ§åˆ¶ç›´çº¿è¿åŠ?
 * @param null
 * @return null
 */
void staright_odometer(void)
{
	static float PostureOut = 0;
	static float StarightOut = 0;
	PostureOut = pid_calc(&PidPosture, odometer_data.yaw, 0);
	if (TargetX == 0 && TargetY > 0)
	{
		StarightOut = pid_calc(&PidStaright, odometer_data.x, CoordinateX);
		chassis_calculate(StarightOut, TargetSpeed, -PostureOut);
	}
	else if (TargetX == 0 && TargetY < 0)
	{
		StarightOut = pid_calc(&PidStaright, odometer_data.x, CoordinateX);
		chassis_calculate(StarightOut, -TargetSpeed, -PostureOut);
	}
	else
	{
		StarightOut = pid_calc(&PidStaright, odometer_data.y, CoordinateY + ((odometer_data.x - CoordinateX) * tan(TargetAngle)));
		chassis_calculate(TargetSpeed * cos(TargetAngle), TargetSpeed * sin(TargetAngle) + StarightOut, -PostureOut);
	}
}
/**de
 * @descrip/tion: é‡Œç¨‹è®¡æ§åˆ¶åæ ?
 * @param int xï¼Œint y
 * @return null
 */
void coordinate_odometer(void)
{
	static float CorrdinateXOut = 0;
	static float CorrdinateYOut = 0;
	static float PostureOut = 0;
	static float StarightOut = 0;
	PostureOut = pid_calc(&PidPosture, odometer_data.yaw, 0);
	CorrdinateXOut = pid_calc(&PidCoordinateX, odometer_data.x, CoordinateX + TargetX);
	CorrdinateYOut = pid_calc(&PidCoordinateY, odometer_data.y, CoordinateY + TargetY);
	chassis_calculate(CorrdinateXOut, CorrdinateYOut, -PostureOut);
}
/****************************************************/
void coordinate_move_abs(float x, float y)
{
	if (myabs(x - odometer_data.x) < 10 && (y - odometer_data.y) >= 0)
	{
		TargetAngle = PI / 2;
		for (int i = 0; i < 4; i++)
		{
			SteerAngle[i] = PI / 2;
			LastSteerTargetAngle[i] = PI / 2;
		}
	}
	else if (myabs(x - odometer_data.x) < 10 && (y - odometer_data.y) < 0)
	{
		TargetAngle = PI / 2;
		for (int i = 0; i < 4; i++)
		{
			SteerAngle[i] = -PI / 2;
			LastSteerTargetAngle[i] = PI / 2;
		}
	}
	else if (myabs(y - odometer_data.y) < 10 && (x - odometer_data.x) >= 0)
	{
		TargetAngle = 0;
		for (int i = 0; i < 4; i++)
		{
			SteerAngle[i] = 0;
			LastSteerTargetAngle[i] = 0;
		}
	}
	else
	{
		TargetAngle = 0;
		for (int i = 0; i < 4; i++)
		{
			SteerAngle[i] = PI;
			LastSteerTargetAngle[i] = 0;
		}
	}
	for (int i = 0; i < 4; i++)
	{
		if (TargetAngle < 0)
			SteerTargetAngle[i] = 360 + (TargetAngle * 180 / PI);
		else
			SteerTargetAngle[i] = TargetAngle * 180 / PI;
		SteerTargetAngle[i] *= 45.51;
	}
	HAL_Delay(500);
	MoveMode = COORDINATEABS;
	while (YawArriveFlag < 10)
	{
		HAL_Delay(1);
	}
	MoveMode = STOP;
}
void move(float x, float y, int Speed, float k)
{
	float MoveLength = 0; // æœ?æ¬¡ç§»åŠ¨çš„è·ç??
	int SpeedX = 0;
	int SpeedY = 0;
	int Flag = 0;
	if (myabs(x - odometer_data.x) >= myabs(y - odometer_data.y))
	{
		Flag = 0;
	}
	else
	{
		k = 1 / k;
		Flag = 1;
	}
	TargetXAbs = x;
	TargetYAbs = y;
	MoveLength = sqrt((x - odometer_data.x) * (x - odometer_data.x) + (y - odometer_data.y) * (y - odometer_data.y));
	MoveMode = COORDINATEABS;
	while (YawArriveFlag < 10 && ((Crash[0] == 1 || Crash[1] == 1) || CorrectFlag == 0))
	{
		if (Flag == 0)
		{
			SpeedX = k * myabs(x - odometer_data.x) * Speed * sqrt(1.0 / ((k * k * myabs(x - odometer_data.x) * myabs(x - odometer_data.x)) + (myabs(y - odometer_data.y) * myabs(y - odometer_data.y))));
			SpeedY = myabs(y - odometer_data.y) * Speed * sqrt(1.0 / ((k * k * myabs(x - odometer_data.x) * myabs(x - odometer_data.x)) + (myabs(y - odometer_data.y) * myabs(y - odometer_data.y))));
		}
		else
		{
			SpeedX = myabs(x - odometer_data.x) * Speed * sqrt(1.0 / ((k * k * myabs(y - odometer_data.y) * myabs(y - odometer_data.y)) + (myabs(x - odometer_data.x) * myabs(x - odometer_data.x))));
			SpeedY = k * myabs(y - odometer_data.y) * Speed * sqrt(1.0 / ((k * k * myabs(y - odometer_data.y) * myabs(y - odometer_data.y)) + (myabs(x - odometer_data.x) * myabs(x - odometer_data.x))));
		}

		if (fmax((sqrt((x - odometer_data.x) * (x - odometer_data.x) + (y - odometer_data.y) * (y - odometer_data.y))) < MoveLength * 0.15, 300))
		{
			// Xåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateX, POSITION_PID, SpeedX, SpeedX, 10, 0, 0);
			// Yåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateY, POSITION_PID, SpeedY, SpeedY, 10, 0, 0);
			PID_struct_init(&PidPosture, POSITION_PID, 7000, 7000, 120, 0, 4);
		}
		else
		{
			// Xåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateX, POSITION_PID, SpeedX, SpeedX, 20, 0, 0);
			// Yåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateY, POSITION_PID, SpeedY, SpeedY, 20, 0, 0);
		}
	}

	MoveMode = STOP;
	PID_struct_init(&PidPosture, POSITION_PID, 8500, 8500, 320, 0, 9);
	if (CorrectFlag == 1)
	{
		update_odometer('J', 0);
		update_odometer('Y', 250); // 5875-500ä¸?å¿ƒå?™åæ ?
		//		  Test_X=Distance*1000;
		LaserWaitFlag = 1;
		while (LaserWaitFlag)
		{
			HAL_Delay(1);
		}

		// sjj.change
		if (ZoneXDirec == 1) // é›·è¾¾è·ç?»æ›´æ–?
		{
			update_odometer('X', -(4300 - (Distance * 1000))); // ä¸€åŒºé›·è¾¾åæ ‡ä¿®æ”?
		}
		else
		{
			update_odometer('X', Distance * 1000 - 940); // äºŒåŒºé›·è¾¾åæ ‡ä¿?æ”?
		}

		CorrectFlag = 0;
	}

	HAL_Delay(6);
}

/// @brief ÒÆ¶¯£¨ËÙÂÊ¿É¿Ø°æ£©
/// @param x £ºÄ¿±êµÄx×ø±ê
/// @param y £ºÄ¿±êµÄy×ø±ê
/// @param Speed £ºÒÆ¶¯µÄËÙ¶È
/// @param k £ºÒÆ¶¯µÄÇúÏß£¨0-1ÎªYÓÅÏÈ£¬ 1-ÎŞÇîÎªXÓÅÏÈ£©
/// @param rate £º×îÖÕ¼õËÙµÄËÙÂÊ£¬ÈôÖ±½Óµ÷ÓÃmove£¬¸ÃÖµÎª0.5
void move_rate(float x, float y, int Speed, float k, float rate)
{
	float MoveLength = 0; // æœ?æ¬¡ç§»åŠ¨çš„è·ç??
	int SpeedX = 0;
	int SpeedY = 0;
	int Flag = 0;
	if (myabs(x - odometer_data.x) >= myabs(y - odometer_data.y))
	{
		Flag = 0;
	}
	else
	{
		k = 1 / k;
		Flag = 1;
	}
	TargetXAbs = x;
	TargetYAbs = y;
	MoveLength = sqrt((x - odometer_data.x) * (x - odometer_data.x) + (y - odometer_data.y) * (y - odometer_data.y));
	MoveMode = COORDINATEABS;
	while (YawArriveFlag < 10 && ((Crash[0] == 1 || Crash[1] == 1) || CorrectFlag == 0))
	{
		if (Flag == 0)
		{
			SpeedX = k * myabs(x - odometer_data.x) * Speed * sqrt(1.0 / ((k * k * myabs(x - odometer_data.x) * myabs(x - odometer_data.x)) + (myabs(y - odometer_data.y) * myabs(y - odometer_data.y))));
			SpeedY = myabs(y - odometer_data.y) * Speed * sqrt(1.0 / ((k * k * myabs(x - odometer_data.x) * myabs(x - odometer_data.x)) + (myabs(y - odometer_data.y) * myabs(y - odometer_data.y))));
		}
		else
		{
			SpeedX = myabs(x - odometer_data.x) * Speed * sqrt(1.0 / ((k * k * myabs(y - odometer_data.y) * myabs(y - odometer_data.y)) + (myabs(x - odometer_data.x) * myabs(x - odometer_data.x))));
			SpeedY = k * myabs(y - odometer_data.y) * Speed * sqrt(1.0 / ((k * k * myabs(y - odometer_data.y) * myabs(y - odometer_data.y)) + (myabs(x - odometer_data.x) * myabs(x - odometer_data.x))));
		}

		if (fmax((sqrt((x - odometer_data.x) * (x - odometer_data.x) + (y - odometer_data.y) * (y - odometer_data.y))) < MoveLength * 0.15, 300))
		{
			// Xåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateX, POSITION_PID, SpeedX, SpeedX, 20 * rate, 0, 0);
			// Yåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateY, POSITION_PID, SpeedY, SpeedY, 20 * rate, 0, 0);

			// ·½Ïò»·×îĞ¡Ò²ÓĞ20
			PID_struct_init(&PidPosture, POSITION_PID, 6000, 6000, fmax(320 * rate - 40, 20), 0, 8 * rate);
		}
		else
		{
			// Xåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateX, POSITION_PID, SpeedX, SpeedX, 20, 0, 0);
			// Yåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateY, POSITION_PID, SpeedY, SpeedY, 20, 0, 0);
		}
	}

	MoveMode = STOP;
	PID_struct_init(&PidPosture, POSITION_PID, 8500, 8500, 320, 0, 9);
	if (CorrectFlag == 1)
	{
		update_odometer('J', 0);
		update_odometer('Y', 250); // 5875-500ä¸?å¿ƒå?™åæ ?
		//		  Test_X=Distance*1000;
		LaserWaitFlag = 1;
		while (LaserWaitFlag)
		{
			HAL_Delay(1);
		}

		// sjj.change
		if (ZoneXDirec == 1) // é›·è¾¾è·ç?»æ›´æ–?
		{
			update_odometer('X', -(4300 - (Distance * 1000))); // ä¸€åŒºé›·è¾¾åæ ‡ä¿®æ”?
		}
		else
		{
			update_odometer('X', Distance * 1000 - 940); // äºŒåŒºé›·è¾¾åæ ‡ä¿?æ”?
		}
		
		CorrectFlag = 0;
	}

	HAL_Delay(6);
}

/// @brief Í¨¹ıÒ£¿ØÆ÷£¬×ª»»Îª´óµØ×ø±êÏµÏÂµÄVxËÙ¶È
/// @param Vx
/// @param Vy
/// @param Vw
/// @result ¶ÔÓÚ´óµØ×ø±êÏµµÄ Vx
float Vx_FromWorld2Local(int Vx, int Vy, int Vw)
{
	return cos(Vw / 180 * PI) * Vx + sin(Vw / 180 * PI) * Vy;
}

/// @brief Í¨¹ıÒ£¿ØÆ÷£¬×ª»»Îª´óµØ×ø±êÏµÏÂµÄVxËÙ¶È
/// @param Vx
/// @param Vy
/// @param Vw
/// @result ¶ÔÓÚ´óµØ×ø±êÏµµÄ Vx
float Vy_FromWorld2Local(int Vx, int Vy, int Vw)
{
	return sin(-Vw / 180 * PI) * Vx + cos(Vw / 180 * PI) * Vy;
}

/// @brief Í¨¹ıÒ£¿ØÆ÷£¬×ª»»Îª´óµØ×ø±êÏµÏÂµÄVxËÙ¶È
/// @param Vx
/// @param Vy
/// @param Vw
/// @result ¶ÔÓÚ´óµØ×ø±êÏµµÄ Vx
float Vw_FromWorld2Local(int Vx, int Vy, int Vw)
{
	return Vw;
}

void move_two(float x, float y, int Speed, float k)
{
	float MoveLength = 0; // æœ?æ¬¡ç§»åŠ¨çš„è·ç??
	int SpeedX = 0;
	int SpeedY = 0;
	int Flag = 0;
	float Dx = 0;
	float Dy = 0;
	float DTx = 0; // è½¦å¤´åæ ‡ç³?
	float DTy = 0;
	if (myabs(x - odometer_data.x) >= myabs(y - odometer_data.y))
	{
		Flag = 0;
	}
	else
	{
		k = 1 / k;
		Flag = 1;
	}

	TargetXAbs = x;
	TargetYAbs = y;
	MoveLength = sqrt((x - odometer_data.x) * (x - odometer_data.x) + (y - odometer_data.y) * (y - odometer_data.y));
	MoveMode = COORDINATEABS;
	while (YawArriveFlag < 10 && ((Crash[2] == 1 || Crash[3] == 1) || CorrectFlag == 0))
	{
		if (T)
		{
			Dx = myabs(x - odometer_data.x);
			Dy = myabs(y - odometer_data.y);
			if (myabs(odometer_data.yaw - T) < 2)
			{
				DTx = (cos(T / 180 * PI) * Dx + sin(T / 180 * PI) * Dy);
				DTy = (sin(T / 180 * PI) * Dx + cos(T / 180 * PI) * Dy);
			}
			else
			{
				DTx = Dx;
				DTy = Dy;
			}
			//			if (myabs(DTx) >= myabs(DTy))
			//			{
			//				Flag = 0;
			//			}
			//			else
			//			{
			//				k = 1 / k;
			//				Flag = 1;
			//			}
			if (Flag == 0)
			{
				SpeedX = k * myabs(DTx) * Speed * sqrt(1.0 / ((k * k * myabs(DTx) * myabs(DTx)) + (myabs(DTy) * myabs(DTy))));
				SpeedY = myabs(DTy) * Speed * sqrt(1.0 / ((k * k * myabs(DTx) * myabs(DTx)) + (myabs(DTy) * myabs(DTy))));
			}
			else
			{
				SpeedX = myabs(DTx) * Speed * sqrt(1.0 / ((k * k * myabs(DTy) * myabs(DTy)) + (myabs(DTx) * myabs(DTx))));
				SpeedY = k * myabs(DTy) * Speed * sqrt(1.0 / ((k * k * myabs(DTy) * myabs(DTy)) + (myabs(DTx) * myabs(DTx))));
			}
		}
		else
		{
			if (Flag == 0)
			{
				SpeedX = k * myabs(x - odometer_data.x) * Speed * sqrt(1.0 / ((k * k * myabs(x - odometer_data.x) * myabs(x - odometer_data.x)) + (myabs(y - odometer_data.y) * myabs(y - odometer_data.y))));
				SpeedY = myabs(y - odometer_data.y) * Speed * sqrt(1.0 / ((k * k * myabs(x - odometer_data.x) * myabs(x - odometer_data.x)) + (myabs(y - odometer_data.y) * myabs(y - odometer_data.y))));
			}
			else
			{
				SpeedX = myabs(x - odometer_data.x) * Speed * sqrt(1.0 / ((k * k * myabs(y - odometer_data.y) * myabs(y - odometer_data.y)) + (myabs(x - odometer_data.x) * myabs(x - odometer_data.x))));
				SpeedY = k * myabs(y - odometer_data.y) * Speed * sqrt(1.0 / ((k * k * myabs(y - odometer_data.y) * myabs(y - odometer_data.y)) + (myabs(x - odometer_data.x) * myabs(x - odometer_data.x))));
			}
		}
		if (fmax((sqrt((x - odometer_data.x) * (x - odometer_data.x) + (y - odometer_data.y) * (y - odometer_data.y))) < MoveLength * 0.15, 300))
		{
			// Xåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateX, POSITION_PID, SpeedX, SpeedX, 10, 0, 0);
			// Yåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateY, POSITION_PID, SpeedY, SpeedY, 10, 0, 0);
			PID_struct_init(&PidPosture, POSITION_PID, 7000, 7000, 120, 0, 4);
		}
		else
		{
			// Xåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateX, POSITION_PID, SpeedX, SpeedX, 20, 0, 0);
			// Yåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateY, POSITION_PID, SpeedY, SpeedY, 20, 0, 0);
		}
	}
	MoveMode = STOP;
	PID_struct_init(&PidPosture, POSITION_PID, 8500, 8500, 320, 0, 9);
	if (CorrectFlag == 1)
	{
		update_odometer('J', 0);
		update_odometer('Y', 7000); // 5875-500ä¸?å¿ƒå?™åæ ?
		TestFlag += 1;
		//		  Test_X=Distance*1000;
		LaserWaitFlag = 1;

		if (ZoneXDirec == 1)
		{
			while (LaserWaitFlag || Distance < 3.9 || Distance > 4.9)
			{
				HAL_Delay(1);
			}
		}
		else
		{
			while (LaserWaitFlag || Distance > 1.5 || Distance < 0.5)
			{
				HAL_Delay(1);
				TestFlag += 1;
			}
		}

		// sjj.change
		if (ZoneXDirec == 1)
		{
			update_odometer('X', -(4300 - (Distance * 1000))); // è“åŒºé›·è¾¾åæ ‡ä¿?æ”?
		}
		else
		{
			update_odometer('X', Distance * 1000 - 916.5); // çº¢åŒºé›·è¾¾åæ ‡ä¿?æ”?
		}
		CorrectFlag = 0;
	}

	HAL_Delay(6);
}

void move_two_rate(float x, float y, int Speed, float k, float slow_rate)
{
	float MoveLength = 0; // æœ?æ¬¡ç§»åŠ¨çš„è·ç??
	int SpeedX = 0;
	int SpeedY = 0;
	int Flag = 0;
	float Dx = 0;
	float Dy = 0;
	float DTx = 0; // è½¦å¤´åæ ‡ç³?
	float DTy = 0;
	if (myabs(x - odometer_data.x) >= myabs(y - odometer_data.y))
	{
		Flag = 0;
	}
	else
	{
		k = 1 / k;
		Flag = 1;
	}

	TargetXAbs = x;
	TargetYAbs = y;
	MoveLength = sqrt((x - odometer_data.x) * (x - odometer_data.x) + (y - odometer_data.y) * (y - odometer_data.y));
	MoveMode = COORDINATEABS;
	while (YawArriveFlag < 10 && ((Crash[2] == 1 || Crash[3] == 1) || CorrectFlag == 0))
	{
		if (T)
		{
			Dx = myabs(x - odometer_data.x);
			Dy = myabs(y - odometer_data.y);
			if (myabs(odometer_data.yaw - T) < 2)
			{
				DTx = (cos(T / 180 * PI) * Dx + sin(T / 180 * PI) * Dy);
				DTy = (sin(T / 180 * PI) * Dx + cos(T / 180 * PI) * Dy);
			}
			else
			{
				DTx = Dx;
				DTy = Dy;
			}
			//			if (myabs(DTx) >= myabs(DTy))
			//			{
			//				Flag = 0;
			//			}
			//			else
			//			{
			//				k = 1 / k;
			//				Flag = 1;
			//			}
			if (Flag == 0)
			{
				SpeedX = k * myabs(DTx) * Speed * sqrt(1.0 / ((k * k * myabs(DTx) * myabs(DTx)) + (myabs(DTy) * myabs(DTy))));
				SpeedY = myabs(DTy) * Speed * sqrt(1.0 / ((k * k * myabs(DTx) * myabs(DTx)) + (myabs(DTy) * myabs(DTy))));
			}
			else
			{
				SpeedX = myabs(DTx) * Speed * sqrt(1.0 / ((k * k * myabs(DTy) * myabs(DTy)) + (myabs(DTx) * myabs(DTx))));
				SpeedY = k * myabs(DTy) * Speed * sqrt(1.0 / ((k * k * myabs(DTy) * myabs(DTy)) + (myabs(DTx) * myabs(DTx))));
			}
		}
		else
		{
			if (Flag == 0)
			{
				SpeedX = k * myabs(x - odometer_data.x) * Speed * sqrt(1.0 / ((k * k * myabs(x - odometer_data.x) * myabs(x - odometer_data.x)) + (myabs(y - odometer_data.y) * myabs(y - odometer_data.y))));
				SpeedY = myabs(y - odometer_data.y) * Speed * sqrt(1.0 / ((k * k * myabs(x - odometer_data.x) * myabs(x - odometer_data.x)) + (myabs(y - odometer_data.y) * myabs(y - odometer_data.y))));
			}
			else
			{
				SpeedX = myabs(x - odometer_data.x) * Speed * sqrt(1.0 / ((k * k * myabs(y - odometer_data.y) * myabs(y - odometer_data.y)) + (myabs(x - odometer_data.x) * myabs(x - odometer_data.x))));
				SpeedY = k * myabs(y - odometer_data.y) * Speed * sqrt(1.0 / ((k * k * myabs(y - odometer_data.y) * myabs(y - odometer_data.y)) + (myabs(x - odometer_data.x) * myabs(x - odometer_data.x))));
			}
		}
		if (fmax((sqrt((x - odometer_data.x) * (x - odometer_data.x) + (y - odometer_data.y) * (y - odometer_data.y))) < MoveLength * 0.15, 300))
		{
			// Xåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateX, POSITION_PID, SpeedX, SpeedX, 20 * slow_rate, 0, 0);
			// Yåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateY, POSITION_PID, SpeedY, SpeedY, 20 * slow_rate, 0, 0);
			PID_struct_init(&PidPosture, POSITION_PID, 7000, 7000, 320 * slow_rate - 40, 0, 9 * slow_rate);
		}
		else
		{
			// Xåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateX, POSITION_PID, SpeedX, SpeedX, 20, 0, 0);
			// Yåæ ‡æ§åˆ¶PID
			PID_struct_init(&PidCoordinateY, POSITION_PID, SpeedY, SpeedY, 20, 0, 0);
		}
	}
	MoveMode = STOP;
	PID_struct_init(&PidPosture, POSITION_PID, 8500, 8500, 320, 0, 9);
	if (CorrectFlag == 1)
	{
		update_odometer('J', 0);
		update_odometer('Y', 7000); // 5875-500ä¸?å¿ƒå?™åæ ?
		TestFlag += 1;
		//		  Test_X=Distance*1000;
		LaserWaitFlag = 1;

		if (ZoneXDirec == 1)
		{
			while (LaserWaitFlag || Distance < 3.9 || Distance > 4.9)
			{
				HAL_Delay(1);
			}
		}
		else
		{
			while (LaserWaitFlag || Distance > 1.5 || Distance < 0.5)
			{
				HAL_Delay(1);
				TestFlag += 1;
			}
		}

		// sjj.change
		if (ZoneXDirec == 1)
		{
			update_odometer('X', -(4300 - (Distance * 1000))); // ä¸€åŒºé›·è¾¾åæ ‡ä¿®æ”?
		}
		else
		{
			update_odometer('X', Distance * 1000 - 940); // äºŒåŒºé›·è¾¾åæ ‡ä¿?æ”?
		}
		CorrectFlag = 0;
	}

	HAL_Delay(6);
}

// å•ä¸€æ–¹å¼çš„åæ ‡ç§»åŠ?,å?æŒ‡å®šå…ˆåˆ°è¾¾çš„æ–¹å‘
void move_abs(float x, float y, char EarlierDer)
{
	if (EarlierDer == 'x')
	{
		TargetXAbs = x;
		TargetYAbs = odometer_data.y;
		coordinate_move_abs(x, odometer_data.y);
		TargetXAbs = x;
		TargetYAbs = y;
		coordinate_move_abs(x, y);
	}
	else
	{
		TargetXAbs = odometer_data.x;
		TargetYAbs = y;
		coordinate_move_abs(odometer_data.x, y);
		TargetXAbs = x;
		TargetYAbs = y;
		coordinate_move_abs(x, y);
	}
}

void coordinate_odometer_abs(void)
{
	static float CorrdinateXOut = 0;
	static float CorrdinateYOut = 0;
	static float PostureOut = 0;
	static float StarightOut = 0;

	PostureOut = posture_angle_pid_calc(&PidPosture, odometer_data.yaw, T);
	CorrdinateXOut = pid_calc(&PidCoordinateX, cos(odometer_data.yaw / 180 * PI) * odometer_data.x + sin(odometer_data.yaw / 180 * PI) * odometer_data.y,
							  cos(odometer_data.yaw / 180 * PI) * TargetXAbs + sin(odometer_data.yaw / 180 * PI) * TargetYAbs);
	CorrdinateYOut = pid_calc(&PidCoordinateY, sin(-odometer_data.yaw / 180 * PI) * odometer_data.x + cos(odometer_data.yaw / 180 * PI) * odometer_data.y,
							  sin(-odometer_data.yaw / 180 * PI) * TargetXAbs + cos(odometer_data.yaw / 180 * PI) * TargetYAbs);
	if (CorrectFlag == 1)
	{
		if (Crash[0] == 0 || Crash[1] == 0) // å…¶ä¸­ä¸€ä¸?ç¢°æ’å¼€å…³ç?°æ’å¢™å??
		{
			if (Crash[0] == 0)
			{
				PostureOut = 1000;
			}
			else
			{
				PostureOut = -1000;
			}
		}
		if (Crash[2] == 0 || Crash[3] == 0) // å…¶ä¸­ä¸€ä¸?ç¢°æ’å¼€å…³ç?°æ’å¢™å??
		{
			if (Crash[2] == 0)
			{
				PostureOut = 1000;
			}
			else
			{
				PostureOut = -1000;
			}
			// å‘å°„
//			M3508TargetSpd[0] = 200;
//			M3508TargetSpd[1] = 3000;
//			M3508TargetSpd[2] = 3000;
//			Servo_Set_Angle_L(175);
			LanchFlag = 0;
		}
	}
	chassis_calculate(CorrdinateXOut, CorrdinateYOut, -PostureOut);
}
/***************************************************************/
void coordinate_move(float x, float y)
{
	TargetX = x - CoordinateX;
	TargetY = y - CoordinateY;
	coordinate_move_increment(TargetX, TargetY);
}
void coordinate_move_increment(float x, float y)
{
	if (x == 0 && y > 0)
		TargetAngle = PI / 2;
	else if (x == 0 && y < 0)
		TargetAngle = -PI / 2;
	else
		TargetAngle = atan2(y, x);
	for (int i = 0; i < 4; i++)
	{
		if (TargetAngle < 0)
			SteerTargetAngle[i] = 360 + (TargetAngle * 180 / PI);
		else
			SteerTargetAngle[i] = TargetAngle * 180 / PI;
		SteerTargetAngle[i] *= 45.51;
	}
	HAL_Delay(1000);
	MoveMode = COORDINATE;
	TargetSpeed = 3000;
	while (!(myabs(CoordinateX + TargetX - odometer_data.x) < 500 && myabs(CoordinateY + TargetY - odometer_data.y) < 500))
	{
		HAL_Delay(1);
	}

	MoveMode = COORDINATE;
	while (!(myabs(CoordinateX + TargetX - odometer_data.x) < 5 && myabs(CoordinateY + TargetY - odometer_data.y) < 5 && myabs(odometer_data.yaw - 0) < 0.2))
	{
		HAL_Delay(1);
	}
	MoveMode = STOP;
	HAL_Delay(5000);
	CoordinateX += x;
	CoordinateY += y;
}

/**
 * @brief  æ—‹è½¬åˆ°æŒ‡å®šè?’åº¦
 * @param  æ—‹è½¬è§’åº¦ æ­£å€¼ï¼šé€†æ—¶é’ˆè½¬
 * @retval æ—?
 */

void turn_angle(int angle)
{
	T = angle;
	for (int i = 0; i < 4; i++)
	{
		SteerTargetAngle[0] = 45.51 * 45;
		SteerTargetAngle[1] = 45.51 * 315;
		SteerTargetAngle[2] = 45.51 * 135;
		SteerTargetAngle[3] = 45.51 * 225;
	}
	TargetYaw = angle;
	HAL_Delay(1000);
	MoveMode = SPIN;
	while (YawArriveFlag < 10)
	{
		HAL_Delay(1);
	}
	MoveMode = STOP;
}

void turn_angle_Area2(int angle)
{
	T = angle;
	for (int i = 0; i < 4; i++)
	{
		SteerTargetAngle[0] = 45.51 * 45;
		SteerTargetAngle[1] = 45.51 * 315;
		SteerTargetAngle[2] = 45.51 * 135;
		SteerTargetAngle[3] = 45.51 * 225;
	}
	TargetYaw = angle;
	HAL_Delay(6);
	
	MoveMode = SPIN;
	while (YawArriveFlag < 10)
	{
		HAL_Delay(1);
	}
	MoveMode = SPECIAL_AREA2;
}

/**
 * @brief  æ—‹è½¬PIæ§åˆ¶
 * @param  æ—?
 * @retval æ—?
 */

void Spin_Control(void)
{
	static float PostureOut = 0;
	PostureOut = pid_calc(&PidPosture, odometer_data.yaw, TargetYaw);
	chassis_calculate(0, 0, -PostureOut);
}
void set_speed(int16_t SpeedOne, int16_t SpeedTow, int16_t SpeedThree, int16_t SpeedFour)
{
	DriveTargetSpeed[0] = SpeedOne;
	DriveTargetSpeed[1] = SpeedTow;
	DriveTargetSpeed[2] = SpeedThree;
	DriveTargetSpeed[3] = SpeedFour;
}
void set_angle(int16_t angle)
{
	SteerTargetAngle[0] = angle;
	SteerTargetAngle[1] = angle;
	SteerTargetAngle[2] = angle;
	SteerTargetAngle[3] = angle;
}
void key_scan(void)
{
	if (control_stat.channel[4] &= 1 << 5)
		ControlMode = 0;
	else
		ControlMode = 1;
}
void m3508_speed_control_1_4(void)
{
	// æ‘©æ“¦è½?
	pid_calc(&PidM3508Spd[0], motor_3508[0].speed_rpm, -M3508TargetSpd[0]);
	pid_calc(&PidM3508Spd[1], motor_3508[1].speed_rpm, M3508TargetSpd[1]);
	pid_calc(&PidM3508Spd[2], motor_3508[2].speed_rpm, M3508TargetSpd[2]);
	// ä¼ é€å¸¦
	pid_calc(&PidM3508Spd[3], motor_3508[3].speed_rpm, -M3508TargetSpd[3]);
	set_moto_current(&hcan2, PidM3508Spd[0].pos_out, PidM3508Spd[1].pos_out, PidM3508Spd[2].pos_out, PidM3508Spd[3].pos_out);
}
void m3508_speed_control_5_8(void)
{
	// æŠ?å?
	pid_calc(&PidM3508Spd[4], motor_3508[4].speed_rpm, PidM3508Pos[0].pos_out); // é€Ÿåº¦å†…ç¯
	pid_calc(&PidM3508Spd[5], motor_3508[5].speed_rpm, PidM3508Pos[1].pos_out); // é€Ÿåº¦å†…ç¯
	pid_calc(&PidM3508Spd[6], motor_3508[6].speed_rpm, PidM3508Pos[2].pos_out); // é€Ÿåº¦å†…ç¯
	pid_calc(&PidM3508Spd[7], motor_3508[7].speed_rpm, PidM3508Pos[3].pos_out); // é€Ÿåº¦å†…ç¯
	//
	set_moto_current_id5_8(&hcan1, PidM3508Spd[4].pos_out, PidM3508Spd[5].pos_out, PidM3508Spd[6].pos_out, PidM3508Spd[7].pos_out);
}
void LeftM3508_angle_control(void)
{
	pid_calc(&PidM3508Pos[0], motor_3508[4].total_angle, M3508TargetPos[0]); // è§’åº¦å¤–ç¯
	pid_calc(&PidM3508Pos[1], motor_3508[5].total_angle, M3508TargetPos[1]); // è§’åº¦å¤–ç¯
}

void StretchM3508_angle_control(void)
{
	//	ano_send_data("%d,%d,%d,%d", motor_3508[6].total_angle, M3508TargetPos[2], motor_3508[7].total_angle, M3508TargetPos[3]);
	pid_calc(&PidM3508Pos[2], motor_3508[6].total_angle, M3508TargetPos[2]); // è§’åº¦å¤–ç¯
	pid_calc(&PidM3508Pos[3], motor_3508[7].total_angle, M3508TargetPos[3]); // è§’åº¦å¤–ç¯
}
void Servo_Set_Angle_L(float angle)
{
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, angle / 180 * 2000 + 500);
}

void grasp_ball(int Speed1, int Speed2, int Yaw)
{
	M3508TargetSpd[0] = Speed1;
	M3508TargetSpd[1] = Speed2;
	M3508TargetSpd[2] = Speed2;
	M3508TargetSpd[3] = 8000;
	pos_cmd[0] = J4310DOWN;
	turn_angle(Yaw);
	Servo_Set_Angle_L(175);
	HAL_Delay(2000);
	pos_cmd[0] = J4310UP;
	Servo_Set_Angle_L(100);
}