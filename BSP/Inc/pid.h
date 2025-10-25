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
#ifndef __pid_H
#define __pid_H
/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

enum
{
    LLAST = 0,
    LAST = 1,
    NOW = 2,

    POSITION_PID,
    DELTA_PID,
};
typedef struct __pid_t
{
    float p;
    float i;
    float d;

    float set[3]; // ç›?æ ‡å€?,åŒ…å«NOWï¼? LASTï¼? LLASTä¸Šä¸Šæ¬?
    float get[3]; // æµ‹é‡å€?
    float err[3]; // è¯?å·?

    float pout; // pè¾“å‡º
    float iout; // iè¾“å‡º
    float dout; // dè¾“å‡º

    float pos_out;      // æœ?æ¬¡ä½ç½?å¼è¾“å‡?
    float last_pos_out; // ä¸Šæ?¡è¾“å‡?
    float delta_u;      // æœ?æ¬¡å?é‡å€?
    float delta_out;    // æœ?æ¬¡å?é‡å¼è¾“å‡? = last_delta_out + delta_u
    float last_delta_out;

    float max_err;
    float deadband; // err < deadband return
    uint32_t pid_mode;
    uint32_t MaxOutput;     // è¾“å‡ºé™å¹…
    uint32_t IntegralLimit; // ç§?åˆ†é™å¹?

    void (*f_param_init)(struct __pid_t *pid, // PIDå‚æ•°åˆå?‹åŒ–
                         uint32_t pid_mode,
                         uint32_t maxOutput,
                         uint32_t integralLimit,
                         float p,
                         float i,
                         float d);
    void (*f_pid_reset)(struct __pid_t *pid, float p, float i, float d); // pidä¸‰ä¸ªå‚æ•°ä¿?æ”?

} pid_t;

void PID_struct_init(
    pid_t *pid,
    uint32_t mode,
    uint32_t maxout,
    uint32_t intergral_limit,

    float kp,
    float ki,
    float kd);

float pid_calc(pid_t *pid, float fdb, float ref);
float angle_pid_calc(pid_t *pid, float get, float set);
float move_angle_pid_calc(pid_t *pid, float get, float set);
extern pid_t PidDriveMotoSpeed[4];
extern pid_t PidSteerMotoSpeed[4];
extern pid_t PidSteerMotoAngle[4];
extern pid_t PidStaright;
extern pid_t PidCoordinateX; // åæ ‡æ§åˆ¶PID
extern pid_t PidCoordinateY; // åæ ‡æ§åˆ¶PID
extern pid_t PidPosture;    // å§¿æ€æ§åˆPID
extern pid_t PidManullyArea2Posture;           // ×¨¹©R1¶şÇøÊÖ¿Ø×ËÌ¬Ëø¶¨µÄPID
		
extern pid_t PidM3508Spd[8];
extern pid_t PidGrasp2006Spd;
extern pid_t PidGrasp2006Pos;
extern pid_t PidM3508Pos[4];
float posture_angle_pid_calc(pid_t *pid, float get, float set);
#endif
