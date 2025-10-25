#ifndef __laser_H
#define __laser_H
#include "main.h"
#define laser_usart UART7 // 注意波特率为9600
extern float Distance;
extern uint8_t RX_Flag;
extern unsigned char laser_rxdata;
extern unsigned char Distance_string[7];

void turnon_laser(void);                  // 打开激光
void turnoff_laser(void);                 // 关闭激光
void run_laser(void);                     // 广播测距（无返回）
void read_laser(void);                    // 读取机器号
void set_address(uint16_t ADDR);          // 设置地址
void get_data(void);                      // 获取广播后的测距数据
void laser_handler(unsigned char ucData); // 激光测距中断

#endif
