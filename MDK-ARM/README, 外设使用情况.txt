/*
 * @Author: Ptisak
 * @Date: 2023-05-11 21:21:36
 * @LastEditors: Ptisak
 * @LastEditTime: 2023-06-07 14:16:18
 * @Version: Do not edit
 */
TIM14 5ms 中断, 用于电机控制, 遥控器按键处理, void tim14(void), 飞轮电机控制

    USART3 调试串口 ps(..) // 发送 替代printf(...)

    USART6 遥控器接收 LL 

    RNG 随机数发生器,
    用于遥控通信

    CAN1 底盘(1 - 4) 0x200 发射(5 - 8) 0x1FF

    PH2,
    PH3, PH4, PH5, 24V电源输出控制, 见宏定义 POWER_L1_PIN

    开发板 I1,
    I2, P1, P2, 自定义引脚
    
    CAN2 (1 - 4) 0x200 开了, 
    can2_motor_set_pos[4], 电机角度控制, 电机一圈是8192, 目前只有can2_motor_set_pos[2]做了闭环
    
