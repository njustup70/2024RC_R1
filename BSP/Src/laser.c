#include "laser.h"
unsigned char Distance_string[7]; // 距离存储字符串
float Distance = 0;               // 距离大小，单位：米
uint8_t RX_Flag = 0;              // 接受标志位，数据接受完毕后为1
unsigned char laser_rxdata = 0;   // 激光接受数据

void read_laser(void) // 读取机器号
{                     // FA 06 04 FC
    laser_usart->DR = (0xFA & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x06 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x04 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0xFC & (uint16_t)0x01FF);
    HAL_Delay(200);
}
void set_address(uint16_t ADDR) // 设置地址
{                               // FA 04 01 ADDR  CS
    laser_usart->DR = (0xFA & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x04 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x01 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (ADDR & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (~(255 + ADDR) + 1 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    HAL_Delay(200);
}
void turnon_laser(void) // 打开激光
{
    // 80 06 05 01 74   开启
    laser_usart->DR = (0x80 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x06 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x05 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x01 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x74 & (uint16_t)0x01FF);
    HAL_Delay(200);
}
void turnoff_laser(void) // 关闭激光
{
    // 80 06 05 00 75  关闭
    laser_usart->DR = (0x80 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x06 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x05 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x00 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x75 & (uint16_t)0x01FF);
    HAL_Delay(200);
}
void run_laser(void) // 广播（无返回）
{

    //    //FA 04 05 00 FD
    //    laser_usart->DR = (0xFA & (uint16_t)0x01FF);
    //    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    //        ;

    //    laser_usart->DR = (0x04 & (uint16_t)0x01FF);
    //    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    //        ;

    //    laser_usart->DR = (0x05 & (uint16_t)0x01FF);
    //    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    //        ;

    //    laser_usart->DR = (0x00 & (uint16_t)0x01FF);
    //    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    //        ;
    //
    //    laser_usart->DR = (0xFD & (uint16_t)0x01FF);
    //    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    //        ;

    //    HAL_Delay(200);

    // 连续测量
    laser_usart->DR = (0x80 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x06 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x03 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x77 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    // 单次测量
    //  USART2->DR = (0xFA & (uint16_t)0x01FF);
    //  		while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    ;

    //	USART2->DR = (0x06 & (uint16_t)0x01FF);
    //  		while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    ;

    //  USART2->DR = (0x06 & (uint16_t)0x01FF);
    //			while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    ;

    //  USART2->DR = (0xFA & (uint16_t)0x01FF);
    //			while (!LL_USART_IsActiveFlag_TXE(laser_usart))
    ;
}
void get_data(void) // 获取广播后的测距数据
{
    RX_Flag = 0;
    // 80 06 07 73
    laser_usart->DR = (0x80 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x06 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x07 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;

    laser_usart->DR = (0x73 & (uint16_t)0x01FF);
    while (!LL_USART_IsActiveFlag_TXE(laser_usart))
        ;
}
// 激光测距中断
unsigned char ucRxBuffer[250];

void laser_handler(unsigned char ucData)
{

    static unsigned char ucRxCnt = 0;
    ucRxBuffer[ucRxCnt++] = ucData; // 将收到的数据存入缓冲区中
    if (ucRxBuffer[0] != 0x80)
    {
        ucRxCnt = 0;
        return;
    }
    if (ucRxCnt < 11)
    {
        return;
    } // 数据不满11个，则返回
    else
    { // 数据满11个，将接受缓冲区字符拷贝到距离字符串中
        //        for (int i = 3; i <= 9; i++)
        memcpy(Distance_string, ucRxBuffer + 3, 7);
        //        for (int i = 3; i <= 9; i++)
        //            Distance_string[i - 3] = ucRxBuffer[i];
        //        Distance = atof(Distance_string);
        sscanf((char *)Distance_string, "%f", &Distance);
			
        //		Distance=Distance_string[0]*100+Distance_string[1]*10+Distance_string[2]
        //		+Distance_string[4]/10+Distance_string[5]/100+Distance_string[6]/1000;
        ucRxCnt = 0; // 清空缓存区
			LaserEnabled = 1;
      LaserWaitFlag = 0;
        RX_Flag = 1;
    }
}
// 串口接受回调函数
// void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
// {
// 	if (huart == &huart2)
// 	{
// 		laser_handler(laser_rxdata);
// 		UART_Start_Receive_IT(&huart2, &laser_rxdata, 1);
// 	}
// }
