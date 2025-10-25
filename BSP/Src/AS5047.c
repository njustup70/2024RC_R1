#include "AS5047.h"
int16_t M2006Angle[4]={0,0,0,0};    //磁编回传角度
int16_t SteerZeroAngle[4]={16350,1930,3519,12992};//转动电机零位置角度
uint16_t Parity_bit_Calculate(uint16_t data_2_cal)
{
	uint16_t parity_bit_value=0;
	while(data_2_cal != 0)
	{
		parity_bit_value ^= data_2_cal; 
		data_2_cal >>=1;
	}
	return (parity_bit_value & 0x1); 
}

uint16_t SPI_ReadWrite_OneByte(uint16_t _txdata,uint8_t As5047Id)
{
	uint16_t rxdata;
	switch(As5047Id)
	{
		case 0:
		{
			HAL_GPIO_WritePin(CS1_GPIO_Port,CS1_Pin,GPIO_PIN_RESET);
	    if(HAL_SPI_TransmitReceive(&hspi4,(uint8_t *)&_txdata,(uint8_t *)&rxdata,1,1000) !=HAL_OK)
		  rxdata=0;
      HAL_GPIO_WritePin(CS1_GPIO_Port,CS1_Pin,GPIO_PIN_SET);
		}break;
		case 1:
		{
			HAL_GPIO_WritePin(CS2_GPIO_Port,CS2_Pin,GPIO_PIN_RESET);
	    if(HAL_SPI_TransmitReceive(&hspi4,(uint8_t *)&_txdata,(uint8_t *)&rxdata,1,1000) !=HAL_OK)
		  rxdata=0;
      HAL_GPIO_WritePin(CS2_GPIO_Port,CS2_Pin,GPIO_PIN_SET);
		}break;
		case 2:
		{
			HAL_GPIO_WritePin(CS3_GPIO_Port,CS3_Pin,GPIO_PIN_RESET);
	    if(HAL_SPI_TransmitReceive(&hspi4,(uint8_t *)&_txdata,(uint8_t *)&rxdata,1,1000) !=HAL_OK)
		  rxdata=0;
      HAL_GPIO_WritePin(CS3_GPIO_Port,CS3_Pin,GPIO_PIN_SET);
		}break;
		case 3:
		{
			HAL_GPIO_WritePin(CS4_GPIO_Port,CS4_Pin,GPIO_PIN_RESET);
	    if(HAL_SPI_TransmitReceive(&hspi4,(uint8_t *)&_txdata,(uint8_t *)&rxdata,1,1000) !=HAL_OK)
		  rxdata=0;
      HAL_GPIO_WritePin(CS4_GPIO_Port,CS4_Pin,GPIO_PIN_SET);
		}break;
	}
	return rxdata;
}

uint16_t AS5047_read(uint8_t As5047Id)
{
	uint16_t data;
	SPI_ReadWrite_OneByte(0xFFFF,As5047Id);		
	data=SPI_ReadWrite_OneByte(0xFFFF,As5047Id); 
	data &=0x3fff;
	return data;
}
void get_m2006_angle(void)
{
	for(int i=0;i<4;i++)
	{
		M2006Angle[i]=AS5047_read(i);
		if(M2006Angle[i]>=SteerZeroAngle[i])
		{
		    M2006Angle[i]=M2006Angle[i]-SteerZeroAngle[i];
		}
		else
		{
				M2006Angle[i]=M2006Angle[i]+16383-SteerZeroAngle[i];
		}
	}
//	M2006Angle[2]=AS5047_read(2);
}
