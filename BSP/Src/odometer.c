#include "main.h" // Device header
#include "usart.h"
#include "odometer.h"
uint8_t RowData[100];
odometer_s odometer_data;
char Update_X[8] = "ACTX";
void odometer_receice_idle_dma(void)
{
	int i;
	LL_DMA_DisableStream(DMA1, LL_DMA_STREAM_6);
	LL_USART_DisableDMAReq_RX(UART8);

	LL_DMA_ClearFlag_TC6(DMA1);
	LL_DMA_ClearFlag_TE6(DMA1);
	i = 100 - LL_DMA_GetDataLength(DMA1, LL_DMA_STREAM_6);
	if (((odometer_s *)RowData)->frame_head == 0x0a0d)
		if (((odometer_s *)RowData)->frame_tail == 0x0d0a)
			memcpy(&odometer_data, RowData, sizeof(odometer_data));
	LL_DMA_SetMemoryAddress(DMA1, LL_DMA_STREAM_6, (uint32_t)RowData);
	LL_DMA_SetDataLength(DMA1, LL_DMA_STREAM_6, 100);

	LL_USART_EnableDMAReq_RX(UART8);
	LL_DMA_EnableStream(DMA1, LL_DMA_STREAM_6);
}
void odometer_receice_idle_dma_init(void)
{
	LL_DMA_DisableStream(DMA1, LL_DMA_STREAM_6);
	LL_USART_DisableDMAReq_RX(UART8);

	LL_DMA_ClearFlag_TC6(DMA1);
	LL_DMA_ClearFlag_TE6(DMA1);
	LL_DMA_SetPeriphAddress(DMA1, LL_DMA_STREAM_6, LL_USART_DMA_GetRegAddr(UART8));
	LL_DMA_SetMemoryAddress(DMA1, LL_DMA_STREAM_6, (uint32_t)RowData);
	LL_DMA_SetDataLength(DMA1, LL_DMA_STREAM_6, 100);
	LL_USART_EnableIT_IDLE(UART8);

	LL_USART_EnableDMAReq_RX(UART8);
	LL_DMA_EnableStream(DMA1, LL_DMA_STREAM_6);
}
// 字符拼接函数
static void Stract_self(char strDestination[],char strSource[],int num)
{
	int i = 0,j=0;
	
	while(strDestination[i]!='\0') i++;
	
	for(j=0;j<num;j++)
		strDestination[i++] = strSource[j];

}


//全场定位X坐标更新函数
static void update_x(float NEW_X)
{
	int i=0;
	static union
	{
		float X;
		char data[4];
	}NEW_set;
	
	NEW_set.X = NEW_X;
	Stract_self(Update_X,NEW_set.data,4);
	
	for(i=0;i < 8;i++)
	{
		while(LL_USART_IsActiveFlag_TC(UART8)!=1); //等待发送完成
		LL_USART_TransmitData8(UART8,(uint8_t)Update_X[i]);
	}
	
	HAL_Delay(10);
}


//全场定位Y坐标更新函数
static void update_y(float NEW_Y)
{
	int i=0;
	char Update_Y[8] = "ACTY";
	static union
	{
		float Y;
		char data[4];
	}NEW_set;
	
	NEW_set.Y = NEW_Y;
	Stract_self(Update_Y,NEW_set.data,4);
	
	for(i=0;i < 8;i++)
	{
		while(LL_USART_IsActiveFlag_TC(UART8)!=1); //等待发送完成
		LL_USART_TransmitData8(UART8,Update_Y[i]);
	}
	
	HAL_Delay(10);
}

//全场定位角度更新函数
static void update_j(float NEW_J)
{
	int i=0;
	char Update_J[8] = "ACTJ";
	static union
	{
		float J;
		char data[4];
	}NEW_set;
	
	NEW_set.J = NEW_J;
	Stract_self(Update_J,NEW_set.data,4);
	
	for(i=0;i < 8;i++)
	{
		while(LL_USART_IsActiveFlag_TC(UART8)!=1); //等待发送完成
		LL_USART_TransmitData8(UART8,Update_J[i]);
	}
	
	HAL_Delay(10);
}



//大写X,Y,J
void update_odometer(char a,float value )
{
	if(a=='X')
	{
		update_x(value);
	}
	if(a=='Y')
	{
		update_y(value);
	}
		if(a=='J')
	{
		update_j(value);
	}

}
