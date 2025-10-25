/*
 * DL_LN3X.c
 *
 * Created: 2017-03-07
 *  Author: mchen_6431
 */

#include "DL_LN3X.h"
#include "string.h"
#include "FS_IA6.h"

ln3x_data_t receive_data_ln3x;
__weak void ln3x_receive_data(ln3x_data_t *dt)
{

	// if (dt->dst_addr == 0x6784) // my 0x4d73, other 0x6784
	// 	if (dt->src_port == 0x91)
	// 		if (dt->dst_port == 0x90)
	// 			for (uint8_t i = 0; i < dt->length - 4; i++)
	// 			{
	// 				recive_controller(dt->data[i]);
	// 			}
	if (dt->dst_addr == data_in_flash.other_addr) // my 0x4d73, other 0x6784
		if (dt->src_port == 0x91)
			if (dt->dst_port == 0x90)
				for (uint8_t i = 0; i < dt->length - 4; i++)
				{
					recive_controller(dt->data[i]);
				}
}

// uint8_t ln3x_receive_buffer[128];
void ln3x_receice(uint8_t ucData)
{
	static uint8_t receive_data_ori[128];
	static uint8_t ucRxCnt = 0;
	static uint8_t escape = 0;
	// static uint64_t last_ticks;
	// if (HAL_GetTick() - last_ticks > 25)
	// {
	// 	ucRxCnt = 0;
	// }
	// last_ticks = HAL_GetTick();

	receive_data_ori[ucRxCnt++] = ucData; // 将收到的数据存入缓冲区中
	switch (ucData)
	{
	case 0xff: // 收到结束符
		// memcpy(ln3x_receive_buffer, receive_data_ori, ucRxCnt);
		memcpy((uint8_t *)&receive_data_ln3x, receive_data_ori, ucRxCnt - 1);
		ln3x_receive_data(&receive_data_ln3x);
		ucRxCnt = 0;
		return;
	case 0xfe: // 收到转义字符
		escape = 1;
		break;
	default: // 收到一般数据
		if (escape == 1)
		{ // 如果前一个是转义字符
			escape = 0;
			if (ucData <= 63)
			{
				if (ucRxCnt < 2)
				{
					ucRxCnt = 0;
				}
				// recvHead(ucData);
			}
			else
			{ // 收到转义数据的规律是0xfe后面的数据+2还原数据
				ucRxCnt -= 2;
				receive_data_ori[ucRxCnt++] = (ucData + 2);
			}
		}
		else
		{ // 前一个不是转义字符,直接收到一个数据
		}
		break;
	}
	if (ucRxCnt > 120)
	{
		ucRxCnt = 0;
	}
}
uint8_t tmp_dma_data[100];
void ln3x_receice_idle_dma(void)
{
	int i;
	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_1);
	LL_USART_DisableDMAReq_RX(USART6);

	LL_DMA_ClearFlag_TC1(DMA2);
	LL_DMA_ClearFlag_TE1(DMA2);
	i = 100 - LL_DMA_GetDataLength(DMA2, LL_DMA_STREAM_1);
	for (int j = 0; j < i; j++)
		ln3x_receice(tmp_dma_data[j]);

	// LL_DMA_SetPeriphAddress(DMA2, LL_DMA_STREAM_1, LL_USART_DMA_GetRegAddr(USART6));
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_1, (uint32_t)tmp_dma_data);
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_1, 100);

	LL_USART_EnableDMAReq_RX(USART6);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_1);
}
void ln3x_receice_idle_dma_init(void)
{
	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_1);
	LL_USART_DisableDMAReq_RX(USART6);

	LL_DMA_ClearFlag_TC1(DMA2);
	LL_DMA_ClearFlag_TE1(DMA2);
	LL_DMA_SetPeriphAddress(DMA2, LL_DMA_STREAM_1, LL_USART_DMA_GetRegAddr(USART6));
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_1, (uint32_t)tmp_dma_data);
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_1, 100);
	LL_USART_EnableIT_IDLE(USART6);

	LL_USART_EnableDMAReq_RX(USART6);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_1);
}
