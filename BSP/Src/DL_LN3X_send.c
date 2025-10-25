#include "DL_LN3X.h"

__weak void uart_ln3x_send(uint8_t *ch, uint16_t len)
{
	for (int i = 0; i < len; i++)
	{
		while (!LL_USART_IsActiveFlag_TXE(USART6))
			;
		LL_USART_TransmitData8(USART6, ch[i]);
	}
}
__weak void uart_ln3x_send_dma(uint8_t *ch, uint16_t len)
{
	// while (!LL_DMA_IsActiveFlag_TC6(DMA2))
	// 	;
	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_6);
	LL_USART_DisableDMAReq_TX(USART6);

	LL_DMA_ClearFlag_TC6(DMA2);
	LL_DMA_SetPeriphAddress(DMA2, LL_DMA_STREAM_6, LL_USART_DMA_GetRegAddr(USART6));
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_6, (uint32_t)ch);
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_6, len);
	LL_USART_EnableDMAReq_TX(USART6);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_6);
	// ps_put_bytes(ch, len);
}
uint8_t data_to_send[128];
void assert_0xff_0xfe(uint8_t *data, uint16_t len)
{
	uint8_t t = 0;
	data_to_send[t++] = *data;
	for (int i = 1; i < len - 1; i++)
	{
		switch (data[i])
		{
		case 0xff:
			data_to_send[t++] = 0xfe;
			data_to_send[t++] = 0xfd;
			break;
		case 0xfe:
			data_to_send[t++] = 0xfe;
			data_to_send[t++] = 0xfc;
			break;
		default:
			data_to_send[t++] = data[i];
		}
	}
	data_to_send[t++] = data[len - 1];
	uart_ln3x_send_dma(data_to_send, t);
	// data_to_send[t] = 0x66;
	// data_to_send[t + 1] = 0;
}

uint8_t raw_data_to_process[128];
void ln3x_send(uint8_t src_port, uint8_t dst_port, uint16_t dst_addr, uint8_t *data, uint16_t len)
{
	uint8_t i = 0;
	raw_data_to_process[i++] = 0xFE;
	raw_data_to_process[i++] = len + 4;
	raw_data_to_process[i++] = src_port;
	raw_data_to_process[i++] = dst_port;
	raw_data_to_process[i++] = dst_addr & 0x0000ff;
	raw_data_to_process[i++] = (dst_addr >> 8);
	for (int t = 0; t < len; t++)
	{
		raw_data_to_process[i++] = (*data);
		data++;
	}
	raw_data_to_process[i++] = 0xFF;
	assert_0xff_0xfe(raw_data_to_process, i);
}

void ln3x_set_addr(uint16_t addr)
{
	uint8_t i = 0;
	raw_data_to_process[i++] = 0xFE;
	raw_data_to_process[i++] = 0x7;
	raw_data_to_process[i++] = 0x90;
	raw_data_to_process[i++] = 0x21;
	raw_data_to_process[i++] = 0x00;
	raw_data_to_process[i++] = 0x00;
	raw_data_to_process[i++] = 0x11;
	raw_data_to_process[i++] = addr & 0x0000ff;
	raw_data_to_process[i++] = (addr >> 8);
	raw_data_to_process[i++] = 0xFF;
	assert_0xff_0xfe(raw_data_to_process, i);
}
void ln3x_reset(void)
{
	uint8_t tmp[] = {0xFE, 0x05, 0x90, 0x21, 0x00, 0x00, 0x10, 0xFF};
	assert_0xff_0xfe(tmp, sizeof(tmp));
}


void ln3x_read_inf(uint8_t inf)
{
	uint8_t tmp[] = {0xFE, 0x05, 0x90, 0x21, 0x00, 0x00, inf, 0xFF};
	assert_0xff_0xfe(tmp, sizeof(tmp));
}

