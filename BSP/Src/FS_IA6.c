/*
 * @Author: Ptisak
 * @Date: 2021-11-23 12:33:59
 * @LastEditors: Ptisak
 * @LastEditTime: 2023-06-10 20:57:40
 */
#include "FS_IA6.h"
#include "DL_LN3X.h"
control_stat_t control_stat;
communication_state_t communication_state;

__weak void uart_trans_data(uint8_t *ch, uint16_t len)
{
	// for (int i = 0; i < len; i++)
	// {
	// 	while (!LL_USART_IsActiveFlag_TXE(USART1))
	// 		;
	// 	LL_USART_TransmitData8(USART1, ch[i]);
	// }
	ln3x_send(0x91, 0x90, data_in_flash.other_addr, ch, len);
}

receive_buff_t receive_data;
__weak void process_data(void)
{
	memcpy(&control_stat, receive_data.channel.channel, sizeof(receive_data.channel.channel));
//	ps("%d, %d\r\n", control_stat.channel[2], control_stat.channel[3]);
	for(int i=0;i<4;i++){
		__LimitValue(control_stat.channel[i],-950, 950);
	}
}

void recive_controller(uint8_t ucData)
{
	static uint8_t ucRxCnt = 0;
	uint32_t sum = 0;
	// static uint64_t last_ticks;
	// if (HAL_GetTick() - last_ticks > 3)
	// {
	// 	ucRxCnt = 0;
	// 	communication_state.receive_time_out += 1;
	// }
	// last_ticks = HAL_GetTick();
	receive_data.o.rx[ucRxCnt++] = ucData;		 // ���յ������ݴ��뻺������
	if (receive_data.channel.head != FRAME_HEAD) // ����ͷ���ԣ������¿�ʼѰ��0xAB����ͷ
	{
		ucRxCnt = 0;
		return;
	}
	if (ucRxCnt == sizeof(receive_buff_t))
	{
		for (int i = 0; i < sizeof(receive_data.channel.channel) / sizeof(receive_data.channel.channel[0]); i++)
		{
			sum += receive_data.channel.channel[i];
		}

		if ((sum & 0x0000ffff) == (receive_data.channel.sum_check))
		{
			communication_state.watchdog_food = 250 / 5;
			communication_state.receive_ok += 1;
			communication_state.disconnected = 0;
			process_data();
		}
		else
		{
			communication_state.sum_check_error = 1;
			communication_state.receive_sum_error += 1;
			// sum error
		}
		ucRxCnt = 0;
	}
}
void remote_reset(void)
{
	memset(&control_stat, 0, sizeof(control_stat_t));
	control_stat.channel[5] = 0xffff;
	control_stat.channel[4] = 0x002d;
	communication_state.disconnected = 1;
}
void watchdog_handler(void)
{
	if (communication_state.watchdog_food > 0)
	{
		communication_state.watchdog_food--;
	}
	else
	{
		communication_state.watchdog_food = 220u;
		remote_reset();
	}
}

receive_buff_t transfer_data;
void transfer_controller(void)
{
	static uint8_t rx_tmp[sizeof(transfer_data) + 1];
	uint32_t sum = 0;
	transfer_data.channel.head = FRAME_HEAD;
	for (int i = 0; i < sizeof(transfer_data.channel.channel) / sizeof(receive_data.channel.channel[0]); i++)
	{
		sum += transfer_data.channel.channel[i];
	}

	transfer_data.channel.sum_check = (sum & 0x0000ffff);
	memcpy(rx_tmp, (uint8_t *)&transfer_data, sizeof(transfer_data));
	// uart_trans_data((uint8_t *)&transfer_data, sizeof(transfer_data));
	uart_trans_data((uint8_t *)&rx_tmp, sizeof(rx_tmp));
}
