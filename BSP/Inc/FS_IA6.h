/*
 * @Author: Ptisak
 * @Date: 2022-09-20 12:44:05
 * @LastEditors: scy
 * @LastEditTime: 2023-12-29 15:51:46
 */
#ifndef __control_stat_REMOTE_h
#define __control_stat_REMOTE_h

#include "string.h"
#include "main.h"

#pragma pack(1)
typedef struct
{
    uint8_t head;
    uint8_t addr;
    int16_t channel[6];
    uint16_t sum_check;
} trans_data_t;

typedef struct
{
    uint8_t rx[sizeof(trans_data_t)];
} ori_trans_data_t;
typedef struct
{
    uint8_t head;
    uint8_t addr;
    uint8_t rx[sizeof(trans_data_t) - 4];
    uint16_t sum_check;
} raw_data_t;

#pragma pack()

typedef union
{
    ori_trans_data_t o;
    raw_data_t char_data;
    trans_data_t channel;
} receive_buff_t;

typedef struct
{
    int16_t channel[6];
} control_stat_t;

typedef struct
{
    uint8_t watchdog_food;
    int8_t sum_check_error;
    int8_t disconnected;
    uint16_t receive_ok;
    uint16_t receive_time_out;
    uint16_t receive_sum_error;
} communication_state_t;

#define FRAME_HEAD 0x55
extern control_stat_t control_stat;
extern communication_state_t communication_state;
extern receive_buff_t receive_data;

extern receive_buff_t transfer_data;

__weak void uart_trans_data(uint8_t *ch, uint16_t len);

void recive_controller(unsigned char ucData);
void remote_reset(void);
void watchdog_handler(void);
void process_data(void);
void transfer_controller(void);
void transfer_controller_dma(void);

#endif
