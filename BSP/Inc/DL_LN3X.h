
#ifndef DL_LN3X_H_
#define DL_LN3X_H_
#include "string.h"
#include "main.h"

#pragma pack(1)

typedef struct
{
    uint8_t head;
    uint8_t length;
    uint8_t src_port;
    uint8_t dst_port;
    uint16_t dst_addr;
    uint8_t data[63];
} ln3x_data_t;
#pragma pack()
extern ln3x_data_t receive_data_ln3x;

void ln3x_set_addr(uint16_t addr);
void ln3x_reset(void);
void ln3x_read_inf(uint8_t inf);
void ln3x_send(uint8_t src_port, uint8_t dst_port, uint16_t dst_addr, uint8_t *data, uint16_t len);

void ln3x_receice(uint8_t ucData);
__weak void ln3x_receive_data(ln3x_data_t *dt);
void ln3x_receice_idle_dma_init(void);
void ln3x_receice_idle_dma(void);

#endif /* DL_LN3X_H_ */
