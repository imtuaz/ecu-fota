/*
 * uart1.h - USART1 (PA9 TX, PA10 RX) 115200 8N1, nhan bang NGAT vao circular buffer.
 */
#ifndef UART1_H
#define UART1_H

#include <stdint.h>
#include "ring_buffer.h"

extern ring_buffer_t g_uart_rx;      /* ngat ghi, main doc */
extern volatile uint32_t g_uart_ore; /* so lan tran phan cung (ORE) */

void uart1_init(uint32_t baud);
void uart1_deinit(void);
void uart1_write(const uint8_t *data, uint16_t len);
void uart1_flush(void);              /* doi gui xong byte cuoi (truoc khi reset) */

#endif
