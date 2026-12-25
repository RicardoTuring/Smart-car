#ifndef DEBUG_UART_H
#define DEBUG_UART_H
#include <stdint.h>

/* USART1 PA9 TX / PA10 RX, 115200 8N1.
 * Single foreground producer/consumer; RX/TX IRQ owns the opposite ring ends.
 * Write is all-or-nothing, nonblocking. Read returns 0 when empty. */
void DebugUart_Init(void);
/* Bounded direct TX, call only before queued TX begins. */
void DebugUart_WriteStartup(const char *text);
int DebugUart_Read(uint8_t *byte);
int DebugUart_Write(const char *data, uint32_t length);
int DebugUart_WriteByteBlocking(uint8_t byte);
void DebugUart_DiscardRx(void);
uint32_t DebugUart_RxErrors(void);
#endif
