#ifndef UART_H
#define UART_H

#include <stdint.h>

#define UART_BAUD 115200UL

void    uart_init(void);                    // TX + RX (call before sei())
void    uart_puts(const char *s);
int16_t uart_getc(void);                    // next received character, or -1 if nothing has arrived

#endif /* UART_H */