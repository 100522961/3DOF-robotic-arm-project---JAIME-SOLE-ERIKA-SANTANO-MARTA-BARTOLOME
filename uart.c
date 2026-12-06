/*
 * uart.c - Serial port (UART0, transmit only)
 */
#include "config.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include "uart.h"

/* Double speed mode (U2X0): baud = F_CPU / (8 * (UBRR + 1)). At 115200 the error is 2.1 %, valid. */
#define UBRR_VALUE ((F_CPU / 8 / UART_BAUD) - 1)

#define RX_BUF_SIZE 64                      // power of 2

static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint8_t rx_head = 0;
static volatile uint8_t rx_tail = 0;

ISR(USART0_RX_vect)                         // a character has arrived
{
	uint8_t c    = UDR0;
	uint8_t next = (uint8_t)((rx_head + 1) & (RX_BUF_SIZE - 1));
	if (next != rx_tail) {                  // buffer full -> character dropped
		rx_buf[rx_head] = c;
		rx_head = next;
	}
}

void uart_init(void)                        // configures UART0
{
    UCSR0A = (1 << U2X0);                   // double speed mode
    UBRR0H = (uint8_t)(UBRR_VALUE >> 8);    // baud rate register, high byte
    UBRR0L = (uint8_t)(UBRR_VALUE);         // baud rate register, low byte
    UCSR0B = (1 << TXEN0) | (1 << RXEN0) | (1 << RXCIE0);  // TX, RX and RX interrupt
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8 data bits, no parity, 1 stop bit
}

void uart_puts(const char *s)               // sends a text string through the serial port
{
    while (*s) {                            // repeat until the end of the string
        while (!(UCSR0A & (1 << UDRE0)));   // wait until the transmit buffer is empty
        UDR0 = *s++;                        // send the character and move to the next one
    }
}

int16_t uart_getc(void)
{
	if (rx_tail == rx_head) return -1;
	uint8_t c = rx_buf[rx_tail];
	rx_tail = (uint8_t)((rx_tail + 1) & (RX_BUF_SIZE - 1));
	return c;
}