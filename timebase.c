/*
 * timebase.c - 1 ms time base using Timer0
 */
#include "config.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include "timebase.h"

static volatile uint32_t ms_ticks = 0;      // milliseconds since power-up (changed inside an ISR, so volatile)

ISR(TIMER0_COMPA_vect)                      // runs every time Timer0 reaches OCR0A (every 1 ms)
{
    ms_ticks++;                             // count one more millisecond
}

void timebase_init(void)                    // configures Timer0 to fire an interrupt every 1 ms
{
    TCCR0A = (1 << WGM01);                  // CTC mode: the counter resets when it matches OCR0A (OC0A pin not connected)
    OCR0A  = 249;                           // 16 MHz / 64 / (249 + 1) = 1000 Hz
    TCCR0B = (1 << CS01) | (1 << CS00);     // prescaler = 64
    TIMSK0 = (1 << OCIE0A);                 // enable the compare-match-A interrupt
}

uint32_t millis(void)                       // returns the elapsed milliseconds safely
{
    uint32_t m;                             // local copy of the counter
    uint8_t s = SREG;                       // save the interrupt state
    cli();                                  // disable interrupts: a 32-bit read is not atomic on an 8-bit CPU
    m = ms_ticks;                           // copy the counter
    SREG = s;                               // restore the previous interrupt state
    return m;                               // give the value back
}
