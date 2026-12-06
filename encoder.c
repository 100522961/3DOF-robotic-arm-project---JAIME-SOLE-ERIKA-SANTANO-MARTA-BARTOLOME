/*
 * encoder.c - Quadrature encoders of the 3 DC motors (x1 decoding)
 *
 * All the encoder pins are in PORTK, so a single pin change interrupt (PCINT2) serves the 3 encoders.
 * Counting is done on the RISING edge of channel A; at that moment channel B tells the direction:
 * B high = forward (+1), B low = backward (-1). It is the same scale as the original external-interrupt version.
 */
#include "config.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include "encoder.h"

#define ENC_MASK  0x3F                      // PK0..PK5 are used

static volatile int32_t enc[3] = { 0, 0, 0 };   // pulse counts of motors 1, 2 and 3
static uint8_t last_k;                      // previous level of PORTK, used to detect rising edges

ISR(PCINT2_vect)                            // any change on the encoder pins
{
    uint8_t k    = PINK;                    // current levels
    uint8_t rise = k & ~last_k;             // bits that went from 0 to 1
    last_k = k;

    if (rise & (1 << PK0)) { if (k & (1 << PK1)) enc[0]++; else enc[0]--; }     // motor 1: A = A8,  B = A9
    if (rise & (1 << PK4)) { if (k & (1 << PK5)) enc[1]++; else enc[1]--; }     // motor 2: A = A12, B = A13
    if (rise & (1 << PK2)) { if (k & (1 << PK3)) enc[2]++; else enc[2]--; }     // motor 3: A = A10, B = A11
}

void encoder_init(void)                     // configures the encoder pins and their interrupt
{
    DDRK  &= ~ENC_MASK;                     // PK0..PK5 as inputs
    PORTK |=  ENC_MASK;                     // internal pull-ups
    last_k = PINK;                          // starting levels

    PCMSK2 = ENC_MASK;                      // pin change interrupt enabled on these pins only
    PCIFR  = (1 << PCIF2);                  // clear any pending flag
    PCICR |= (1 << PCIE2);                  // enable the PCINT2 group (PORTK)
}

int32_t encoder_get(uint8_t id)             // reads an encoder counter safely
{
    if (id > 2) return 0;                   // invalid motor
    uint8_t s = SREG;                       // save the interrupt state
    cli();                                  // block interrupts so the 32-bit value is not changed mid-read
    int32_t x = enc[id];                    // copy the counter
    SREG = s;                               // restore the interrupt state
    return x;                               // give the value back
}
