/*
 * encoder.h - Quadrature encoders of the 3 DC motors (x1 decoding, same scale as before)
 *
 *   Motor 1: A -> A8  (PK0)   B -> A9  (PK1)
 *   Motor 2: A -> A12 (PK4)   B -> A13 (PK5)
 *   Motor 3: A -> A10 (PK2)   B -> A11 (PK3)
 *   (VCC to 5V, GND to GND)
 *
 * The pins belong to PORTK, which has pin change interrupts (PCINT2).
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

void    encoder_init(void);                 // pins + pin change interrupt (call before sei())
int32_t encoder_get(uint8_t id);            // pulse count of a motor (0 = motor 1, 1 = motor 2, 2 = motor 3)

#endif /* ENCODER_H */
