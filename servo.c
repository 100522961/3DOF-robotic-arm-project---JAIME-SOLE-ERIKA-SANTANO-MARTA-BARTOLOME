/*
 * servo.c - SG90 micro servo on Timer1 (hardware PWM, 50 Hz)
 */
#include "config.h"
#include <avr/io.h>
#include "servo.h"

/* Servo pulse width in timer ticks (Timer1, prescaler 8 -> 1 tick = 0.5 us) */
#define SERVO_MIN         1200      // 600 us  -> about 0 degrees
#define SERVO_MAX         4800      // 2400 us -> about 180 degrees
#define SERVO_CENTER      3000      // 1500 us -> about 90 degrees
#define SERVO_STEP_MAX      25      // maximum change per call of servo_nudge() (full tilt)

static int32_t servo_pos = SERVO_MIN;       // current pulse width in ticks (starts at 0 degrees)

void servo_init(void)                       // configures Timer1 to generate the servo signal
{
    DDRB  |= (1 << PB7);                    // pin 13 (PB7 / OC1C) as output
    TCCR1A = (1 << COM1C1) | (1 << WGM11);  // non-inverting output on OC1C, fast PWM with ICR1 as TOP (part 1)
    TCCR1B = (1 << WGM13) | (1 << WGM12)    // fast PWM with ICR1 as TOP (part 2)
           | (1 << CS11);                   // prescaler 8 -> 1 tick = 0.5 us
    ICR1   = 39999;                         // TOP value: 40000 ticks * 0.5 us = 20 ms = 50 Hz
    servo_pos = SERVO_MIN;
    OCR1C  = (uint16_t)servo_pos;           // start with the servo at 0 degrees (pulse = 0.6 ms)
}

void servo_set_angle(uint8_t degrees)
{
    if (degrees > 180) degrees = 180;       // limit the angle
    servo_pos = SERVO_MIN + ((int32_t)(SERVO_MAX - SERVO_MIN) * degrees) / 180;
    OCR1C = (uint16_t)servo_pos;
}

void servo_nudge(int8_t level)
{
    if (level == 0) return;                 // no tilt: the servo keeps its position

    int16_t mag = (level < 0) ? -level : level;     // 1 .. 100
    if (mag > 100) mag = 100;               // safety limit
    int32_t step = ((int32_t)mag * SERVO_STEP_MAX) / 100;   // bigger tilt = bigger step
    if (step < 1) step = 1;                 // always move at least one tick

    servo_pos += (level > 0) ? step : -step;        // add or subtract depending on the tilt direction
    if (servo_pos > SERVO_MAX) servo_pos = SERVO_MAX;   // do not exceed the upper limit
    if (servo_pos < SERVO_MIN) servo_pos = SERVO_MIN;   // do not go below the lower limit
    OCR1C = (uint16_t)servo_pos;            // update the servo pulse width
}

uint8_t servo_get_angle(void)
{
    return (uint8_t)(((servo_pos - SERVO_MIN) * 180L) / (SERVO_MAX - SERVO_MIN));   // ticks -> degrees
}