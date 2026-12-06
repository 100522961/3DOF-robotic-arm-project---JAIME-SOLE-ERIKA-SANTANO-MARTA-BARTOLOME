/*
 * motor_dc.c - 3 DC motors driven through 2 L298N drivers
 */
#include "config.h"
#include <avr/io.h>
#include "motor_dc.h"

/* ---------- Adjustable parameters ---------- */
#define MOTOR_PWM_MIN   100         // minimum PWM so the motor is able to start spinning
#define MOTOR_PWM_MAX   255         // maximum PWM (8-bit full power)

/* Motor index: 0 = motor 1, 1 = motor 2, 2 = motor 3 */
static const uint8_t pin_in_a[3] = { PA2, PA0, PA4 };   // direction pin "A" per motor (IN3, IN1, IN1)
static const uint8_t pin_in_b[3] = { PA3, PA1, PA5 };   // direction pin "B" per motor (IN4, IN2, IN2)

void motor_dc_init(void)
{
    /* Direction pins */
    DDRA  |= 0x3F;                          // PA0..PA5 (pins 22..27) as outputs
    PORTA &= ~0x3F;                         // all low: every motor stopped

    /* PWM pins: Timer3 OC3A (pin 5), Timer4 OC4A (pin 6) and OC4B (pin 7) */
    DDRE |= (1 << PE3);                     // pin 5 as output (ENA of driver 1)
    DDRH |= (1 << PH3) | (1 << PH4);        // pins 6 and 7 as outputs (ENB driver 1, ENA driver 2)

    TCCR3A = (1 << COM3A1) | (1 << WGM30);  // Timer3: non-inverting PWM on OC3A, 8-bit fast PWM (part 1)
    TCCR3B = (1 << WGM32)  | (1 << CS31);   // Timer3: fast PWM (part 2), prescaler 8 -> about 7.8 kHz

    TCCR4A = (1 << COM4A1) | (1 << COM4B1) | (1 << WGM40);  // Timer4: PWM on OC4A and OC4B, 8-bit fast PWM
    TCCR4B = (1 << WGM42)  | (1 << CS41);   // Timer4: fast PWM (part 2), prescaler 8 -> about 7.8 kHz

    OCR3A = 0;                              // motor 2 starts stopped
    OCR4A = 0;                              // motor 1 starts stopped
    OCR4B = 0;                              // motor 3 starts stopped
}

void motor_dc_set(uint8_t id, int8_t direction, uint8_t pwm)
{
    if (id > MOTOR_3) return;               // invalid motor

    if (direction > 0) {                    // forward
        PORTA |=  (1 << pin_in_a[id]);      // IN "A" high
        PORTA &= ~(1 << pin_in_b[id]);      // IN "B" low
    } else if (direction < 0) {             // backward
        PORTA &= ~(1 << pin_in_a[id]);      // IN "A" low
        PORTA |=  (1 << pin_in_b[id]);      // IN "B" high
    } else {                                // stop
        PORTA &= ~((1 << pin_in_a[id]) | (1 << pin_in_b[id]));  // both inputs low
        pwm = 0;                            // and no PWM
    }

    switch (id) {                           // write the speed to the correct PWM register
        case MOTOR_1: OCR4A = pwm; break;
        case MOTOR_2: OCR3A = pwm; break;
        case MOTOR_3: OCR4B = pwm; break;
    }
}

void motor_dc_drive(uint8_t id, int8_t level)
{
    if (level == 0) {                       // zero = stop
        motor_dc_set(id, 0, 0);
        return;
    }
    int16_t mag = (level < 0) ? -level : level;     // 1 .. 100
    if (mag > 100) mag = 100;               // safety limit
    uint8_t pwm = (uint8_t)(MOTOR_PWM_MIN +         // scale linearly from PWM_MIN (level 1)...
        ((int32_t)(mag - 1) * (MOTOR_PWM_MAX - MOTOR_PWM_MIN)) / 99);   // ...to PWM_MAX (level 100)
    motor_dc_set(id, (level > 0) ? 1 : -1, pwm);    // the sign gives the direction
}

void motor_dc_stop(uint8_t id)
{
    motor_dc_set(id, 0, 0);
}

void motor_dc_stop_all(void)
{
    for (uint8_t i = 0; i < 3; i++) motor_dc_set(i, 0, 0);
}
