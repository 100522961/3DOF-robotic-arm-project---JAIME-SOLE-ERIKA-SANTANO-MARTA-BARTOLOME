/*
 * servo.h - SG90 micro servo on Timer1 (hardware PWM, 50 Hz)
 *
 *   Orange (signal) -> pin 13 (PB7 / OC1C)
 *   Red (+5V)       -> 5V (an external 5V supply is better)
 *   Brown (GND)     -> GND (common with the Arduino)
 */
#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

void    servo_init(void);                   // starts the 50 Hz signal with the servo centered
void    servo_set_angle(uint8_t degrees);   // goes directly to an angle (0..180)
void    servo_nudge(int8_t level);          // level -100..+100: changes the angle slowly (0 = keeps position)
uint8_t servo_get_angle(void);              // current angle in degrees (0..180)

#endif /* SERVO_H */
