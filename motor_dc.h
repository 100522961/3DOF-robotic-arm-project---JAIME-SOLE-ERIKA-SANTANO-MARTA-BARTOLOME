/*
 * motor_dc.h - 3 DC motors driven through 2 L298N drivers
 *
 *   DRIVER 1 (L298N)
 *     Motor 2 (output A): IN1 <- pin 22   IN2 <- pin 23   ENA <- pin 5  (Timer3, OC3A)
 *     Motor 1 (output B): IN3 <- pin 24   IN4 <- pin 25   ENB <- pin 6  (Timer4, OC4A)
 *   DRIVER 2 (L298N)
 *     Motor 3 (output A): IN1 <- pin 26   IN2 <- pin 27   ENA <- pin 7  (Timer4, OC4B)
 */
#ifndef MOTOR_DC_H
#define MOTOR_DC_H

#include <stdint.h>

enum { MOTOR_1 = 0, MOTOR_2 = 1, MOTOR_3 = 2 };     // motor identifiers

void motor_dc_init(void);                                       // pins + PWM, all motors stopped
void motor_dc_set(uint8_t id, int8_t direction, uint8_t pwm);   // direction (+1 / -1 / 0) and raw PWM (0..255)
void motor_dc_drive(uint8_t id, int8_t level);                  // level -100..+100: sign = direction, magnitude = speed
void motor_dc_stop(uint8_t id);                                 // stops one motor
void motor_dc_stop_all(void);                                   // stops the three motors

#endif /* MOTOR_DC_H */
