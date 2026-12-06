/*
 * motor_pos.h - Position control (PID) of the 3 DC motors, with joint range limits
 *
 * Every motor has its own PID (pid.c). The joystick does not set the PWM directly:
 * it moves the TARGET position of the motor (in encoder counts) and the PID makes the motor
 * follow it. When the stick is released the target stays where it is and the PID holds the
 * motor in that position (also the motors that are not selected in the current mode).
 *
 * Each joint has a range in degrees, measured from the position the arm has at power-up (0 deg).
 * The target can never leave that range. See the parameters at the top of motor_pos.c.
 */
#ifndef MOTOR_POS_H
#define MOTOR_POS_H

#include <stdint.h>

void  motor_pos_init(void);                     // PIDs created, every target = current position, 0 deg = this position
void  motor_pos_jog(uint8_t id, int8_t level);  // level -100..+100: moves the target (0 = target stays)
void  motor_pos_update(uint32_t dt_ms);         // runs the 3 PIDs; call every control cycle, dt = ms since last call
void  motor_pos_set_gains(uint8_t id, float kp, float ki, float kd);   // change the gains of one motor
float motor_pos_get_target(uint8_t id);         // target position in encoder counts
void  motor_pos_set_target(uint8_t id, float counts);   // sets the target directly (limited to the joint range)
uint8_t motor_pos_faults(void);                 // safety: bit 0/1/2 = motor 1/2/3 switched off (runaway or encoder not counting)

float motor_pos_get_angle(uint8_t id);          // current joint angle in degrees from the power-up position
float motor_pos_counts_per_deg(uint8_t id);     // encoder counts per degree of the joint
float motor_pos_far_limit(uint8_t id);          // limit (in counts) that is farthest from the power-up position

float   motor_pos_goto_deg(uint8_t id, float deg);  // absolute angle from power-up, returns the angle really reached
uint8_t motor_pos_is_moving(uint8_t id);            // 1 while a terminal move is on its way
#endif /* MOTOR_POS_H */
