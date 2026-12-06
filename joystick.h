/*
 * joystick.h - KY-023 joystick (two analog axes + push button)
 *
 *   VRx -> A5 (PF5),  VRy -> A6 (PF6),  SW -> A7 (PF7)
 *
 * The axes are returned already processed:
 *   -100 .. +100, and 0 while the stick is inside the dead zone.
 * This way the motors and the servo do not need to know anything about the ADC.
 */
#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdint.h>

#define JOY_SIGN_X   1              // set to -1 to invert the X axis
#define JOY_SIGN_Y   1              // set to -1 to invert the Y axis

void    joystick_init(void);                // ADC + button pin
void    joystick_update(void);              // call on every pass of the main loop (button debounce)
int8_t  joystick_x(void);                   // X axis: -100..+100 (reads the ADC)
int8_t  joystick_y(void);                   // Y axis: -100..+100 (reads the ADC)
uint8_t joystick_button_pressed(void);      // returns 1 once for every press of the button

#endif /* JOYSTICK_H */
