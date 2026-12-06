/*
 * joystick.c - KY-023 joystick (two analog axes + push button)
 */
#include "config.h"
#include <avr/io.h>
#include "joystick.h"
#include "timebase.h"

/* ---------- Adjustable parameters ---------- */
#define JOY_CENTER       512        // ADC value when the joystick is at rest (range 0..1023)
#define JOY_DEAD_ZONE     80        // area around the center where the joystick is ignored
#define JOY_X_CH           5        // ADC channel of VRx (A5)
#define JOY_Y_CH           6        // ADC channel of VRy (A6)
#define JOY_DEBOUNCE_MS   30        // button debounce time in milliseconds

/* ---------- ADC ---------- */
static void adc_init(void)                  // turns on and configures the analog-to-digital converter
{
    ADMUX  = (1 << REFS0);                  // reference voltage = AVcc (5V)
    ADCSRA = (1 << ADEN)                    // enable the ADC
           | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);    // clock divider 128 -> 125 kHz (accurate)
}

static uint16_t adc_read(uint8_t channel)   // reads one analog channel (0..7) and returns 0..1023
{
    ADMUX  = (1 << REFS0) | (channel & 0x07);   // select the channel, keep the AVcc reference
    ADCSRB &= ~(1 << MUX5);                 // MUX5 = 0 so channels 0..7 are used (PORTF)
    ADCSRA |= (1 << ADSC);                  // start a throw-away conversion (lets the input settle)
    while (ADCSRA & (1 << ADSC));           // wait until it finishes
    ADCSRA |= (1 << ADSC);                  // start the real conversion
    while (ADCSRA & (1 << ADSC));           // wait until it finishes
    return ADC;                             // return the 10-bit result
}

/* Reads one axis and converts it to -100..+100 (0 inside the dead zone) */
static int8_t axis_read(uint8_t channel, int8_t sign)
{
    int16_t dev = sign * ((int16_t)adc_read(channel) - JOY_CENTER);     // signed tilt
    int16_t mag = (dev < 0) ? -dev : dev;   // how far the stick is from the center
    if (mag <= JOY_DEAD_ZONE) return 0;     // inside the dead zone: stick considered centered
    if (mag > JOY_CENTER) mag = JOY_CENTER; // limit the tilt to the maximum possible value
    int8_t level = (int8_t)(1 + ((int32_t)(mag - JOY_DEAD_ZONE) * 99) / (JOY_CENTER - JOY_DEAD_ZONE));  // 1 .. 100
    return (dev > 0) ? level : -level;      // the sign gives the direction
}

/* ---------- Button with debounce ---------- */
static uint8_t  btn_stable   = 1;           // debounced button state (1 = released)
static uint8_t  btn_previous = 1;           // last raw button reading
static uint32_t btn_t_change = 0;           // time of the last raw button change
static uint8_t  btn_event    = 0;           // 1 = a press happened and nobody has read it yet

void joystick_init(void)
{
    DDRF  &= ~(1 << PF7);                   // joystick button on A7 (PF7) as input
    PORTF |=  (1 << PF7);                   // internal pull-up: reads 1 when released, 0 when pressed
    adc_init();                             // analog reading for the axes
}

void joystick_update(void)                  // debounce: must be called often
{
    uint32_t now = millis();                // current time in milliseconds
    uint8_t reading = (PINF & (1 << PF7)) ? 1 : 0;      // raw button state (1 = released, 0 = pressed)

    if (reading != btn_previous) {          // the raw reading changed (could be bounce)
        btn_previous = reading;             // remember the new raw reading
        btn_t_change = now;                 // restart the debounce timer
    }
    if ((now - btn_t_change) >= JOY_DEBOUNCE_MS && reading != btn_stable) {     // stable long enough and different from the accepted state
        btn_stable = reading;               // accept the new state
        if (btn_stable == 0) {              // falling edge = the button has just been pressed
            btn_event = 1;                  // remember the press
        }
    }
}

uint8_t joystick_button_pressed(void)       // returns 1 only once per press
{
    if (btn_event) {
        btn_event = 0;                      // consume the event
        return 1;
    }
    return 0;
}

int8_t joystick_x(void) { return axis_read(JOY_X_CH, JOY_SIGN_X); }
int8_t joystick_y(void) { return axis_read(JOY_Y_CH, JOY_SIGN_Y); }
