/*
 * 3 DC motors (encoder + PID position control) + SG90 micro servo + KY-023 joystick
 * Target board: ATmega2560 (Arduino Mega 2560), bare AVR C (no Arduino framework)
 *
 * MODE 1 (at power-up): joystick X axis -> motor 1 target,  joystick Y axis -> motor 2 target
 * MODE 2:               joystick X axis -> motor 3 target,  joystick Y axis -> servo
 * Every press of the joystick button toggles between MODE 1 and MODE 2.
 * Motors: the joystick MOVES THE TARGET POSITION (the further you tilt, the faster it moves)
 *         and a PID makes each motor follow its target. When released, the PID holds the position.
 *         The 3 PIDs always run, so the motors of the other mode also keep their position.
 * Servo:  while you tilt the stick the angle changes (the further, the faster); when released it keeps its position.
 *         It only moves in MODE 2.
 *
 * Modules:
 *   timebase  - millis() with Timer0
 *   joystick  - axes (-100..100) and button with debounce
 *   motor_dc  - direction + PWM of the 3 DC motors
 *   encoder   - pulse counters of the 3 motors
 *   pid       - generic PID controller
 *   motor_pos - 3 PIDs (position control of the motors)  <-- gains are adjusted here
 *   servo     - SG90 on pin 13 (PB7), powered from the Arduino 5V, no driver
 *   uart      - serial output (115200 baud)
 *
 * Serial line (every 100 ms): Mode, target (T) and real position (P) of each DC motor,
 * and the servo angle in degrees.
 *
 * BUILD
 *   avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os main.c timebase.c uart.c joystick.c \
 *           motor_dc.c encoder.c servo.c pid.c motor_pos.c -o arm.elf
 */
#include "config.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdio.h>
#include <stdlib.h>

#include "timebase.h"
#include "uart.h"
#include "joystick.h"
#include "motor_dc.h"
#include "encoder.h"
#include "servo.h"
#include "motor_pos.h"

#define CONTROL_PERIOD_MS   20      // how often the joystick is read and the PIDs run
#define SERIAL_PERIOD_MS   50      // how often a line is sent through the serial port (ms). 500 = 2 lines per second

#define CMD_LINE_MAX 32

/* Angle with one decimal ("-30.5"); AVR printf has no %f by default */
static void fmt_deg(char *out, uint8_t size, float deg)
{
	long t = (long)(deg * 10.0f + (deg >= 0.0f ? 0.5f : -0.5f));
	const char *sign = (t < 0) ? "-" : "";
	if (t < 0) t = -t;
	snprintf(out, size, "%s%ld.%ld", sign, t / 10, t % 10);
}

static void terminal_command(char *line)
{
	char  msg[80], a[12], b[12];
	char *p = line, *end;

	while (*p == ' ') p++;
	if (*p == '\0') return;

	if (*p == '?') {                        // "?" -> current angles
		char c[12];
		fmt_deg(a, sizeof(a), motor_pos_get_angle(0));
		fmt_deg(b, sizeof(b), motor_pos_get_angle(1));
		fmt_deg(c, sizeof(c), motor_pos_get_angle(2));
		snprintf(msg, sizeof(msg), "M1:%s M2:%s M3:%s Servo:%d deg\r\n", a, b, c, servo_get_angle());
		uart_puts(msg);
		return;
	}
    if (*p == 's' || *p == 'S') {           // "S <degrees>" -> servo to an angle 0..180
	    p++;
	    while (*p == ' ' || *p == ',' || *p == ':' || *p == '=') p++;
	    double deg = strtod(p, &end);
	    if (end == p) { uart_puts("ERR: use S <0-180>, e.g. S 90\r\n"); return; }
	    p = end;
	    while (*p == ' ') p++;
	    if (*p != '\0') { uart_puts("ERR: unexpected text after the degrees\r\n"); return; }

	    long d = (long)(deg + (deg >= 0.0 ? 0.5 : -0.5));   // round to whole degrees
	    uint8_t limited = (d < 0 || d > 180);
	    if (d < 0)   d = 0;
	    if (d > 180) d = 180;
	    servo_set_angle((uint8_t)d);
	    snprintf(msg, sizeof(msg), "OK Servo -> %ld deg%s\r\n", d, limited ? " (limited to 0..180)" : "");
	    uart_puts(msg);
	    return;
    }
	if (*p == 'm' || *p == 'M') p++;
	long motor = strtol(p, &end, 10);
	if (end == p || motor < 1 || motor > 3) {
		uart_puts("ERR: use <motor 1-3> <degrees>, e.g. 1 45\r\n");
		return;
	}
	p = end;
	while (*p == ' ' || *p == ',' || *p == ':' || *p == '=') p++;

	double deg = strtod(p, &end);
	if (end == p) { uart_puts("ERR: missing degrees, e.g. 1 45\r\n"); return; }
	p = end;
	while (*p == ' ') p++;
	if (*p != '\0') { uart_puts("ERR: unexpected text after the degrees\r\n"); return; }

	float real = motor_pos_goto_deg((uint8_t)(motor - 1), (float)deg);
	float diff = real - (float)deg;

	fmt_deg(a, sizeof(a), real);
	if (diff > 0.05f || diff < -0.05f)
	snprintf(msg, sizeof(msg), "OK M%ld -> %s deg (limited by the joint range)\r\n", motor, a);
	else
	snprintf(msg, sizeof(msg), "OK M%ld -> %s deg\r\n", motor, a);
	uart_puts(msg);
}

static void terminal_update(void)
{
	static char    line[CMD_LINE_MAX + 1];
	static uint8_t len = 0, overflow = 0;
	int16_t c;

	while ((c = uart_getc()) >= 0) {
		if (c == '\r' || c == '\n') {
			if (overflow) uart_puts("ERR: line too long\r\n");
			else if (len > 0) { line[len] = '\0'; terminal_command(line); }
			len = 0;
			overflow = 0;
			} else if (len < CMD_LINE_MAX) {
			line[len++] = (char)c;
			} else {
			overflow = 1;
		}
	}
}

int main(void)
{
    timebase_init();                        // 1 ms time base
    uart_init();                            // serial port
    joystick_init();                        // ADC + button
    motor_dc_init();                        // direction pins + PWM, all motors stopped
    encoder_init();                         // encoder pins and interrupts
    servo_init();                           // 50 Hz signal for the servo (pin 13), starts centered
    sei();                                  // enable interrupts globally
    motor_pos_init();                       // PIDs: every target = current position of its motor
	    uart_puts("Ready. Command: <motor 1-3> <degrees>  (e.g. 1 45),  S <0-180>,  ? = angles\r\n");

    uint8_t  mode = 0;                      // 0 = MODE 1 (motors 1 and 2), 1 = MODE 2 (motor 3 and servo)
    uint32_t t_control = millis();          // time of the last control cycle
    uint32_t t_serial  = t_control;         // time of the last serial message

    while (1) {
        uint32_t now = millis();            // current time in milliseconds
		terminal_update();                  // commands from the terminal
        /* --- Button: toggles the mode (the motors keep holding their position) --- */
        joystick_update();                  // debounce
        if (joystick_button_pressed()) {
            mode ^= 1;                      // toggle between MODE 1 and MODE 2
        }

        /* --- Control cycle every 20 ms --- */
        if (now - t_control >= CONTROL_PERIOD_MS) {
            uint32_t dt = now - t_control;  // real time since the last cycle, used by the PID
            t_control = now;

            int8_t x = joystick_x();        // -100..+100
            int8_t y = joystick_y();        // -100..+100

            if (mode == 0) {                // MODE 1: motors 1 and 2
                motor_pos_jog(MOTOR_1, x);
                motor_pos_jog(MOTOR_2, y);
            } else {                        // MODE 2: motor 3 and servo
                motor_pos_jog(MOTOR_3, x);
                servo_nudge(y);             // 0 = the servo keeps its position
            }

            motor_pos_update(dt);           // the 3 PIDs compute and drive the motors
        }

        /* --- Status message through the serial port --- */
        if (now - t_serial >= SERIAL_PERIOD_MS) {
            t_serial = now;
            char buf[128];
            snprintf(buf, sizeof(buf),
                     "Mode:%d,T1:%ld,P1:%ld,T2:%ld,P2:%ld,T3:%ld,P3:%ld,Servo:%d,Fault:%d\r\n",
                     mode + 1,
                     (long)motor_pos_get_target(0), (long)encoder_get(0),
                     (long)motor_pos_get_target(1), (long)encoder_get(1),
                     (long)motor_pos_get_target(2), (long)encoder_get(2),
                     servo_get_angle(),
                     motor_pos_faults());
            uart_puts(buf);
        }
    }
}

