/*
 * motor_pos.c - Position control (PID) of the 3 DC motors, with joint range limits
 */
#include "config.h"
#include "motor_pos.h"
#include "motor_dc.h"
#include "encoder.h"
#include "pid.h"

/* ================= ADJUSTABLE PARAMETERS ================= */

/* PID gains of each motor: { motor 1, motor 2, motor 3 } */
static const float KP[3] = { 2.0f,  1.6f,  2.5f  };
static const float KI[3] = { 0.0f, 0.0f, 0.0f };
static const float KD[3] = { 0.2f,  0.3f,  0.4f  };

/* If a motor RUNS AWAY (goes faster and faster in one direction instead of
 * going to the target), its PWM direction and its encoder are opposite: set -1 for it. */
static const int8_t DIR_SIGN[3] = { -1, 1, 1 };    // motor 1 reversed (its encoder counts the other way)
static const float PWM_MIN_POS[3] = { 110.0f,  90.0f, 120.0f };   // minimum PWM when moving towards + counts
static const float PWM_MIN_NEG[3] = { 110.0f, 130.0f, 120.0f };   // minimum PWM when moving towards - counts
static const float DEADBAND[3] = { 3.0f, 3.0f, 4.0f };   // error (counts) under which each motor is stopped

/* ---- Joint ranges (limits), in DEGREES ----
 * They are measured from the position the arm has WHEN IT IS POWERED ON (that position is 0 degrees).
 * Positive = the direction in which the encoder count goes up. If a joint turns the other way,
 * swap the sign of its two values. The target can never leave this range, so neither the joystick
 * nor the tests can push a joint past it.
 *   motor 1:    -90 .. +90 deg   (it moves one way and then comes back)
 *   motor 2: -90 ..    90 deg   (the opposite way)
 *   motor 3: -120 ..    120 deg
 * Power the arm on with every joint at the END of its travel where the range starts (the 0 deg side). */
static const float RANGE_MIN_DEG[3] = {    -90.0f, -90.0f, -120.0f };
static const float RANGE_MAX_DEG[3] = {  90.0f,    90.0f,    120.0f };

/* Encoder counts per degree of the JOINT (x1 decoding: one count per cycle of channel A):
 *   counts per degree = (encoder cycles per motor turn * gear ratio * any extra reduction) / 360 --> (11x506)/360*/
static const float COUNTS_PER_DEG[3] = { 15.46f, 15.46f, 15.46f };

/* 1 = the joint ranges above are enforced. 0 = NO LIMITS: use it only to CALIBRATE COUNTS_PER_DEG
 * (move a joint freely, measure its angle and read P in the terminal). Set it back to 1 afterwards. */
#define MP_USE_LIMITS         1

#define MP_TARGET_STEP_MAX  15.0f   // counts the target moves per control cycle (20 ms) at full tilt
#define MP_GOTO_STEP        10.0f   // counts per 20 ms cycle in a terminal move (~32 deg/s)
#define MP_MAX_LEAD        200.0f   // the target can never be further than this many counts from the real position
#define MP_PWM_MAX         255.0f   // maximum PWM

/* Safety: if one of these happens the motor is switched OFF (fault) until the stick is centered */
#define MP_FAULT_ERROR     900.0f   // error bigger than this -> the encoder counts the wrong way (runaway)
#define MP_STALL_MS          1000   // driving for this long (ms) without moving...
#define MP_STALL_COUNTS         5   // ...more than this many counts -> encoder not counting or motor blocked

/* ========================================================= */

static PID_Controller pid[3];       // one PID per motor
static float    target[3];          // target position of each motor (counts)
static float    origin[3];          // encoder count at power-up (0 degrees)
static float    limit_lo[3];        // lower limit (counts)
static float    limit_hi[3];        // upper limit (counts)
static uint8_t  fault[3];           // 1 = motor switched off by the safety
static float    stall_ref[3];       // position when the stall timer started
static uint16_t stall_ms[3];        // time driving without moving
static float    goal[3];            // final position of a terminal move (counts)
static uint8_t  goal_on[3];         // 1 = the target is still travelling towards goal[]

void motor_pos_init(void)
{
    for (uint8_t i = 0; i < 3; i++) {
        pid_init(&pid[i], KP[i], KI[i], KD[i], -MP_PWM_MAX, MP_PWM_MAX);
        origin[i]    = (float)encoder_get(i);   // this position is 0 degrees
        limit_lo[i]  = origin[i] + RANGE_MIN_DEG[i] * COUNTS_PER_DEG[i];
        limit_hi[i]  = origin[i] + RANGE_MAX_DEG[i] * COUNTS_PER_DEG[i];
        target[i]    = origin[i];               // start holding the current position
        fault[i]     = 0;
        stall_ref[i] = origin[i];
        stall_ms[i]  = 0;
		goal_on[i] = 0;
    }
}

static float clamp_limits(uint8_t id, float t)  // keeps a target inside the joint range
{
#if MP_USE_LIMITS
    if (t > limit_hi[id]) t = limit_hi[id];
    if (t < limit_lo[id]) t = limit_lo[id];
#else
    (void)id;
#endif
    return t;
}

void motor_pos_set_gains(uint8_t id, float kp, float ki, float kd)
{
    if (id > 2) return;
    pid_set_gains(&pid[id], kp, ki, kd);
}

float motor_pos_get_target(uint8_t id)
{
    return (id > 2) ? 0.0f : target[id];
}

void motor_pos_set_target(uint8_t id, float counts)
{
    if (id > 2) return;
    target[id] = clamp_limits(id, counts);
}

float motor_pos_get_angle(uint8_t id)
{
    if (id > 2) return 0.0f;
    return ((float)encoder_get(id) - origin[id]) / COUNTS_PER_DEG[id];
}

float motor_pos_counts_per_deg(uint8_t id)
{
    return (id > 2) ? 1.0f : COUNTS_PER_DEG[id];
}

float motor_pos_far_limit(uint8_t id)
{
    if (id > 2) return 0.0f;
    float d_lo = origin[id] - limit_lo[id];     // distance from the origin to each limit
    float d_hi = limit_hi[id] - origin[id];
    return (d_hi >= d_lo) ? limit_hi[id] : limit_lo[id];
}

uint8_t motor_pos_faults(void)
{
    return (uint8_t)(fault[0] | (fault[1] << 1) | (fault[2] << 2));     // bit 0 = motor 1, bit 1 = motor 2, bit 2 = motor 3
}

void motor_pos_jog(uint8_t id, int8_t level)
{
    if (id > 2) return;

    if (level == 0) {                           // stick centered
        if (fault[id]) {                        // the fault is cleared when the stick is released
            fault[id]  = 0;
			goal_on[id] = 0;                            // the joystick takes over: cancel any terminal move
            target[id] = clamp_limits(id, (float)encoder_get(id));  // and the motor holds where it is now
            pid_reset(&pid[id]);
            stall_ms[id] = 0;
        }
        return;                                 // target stays
    }
    if (fault[id]) return;                      // motor off: ignore the stick until it is centered

    float t   = target[id] + (float)level * (MP_TARGET_STEP_MAX / 100.0f);  // move the target proportionally to the tilt
    float pos = (float)encoder_get(id);
    if (t > pos + MP_MAX_LEAD) t = pos + MP_MAX_LEAD;   // do not let the target run away if the motor is blocked
    if (t < pos - MP_MAX_LEAD) t = pos - MP_MAX_LEAD;
    target[id] = clamp_limits(id, t);           // and never outside the joint range
}

float motor_pos_goto_deg(uint8_t id, float deg)
{
	if (id > 2) return 0.0f;

	goal[id] = clamp_limits(id, origin[id] + deg * COUNTS_PER_DEG[id]);

	if (fault[id]) {                            // a new command clears a safety stop
		fault[id]  = 0;
		target[id] = clamp_limits(id, (float)encoder_get(id));
		pid_reset(&pid[id]);
	}
	stall_ms[id]  = 0;
	stall_ref[id] = (float)encoder_get(id);
	goal_on[id]   = 1;

	return (goal[id] - origin[id]) / COUNTS_PER_DEG[id];
}

uint8_t motor_pos_is_moving(uint8_t id)
{
	return (id > 2) ? 0 : goal_on[id];
}

void motor_pos_update(uint32_t dt_ms)
{
    for (uint8_t i = 0; i < 3; i++) {
        float pos = (float)encoder_get(i);

        if (fault[i]) {
	        motor_dc_stop(i);
	        target[i]  = clamp_limits(i, pos);
	        goal_on[i] = 0;                     // cancel the terminal move
	        continue;
        }

        if (goal_on[i]) {                       // ramp the target towards the goal
	        float t = target[i];
	        float d = goal[i] - t;
	        if      (d >  MP_GOTO_STEP) t += MP_GOTO_STEP;
	        else if (d < -MP_GOTO_STEP) t -= MP_GOTO_STEP;
	        else                        t  = goal[i];
	        if (t > pos + MP_MAX_LEAD) t = pos + MP_MAX_LEAD;
	        if (t < pos - MP_MAX_LEAD) t = pos - MP_MAX_LEAD;
	        target[i] = clamp_limits(i, t);
	        if (target[i] == goal[i]) goal_on[i] = 0;
        }

        float error = target[i] - pos;

        if (error > MP_FAULT_ERROR || error < -MP_FAULT_ERROR) {    // runaway: the error keeps growing
            fault[i] = 1;
            motor_dc_stop(i);
            continue;
        }

        if (error <= DEADBAND[i] && error >= -DEADBAND[i]) {    // close enough: stop the motor
            motor_dc_stop(i);
            pid[i].error_acum = 0.0f;           // forget the integral
            pid[i].error_prev = error;          // avoid a derivative kick when it starts moving again
            stall_ms[i]  = 0;
            stall_ref[i] = pos;
            continue;
        }

        /* Stall check: we are driving the motor but the encoder does not move */
        float moved = pos - stall_ref[i];
        if (moved < 0.0f) moved = -moved;
        if (moved >= MP_STALL_COUNTS) {         // it moves: restart the timer
            stall_ms[i]  = 0;
            stall_ref[i] = pos;
        } else {
            stall_ms[i] += (uint16_t)dt_ms;
            if (stall_ms[i] >= MP_STALL_MS) {   // driving for too long without moving
                fault[i] = 1;
                motor_dc_stop(i);
                continue;
            }
        }

        pid[i].setpoint = target[i];
        float out = pid_compute(&pid[i], pos, dt_ms);
		
		if (out > 0.0f && out <  PWM_MIN_POS[i]) out =  PWM_MIN_POS[i];   // minimum PWM so the motor really moves
		if (out < 0.0f && out > -PWM_MIN_NEG[i]) out = -PWM_MIN_NEG[i];

        int8_t dir = (out > 0.0f) ? 1 : -1;
        float  mag = (out > 0.0f) ? out : -out;
        if (mag > MP_PWM_MAX) mag = MP_PWM_MAX;

        motor_dc_set(i, dir * DIR_SIGN[i], (uint8_t)mag);
    }
}
