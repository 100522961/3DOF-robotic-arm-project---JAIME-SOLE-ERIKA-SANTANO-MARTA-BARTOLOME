#include "pid.h"

void pid_init(PID_Controller *pid, float kp, float ki, float kd, float out_min, float out_max)
{
	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
	pid->out_min = out_min;
	pid->out_max = out_max;
	pid->setpoint = 0.0f;
	pid_reset(pid);
}

void pid_set_gains(PID_Controller *pid, float kp, float ki, float kd)
{
	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
}

void pid_reset(PID_Controller *pid)
{
	pid->error_acum = 0.0f;
	pid->error_prev = 0.0f;
}

float pid_compute(PID_Controller *pid, float posicion_actual, uint32_t dt_ms)
{
	if (dt_ms == 0) return 0.0f;
	
	float dt = (float)dt_ms / 1000.0f; /* from ms to s */
	
	/* 1. Actual error */
	float error = pid->setpoint - posicion_actual;
	
	/* 2. Proportional gain */
	float p_term = pid->kp * error;
	
	/* 3. Integral gain (with Anti-Windup) */
	pid->error_acum += error * dt;
	float i_term = pid->ki * pid->error_acum;
	
	/* Avoid saturation of the integral */
	if (i_term > pid->out_max) {
		i_term = pid->out_max;
		pid->error_acum = pid->out_max / (pid->ki > 0.0f ? pid->ki : 1.0f);
		} else if (i_term < pid->out_min) {
		i_term = pid->out_min;
		pid->error_acum = pid->out_min / (pid->ki > 0.0f ? pid->ki : 1.0f);
	}
	
	/* 4. Derivative gain */
	float d_term = pid->kd * ((error - pid->error_prev) / dt);
	pid->error_prev = error;
	
	/* 5. Total sum */
	float output = p_term + i_term + d_term;
	
	if (output > pid->out_max) {
		output = pid->out_max;
		} else if (output < pid->out_min) {
		output = pid->out_min;
	}
	
	return output;
}
