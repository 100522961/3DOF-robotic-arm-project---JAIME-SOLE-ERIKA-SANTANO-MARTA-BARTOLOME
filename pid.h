#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct {
	float kp;             
	float ki;            
	float kd;             
	
	float setpoint;      
	float error_acum;     
	float error_prev;     
	
	float out_min;        
	float out_max;       
} PID_Controller;


void pid_init(PID_Controller *pid, float kp, float ki, float kd, float out_min, float out_max);


void pid_set_gains(PID_Controller *pid, float kp, float ki, float kd);


void pid_reset(PID_Controller *pid);


float pid_compute(PID_Controller *pid, float posicion_actual, uint32_t dt_ms);

#endif
