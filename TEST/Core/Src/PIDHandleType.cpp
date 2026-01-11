/*
 * PIDHandleType.cpp
 *
 *  Created on: Dec 8, 2025
 *      Author: HOANG LONG
 */

#define PID_DT_EPS 1e-6f
#define PID_D_ALPHA 0.2f

#include "PIDHandleType.h"

PID_HandleType::PID_HandleType(float kp, float ki, float kd, float i_lim, float out_lim) {
	Kp = kp;
	Ki = ki;
	Kd = kd;
	prev_err = 0.0f;
	//total_err = 0.0f;

	i_limit = i_lim;
	out_limit = out_lim;

	// Reset bộ nhớ
	integral = 0.0f;
	prevMeasurement = 0.0f;
	prevDerivative = 0.0f;
}

void PID_HandleType::Calculate_Error(float input, float setpoint, float dt){
	float current_err = setpoint - input;
	float P = Kp * current_err;
	total_err += current_err;


	float derivative_raw = -(input - prevMeasurement) / dt;
	float derivative = prevDerivative + PID_D_ALPHA * (derivative_raw - prevDerivative);
	float D = Kd * derivative;

	float integrator_candidate = integral + current_err * dt;
	if (integrator_candidate > i_limit) integrator_candidate = i_limit;
	else if (integrator_candidate < -i_limit) integrator_candidate = -i_limit;

	integral = integrator_candidate;
	float I = Ki * integral;

	float output = P + I + D;

	if (output > out_limit) output = out_limit;
	else if (output < -out_limit) output = -out_limit;

	prev_err = current_err;
	prevMeasurement = input;
	prevDerivative = derivative;

	err = output;
//	float current_err = setpoint - input;
//			float p = Kp*current_err;
//			total_err+=current_err;
//			float i = Ki*total_err;
//			float d = Kd*(current_err - prev_err);
//			prev_err = current_err;
//			err = p+i+d;
}




float PID_HandleType::Get_Error(){
	return err;
}

void PID_HandleType::PID_Reset() {
    prev_err = 0.0f;
    integral = 0.0f;
    prevMeasurement = 0.0f;
    prevDerivative = 0.0f;
}
