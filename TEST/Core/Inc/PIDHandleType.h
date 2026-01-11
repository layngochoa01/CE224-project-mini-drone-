/*
 * PIDHandleType.h
 *
 *  Created on: Dec 8, 2025
 *      Author: HOANG LONG
 */

#ifndef SRC_PIDHANDLETYPE_H_
#define SRC_PIDHANDLETYPE_H_

class PID_HandleType {
private:
	float Kp, Ki, Kd;
	float prev_err, total_err;
	float err;

	 float integral;
	// Derivative on measurement
	float prevMeasurement;
	float prevDerivative;
	//limit
	float i_limit;
	float out_limit;
public:

	PID_HandleType(float kp, float ki, float kd, float i_lim, float out_lim);
	void Calculate_Error(float input, float setpoint, float dt);
	float Get_Error();
	void PID_Reset();
};

#endif /* SRC_PIDHANDLETYPE_H_ */
