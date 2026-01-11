/*
 * PWMHandleType.h
 *
 *  Created on: Dec 7, 2025
 *      Author: HOANG LONG
 */

#ifndef SRC_PWMHANDLETYPE_H_
#define SRC_PWMHANDLETYPE_H_

#include "main.h"

#define PWM_PERIOD_ARR  4999

class PWM_HandleType {
private:
	uint16_t motor1, motor2, motor3, motor4;
public:
	PWM_HandleType();
	void Init(TIM_HandleTypeDef *htim);
	void Calculate_Duty();
	void Input_Duty(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4);
	void Set_Duty(TIM_HandleTypeDef *htim);
};

extern PWM_HandleType PWM;

#endif /* SRC_PWMHANDLETYPE_H_ */
