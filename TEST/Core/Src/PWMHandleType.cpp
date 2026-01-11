/*
 * PWMHandleType.cpp
 *
 *  Created on: Dec 7, 2025
 *      Author: HOANG LONG
 */

#include "PWMHandleType.h"

PWM_HandleType PWM;

PWM_HandleType::PWM_HandleType() {
	motor1 = 0;
	motor2 = 0;
	motor3 = 0;
	motor4 = 0;
}

void PWM_HandleType::Init(TIM_HandleTypeDef *htim){
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_4);
}

void PWM_HandleType::Set_Duty(TIM_HandleTypeDef *htim){
	if(motor1 > PWM_PERIOD_ARR) motor1 = PWM_PERIOD_ARR;
	if(motor2 > PWM_PERIOD_ARR) motor2 = PWM_PERIOD_ARR;
	if(motor3 > PWM_PERIOD_ARR) motor3 = PWM_PERIOD_ARR;
	if(motor4 > PWM_PERIOD_ARR) motor4 = PWM_PERIOD_ARR;

	__HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, motor1);
	__HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, motor2);
	__HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_3, motor3);
	__HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_4, motor4);
}

void PWM_HandleType::Input_Duty(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4){
	motor1 = m1;
	motor2 = m2;
	motor3 = m3;
	motor4 = m4;
}

void PWM_HandleType::Calculate_Duty()
{

}

