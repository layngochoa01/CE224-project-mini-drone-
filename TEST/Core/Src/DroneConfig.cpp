#include "DroneConfig.h"

void DroneConfig::handleStateStart()
{
	is_armed = 1;
	throttle =  START_THROTTLE;//10%

	// RESET PID tránh tích tụ
	PID_roll.PID_Reset();
	PID_pitch.PID_Reset();
	PID_yaw.PID_Reset();

	 // Reset góc mong muốn
	targetAngle.pitch = 0.0f;
	targetAngle.roll  = 0.0f;
	targetAngle.yaw   = currentAngle.yaw;

	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

void DroneConfig::handleStateStop()
{
	is_armed = 0;
	throttle = 0;
	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);

}

// cotrol THROTTLE
void DroneConfig::handleStateUp()
{
    if(is_armed)
    {
        throttle += THROTTLE_STEP;

        // Kẹp giá trị ngay tại đây
        if (throttle > MAX_USER_THROTTLE)
            throttle = MAX_USER_THROTTLE;
    }
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);

}

void DroneConfig::handleStateDown()
{
	if(is_armed)
	{
	   throttle -= THROTTLE_STEP;
	   // Kiểm tra để tránh số âm (tràn biến uint16)
	   if (throttle < THROTTLE_STEP )
	       throttle = 0;
	}
	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);

}

// control ROLL/PITCH
void DroneConfig::handleStateForward() // Tiến -> Chúi đầu (Giảm Pitch)
{
    targetAngle.pitch -= ANGLE_STEP;
    // Giới hạn góc nghiêng an toàn
    if(targetAngle.pitch < -MAX_TILT_ANGLE)
        targetAngle.pitch = -MAX_TILT_ANGLE;

	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

void DroneConfig::handleStateBack() // Lùi -> Ngửa đầu (Tăng Pitch)
{
    targetAngle.pitch += ANGLE_STEP;

    if(targetAngle.pitch > MAX_TILT_ANGLE)
        targetAngle.pitch = MAX_TILT_ANGLE;
	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

void DroneConfig::handleStateLeft() // Trái -> Nghiêng trái (Giảm Roll)
{
    targetAngle.roll -= ANGLE_STEP;

    if(targetAngle.roll < -MAX_TILT_ANGLE)
        targetAngle.roll = -MAX_TILT_ANGLE;

	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

void DroneConfig::handleStateRight() // Phải -> Nghiêng phải (Tăng Roll)
{
    targetAngle.roll += ANGLE_STEP;

    if (targetAngle.roll > MAX_TILT_ANGLE)
        targetAngle.roll = MAX_TILT_ANGLE;
	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

// control YAW

void DroneConfig::handleStateLeftAround() // P - Xoay trái
{
    targetAngle.yaw -= YAW_STEP;
	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

void DroneConfig::handleStateRightAround() // Q - Xoay phải
{
	targetAngle.yaw += YAW_STEP;
	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

void DroneConfig::setCurrentAngles(Angles_t x)
{
	currentAngle = x;
}

void DroneConfig::setTargetAngles(Angles_t x)
{
	targetAngle = x ;
}

