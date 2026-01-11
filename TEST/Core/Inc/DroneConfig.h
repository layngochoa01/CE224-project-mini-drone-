#ifndef DRONE_CONFIG_H_
#define DRONE_CONFIG_H_

#include "IMUHandleType.h"
#include "PIDHandleType.h"
#include "main.h"


#define MAX_USER_THROTTLE  4700

#define THROTTLE_STEP       100
#define START_THROTTLE		3000

#define ANGLE_STEP          2.0
#define YAW_STEP            5.0f
#define MAX_TILT_ANGLE      30.0f


class DroneConfig
{
protected:
	uint8_t is_armed;
	uint16_t throttle;
	Angles_t currentAngle;
	Angles_t targetAngle;
public:
	DroneConfig(uint8_t a = 0, uint16_t h = 0, Angles_t cAngle = {0}, Angles_t tAngle = {0} ):
					is_armed(a), throttle(h), currentAngle(cAngle), targetAngle(tAngle) {};

	uint8_t getArmed(){return this->is_armed; };
	uint16_t getThrottle(){return this->throttle; };
	float getCurrentRoll(){ return this->currentAngle.roll; };
	float getCurrentPitch(){ return this->currentAngle.pitch; };
	float getCurrentYaw(){ return this->currentAngle.yaw; };
	Angles_t getCurrentAngles(){ return this->currentAngle; };

	float getTargetRoll(){ return this->targetAngle.roll; };
	float getTargetPitch(){ return this->targetAngle.pitch; };
	float getTargetYaw(){ return this->targetAngle.yaw; };
	Angles_t getTargetAngles(){ return this->targetAngle; };

	void setArmed(uint8_t a){ is_armed = a; };
	void setThrottle(uint16_t a){ throttle = a; };
	void setCurrentAngles(Angles_t);
	void setTargetAngles(Angles_t);

	void handleStateStart();
	void handleStateStop();
	void handleStateUp();
	void handleStateDown();
	void handleStateForward();
	void handleStateBack();
	void handleStateLeft();
	void handleStateRight();
	void handleStateLeftAround();  // P
	void handleStateRightAround(); // Q

};

extern PID_HandleType PID_roll; // Cần khai báo extern ở đây
extern PID_HandleType PID_pitch;
extern PID_HandleType PID_yaw;


#endif
