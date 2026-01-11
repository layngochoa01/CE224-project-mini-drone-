/*
 * IMUHandleType.h
 *
 *  Created on: Dec 7, 2025
 *      Author: HOANG LONG
 */

#ifndef SRC_IMUHANDLETYPE_H_
#define SRC_IMUHANDLETYPE_H_

#include "main.h"
#include "math.h"

#define MPU6050_ADDR (0x68 << 1)
#define WHO_AM_I 0x75
#define PWR_MGMT_1 0x6B
#define SMPLRT_DIV 0x19
#define GYRO_CONFIG 0x1B
#define ACCEL_CONFIG 0x1C
#define ACCEL_XOUT_H 0x3B
#define GYRO_XOUT_H 0x43




typedef struct Angles_t{
	float roll = 0;
	float pitch = 0;
	float yaw = 0;
} Angles_t;



class IMU_HandleType {
private:
	volatile float Accel_x, Accel_y, Accel_z, Gyro_x, Gyro_y, Gyro_z;
	float Gyro_x_bias, Gyro_y_bias, Gyro_z_bias;
	volatile uint8_t Data_Ready_Flag = 0;
	Angles_t angle{0};

	float roll_level_offset = 0.0f;
	float pitch_level_offset = 0.0f;
public:
	IMU_HandleType();
	void Init(I2C_HandleTypeDef *hi2c);
	void Accel_Read(I2C_HandleTypeDef *hi2c);
	void Gyro_Read(I2C_HandleTypeDef *hi2c);
	void Compute_Angle(float dt);
	void Gyro_Calibrate(I2C_HandleTypeDef *hi2c, int num_samples);
	float Get_pitch();
	float Get_roll();
	float Get_yaw();
	uint8_t Get_Data_Ready_Flag(){ return Data_Ready_Flag; };

	void Set_Data_Ready_Flag(uint8_t state){ Data_Ready_Flag = state; };

	Angles_t Get_angle();
};
extern IMU_HandleType IMU;

#endif /* SRC_IMUHANDLETYPE_H_ */
