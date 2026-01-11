/*
 * IMUHandleType.cpp
 *
 *  Created on: Dec 7, 2025
 *      Author: HOANG LONG
 */

#include "IMUHandleType.h"

#define ACCEL_SENSITIVITY 16384.0f
#define GYRO_SENSITIVITY 131.0f

IMU_HandleType IMU;

IMU_HandleType::IMU_HandleType() {
	Accel_x = 0;
	Accel_y = 0;
	Accel_z = 0;
	Gyro_x = 0;
	Gyro_y = 0;
	Gyro_z = 0;
    angle.roll = 0;
    angle.pitch  = 0;
    angle.yaw = 0;
}

void IMU_HandleType::Init(I2C_HandleTypeDef *hi2c){
	uint8_t check;
	uint8_t Data;
	HAL_I2C_Mem_Read (hi2c, MPU6050_ADDR, WHO_AM_I, 1, &check, 1, 1000);  // read WHO_AM_I
	if (check != 0x68)  // 0x68 will be returned by the sensor if everything goes well
	{
		return;
	}
	Data = 0x00;
	HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, PWR_MGMT_1, 1, &Data, 1, 1000); //select internal clock to 8 MHz
	Data = 0x07;
	HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, SMPLRT_DIV, 1, &Data, 1, 1000); //Sampling rate = 8kHz
	Data = 0x00;
	HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, ACCEL_CONFIG, 1, &Data, 1, 1000); //Set accelerometer range 2g
	HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, GYRO_CONFIG, 1, &Data, 1, 1000); //Set gyroscope range 250 deg/s
	Gyro_Calibrate(hi2c, 20);
}

void IMU_HandleType::Accel_Read(I2C_HandleTypeDef *hi2c){

	uint8_t Rx_Data[6];
	HAL_I2C_Mem_Read (hi2c, MPU6050_ADDR, ACCEL_XOUT_H, 1, Rx_Data, 6, 1000); //rezad accelerometer value
	int16_t Accel_X_RAW = (int16_t)(Rx_Data[0] << 8 | Rx_Data [1]);
	int16_t Accel_Y_RAW = (int16_t)(Rx_Data[2] << 8 | Rx_Data [3]);
	int16_t Accel_Z_RAW = (int16_t)(Rx_Data[4] << 8 | Rx_Data [5]);

	Accel_x = (float)Accel_X_RAW / ACCEL_SENSITIVITY;
	Accel_y = (float)Accel_Y_RAW / ACCEL_SENSITIVITY;
	Accel_z = (float)Accel_Z_RAW / ACCEL_SENSITIVITY;
}


void IMU_HandleType::Gyro_Read(I2C_HandleTypeDef *hi2c){

	uint8_t Rx_Data[6];
	HAL_I2C_Mem_Read (hi2c, MPU6050_ADDR, 0x43, 1, Rx_Data, 6, 1000); //read gyroscope
	int16_t Gyro_X_RAW = (int16_t)(Rx_Data[0] << 8 | Rx_Data [1]);
	int16_t Gyro_Y_RAW = (int16_t)(Rx_Data[2] << 8 | Rx_Data [3]);
	int16_t Gyro_Z_RAW = (int16_t)(Rx_Data[4] << 8 | Rx_Data [5]);

	Gyro_x = (float)Gyro_X_RAW / GYRO_SENSITIVITY;
	Gyro_y = (float)Gyro_Y_RAW / GYRO_SENSITIVITY;
	Gyro_z = (float)Gyro_Z_RAW / GYRO_SENSITIVITY;

	Gyro_x -= Gyro_x_bias;
	Gyro_y -= Gyro_y_bias;
	Gyro_z -= Gyro_z_bias;

}

void IMU_HandleType::Gyro_Calibrate(I2C_HandleTypeDef *hi2c, int num_samples) {
    long sum_x = 0;
    long sum_y = 0;
    long sum_z = 0;

    // Đọc N lần mẫu
    for (int i = 0; i < num_samples; i++) {
        // Gọi hàm đọc RAW data (cần tách riêng hàm đọc raw)
        // Hiện tại, ta có thể dùng lại phần đọc RAW data trong Gyro_Read
        uint8_t Rx_Data[6];
        HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, 0x43, 1, Rx_Data, 6, 1000);

        int16_t Gyro_X_RAW = (int16_t)(Rx_Data[0] << 8 | Rx_Data[1]);
        int16_t Gyro_Y_RAW = (int16_t)(Rx_Data[2] << 8 | Rx_Data[3]);
        int16_t Gyro_Z_RAW = (int16_t)(Rx_Data[4] << 8 | Rx_Data[5]);

        sum_x += Gyro_X_RAW;
        sum_y += Gyro_Y_RAW;
        sum_z += Gyro_Z_RAW;

        HAL_Delay(5); // Chờ 5ms giữa các lần đọc
    }

    float avg_x_raw = (float)sum_x / num_samples;
        float avg_y_raw = (float)sum_y / num_samples;
        float avg_z_raw = (float)sum_z / num_samples;

        Gyro_x_bias = avg_x_raw / GYRO_SENSITIVITY;
        Gyro_y_bias = avg_y_raw / GYRO_SENSITIVITY;
        Gyro_z_bias = avg_z_raw / GYRO_SENSITIVITY;
}

void IMU_HandleType::Compute_Angle(float dt) {

    float accRoll  = atan2(Accel_y, Accel_z) * 180.0f / M_PI;
    float accPitch = atan2(-Accel_x, sqrt(Accel_y * Accel_y + Accel_z * Accel_z)) * 180.0f / M_PI;

    float gyroRollRate  = Gyro_x;
    float gyroPitchRate = Gyro_y;
    float gyroYawRate = Gyro_z;

    angle.pitch  += gyroRollRate  * dt;
    angle.roll += gyroPitchRate * dt;
    angle.yaw += gyroYawRate * dt;
    if (angle.yaw > 180.0f) {
        angle.yaw -= 360.0f;
    } else if (angle.yaw < -180.0f) {
       angle.yaw += 360.0f;
    }
    const float alpha = 0.98f;

    angle.pitch  = alpha * angle.pitch  + (1.0f - alpha) * accPitch;
    angle.roll = alpha * angle.roll + (1.0f - alpha) * accRoll;
}


float IMU_HandleType::Get_roll(){
	return angle.roll;
}

float IMU_HandleType::Get_pitch(){
	return angle.pitch;
}

float IMU_HandleType::Get_yaw(){
	return angle.yaw;
}

Angles_t IMU_HandleType::Get_angle(){
	return angle;
}


