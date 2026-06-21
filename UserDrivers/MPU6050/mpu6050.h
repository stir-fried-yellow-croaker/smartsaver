#ifndef __MPU6050_H
#define __MPU6050_H

#include "main.h"
#include "I2C.h"

// MPU6050地址（移位补充后）
#define MPU6050_ADDR 0xD0

// IMU 采样周期（ms），需与主循环 HAL_Delay 一致
#define IMU_SAMPLE_PERIOD_MS  20

// 结构体定义
typedef struct {
    float Ax, Ay, Az;    // 加速度 g
    float Gx, Gy, Gz;    // 陀螺仪 °/s
    float Roll, Pitch;   // 姿态角 °（加速度计）
    float Yaw;           // 偏航角 °（陀螺仪 Gz 积分，无磁力计修正，会漂移）
    float Temperature;   // 温度 °C
} MPU6050_Data;

// 全局数据实例（在 mpu6050.c 中定义）
extern MPU6050_Data mpu_data;

// 函数声明
uint8_t MPU6050_Init(void);
void MPU6050_Read_All(MPU6050_Data *data);
uint8_t MPU6050_Compare(MPU6050_Data *data);

// 内联辅助 getter
float MPU6050_GetGz(void);
float MPU6050_GetRoll(void);
float MPU6050_GetPitch(void);
float MPU6050_GetYaw(void);

#endif
