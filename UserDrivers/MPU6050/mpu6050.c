#include "mpu6050.h"
#include <math.h>

// 私有函数
static void Write_Byte(uint8_t reg, uint8_t data);
static uint8_t Read_Byte(uint8_t reg);
static void Read_Bytes(uint8_t reg, uint8_t *buf, uint8_t len);

MPU6050_Data mpu_data;

// 检查姿态是否超出阈值
// 返回值：1-超出阈值，0-正常范围
uint8_t MPU6050_Compare(MPU6050_Data *data)
{
    if(data->Roll < -10.0f || data->Roll > 10.0f ||
       data->Pitch < -10.0f || data->Pitch > 10.0f) {
        return 1;  // 超出阈值
    }
    return 0;      // 正常范围
}


// 初始化
uint8_t MPU6050_Init(void)
{
    I2C_Init();
    HAL_Delay(100);

    // 检查设备
    if(Read_Byte(0x75) != 0x68) return 1;

    // 唤醒设备
    Write_Byte(0x6B, 0x00);
    HAL_Delay(100);

    return 0;
}

// 读取所有数据
void MPU6050_Read_All(MPU6050_Data *data)
{
    uint8_t buf[14];
    Read_Bytes(0x3B, buf, 14);

    // 加速度
    int16_t ax = (buf[0]<<8)|buf[1];
    int16_t ay = (buf[2]<<8)|buf[3];
    int16_t az = (buf[4]<<8)|buf[5];
    data->Ax = ax / 16384.0f;
    data->Ay = ay / 16384.0f;
    data->Az = az / 16384.0f;

    // 温度
    int16_t temp = (buf[6]<<8)|buf[7];
    data->Temperature = temp / 340.0f + 36.53f;

    // 陀螺仪
    int16_t gx = (buf[8]<<8)|buf[9];
    int16_t gy = (buf[10]<<8)|buf[11];  // FIXED: was buf[10]|buf[10]
    int16_t gz = (buf[12]<<8)|buf[13];
    data->Gx = gx / 131.0f;
    data->Gy = gy / 131.0f;
    data->Gz = gz / 131.0f;

    // 姿态角（atan2f 硬件 FPU 计算，无小角度近似误差）
    data->Roll  = atan2f(data->Ay, data->Az) * 57.29578f;
    data->Pitch = atan2f(-data->Ax, sqrtf(data->Ay * data->Ay + data->Az * data->Az)) * 57.29578f;

    // Yaw 陀螺仪积分（欧拉法，无磁力计修正，长期会漂移）
    data->Yaw += data->Gz * (IMU_SAMPLE_PERIOD_MS / 1000.0f);
}

// ---- 内联辅助 getter ----
float MPU6050_GetGz(void)   { return mpu_data.Gz; }
float MPU6050_GetRoll(void) { return mpu_data.Roll; }
float MPU6050_GetPitch(void){ return mpu_data.Pitch; }
float MPU6050_GetYaw(void)  { return mpu_data.Yaw; }

// I2C基础函数
static void Write_Byte(uint8_t reg, uint8_t data)
{
    I2C_Start();
    I2C_Send_Byte(MPU6050_ADDR);
    I2C_Wait_Ack();
    I2C_Send_Byte(reg);
    I2C_Wait_Ack();
    I2C_Send_Byte(data);
    I2C_Wait_Ack();
    I2C_Stop();
}

static uint8_t Read_Byte(uint8_t reg)
{
    uint8_t data;
    I2C_Start();
    I2C_Send_Byte(MPU6050_ADDR);
    I2C_Wait_Ack();
    I2C_Send_Byte(reg);
    I2C_Wait_Ack();
    I2C_Start();
    I2C_Send_Byte(MPU6050_ADDR | 0x01);
    I2C_Wait_Ack();
    data = I2C_Read_Byte(0);
    I2C_Stop();
    return data;
}

static void Read_Bytes(uint8_t reg, uint8_t *buf, uint8_t len)
{
    I2C_Start();
    I2C_Send_Byte(MPU6050_ADDR);
    I2C_Wait_Ack();
    I2C_Send_Byte(reg);
    I2C_Wait_Ack();
    I2C_Start();
    I2C_Send_Byte(MPU6050_ADDR | 0x01);
    I2C_Wait_Ack();
    while(len-- > 1) {
        *buf++ = I2C_Read_Byte(1);
    }
    *buf = I2C_Read_Byte(0);
    I2C_Stop();
}
