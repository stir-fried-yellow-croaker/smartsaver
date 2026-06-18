/**
 * ============================================================================
 * gyro_control.c - 陀螺仪 yaw rate 闭环 PID 控制
 * ============================================================================
 */

#include "gyro_control.h"

/* ---- 陀螺仪 yaw rate PID ---- */
PID gyro_pid;

/* ---- Gz 3 样本移动平均滤波 ---- */
static float gz_history[3] = {0};
static uint8_t gz_history_idx = 0;
static uint8_t gz_history_full = 0;

void GyroYaw_Init(void)
{
    PID_Init(&gyro_pid, POSITION, 150.0f, 100.0f, 2.0f, 0.5f, 0.0f);
}

float GyroYaw_Update(float target_wz)
{
    /* ---- 1. 读取原始 Gz ---- */
    float gz_raw = MPU6050_GetGz();

    /* ---- 2. 3 样本移动平均滤波 ---- */
    gz_history[gz_history_idx] = gz_raw;
    gz_history_idx = (gz_history_idx + 1) % 3;
    if (gz_history_idx == 0) gz_history_full = 1;

    float gz_filtered;
    if (gz_history_full) {
        gz_filtered = (gz_history[0] + gz_history[1] + gz_history[2]) / 3.0f;
    } else {
        /* 尚未攒够 3 样本：用已有样本平均 */
        uint8_t n = gz_history_idx;
        if (n == 0) n = 1;
        float sum = 0;
        for (uint8_t i = 0; i < n; i++) sum += gz_history[i];
        gz_filtered = sum / (float)n;
    }

    /* ---- 3. 运行 PID ---- */
    float wz_corrected = PID_Calc(&gyro_pid, gz_filtered, target_wz);

    return wz_corrected;
}
