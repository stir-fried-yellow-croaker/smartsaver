/**
 * ============================================================================
 * gyro_control.h - MPU6050 陀螺仪 yaw rate 闭环 PID 控制模块
 * ============================================================================
 *
 * 功能：
 *   - 独立 POSITION 式 PID 以 Gz (°/s) 为反馈，闭环控制实际 yaw rate
 *   - 替代 SPIN_SEARCH 和 REMOTE 状态的开环角速度设定
 *   - 内置 3 样本移动平均滤波降噪
 *
 * 控制回路：
 *   target_wz → gyro_pid → wz_corrected → SpeedDistribution(wz_corrected, vx)
 *                    ↑
 *              mpu_data.Gz (MPU6050 反馈)
 *
 * ============================================================================
 */

#ifndef __GYRO_CONTROL_H__
#define __GYRO_CONTROL_H__

#include "pid.h"
#include "mpu6050.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 陀螺仪 yaw rate PID（POSITION 模式，set=目标°/s，now=Gz） */
extern PID gyro_pid;

/**
 * @brief  初始化陀螺仪 yaw rate PID
 * @note   在 main() 初始化阶段调用一次，MPU6050_Init() 之后
 */
void GyroYaw_Init(void);

/**
 * @brief  执行一次 yaw rate PID 计算
 * @param  target_wz  目标角速度 (°/s)，正值=左转
 * @retval PID 修正后的角速度 wz (rpm)，直接传给 SpeedDistribution
 */
float GyroYaw_Update(float target_wz);

#ifdef __cplusplus
}
#endif

#endif /* __GYRO_CONTROL_H__ */
