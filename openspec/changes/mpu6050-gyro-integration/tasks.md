## 1. I2C driver fix (UserDrivers/I2C/I2C.c)

- [x] 1.1 `delay_us()` 改用 DWT->CYCCNT cycle counter 替代 SysTick->VAL，消除回绕 bug
- [x] 1.2 在 `I2C_Init()` 中使能 DWT cycle counter（`CoreDebug->DEMCR` + `DWT->CTRL`）
- [x] 1.3 确认 I2C GPIO 引脚（PB14=SCL, PB12=SDA）与 CubeMX 配置无冲突

## 2. MPU6050 driver fix & bare-metal adaptation (UserDrivers/MPU6050/)

- [x] 2.1 修复 GYRO_Y 寄存器读取 bug：`buf[10]|buf[10]` → `buf[10]|buf[11]`（mpu6050.c:116）
- [x] 2.2 移除 FreeRTOS 依赖：删除 `#include "cmsis_os.h"`、`StartMpuTask()`、`osDelay` 调用
- [x] 2.3 删除 LED 闪烁/串口打印相关代码（PC13 LED、`MPU6050_Print_Data` 中的 `&huart1`）
- [x] 2.4 保留并优化 `MPU6050_Init()`：去掉 `HAL_Delay(100)` 中的阻塞等待或改用更短的延时
- [x] 2.5 保留 `MPU6050_Read_All()`，新增 `MPU6050_GetGz()`、`MPU6050_GetRoll()`、`MPU6050_GetPitch()` 内联辅助函数
- [x] 2.6 保留 `MPU6050_Compare()`（倾角阈值检测），删除 `MPU6050_Print_Data()`（改为在 llm-pid-tuner 中统一处理）
- [x] 2.7 确认 `mpu6050.h` 中声明与 `.c` 实现一致，移除 FreeRTOS 相关声明

## 3. Gyro control module (UserDrivers/GyroControl/)

- [x] 3.1 新建 `gyro_control.h`：声明 `GyroYaw_Init()`、`GyroYaw_Update(target_wz)`、`gyro_pid` extern
- [x] 3.2 新建 `gyro_control.c`：初始化 POSITION 模式 PID（kp=2.0, ki=0.5, kd=0.0, max_out=150, max_iout=100）
- [x] 3.3 实现 `GyroYaw_Update(float target_wz)`：以 target_wz 为 setpoint、mpu_data.Gz 为 feedback 调用 `PID_Calc()`
- [x] 3.4 实现 Gz 3 样本移动平均滤波（`static float gz_history[3]`，降低电机振动噪声）
- [x] 3.5 `GyroYaw_Init()` 中调用 `PID_Init(&gyro_pid, POSITION, 150, 100, 2.0, 0.5, 0.0)`

## 4. Main loop integration (Core/Src/main.c)

- [x] 4.1 新增 `#include "mpu6050.h"` 和 `#include "gyro_control.h"`
- [x] 4.2 在 `main()` 初始化阶段（`VisualTrack_Init()` 之后）调用 `MPU6050_Init()` 和 `GyroYaw_Init()`
- [x] 4.3 主循环最前面新增 `MPU6050_Read_All(&mpu_data)`（IMU 数据刷新，Pto_Loop() 之前）
- [x] 4.4 SPIN_SEARCH 调度器改为：`wz_corrected = GyroYaw_Update(SPIN_WZ); SpeedDistribution(wz_corrected, 0.0f)`
- [x] 4.5 REMOTE 调度器改为：`wz_corrected = GyroYaw_Update(remote_wz); SpeedDistribution(wz_corrected, remote_vx)`
- [x] 4.6 实现倾覆检测逻辑（3 连续采样确认，非 IDLE 状态下），触发时调用 `HALT` 等效停车 + 串口报警
- [x] 4.7 新增 `mpu_data` 全局变量（或确认其已在 mpu6050.c 中定义并 extern 到 main.c）

## 5. Serial command (UserDrivers/Tuner/llm-pid-tuner.c)

- [x] 5.1 新增 `GYRO` 命令：输出 Gx/Gy/Gz、Roll/Pitch、Temperature 到 USART1
- [x] 5.2 在 `STATE` 命令输出中追加陀螺仪 Gz 信息（当非 REMOTE 状态时）
- [x] 5.3 新增 `extern MPU6050_Data mpu_data` 声明（或包含 mpu6050.h）

## 6. Integration validation

- [ ] 6.1 上电后检查 I2C 初始化是否成功（`MPU6050_Init()` 返回 0）
- [ ] 6.2 串口发 `GYRO`，确认返回合理的陀螺仪和姿态数据
- [ ] 6.3 手动旋转小车 Z 轴，确认 Gz 变化方向和大小正确
- [ ] 6.4 进入 SPIN_SEARCH，确认小车旋转且 Gz 稳定在 SPIN_WZ（70°/s）附近
- [ ] 6.5 进入 REMOTE，用 WASD 设 wz=100，确认 Gz 追踪 100°/s
- [ ] 6.6 进入 REMOTE，设 wz=0，确认小车静止（无零偏漂移）
- [ ] 6.7 手动倾斜小车超过 45°（非 IDLE 状态），确认触发倾覆保护紧急停车
- [ ] 6.8 IDLE 状态下倾斜小车超 45°，确认不触发倾覆保护
- [ ] 6.9 Build 工程，确认无编译错误和警告
