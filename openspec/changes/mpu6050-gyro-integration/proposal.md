## Why

当前所有旋转控制（SPIN_SEARCH 的 `SpeedDistribution(SPIN_WZ, 0)`、REMOTE 的 WASD 角速度）都是**开环**设定——指定目标转速，但没有反馈验证实际是否转到位。地面摩擦力变化、电池电压下降、电机负载不均都会导致实际转速偏离设定值。MPU6050 六轴传感器已硬件就绪，提供真实的角速度（Z 轴 yaw rate）和倾角（Roll/Pitch），使闭环旋转控制和倾覆保护成为可能。

## What Changes

- **修复 MPU6050 驱动 bug**：GYRO_Y 寄存器字节错位（`buf[10]|buf[10]` → `buf[10]|buf[11]`）、移除 FreeRTOS 依赖（`StartMpuTask`/`osDelay`/`cmsis_os.h`）、改写为裸机主循环调用
- **修复 I2C 软件驱动**：`delay_us()` 的 SysTick 回绕边界问题改用定时器延时或优化实现
- **新增陀螺仪数据获取模块**：在主循环中以固定频率（~100Hz）读取 MPU6050，提供 `gyro_z`（°/s）、`roll`/`pitch`（°）供各状态使用
- **SPIN_SEARCH 闭环旋转**：用 `gyro_z` 做反馈，通过 PID 控制实际 yaw rate 追踪 `SPIN_WZ`，替代当前开环 `SpeedDistribution`
- **REMOTE 闭环角速度**：WASD 设定的 `remote_wz` 作为目标 yaw rate，陀螺仪 PID 闭环执行
- **倾覆检测与自动停车**：任意非 IDLE 状态下，Roll 或 Pitch 超过阈值（默认 ±45°）触发紧急停车→IDLE
- **新增串口 `GYRO` 调试命令**：实时输出陀螺仪数据（Gx/Gy/Gz、Roll/Pitch/Temp）用于验证

## Capabilities

### New Capabilities
- `gyro-driver-fix`: 修复并集成 MPU6050 + I2C 软件驱动到裸机架构——去 FreeRTOS、修寄存器错位、SysTick 回绕处理
- `gyro-yaw-control`: 基于陀螺仪 Z 轴反馈的闭环 yaw rate PID 控制，替代 SPIN_SEARCH 和 REMOTE 的开环角速度
- `gyro-tilt-safety`: 倾角超阈值自动紧急停车——在任意自主/遥控状态下保护小车不翻车

### Modified Capabilities
<!-- 均为全新能力，不影响现有 spec -->

## Impact

- 新增/修改：`UserDrivers/I2C/I2C.{c,h}`（修复 delay_us）、`UserDrivers/MPU6050/mpu6050.{c,h}`（去 RTOS + 修 bug）
- 可能新增：`UserDrivers/GyroControl/gyro_control.{c,h}`（闭环 yaw PID 模块）
- 集成点：`Core/Src/main.c`（初始化 MPU6050、主循环中调用 gyro 更新 + 倾覆检测）
- 受影响状态：`STATE_SPIN_SEARCH`（开环→闭环）、`STATE_REMOTE`（开环→闭环）、所有非 IDLE 状态（新增倾覆检测）
- 不改变：电机驱动层、PID 核心算法、K230 视觉协议、CSV 遥测格式
