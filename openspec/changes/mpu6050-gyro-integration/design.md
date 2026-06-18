## Context

`UserDrivers/I2C/` 和 `UserDrivers/MPU6050/` 已有第三方驱动代码，但存在以下问题：
- **FreeRTOS 依赖**：`mpu6050.c` 的 `StartMpuTask()` 使用 `osDelay`/`cmsis_os.h`，而 smartsaver 是裸机架构（TIM7 ISR + 主循环）
- **GYRO_Y 寄存器 bug**：`mpu6050.c:116` 读取 `buf[10]|buf[10]`（应为 `buf[10]|buf[11]`），导致 Y 轴陀螺仪数据错误
- **I2C 延时脆弱**：`delay_us()` 基于 SysTick->VAL 递减计数器，在计数器回绕时有潜在错误
- **姿态计算粗糙**：Roll 使用 `Ay/Az * 57.3` 近似 arctan（小角度近似，大倾角时误差大），Pitch 用 `-Ax * 57.3` 忽略重力分量耦合

**架构约束**：smartsaver 的主循环频率约 50Hz（`HAL_Delay(20)`），TIM7 ISR 每 10ms 执行编码器+PID+PWM。所有非 ISR 安全的操作（I2C、UART TX）必须在主循环中执行。

## Goals / Non-Goals

**Goals:**
- 修复 I2C 和 MPU6050 驱动的已知 bug，适配裸机架构
- 在主循环中以固定频率读取 MPU6050，提供角度速率（Gz）和倾角（Roll/Pitch）
- SPIN_SEARCH 使用 Gz 反馈做闭环 yaw rate 控制
- REMOTE 模式的 WZ 设定使用 Gz 闭环执行
- 任意非 IDLE 状态下倾角超限自动紧急停车
- 提供 `GYRO` 串口调试命令查看实时数据

**Non-Goals:**
- 不做全姿态融合（AHRS/Madgwick/Kalman）——仅用 Gz 做 yaw rate，Roll/Pitch 做倾覆检测
- 不做位置/位移估计（加速度计双重积分漂移太大）
- 不替代视觉追踪——陀螺仪是辅助/补充角色
- 不改变现有 PID 核心算法

## Decisions

### D1: I2C delay_us 修复方案

**选择:** 保留软件 I2C 架构，修复 `delay_us()` 的回绕问题——保存上一次 SysTick->VAL，检测递减→重载跳变。

**理由:** STM32F407 有硬件 I2C（`I2C1/I2C2/I2C3`），但软件 I2C 的优势是：
- 不占用 DMA/中断资源
- GPIO 映射灵活（当前 PB12/PB14 可能是预留引脚）
- 代码已在手，改动最小

**备选:** 切换到 HAL I2C 硬件驱动——需要修改 CubeMX 配置、重新生成 `MX_I2C_Init()`，且 HAL I2C 有自己的一套状态机复杂度。暂不采用。

**delay_us 具体修复:** 改用 `DWT->CYCCNT`（Cortex-M4 的 cycle counter）替代 SysTick->VAL：
```c
void delay_us(uint16_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - start) < ticks);
}
```
`DWT->CYCCNT` 是 32 位自由递增计数器，无回绕问题（约 25 秒才溢出 @168MHz，对微秒延时完全安全）。需在 `I2C_Init()` 中使能：`CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;`

### D2: MPU6050 读取频率和主循环集成

**选择:** 主循环中每 tick（~50Hz）读取一次 MPU6050。不放在 TIM7 ISR 中——I2C 软件驱动含 busy-wait 延时，会阻塞 10ms 实时闭环。

**理由:** 
- 50Hz 对 yaw rate 控制足够（电机响应带宽 ~5-10Hz）
- 倾覆检测需要 ~10ms 级延迟（20ms OK）
- 主循环 `HAL_Delay(20)` 确定频率，MPU6050 读取在其间执行

**实现:** 主循环中新增：
```c
/* ---- 0. 读取 IMU 数据（所有状态，最先执行） ---- */
MPU6050_Read_All(&mpu_data);
```
放在 Pto_Loop() 之前，确保后续的状态机调度和转移判断可以立即使用最新的陀螺仪数据。

### D3: Yaw rate PID 架构

**选择:** 新增独立的 `gyro_pid`（位置式 POSITION PID，set=目标 °/s，now=Gz），与视觉追踪的 `g_vtrack.pid` 和电机速度环 PID 分离。

**理由:**
- Yaw rate PID 控制的是**角速度**（°/s），视觉 PID 控制的是**像素位置**（px），量纲完全不同，PID 参数不通用
- 独立 PID 可单独调参（后续可加 `TUNE Y` 命令）
- 不影响视觉追踪的现有 PID 行为

**控制回路:**
```
目标 wz (SPIN_WZ=70 或 remote_wz)
    ↓
gyro_pid → 输出 wz_corrected
    ↓
SpeedDistribution(wz_corrected, vx)
    ↓
MotorX.speed_set → 内环速度 PID → PWM → 电机
    ↑
MPU6050.Gz (实际角速度反馈)
```

**PID 参数初始值:** `kp=2.0, ki=0.5, kd=0.0, max_out=150, max_iout=100`（保守值，待实车标定）

### D4: 倾覆检测阈值与响应

**选择:** `|Roll| > 45°` 或 `|Pitch| > 45°` 持续超过 3 个连续采样（约 60ms）→ 触发紧急停车。使用连续确认避免单次读数的噪声误触发。

**理由:**
- 45° 作为翻车临界有足够安全余量
- 3 采样连续确认过滤加速度冲击噪声（碰撞、急刹导致短暂加速度尖峰→姿态计算短暂偏差）
- 紧急停车 = `state = STATE_IDLE` + 所有 `MotorX.speed_set = 0`（复用 HALT 逻辑）

**不适用场景:** IDLE 状态下不检测（PID 调参方波会产生大幅度加减速，加速度耦合到 Roll/Pitch 计算中产生虚假倾角）。

### D5: 姿态计算——保持简单

**选择:** 保留当前的加速度计近似算法（Roll ≈ Ay/Az * 57.3, Pitch ≈ -Ax * 57.3），不引入互补滤波或四元数。

**理由:**
- 当前需求仅需要 **趋势检测**（是否快翻了），不需要亚度精度
- Gz（yaw rate）直接来自陀螺仪原始数据，不依赖姿态解算——这是闭环控制的核心信号
- 互补滤波需要更多 CPU 周期和参数标定

**改进:** 增加零值保护（Az=0 时除零已处理）、对 Gz 增加简单的 3 样本移动平均滤波以减少高频噪声。

### D6: 代码模块组织

**选择:**
```
UserDrivers/
  I2C/          → 修复 delay_us，其余不变
  MPU6050/      → 去 FreeRTOS，保留 Init/Read_All/Compare/Print_Data
                  新增 MPU6050_GetGz()、MPU6050_GetRoll()、MPU6050_GetPitch()
  PID/          → 不变（复用现有 PID 结构体）
  VisualTrack/  → 不变
  Motor/        → 不变
  GyroControl/  → 新增：gyro_yaw_pid（PID 结构体）+ GyroYaw_Init/Update
Core/Src/
  main.c        → 新增 MPU6050 初始化、主循环 IMU 读取、gyro PID 调用、倾覆检测
```

## Risks / Trade-offs

- **[Risk] 软件 I2C 占用 CPU]** → I2C 传输 14 字节约需 ~2ms（@100KHz），在主循环 20ms 周期中占 10%，可接受。如果未来 CPU 负载增大，可迁移到硬件 I2C（DMA 模式释放 CPU）。
- **[Risk] 陀螺仪零偏]** → MPU6050 上电后 Gz 有 ~0.5-2°/s 的零偏。SPIN_SEARCH 模式下 70°/s 的设定值远大于零偏，影响可忽略。REMOTE 模式下 wz=0 时小车可能缓慢漂转——可后续加启动时自动校零（取前 100 样本平均）。
- **[Risk] 振动耦合]** → 电机高频振动通过车架传到 MPU6050→Gz 噪声增大→PID D 项放大噪声。初始方案 kd=0 用 PI 控制，验证无问题后再加 D。
- **[Trade-off] 姿态计算精度 vs 复杂度]** → 当前近似算法在 Roll>30° 时误差显著增大。倾覆检测阈值 45° 处于算法衰减区但仍在趋势范围内（能检测到"正在翻"）——够用，不做过度工程。
- **[Risk] DWT->CYCCNT 未使能]** → 如果调试器未连接或芯片配置禁用了 DWT，`delay_us` 会死循环。在 `I2C_Init()` 中显式使能，失败时 fallback 到 SysTick 方式。

## Open Questions

- **Yaw PID 参数标定**: kp=2.0, ki=0.5 是保守值，需实车测试确定。可后续通过 `TUNE Y` 命令连接 llm-pid-tuner 自动调参。
- **Gz 符号方向**: MPU6050 的 Z 轴正方向（右手定则）是否与小车左转的物理方向一致？需实车验证——如果不一致，在 `SpeedDistribution` 调用处取反即可。
- **SPIN_SEARCH 是否需要重新设计**: 当前 SPIN_SEARCH 下用固定 wz 旋转，加入 gyro PID 后实际转速更稳定，但色块检测行为不变。是否要在 SPIN_SEARCH 中根据陀螺仪角度做"扇形扫描"（周期性反转方向）而非单向旋转？先不做，后续迭代。
- **I2C 硬件迁移时机**: 如果将来需要更高 IMU 读取频率（>200Hz 做姿态融合），软件 I2C 会成为瓶颈。当前 50Hz 足够。
