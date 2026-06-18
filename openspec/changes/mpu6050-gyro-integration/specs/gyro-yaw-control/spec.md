## ADDED Requirements

### Requirement: Gyro yaw rate PID
系统 SHALL 使用独立的 POSITION 式 PID 控制器（`gyro_pid`）以陀螺仪 Z 轴角速度（Gz，单位 °/s）为反馈，闭环控制小车实际 yaw rate。

#### Scenario: PID 初始化
- **WHEN** 主程序调用 gyro PID 初始化
- **THEN** SHALL 创建 POSITION 模式 PID，默认参数 kp=2.0, ki=0.5, kd=0.0
- **AND** max_out SHALL 设为 150（rpm）
- **AND** max_iout SHALL 设为 100

#### Scenario: 计算角速度修正
- **WHEN** 调用 `GyroYaw_Update(target_wz)`
- **THEN** SHALL 以 `target_wz` 为 setpoint、`mpu_data.Gz` 为 feedback 运行 PID_Calc
- **AND** 返回 PID 输出（修正后的 wz，单位 rpm）

### Requirement: SPIN_SEARCH closed-loop rotation
SPIN_SEARCH 状态 SHALL 使用 `GyroYaw_Update(SPIN_WZ)` 替代当前的 `SpeedDistribution(SPIN_WZ, 0.0f)`，实现闭环角速度控制。

#### Scenario: 闭环旋转
- **WHEN** 状态为 SPIN_SEARCH
- **THEN** SHALL 调用 `wz_corrected = GyroYaw_Update(SPIN_WZ)`
- **AND** SHALL 调用 `SpeedDistribution(wz_corrected, 0.0f)`
- **AND** 实际 Gz SHALL 在稳定后接近 SPIN_WZ（±10°/s 误差范围内）

#### Scenario: 负载变化时自动补偿
- **WHEN** SPIN_SEARCH 状态下地面摩擦力突然增大（如从小瓷砖到地毯）
- **AND** Gz 因负载增大而下降
- **THEN** gyro PID 的 I 项 SHALL 累积增大 wz_corrected
- **AND** 实际 Gz SHALL 恢复到 SPIN_WZ 附近

### Requirement: REMOTE closed-loop yaw
REMOTE 状态下 WASD 设定的 `remote_wz` SHALL 作为目标 yaw rate，通过 `GyroYaw_Update(remote_wz)` 闭环执行，替代当前的开环 `SpeedDistribution(remote_wz, remote_vx)`。

#### Scenario: WASD 角速度闭环
- **WHEN** 状态为 REMOTE
- **AND** `remote_wz` 被 WASD 设为 100
- **THEN** SHALL 调用 `wz_corrected = GyroYaw_Update(remote_wz)`
- **AND** SHALL 调用 `SpeedDistribution(wz_corrected, remote_vx)`
- **AND** 实际 Gz SHALL 接近 100°/s

#### Scenario: wz=0 时静止
- **WHEN** 状态为 REMOTE
- **AND** `remote_wz` = 0 且 `remote_vx` = 0
- **THEN** 实际 Gz SHALL 接近 0（PID 抑制零偏漂移）

### Requirement: Gz filtering
陀螺仪 Z 轴数据 SHALL 经过 3 样本移动平均滤波后用于 PID 反馈，以降低电机振动引入的高频噪声。

#### Scenario: 噪声抑制
- **WHEN** 电机运行中产生高频振动
- **THEN** PID 反馈使用的 `gz_filtered` SHALL 比原始 Gz 的峰峰值波动减少 50% 以上
