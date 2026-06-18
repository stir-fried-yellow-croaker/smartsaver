## ADDED Requirements

### Requirement: Tilt detection
系统 SHALL 在每个主循环 tick 检查 MPU6050 倾角数据。当 `|Roll| > 45°` 或 `|Pitch| > 45°` 连续超过 3 个采样（约 60ms），SHALL 判定为倾覆危险。

#### Scenario: 正常运行时无触发
- **WHEN** 小车在平面上正常运行
- **AND** Roll 和 Pitch 均在 ±45° 范围内
- **THEN** SHALL NOT 触发倾覆保护

#### Scenario: 连续检测防止误触发
- **WHEN** 单次采样中 Roll 瞬时超过 45°（噪声/振动导致）
- **AND** 后续连续 2 个采样 Roll 回到 45° 以内
- **THEN** SHALL NOT 触发倾覆保护

#### Scenario: 持续倾斜触发保护
- **WHEN** 连续 3 个采样中 Roll > 45° 或 Pitch > 45°
- **THEN** SHALL 判定为倾覆危险

### Requirement: Emergency stop on tilt
检测到倾覆危险时，系统 SHALL 立即：将状态设为 IDLE、将所有电机的 `speed_set` 设为 0、通过 USART1 发送报警信息。

#### Scenario: 倾斜触发紧急停车
- **WHEN** 倾覆检测连续确认 3 次
- **AND** 当前状态为 SPIN_SEARCH、TRACK、STOP_MONITOR 或 REMOTE
- **THEN** 状态 SHALL 切换为 IDLE
- **AND** MotorA/B/C/D 的 `speed_set` SHALL 设为 0
- **AND** SHALL 发送 `# TILT ALERT: Roll=%.1f Pitch=%.1f — Emergency STOP` 警告信息

### Requirement: IDLE state exclusion
IDLE 状态下 SHALL NOT 进行倾覆检测——PID 调参方波产生的大幅度加减速会通过加速度计耦合到姿态计算中，导致虚假倾角读数。

#### Scenario: IDLE 下不触发
- **WHEN** 状态为 IDLE
- **AND** Roll 或 Pitch 超过 45°（虚假读数）
- **THEN** SHALL NOT 触发倾覆保护
