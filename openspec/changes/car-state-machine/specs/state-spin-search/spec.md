## ADDED Requirements

### Requirement: Fixed rotation search
SPIN_SEARCH 状态 SHALL 通过调用 `SpeedDistribution(wz=SPIN_WZ, vx=0.0f)` 使小车原地旋转。旋转角速度由宏 `SPIN_WZ` 定义（默认 70.0f rpm），正值表示左转。

#### Scenario: 进入 SPIN_SEARCH 开始旋转
- **WHEN** 状态从 IDLE 切换为 SPIN_SEARCH
- **THEN** 下个主循环 tick SHALL 调用 `SpeedDistribution(SPIN_WZ, 0.0f)`

#### Scenario: 持续旋转直至检测到色块
- **WHEN** 状态为 SPIN_SEARCH
- **AND** 当前 tick 未检测到有效色块（`blob_w == 0 || blob_h == 0`）
- **THEN** SHALL 继续调用 `SpeedDistribution(SPIN_WZ, 0.0f)`

### Requirement: Blob detection triggers transition
SPIN_SEARCH 状态 SHALL 在每个 tick 检查 K230 色块数据。当 `blob_w > 0 && blob_h > 0` 时，SHALL 立即将状态切换为 TRACK。

#### Scenario: 检测到色块跳转追踪
- **WHEN** 状态为 SPIN_SEARCH
- **AND** 当前 tick 中 `blog.data[2] > 0 && blog.data[3] > 0`（宽高均 > 0）
- **THEN** 状态 SHALL 切换为 TRACK
- **AND** 下一 tick SHALL 开始执行追踪逻辑
