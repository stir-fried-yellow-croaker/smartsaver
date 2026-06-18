## ADDED Requirements

### Requirement: State enumeration
系统 SHALL 定义 4 个工作状态：`IDLE`（0，待机）、`SPIN_SEARCH`（1，原地旋转搜索）、`TRACK`（2，视觉追踪）、`STOP_MONITOR`（3，停车监视）。状态值 SHALL 通过 `#define` 宏定义，保留并重映射已有宏 `STATE_FIND_BALL`、`STATE_APPROACH_BALL`、`STATE_GRABE_BALL`。

#### Scenario: 已有宏重新映射
- **WHEN** 编译工程
- **THEN** `STATE_FIND_BALL` SHALL 等于 1（语义为 SPIN_SEARCH）
- **AND** `STATE_APPROACH_BALL` SHALL 等于 2（语义为 TRACK）
- **AND** `STATE_GRABE_BALL` SHALL 等于 3（语义为 STOP_MONITOR）
- **AND** `STATE_IDLE` SHALL 等于 0

### Requirement: State transition rules
状态机 SHALL 按以下规则自动切换：
- IDLE → SPIN_SEARCH：收到串口 `S` 命令
- SPIN_SEARCH → TRACK：检测到有效色块（`blob_w > 0 && blob_h > 0`）
- TRACK → STOP_MONITOR：色块面积超过阈值（`blob_w * blob_h >= STOP_AREA_THRESHOLD`）
- STOP_MONITOR → SPIN_SEARCH：色块丢失超时（`VisualTrack_BlobIsFresh() == 0`）
- 任意状态 → IDLE：收到串口 `HALT` 命令

#### Scenario: 正常完整工作流
- **WHEN** 系统处于 IDLE 状态
- **AND** 收到串口 `S` 命令
- **THEN** 状态变为 SPIN_SEARCH，小车开始旋转
- **AND** 检测到有效色块后自动进入 TRACK
- **AND** 色块面积足够大后自动进入 STOP_MONITOR

#### Scenario: 色块丢失后重新搜索
- **WHEN** 系统处于 STOP_MONITOR 状态
- **AND** 色块丢失超过 `BLOB_TIMEOUT_MS`
- **THEN** 状态 SHALL 自动切换为 SPIN_SEARCH

#### Scenario: 紧急停车
- **WHEN** 系统处于任意非 IDLE 状态
- **AND** 收到串口 `HALT` 命令
- **THEN** 状态 SHALL 立即变为 IDLE
- **AND** 所有电机 SHALL 停止

### Requirement: State dispatcher in main loop
主循环 SHALL 根据当前状态执行对应行为：IDLE 时无动作，SPIN_SEARCH 时固定角速度旋转，TRACK 时调用 `VisualTrack_Update()`，STOP_MONITOR 时停止电机并监视色块。状态切换判断 SHALL 在动作执行之后进行。

#### Scenario: 每个 tick 只执行当前状态的动作
- **WHEN** 状态为 TRACK
- **THEN** SHALL 调用 `VisualTrack_Update()`
- **AND** SHALL NOT 执行 SPIN_SEARCH 的固定旋转

#### Scenario: 上电默认为 IDLE
- **WHEN** 系统上电初始化完成
- **THEN** 状态 SHALL 为 IDLE（state == 0）
- **AND** 所有电机 SHALL 处于停止状态
