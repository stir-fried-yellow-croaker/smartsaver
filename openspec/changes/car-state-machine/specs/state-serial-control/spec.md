## ADDED Requirements

### Requirement: Start command
系统 SHALL 在 IDLE 状态下响应串口 `S` 命令，将状态切换为 SPIN_SEARCH 并开始自主工作流。`S` 命令 SHALL 与现有 `START` 命令不冲突（`S` 精确匹配单字符，`START` 以 `S` 开头但长度不同）。

#### Scenario: IDLE 下收到 S 启动
- **WHEN** 当前状态为 IDLE
- **AND** 通过 USART1 收到命令 `S`
- **THEN** 状态 SHALL 切换为 SPIN_SEARCH

#### Scenario: 非 IDLE 下收到 S 无效
- **WHEN** 当前状态不是 IDLE（已在工作流中）
- **AND** 通过 USART1 收到命令 `S`
- **THEN** 状态 SHALL 保持不变
- **AND** SHALL 回复提示 "Already running"

### Requirement: Halt command
系统 SHALL 在任何状态下响应 `HALT` 命令，立即回到 IDLE 状态并停止所有电机。

#### Scenario: 工作中紧急停车
- **WHEN** 当前状态为 SPIN_SEARCH、TRACK 或 STOP_MONITOR
- **AND** 通过 USART1 收到命令 `HALT`
- **THEN** 状态 SHALL 切换为 IDLE
- **AND** 所有电机的 `speed_set` SHALL 设为 0

### Requirement: State query command
系统 SHALL 响应 `STATE` 命令，通过 USART1 返回当前状态名称、状态值、以及关键上下文信息（色块有效性、面积等）。

#### Scenario: 查询当前状态
- **WHEN** 通过 USART1 收到命令 `STATE`
- **THEN** SHALL 返回格式为 `# State: <NAME> (val=<N>) Blob: valid=<0|1> area=<N>` 的状态信息
