## ADDED Requirements

### Requirement: Enter remote mode
系统 SHALL 在任何状态下响应串口 `r` 命令，进入 REMOTE 状态（state=6），并将前进速度 `remote_vx` 和角速度 `remote_wz` 归零。REMOTE 状态 SHALL 通过 `SpeedDistribution(remote_wz, remote_vx)` 控制电机。

#### Scenario: 任意状态进入遥控
- **WHEN** 通过 USART1 收到命令 `r`
- **THEN** 状态 SHALL 切换为 REMOTE（6）
- **AND** `remote_vx` SHALL 设为 0
- **AND** `remote_wz` SHALL 设为 0
- **AND** 回复确认信息

### Requirement: WASD velocity control
REMOTE 状态下系统 SHALL 响应单字符 `w`/`a`/`s`/`d` 命令，以 ±100 rpm 阶梯调节速度。非 REMOTE 状态下这些命令 SHALL 被忽略（无操作、无回复）。

#### Scenario: w 键前进加速
- **WHEN** 状态为 REMOTE
- **AND** 收到命令 `w`
- **THEN** `remote_vx` SHALL 增加 100，上限 100
- **AND** 回复当前 VX 和 WZ 值

#### Scenario: s 键后退减速
- **WHEN** 状态为 REMOTE
- **AND** 收到命令 `s`
- **THEN** `remote_vx` SHALL 减少 100，下限 -100
- **AND** 回复当前 VX 和 WZ 值

#### Scenario: w/s 交替切换方向
- **WHEN** 状态为 REMOTE
- **AND** `remote_vx` 当前为 0
- **AND** 依次收到 `w` → `w` → `s` → `s` → `s`
- **THEN** `remote_vx` SHALL 依次为 100 → 100（到顶） → 0 → -100 → -100（到底）

#### Scenario: a 键逆时针旋转
- **WHEN** 状态为 REMOTE
- **AND** 收到命令 `a`
- **THEN** `remote_wz` SHALL 增加 100，上限 100（正值=逆时针）
- **AND** 回复当前 VX 和 WZ 值

#### Scenario: d 键顺时针旋转
- **WHEN** 状态为 REMOTE
- **AND** 收到命令 `d`
- **THEN** `remote_wz` SHALL 减少 100，下限 -100（负值=顺时针）
- **AND** 回复当前 VX 和 WZ 值

### Requirement: REMOTE state persistence
REMOTE 状态 SHALL 无自动状态转移——仅 `HALT` 命令可退出回 IDLE。速度值在 REMOTE 状态内持续保持，不受主循环其他逻辑影响。

#### Scenario: HALT 退出遥控
- **WHEN** 状态为 REMOTE
- **AND** 收到命令 `HALT`
- **THEN** 状态 SHALL 切换为 IDLE
- **AND** 所有电机的 `speed_set` SHALL 设为 0

#### Scenario: STATE 命令显示遥控信息
- **WHEN** 状态为 REMOTE
- **AND** 收到命令 `STATE`
- **THEN** SHALL 返回当前状态名 "REMOTE" 以及 VX 和 WZ 值
