## Why

当前小车缺乏明确的工作状态管理——`main.c` 主循环中 PID 调试的 10s ON/OFF 方波、视觉追踪、电机控制全部硬编码在一起，没有统一的状态调度。小车无法自主决定 "什么时候该转、什么时候该追、什么时候该停"。加入状态机后，小车拥有明确的行为模式，从串口指令启动后即可完全自主运行，为后续更复杂的任务流程打下基础。

## What Changes

- 新增**四状态状态机**：`IDLE`（待机）→ `SPIN_SEARCH`（原地旋转寻找色块）→ `TRACK`（追踪色块）→ `STOP_MONITOR`（停车监视），状态间自动切换
- 保留并重新映射 `main.c` 中已有的 `STATE_FIND_BALL` 等宏，不相干的旧宏注释保留
- 新增 USART1 串口命令触发状态切换：`S` 启动（IDLE→SPIN_SEARCH），并预留调试命令（`HALT`=紧急回待机、`STATE`=查询当前状态）
- SPIN_SEARCH 状态通过 `SpeedDistribution(wz=70, vx=0)` 驱动机原地旋转，搭配视觉追踪寻找色块
- STOP_MONITOR 状态用色块面积（`blob_w * blob_h`）判定距离，色块丢失超时（复用 `BLOB_TIMEOUT_MS=1000`）后自动回到 SPIN_SEARCH
- 移除 `main.c` 主循环中临时的 10s ON/OFF 方波测试代码，替换为状态机调度

## Capabilities

### New Capabilities
- `state-machine-core`: 状态枚举定义、状态转移规则、主循环中的状态调度器，确保每个 tick 只执行当前状态的逻辑
- `state-serial-control`: 通过 USART1 接收串口命令控制状态切换（启动/暂停/查询），集成到现有 `llm-pid-tuner` 命令解析中
- `state-spin-search`: 原地旋转寻找目标色块的行为——固定角速度旋转、检测到有效色块后自动跳转到追踪状态
- `state-stop-monitor`: 接近目标后停车并持续监视色块——色块面积超阈值判定 "到达"、色块丢失超时后自动跳转回搜索状态

### Modified Capabilities
<!-- 均为全新能力，不影响现有 spec 级别需求 -->

## Impact

- 主要改动：`Core/Src/main.c`（状态机调度器替代方波测试代码）、`UserDrivers/Tuner/llm-pid-tuner.c`（新增 `S`/`HALT`/`STATE` 命令）
- 轻度改动：`UserDrivers/VisualTrack/visual_track.h`（暴露 `VisualTrack_BlobIsFresh` 已存在，无需修改）
- 不改变：PID 控制器、电机驱动、K230 协议解析、CSV 遥测格式
