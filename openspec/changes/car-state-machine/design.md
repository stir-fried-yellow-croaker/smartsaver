## Context

SmartSaver 当前的主循环是一个混合体：10s ON/OFF 方波 PID 调试代码、被注释的 `VisualTrack_Update()`、以及 tuner 串口处理全部堆在 `while(1)` 里。`main.c` 中已定义了 `STATE_FIND_BALL` 等宏和一个 `state` 变量，但从未使用。用户希望让小车拥有明确的自主工作流：待机 → 收到指令 → 自转找色块 → 追踪 → 接近后停车监视。

**约束：**
- 状态机在主循环 `while(1)` 中运行（~50Hz），不在 ISR 中
- K230 色块数据通过 `Pto_Loop()` 更新 `blog` 结构体
- 视觉追踪已封装为 `VisualTrack_Update()` + `SpeedDistribution()`
- 串口命令解析在 `Tuner_ProcessCommand()` 中（TIM7 ISR 或主循环均可调用）
- SPI 电机驱动端口（MotorB/C/D 的 PWM 在 ISR 中被注释，实现时需启用）

## Goals / Non-Goals

**Goals:**
- 定义 4 个清晰的状态，小车在各状态间自动切换
- IDLE 下保留原 10s ON/OFF 方波供 PID 调参，等待串口 `S` 命令启动状态机
- SPIN_SEARCH 下原地旋转，检测到色块自动跳转 TRACK
- TRACK 下复用现有 `VisualTrack_Update()` 追踪
- STOP_MONITOR 下停车，色块面积超阈值时保持监视，色块丢失超时后回到搜索
- 保留并重新映射现有 `STATE_FIND_BALL` 等宏
- 提供 `HALT` 紧急停车和 `STATE` 状态查询命令

**Non-Goals:**
- 不做多色块优先级选择
- 不引入路径规划或避障
- 不改变 PID 控制器或电机驱动层
- 不做基于时间的自转超时（先让它一直转，后续再迭代）
- 不处理抓取动作（机械臂等）

## Decisions

### D1: 状态机放在 main.c 的主循环中，不在 ISR

**选择:** 在 `while(1)` 中执行状态调度和动作，TIM7 ISR 只做编码器→速度→PID→PWM 的硬实时闭环。

**理由:** 状态切换涉及串口命令处理、色块数据读取、`VisualTrack_Update()` 调用，这些都是非 ISR 安全的操作。TIM7 ISR 保持精简（编码器+PID+PWM），状态机逻辑放在主循环中，两者通过 `MotorX.speed_set` 解耦。

### D2: 状态宏重映射

**选择:** 保留现有宏数值，重新赋语义：

| 旧名称 | 值 | 新语义 |
|---|---|---|
| `STATE_FIND_BALL` | 1 | `SPIN_SEARCH` — 原地旋转寻找 |
| `STATE_APPROACH_BALL` | 2 | `TRACK` — 追踪接近 |
| `STATE_GRABE_BALL` | 3 | `STOP_MONITOR` — 停车监视 |
| `STATE_FIND_SAFE_ZONE` | 4 | 注释保留（暂不使用） |
| `STATE_APPROACH_SAFE_ZONE` | 5 | 注释保留（暂不使用） |

新增 `STATE_IDLE = 0`。

**理由:** 旧宏是之前设计思路的遗留，用户要求保留而非删除，便于追溯。重新映射比全部重命名更安全——万一有未发现的引用处，编译阶段就能发现。

### D3: SPIN_SEARCH 使用固定 wz 而非视觉追踪 PID

**选择:** 直接调用 `SpeedDistribution(wz=70.0f, vx=0.0f)` 产生原地旋转，不经过 `VisualTrack_Update()` 的外环 PID。

**理由:** 搜索阶段不需要 PID 闭环——目标还没找到，误差无意义。固定角速度旋转 + K230 持续检测色块，检测到有效色块后立即切换 TRACK 状态启用 PID 追踪。70 rpm 为暂定值，通过 `#define SPIN_WZ 70.0f` 宏定义便于后续调参。

### D4: STOP_MONITOR 面积阈值

**选择:** 用 `blob_w * blob_h >= STOP_AREA_THRESHOLD` 判定 "到达"。默认阈值暂定 5000（约 80×60 像素，色块占据画面 ~6%），通过宏定义便于标定。

**理由:** 当前无距离传感器，画面中色块面积是唯一可用的距离代理指标。面积阈值依赖实际场景标定，因此定义为宏而非硬编码数字。

### D5: 串口命令集成方式

**选择:** 在 `llm-pid-tuner.c` 的 `parse_command()` 中新增 `S`、`HALT`、`STATE` 三条命令。`S` 和 `HALT` 通过 `extern uint16_t state` 直接修改状态变量。`STATE` 打印当前状态名称。

**理由:** 复用现有命令解析框架（FIFO→TIM7→parse_command），无需新增串口或中断。`S` 是单字符命令，与现有 `START` 不冲突（`S` 匹配 `strcmp(cmd, "S")`，`START` 匹配 `strncmp(cmd, "START", 5)`）。`HALT` 新增作为紧急停车，`STATE` 打印状态信息用于调试。

### D6: IDLE 状态下保留 PID 调参方波

**选择:** IDLE 状态下调度器不设置 `MotorX.speed_set`（no-op），保留原 10s ON/OFF 方波（`timestamp_ms / 10000` 取偶间隔）在 IDLE 条件分支中运行。方波在 `state != IDLE` 时自动暂停。

**理由:** 用户需要在上电后立即进行 PID 调参，方波产生阶跃响应供 LLM 分析。状态机通过 `S` 命令启动后才接管电机控制，`HALT` 命令切回 IDLE 后自动恢复方波。这样状态机和调参模式互不冲突。

**实现细节:** 
- IDLE case 只写 `break`，不设 speed_set
- 方波代码 wrapped 在 `if (state == STATE_IDLE)` 中
- `base_speed[]` 使用 `static` 变量，首次进入时自动捕获 init 速度值
- Motor init 速度保持原值（70/-70/-70/-70），不被状态机覆盖

## Risks / Trade-offs

- **[Risk] 自转无限循环** → SPIN_SEARCH 无超时机制，若色块永远检测不到会一直转。初次实现保持此行为，后续可加超时回 IDLE。不影响安全性——`HALT` 命令可随时打断。
- **[Risk] 面积阈值不准** → `STOP_AREA_THRESHOLD` 依赖实车标定，初次值可能不合适。通过 `#define` 宏方便调整，调试阶段可用 `STATE` 命令观察当前面积值。
- **[Trade-off] TRACK 状态不做面积判断** → 追踪过程中不检查 "是否已到达"，到达判定只在 STOP_MONITOR 中做。如果要追踪过程中持续判断 "越来越近"，需要在 TRACK 内部也做面积检查。当前设计是先追后判——追到 STOP_MONITOR 触发后才停车。
- **[Risk] MotorB/C/D 的 PWM 输出在 ISR 中被注释** → 实现时需取消注释 `Motor_Driver(&MotorB/C/D,...)` 调用，否则只有 MotorA 转动。

## Open Questions

- **面积阈值标定**: 实际需要多大？`STOP_AREA_THRESHOLD = 5000` 是暂估值，需实车测试确定（建议先用 `STATE` 命令观察不同距离下的面积值）
- **SPIN_WZ 方向**: 70 rpm 正向是左转还是右转？需实车验证——如果转错方向，修改 `SPIN_WZ` 的正负号即可
- **TRACK→STOP 的触发机制**: 当前设计是色块面积在 TRACK 过程中自然增大，一旦超过阈值就切 STOP_MONITOR。但 TRACK 状态下没有面积检查——这个检查放在 STOP_MONITOR 还是 TRACK 内部？初次实现在 STOP_MONITOR 中完成，后续可移入 TRACK 作为提前触发
- **VisualTrack_Init 的 PID 模式**: `visual_track.c:62` 中 `PID_Init(&g_vtrack.pid, DELTA, ...)` 写的是 DELTA 模式，但视觉追踪外环（像素误差→wz）应该是 POSITION 模式（误差是绝对值而非增量）。`llm-pid-tuner.c:263` 中手动设的也是 `POSITION`——Init 和运行时不一致。此 bug 建议在 `pid-anti-windup-robustness` 变更中一并修复
