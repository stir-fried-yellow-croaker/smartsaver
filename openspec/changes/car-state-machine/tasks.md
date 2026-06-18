## 1. State definitions (main.c)

- [x] 1.1 重映射现有宏：新增 `STATE_IDLE 0`，注释标注 `STATE_FIND_BALL`→SPIN_SEARCH、`STATE_APPROACH_BALL`→TRACK、`STATE_GRABE_BALL`→STOP_MONITOR
- [x] 1.2 注释掉 `STATE_FIND_SAFE_ZONE 4` 和 `STATE_APPROACH_SAFE_ZONE 5`（暂不使用，保留代码）
- [x] 1.3 新增状态相关常量宏：`SPIN_WZ 70.0f`、`STOP_AREA_THRESHOLD 5000`
- [x] 1.4 新增色块面积辅助宏：`#define BLOB_AREA (blog.data[2] * blog.data[3])`

## 2. State dispatcher in main loop (main.c)

- [x] 2.1 将 10s ON/OFF 方波测试代码移入 `if (state == STATE_IDLE)` 条件分支（保留调参功能，状态机启动后自动暂停）
- [x] 2.2 取消注释 `Pto_Loop()` 调用（K230 数据接收解析）
- [x] 2.3 取消注释 `VisualTrack_Update()` 调用（由 TRACK 状态使用）
- [x] 2.4 实现 `switch(state)` 调度器：IDLE 无动作、SPIN_SEARCH 调用 `SpeedDistribution(SPIN_WZ,0)`、TRACK 调用 `VisualTrack_Update()`、STOP_MONITOR 停止电机
- [x] 2.5 在调度器之后实现状态转移判断逻辑（色块检测→SPIN→TRACK，面积达标→TRACK→STOP 等）
- [x] 2.6 确保 `Tuner_SendData()` 和 `Tuner_ProcessCommand()` 在所有状态下都执行（保持调参通道）

## 3. Serial commands (llm-pid-tuner.c)

- [x] 3.1 新增 `S` 命令：IDLE 状态下切换到 SPIN_SEARCH，非 IDLE 回复 "Already running"
- [x] 3.2 新增 `HALT` 命令：任意状态切回 IDLE，停止所有电机（`MotorX.speed_set = 0`）
- [x] 3.3 新增 `STATE` 命令：回复当前状态名称、状态值、色块有效性和面积
- [x] 3.4 在 `llm-pid-tuner.c` 中声明 `extern uint16_t state` 引用 main.c 的状态变量
- [x] 3.5 在 `llm-pid-tuner.h` 或 main.c 中声明状态宏的头文件包含关系

## 4. Motor output enable (TIM7 ISR)

- [x] 4.1 取消 TIM7 ISR 中 MotorB/C/D 的 `Motor_Driver()` 注释（当前仅 MotorA 启用）
- [x] 4.2 确认 ISR 中 `Motor_Calc()` 和 `Motor_Driver()` 调用顺序与 `SpeedDistribution()` 对 `speed_set` 的写入无竞态

## 5. Integration and validation

- [ ] 5.1 上电默认 IDLE，确认 4 个电机停止
- [ ] 5.2 串口发 `S`，确认进入 SPIN_SEARCH，小车开始原地旋转
- [ ] 5.3 用 K230 对准目标色块，确认 SPIN_SEARCH→TRACK 自动切换
- [ ] 5.4 靠近目标，确认色块面积达标后 TRACK→STOP_MONITOR 自动切换
- [ ] 5.5 遮挡摄像头使色块丢失超过 1 秒，确认 STOP_MONITOR→SPIN_SEARCH 自动切换
- [ ] 5.6 串口发 `HALT`，确认任意状态立即回 IDLE 并停车
- [ ] 5.7 串口发 `STATE`，确认返回正确的状态信息
- [ ] 5.8 验证 CSV 遥测和 PID 调参命令在状态机运行期间正常工作（无回归）
- [ ] 5.9 Build 工程，确认无编译错误和警告
