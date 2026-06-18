## 1. State definitions (main.c)

- [x] 1.1 重映射现有宏：新增 `STATE_IDLE 0`，注释标注 `STATE_FIND_BALL`→SPIN_SEARCH、`STATE_APPROACH_BALL`→TRACK、`STATE_GRABE_BALL`→STOP_MONITOR
- [x] 1.2 注释掉 `STATE_FIND_SAFE_ZONE 4` 和 `STATE_APPROACH_SAFE_ZONE 5`（暂不使用，保留代码）
- [x] 1.3 新增状态相关常量宏：`SPIN_WZ 70.0f`、`STOP_AREA_THRESHOLD 5000`
- [x] 1.4 新增色块面积辅助宏：`#define BLOB_AREA (blog.data[2] * blog.data[3])`

## 2. State dispatcher in main loop (main.c)

- [x] 2.1 将 10s ON/OFF 方波测试代码移入 `if (state == STATE_IDLE)` 条件分支（保留调参功能，状态机启动后自动暂停）
- [x] 2.2 取消注释 `Pto_Loop()` 调用（K230 数据接收解析） *(2026-06-18 实际修复：之前被注释)*
- [x] 2.3 取消注释 `VisualTrack_Update()` 调用（由 TRACK 状态使用）
- [x] 2.4 实现 `switch(state)` 调度器：IDLE 无动作、SPIN_SEARCH 调用 `SpeedDistribution(SPIN_WZ,0)`、TRACK 调用 `VisualTrack_Update()`、STOP_MONITOR 停止电机
- [x] 2.5 在调度器之后实现状态转移判断逻辑（色块检测→SPIN→TRACK，面积达标→TRACK→STOP 等）
- [x] 2.6 确保 `Tuner_SendData()` 和 `Tuner_ProcessCommand()` 在所有状态下都执行（保持调参通道）
- [x] 2.7 **BugFix (2026-06-18)**: STOP_MONITOR 状态下 `VisualTrack_Update()` 未调用导致 `last_blob_ms` 冻结——有效色块被误判超时。修复：在 STOP_MONITOR 调度器中手动续期 `g_vtrack.last_blob_ms`

## 3. Serial commands (llm-pid-tuner.c)

- [x] 3.1 新增 `S` 命令：IDLE 状态下切换到 SPIN_SEARCH，非 IDLE 回复 "Already running" *(2026-06-18 实际实现)*
- [x] 3.2 新增 `HALT` 命令：任意状态切回 IDLE，停止所有电机（`MotorX.speed_set = 0`） *(2026-06-18 实际实现)*
- [x] 3.3 新增 `STATE` 命令：回复当前状态名称、状态值、色块有效性和面积 *(2026-06-18 实际实现)*
- [x] 3.4 在 `llm-pid-tuner.c` 中声明 `extern uint16_t state`、`extern BLOG blog`
- [x] 3.5 在 `llm-pid-tuner.h` 或 main.c 中声明状态宏的头文件包含关系

## 4. Motor output enable (TIM7 ISR)

- [x] 4.1 取消 TIM7 ISR 中 MotorA/B/C/D 全部四个 `Motor_Driver()` 注释 *(2026-06-18 实际修复：此前仅 MotorD 启用)*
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

## 6. Remote mode (main.c + llm-pid-tuner.c)

- [x] 6.1 新增 `STATE_REMOTE 6` 宏定义，保留旧宏数值连续性
- [x] 6.2 新增 `remote_vx`、`remote_wz` 全局变量（main.c），extern 声明到 llm-pid-tuner.c
- [x] 6.3 实现 `case STATE_REMOTE` 调度器：`SpeedDistribution(remote_wz, remote_vx)`
- [x] 6.4 新增 `r` 命令：任意状态→REMOTE，重置 vx/wz 为 0
- [x] 6.5 新增 `w`/`s` 命令：阶梯调节 vx（±100，上限 100/下限 -100）
- [x] 6.6 新增 `a`/`d` 命令：阶梯调节 wz（±100，上限 100/下限 -100，a=逆时针 d=顺时针）
- [x] 6.7 更新 `STATE` 命令：REMOTE 状态下输出 VX/WZ 代替 blob 信息
- [x] 6.8 更新状态图注释，加入 REMOTE 分支

## 7. Remote mode validation

- [ ] 7.1 串口发 `r`，确认进入 REMOTE 且电机停止（vx=wz=0）
- [ ] 7.2 依次按 `w` `w` `w`，确认 vx 为 100（到顶不再上升）
- [ ] 7.3 按 `s`，确认 vx 降为 0
- [ ] 7.4 按 `s` `s`，确认 vx 为 -100（到底不再下降）
- [ ] 7.5 按 `w`，确认 vx 从 -100 升为 0
- [ ] 7.6 测试 `a`/`d` 角速度控制，确认小车左右转
- [ ] 7.7 按 `d` `d` 再按 `a`，确认 wz 依次为 -100 → -100（到顶）→ 0
- [ ] 7.8 串口发 `HALT`，确认从 REMOTE 退回 IDLE 并停车
- [ ] 7.9 串口发 `STATE`（REMOTE 状态下），确认返回 VX/WZ 信息
- [ ] 7.10 非 REMOTE 状态下按 `w`/`a`/`s`/`d`，确认被忽略无副作用
