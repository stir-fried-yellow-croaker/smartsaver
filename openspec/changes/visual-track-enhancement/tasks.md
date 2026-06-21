## 1. visual_track.h 宏和结构体扩展

- [x] 1.1 新增 `VISUAL_VX_MAX 60.0f`、`VISUAL_VX_MIN 20.0f` 前进速度限幅宏
- [x] 1.2 新增 `AREA_NEAR 2000`、`AREA_STOP 5000` 面积分段阈值宏（AREA_STOP 与 main.c 的 `STOP_AREA_THRESHOLD` 保持一致）
- [x] 1.3 新增 `IMG_HALF_H 240`、`VISUAL_Y_GAIN 5.0f` Y 轴修正相关宏
- [x] 1.4 新增 `STOP_DEADBAND_PX 20`、`STOP_TRIM_WZ 10.0f` STOP_MONITOR 微调宏
- [x] 1.5 新增 `#define BLOB_AREA() (blog.data[2] * blog.data[3])` 面积宏（与 main.c 保持一致）
- [x] 1.6 在 `VisualTrack` 结构体中新增 `uint8_t timed_out` 字段

## 2. 修复核心追踪管线 (visual_track.c)

- [x] 2.1 在 `VisualTrack_Update()` 末尾（"差速分配"注释处）补上 `SpeedDistribution(g_vtrack.output_wz, g_vtrack.output_vx)` 调用
- [x] 2.2 在有效色块分支中，PID 计算之后、SpeedDistribution 之前，插入面积→vx 三段式映射逻辑
- [x] 2.3 在有效色块分支中，新增 Y 轴偏移计算和 wz 修正叠加（死区 ±40px）

## 3. 重写超时处理 (visual_track.c)

- [x] 3.1 删除 `VisualTrack_Update()` 超时分支中的 `Motor_Driver(&MotorA/B/C/D, 0)` 直调（原第 142-145 行，已被 `Motors_Stop()` 替换，现改为 ramp+SpeedDistribution）
- [x] 3.2 改为：`ramp_to_zero` 对 wz 和 vx 分别缓降，调用 `SpeedDistribution()` 写入 speed_set，清零 `pid.Iout`，wz/vx 均 < 1.0 时置 `timed_out = 1`
- [x] 3.3 超时后通过 `SpeedDistribution()` 在每个 tick 执行，ramp 完成后 `return` 提前退出（末尾 SpeedDistribution 不再执行，避免覆盖 ramp 值）

## 4. 清理残留调试代码 (visual_track.c)

- [x] 4.1 删除原第 101-121 行的注释 `Motor_Driver` 开环 if/else 调试代码块
- [x] 4.2 删除原第 137-141 行的注释停车/清零代码块（已被新的超时处理替代）
- [x] 4.3 全局检查 `visual_track.c` 中无其他 `Motor_Driver` 直调（grep 确认 0 处）

## 5. STOP_MONITOR 微调函数

- [x] 5.1 新建 `VisualTrack_StopMonitor()` 函数：检查色块有效→计算 X 偏移→超出死区则以 `STOP_TRIM_WZ` 调用 `SpeedDistribution(wz_trim, 0)`，否则设所有 speed_set = 0
- [x] 5.2 在 `visual_track.h` 中声明 `VisualTrack_StopMonitor()`
- [x] 5.3 在 main.c 的 `STATE_STOP_MONITOR` 调度器中，用 `VisualTrack_StopMonitor()` 替换原有的 `Motors_Stop()` + 手动 `last_blob_ms` 续期逻辑

## 6. 集成和验证

- [x] 6.1 检查 `visual_track.h` 中所有新增宏和声明无编译错误（代码审查通过，依赖链完整）
- [x] 6.2 检查 `visual_track.c` 中不再存在任何 `Motor_Driver` 直调（grep 验证通过）
- [ ] 6.3 Build 工程，确认无编译错误和警告（需 Keil MDK 环境）
- [ ] 6.4 上电后在 IDLE 下发 `S` 进入 SPIN_SEARCH → 用色块触发 TRACK，确认小车向色块旋转并前进
- [ ] 6.5 色块面积超 STOP_AREA_THRESHOLD 后确认自动切 STOP_MONITOR 并停车
- [ ] 6.6 STOP_MONITOR 下手动移动色块偏移 > 20px，确认小车小幅旋转修正
- [ ] 6.7 遮挡摄像头使色块丢失 > 1s，确认 TRACK 下平滑减速停车并切回 SPIN_SEARCH
- [ ] 6.8 遮挡摄像头使色块丢失 > 1s，确认 STOP_MONITOR 下切回 SPIN_SEARCH（状态转移逻辑已有，回归验证）

## 7. K230 端 blob 去抖动（visual-track-blob-stable）

- [x] 7.1 在 `k230.py` 中新增 EMA 全局状态变量（`_ema_cx/cy/w/h`、`_ema_initialized`）和 `ema_smooth()` / `ema_reset()` 函数
- [x] 7.2 在 `process_blobs()` 中，取到最大色块后插入 EMA 时序平滑逻辑，首次用 raw 值初始化，后续帧 EMA 更新，平滑后的 cx/cy/w/h 覆盖 raw 用于绘制、缩放、协议发送
- [x] 7.3 在 main loop 的 `find_blobs()` 前插入 `img.gaussian(GAUSSIAN_KERNEL)` 预处理（可配置 `GAUSSIAN_KERNEL`）
- [x] 7.4 在 main loop 的 blob 丢失分支中添加 `ema_reset()` 调用，确保重新捕获时从 fresh 状态开始
- [ ] 7.5 实车测试：远距离（>2m）观察色块，确认 cx/cy 抖动幅度降低（对比开关 EMA_ALPHA 的效果）
- [ ] 7.6 实车测试：遮挡/揭开色块，确认 EMA 初始化和重置行为正确（无旧值污染导致的拖影）
