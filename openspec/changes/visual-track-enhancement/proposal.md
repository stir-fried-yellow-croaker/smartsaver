## Why

当前视觉追踪管线存在关键断裂：`VisualTrack_Update()` 计算了外环 PID 输出（`output_wz`），但从未调用 `SpeedDistribution()` 将结果写入电机——TRACK 状态下 PID 算了但电机不动。同时 TRACK 没有前进速度控制（`output_vx` 恒为 0），小车只能原地旋转对准目标，无法接近。STOP_MONITOR 仅停车监视，缺乏到达确认和微调能力。这三个问题导致状态 2 和状态 3 的核心自主行为无法工作。

## What Changes

- **修复 SpeedDistribution 缺失调用**：在 `VisualTrack_Update()` 末尾补上 `SpeedDistribution(output_wz, output_vx)`，使外环 PID 输出实际驱动电机
- **新增基于色块面积的接近速度控制**：blob 面积（`w*h`）作为距离代理，面积越小→距离越远→前进速度越大；面积越大→越近→减速接近。`output_vx` 从常量改为面积映射函数
- **新增 Y 轴辅助对准**：利用 blob 垂直中心偏移微调接近方向，色块偏上/偏下时做小幅姿态调整
- **重写 blob 超时处理**：去掉 `Motor_Driver(0)` 直调（绕过 speed_set 机制，与 ISR 竞态），改为通过 `SpeedDistribution(0, 0)` 停车并切回 SPIN_SEARCH
- **增强 STOP_MONITOR**：到达后持续微量修正——色块面积缩小时自动退回 TRACK（已实现），新增色块偏移超过阈值时触发小幅旋转修正
- **删除 `VisualTrack_Update()` 中残留的注释开环调试代码**（第 101-121 行 `Motor_Driver` 注释块）

## Capabilities

### New Capabilities
- `visual-track-approach`: 基于色块面积的接近速度映射——blob 越小前进越快，越大越慢，到达阈值后自动切入 STOP_MONITOR
- `visual-track-stop-fine`: STOP_MONITOR 状态下的微调修正——色块偏移时小幅旋转对准，保持停车不漂移
- `visual-track-smooth-timeout`: blob 丢失超时后平滑停车（通过 SpeedDistribution 而非直调 Motor_Driver），避免运动突变和 ISR 竞态
- `visual-track-blob-stable`: K230 端双层去抖动——Gaussian 空域模糊预处理 + EMA 时域指数滑动平均，减少远距离色块检测的帧间抖动

### Modified Capabilities
<!-- 不改变现有 spec 级别需求，只修复实现和增强行为 -->

## Impact

- 主要修改：`UserDrivers/VisualTrack/visual_track.c`（修复 SpeedDistribution 调用、新增面积→vx 映射、重写超时处理、清理注释代码）
- 轻度修改：`UserDrivers/VisualTrack/visual_track.h`（新增 `VISUAL_VX_MAX`、面积分段阈值等宏）
- K230 端修改：`k230/k230.py`（Gaussian 预处理 + EMA 时序滤波）
- 关联状态：`STATE_TRACK`（闭环完整化）、`STATE_STOP_MONITOR`（增强微调）
- 不改变：main.c 状态机调度逻辑、TIM7 ISR、PID 核心算法、电机驱动层、K230 协议解析、串口命令
