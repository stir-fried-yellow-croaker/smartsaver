## Why

电机在初始状态（encoder 脉冲数 = 0）和匀速运行时均会出现偶发突然加速。经排查，**编码器溢出补偿值完全错误**：四个编码器定时器（TIM1/3/4/8）的 ARR 均配置为 65535（计数器周期 = 65536），但 `Motor_Encoder_Update()` 中的溢出补偿使用 ±20000 / 阈值 ±10000——这是 ARR=19999（周期=20000）的配置。每当 16 位计数器翻转时，deltaCount 被错误补偿为约 -45525（正确值应为 +11），折算成约 -132,700 rpm 的虚假速度 → PID 疯狂过调 → 电机瞬间急加速。

## What Changes

- **修正 `Motor_Encoder_Update()` 溢出补偿常量**：将补偿值从 ±20000 改为 ±65536，阈值从 ±10000 改为 ±32768（半数周期），匹配实际的 16 位编码器计数器周期

## Capabilities

### New Capabilities
<!-- 纯 bug fix，无新增能力 -->

### Modified Capabilities
<!-- 不涉及现有 capability 的需求变更 -->

## Impact

- **修改文件**：`UserDrivers/Motor/motor.c` — `Motor_Encoder_Update()` 中两行常量
- **影响范围**：四个电机（MotorA/B/C/D）的速度计算均受益
- **无 API/协议变更**，对 PID 和上层完全透明
- **不涉及其他 change 的内容**
