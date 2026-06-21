## Context

STM32F407 通过四个定时器的编码器模式读取电机转速：
- **TIM1** (htim1) → MotorC
- **TIM3** (htim3) → MotorA
- **TIM4** (htim4) → MotorB
- **TIM8** (htim8) → MotorD

全部配置为 `Period=65535, Prescaler=0, CounterMode=UP, EncoderMode=TI12`。STM32 编码器模式将计数器周期强制为 `Period*4 = 262140`（但 16 位硬件计数器实际范围仍是 0–65535，自动翻转）。

`Motor_Encoder_Update()` 每 10ms 由 TIM7 ISR 调用，读取 `TIMx->CNT`，计算 `deltaCount = currentCount - lastCount`，然后做溢出补偿后换算 rpm。

### 当前溢出补偿逻辑（错误）

```c
if (motor->encoder.deltaCount > 10000)
    motor->encoder.deltaCount -= 20000;
else if (motor->encoder.deltaCount < -10000)
    motor->encoder.deltaCount += 20000;
```

补偿值 ±20000 和阈值 ±10000 对应的是 **ARR=19999（周期=20000）** 的定时器配置，例如本项目中 TIM9（PWM 输出，Period=20000-1）的惯用值。但编码器定时器的 ARR=65535（周期=65536），完全不匹配。

### 错误影响分析

当 16 位计数器从 65535 翻转到 0 时（正转）：
- `currentCount ≈ 11`, `lastCount ≈ 65535`
- `deltaCount = 11 - 65535 = -65524`（uint16 减法结果的有符号解释）
- 补偿条件：`-65524 < -10000` → 触发
- 补偿后：`-65524 + 20000 = -45524`
- **正确值应为**：`-65524 + 65536 = +12`

结果：每次计数器翻转，速度被错误计算为约 `-45524 * 2.914 ≈ -132,700 rpm`（负向超大值）→ PID 输出剧烈过调 → 电机瞬间急加速。

翻转频率：500rpm 时约 172 counts/10ms，计数器每 ~3.8 秒翻转一次。翻转频率随转速升高而增加。

## Goals / Non-Goals

**Goals:**
- 修正溢出补偿常量为匹配 65536 周期的正确值
- 消除计数器翻转时的虚假速度尖峰

**Non-Goals:**
- 不改变编码器定时器配置
- 不重构溢出检测逻辑（当前算法是正确的，仅常量错误）
- 不改变速度计算公式

## Decisions

### Decision 1: 补偿值 ±65536，阈值 ±32768

**方案**：将补偿值从 ±20000 改为 ±65536，判断阈值从 ±10000 改为 ±32768。

```c
//  16 位溢出/下溢补偿（ARR=65535，周期=65536）
if (motor->encoder.deltaCount > 32768)
{
    motor->encoder.deltaCount -= 65536;
}
else if (motor->encoder.deltaCount < -32768)
{
    motor->encoder.deltaCount += 65536;
}
```

**理由**：
- 阈值 ±32768 是半周期（65536/2），deltaCount 不可能在一个 10ms 采样间隔内达到此值（500rpm 下仅 ~172 counts），确保正常采样不会误触发补偿
- 补偿值 ±65536 恰好抵消一次完整翻转的计数差
- 这是 16 位计数器溢出补偿的标准做法

**替代方案**：
- *改用 `(int16_t)(current - last)` 做差*：STM32 编码器模式下的 CNT 寄存器行为与普通定时器不同，encoder mode 的硬件计数器可能跳过某些值，且 HAL 已配置为 32 位模式（`TIM_ENCODERMODE_TI12` 下硬件处理方向），直接 int16 转换不一定正确。保留现有减法逻辑仅修正常量更安全。

### Decision 2: 不动编码器定时器配置

编码器定时器 Period=65535 是正确的——它让 16 位计数器使用全部范围，最大化采样精度。不需要改为其他值。问题仅在软件补偿层。

## Risks / Trade-offs

- **[无风险] 纯常量修正**：仅改两个数字，不改变控制流、数据流或时序。最坏情况下（如果分析有误）速度计算结果会不同但不会更差——当前补偿本身就是错的。
- **[需注意] 阈值 32768 的安全性**：在任何合理转速下（<10000 rpm），10ms 内 deltaCount 不会超过 32768。极端情况（编码器线断裂导致计数跳跃）下可能误补偿，但这是硬件故障场景，不在修复范围内。
