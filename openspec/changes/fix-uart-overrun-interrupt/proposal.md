## Why

USART1（Tuner/PID 调参）和 USART2（K230 摄像头协议）在运行一段时间后，UART 接收中断会静默停止工作——通信彻底断掉，只能重启恢复。根因是 STM32 HAL 库在发生 Overrun Error (ORE) 时将 RXNE 中断永久禁用，而代码中未实现任何错误恢复机制。TIM7 电机控制 ISR 与 UART ISR 共享最高优先级 (0,0)，TIM7 ISR 执行期间 UART 字节堆积，最终触发 ORE → 中断失活。

## What Changes

- **新增 `HAL_UART_ErrorCallback` 实现**：在 main.c 中覆盖 HAL 弱定义，检测 ORE 错误后自动清除标志并重新启动中断接收
- **RxCpltCallback 中增加 ORE 预防性清除**：在 `HAL_UART_RxCpltCallback` 重新使能接收前，先清除可能已置位的 ORE 标志，降低进入错误路径的概率
- **调整 NVIC 优先级**：将 TIM7 中断优先级从 (0,0) 降低至 (1,0)，允许 USART1/USART2 中断在其执行期间抢占，从源头减少 ORE 发生概率

## Capabilities

### New Capabilities
- `uart-error-recovery`: UART 接收中断的过载错误（ORE）自动恢复机制，确保通信在错误发生后能自行恢复，不静默挂死

### Modified Capabilities
<!-- 本次为 bug 修复，不涉及现有 capability 的需求变更 -->

## Impact

- **修改文件**：
  - `Core/Src/main.c` — 新增 `HAL_UART_ErrorCallback`，修改 `HAL_UART_RxCpltCallback`
  - `Core/Src/tim.c` — 调整 TIM7 NVIC 优先级
- **影响范围**：USART1(PID 调参通信)、USART2(K230 摄像头数据) 均受益
- **无 API/协议变更**，对上位机和 K230 完全透明
- **不涉及其他 change 的内容**（pid-anti-windup-robustness, car-state-machine, mpu6050-gyro-integration, visual-track-enhancement）
