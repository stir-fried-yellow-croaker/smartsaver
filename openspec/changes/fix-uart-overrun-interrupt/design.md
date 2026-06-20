## Context

STM32F407 通过三个 USART 与外界通信：
- **USART1** (PA9/PA10, 115200-8N1)：Tuner PID 调参通信，中断接收 + 阻塞发送，NVIC 优先级 (0,0)
- **USART2** (PD5/PD6, 115200-8N1)：K230 摄像头协议数据，中断接收，NVIC 优先级 (0,0)
- **USART3** (PB10/PB11, 115200-8N1)：printf 调试输出，仅阻塞发送，**无中断使能**

TIM7 作为电机控制主定时器（10ms 周期），NVIC 优先级 (0,0)，ISR 内执行 4 路电机编码器更新 + 速度解算 + PID 计算 + 驱动输出。

### HAL UART Overrun 处理机制

当 UART 收到新字节而上次字节尚未从 DR 寄存器读出时，硬件置 ORE 标志。`HAL_UART_IRQHandler` 中 ORE 被视为 "blocking error"：

1. 检测到 `USART_SR_ORE` → 设置 `huart->ErrorCode |= HAL_UART_ERROR_ORE`
2. 调用 `UART_EndRxTransfer(huart)` → **禁用 RXNEIE（接收中断使能位）**
3. 调用 `HAL_UART_ErrorCallback(huart)` → 用户未覆盖，弱定义空函数 → **无人重新使能中断**

结果：UART 接收中断永久失活，通信静默死亡。

### ORE 触发条件

TIM7 ISR (0,0) 与 USART1/USART2 ISR (0,0) 同优先级。Cortex-M4 同优先级中断不可嵌套。TIM7 ISR 执行期间（4×encoder + 4×speed + 4×PID + 4×driver），若 USART 连续收到多个字节，第一个字节设置 RXNE，后续字节到达时 RXNE 仍未清除 → ORE。

115200 baud 下每字节约 87μs。TIM7 ISR 执行时间若超过 87μs 且 K230 连续发送多字节协议帧，极大概率触发 ORE。

## Goals / Non-Goals

**Goals:**
- UART 接收中断在 ORE 发生后能自动恢复，不静默挂死
- 降低 ORE 发生概率，从源头减少进错误路径的机会
- 对现有通信协议完全透明，不改变任何数据结构或协议格式

**Non-Goals:**
- 不重构 UART 驱动架构（如迁移到 DMA 模式）
- 不修改 USART3（printf 调试口，无中断使能，不受影响）
- 不涉及其他 change 的文件（pid-anti-windup-robustness, car-state-machine, mpu6050-gyro-integration, visual-track-enhancement）
- 不做性能优化（不影响 TIM7 ISR 内容或执行时间）

## Decisions

### Decision 1: 在 `HAL_UART_ErrorCallback` 中恢复接收

**方案**：覆盖 HAL 弱定义 `HAL_UART_ErrorCallback`，检测到 ORE 错误时清除 ORE 标志并重新调用 `HAL_UART_Receive_IT`。

```c
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->ErrorCode & HAL_UART_ERROR_ORE)
    {
        /* 清除 ORE 标志，否则 HAL_UART_Receive_IT 可能再次出错 */
        __HAL_UART_CLEAR_OREFLAG(huart);
        /* 重新使能中断接收 */
        if (huart->Instance == USART1)
            HAL_UART_Receive_IT(&huart1, Tuner_GetRxBytePtr(), 1);
        else if (huart->Instance == USART2)
            HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
}
```

**替代方案及排除理由**：
- *DMA 接收*：需要重构 USART 配置、DMA 通道分配、缓冲区管理，变化面过大，不适合 bug fix
- *UART FIFO 模式 (HAL_UARTEx_ReceiveToIdle_IT)*：依赖 HAL 扩展 API，本身也受 ORE 影响
- *直接在 ISR 中处理*：不可行，HAL 框架封装了 ISR 逻辑

### Decision 2: `HAL_UART_RxCpltCallback` 中预防性清除 ORE

**方案**：在重新使能 `HAL_UART_Receive_IT` 之前，先清除 ORE 标志。

```c
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        Tuner_OnRxByte(*Tuner_GetRxBytePtr());
        __HAL_UART_CLEAR_OREFLAG(huart);  // 新增：预防 ORE
        HAL_UART_Receive_IT(&huart1, Tuner_GetRxBytePtr(), 1);
    }
    else if (huart->Instance == USART2)
    {
        Pto_Data_Receive(rx_byte);
        __HAL_UART_CLEAR_OREFLAG(huart);  // 新增：预防 ORE
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
}
```

**理由**：`HAL_UART_Receive_IT` 内部在 `RxState == HAL_UART_STATE_BUSY_RX` 时才会清除 ORE（见 `stm32f4xx_hal_uart.c:1516-1519`）。但在 RxCpltCallback 调用时，内部 `UART_Receive_IT` 已经执行了 `UART_EndRxTransfer`（设置 `RxState = READY`），此时再调用公开 API `HAL_UART_Receive_IT`，走的是 "start new receive" 路径而非 "resume" 路径，ORE 标志可能未被清除。新增显式清除作为安全防护。

### Decision 3: 降低 TIM7 中断优先级

**方案**：将 TIM7 的 NVIC 优先级从 (0,0) 改为 (1,0)，使 USART1/USART2 可以抢占 TIM7 ISR。

**理由**：
- Cortex-M4 NVIC 优先级数值越小优先级越高，0 为最高
- USART1/USART2 优先级保持 (0,0)，TIM7 降为 (1,0)
- 当 TIM7 ISR 正在执行电机控制时，UART 字节到达可以立即被服务
- 电机速度环 10ms 周期，被 UART ISR 抢占几微秒不影响控制精度

**风险**：UART ISR 可能抢占 TIM7 ISR 中的 `MotorA.speed_set` / `MotorA.pid.out` 等读写，但这些变量在 TIM7 ISR 中为独占写入者、在 UART ISR / main loop 中仅为读取者或通过 Tuner_ProcessCommand（在 main loop 调用）修改，不构成竞态。UART 回调不直接操作电机变量。

## Risks / Trade-offs

- **[低风险] ErrorCallback 中重入 HAL_UART_Receive_IT 可能失败**：如果 UART 硬件状态异常，`HAL_UART_Receive_IT` 会返回 HAL_ERROR。但此方案已覆盖最常见场景（ORE），且 STM32F4 参考手册确认清除 ORE 后 UART 可恢复正常工作。
  - Mitigation：ErrorCallback 中不检查返回值，因为即使本次恢复失败，下次 UART 中断触发时会再次进入 ErrorCallback 重试（HAL 已重新使能 RXNEIE）。

- **[低风险] TIM7 优先级降低可能导致电机控制抖动**：如果 USART2（K230 协议数据）大量涌入 ISR 执行时间较长。
  - Mitigation：USART ISR 只做单字节读取 + RxCpltCallback 中的轻量操作（推 FIFO / 喂协议状态机），均在微秒级完成，不影响 10ms 电机控制周期。
