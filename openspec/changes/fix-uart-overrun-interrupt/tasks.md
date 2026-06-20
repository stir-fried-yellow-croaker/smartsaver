## 1. `HAL_UART_ErrorCallback` 实现 (main.c)

- [x] 1.1 在 `main.c` 的 `/* USER CODE BEGIN 4 */` 区域新增 `HAL_UART_ErrorCallback` 函数实现，检测 `HAL_UART_ERROR_ORE` 错误码
- [x] 1.2 ORE 恢复逻辑：调用 `__HAL_UART_CLEAR_OREFLAG(huart)` 清除 ORE 标志，然后根据 `huart->Instance` 判断是 USART1 还是 USART2，重新调用 `HAL_UART_Receive_IT`

## 2. RxCpltCallback 预防性 ORE 清除 (main.c)

- [x] 2.1 在 `HAL_UART_RxCpltCallback` 的 USART1 分支中，`Tuner_OnRxByte()` 之后、`HAL_UART_Receive_IT()` 之前，添加 `__HAL_UART_CLEAR_OREFLAG(huart)` 调用
- [x] 2.2 在 USART2 分支中，`Pto_Data_Receive()` 之后、`HAL_UART_Receive_IT()` 之前，同样添加 `__HAL_UART_CLEAR_OREFLAG(huart)` 调用
- [x] 2.3 将 USART2 的 `if` 改为 `else if`（代码规范化，与 USART1 互斥）

## 3. TIM7 NVIC 优先级调整 (tim.c)

- [x] 3.1 在 `MX_TIM7_Init()` 函数中（tim.c），将 `HAL_NVIC_SetPriority(TIM7_IRQn, 0, 0)` 修改为 `HAL_NVIC_SetPriority(TIM7_IRQn, 1, 0)`

## 4. 验证

- [x] 4.1 编译验证：确保 Keil MDK 编译零错误零警告
- [ ] 4.2 功能验证：烧录后持续运行，确认 USART1（Tuner 通信）和 USART2（K230 协议）长时间工作不中断
- [ ] 4.3 回归验证：确认电机速度环控制不受 TIM7 优先级调整影响，10ms 周期稳定
