## ADDED Requirements

### Requirement: UART ORE auto-recovery
The system SHALL detect USART Overrun Error (ORE) conditions on USART1 and USART2 and automatically re-enable interrupt-based reception without user intervention.

#### Scenario: ORE occurs on USART1 during continuous data stream
- **WHEN** USART1 receives a new byte while the previous byte has not been read from the data register (ORE flag set)
- **THEN** the system SHALL clear the ORE flag and re-arm `HAL_UART_Receive_IT` for USART1 within the same interrupt handler execution

#### Scenario: ORE occurs on USART2 during continuous data stream
- **WHEN** USART2 receives a new byte while the previous byte has not been read from the data register (ORE flag set)
- **THEN** the system SHALL clear the ORE flag and re-arm `HAL_UART_Receive_IT` for USART2 within the same interrupt handler execution

#### Scenario: Recovery preserves data stream continuity
- **WHEN** ORE recovery executes and re-arms the UART receive interrupt
- **THEN** subsequent bytes received on the affected UART SHALL trigger RXNE interrupts normally and be processed by the existing callback chain without data corruption

### Requirement: UART ORE prevention in RxCpltCallback
The system SHALL clear any pending ORE flag in `HAL_UART_RxCpltCallback` before re-arming the receive interrupt, reducing the probability of entering the HAL error path.

#### Scenario: Normal byte received with pending ORE from prior overrun
- **WHEN** `HAL_UART_RxCpltCallback` is invoked for USART1 or USART2
- **THEN** the ORE flag SHALL be explicitly cleared before calling `HAL_UART_Receive_IT` to re-arm the receive

### Requirement: TIM7 NVIC priority lowered
The system SHALL assign TIM7 a lower NVIC preemption priority than USART1 and USART2, allowing UART interrupts to preempt the motor control ISR.

#### Scenario: UART interrupt preempts TIM7 during motor control
- **WHEN** the TIM7 ISR is executing motor control logic and a byte arrives on USART1 or USART2
- **THEN** the UART interrupt SHALL preempt the TIM7 ISR immediately and service the received byte

#### Scenario: Motor control timing preserved
- **WHEN** TIM7 priority is lowered from (0,0) to (1,0)
- **THEN** the 10ms motor control period SHALL remain unaffected, with UART ISR preemption adding at most single-digit microseconds of jitter per byte
