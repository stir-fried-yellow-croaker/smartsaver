## ADDED Requirements

### Requirement: I2C software driver reliability
I2C 软件驱动 SHALL 使用 DWT->CYCCNT（Cortex-M4 cycle counter）实现 `delay_us()`，替代基于 SysTick->VAL 递减计数器的实现。DWT->CYCCNT SHALL 在 `I2C_Init()` 中显式使能。

#### Scenario: 微秒延时无回绕问题
- **WHEN** `delay_us(N)` 被调用
- **THEN** SHALL 精确延时 N 微秒
- **AND** SHALL NOT 受 SysTick 计数器回绕影响

### Requirement: MPU6050 bare-metal integration
MPU6050 驱动 SHALL 移除所有 FreeRTOS 依赖（`cmsis_os.h`、`osDelay`、`StartMpuTask`），改写为裸机函数库。`MPU6050_Init()` 和 `MPU6050_Read_All()` 由主循环直接调用。

#### Scenario: 上电初始化
- **WHEN** 主程序调用 `MPU6050_Init()`
- **THEN** SHALL 初始化 I2C、验证 WHO_AM_I 寄存器（0x75=0x68）、唤醒设备（0x6B←0x00）
- **AND** 初始化成功返回 0，失败返回 1

#### Scenario: 读取传感器数据
- **WHEN** 主循环调用 `MPU6050_Read_All(&mpu_data)`
- **THEN** SHALL 从寄存器 0x3B 连续读取 14 字节
- **AND** SHALL 解析加速度（Ax/Ay/Az，单位 g）、温度（℃）、陀螺仪（Gx/Gy/Gz，单位 °/s）、姿态角（Roll/Pitch，单位 °）

### Requirement: GYRO_Y register fix
MPU6050 陀螺仪 Y 轴数据读取 SHALL 从正确的寄存器对 `GYRO_YOUT_H (0x45)` 和 `GYRO_YOUT_L (0x46)` 获取——即 `(buf[10]<<8)|buf[11]`，而非错误的 `(buf[10]<<8)|buf[10]`。

#### Scenario: 三轴数据一致性
- **WHEN** MPU6050 绕 Y 轴旋转
- **THEN** Gx SHALL 接近 0
- **AND** Gy SHALL 反映实际 Y 轴角速度
- **AND** Gz SHALL 接近 0

### Requirement: Gyro debug command
系统 SHALL 响应 `GYRO` 串口命令，通过 USART1 输出当前 MPU6050 数据（Gx/Gy/Gz、Roll/Pitch、Temperature）。

#### Scenario: 查询陀螺仪状态
- **WHEN** 通过 USART1 收到命令 `GYRO`
- **THEN** SHALL 返回格式为 `# Gyro: Gx=%.1f Gy=%.1f Gz=%.1f °/s  Roll=%.1f Pitch=%.1f °  Temp=%.1f °C` 的实时数据
