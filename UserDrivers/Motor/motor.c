#include "motor.h"
#include "pid.h"
#include "math.h"

/**
 * @brief 函数定义
 *
 */

void Motor_Pid_Init(Motor *motor, uint8_t mode, float maxout, float max_iout, float kp, float ki, float kd);
void Motor_Encoder_Update(Motor *motor);
void Motor_Speed_Get(Motor *motor);
void Motor_Calc(Motor *motor);
void Motor_Driver(Motor *motor, float pwm);

/**
 * @brief  电机对象一站式初始化
 * @author 韦将业 && Sereden
 * @date   2024-8-15
 * @param  htim_encoder  编码器模式定时器句柄
 * @param  htim_pwm      PWM 输出定时器句柄
 * @param  channel       PWM 通道（如 TIM_CHANNEL_1）
 * @param  port1/pin1    方向控制引脚1
 * @param  port2/pin2    方向控制引脚2
 * @retval None
 *
 */

void Motor_Init(Motor *motor, TIM_HandleTypeDef *htim_encoder, TIM_HandleTypeDef *htim_pwm, uint32_t channel,
                GPIO_TypeDef *port1, uint16_t pin1, GPIO_TypeDef *port2, uint16_t pin2)
{
  // 绑定函数指针，类似于面向对象的设计，将电机方法放到结构体里
  motor->PidInit = Motor_Pid_Init;
  motor->EncoderUpdate = Motor_Encoder_Update;
  motor->SpeedGet = Motor_Speed_Get;
  motor->Calc = Motor_Calc;
  motor->Driver = Motor_Driver;

  // 初始化变量
  motor->htim_encoder = htim_encoder; // 绑定编码器模式定时器，用于获取编码值
  motor->htim_pwm = htim_pwm;         // 绑定pwm定时器
  motor->channel = channel;           // 绑定pwm定时器通道
  motor->port1 = port1;               //
  motor->pin1 = pin1;
  motor->port2 = port2;
  motor->pin2 = pin2;

  // 开启定时器
  HAL_TIM_PWM_Start(motor->htim_pwm, motor->channel);          // pwm输出
  HAL_TIM_Encoder_Start(motor->htim_encoder, TIM_CHANNEL_ALL); // 开启正交解码
}

/*===================== PID 参数初始化 =====================*/
void Motor_Pid_Init(Motor *motor, uint8_t mode, float maxout, float max_iout, float kp, float ki, float kd)
{
  PID_Init(&motor->pid, mode, maxout, max_iout, kp, ki, kd);
}

/*===================== 核心闭环：计算 PWM =====================*/
void Motor_Calc(Motor *motor) { motor->pid.out = PID_Calc(&motor->pid, motor->speed_filter, motor->speed_set); }

/**
 * @brief 获取编码器的脉冲，并计算与上次的差值
 * @author Sereden
 * @date 2024-8-17
 * @retval None
 */
void Motor_Encoder_Update(Motor *motor)
{
  motor->encoder.lastCount = motor->encoder.currentCount;                             // 保留旧值
  motor->encoder.currentCount = __HAL_TIM_GET_COUNTER(motor->htim_encoder);           // 获取当前值
  motor->encoder.deltaCount = motor->encoder.currentCount - motor->encoder.lastCount; // 计算差值
  //  16 位溢出/下溢补偿（ARR=65535，周期=65536）
  if (motor->encoder.deltaCount > 32768)
  {
    motor->encoder.deltaCount -= 65536;
  }
  else if (motor->encoder.deltaCount < -32768)
  {
    motor->encoder.deltaCount += 65536;
  }
}
/**
 * @brief 读取电机速度，单位rpm
 * @author Sereden
 * @date 2024-8-14
 * @details 编码器读取解算数据不够准确，加上一阶低通滤波(IIR)
 *          y[n] = α·x[n] + (1-α)·y[n-1]
 *          MOTOR_FILTER = 0.2 → 截止频率约 3.2Hz @100Hz采样
 */
void Motor_Speed_Get(Motor *motor)
{
  motor->encoder.speed = (float)motor->encoder.deltaCount / (MOTOR_SPEED_RERATIO * PULSE_PRE_ROUND * MULTIPLE_ENCODER) * (60000.0f / (POLL_INTERVAL_MS));
  motor->encoder.lineSpeed = motor->encoder.speed * LINE_SPEED_C / 60.0f;
  motor->speed = motor->encoder.speed;
  /* 一阶 IIR 低通滤波：α=0.2 时新值占 20%，旧滤波值占 80% */
  motor->speed_filter = MOTOR_FILTER * motor->speed + (1.0f - MOTOR_FILTER) * motor->speed_filter;
}

/// @brief 初始化全部电机
/// @param  void
void Init_All_Motors(void)
{
  // 左前轮：PWM通道4，方向引脚PA0和PA1
  Motor_Init(&MotorA, &ENCODER_TIMA, &htim2, TIM_CHANNEL_2, BIN_1_GPIO_Port, BIN_1_Pin, BIN_2_GPIO_Port, BIN_2_Pin);

  // 右前轮：PWM通道2，方向引脚PA2和PA3
  Motor_Init(&MotorB, &ENCODER_TIMB, &htim2, TIM_CHANNEL_3, CIN_1_GPIO_Port, CIN_1_Pin, CIN_2_GPIO_Port, CIN_2_Pin);

  // 左后轮：PWM通道3，方向引脚PA4和PA5
  Motor_Init(&MotorC, &ENCODER_TIMC, &htim2, TIM_CHANNEL_1, AIN_1_GPIO_Port, AIN_1_Pin, AIN_2_GPIO_Port, AIN_2_Pin);

  // 右后轮：PWM通道1，方向引脚PA6和PA7
  Motor_Init(&MotorD, &ENCODER_TIMD, &htim2, TIM_CHANNEL_4, DIN_2_GPIO_Port, DIN_2_Pin, DIN_1_GPIO_Port, DIN_1_Pin);
  // stop_all_motors();
  MotorA.PidInit(&MotorA, DELTA, 8400 - 1, 4200 - 1, 60.f, 20.f, 0.0f);
  MotorB.PidInit(&MotorB, DELTA, 8400 - 1, 4200 - 1, 58.f, 15.5f, 0.04f);
  MotorC.PidInit(&MotorC, DELTA, 8400 - 1, 4200 - 1, 60.7f, 22.f, 0.04f);
  MotorD.PidInit(&MotorD, DELTA, 8400 - 1, 4200 - 1, 50.0f, 20.f, 0.0f);
}
/**
 * @brief 驱动电机
 * @author 韦将业 && Serede
 * @date 2024-8-15
 * @param value 电机速度
 * @retval None
 *
 */
void Motor_Driver(Motor *motor, float pwm_value)
{
  if (pwm_value > 0)
  {
    // 正转
    HAL_GPIO_WritePin(motor->port1, motor->pin1, GPIO_PIN_SET);
    HAL_GPIO_WritePin(motor->port2, motor->pin2, GPIO_PIN_RESET);
  }
  else if (pwm_value < 0)
  {
    // 反转
    HAL_GPIO_WritePin(motor->port1, motor->pin1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(motor->port2, motor->pin2, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(motor->port1, motor->pin1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(motor->port2, motor->pin2, GPIO_PIN_RESET);
  }
  __HAL_TIM_SET_COMPARE(motor->htim_pwm, motor->channel, fabs(pwm_value));
}

/**
 * @brief  紧急停止所有电机——同时归零 speed_set（堵 ISR PID）和 PWM（立即断供）
 * @note   消除主循环与 TIM7 ISR 之间的竞态窗口：
 *         speed_set = 0 → 下个 ISR tick 时 PID_Calc 输出 0
 *         Motor_Driver(0) → 不等 ISR，立即切断 PWM
 */
void Motors_Stop(void)
{
    MotorA.speed_set = 0.0f;
    MotorB.speed_set = 0.0f;
    MotorC.speed_set = 0.0f;
    MotorD.speed_set = 0.0f;

    Motor_Driver(&MotorA, 0);
    Motor_Driver(&MotorB, 0);
    Motor_Driver(&MotorC, 0);
    Motor_Driver(&MotorD, 0);
}
