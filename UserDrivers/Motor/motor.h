#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "gpio.h"
#include "pid.h"
#include "tim.h"
#include "main.h"
#include "gpio.h"

// 定时器句柄
#define ENCODER_TIMA htim3
#define ENCODER_TIMB htim4
#define ENCODER_TIMC htim1
#define ENCODER_TIMD htim8
#define PWM_TIM4 htim2
// #define PWM_TIM4_CH1 TIM_CHANNEL_4
// #define PWM_TIM4_CH2 TIM_CHANNEL_2
// #define PWM_TIM4_CH3 TIM_CHANNEL_3
// #define PWM_TIM4_CH4 TIM_CHANNEL_1

#define MOTOR_FILTER 0.2
#define POLL_INTERVAL_MS 10                               // 轮询间隔->10ms
#define MOTOR_SPEED_RERATIO 46.8                          // 电机减速比
#define PULSE_PRE_ROUND 11                                // 一圈多少个脉冲
#define RADIUS_OF_TYRE 35                                 // 轮胎半径，单位毫米
#define MULTIPLE_ENCODER 4                                // 编码器倍频,采用T1&T2计数，倍数*4
#define LINE_SPEED_C RADIUS_OF_TYRE * 2 * 3.1415926535897 // 线速度
#define BASESPEED 280
#define SPINSPEED 140

typedef struct _ENCODER
{
  int32_t lastCount;    // 上一次计数值
  int32_t currentCount; // 当前计数值
  int32_t deltaCount;   // 两次计数值之差
  float speed;          // 电机转速
  float lineSpeed;      // 线速度
  uint8_t direct;       // 旋转方向
} Encoder;

typedef struct _MOTOR
{
  TIM_HandleTypeDef *htim_encoder;
  TIM_HandleTypeDef *htim_pwm;
  uint32_t channel;
  GPIO_TypeDef *port1;
  uint16_t pin1;
  GPIO_TypeDef *port2;
  uint16_t pin2;

  Encoder encoder;
  float last_speed;
  float speed;
  float speed_filter;
  float speed_set; // 电机设定转速，rpm
  PID pid;

  void (*PidInit)(struct _MOTOR *motor, uint8_t mode, float maxout, float max_iout, float kp, float ki, float kd);
  void (*EncoderUpdate)(struct _MOTOR *motor);
  void (*SpeedGet)(struct _MOTOR *motor);
  void (*Calc)(struct _MOTOR *motor);
  void (*Driver)(struct _MOTOR *motor, int16_t pwm);
} Motor;

extern Motor MotorA, MotorB, MotorC, MotorD;
extern float kp, ki, kd;

void Motor_Pid_Init(Motor *motor, uint8_t mode, float maxout, float max_iout, float kp, float ki, float kd);
void Motor_Encoder_Update(Motor *motor);
void Motor_Speed_Get(Motor *motor);
void Motor_Calc(Motor *motor);
void Motor_Driver(Motor *motor, float pwm_value);

void Motor_Init(Motor *motor, TIM_HandleTypeDef *htim_encoder, TIM_HandleTypeDef *htim_pwm, uint32_t channel,
                GPIO_TypeDef *port1, uint16_t pin1, GPIO_TypeDef *port2, uint16_t pin2);
void Init_All_Motors(void);
void Motors_Stop(void);

#endif /* __MOTOR_H__ */
