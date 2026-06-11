/**
 * ============================================================================
 * llm-pid-tuner.h - 基于 LLM 的 PID 自动调参系统 - STM32 固件端接口
 * ============================================================================
 *
 * 适配自: https://github.com/KINGSTON-115/llm-pid-tuner
 *
 * 数据流说明：
 *   STM32F407 (USART1)  --CSV数据-->  tuner.py  --API-->  LLM
 *                       <--PID参数--            <--建议--
 *
 * ============================================================================
 */

#ifndef __LLM_PID_TUNER_H__
#define __LLM_PID_TUNER_H__

#include "main.h"
#include "motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * 常量
 * ---------------------------------------------------------------------------
 */
#define TUNER_SERIAL_BUFFER_SIZE  80

/* ---------------------------------------------------------------------------
 * 全局 PID 参数（定义在 llm-pid-tuner.c，pid.h / motor.h 中已声明 extern）
 * ---------------------------------------------------------------------------
 */
extern float kp, ki, kd;

/* ---------------------------------------------------------------------------
 * 视觉追踪外环 PID 参数（定义在 visual_track.c）
 * ---------------------------------------------------------------------------
 */
extern float visual_track_kp;
extern float visual_track_ki;
extern float visual_track_kd;

/* ---------------------------------------------------------------------------
 * 各电机的目标转速 (rpm)
 * ---------------------------------------------------------------------------
 */
extern float setpointA, setpointB, setpointC, setpointD;

/* ---------------------------------------------------------------------------
 * 调参助手状态
 * ---------------------------------------------------------------------------
 */
extern char    tuner_motor;       // 当前被调参助手监控的电机 ('A'/'B'/'C'/'D'/'V')
extern uint8_t stream_enabled;    // CSV 数据流开关（START/STOP 控制）

/* ---------------------------------------------------------------------------
 * 系统时间戳 (ms)，由 TIM7 中断递增
 * ---------------------------------------------------------------------------
 */
extern volatile uint32_t timestamp_ms;

/* ---------------------------------------------------------------------------
 * API 函数
 * ---------------------------------------------------------------------------
 */

/**
 * @brief  初始化调参模块，发送就绪消息并通过 USART1 启动接收
 */
void Tuner_Init(void);

/**
 * @brief  上报 CSV 数据给上位机 (llm-pid-tuner 格式)
 * @note   由 TIM7 回调周期性调用，内部自带降频逻辑（每 5 tick 发一次）
 *         格式: timestamp_ms,setpoint,input,pwm,error,p,i,d
 */
void Tuner_SendData(void);

/**
 * @brief  处理上位机通过 USART1 发来的串口命令
 * @note   由 TIM7 回调周期性调用，一次处理一个已就绪的字节
 */
void Tuner_ProcessCommand(void);

/**
 * @brief  获取 USART1 接收字节缓冲区的指针
 * @retval 指向 tuner_rx_byte 的指针，供 HAL_UART_Receive_IT 使用
 */
uint8_t *Tuner_GetRxBytePtr(void);

/**
 * @brief  USART1 接收完成回调：存入字节并置位就绪标志
 * @param  byte  从 USART1 收到的字节
 * @note   在 HAL_UART_RxCpltCallback 中调用，不负责重新使能中断
 */
void Tuner_OnRxByte(uint8_t byte);

#ifdef __cplusplus
}
#endif

#endif /* __LLM_PID_TUNER_H__ */
