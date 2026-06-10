/**
 * ============================================================================
 * llm-pid-tuner.c - 基于 LLM 的 PID 自动调参系统 - STM32 固件端实现
 * ============================================================================
 *
 * 适配自: https://github.com/KINGSTON-115/llm-pid-tuner  (firmware.cpp)
 *
 * 功能：
 *   - 通过 USART1 以 CSV 格式上报电机速度环实时数据
 *   - 接收并解析上位机发来的 PID 参数 / 设定值 / 控制命令
 *   - 支持单电机独立调参与全局 PID 同步
 *
 * 串口协议：
 *   上报格式:  timestamp_ms,setpoint,input,pwm,error,p,i,d
 *   命令格式:
 *     PID Kp Ki Kd          — 设置全局 PID（纯数字）
 *     SET P:v I:v D:v       — 设置全局 PID（键值对）
 *     PIDA v v v            — 设置 MotorA 的 PID
 *     SETPOINT:v            — 设置全局目标转速
 *     SETA:v                — 设置 MotorA 目标转速
 *     TUNE X                — 切换监控电机 (A/B/C/D)
 *     START / STOP          — 控制 CSV 数据流
 *     STATUS                — 查询当前状态
 *     RESET                 — 恢复默认参数
 *
 * ============================================================================
 */

#include "llm-pid-tuner.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

/* ===========================================================================
 * 全局变量定义
 * ===========================================================================
 */

/* PID 参数（全局默认值，pid.h / motor.h 中已声明 extern） */
float kp = 1.0f;
float ki = 0.1f;
float kd = 0.05f;

/* 各电机目标转速 (rpm) */
float setpointA = 150.0f;
float setpointB = -150.0f;
float setpointC = -150.0f;
float setpointD = -150.0f;

/* 调参助手状态 */
char    tuner_motor    = 'A';  // 当前调参助手监控的电机
uint8_t stream_enabled = 0;    // 默认暂停 CSV，手动输入 START 才开始上报
uint8_t stream_tick    = 0;    // 上报速率计数器（每 5 tick 发一次）

/* 系统时间戳 (ms) — 由 TIM7 中断在 main.c 中递增 */
volatile uint32_t timestamp_ms = 0;

/* USART1 命令缓冲区 */
static char    cmd_buf[TUNER_SERIAL_BUFFER_SIZE];
static uint8_t cmd_len      = 0;
static uint8_t cmd_overflow = 0;

/* USART1 中断接收变量 */
static volatile uint8_t tuner_rx_byte  = 0;
static volatile uint8_t tuner_rx_ready = 0;

/* ===========================================================================
 * 静态辅助函数
 * ===========================================================================
 */

/* ---------------------------------------------------------------------------
 * 解析 PID 参数（兼容两种格式）
 *   键值格式:  "P:1.5 I:0.2 D:0.05"  或  "KP:1.5 KI:0.2 KD:0.05"
 *   纯数字格式: "1.5 0.2 0.05"
 * 返回 1 成功 / 0 失败
 * ---------------------------------------------------------------------------
 */
static int parse_pid_params(char *params, float *kp_out, float *ki_out,
                            float *kd_out)
{
    if (strchr(params, ':') != NULL)
    {
        /* 键值对格式 */
        char *p = strstr(params, "P:");
        if (!p) p = strstr(params, "KP:");
        if (p)  sscanf(p + (p[1] == ':' ? 2 : 3), "%f", kp_out);

        char *i = strstr(params, "I:");
        if (!i) i = strstr(params, "KI:");
        if (i)  sscanf(i + (i[1] == ':' ? 2 : 3), "%f", ki_out);

        char *d = strstr(params, "D:");
        if (!d) d = strstr(params, "KD:");
        if (d)  sscanf(d + (d[1] == ':' ? 2 : 3), "%f", kd_out);
        return 1;
    }
    else
    {
        /* 纯数字格式 */
        return (sscanf(params, "%f %f %f", kp_out, ki_out, kd_out) == 3);
    }
}

/* ---------------------------------------------------------------------------
 * 校验 PID 范围并应用到指定电机，返回 1 成功 / 0 失败
 * ---------------------------------------------------------------------------
 */
static int apply_pid_to_motor(Motor *motor, float new_kp, float new_ki,
                              float new_kd)
{
    const float KP_MAX = 100.0f, KI_MAX = 50.0f, KD_MAX = 50.0f;

    if (new_kp > 0 && new_kp <= KP_MAX &&
        new_ki >= 0 && new_ki <= KI_MAX &&
        new_kd >= 0 && new_kd <= KD_MAX)
    {
        motor->PidInit(motor, DELTA, 8400 - 1, 4200 - 1,
                       new_kp, new_ki, new_kd);
        return 1;
    }
    return 0;
}

/* ---------------------------------------------------------------------------
 * 解析 setpoint 值（支持 "SETX 150" 和 "SETX:150" 两种格式）
 * ---------------------------------------------------------------------------
 */
static int parse_setpoint(char *cmd, const char *prefix, float *sp_out)
{
    char *val = strchr(cmd, ':');
    if (val)
        return (sscanf(val + 1, "%f", sp_out) == 1);
    else
        return (sscanf(cmd + strlen(prefix), "%f", sp_out) == 1);
}

/* ---------------------------------------------------------------------------
 * 命令解析与执行
 * ---------------------------------------------------------------------------
 */
static void parse_command(char *cmd)
{
    /* 调试回显 */
    char echo[96];
    snprintf(echo, sizeof(echo), "# RX: [%s]\r\n", cmd);
    HAL_UART_Transmit(&huart1, (uint8_t *)echo, strlen(echo), 100);

    while (*cmd == ' ') cmd++;

    /* ====== 全局 PID（所有电机） ====== */
    if ((strncmp(cmd, "PID", 3) == 0
         && cmd[3] != 'A' && cmd[3] != 'B' && cmd[3] != 'C' && cmd[3] != 'D')
        || strncmp(cmd, "SET ", 4) == 0)
    {
        char *params = cmd + (cmd[0] == 'S' ? 4 : 3);
        while (*params == ' ') params++;

        float new_kp = kp, new_ki = ki, new_kd = kd;
        if (parse_pid_params(params, &new_kp, &new_ki, &new_kd))
        {
            int ok = apply_pid_to_motor(&MotorA, new_kp, new_ki, new_kd)
                   + apply_pid_to_motor(&MotorB, new_kp, new_ki, new_kd)
                   + apply_pid_to_motor(&MotorC, new_kp, new_ki, new_kd)
                   + apply_pid_to_motor(&MotorD, new_kp, new_ki, new_kd);
            if (ok > 0)
            {
                kp = new_kp; ki = new_ki; kd = new_kd;
                char ack[64];
                snprintf(ack, sizeof(ack),
                         "# PID Updated ALL: P=%.3f I=%.3f D=%.3f\r\n",
                         kp, ki, kd);
                HAL_UART_Transmit(&huart1, (uint8_t *)ack, strlen(ack), 100);
            }
            else
            {
                HAL_UART_Transmit(&huart1,
                    (uint8_t *)"# ERROR: PID bounds rejected\r\n", 30, 100);
            }
        }
        else
        {
            HAL_UART_Transmit(&huart1,
                (uint8_t *)"# ERROR: PID parse failed\r\n", 28, 100);
        }
    }
    /* ====== 单电机 PID：PIDA / PIDB / PIDC / PIDD ====== */
    else if (strncmp(cmd, "PIDA", 4) == 0 || strncmp(cmd, "PIDB", 4) == 0 ||
             strncmp(cmd, "PIDC", 4) == 0 || strncmp(cmd, "PIDD", 4) == 0)
    {
        Motor *target = NULL;
        char label = cmd[3];
        if (label == 'A')      target = &MotorA;
        else if (label == 'B') target = &MotorB;
        else if (label == 'C') target = &MotorC;
        else if (label == 'D') target = &MotorD;

        char *params = cmd + 4;
        while (*params == ' ') params++;

        float new_kp = kp, new_ki = ki, new_kd = kd;
        if (target
            && parse_pid_params(params, &new_kp, &new_ki, &new_kd))
        {
            if (apply_pid_to_motor(target, new_kp, new_ki, new_kd))
            {
                char ack[64];
                snprintf(ack, sizeof(ack),
                         "# PID Motor%c: P=%.3f I=%.3f D=%.3f\r\n",
                         label, new_kp, new_ki, new_kd);
                HAL_UART_Transmit(&huart1, (uint8_t *)ack, strlen(ack), 100);
            }
            else
            {
                HAL_UART_Transmit(&huart1,
                    (uint8_t *)"# ERROR: PID bounds rejected\r\n", 30, 100);
            }
        }
        else
        {
            HAL_UART_Transmit(&huart1,
                (uint8_t *)"# ERROR: PID motor parse failed\r\n", 33, 100);
        }
    }
    /* ====== 全局 Setpoint（所有电机） ====== */
    else if (strncmp(cmd, "SETPOINT", 8) == 0
             || strncmp(cmd, "SETALL", 6) == 0)
    {
        const char *prefix = (cmd[0] == 'S' && cmd[3] == 'A')
                             ? "SETALL" : "SETPOINT";
        float new_sp;
        if (parse_setpoint(cmd, prefix, &new_sp)
            && new_sp > 0 && new_sp <= 500.0f)
        {
            setpointA = setpointB = setpointC = setpointD = new_sp;
            char ack[64];
            snprintf(ack, sizeof(ack), "# Setpoint ALL: %.2f\r\n", new_sp);
            HAL_UART_Transmit(&huart1, (uint8_t *)ack, strlen(ack), 100);
        }
        else
        {
            HAL_UART_Transmit(&huart1,
                (uint8_t *)"# ERROR: Setpoint invalid\r\n", 27, 100);
        }
    }
    /* ====== 单电机 Setpoint：SETA / SETB / SETC / SETD ====== */
    else if (strncmp(cmd, "SETA", 4) == 0 || strncmp(cmd, "SETB", 4) == 0 ||
             strncmp(cmd, "SETC", 4) == 0 || strncmp(cmd, "SETD", 4) == 0)
    {
        char label = cmd[3];
        float new_sp;
        char prefix[5] = "SETX";
        prefix[3] = label;
        if (parse_setpoint(cmd, prefix, &new_sp)
            && new_sp > 0 && new_sp <= 500.0f)
        {
            if (label == 'A')      setpointA = new_sp;
            else if (label == 'B') setpointB = new_sp;
            else if (label == 'C') setpointC = new_sp;
            else if (label == 'D') setpointD = new_sp;

            char ack[64];
            snprintf(ack, sizeof(ack),
                     "# Setpoint Motor%c: %.2f\r\n", label, new_sp);
            HAL_UART_Transmit(&huart1, (uint8_t *)ack, strlen(ack), 100);
        }
        else
        {
            HAL_UART_Transmit(&huart1,
                (uint8_t *)"# ERROR: Setpoint invalid\r\n", 27, 100);
        }
    }
    /* ====== RESET ====== */
    else if (strcmp(cmd, "RESET") == 0)
    {
        kp = 1.0f; ki = 0.1f; kd = 0.05f;
        setpointA = setpointB = setpointC = setpointD = 150.0f;
        apply_pid_to_motor(&MotorA, kp, ki, kd);
        apply_pid_to_motor(&MotorB, kp, ki, kd);
        apply_pid_to_motor(&MotorC, kp, ki, kd);
        apply_pid_to_motor(&MotorD, kp, ki, kd);
        HAL_UART_Transmit(&huart1,
            (uint8_t *)"# System Reset\r\n", 17, 100);
    }
    /* ====== TUNE：切换调参助手监控的电机 ====== */
    else if (strncmp(cmd, "TUNE", 4) == 0)
    {
        char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        if (*arg >= 'A' && *arg <= 'D')
        {
            tuner_motor = *arg;
            char ack[32];
            snprintf(ack, sizeof(ack), "# Tuning Motor%c\r\n", tuner_motor);
            HAL_UART_Transmit(&huart1, (uint8_t *)ack, strlen(ack), 100);
        }
        else
        {
            HAL_UART_Transmit(&huart1,
                (uint8_t *)"# ERROR: TUNE A|B|C|D\r\n", 25, 100);
        }
    }
    /* ====== STOP / START：控制 CSV 数据流 ====== */
    else if (strcmp(cmd, "STOP") == 0)
    {
        stream_enabled = 0;
        HAL_UART_Transmit(&huart1,
            (uint8_t *)"# Stream STOPPED. Type START to resume.\r\n", 43, 100);
    }
    else if (strcmp(cmd, "START") == 0)
    {
        stream_enabled = 1;
        HAL_UART_Transmit(&huart1,
            (uint8_t *)"# Stream STARTED.\r\n", 20, 100);
    }
    /* ====== STATUS ====== */
    else if (strcmp(cmd, "STATUS") == 0)
    {
        char status[256];
        snprintf(status, sizeof(status),
                 "# STATUS:\r\n"
                 "#  Tuning: Motor%c | Global PID: Kp=%.3f Ki=%.3f Kd=%.3f\r\n"
                 "#  MotorA: Set=%.1f Now=%.1f Out=%.1f\r\n"
                 "#  MotorB: Set=%.1f Now=%.1f Out=%.1f\r\n"
                 "#  MotorC: Set=%.1f Now=%.1f Out=%.1f\r\n"
                 "#  MotorD: Set=%.1f Now=%.1f Out=%.1f\r\n",
                 tuner_motor, kp, ki, kd,
                 MotorA.speed_set, MotorA.speed_filter, MotorA.pid.out,
                 MotorB.speed_set, MotorB.speed_filter, MotorB.pid.out,
                 MotorC.speed_set, MotorC.speed_filter, MotorC.pid.out,
                 MotorD.speed_set, MotorD.speed_filter, MotorD.pid.out);
        HAL_UART_Transmit(&huart1, (uint8_t *)status, strlen(status), 100);
    }
}

/* ===========================================================================
 * 公共 API
 * ===========================================================================
 */

/**
 * @brief  初始化调参模块
 */
void Tuner_Init(void)
{
    char init_msg[] = "# STM32F407 PID Velocity Loop Ready\r\n";
    HAL_UART_Transmit(&huart1, (uint8_t *)init_msg, strlen(init_msg), 100);
}

/**
 * @brief  上报 CSV 数据给上位机
 * @note   降频发送：每 5 次调用发一次（50ms 间隔），给手动命令留出窗口
 */
void Tuner_SendData(void)
{
    if (!stream_enabled) return;

    /* 降频：每 5 个 tick 发一次 */
    stream_tick++;
    if (stream_tick < 5) return;
    stream_tick = 0;

    Motor *motor = NULL;
    float sp = 0;
    switch (tuner_motor)
    {
        case 'A': motor = &MotorA; sp = setpointA; break;
        case 'B': motor = &MotorB; sp = setpointB; break;
        case 'C': motor = &MotorC; sp = setpointC; break;
        case 'D': motor = &MotorD; sp = setpointD; break;
        default:  motor = &MotorA; sp = setpointA; break;
    }

    float error1 = sp - motor->speed_filter;
    char msg[128];
    int len = snprintf(msg, sizeof(msg),
            "%lu,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f\r\n",
            timestamp_ms, sp, motor->speed_filter, motor->pid.out,
            error1, motor->pid.kp, motor->pid.ki, motor->pid.kd);
    if (len > 0 && len < (int)sizeof(msg))
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)msg, len, 50);
    }
}

/**
 * @brief  处理上位机通过 USART1 发来的串口命令
 * @note   由 TIM7 回调周期性调用，一次处理一个已就绪的字节
 */
void Tuner_ProcessCommand(void)
{
    if (!tuner_rx_ready)
        return;

    uint8_t c = tuner_rx_byte;
    tuner_rx_ready = 0;

    if (c == '\r' || c == '\n')
    {
        if (cmd_len > 0)
        {
            cmd_buf[cmd_len] = '\0';
            parse_command(cmd_buf);
            cmd_len = 0;
        }
    }
    else if (cmd_len < sizeof(cmd_buf) - 1)
    {
        cmd_buf[cmd_len++] = c;
    }
    else
    {
        /* 缓冲区溢出，清空 */
        cmd_len = 0;
        cmd_overflow = 1;
    }
}

/**
 * @brief  获取 USART1 接收字节缓冲区的指针
 */
uint8_t *Tuner_GetRxBytePtr(void)
{
    return (uint8_t *)&tuner_rx_byte;
}

/**
 * @brief  USART1 接收完成回调
 */
void Tuner_OnRxByte(uint8_t byte)
{
    tuner_rx_byte  = byte;
    tuner_rx_ready = 1;
}
