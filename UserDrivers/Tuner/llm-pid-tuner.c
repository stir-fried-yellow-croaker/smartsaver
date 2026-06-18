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
 *     PID Kp Ki Kd          — 设置当前电机 PID（跟随 TUNE，默认 MotorA）
 *     PIDALL Kp Ki Kd       — 设置全部四个电机 PID（显式同步）
 *     SET P:v I:v D:v       — 设置当前电机 PID（键值对）
 *     PIDA v v v            — 设置 MotorA 的 PID（同 PID + TUNE A）
 *     SETPOINT:v            — 设置当前电机目标转速（跟随 TUNE）
 *     SETALL:v              — 设置全部四个电机目标转速
 *     SETA:v                — 设置 MotorA 目标转速
 *     TUNE X                — 切换监控电机 (A/B/C/D)
 *     START / STOP          — 控制 CSV 数据流
 *     STATUS                — 查询当前状态
 *     RESET                 — 恢复默认参数
 *
 * 架构说明：
 *   - RX FIFO 解耦：USART 中断 → fifo_push → TIM7 中断 → fifo_pop → 命令解析
 *   - 消除单字节缓冲区的竞态条件，不再丢字节
 *
 * ============================================================================
 */

#include "llm-pid-tuner.h"
#include "visual_track.h"
#include "mpu6050.h"
#include "usart.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ===========================================================================
 * 外部引用 — main.c 状态机变量
 * ===========================================================================
 */
extern uint16_t state; /* 小车工作状态 (定义在 main.c) */
extern BLOG blog;      /* K230 色块数据 (定义在 main.c) */
extern float  remote_vx;  /* 遥控模式：前进速度 (定义在 main.c) */
extern float  remote_wz;  /* 遥控模式：角速度 (定义在 main.c) */

/* ===========================================================================
 * 全局变量定义
 * ===========================================================================
 */

/* PID 参数（全局默认值，pid.h / motor.h 中已声明 extern） */
float kp = 50.0f;
float ki = 15.f;
float kd = 0.0f;

// 电机目标转速统一通过 MotorX.speed_set 管理；

/* 调参助手状态 */
char tuner_motor = 'D';     // 当前调参助手监控的电机（默认 MotorA，TUNE V 切换视觉追踪）
uint8_t stream_enabled = 1; // 上电即开始上报 CSV，无需手动 START
uint8_t stream_tick = 0;    // 上报速率计数器（每 5 tick 发一次）

/* 系统时间戳 (ms) — 由 TIM7 中断在 main.c 中递增 */
volatile uint64_t timestamp_ms = 0;

/* ===========================================================================
 * USART1 中断接收 — HAL 专用缓冲（HAL 直接写入，不要复用）
 * ===========================================================================
 */
static volatile uint8_t hal_rx_byte = 0; // HAL_UART_Receive_IT 写入目标

/* ===========================================================================
 * RX 环形 FIFO — 解耦 USART ISR 和 TIM7 命令处理
 * ===========================================================================
 */
#define RX_FIFO_SIZE 64 // 必须是 2 的幂
#define RX_FIFO_MASK (RX_FIFO_SIZE - 1)

static volatile uint8_t rx_fifo[RX_FIFO_SIZE];
static volatile uint8_t rx_fifo_head = 0; // USART ISR 写入位置
static volatile uint8_t rx_fifo_tail = 0; // TIM7 ISR 读取位置
static volatile uint8_t rx_fifo_cnt = 0;  // 当前 FIFO 中的字节数
static volatile uint8_t rx_overrun = 0;   // FIFO 溢出计数（调试用）

/* ===========================================================================
 * 命令行缓冲区
 * =========================================================================== */
static char cmd_buf[TUNER_SERIAL_BUFFER_SIZE];
static uint8_t cmd_len = 0;

/* ===========================================================================
 * 内部辅助：发送字符串（减少 HAL_UART_Transmit 样板代码）
 * ===========================================================================
 */
static void send_str(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, strlen(s), 100);
}

/* ---------------------------------------------------------------------------
 * 发送格式化字符串（栈上 snprintf 后发出）
 * ---------------------------------------------------------------------------
 */
static void send_fmt(const char *fmt, ...)
{
    char buf[128];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (len > 0 && len < (int)sizeof(buf))
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 100);
    }
}

/* ===========================================================================
 * 静态辅助函数
 * =========================================================================== */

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
        if (!p)
            p = strstr(params, "KP:");
        if (p)
            sscanf(p + (p[1] == ':' ? 2 : 3), "%f", kp_out);

        char *i = strstr(params, "I:");
        if (!i)
            i = strstr(params, "KI:");
        if (i)
            sscanf(i + (i[1] == ':' ? 2 : 3), "%f", ki_out);

        char *d = strstr(params, "D:");
        if (!d)
            d = strstr(params, "KD:");
        if (d)
            sscanf(d + (d[1] == ':' ? 2 : 3), "%f", kd_out);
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
    {
        char echo[96];
        snprintf(echo, sizeof(echo), "# RX: [%s]\r\n", cmd);
        send_str(echo);
    }

    while (*cmd == ' ')
        cmd++;

    /* ====== PIDALL：显式设置全部四个电机 ====== */
    if (strncmp(cmd, "PIDALL", 6) == 0)
    {
        char *params = cmd + 6;
        while (*params == ' ')
            params++;

        float new_kp = kp, new_ki = ki, new_kd = kd;
        if (parse_pid_params(params, &new_kp, &new_ki, &new_kd))
        {
            int ok = apply_pid_to_motor(&MotorA, new_kp, new_ki, new_kd) + apply_pid_to_motor(&MotorB, new_kp, new_ki, new_kd) + apply_pid_to_motor(&MotorC, new_kp, new_ki, new_kd) + apply_pid_to_motor(&MotorD, new_kp, new_ki, new_kd);
            if (ok > 0)
            {
                kp = new_kp;
                ki = new_ki;
                kd = new_kd;
                send_fmt("# PID Updated ALL: P=%.3f I=%.3f D=%.3f\r\n",
                         kp, ki, kd);
            }
            else
            {
                send_str("# ERROR: PID bounds rejected\r\n");
            }
        }
        else
        {
            send_str("# ERROR: PID parse failed\r\n");
        }
    }
    /* ====== PID / SET：仅作用于当前调参对象（跟随 TUNE） ====== */
    else if ((strncmp(cmd, "PID", 3) == 0 && cmd[3] != 'A' && cmd[3] != 'B' && cmd[3] != 'C' && cmd[3] != 'D') || strncmp(cmd, "SET ", 4) == 0)
    {
        char *params = cmd + (cmd[0] == 'S' ? 4 : 3);
        while (*params == ' ')
            params++;

        /* ---- 视觉追踪 PID（TUNE V） ---- */
        if (tuner_motor == 'V')
        {
            float new_kp = v_p, new_ki = v_i, new_kd = v_d;
            if (parse_pid_params(params, &new_kp, &new_ki, &new_kd))
            {
                const float KP_MAX = 200.0f, KI_MAX = 100.0f, KD_MAX = 100.0f;
                if (new_kp > 0 && new_kp <= KP_MAX &&
                    new_ki >= 0 && new_ki <= KI_MAX &&
                    new_kd >= 0 && new_kd <= KD_MAX)
                {
                    v_p = new_kp;
                    v_i = new_ki;
                    v_d = new_kd;
                    /* 直接写字段而非 PID_Init，避免 memset 与主循环
                     * VisualTrack_Update() 中的 PID_Calc 发生竞争 */
                    g_vtrack.pid.kp = v_p;
                    g_vtrack.pid.ki = v_i;
                    g_vtrack.pid.kd = v_d;
                    g_vtrack.pid.max_out = VISUAL_WZ_MAX;
                    g_vtrack.pid.max_iout = VISUAL_WZ_MAX_IOUT;
                    g_vtrack.pid.mode = POSITION;
                    g_vtrack.pid.Iout = 0.0f; /* 参数变更时清零积分 */
                    send_fmt("# PID Visual: P=%.3f I=%.3f D=%.3f\r\n",
                             v_p, v_i, v_d);
                }
                else
                {
                    send_str("# ERROR: Visual PID bounds rejected (Kp<=200 Ki<=100 Kd<=100)\r\n");
                }
            }
            else
            {
                send_str("# ERROR: PID parse failed\r\n");
            }
        }
        /* ---- 电机速度环 PID（原有逻辑） ---- */
        else
        {
            /* 确定目标电机 */
            Motor *target = NULL;
            switch (tuner_motor)
            {
            case 'A':
                target = &MotorA;
                break;
            case 'B':
                target = &MotorB;
                break;
            case 'C':
                target = &MotorC;
                break;
            case 'D':
                target = &MotorD;
                break;
            default:
                target = &MotorA;
                break;
            }

            float new_kp = kp, new_ki = ki, new_kd = kd;
            if (parse_pid_params(params, &new_kp, &new_ki, &new_kd))
            {
                if (apply_pid_to_motor(target, new_kp, new_ki, new_kd))
                {
                    send_fmt("# PID Motor%c: P=%.3f I=%.3f D=%.3f\r\n",
                             tuner_motor, new_kp, new_ki, new_kd);
                }
                else
                {
                    send_str("# ERROR: PID bounds rejected\r\n");
                }
            }
            else
            {
                send_str("# ERROR: PID parse failed\r\n");
            }
        }
    }
    /* ====== 单电机 PID：PIDA / PIDB / PIDC / PIDD ====== */
    else if (strncmp(cmd, "PIDA", 4) == 0 || strncmp(cmd, "PIDB", 4) == 0 ||
             strncmp(cmd, "PIDC", 4) == 0 || strncmp(cmd, "PIDD", 4) == 0)
    {
        Motor *target = NULL;
        char label = cmd[3];
        if (label == 'A')
            target = &MotorA;
        else if (label == 'B')
            target = &MotorB;
        else if (label == 'C')
            target = &MotorC;
        else if (label == 'D')
            target = &MotorD;

        char *params = cmd + 4;
        while (*params == ' ')
            params++;

        float new_kp = kp, new_ki = ki, new_kd = kd;
        if (target && parse_pid_params(params, &new_kp, &new_ki, &new_kd))
        {
            if (apply_pid_to_motor(target, new_kp, new_ki, new_kd))
            {
                send_fmt("# PID Motor%c: P=%.3f I=%.3f D=%.3f\r\n",
                         label, new_kp, new_ki, new_kd);
            }
            else
            {
                send_str("# ERROR: PID bounds rejected\r\n");
            }
        }
        else
        {
            send_str("# ERROR: PID motor parse failed\r\n");
        }
    }
    /* ====== SETALL：显式设置全部四个电机目标转速 ====== */
    else if (strncmp(cmd, "SETALL", 6) == 0)
    {
        float new_sp;
        if (parse_setpoint(cmd, "SETALL", &new_sp) && new_sp > 0 && new_sp <= 500.0f)
        {
            MotorA.speed_set = MotorB.speed_set = MotorC.speed_set = MotorD.speed_set = new_sp;
            send_fmt("# Setpoint ALL: %.2f\r\n", new_sp);
        }
        else
        {
            send_str("# ERROR: Setpoint invalid\r\n");
        }
    }
    /* ====== SETPOINT：仅作用于当前调参对象（跟随 TUNE） ====== */
    else if (strncmp(cmd, "SETPOINT", 8) == 0)
    {
        float new_sp;
        if (parse_setpoint(cmd, "SETPOINT", &new_sp) && new_sp > 0 && new_sp <= 500.0f)
        {
            /* ---- 视觉追踪前进速度（TUNE V） ---- */
            if (tuner_motor == 'V')
            {
                g_vtrack.output_vx = new_sp;
                send_fmt("# Visual VX: %.2f\r\n", new_sp);
            }
            else
            {
                switch (tuner_motor)
                {
                case 'A':
                    MotorA.speed_set = new_sp;
                    break;
                case 'B':
                    MotorB.speed_set = new_sp;
                    break;
                case 'C':
                    MotorC.speed_set = new_sp;
                    break;
                case 'D':
                    MotorD.speed_set = new_sp;
                    break;
                default:
                    MotorA.speed_set = new_sp;
                    break;
                }
                send_fmt("# Setpoint Motor%c: %.2f\r\n", tuner_motor, new_sp);
            }
        }
        else
        {
            send_str("# ERROR: Setpoint invalid\r\n");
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
        if (parse_setpoint(cmd, prefix, &new_sp) && new_sp > 0 && new_sp <= 500.0f)
        {
            if (label == 'A')
                MotorA.speed_set = new_sp;
            else if (label == 'B')
                MotorB.speed_set = new_sp;
            else if (label == 'C')
                MotorC.speed_set = new_sp;
            else if (label == 'D')
                MotorD.speed_set = new_sp;

            send_fmt("# Setpoint Motor%c: %.2f\r\n", label, new_sp);
        }
        else
        {
            send_str("# ERROR: Setpoint invalid\r\n");
        }
    }
    /* ====== RESET ====== */
    else if (strcmp(cmd, "RESET") == 0)
    {
        /* 电机速度环 PID */
        kp = 1.0f;
        ki = 0.1f;
        kd = 0.05f;
        MotorA.speed_set = MotorB.speed_set = MotorC.speed_set = MotorD.speed_set = 150.0f;
        apply_pid_to_motor(&MotorA, kp, ki, kd);
        apply_pid_to_motor(&MotorB, kp, ki, kd);
        apply_pid_to_motor(&MotorC, kp, ki, kd);
        apply_pid_to_motor(&MotorD, kp, ki, kd);
        /* 视觉追踪外环 PID */
        v_p = 1.0f; /* 像素 PID 比例，满偏 320px → ~320rpm */
        v_i = 0.2f; /* 积分 */
        v_d = 0.0f;
        g_vtrack.pid.kp = v_p;
        g_vtrack.pid.ki = v_i;
        g_vtrack.pid.kd = v_d;
        g_vtrack.pid.max_out = VISUAL_WZ_MAX;
        g_vtrack.pid.max_iout = VISUAL_WZ_MAX_IOUT;
        g_vtrack.pid.mode = POSITION;
        g_vtrack.pid.Iout = 0.0f; /* 参数变更时清零积分 */
        g_vtrack.output_vx = VISUAL_VX_DEFAULT;
        send_str("# System Reset (Motor + Visual PID)\r\n");
    }
    /* ====== TUNE：切换调参助手监控的电机 / 视觉追踪 ====== */
    else if (strncmp(cmd, "TUNE", 4) == 0)
    {
        char *arg = cmd + 4;
        while (*arg == ' ')
            arg++;
        if ((*arg >= 'A' && *arg <= 'D') || *arg == 'V')
        {
            tuner_motor = *arg;
            if (tuner_motor == 'V')
                send_str("# Tuning Visual Tracking PID\r\n");
            else
                send_fmt("# Tuning Motor%c\r\n", tuner_motor);
        }
        else
        {
            send_str("# ERROR: TUNE A|B|C|D|V\r\n");
        }
    }
    /* ====== STOP / START：控制 CSV 数据流 ====== */
    else if (strcmp(cmd, "STOP") == 0)
    {
        stream_enabled = 0;
        send_str("# Stream STOPPED. Type START to resume.\r\n");
    }
    else if (strcmp(cmd, "START") == 0)
    {
        stream_enabled = 1;
        send_str("# Stream STARTED.\r\n");
    }
    /* ====== S：启动状态机 ====== */
    else if (strcmp(cmd, "S") == 0)
    {
        if (state == 0) /* STATE_IDLE */
        {
            state = 1; /* STATE_SPIN_SEARCH */
            send_str("# State machine STARTED → SPIN_SEARCH\r\n");
        }
        else
        {
            send_str("# Already running\r\n");
        }
    }
    /* ====== HALT：紧急停车 ====== */
    else if (strcmp(cmd, "HALT") == 0)
    {
        state = 0; /* STATE_IDLE */
        MotorA.speed_set = 0;
        MotorB.speed_set = 0;
        MotorC.speed_set = 0;
        MotorD.speed_set = 0;
        send_str("# HALT: All motors stopped, back to IDLE\r\n");
    }
    /* ====== STATE：查询当前状态 ====== */
    else if (strcmp(cmd, "STATE") == 0)
    {
        const char *name;
        switch (state)
        {
        case 0:
            name = "IDLE";
            break;
        case 1:
            name = "SPIN_SEARCH";
            break;
        case 2:
            name = "TRACK";
            break;
        case 3:
            name = "STOP_MONITOR";
            break;
        case 6:
            name = "REMOTE";
            break;
        default:
            name = "UNKNOWN";
            break;
        }
        int blob_valid = (blog.data[2] > 0 && blog.data[3] > 0);
        int blob_area = blob_valid ? (blog.data[2] * blog.data[3]) : 0;
        if (state == 6)
            send_fmt("# State: %s (val=%u) VX:%.0f WZ:%.0f Gz:%.1f °/s\r\n",
                     name, state, remote_vx, remote_wz, mpu_data.Gz);
        else
            send_fmt("# State: %s (val=%u) Blob: valid=%d area=%d  Gz=%.1f °/s\r\n",
                     name, state, blob_valid, blob_area, mpu_data.Gz);
    }
    /* ====== r：进入遥控模式 ====== */
    else if (strcmp(cmd, "r") == 0)
    {
        state = 6; /* STATE_REMOTE */
        remote_vx = 0.0f;
        remote_wz = 0.0f;
        send_str("# REMOTE mode engaged. WASD to drive, HALT to exit.\r\n");
    }
    /* ====== w：遥控前进加速 ====== */
    else if (strcmp(cmd, "w") == 0)
    {
        if (state == 6)
        {
            remote_vx += 100.0f;
            if (remote_vx > 100.0f)
                remote_vx = 100.0f;
            send_fmt("# VX:%.0f WZ:%.0f\r\n", remote_vx, remote_wz);
        }
    }
    /* ====== a：遥控逆时针旋转加速 ====== */
    else if (strcmp(cmd, "a") == 0)
    {
        if (state == 6)
        {
            remote_wz += 100.0f;
            if (remote_wz > 100.0f)
                remote_wz = 100.0f;
            send_fmt("# VX:%.0f WZ:%.0f\r\n", remote_vx, remote_wz);
        }
    }
    /* ====== s：遥控后退减速 ====== */
    else if (strcmp(cmd, "s") == 0)
    {
        if (state == 6)
        {
            remote_vx -= 100.0f;
            if (remote_vx < -100.0f)
                remote_vx = -100.0f;
            send_fmt("# VX:%.0f WZ:%.0f\r\n", remote_vx, remote_wz);
        }
    }
    /* ====== d：遥控顺时针旋转减速 ====== */
    else if (strcmp(cmd, "d") == 0)
    {
        if (state == 6)
        {
            remote_wz -= 100.0f;
            if (remote_wz < -100.0f)
                remote_wz = -100.0f;
            send_fmt("# VX:%.0f WZ:%.0f\r\n", remote_vx, remote_wz);
        }
    }
    /* ====== GYRO：输出陀螺仪实时数据 ====== */
    else if (strcmp(cmd, "GYRO") == 0)
    {
        send_fmt("# Gyro: Gx=%.1f Gy=%.1f Gz=%.1f °/s  Roll=%.1f Pitch=%.1f °  Temp=%.1f °C\r\n",
                 mpu_data.Gx, mpu_data.Gy, mpu_data.Gz,
                 mpu_data.Roll, mpu_data.Pitch, mpu_data.Temperature);
    }
    /* ====== STATUS ====== */
    {
        if (tuner_motor == 'V')
        {
            send_fmt(
                "# STATUS:\r\n"
                "#  Tuning: Visual Tracking PID\r\n"
                "#  KP=%.3f KI=%.3f KD=%.3f\r\n"
                "#  Error: px=%d norm=%.3f  WZ=%.2f  VX=%.2f\r\n"
                "#  Blob: x=%d y=%d w=%d h=%d valid=%d\r\n"
                "#  Enabled: %d  Fresh: %d\r\n"
                "#  Motor speed_set: A=%.1f B=%.1f C=%.1f D=%.1f\r\n"
                "#  FIFO: rx_overrun=%u\r\n",
                v_p, v_i, v_d,
                (int)g_vtrack.error_px, g_vtrack.error_norm,
                g_vtrack.output_wz, g_vtrack.output_vx,
                g_vtrack.blob_x, g_vtrack.blob_y,
                g_vtrack.blob_w, g_vtrack.blob_h, g_vtrack.blob_valid,
                g_vtrack.enabled, VisualTrack_BlobIsFresh(),
                MotorA.speed_set, MotorB.speed_set, MotorC.speed_set, MotorD.speed_set,
                rx_overrun);
        }
        else
        {
            send_fmt(
                "# STATUS:\r\n"
                "#  Tuning: Motor%c | P=%.3f I=%.3f D=%.3f\r\n"
                "#  A: Set=%.1f Now=%.1f Out=%.1f\r\n"
                "#  B: Set=%.1f Now=%.1f Out=%.1f\r\n"
                "#  C: Set=%.1f Now=%.1f Out=%.1f\r\n"
                "#  D: Set=%.1f Now=%.1f Out=%.1f\r\n"
                "#  FIFO: rx_overrun=%u\r\n",
                tuner_motor, kp, ki, kd,
                MotorA.speed_set, MotorA.speed_filter, MotorA.pid.out,
                MotorB.speed_set, MotorB.speed_filter, MotorB.pid.out,
                MotorC.speed_set, MotorC.speed_filter, MotorC.pid.out,
                MotorD.speed_set, MotorD.speed_filter, MotorD.pid.out,
                rx_overrun);
        }
    }
}

/* ===========================================================================
 * 公共 API
 * =========================================================================== */

/**
 * @brief  初始化调参模块，发送就绪消息
 */
void Tuner_Init(void)
{
    send_str("# STM32F407 PID Velocity Loop Ready\r\n");
}

/**
 * @brief  上报 CSV 数据给上位机
 * @note   降频发送：每 5 次调用发一次（50ms 间隔），给手动命令留出窗口
 */
void Tuner_SendData(void)
{
    if (!stream_enabled)
        return;

    /* 降频：每 2 个主循环 tick 发一次（~40ms，原 ISR 50ms 等效） */
    stream_tick++;
    if (stream_tick < 2)
        return;
    stream_tick = 0;

    char msg[128];
    int len;

    if (tuner_motor == 'V')
    {
        /* ---- 视觉追踪 CSV 格式（像素PID，PID_Calc(set=320, now=blob_center_x)）---- */
        /* timestamp_ms, setpoint, input,           pwm,        error,      p, i, d  */
        len = snprintf(msg, sizeof(msg),
                       "%llu,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f\r\n",
                       timestamp_ms,
                       (float)IMG_CENTER_X,    // setpoint: 目标像素位置 = 320
                       g_vtrack.blob_center_x, // input:   色块当前中心X
                       g_vtrack.output_wz,     // pwm:     PID输出角速度 rpm
                       g_vtrack.error_px,      // error:   像素误差
                       g_vtrack.pid.kp,        // p
                       g_vtrack.pid.ki,        // i
                       g_vtrack.pid.kd);       // d
    }
    else
    {
        /* ---- 电机速度环 CSV 格式（原有逻辑） ---- */
        Motor *motor = NULL;
        switch (tuner_motor)
        {
        case 'A':
            motor = &MotorA;
            break;
        case 'B':
            motor = &MotorB;
            break;
        case 'C':
            motor = &MotorC;
            break;
        case 'D':
            motor = &MotorD;
            break;
        default:
            motor = &MotorA;
            break;
        }

        float error1 = motor->speed_set - motor->speed_filter;
        len = snprintf(msg, sizeof(msg),
                       "%llu,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f\r\n",
                       timestamp_ms,
                       motor->speed_set,
                       motor->speed_filter,
                       motor->pid.out,
                       error1,
                       motor->pid.kp,
                       motor->pid.ki,
                       motor->pid.kd);
    }

    if (len > 0 && len < (int)sizeof(msg))
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)msg, len, 50);
    }
}

/**
 * @brief  处理上位机通过 USART1 发来的串口命令
 * @note   由 TIM7 回调周期性调用，每次排空 RX FIFO 中所有字节
 */
void Tuner_ProcessCommand(void)
{
    /* 排空 FIFO — 可能在一个 TIM7 周期内到达了多个字节 */
    while (rx_fifo_cnt > 0)
    {
        uint8_t c = rx_fifo[rx_fifo_tail];
        rx_fifo_tail = (rx_fifo_tail + 1) & RX_FIFO_MASK;
        rx_fifo_cnt--;

        if (c == '\r' || c == '\n')
        {
            if (cmd_len > 0)
            {
                cmd_buf[cmd_len] = '\0';
                parse_command(cmd_buf);
                cmd_len = 0;
            }
        }
        else if (cmd_len < (uint8_t)(sizeof(cmd_buf) - 1))
        {
            cmd_buf[cmd_len++] = c;
        }
        else
        {
            /* 命令行溢出，丢弃 */
            cmd_len = 0;
        }
    }
}

/**
 * @brief  获取 USART1 HAL 接收缓冲区的指针
 * @retval 指向 hal_rx_byte 的指针，专供 HAL_UART_Receive_IT 使用
 */
uint8_t *Tuner_GetRxBytePtr(void)
{
    return (uint8_t *)&hal_rx_byte;
}

/**
 * @brief  USART1 接收完成回调：将字节推入 RX FIFO
 * @param  byte  从 USART1 收到的字节
 * @note   在 HAL_UART_RxCpltCallback 中调用（USART 中断上下文）
 */
void Tuner_OnRxByte(uint8_t byte)
{
    if (rx_fifo_cnt < RX_FIFO_SIZE)
    {
        rx_fifo[rx_fifo_head] = byte;
        rx_fifo_head = (rx_fifo_head + 1) & RX_FIFO_MASK;
        rx_fifo_cnt++;
    }
    else
    {
        /* FIFO 已满 — 丢弃最旧的字节，计入溢出 */
        rx_fifo_tail = (rx_fifo_tail + 1) & RX_FIFO_MASK;
        rx_fifo[rx_fifo_head] = byte;
        rx_fifo_head = (rx_fifo_head + 1) & RX_FIFO_MASK;
        rx_overrun++;
    }
}
