/**
 * ============================================================================
 * visual_track.c - 视觉色块追踪外环PID模块 实现
 * ============================================================================
 */

#include "visual_track.h"
#include "llm-pid-tuner.h"
#include <string.h>

/* ===========================================================================
 * 全局变量定义
 * ===========================================================================
 */

/* 外环 PID 参数（独立于电机速度环 kp/ki/kd，后者在 llm-pid-tuner.c 定义） */
float v_p = 1.0f; /* 位置环比例系数 */
float v_i = 0.2f; /* 位置环积分系数 */
float v_d = 0.0f; /* 位置环微分系数 */

/* 视觉追踪全局状态 */
VisualTrack g_vtrack;

/* ===========================================================================
 * 内部辅助函数
 * ===========================================================================
 */

/**
 * @brief  将数值按步长缓降至零
 */
static float ramp_to_zero(float val, float step)
{
    if (val > 0.0f)
    {
        val -= step;
        if (val < 0.0f)
            val = 0.0f;
    }
    else if (val < 0.0f)
    {
        val += step;
        if (val > 0.0f)
            val = 0.0f;
    }
    return val;
}

/* ===========================================================================
 * 公共 API
 * ===========================================================================
 */

/**
 * @brief  初始化视觉追踪外环 PID
 */
void VisualTrack_Init()
{
    memset(&g_vtrack, 0, sizeof(g_vtrack));

    /* 外环使用位置式 PID：误差是绝对像素偏移，直接映射为角速度
     * 注意：必须用 POSITION 而非 DELTA——色块静止偏移时 P 项应持续输出，
     * DELTA 的 P 项只响应误差变化量，恒定偏置下 P=0，仅靠 I 项积累太慢 */
    PID_Init(&g_vtrack.pid, POSITION,
             VISUAL_WZ_MAX, VISUAL_WZ_MAX_IOUT,
             v_p, v_i, v_d);

    g_vtrack.enabled = 1; /* 默认使能 */
    g_vtrack.target_wz = 0.0f;
    g_vtrack.output_vx = VISUAL_VX_DEFAULT;
    g_vtrack.last_blob_ms = 0;
    g_vtrack.blob_valid = 0;
}

/**
 * @brief  执行一次视觉追踪外环 PID 计算
 */
void VisualTrack_Update(void)
{
    if (!g_vtrack.enabled)
        return;

    /* ---- 1. 读取 K230 发来的色块数据 ---- */
    /* blog.data[0]=x, [1]=y, [2]=w, [3]=h（左上角坐标 + 宽高） */
    g_vtrack.blob_x = blog.data[0];
    g_vtrack.blob_y = blog.data[1];
    g_vtrack.blob_w = blog.data[2];
    g_vtrack.blob_h = blog.data[3];
    g_vtrack.blob_center_x = (float)blog.data[4];
    g_vtrack.blob_center_y = (float)blog.data[5];

    /* 有效色块判定：宽高均 > 0 */
    g_vtrack.blob_valid = (g_vtrack.blob_w > 0 && g_vtrack.blob_h > 0);

    if (g_vtrack.blob_valid)
    {
        /* ---- 2. 计算归一化误差 ---- */
        g_vtrack.error_px = (float)(IMG_CENTER_X - g_vtrack.blob_center_x);
        g_vtrack.error_norm = g_vtrack.error_px / (float)IMG_HALF_W;
        // 开环，测试用
        //  if (g_vtrack.error_px>0.4)
        //  {
        //      Motor_Driver(&MotorA, -2100.f);
        //      Motor_Driver(&MotorB, 2100.f);
        //      Motor_Driver(&MotorC, 2100.f);
        //      Motor_Driver(&MotorD, 2100.f);
        //  }
        //  else if (g_vtrack.error_px < (-0.4))
        //  {
        //      Motor_Driver(&MotorA, 2100.f);
        //      Motor_Driver(&MotorB, -2100.f);
        //      Motor_Driver(&MotorC, -2100.f);
        //      Motor_Driver(&MotorD, -2100.f);
        //  }
        //  else
        //  {
        //      Motor_Driver(&MotorA, 0);
        //      Motor_Driver(&MotorB, 0);
        //      Motor_Driver(&MotorC, 0);
        //      Motor_Driver(&MotorD, 0);
        //  }

        /* ---- 3. 外环 POSITION 式 PID（像素值，set=320, now=blob_center_x）---- */
        g_vtrack.output_wz = PID_Calc(&g_vtrack.pid, g_vtrack.blob_center_x,
                                      (float)IMG_CENTER_X);

        /* 更新时间戳 */
        g_vtrack.last_blob_ms = timestamp_ms;
    }
    else
    {
        /* ---- 4. 色块丢失：超时处理 ---- */
        if (!VisualTrack_BlobIsFresh())
        {
            /* 超时：缓降 wz 并清零积分（防积分饱和） */
            g_vtrack.output_wz = ramp_to_zero(g_vtrack.output_wz, 5.0f);
            // g_vtrack.pid.Iout = 0.0f;
            // MotorA.speed_set = 0.0f;
            // MotorB.speed_set = 0.0f;
            // MotorC.speed_set = 0.0f;
            // MotorD.speed_set = 0.0f;
            Motor_Driver(&MotorA, 0);
            Motor_Driver(&MotorB, 0);
            Motor_Driver(&MotorC, 0);
            Motor_Driver(&MotorD, 0);
            return;
        }
        /* 未超时：保持上一次输出 */
    }

    /* ---- 5. 差速分配 ---- */
    SpeedDistribution(g_vtrack.output_wz, g_vtrack.output_vx);
}

/**
 * @brief  检查色块数据是否在超时窗口内
 */
uint8_t VisualTrack_BlobIsFresh(void)
{
    return ((timestamp_ms - g_vtrack.last_blob_ms) < BLOB_TIMEOUT_MS);
}

/**
 * @brief  差速驱动：将 wz/vx 分解到四个电机的 speed_set
 *
 * 轮组布局（参考 Init_All_Motors / motor.c）：
 *   MotorA = 左前（TIM3, CH2）  MotorB = 右前（TIM4, CH3）
 *   MotorC = 左后（TIM1, CH1）  MotorD = 右后（TIM8, CH4）
 *
 * 差速公式：
 *   left  =  vx + wz
 *   right =  vx - wz
 *
 * 符号约定（需实车验证）：
 *   当前默认 setpointA=+100, setpointB=+100, setpointC=-100, setpointD=+100
 *   推测 MotorC 正向为反转。这里统一用 left_speed / right_speed
 *   并沿用原有的符号模式。
 *
 *   ⚠️ 首次使用时用小 wz（~10 rpm）测试方向是否正确，
 *      如果方向反了，交换 A/B/C/D 的正负号。
 */
void SpeedDistribution(float wz, float vx)
{
    const float MAX_SPEED = 150.0f;

    float left_speed = vx + wz;
    float right_speed = vx - wz;

    /* 限幅 */
    if (left_speed > MAX_SPEED)
        left_speed = MAX_SPEED;
    if (left_speed < -MAX_SPEED)
        left_speed = -MAX_SPEED;
    if (right_speed > MAX_SPEED)
        right_speed = MAX_SPEED;
    if (right_speed < -MAX_SPEED)
        right_speed = -MAX_SPEED;

    /*
     * 写入全局 setpoint 变量（llm-pid-tuner.c 定义）。
     * TIM7 ISR 下一 tick 读取 MotorX.speed_set 时生效。
     *
     * 符号逻辑沿用原有 SpeedCal() 的思路：
     *   MotorA.speed =  wz;  MotorB.speed = -wz;
     *   MotorC.speed =  wz;  MotorD.speed = -wz;
     *
     * 即：MotorB 和 MotorD 取反。
     *
     * 对于 vx 分量：沿用原始 setpoint 的符号约定
     *   setpointA=+100（正=前进）, setpointB=+100（正=前进）
     *   setpointC=-100（负=前进）, setpointD=+100（正=前进）
     *
     * 总结：
     *   MotorA.speed_set =  vx + wz    (左前)
     *   MotorB.speed_set =  vx - wz    (右前 — 因为 right_speed sign 被抵消？)
     *
     *   让我们重新推导。原始 SpeedCal() 中：
     *     MotorA.speed =  wz    → A 正向 = 左转前进方向（wz > 0 时 MotorA 正转）
     *     MotorB.speed = -wz    → B 反向 = 右转时倒转（wz > 0 时 MotorB 反转）
     *     MotorC.speed =  wz    → C 正向 = 左转前进方向
     *     MotorD.speed = -wz    → D 反向
     *
     *   所以：左轮(A/C) 正转 + 右轮(B/D) 反转 = 左转 ✓
     *
     *   对于前进(vx)：所有轮子正转。
     *   从默认值看：setpointA/B/D = +100, setpointC = -100
     *   意味着 MotorC 需要负值才前进（物理接线不同）。
     *
     *   因此分配如下（以 MotorC 特殊处理）：
     */
    MotorA.speed_set = left_speed;
    MotorB.speed_set = right_speed; /* B 的 pwm 输出正对应 forward */
    MotorC.speed_set = -left_speed; /* C 需要取反（物理接线原因） */
    MotorD.speed_set = right_speed; /* D 需要取反（与 B 对称） */

    /*
     * 注意：上方的符号假设需要实车验证。
     * 如果车轮转向不对，最可能的修正方案：
     *   方案1: 交换 setpointC / setpointD 的符号
     *   方案2: 交换 setpointA / setpointB 的符号
     *   方案3: 交换 left_speed / right_speed 的公式
     *
     * 请在安全环境下用小 wz 值测试！
     */
}

/**
 * @brief  使能视觉追踪
 */
void VisualTrack_Enable(void)
{
    g_vtrack.enabled = 1;
}

/**
 * @brief  关闭视觉追踪并停车
 */
void VisualTrack_Disable(void)
{
    g_vtrack.enabled = 0;
    g_vtrack.output_wz = 0.0f;
    g_vtrack.pid.Iout = 0.0f;
    MotorA.speed_set = MotorB.speed_set = MotorC.speed_set = MotorD.speed_set = 0.0f;
}
