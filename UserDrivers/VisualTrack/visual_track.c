/**
 * ============================================================================
 * visual_track.c - 视觉色块追踪外环PID模块 实现
 * ============================================================================
 */

#include "visual_track.h"
#include "llm-pid-tuner.h"
#include <math.h>
#include <string.h>

/* ===========================================================================
 * 全局变量定义
 * ===========================================================================
 */

/* 外环 PID 参数（独立于电机速度环 kp/ki/kd，后者在 llm-pid-tuner.c 定义） */
float v_p = 0.3f; /* 位置环比例系数 */
float v_i = 0.f; /* 位置环积分系数 */
float v_d = 0.f; /* 位置环微分系数 */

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

        /* ---- 3. 外环 POSITION 式 PID（像素值，set=320, now=blob_center_x）---- */
        g_vtrack.output_wz = PID_Calc(&g_vtrack.pid, g_vtrack.blob_center_x,
                                      (float)IMG_CENTER_X);

        /* 更新时间戳，清除超时标志 */
        g_vtrack.last_blob_ms = timestamp_ms;
        g_vtrack.timed_out = 0;
        g_vtrack.output_vx = VISUAL_VX_DEFAULT;
    }
    else
    {
        /* ---- 6. 色块丢失：超时处理 ---- */
        if (!VisualTrack_BlobIsFresh())
        {
            /* 超时：缓降 wz + vx，通过 SpeedDistribution 写入 speed_set */
            g_vtrack.output_wz = ramp_to_zero(g_vtrack.output_wz, 5.0f);
            g_vtrack.output_vx = ramp_to_zero(g_vtrack.output_vx, 5.0f);
            SpeedDistribution(g_vtrack.output_wz, g_vtrack.output_vx);

            /* 清零积分防饱和 */
            g_vtrack.pid.Iout = 0.0f;

            /* 缓降完成后置 timed_out 标志 → 状态机切回 SPIN_SEARCH */
            if (fabsf(g_vtrack.output_wz) < 1.0f && fabsf(g_vtrack.output_vx) < 1.0f)
            {
                g_vtrack.timed_out = 1;
            }
            return;
        }
        /* 未超时：保持上一次 output_wz/output_vx，继续由末尾 SpeedDistribution 输出 */
    }

    /* ---- 7. 差速分配：外环 PID 输出写入电机 speed_set ---- */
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
 * @brief  差速驱动：wz/vx → 四电机 speed_set
 * @note   MotorA(左前) MotorB(右前) MotorC(左后) MotorD(右后)
 *         left = vx - wz, right = vx + wz
 *         MotorC 取反（物理接线差异）
 *         ⚠️ 符号方向需实车验证：用小 wz(~10rpm) 测试，方向反则调换符号
 */
void SpeedDistribution(float wz, float vx)
{
    const float MAX_SPEED = 150.0f;

    float left_speed = vx - wz;
    float right_speed = vx + wz;

    /* 限幅 */
    if (left_speed > MAX_SPEED)   left_speed = MAX_SPEED;
    if (left_speed < -MAX_SPEED)  left_speed = -MAX_SPEED;
    if (right_speed > MAX_SPEED)  right_speed = MAX_SPEED;
    if (right_speed < -MAX_SPEED) right_speed = -MAX_SPEED;

    MotorA.speed_set =  left_speed;
    MotorB.speed_set =  right_speed;
    MotorC.speed_set = -left_speed;
    MotorD.speed_set =  right_speed;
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
    Motors_Stop();
}

/**
 * @brief  STOP_MONITOR 状态下微调修正
 * @note   不使用 PID（避免积分饱和），用固定小幅度旋转修正
 *         色块偏移 > STOP_DEADBAND_PX 时以 STOP_TRIM_WZ 微调
 *         偏差在死区内或色块丢失时停车（仅设 speed_set=0）
 */
void VisualTrack_StopMonitor(void)
{
    if (blog.data[2] > 0 && blog.data[3] > 0)
    {
        g_vtrack.last_blob_ms = timestamp_ms;  /* 续期，供状态机判断超时 */

        float center_err = IMG_CENTER_X - (float)blog.data[4];
        if (fabsf(center_err) > (float)STOP_DEADBAND_PX)
        {
            float wz_trim = (center_err > 0.0f ? 1.0f : -1.0f) * STOP_TRIM_WZ;
            SpeedDistribution(wz_trim, 0.0f);
            return;
        }
    }

    /* 死区内或色块丢失 → 清零 speed_set */
    MotorA.speed_set = MotorB.speed_set = MotorC.speed_set = MotorD.speed_set = 0.0f;
}
