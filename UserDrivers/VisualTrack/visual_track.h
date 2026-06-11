/**
 * ============================================================================
 * visual_track.h - 视觉色块追踪外环PID模块
 * ============================================================================
 *
 * 功能：
 *   - 外环位置式PID，根据色块位置误差输出 wz（角速度）
 *   - 内环为电机速度环（motor.c 中 DELTA 模式 PID）
 *   - 支持 llm-pid-tuner 调参（TUNE V）
 *
 * 架构：
 *   K230 摄像头 --UART2--> yb_protocol (blog.data[x,y,w,h])
 *                                     |
 *   main loop: VisualTrack_Update() → 外环 POSITION PID → wz
 *                                     → SpeedDistribution(wz, vx)
 *                                     → setpointA/B/C/D
 *                                     |
 *   TIM7 ISR: motor.speed_set → 内环速度 PID → Motor_Driver
 *
 * ============================================================================
 */

#ifndef __VISUAL_TRACK_H__
#define __VISUAL_TRACK_H__

#include "pid.h"
#include "motor.h"
#include "yb_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * 图像几何常量（K230 处理分辨率 320x240）
 * ---------------------------------------------------------------------------
 */
#define IMG_WIDTH       640
#define IMG_HEIGHT      480
#define IMG_CENTER_X    320    /* 320 / 2 */
#define IMG_CENTER_Y    240    /* 240 / 2 */
#define IMG_HALF_W      320    /* 归一化用 */

/* ---------------------------------------------------------------------------
 * 外环 PID 输出限幅
 * ---------------------------------------------------------------------------
 */
#define VISUAL_WZ_MAX       200.0f   /* wz 最大角速度 (rpm) */
#define VISUAL_WZ_MAX_IOUT  100.0f   /* 积分输出限幅 (rpm) */
#define VISUAL_VX_DEFAULT   0.0f   /* 默认前进速度 (rpm)，前进着跟踪 */

/* ---------------------------------------------------------------------------
 * 色块超时 (ms)，超时后 wz 缓降归零
 * ---------------------------------------------------------------------------
 */
#define BLOB_TIMEOUT_MS     1000

/* ---------------------------------------------------------------------------
 * 外环 PID 全局参数（独立于电机速度环 kp/ki/kd）
 * ---------------------------------------------------------------------------
 */
extern float v_p, v_i, v_d;

/* ---------------------------------------------------------------------------
 * 视觉追踪状态结构体
 * ---------------------------------------------------------------------------
 */
typedef struct
{
    uint8_t  enabled;               /* 追踪使能开关 */
    PID      pid;                   /* 外环位置式 PID */
    float    error_px;              /* 原始像素误差 (blob_cx - IMG_CENTER_X) */
    float    error_norm;            /* 归一化误差 [-1, 1] */
    float    output_wz;             /* PID 输出角速度 (rpm) */
    float    output_vx;             /* 前进线速度 (rpm) — 预留 Y 轴追踪 */
    float    target_wz;             /* wz 目标值（居中 = 0） */
    uint32_t last_blob_ms;          /* 最近一次有效色块的时间戳 */
    uint8_t  blob_valid;            /* 本周期是否检测到有效色块 */
    int      blob_x;                /* 最近色块左上角 X */
    int      blob_y;                /* 最近色块左上角 Y */
    int      blob_w;                /* 最近色块宽度 */
    int      blob_h;                /* 最近色块高度 */
    float blob_center_x;
    float blob_center_y;
} VisualTrack;

extern VisualTrack g_vtrack;

/* ---------------------------------------------------------------------------
 * API 函数
 * ---------------------------------------------------------------------------
 */

/**
 * @brief  初始化视觉追踪外环 PID
 * @note   在 main() 初始化阶段调用一次（Tuner_Init 之后，TIM7 启动之前）
 * @param  kp, ki, kd  初始 PID 参数（建议使用 visual_track_kp/ki/kd 全局值）
 */
void VisualTrack_Init();

/**
 * @brief  执行一次视觉追踪外环 PID 计算
 * @note   在 main 循环中调用（非 ISR 上下文）
 *         1. 读取 blog 色块数据
 *         2. 有效则计算误差、运行 PID
 *         3. 超时则缓降 wz 归零
 *         4. 调用 SpeedDistribution 分配电机转速
 */
void VisualTrack_Update(void);

/**
 * @brief  将 wz/vx 分解为四个电机的 speed_set（差速驱动）
 * @note   写入全局 setpointA/B/C/D，TIM7 ISR 下一 tick 生效
 * @param  wz  角速度 (rpm)，正值=左转
 * @param  vx  前进速度 (rpm)，正值=前进
 */
void SpeedDistribution(float wz, float vx);

/**
 * @brief  使能 / 关闭视觉追踪
 */
void VisualTrack_Enable(void);
void VisualTrack_Disable(void);

/**
 * @brief  检查色块数据是否在超时窗口内
 * @retval 1=新鲜, 0=超时
 */
uint8_t VisualTrack_BlobIsFresh(void);

#ifdef __cplusplus
}
#endif

#endif /* __VISUAL_TRACK_H__ */
