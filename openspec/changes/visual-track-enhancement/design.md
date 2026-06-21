## Context

`visual_track.c` 当前存在管线断裂：`VisualTrack_Update()` 末尾的 "差速分配" 段为空（第 151-152 行），外环 PID 计算了 `output_wz` 但从不调用 `SpeedDistribution()` 写入电机。此外：
- `output_vx` 恒等于 `VISUAL_VX_DEFAULT`（0.0f），小车只能原地旋转对准，无法接近目标
- blob 丢失超时后直接调用 `Motor_Driver(0)`（第 142-145 行），绕过了 `MotorX.speed_set` 机制，与 TIM7 ISR 的 `Motor_Driver` 调用存在竞态
- 残留大段注释掉的开环调试代码（第 101-121 行，直接操作 `Motor_Driver` 的 if/else 链），增加阅读噪音
- STOP_MONITOR 仅设 `speed_set = 0`，抵达后不做任何微调——色块微小偏移时不会修正

**约束：**
- 视觉追踪在主循环 `while(1)` 中运行（~50Hz），不在 ISR 中
- 电机速度闭环在 TIM7 ISR 中（10ms），通过 `MotorX.speed_set` 解耦
- K230 摄像头 320x240 分辨率，色块数据通过 `blog` 结构体传入
- 只能使用色块面积作为距离代理（无距离传感器）
- 外环 PID 为 POSITION 模式（像素误差 → 角速度），参数 `v_p=1.0, v_i=0.2, v_d=0.0`

## Goals / Non-Goals

**Goals:**
- 补上 `SpeedDistribution()` 调用，使外环 PID 输出实际驱动电机
- 实现基于色块面积的前进速度映射：越远越快，越近越慢
- 利用色块 Y 轴偏移做微调（偏上/偏下时小幅调整）
- 重写超时处理为通过 speed_set 机制停车，消除 ISR 竞态
- STOP_MONITOR 下维持微小旋转修正能力
- 清理残留注释代码

**Non-Goals:**
- 不做全姿态融合或陀螺仪辅助（陀螺仪暂未启用）
- 不做路径规划或避障
- 不改变 PID 核心算法或电机驱动层
- 不新增串口命令
- 不改变 main.c 状态机调度逻辑
- 不做多色块优先级选择

## Decisions

### D1: 面积→前进速度映射函数

**选择:** 三段式线性映射——面积区间 `[0, AREA_NEAR, AREA_STOP]` 映射到速度区间 `[VX_MAX, VX_MIN, 0]`：

```
vx = VX_MAX                              (area < AREA_NEAR)
vx = VX_MIN + (VX_MAX - VX_MIN) * (AREA_STOP - area) / (AREA_STOP - AREA_NEAR)
                                         (AREA_NEAR ≤ area < AREA_STOP)
vx = 0                                   (area ≥ AREA_STOP)
```

其中 `AREA_NEAR = 2000`（开始减速），`AREA_STOP = STOP_AREA_THRESHOLD`（与 main.c 中 `STOP_AREA_THRESHOLD = 5000` 一致），`VX_MAX = 60.0f`，`VX_MIN = 20.0f`。

**理由:**
- 三段式比连续函数简单，STM32F4 上计算开销小
- 远距离 → 全速接近；中距离 → 线性减速；近距离 → 停止前进（仅旋转对准）
- 面积阈值与 `STOP_AREA_THRESHOLD` 对齐，超过即停，状态机随后切 STOP_MONITOR
- 参数通过 `#define` 宏定义，便于实车标定

**备选:** 使用 `1/sqrt(area)` 或 `1/area` 函数映射——更平滑但计算开销大（浮点除法/开方），且参数标定更复杂。暂不采用。

### D2: Y 轴对准策略

**选择:** 在 `error_norm` 中混入 Y 轴偏移分量，权重比 X 轴小：

```c
float error_y_px = IMG_CENTER_Y - g_vtrack.blob_center_y;
float error_y_norm = error_y_px / (float)IMG_HALF_H;  // 新增 IMG_HALF_H = 240

// Y 分量映射到 wz 的小幅修正
float wz_y_correction = error_y_norm * VISUAL_Y_GAIN;  // VISUAL_Y_GAIN = 5.0f
```

Y 轴偏移不用于 PID 输入（PID 仅处理 X 轴水平对准），而是作为 wz 的叠加修正项——色块偏上时 wz 微调一个方向，偏下时微调反方向。具体符号方向待实车验证。

**理由:**
- Y 轴独立于主 PID，不影响水平追踪稳定性
- 增益小（5.0 rpm 最大），仅做辅助调整
- 实际场景中 Y 偏移通常较小（小车接近时色块趋于画面中心）

**备选:** Y 轴误差驱动 vx 调整（抬高/压低摄像头不可行）——放弃，小车无云台。

### D3: 超时处理重写

**选择:** 撤销 `Motor_Driver(0)` 直调，改为：

```c
if (!VisualTrack_BlobIsFresh())
{
    g_vtrack.output_wz = ramp_to_zero(g_vtrack.output_wz, 5.0f);
    g_vtrack.output_vx = ramp_to_zero(g_vtrack.output_vx, 5.0f);
    SpeedDistribution(g_vtrack.output_wz, g_vtrack.output_vx);
    g_vtrack.pid.Iout = 0.0f;  // 清零积分防饱和
    if (fabsf(g_vtrack.output_wz) < 1.0f && fabsf(g_vtrack.output_vx) < 1.0f)
    {
        // 已完全停止，触发生效返回（调用方检测后切 SPIN_SEARCH）
        g_vtrack.timed_out = 1;
    }
    return;
}
```

新增 `g_vtrack.timed_out` 标志位，状态机检测到后切回 SPIN_SEARCH（替代当前 STOP_MONITOR 中的 `VisualTrack_BlobIsFresh()` 检测——TRACK 状态下超时也应回到搜索）。

**理由:**
- 全部通过 `SpeedDistribution()` → `MotorX.speed_set` 路径，TIM7 ISR 统一消费，无竞态
- `ramp_to_zero` 保留，实现平滑减速而非急停
- 超时标志位使状态转移逻辑更清晰——TRACK 超时直接回 SPIN_SEARCH，无需先进入 STOP_MONITOR 再兜转

### D4: STOP_MONITOR 微调修正

**选择:** STOP_MONITOR 状态下，在 main.c 调度器中不再仅设 `speed_set = 0`，而是调用一个轻量函数：

```c
void VisualTrack_StopMonitor(void)
{
    // 仅在色块有效时做微调
    if (g_vtrack.blob_valid)
    {
        float center_err = IMG_CENTER_X - g_vtrack.blob_center_x;
        if (fabsf(center_err) > STOP_DEADBAND_PX)  // STOP_DEADBAND_PX = 20
        {
            // 微小旋转修正，不使用 PID（避免积分累积）
            float wz_trim = (center_err > 0 ? 1.0f : -1.0f) * STOP_TRIM_WZ;  // STOP_TRIM_WZ = 10.0f
            SpeedDistribution(wz_trim, 0.0f);
            return;
        }
    }
    // 偏差在死区内或色块丢失 → 停车
    MotorA.speed_set = MotorB.speed_set = MotorC.speed_set = MotorD.speed_set = 0.0f;
}
```

**理由:**
- 不使用 PID（避免 I 项累积在停车期间饱和），用固定小幅度修正
- 死区 `STOP_DEADBAND_PX = 20px` 避免抖动——20px 在 320px 画面中约 6%，足够宽松
- 修正速度 `STOP_TRIM_WZ = 10.0f rpm` 是极低值，缓慢微调
- 色块丢失时不做任何动作（保持停车），等待状态机的超时转移逻辑

### D5: 清理残留调试代码

**选择:** 删除 `VisualTrack_Update()` 中第 101-121 行的注释 `Motor_Driver` 开环调试代码块，以及第 137-141 行的注释停车代码块。

**理由:** 这些代码被注释但保留在主逻辑中间，增加了约 25 行的阅读噪音。它们的功能已被正确的 PID+SpeedDistribution 管线替代。Git 历史中可追溯，无需保留在源码中。

### D6: 面积计算复用

**选择:** 在 `visual_track.h` 中新增 `#define BLOB_AREA() (blog.data[2] * blog.data[3])` 宏（与 main.c 中已有宏保持一致），`visual_track.c` 内部使用此宏。

**理由:** 面积计算在多处使用（接近速度映射、到达判定），宏化避免重复编码。main.c 中已定义同名宏，保持一致性。

### D7: K230 端 Blob 抖动双层防御

**选择:** 在 K230 图像处理流水线中插入两层滤波——① 空域（Gaussian 模糊预处理）② 时域（EMA 指数滑动平均后处理）：

```
Sensor 帧 → img.gaussian(2)（预处理去噪）
              → find_blobs()（色块检测）
                → EMA 时序滤波（坐标平滑）
                  → 发送 smoothed cx/cy/w/h
```

**空域层 — `img.gaussian(2)`:**
- 在 `find_blobs()` 之前对 snapshot 施加 2x2 高斯模糊
- 加权平均邻域像素 → 阈值边界像素 flicker 减少
- 可配置：`GAUSSIAN_KERNEL = 2`（1=关闭，3=更强）

**时域层 — EMA 指数滑动平均:**
```python
_cx_smooth = α·cx_raw + (1-α)·_cx_smooth  # α = 0.35
```
- 平滑 cx, cy, w, h 四个维度
- 首次检测到色块时直接用 raw 值初始化 EMA 状态
- 色块丢失时 `ema_reset()` 清零状态，避免 reacquisition 时旧值污染
- 可配置：`EMA_ALPHA = 0.35`（建议 0.3~0.5）

**理由:**
- 空域 + 时域双层互补：Gaussian 减少空间噪声源，EMA 抑制帧间抖动残余
- EMA 计算开销极小（4 次乘加/帧），不影响 K230 的 ~50Hz 帧率
- PID 位置式有低通特性但对高频小幅度抖动（±2~3px）抑制不足——EMA 直接在源端解决问题
- 参数可配置方便实车标定（α 和 kernel_size 两个数字）
- 改动局限在 `k230.py` 单文件，不影响 STM32 侧代码

**备选:**
- `img.median(3)` 中值滤波——去椒盐噪声更强但计算稍重，且对连续色块边缘不如 Gaussian 友好
- `cv_lite.rgb888_gaussian_blur_fast()` + `cv_lite.rgb888_find_blobs()`——硬件加速但依赖 daily_build 固件，通用性差
- STM32 侧做滤波——C 端浮点运算不如 Python 方便迭代，且增加 STM32 负担

## Risks / Trade-offs

- **[Risk] 面积→距离映射不准确** → 色块面积受光照、角度、色块形状影响，非单调距离函数。但作为唯一可用的距离代理，在受控环境下（固定色块颜色/大小）可接受。通过分段阈值宏化方便实车快速调整。
- **[Risk] Y 轴修正方向未知** → 色块偏上时 wz 应正向还是负向取决于摄像头安装方向（正装/倒装）。初始值用正增益，实车验证后调整符号。
- **[Risk] 三段式速度映射可能在边界处有速度跳变** → `VX_MAX=60` 和 `VX_MIN=20` 之间是线性插值，边界连续。从 `VX_MAX` 到 `VX_MIN` 的过渡是瞬间的（面积 < AREA_NEAR），相当于从全速直接进入减速区——可接受，因为此时距离还远。
- **[Trade-off] STOP_MONITOR 微调不使用 PID** → 固定小幅度修正可能不够精准（大偏移时修正慢），但避免了积分饱和和参数调优复杂度。优先保证安全性（不冲出），精准度后续迭代。
- **[Risk] 色块切换/抖动** → ~~当前不做滤波~~ D7 引入了 Gaussian + EMA 双层去抖动，已缓解。如果 K230 在不同色块间跳跃（非同一色块抖动），EMA 会平滑过渡而非跳变，可能产生短暂"拖影"——可接受，因为色块切换通常只在干扰目标短暂出现时发生。
- **[Risk] EMA 滞后** → α=0.35 时 EMA 对真实快速运动的响应有约 2~3 帧延迟（~60ms @ 30fps）。对于小车低速接近（<60rpm）可忽略，但如果色块快速横穿画面，ema_smooth 会拖慢追踪响应——可通过调高 α 或实车观察决定是否接受。
- **[Risk] Gaussian 模糊降低小色块检出率** → kernel_size=2 的轻微模糊可能使远距离极小色块（<10px²）的边缘对比度进一步降低，导致 find_blobs 漏检。实测如果出现此问题，可将 GAUSSIAN_KERNEL 降至 1 关闭预处理，仅保留 EMA 时域滤波。

## Open Questions

- **AREA_NEAR 和 AREA_STOP 的实车标定值**: 2000 和 5000 是暂估值，需实车在不同距离下观察 blob 面积确定
- **VX_MAX 的安全上限**: 60 rpm 前进速度是否过快/过慢？需实车测试（小车质量、地面摩擦力影响）
- **Y 轴修正的符号方向**: 需实车验证——色块偏上时 wz 应该正向（逆时针）还是负向（顺时针）取决于摄像头朝向
- **STOP_TRIM_WZ 是否足以克服静摩擦**: 10 rpm 在小 PWM 占空比下可能不足以启动电机，需实车验证并可能上调
- **EMA_ALPHA 的最佳值**: 0.35 是初始值，需实车在远距离（2~3m）观察色块抖动幅度，手动调 α 找到"足够平滑 + 不拖影"的平衡点
- **GAUSSIAN_KERNEL 是否需要调至 3**: kernel=2 的轻微模糊是否足以抑制远距离 flicker？如果远距离抖动依然明显，可尝试 kernel=3，但需确认小色块不丢失
