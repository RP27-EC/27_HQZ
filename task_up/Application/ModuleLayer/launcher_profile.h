#ifndef __LAUNCHER_PROFILE_H
#define __LAUNCHER_PROFILE_H

/* 拨盘单发运动规划：纯计算，不访问硬件，可在主机上单独检查（host_check/） */

#include <math.h>
#include <stdint.h>

#if defined(__CC_ARM)
#define LAUNCHER_PROFILE_INLINE static __inline
#else
#define LAUNCHER_PROFILE_INLINE static inline
#endif

/* 按剩余距离给速度目标：容差内为0；否则 v=sqrt(2*减速度*剩余角)，
 * 限在 [最低接近转速, 巡航转速]，符号跟剩余距离。
 * remain_counts：目标减当前，count（一圈65536）；返回 deg/s */
LAUNCHER_PROFILE_INLINE float LauncherProfile_Speed(float remain_counts, float stop_counts,
                                                    float cruise_dps, float decel_dps2,
                                                    float min_dps)
{
    float dist = fabsf(remain_counts); /* 剩余距离，count */
    float deg;                         /* 剩余角，deg */
    float v;                           /* 速度幅值，deg/s */
    float lo;                          /* 速度下限，deg/s */

    if (!(dist > stop_counts)) return 0.0f;
    if (!(cruise_dps > 0.0f)) cruise_dps = (min_dps > 0.0f) ? min_dps : 0.0f;
    lo = (min_dps > 0.0f) ? min_dps : 0.0f;
    if (lo > cruise_dps) lo = cruise_dps;

    deg = dist * (360.0f / 65536.0f);
    v = (decel_dps2 > 0.0f) ? sqrtf(2.0f * decel_dps2 * deg) : 0.0f;
    if (v > cruise_dps) v = cruise_dps;
    if (v < lo) v = lo;
    return (remain_counts > 0.0f) ? v : -v;
}

/* 下一发目标：当前角就近归到格位，再沿供弹方向加一格。
 * 停在半格之后，下一发补回格位而不是继续偏 */
LAUNCHER_PROFILE_INLINE int64_t LauncherProfile_NextCell(int64_t angle, int64_t grid,
                                                         int dir, int64_t cell)
{
    int64_t sign = (dir < 0) ? -1 : 1;           /* 供弹方向 */
    int64_t pos = sign * (angle - grid) + cell / 2; /* 偏半格做就近取整 */
    int64_t index = pos / cell;                  /* 向零取整 */

    if ((pos % cell) < 0) index--;               /* 改为向下取整 */
    return grid + sign * (index + 1) * cell;
}

/* 单发堵转反退后的重推目标：沿供弹方向领先当前角超过 stop 且不超过两格时沿用原目标，
 * 否则用 next（就近归格加一格）。反退超过半格时就近归格会退到上一格，必须沿用原目标 */
LAUNCHER_PROFILE_INLINE int64_t LauncherProfile_RetryTarget(int64_t angle, int64_t retry,
                                                            int dir, int64_t cell,
                                                            int64_t stop, int64_t next)
{
    int64_t ahead = ((dir < 0) ? -1 : 1) * (retry - angle); /* 原目标领先量 */

    if ((ahead > stop) && (ahead <= 2 * cell)) return retry;
    return next;
}

/* 单发卡滞判定：转速不高于 speed_max 且电流指令不低于 output_min，
 * 连续 confirm_ms 返回1；条件中断即重新计时。since 为计时起点，ms。
 * output_min 必须低于速度环实际可达输出（kp*v + ki*integral_max），否则永不触发 */
LAUNCHER_PROFILE_INLINE uint8_t LauncherProfile_Stalled(uint8_t *active, uint32_t *since,
                                                       uint32_t now, float speed_abs,
                                                       float output_abs, float speed_max,
                                                       float output_min, uint32_t confirm_ms)
{
    if ((speed_abs <= speed_max) && (output_abs >= output_min))
    {
        if (*active == 0u)
        {
            *active = 1u;
            *since = now;
        }
        return ((uint32_t)(now - *since) >= confirm_ms) ? 1u : 0u;
    }
    *active = 0u;
    return 0u;
}

#endif
