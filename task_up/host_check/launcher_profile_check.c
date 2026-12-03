/* 主机检查：拨盘单发转速规划、格位取整、连发斜坡与停格位（不依赖硬件）
 * 编译运行：gcc -std=c99 -D__USE_MINGW_ANSI_STDIO=1 -Wall -Wextra -I../Application/ModuleLayer launcher_profile_check.c -lm && ./a.exe
 */
#include <math.h>
#include <stdio.h>

#include "launcher_profile.h"

static int fails;

#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void check_speed(void)
{
    const float stop = 500.0f, cruise = 3000.0f, decel = 40000.0f, vmin = 300.0f;

    /* 容差内输出0 */
    CHECK(LauncherProfile_Speed(0.0f, stop, cruise, decel, vmin) == 0.0f, "zero");
    CHECK(LauncherProfile_Speed(500.0f, stop, cruise, decel, vmin) == 0.0f, "edge+");
    CHECK(LauncherProfile_Speed(-500.0f, stop, cruise, decel, vmin) == 0.0f, "edge-");

    /* 远处为巡航转速，符号跟剩余距离 */
    CHECK(LauncherProfile_Speed(65536.0f, stop, cruise, decel, vmin) == cruise, "cruise+");
    CHECK(LauncherProfile_Speed(-65536.0f, stop, cruise, decel, vmin) == -cruise, "cruise-");

    /* 刚出容差：501count 按减速度应为 sqrt(2*40000*2.752)=469.3，高于下限 */
    {
        float v = LauncherProfile_Speed(501.0f, stop, cruise, decel, vmin);
        CHECK(fabsf(v - 469.3f) < 1.0f, "near v=%f", v);
    }
    /* 容差更小时，近处被最低接近转速托住：101count -> 210.8 < 300 */
    CHECK(LauncherProfile_Speed(101.0f, 100.0f, cruise, decel, vmin) == vmin, "vmin+");
    CHECK(LauncherProfile_Speed(-101.0f, 100.0f, cruise, decel, vmin) == -vmin, "vmin-");

    /* 减速段 v = sqrt(2*a*d)：d=10度(1820.4count) -> sqrt(800000)=894.4 */
    {
        float v = LauncherProfile_Speed(10.0f * 65536.0f / 360.0f, stop, cruise, decel, vmin);
        CHECK(fabsf(v - 894.43f) < 1.0f, "decel v=%f", v);
    }

    /* 单调：剩余越大速度不减 */
    {
        float last = 0.0f;
        for (int d = 501; d < 70000; d += 97)
        {
            float v = LauncherProfile_Speed((float)d, stop, cruise, decel, vmin);
            CHECK(v >= last, "monotonic d=%d v=%f last=%f", d, v, last);
            CHECK(v <= cruise && v >= vmin, "bound d=%d v=%f", d, v);
            last = v;
        }
    }

    /* 非法参数不出 NaN、不反向 */
    {
        float v = LauncherProfile_Speed(30000.0f, stop, cruise, 0.0f, vmin);
        CHECK(v == vmin, "decel0 v=%f", v);
        v = LauncherProfile_Speed(30000.0f, stop, 0.0f, decel, vmin);
        CHECK(v == vmin, "cruise0 v=%f", v);
        v = LauncherProfile_Speed(30000.0f, stop, cruise, decel, 5000.0f);
        CHECK(v == cruise, "vmin>cruise v=%f", v);
    }
}

static void check_next_cell(void)
{
    const int64_t cell = 65536;
    const int dirs[2] = {1, -1};
    const int64_t grids[3] = {0, 123456, -700000};
    struct { int64_t off; int64_t cells; } cases[] = {
        {0, 1}, {300, 1}, {-300, 1}, {65536 - 6890, 2}, {20000, 1},
        {40000, 2}, {-16384, 1}, {-40000, 0}, {65536 * 5 + 10, 6},
    };

    for (int di = 0; di < 2; ++di)
        for (int gi = 0; gi < 3; ++gi)
            for (unsigned ci = 0; ci < sizeof(cases) / sizeof(cases[0]); ++ci)
            {
                int64_t angle = grids[gi] + dirs[di] * cases[ci].off;
                int64_t t = LauncherProfile_NextCell(angle, grids[gi], dirs[di], cell);
                int64_t k = dirs[di] * (t - grids[gi]) / cell;
                CHECK(k == cases[ci].cells && ((t - grids[gi]) % cell) == 0,
                      "dir=%d grid=%lld off=%lld -> cells %lld want %lld",
                      dirs[di], (long long)grids[gi], (long long)cases[ci].off,
                      (long long)k, (long long)cases[ci].cells);
            }
}

static void check_stall(void)
{
    uint8_t active = 0u;
    uint32_t since = 0u;
    uint32_t t;
    uint8_t hit = 0u;

    /* 低速高输出持续150ms才触发 */
    for (t = 1000u; t < 1149u; ++t)
        CHECK(LauncherProfile_Stalled(&active, &since, t, 3.0f, 900.0f, 100.0f, 800.0f, 150u) == 0u,
              "early t=%u", (unsigned)t);
    CHECK(LauncherProfile_Stalled(&active, &since, 1150u, 3.0f, 900.0f, 100.0f, 800.0f, 150u) == 1u,
          "fire at 150");

    /* 中途转速回升或输出降下即重新计时 */
    active = 0u;
    for (t = 0u; t < 100u; ++t)
        (void)LauncherProfile_Stalled(&active, &since, t, 0.0f, 900.0f, 100.0f, 800.0f, 150u);
    CHECK(LauncherProfile_Stalled(&active, &since, 100u, 500.0f, 900.0f, 100.0f, 800.0f, 150u) == 0u,
          "speed resets");
    for (t = 101u; t < 250u; ++t)
        hit |= LauncherProfile_Stalled(&active, &since, t, 0.0f, 900.0f, 100.0f, 800.0f, 150u);
    CHECK(hit == 0u, "restarted window should not fire before 251");
    CHECK(LauncherProfile_Stalled(&active, &since, 251u, 0.0f, 900.0f, 100.0f, 800.0f, 150u) == 1u,
          "fire after restart");
    CHECK(LauncherProfile_Stalled(&active, &since, 252u, 0.0f, 300.0f, 100.0f, 800.0f, 150u) == 0u &&
          active == 0u, "low output clears");

    /* 正常起步：速度很快升过门限，不触发 */
    active = 0u;
    hit = 0u;
    for (t = 0u; t < 500u; ++t)
    {
        float sp = (t < 20u) ? (float)t * 150.0f : 3000.0f;
        hit |= LauncherProfile_Stalled(&active, &since, t, sp, 330.0f, 100.0f, 800.0f, 150u);
    }
    CHECK(hit == 0u, "normal run fired");

    /* tick 回绕 */
    active = 0u;
    (void)LauncherProfile_Stalled(&active, &since, 0xFFFFFFF0u, 0.0f, 900.0f, 100.0f, 800.0f, 150u);
    CHECK(LauncherProfile_Stalled(&active, &since, 0x00000086u, 0.0f, 900.0f, 100.0f, 800.0f, 150u) == 1u,
          "wrap");
}

static void check_retry(void)
{
    const int64_t cell = 65536, stop = 500;
    const int dirs[2] = {1, -1};
    const int64_t grids[2] = {0, -700000};

    for (int di = 0; di < 2; ++di)
        for (int gi = 0; gi < 2; ++gi)
        {
            int64_t s = dirs[di], g = grids[gi];
            int64_t target = g + s * cell;           /* 本发目标：下一格 */
            int64_t stall = g + s * 4700;            /* 实测卡在过格位约4700 */
            int64_t back;
            int64_t next;

            /* 反退半格、3/4格后就近归格都会落到上一格或原格，重推必须沿用原目标 */
            back = stall - s * 32768;
            next = LauncherProfile_NextCell(back, g, dirs[di], cell);
            CHECK(LauncherProfile_RetryTarget(back, target, dirs[di], cell, stop, next) == target,
                  "half dir=%d", dirs[di]);
            back = stall - s * 49152;
            next = LauncherProfile_NextCell(back, g, dirs[di], cell);
            CHECK(next == g, "3/4 rounds back to grid dir=%d", dirs[di]);
            CHECK(LauncherProfile_RetryTarget(back, target, dirs[di], cell, stop, next) == target,
                  "3/4 dir=%d", dirs[di]);

            /* 原目标已在身后或已到位：用 next */
            CHECK(LauncherProfile_RetryTarget(target + s * 100, target, dirs[di], cell, stop, 777) == 777,
                  "behind dir=%d", dirs[di]);
            CHECK(LauncherProfile_RetryTarget(target - s * 400, target, dirs[di], cell, stop, 777) == 777,
                  "within stop dir=%d", dirs[di]);
            /* 被手动转远（超过两格）：用 next */
            CHECK(LauncherProfile_RetryTarget(target - s * (2 * cell + 1), target, dirs[di], cell,
                                              stop, 777) == 777, "too far dir=%d", dirs[di]);
        }
}

static void check_ramp(void)
{
    CHECK(LauncherProfile_Ramp(0.0f, 5400.0f, 40.0f) == 40.0f, "up");
    CHECK(LauncherProfile_Ramp(100.0f, -5400.0f, 40.0f) == 60.0f, "down");
    CHECK(LauncherProfile_Ramp(5390.0f, 5400.0f, 40.0f) == 5400.0f, "reach");
    CHECK(LauncherProfile_Ramp(0.0f, 5400.0f, 0.0f) == 5400.0f, "step0");
}

static void check_stop_cell(void)
{
    const int64_t cell = 65536, stop = 500;
    const int dirs[2] = {1, -1};
    const int64_t grids[2] = {0, -700000};
    const float cruise = 3000.0f, decel = 40000.0f;

    for (int di = 0; di < 2; ++di)
        for (int gi = 0; gi < 2; ++gi)
        {
            int64_t s = dirs[di], g = grids[gi];
            /* 静止在格位或容差内：停原格 */
            CHECK(LauncherProfile_StopCell(g + s * 100, g, dirs[di], cell, 0.0f, cruise, decel, stop) == g,
                  "rest on grid dir=%d", dirs[di]);
            CHECK(LauncherProfile_StopCell(g - s * 400, g, dirs[di], cell, 0.0f, cruise, decel, stop) == g,
                  "rest behind grid dir=%d", dirs[di]);
            /* 静止在半格中：向前补一格 */
            CHECK(LauncherProfile_StopCell(g + s * 10000, g, dirs[di], cell, 0.0f, cruise, decel, stop) ==
                  g + s * cell, "rest mid dir=%d", dirs[di]);
            /* 3000dps 刹车距离 112.5deg=20480count */
            CHECK(LauncherProfile_StopCell(g + s * 30000, g, dirs[di], cell, 3000.0f, cruise, decel, stop) ==
                  g + s * cell, "v3000 30000 dir=%d", dirs[di]);
            CHECK(LauncherProfile_StopCell(g + s * 50000, g, dirs[di], cell, 3000.0f, cruise, decel, stop) ==
                  g + s * 2 * cell, "v3000 50000 dir=%d", dirs[di]);
            /* 超过巡航按巡航算 */
            CHECK(LauncherProfile_StopCell(g + s * 50000, g, dirs[di], cell, 6000.0f, cruise, decel, stop) ==
                  g + s * 2 * cell, "v6000 capped dir=%d", dirs[di]);

            /* 性质：结果在格位上，领先量落在 [need-stop, need-stop+cell) */
            for (int64_t off = -3000; off < 3 * cell; off += 997)
                for (float v = 0.0f; v <= 6000.0f; v += 750.0f)
                {
                    float vc = (v > cruise) ? cruise : v;
                    int64_t need = (int64_t)(vc * vc / (2.0f * decel) * (65536.0f / 360.0f));
                    int64_t a = g + s * off;
                    int64_t t = LauncherProfile_StopCell(a, g, dirs[di], cell, v, cruise, decel, stop);
                    int64_t ahead = s * (t - a);
                    CHECK(((t - g) % cell) == 0, "grid off=%lld", (long long)off);
                    CHECK(ahead >= need - stop && ahead < need - stop + cell,
                          "ahead=%lld need=%lld off=%lld v=%f", (long long)ahead, (long long)need,
                          (long long)off, v);
                }
        }
}

int main(void)
{
    check_ramp();
    check_stop_cell();
    check_retry();
    check_speed();
    check_next_cell();
    check_stall();
    if (fails == 0) printf("launcher_profile_check: all passed\n");
    return fails == 0 ? 0 : 1;
}
