#include "launcher.h"

#include <math.h>
#include <string.h>

#include "communicate.h"
#include "launcher_config.h"
#include "launcher_profile.h"
#include "main.h"
#include "motor.h"
#include "pid.h"
#include "rp_math.h"

#if LAUNCHER_NO_REFEREE_DEBUG
#warning "LAUNCHER_NO_REFEREE_DEBUG=1: heat uses local training limit, bullet-speed gate bypassed. Set 0 before competition."
#endif

launcher_t launcher; /* 发射机构对外状态 */
launcher_heat_t launcher_heat;
launcher_dial_t launcher_dial;
launcher_speed_t launcher_speed;
launcher_fric_control_t launcher_fric_control[SHOOT_FRIC_NUM];

typedef struct
{
    uint32_t saturation_tick; // 正向饱和起点，ms
    uint8_t saturation_active; // 正向饱和计时，0/1
} launcher_fric_runtime_t;

static launcher_fric_runtime_t launcher_fric_runtime[SHOOT_FRIC_NUM];
static uint8_t Launcher_FricOnline(uint8_t index);

typedef struct
{
    uint32_t repeat_tick; // 连发最近反馈时刻，ms
    uint32_t rearm_tick; // 反馈隔离开始时刻，ms
    uint32_t learning_tick; // 学习隔离起点，ms
    uint32_t repeat_ready_tick; // 连发目标达速时刻，ms
    uint16_t last_seq; // 最近消费序号，uint16循环
    uint8_t seq_seen; // 序号基准有效，0/1
    uint8_t last_mode; // 上次单发或连发，0/1
    uint8_t last_request; // 上次摩擦轮开关，0/1
    uint8_t last_vehicle; // 上次整车使能，0/1
    uint8_t last_source; // 上次反馈源有效，0/1
    uint8_t reserved; // 单发已受理未启动，0/1
    uint8_t learning_blocked; // 关联不明暂停学习，0/1
    uint8_t repeat_ready_seen; // 连发达速基准有效，0/1
    uint8_t press_single_started; // 本次按住已启动单发，0/1
    launcher_speed_reason_e fault; // 反馈阻止原因，0~4
} launcher_speed_runtime_t;

static launcher_speed_runtime_t launcher_speed_runtime;
static uint8_t launcher_keyboard_press_ready; // 本次键鼠按住许可，0/1
static uint8_t launcher_press_authorized; // 当前按住已受理，0/1
static Board_Shoot_Pkt_t launcher_shoot;
static Board_Remote_Cmd_Pkt_t launcher_remote;
static uint32_t launcher_d1_tick; // D1快照时刻，ms
typedef struct
{
    uint32_t tick; // 点击接收时刻，ms
    uint32_t lock_tick; // 堵转锁定时刻，ms
    uint8_t seq; // 已消费按下序号，0~255
    uint8_t seen; // 序号基线有效，0/1
    uint8_t armed; // 已观察左键释放，0/1
    uint8_t pending; // 保留一发请求，0/1
    uint8_t authorized; // 当前按住许可，0/1
    uint8_t was_long; // 本次已达长按，0/1
    uint8_t recover; // 新操作申请恢复，0/1
    uint8_t single_failures; // 连续单发堵转，0~2
    uint8_t mid_pending; // 中位恢复待执行，0/1
} launcher_click_runtime_t;
static launcher_click_runtime_t launcher_click;

launcher_protection_t launcher_protection;
launcher_tune_t launcher_tune;
static float launcher_tune_overshoot; // 本发越过目标量，count
static float launcher_tune_peak; // 本发峰值转速，deg/s
static uint8_t launcher_dial_stall_active; // 单发卡滞计时中，0/1
static uint32_t launcher_dial_stall_tick; // 单发卡滞计时起点，ms
static int64_t launcher_dial_retry_target; // 单发反退前的原目标，count
static uint8_t launcher_dial_retry_valid; // 下一单发沿用原目标，0/1
static float launcher_dial_repeat_ref; // 连发斜坡后的速度目标，deg/s（带方向）
static uint8_t launcher_dial_stop_cell; // 松手后按规划停到格位，0/1

typedef struct
{
    uint32_t update_tick; // 保护更新时间，ms
    uint32_t poll_tick; // 状态读取时刻，ms
    uint32_t run_tick; // 恢复发送时刻，ms
    uint32_t run_seq; // 启机前反馈序号，循环
    uint32_t rebase_count; // 最近编码器重建，次
    uint32_t dial_start_tick; // 拨盘运动起点，ms
    uint32_t progress_tick; // 进展窗口起点，ms
    int32_t progress_angle; // 窗口位置，count
    uint32_t jam_ms; // 低速高流持续，ms
    uint32_t hold_ms; // 保持高流持续，ms
    uint32_t fric_start_tick; // 摩擦轮升速起点，ms
    uint32_t fric_jam_ms[2]; // 两轮堵转持续，ms
    uint8_t dial_moving; // 上拍运动请求，0/1
    uint8_t fric_on; // 上拍开轮请求，0/1
} launcher_safety_runtime_t;

static launcher_safety_runtime_t launcher_safety;

typedef struct
{
    uint32_t stable_tick; // 连续正转起点，ms
    uint32_t verify_seq; // 上次正转反馈序号，循环
    int32_t stable_count; // 正转窗初始位置，count
    uint8_t verify_tracking; // 正转窗口有效，0/1
    uint8_t event; // 本拍连发堵转，0/1
    uint8_t single_reverse; // 单发反退标记，0/1
    int32_t resume_angle; // 反退结束时角度，count
    uint8_t resume_valid; // 反退起点有效，0/1
} launcher_jam_runtime_t;

static launcher_jam_runtime_t launcher_jam;


typedef struct
{
    uint32_t update_tick; // 上次估算时刻，ms
    uint32_t encoder_prev; // 上次累计编码器，count
    int64_t travel; // 本段正向位移，count
    int64_t high_water; // 已计热位移上界，count
    uint8_t encoder_valid; // 角度基准有效，0/1
    uint8_t repeat_tracking; // 连发及尾段计热，0/1
    uint8_t seq_seen; // 裁判源序号有效，0/1
    uint8_t heat_seq; // 上次源序号，0~255
} launcher_heat_runtime_t;

static launcher_heat_runtime_t launcher_heat_runtime;

static uint16_t launcher_fric_ready_count; /* 摩擦轮达速确认计数 */
uint8_t launcher_jam_count; /* 堵转次数，调试可观测 */
static uint8_t launcher_fric_stop_started; // 停转确认已开始，0/1
static uint32_t launcher_fric_stop_tick; // 停转确认起点，ms
static uint8_t launcher_dial_stopped; /* 1 = 拨盘已停机 */
static uint32_t launcher_dial_stop_tick; /* 上次停机命令时刻 */
static uint8_t launcher_dial_target_synced; /* 目标是否已对齐反馈 */
static uint8_t launcher_dial_last_is_hole; // 上次过洞请求，0/1
static uint8_t launcher_dial_hole_release_pending; // 退出延时有效，0/1
static uint32_t launcher_dial_hole_release_tick; // 退出请求时刻，ms
static uint32_t launcher_dial_hold_tx_tick; // 上次保持发送时刻，ms
static uint32_t launcher_dial_hold_active_tick; // 上次保持纠偏时刻，ms
static int64_t launcher_dial_target; /* 拨盘绝对目标角度，count */
static int64_t launcher_dial_grid; // 格位基准角，count；单发目标对齐到它的整格
static uint8_t launcher_dial_grid_valid; // 格位基准有效，0/1
static uint32_t launcher_dial_grid_rebase; // 建基准时编码器重建计数
static int64_t launcher_dial_single_start; // 本发起步角，count

static pid_ctrl_t launcher_dial_speed_pid; /* 拨盘单发速度环 */
pid_ctrl_t launcher_dial_repeat_pid; /* 拨盘连发速度环 */
static pid_ctrl_t launcher_dial_brake_pid; /* 拨盘释放制动环 */
static pid_ctrl_t launcher_dial_hold_angle_pid;
static pid_ctrl_t launcher_dial_hold_speed_pid;

/* 按步长将当前值斜坡到目标值 */
static float Launcher_Ramp(float current, float target, float step)
{
    float diff = target - current; /* 剩余变化量 */

    if (diff > step)
    {
        return current + step;
    }

    if (diff < -step)
    {
        return current - step;
    }

    return target;
}

static void Launcher_SpeedClearSamples(void)
{
    launcher_speed.sample_count = 0u;
    launcher_speed.sample_sum_mps = 0.0f;
}

static void Launcher_SpeedLearn(float speed, uint8_t mode)
{
    float error;
    float step;
    float next;
    float gain = (mode != 0u) ? LAUNCHER_SPEED_REPEAT_GAIN : LAUNCHER_SPEED_GAIN;
    float step_max = (mode != 0u) ? LAUNCHER_SPEED_REPEAT_STEP_RPM :
        LAUNCHER_SPEED_STEP_MAX_RPM;
    float *target = (mode != 0u) ? &launcher_speed.repeat_target_rpm :
        &launcher_speed.single_target_rpm;

    launcher_speed.sample_sum_mps += speed;
    launcher_speed.sample_count++;
    if (launcher_speed.sample_count < LAUNCHER_SPEED_SAMPLE_COUNT)
    {
        return;
    }
    launcher_speed.average_mps = launcher_speed.sample_sum_mps /
        (float)LAUNCHER_SPEED_SAMPLE_COUNT;
    error = LAUNCHER_SPEED_TARGET_MPS - launcher_speed.average_mps;
    launcher_speed.raise_blocked = 0u;
    if (fabsf(error) > LAUNCHER_SPEED_DEADBAND_MPS)
    {
        step = constrain(gain * error, -step_max, step_max);
        if ((mode != 0u) && (step > 0.0f))
        {
            uint32_t now = HAL_GetTick();
            for (uint8_t i = 0u; i < SHOOT_FRIC_NUM; i++)
            {
                float direction = (i == SHOOT_FRIC_L) ?
                    LAUNCHER_FRIC_L_DIRECTION : LAUNCHER_FRIC_R_DIRECTION;
                float deficit = *target - direction *
                    (float)rm_motor[i].rx_info->encoder_speed;
                if ((Launcher_FricOnline(i) == 0u) ||
                    (deficit > LAUNCHER_SPEED_REPEAT_TRACK_RPM) ||
                    ((launcher_fric_runtime[i].saturation_active != 0u) &&
                     ((uint32_t)(now - launcher_fric_runtime[i].saturation_tick) >=
                      LAUNCHER_SPEED_REPEAT_SAT_MS)))
                {
                    launcher_speed.raise_blocked = 1u;
                }
            }
            if (launcher_speed.raise_blocked != 0u) step = 0.0f;
        }
        next = *target + step;
        launcher_speed.at_limit = (next <= LAUNCHER_SPEED_MIN_RPM) ? 1u : 0u;
        if (next < LAUNCHER_SPEED_MIN_RPM) next = LAUNCHER_SPEED_MIN_RPM;
        if ((mode == 0u) && (next >= LAUNCHER_SPEED_MAX_RPM))
        {
            next = LAUNCHER_SPEED_MAX_RPM;
            launcher_speed.at_limit = 1u;
        }
        if (next != *target)
        {
            *target = next;
            launcher_fric_ready_count = 0u;
            launcher.fric_ready = 0u;
            launcher_speed_runtime.repeat_ready_seen = 0u;
        }
    }
    else
    {
        launcher_speed.at_limit = 0u;
    }
    Launcher_SpeedClearSamples();
}

static void Launcher_SpeedFail(launcher_speed_reason_e reason)
{
    launcher_keyboard_press_ready = 0u;
    if ((reason == LAUNCHER_SPEED_TIMEOUT) &&
        (launcher_speed_runtime.fault != reason))
    {
        launcher_speed.timeout_count++;
    }
    if ((reason == LAUNCHER_SPEED_ASSOCIATION) &&
        (launcher_speed_runtime.fault != reason))
    {
        launcher_speed.association_count++;
    }
    launcher_speed_runtime.fault = reason;
    launcher_speed.waiting = 0u;
    launcher_speed_runtime.reserved = 0u;
    launcher_speed_runtime.press_single_started = 0u;
    launcher_speed_runtime.repeat_ready_seen = 0u;
    launcher_dial.trigger_ready = 0u;
    Launcher_SpeedClearSamples();
}

static void Launcher_SpeedDropLearning(launcher_speed_reason_e reason, uint32_t now)
{
    if (reason == LAUNCHER_SPEED_TIMEOUT)
    {
        launcher_speed.timeout_count++;
    }
    else if (reason == LAUNCHER_SPEED_ASSOCIATION)
    {
        launcher_speed.association_count++;
    }
    launcher_speed.waiting = 0u;
    launcher_speed_runtime.learning_blocked = 1u;
    launcher_speed_runtime.learning_tick = now;
    Launcher_SpeedClearSamples();
}

static void Launcher_SpeedResetGroup(void)
{
    launcher_speed.waiting = 0u;
    launcher_speed_runtime.reserved = 0u;
    launcher_speed_runtime.learning_blocked = 0u;
    launcher_speed_runtime.repeat_ready_seen = 0u;
    launcher_speed_runtime.press_single_started = 0u;
    launcher_speed_runtime.fault = LAUNCHER_SPEED_OK;
    launcher_speed.single_target_rpm = LAUNCHER_FRIC_TARGET_RPM;
    launcher_speed.repeat_target_rpm = LAUNCHER_FRIC_TARGET_RPM;
    launcher_speed.at_limit = 0u;
    launcher_speed.raise_blocked = 0u;
    launcher_dial.trigger_ready = 0u;
    Launcher_SpeedClearSamples();
}

/* 弹速外环只按新事件更新 */
static void Launcher_SpeedUpdate(uint32_t now, uint8_t vehicle_on,
                                 uint8_t request, uint8_t mode)
{
    Board_Speed_Pkt_t snapshot;
    uint32_t age;
    uint32_t elapsed;
    uint16_t delta;
    uint8_t fresh;
    uint8_t matching;
    uint8_t new_event = 0u;
    uint8_t reset_group;
    uint8_t continue_press;
    uint16_t event_delta = 0u;
    float speed;
    Board_GetSpeedSnapshot(&snapshot);
    now = HAL_GetTick();
    reset_group = ((mode != launcher_speed_runtime.last_mode) ||
                   ((request != 0u) && (launcher_speed_runtime.last_request == 0u)) ||
                   ((vehicle_on != 0u) && (launcher_speed_runtime.last_vehicle == 0u))) ? 1u : 0u;
    if ((request != 0u) && (launcher_speed_runtime.last_request == 0u))
    {
        launcher_speed.guard_latched = 0u;
    }
    if (reset_group != 0u)
    {
        continue_press = ((mode != 0u) && (launcher_speed_runtime.last_mode == 0u) &&
            (request != 0u) && (launcher_speed_runtime.last_request != 0u) &&
            (vehicle_on != 0u) && (launcher_speed_runtime.last_vehicle != 0u) &&
            (launcher_speed_runtime.last_source != 0u) &&
            (launcher_speed_runtime.fault == LAUNCHER_SPEED_OK) &&
            (launcher_speed.guard_latched == 0u) &&
            ((launcher_dial.trigger_ready != 0u) ||
             (launcher_speed_runtime.press_single_started != 0u) ||
             (launcher_keyboard_press_ready != 0u))) ? 1u : 0u;
        Launcher_SpeedResetGroup();
        launcher_dial.trigger_ready = continue_press;
        launcher_speed_runtime.rearm_tick = (continue_press != 0u) ?
            now - LAUNCHER_SPEED_REARM_MS : now;
        launcher_fric_ready_count = 0u;
        launcher.fric_ready = 0u;
    }
    launcher_speed_runtime.last_mode = mode;
    launcher_speed_runtime.last_request = request;
    launcher_speed_runtime.last_vehicle = vehicle_on;

    age = (uint32_t)(now - snapshot.event_rx_tick);
    if (age > (UINT32_MAX - snapshot.event_age_ms))
    {
        age = UINT32_MAX;
    }
    else
    {
        age += snapshot.event_age_ms;
    }
    launcher_speed.feedback_age_ms = age;
    fresh = ((snapshot.seen != 0u) && (snapshot.speed_cms != 0u) &&
             (age <= LAUNCHER_SPEED_WAIT_MS)) ? 1u : 0u;
    matching = ((snapshot.bullet_type == LAUNCHER_SPEED_BULLET_TYPE) &&
                (snapshot.shooter_number == LAUNCHER_SPEED_SHOOTER_NUMBER)) ? 1u : 0u;
#if LAUNCHER_NO_REFEREE_DEBUG
    /* 无裁判调试：只要整车使能就视为弹速源有效，不学习也不锁止 */
    launcher_speed.source_ready = (vehicle_on != 0u) ? 1u : 0u;
#else
    launcher_speed.source_ready = ((vehicle_on != 0u) &&
        (snapshot.seen != 0u) &&
        ((uint32_t)(now - snapshot.rx_tick) < LAUNCHER_SPEED_LINK_MS) &&
        (snapshot.age_ms != UINT16_MAX)) ? 1u : 0u;
#endif

    if (launcher_speed.source_ready == 0u)
    {
        Launcher_SpeedFail(((snapshot.seen == 0u) ||
            ((uint32_t)(now - snapshot.rx_tick) >= LAUNCHER_SPEED_LINK_MS) ||
            (vehicle_on == 0u)) ? LAUNCHER_SPEED_LINK : LAUNCHER_SPEED_SOURCE);
    }
    else
    {
        if ((launcher_speed_runtime.learning_blocked != 0u) &&
            (launcher_speed.waiting == 0u) &&
            (launcher_speed_runtime.reserved == 0u) &&
            ((uint32_t)(now - launcher_speed_runtime.learning_tick) >= LAUNCHER_SPEED_WAIT_MS))
        {
            launcher_speed_runtime.learning_blocked = 0u;
        }
        if (launcher_speed_runtime.seq_seen == 0u)
        {
            launcher_speed_runtime.last_seq = snapshot.event_seq;
            launcher_speed_runtime.seq_seen = 1u;
            new_event = 1u;
        }
        else if (snapshot.event_seq != launcher_speed_runtime.last_seq)
        {
            event_delta = (uint16_t)(snapshot.event_seq - launcher_speed_runtime.last_seq);
            new_event = 1u;
            launcher_speed_runtime.last_seq = snapshot.event_seq;
        }
        launcher_speed.event_seq = snapshot.event_seq;
        if (launcher_speed_runtime.last_source == 0u)
        {
            launcher_speed_runtime.rearm_tick = now;
            launcher_dial.trigger_ready = 0u;
            if ((launcher_speed_runtime.fault == LAUNCHER_SPEED_LINK) ||
                (launcher_speed_runtime.fault == LAUNCHER_SPEED_SOURCE))
            {
                launcher_speed_runtime.fault = LAUNCHER_SPEED_OK;
            }
        }

        if ((mode != 0u) && (launcher_dial.state == LAUNCHER_REPEAT) &&
            (launcher.fric_ready != 0u) &&
            (launcher_speed_runtime.repeat_ready_seen == 0u))
        {
            launcher_speed_runtime.repeat_ready_tick = now;
            launcher_speed_runtime.repeat_ready_seen = 1u;
        }
        if ((new_event != 0u) && (matching != 0u) && (fresh != 0u))
        {
            speed = (float)snapshot.speed_cms * 0.01f;
            launcher_speed.latest_mps = speed;
            launcher_speed_runtime.repeat_tick = now;
            if (speed >= LAUNCHER_SPEED_GUARD_MPS)
            {
                launcher_keyboard_press_ready = 0u;
                launcher_speed.guard_count++;
                if (speed >= LAUNCHER_SPEED_LIMIT_MPS)
                {
                    launcher_speed.limit_count++;
                }
                if (launcher_speed.guard_latched == 0u)
                {
                    launcher_speed.target_rpm =
                        ((mode != 0u) ? launcher_speed.repeat_target_rpm :
                         launcher_speed.single_target_rpm) * LAUNCHER_SPEED_GUARD_SCALE;
                    launcher_speed.guard_latched = 1u;
                }
                launcher_speed.waiting = 0u;
                launcher_speed_runtime.reserved = 0u;
                launcher_speed_runtime.press_single_started = 0u;
                launcher_dial.trigger_ready = 0u;
                Launcher_SpeedClearSamples();
            }
            else if ((mode != 0u) && (launcher_dial.state == LAUNCHER_REPEAT))
            {
                elapsed = (uint32_t)(now - launcher_speed_runtime.repeat_ready_tick);
                if ((event_delta != 1u) ||
                    (launcher_speed_runtime.repeat_ready_seen == 0u) ||
                    (age > elapsed) ||
                    ((uint32_t)(snapshot.event_rx_tick - launcher_speed_runtime.repeat_ready_tick) > elapsed))
                {
                    if (event_delta != 1u)
                    {
                        launcher_speed.association_count++;
                    }
                    Launcher_SpeedClearSamples();
                }
                else
                {
                    Launcher_SpeedLearn(speed, 1u);
                }
            }
            else if (launcher_speed_runtime.reserved != 0u)
            {
                Launcher_SpeedDropLearning(LAUNCHER_SPEED_ASSOCIATION, now);
                launcher_speed.pending_seq = snapshot.event_seq;
            }
            else if ((launcher_speed.waiting != 0u) && (mode == 0u))
            {
                delta = (uint16_t)(snapshot.event_seq - launcher_speed.pending_seq);
                elapsed = (uint32_t)(now - launcher_speed.wait_tick);
                if ((delta != 1u) || (elapsed > LAUNCHER_SPEED_WAIT_MS) ||
                    (age > elapsed) ||
                    ((uint32_t)(snapshot.event_rx_tick - launcher_speed.wait_tick) >
                     LAUNCHER_SPEED_WAIT_MS))
                {
                    Launcher_SpeedDropLearning(LAUNCHER_SPEED_ASSOCIATION, now);
                }
                else if (launcher_speed_runtime.learning_blocked != 0u)
                {
                    launcher_speed.waiting = 0u;
                    Launcher_SpeedClearSamples();
                }
                else
                {
                    launcher_speed.waiting = 0u;
                    Launcher_SpeedLearn(speed, 0u);
                }
            }
            else if ((launcher_speed_runtime.fault == LAUNCHER_SPEED_TIMEOUT) ||
                     (launcher_speed_runtime.fault == LAUNCHER_SPEED_ASSOCIATION))
            {
                /* 恢复样本不参与学习 */
                launcher_speed_runtime.fault = LAUNCHER_SPEED_OK;
                launcher_dial.trigger_ready = 0u;
                launcher_speed_runtime.rearm_tick = now;
                Launcher_SpeedClearSamples();
            }
        }
        else if ((new_event != 0u) && (mode != 0u) &&
                 (launcher_dial.state == LAUNCHER_REPEAT))
        {
            launcher_speed.association_count++;
            Launcher_SpeedClearSamples();
        }
        else if ((new_event != 0u) && (launcher_speed.waiting != 0u))
        {
            Launcher_SpeedDropLearning(LAUNCHER_SPEED_ASSOCIATION, now);
        }
        if ((launcher_speed.waiting != 0u) &&
            ((uint32_t)(now - launcher_speed.wait_tick) >= LAUNCHER_SPEED_WAIT_MS))
        {
            Launcher_SpeedDropLearning(LAUNCHER_SPEED_TIMEOUT, now);
        }
        if ((launcher_dial.state == LAUNCHER_REPEAT) && (request != 0u) &&
            ((uint32_t)(now - launcher_speed_runtime.repeat_tick) >= LAUNCHER_SPEED_WAIT_MS))
        {
            launcher_speed.timeout_count++;
            launcher_speed_runtime.repeat_tick = now;
            launcher_speed_runtime.repeat_ready_seen = 0u;
            Launcher_SpeedClearSamples();
        }
    }
    launcher_speed_runtime.last_source = launcher_speed.source_ready;
    if ((request == 0u) || (vehicle_on == 0u))
    {
        launcher_speed.waiting = 0u;
        launcher_speed_runtime.reserved = 0u;
        Launcher_SpeedClearSamples();
    }
    if (launcher_speed.guard_latched == 0u)
    {
        launcher_speed.target_rpm = (mode != 0u) ?
            launcher_speed.repeat_target_rpm : launcher_speed.single_target_rpm;
    }
    launcher_speed.block_reason = (launcher_speed.guard_latched != 0u) ?
        LAUNCHER_SPEED_HIGH : launcher_speed_runtime.fault;
    if ((launcher_speed.block_reason == LAUNCHER_SPEED_OK) &&
        ((uint32_t)(now - launcher_speed_runtime.rearm_tick) < LAUNCHER_SPEED_REARM_MS))
    {
        launcher_speed.block_reason = LAUNCHER_SPEED_REARM;
    }
    launcher_speed.feed_ready = ((launcher_speed.source_ready != 0u) &&
        (launcher_speed.block_reason == LAUNCHER_SPEED_OK)) ? 1u : 0u;
}

static uint8_t Launcher_SpeedReserve(void)
{
    Board_Speed_Pkt_t snapshot;
    uint32_t now;
    Board_GetSpeedSnapshot(&snapshot);
    now = HAL_GetTick();
#if !LAUNCHER_NO_REFEREE_DEBUG
    if ((snapshot.event_seq != launcher_speed_runtime.last_seq) ||
        (snapshot.age_ms == UINT16_MAX) || (snapshot.seen == 0u) ||
        ((uint32_t)(now - snapshot.rx_tick) >= LAUNCHER_SPEED_LINK_MS))
    {
        return 0u;
    }
#endif
    /* 重叠反馈只隔离学习 */
    if (launcher_speed.waiting != 0u)
    {
        Launcher_SpeedDropLearning(LAUNCHER_SPEED_ASSOCIATION, now);
    }
    if (launcher_speed_runtime.learning_blocked != 0u)
    {
        launcher_speed_runtime.learning_tick = now;
    }
    launcher_speed.pending_seq = snapshot.event_seq;
    launcher_speed_runtime.reserved = 1u;
    return 1u;
}

static void Launcher_SpeedStart(uint32_t now)
{
    now = HAL_GetTick();
    launcher_speed.wait_tick = now;
    launcher_speed.waiting = 1u;
    launcher_speed_runtime.reserved = 0u;
    launcher_speed_runtime.press_single_started = 1u;
    if (launcher_speed_runtime.learning_blocked != 0u)
    {
        launcher_speed_runtime.learning_tick = now;
    }
    launcher_fric_ready_count = 0u;
    launcher.fric_ready = 0u;
    launcher_dial.trigger_ready = 0u;
}

/* 左/右摩擦轮是否在线 */
static uint8_t Launcher_FricOnline(uint8_t index)
{
    return ((rm_motor[index].state != NULL) &&
            (rm_motor[index].state->status == DEV_ONLINE) &&
            (rm_motor[index].rx_info->feedback_seq != 0u) &&
            ((HAL_GetTick() - rm_motor[index].rx_info->feedback_tick) <=
             LAUNCHER_FEEDBACK_TIMEOUT_MS)) ? 1u : 0u;
}

/* 拨盘是否在线 */
static uint8_t Launcher_DialOnline(void)
{
    return ((dail_motor.KT_motor_info.state_info.work_state == M_ONLINE) &&
            (dail_motor.KT_motor_info.rx_info.feedback_seq != 0u) &&
            ((HAL_GetTick() - dail_motor.KT_motor_info.rx_info.feedback_tick) <=
             LAUNCHER_FEEDBACK_TIMEOUT_MS)) ? 1u : 0u;
}

static uint8_t Launcher_HeatConfigValid(void)
{
    return ((LAUNCHER_HEAT_PER_SHOT > 0.0f) &&
            (LAUNCHER_DIAL_ONE_SHOT_ANGLE > 0.0f) &&
            (LAUNCHER_HEAT_MAX_RATE > 0.0f) &&
            (LAUNCHER_HEAT_MARGIN >= LAUNCHER_HEAT_PER_SHOT) &&
            (LAUNCHER_HEAT_STOP >= LAUNCHER_HEAT_MARGIN) &&
            (LAUNCHER_HEAT_RESUME > LAUNCHER_HEAT_STOP) &&
            (LAUNCHER_HEAT_SATURATE >= LAUNCHER_HEAT_RESUME) &&
            (LAUNCHER_HEAT_WARN > LAUNCHER_HEAT_SATURATE)) ? 1u : 0u;
}

static void Launcher_HeatRefreshRate(void)
{
    float balanced_rate;
    float max_rate = LAUNCHER_HEAT_MAX_RATE;
    float mechanical_rate;
    launcher_heat.remaining = launcher_heat.heat_limit - launcher_heat.heat;
    launcher_heat.target_rate = 0.0f;
    if ((Launcher_HeatConfigValid() == 0u) || (launcher_heat.ready == 0u))
    {
        launcher_heat.blocked = 1u;
        return;
    }
    if (launcher_heat.remaining < LAUNCHER_HEAT_STOP)
    {
        launcher_heat.blocked = 1u;
    }
    else if (launcher_heat.remaining >= LAUNCHER_HEAT_RESUME)
    {
        launcher_heat.blocked = 0u;
    }
    if (launcher_heat.blocked != 0u)
    {
        return;
    }
    mechanical_rate = (float)LAUNCHER_DIAL_REPEAT_SPEED_DPS /
                      (LAUNCHER_DIAL_ONE_SHOT_ANGLE * 360.0f / 65536.0f);
    if (max_rate > mechanical_rate)
    {
        max_rate = mechanical_rate;
    }
    balanced_rate = constrain(launcher_heat.cooling_rate / LAUNCHER_HEAT_PER_SHOT,
                             0.0f, max_rate);
    if (launcher_heat.remaining >= LAUNCHER_HEAT_WARN)
    {
        launcher_heat.target_rate = max_rate;
    }
    else if (launcher_heat.remaining >= LAUNCHER_HEAT_SATURATE)
    {
        launcher_heat.target_rate = balanced_rate + (max_rate - balanced_rate) *
            (launcher_heat.remaining - LAUNCHER_HEAT_SATURATE) /
            (LAUNCHER_HEAT_WARN - LAUNCHER_HEAT_SATURATE);
    }
    else
    {
        launcher_heat.target_rate = balanced_rate;
    }
}

static void Launcher_HeatObserveFriction(uint8_t index,
                                        launcher_fric_observation_t *observation)
{
    uint32_t irq_state = __get_PRIMASK();
    rm_rx_t *feedback = rm_motor[index].rx_info;
    __disable_irq();
    observation->current_a = feedback->torque_current;
    observation->speed_rpm = (float)feedback->encoder_speed;
    observation->feedback_tick = feedback->feedback_tick;
    observation->feedback_seq = feedback->feedback_seq;
    observation->online = Launcher_FricOnline(index);
    __set_PRIMASK(irq_state);
    observation->feedback_age_ms = HAL_GetTick() - observation->feedback_tick;
}

static void Launcher_HeatUpdate(uint32_t now)
{
#if !LAUNCHER_HEAT_TRAINING_ENABLE
    Board_Heat_Pkt_t snapshot;
    uint8_t live;
#endif
    uint32_t elapsed = now - launcher_heat_runtime.update_tick;
    uint32_t encoder = (uint32_t)dail_motor.KT_motor_info.rx_info.encoder_sum;
    uint32_t raw_delta;
    int64_t delta;
    launcher_heat_runtime.update_tick = now;
    launcher_heat.heat = fmaxf(0.0f, launcher_heat.heat -
                              launcher_heat.cooling_rate * ((float)elapsed * 0.001f));

    if (launcher.dial_online == 0u)
    {
        launcher_heat_runtime.encoder_valid = 0u;
        launcher_heat_runtime.repeat_tracking = 0u;
    }
    else if (launcher_heat_runtime.encoder_valid == 0u)
    {
        launcher_heat_runtime.encoder_prev = encoder;
        launcher_heat_runtime.encoder_valid = 1u;
    }
    else
    {
        /* 模减避免累计编码器跨界 */
        raw_delta = encoder - launcher_heat_runtime.encoder_prev;
        delta = (raw_delta <= 0x7FFFFFFFu) ? (int64_t)raw_delta :
                (int64_t)raw_delta - 4294967296LL;
        launcher_heat_runtime.encoder_prev = encoder;
        if (LAUNCHER_DIAL_ANGLE_SIGN < 0.0f)
        {
            delta = -delta;
        }
        if (LAUNCHER_DIAL_DIRECTION < 0.0f)
        {
            delta = -delta;
        }
        if (launcher_heat_runtime.repeat_tracking != 0u)
        {
            launcher_heat_runtime.travel += delta;
            if (launcher_heat_runtime.travel > launcher_heat_runtime.high_water)
            {
                launcher_heat.heat += LAUNCHER_HEAT_PER_SHOT *
                    (float)(launcher_heat_runtime.travel - launcher_heat_runtime.high_water) /
                    LAUNCHER_DIAL_ONE_SHOT_ANGLE;
                launcher_heat_runtime.high_water = launcher_heat_runtime.travel;
            }
            if (((launcher_dial.state == LAUNCHER_READY) ||
                 (launcher_dial.state == LAUNCHER_SLEEP)) &&
                (fabsf((float)dail_motor.KT_motor_info.rx_info.speed) <=
                 (float)LAUNCHER_DIAL_BRAKE_STOP_SPEED_DPS))
            {
                launcher_heat_runtime.repeat_tracking = 0u;
            }
        }
    }

#if LAUNCHER_HEAT_TRAINING_ENABLE
    launcher_heat.source = LAUNCHER_HEAT_TRAINING;
    launcher_heat.heat_limit = LAUNCHER_HEAT_TRAINING_LIMIT;
    launcher_heat.cooling_rate = LAUNCHER_HEAT_TRAINING_COOLING;
    launcher_heat.ready = ((LAUNCHER_HEAT_TRAINING_LIMIT > LAUNCHER_HEAT_RESUME) &&
                          (LAUNCHER_HEAT_TRAINING_COOLING > 0.0f)) ? 1u : 0u;
    launcher_heat_runtime.seq_seen = 0u;
#else
    Board_GetHeatSnapshot(&snapshot);
    live = ((snapshot.seen != 0u) &&
            ((uint32_t)(HAL_GetTick() - snapshot.rx_tick) <
             LAUNCHER_HEAT_D3_TIMEOUT_MS)) ? 1u : 0u;
    if ((live != 0u) && ((snapshot.flags & 0x01u) != 0u) &&
        (snapshot.heat_limit != 0u))
    {
        launcher_heat.heat_limit = (float)snapshot.heat_limit;
        launcher_heat.cooling_rate = (float)snapshot.cooling_rate;
    }
    if ((live != 0u) && ((snapshot.flags & 0x02u) != 0u))
    {
        if ((launcher_heat.ready == 0u) || (launcher_heat_runtime.seq_seen == 0u) ||
            (launcher_heat_runtime.heat_seq != snapshot.heat_seq))
        {
            launcher_heat.referee_heat = (float)snapshot.barrel_heat;
            /* 新源序号覆盖旧估算 */
            launcher_heat.heat = launcher_heat.referee_heat;
            launcher_heat_runtime.heat_seq = snapshot.heat_seq;
            launcher_heat_runtime.seq_seen = 1u;
        }
        if (((snapshot.flags & 0x01u) != 0u) && (snapshot.heat_limit != 0u))
        {
            launcher_heat.ready = 1u;
        }
    }
    else
    {
        launcher_heat_runtime.seq_seen = 0u;
    }
    launcher_heat.source = (launcher_heat.ready == 0u) ? LAUNCHER_HEAT_NONE :
        (((live != 0u) && (snapshot.flags == 0x03u)) ?
         LAUNCHER_HEAT_REFEREE : LAUNCHER_HEAT_ESTIMATE);
#endif
    Launcher_HeatObserveFriction(SHOOT_FRIC_L, &launcher_heat.fric_l);
    Launcher_HeatObserveFriction(SHOOT_FRIC_R, &launcher_heat.fric_r);
    Launcher_HeatRefreshRate();
}

static uint8_t Launcher_HeatReserveSingle(void)
{
    if ((launcher_heat.ready == 0u) || (launcher_heat.blocked != 0u) ||
        (launcher_heat.remaining < LAUNCHER_HEAT_STOP) ||
        ((launcher_heat.heat + LAUNCHER_HEAT_PER_SHOT) >
         (launcher_heat.heat_limit - LAUNCHER_HEAT_MARGIN)))
    {
        return 0u;
    }
    /* 预占保留至下次裁判校准 */
    launcher_heat_runtime.repeat_tracking = 0u;
    launcher_heat.heat += LAUNCHER_HEAT_PER_SHOT;
    Launcher_HeatRefreshRate();
    return 1u;
}

static void Launcher_HeatStartRepeat(void)
{
    if (launcher_heat_runtime.repeat_tracking == 0u)
    {
        launcher_heat_runtime.travel = 0;
        launcher_heat_runtime.high_water = 0;
        launcher_heat_runtime.repeat_tracking = 1u;
    }
}

/* 拨盘角度按配置方向取符号 */
static int32_t Launcher_DialAngle(void)
{
    int32_t raw = dail_motor.KT_motor_info.rx_info.encoder_sum; /* 累计编码器值 */

    return (LAUNCHER_DIAL_ANGLE_SIGN < 0.0f) ? -raw : raw;
}

static int64_t Launcher_AbsInt64(int64_t value)
{
    return (value < 0) ? -value : value;
}

/* 调参参数恢复宏默认值 */
static void Launcher_TuneDefault(void)
{
    memset(&launcher_tune, 0, sizeof(launcher_tune));
    launcher_tune.current_limit_raw = LAUNCHER_DIAL_CURRENT_LIMIT;
    launcher_tune.single_speed_dps = LAUNCHER_DIAL_SINGLE_SPEED_DPS;
    launcher_tune.single_decel_dps2 = LAUNCHER_DIAL_SINGLE_DECEL_DPS2;
    launcher_tune.single_min_speed_dps = LAUNCHER_DIAL_SINGLE_MIN_SPEED_DPS;
    launcher_tune.repeat_speed_dps = 0.0f;
    launcher_tune.repeat_accel_dps2 = LAUNCHER_DIAL_REPEAT_ACCEL_DPS2;
    launcher_tune.repeat_stall_speed_dps = LAUNCHER_DIAL_REPEAT_STALL_SPEED_DPS;
    launcher_tune.repeat_stall_output_raw = LAUNCHER_DIAL_REPEAT_STALL_OUTPUT_RAW;
    launcher_tune.repeat_stall_ms = LAUNCHER_DIAL_REPEAT_STALL_MS;
    launcher_tune.jam_current_raw = (float)LAUNCHER_DIAL_JAM_CURRENT_RAW;
    launcher_tune.jam_speed_dps = (float)LAUNCHER_DIAL_JAM_SPEED_DPS;
    launcher_tune.jam_confirm_ms = LAUNCHER_PROTECT_CONFIRM_MS;
    launcher_tune.progress_ms = LAUNCHER_PROTECT_PROGRESS_MS;
    launcher_tune.progress_counts = LAUNCHER_PROTECT_PROGRESS_COUNTS;
    launcher_tune.progress_output_raw = LAUNCHER_PROTECT_OUTPUT_RAW;
    launcher_tune.single_stall_speed_dps = LAUNCHER_DIAL_SINGLE_STALL_SPEED_DPS;
    launcher_tune.single_stall_output_raw = LAUNCHER_DIAL_SINGLE_STALL_OUTPUT_RAW;
    launcher_tune.single_stall_ms = LAUNCHER_DIAL_SINGLE_STALL_MS;
    launcher_tune.single_reverse_counts = LAUNCHER_DIAL_SINGLE_REVERSE_ANGLE;
    launcher_tune.settle_speed_dps = (float)LAUNCHER_DIAL_SINGLE_SETTLE_SPEED_DPS;
    launcher_tune.settle_ms = LAUNCHER_DIAL_SINGLE_SETTLE_MS;
}

static float Launcher_TuneClampF(float value, float min, float max)
{
    if ((value != value) || (value < min) || (value > max))
    {
        launcher_tune.par_clamped++;
        return (value > max) ? max : min;
    }
    return value;
}

static uint32_t Launcher_TuneClampU(uint32_t value, uint32_t min, uint32_t max)
{
    if ((value < min) || (value > max))
    {
        launcher_tune.par_clamped++;
        return (value > max) ? max : min;
    }
    return value;
}

/* 每周期截断在线参数，越界写回边界 */
static void Launcher_TuneClamp(void)
{
    launcher_tune.current_limit_raw =
        Launcher_TuneClampF(launcher_tune.current_limit_raw, 0.0f, 2000.0f);
    launcher_tune.single_speed_dps =
        Launcher_TuneClampF(launcher_tune.single_speed_dps, 100.0f,
                            (float)LAUNCHER_DIAL_MAX_SPEED_DPS);
    launcher_tune.single_decel_dps2 =
        Launcher_TuneClampF(launcher_tune.single_decel_dps2, 1000.0f, 500000.0f);
    launcher_tune.single_min_speed_dps =
        Launcher_TuneClampF(launcher_tune.single_min_speed_dps, 0.0f, 2000.0f);
    launcher_tune.repeat_speed_dps =
        Launcher_TuneClampF(launcher_tune.repeat_speed_dps, 0.0f,
                            (float)LAUNCHER_DIAL_REPEAT_SPEED_DPS);
    launcher_tune.repeat_accel_dps2 =
        Launcher_TuneClampF(launcher_tune.repeat_accel_dps2, 0.0f, 500000.0f);
    launcher_tune.repeat_stall_speed_dps =
        Launcher_TuneClampF(launcher_tune.repeat_stall_speed_dps, 0.0f, 2000.0f);
    launcher_tune.repeat_stall_output_raw =
        Launcher_TuneClampF(launcher_tune.repeat_stall_output_raw, 100.0f, 2000.0f);
    launcher_tune.repeat_stall_ms =
        Launcher_TuneClampU(launcher_tune.repeat_stall_ms, 20u, 1000u);
    launcher_tune.jam_current_raw =
        Launcher_TuneClampF(launcher_tune.jam_current_raw, 100.0f, 2000.0f);
    launcher_tune.jam_speed_dps =
        Launcher_TuneClampF(launcher_tune.jam_speed_dps, 0.0f, 500.0f);
    launcher_tune.jam_confirm_ms =
        Launcher_TuneClampU(launcher_tune.jam_confirm_ms, 20u, 2000u);
    launcher_tune.progress_ms =
        Launcher_TuneClampU(launcher_tune.progress_ms, 50u, 2000u);
    launcher_tune.progress_counts =
        Launcher_TuneClampF(launcher_tune.progress_counts, 0.0f, 65536.0f);
    launcher_tune.progress_output_raw =
        Launcher_TuneClampF(launcher_tune.progress_output_raw, 100.0f, 2000.0f);
    launcher_tune.single_stall_speed_dps =
        Launcher_TuneClampF(launcher_tune.single_stall_speed_dps, 0.0f, 1000.0f);
    launcher_tune.single_stall_output_raw =
        Launcher_TuneClampF(launcher_tune.single_stall_output_raw, 100.0f, 2000.0f);
    launcher_tune.single_stall_ms =
        Launcher_TuneClampU(launcher_tune.single_stall_ms, 20u, 1000u);
    launcher_tune.single_reverse_counts =
        Launcher_TuneClampF(launcher_tune.single_reverse_counts, 4096.0f, 49152.0f);
    launcher_tune.settle_speed_dps =
        Launcher_TuneClampF(launcher_tune.settle_speed_dps, 5.0f, 3000.0f);
    launcher_tune.settle_ms =
        Launcher_TuneClampU(launcher_tune.settle_ms, 0u, 200u);
}

/* 记录堵转判定瞬间的快照 */
static void Launcher_TuneJamRecord(uint8_t path, const KT_motor_rx_info_t *feedback,
                                   uint32_t now)
{
    launcher_tune.jam_path = path;
    launcher_tune.jam_state = (uint8_t)launcher_dial.state;
    launcher_tune.jam_speed = feedback->speed;
    launcher_tune.jam_current = feedback->current;
    launcher_tune.jam_output = launcher_dial.output_current_raw;
    launcher_tune.jam_events++;
    launcher_tune.jam_tick = now;
}

/* 判断拨盘是否到达目标容差 */
static uint8_t Launcher_DialAtTarget(int64_t target)
{
    int64_t error = target - (int64_t)Launcher_DialAngle(); /* 目标残差 */

    return (Launcher_AbsInt64(error) <=
            (int64_t)LAUNCHER_DIAL_STOP_ERROR) ? 1u : 0u;
}

/* 下一发目标：先把当前角就近归到格位，再向供弹方向加一格，
   这样超时或连发停在半格时，下一发会补回格位而不是继续偏 */
static int64_t Launcher_DialNextCell(void)
{
    return LauncherProfile_NextCell((int64_t)Launcher_DialAngle(), launcher_dial_grid,
                                    (LAUNCHER_DIAL_DIRECTION < 0.0f) ? -1 : 1,
                                    (int64_t)LAUNCHER_DIAL_ONE_SHOT_ANGLE);
}

/* 以力矩模式下发拨盘电流 */
static void Launcher_DialApplyTorque(int16_t current)
{
    if (launcher_dial.jam_locked != 0u) return;
    launcher_dial.output_current_raw = current;
    launcher_dial.torque_tx_status = (uint8_t)HAL_ERROR;
    if ((dail_motor.W_iqControl != NULL) && (dail_motor.tx_W_cmd != NULL))
    {
        dail_motor.W_iqControl(&dail_motor, current);
        launcher_dial.torque_tx_status = (uint8_t)
            dail_motor.tx_W_cmd(&dail_motor, TORQUE_CLOSE_LOOP_ID);
    }
}

/* 清空拨盘 PID 历史状态 */
static void Launcher_DialClearPid(void)
{
    integral_to_zero(&launcher_dial_speed_pid);
    integral_to_zero(&launcher_dial_repeat_pid);
    integral_to_zero(&launcher_dial_brake_pid);
    integral_to_zero(&launcher_dial_hold_angle_pid);
    integral_to_zero(&launcher_dial_hold_speed_pid);
}

/* 安全停机，保留重试间隔 */
static HAL_StatusTypeDef Launcher_DialStop(void)
{
    Launcher_DialClearPid();
    if (dail_motor.tx_W_cmd == NULL)
    {
        return HAL_ERROR;
    }

    return dail_motor.tx_W_cmd(&dail_motor, MOTOR_STOP_ID);
}

/* 拨盘进入闭环运行 */
static HAL_StatusTypeDef Launcher_DialRun(void)
{
    if ((launcher_dial.jam_locked != 0u) || (dail_motor.tx_W_cmd == NULL))
    {
        return HAL_ERROR;
    }

    return dail_motor.tx_W_cmd(&dail_motor, MOTOR_RUN_ID);
}

/* 单发/反退：按剩余距离规划速度目标，速度环出力矩。
   远处按巡航转速推进，遇阻转速下降时速度误差变大、输出自动升到限幅；
   近目标按减速度收速，进到位容差后速度目标为0并清积分，防止余量推过目标 */
static void Launcher_DialProfileControl(int64_t target)
{
    float remain;           /* 剩余距离，count */
    float speed_target;     /* 规划速度目标，deg/s */
    int16_t current_output; /* 速度环输出的力矩电流 */

    if (Launcher_DialOnline() == 0u)
    {
        Launcher_DialClearPid();
        Launcher_DialApplyTorque(0);
        return;
    }

    remain = (float)(target - (int64_t)Launcher_DialAngle());
    speed_target = LauncherProfile_Speed(remain, LAUNCHER_DIAL_STOP_ERROR,
                                         launcher_tune.single_speed_dps,
                                         launcher_tune.single_decel_dps2,
                                         launcher_tune.single_min_speed_dps);
    if (speed_target == 0.0f) integral_to_zero(&launcher_dial_speed_pid);
    launcher_dial.speed_target_dps = speed_target;

    launcher_dial_speed_pid.target = speed_target; /* 速度目标 */
    launcher_dial_speed_pid.measure =
        LAUNCHER_DIAL_SPEED_SIGN *
        (float)dail_motor.KT_motor_info.rx_info.speed; /* 反馈速度 */
    launcher_dial_speed_pid.err =
        launcher_dial_speed_pid.target - launcher_dial_speed_pid.measure;
    single_pid_ctrl(&launcher_dial_speed_pid);

    current_output = (int16_t)constrain( /* 电流输出限幅 */
        LAUNCHER_DIAL_OUTPUT_SIGN * launcher_dial_speed_pid.out,
        -launcher_tune.current_limit_raw,
        launcher_tune.current_limit_raw);
    Launcher_DialApplyTorque(current_output);
}

/* 连发独立速度环 */
static void Launcher_DialSpeedControl(void)
{
    int16_t current_output; /* 连发速度环输出 */

    if (Launcher_DialOnline() == 0u)
    {
        Launcher_DialClearPid();
        Launcher_DialApplyTorque(0);
        return;
    }

    launcher_dial_repeat_pid.target = /* 连发目标速度 */
        LAUNCHER_DIAL_DIRECTION * launcher_heat.target_rate *
        (LAUNCHER_DIAL_ONE_SHOT_ANGLE * 360.0f / 65536.0f);
    /* 调参：固定转速仅在热量允许连发时替代射频换算 */
    if ((launcher_tune.repeat_speed_dps > 0.0f) && (launcher_heat.target_rate > 0.0f))
    {
        launcher_dial_repeat_pid.target = LAUNCHER_DIAL_DIRECTION * launcher_tune.repeat_speed_dps;
    }
    /* 斜坡：起步不让速度误差阶跃到满输出；step 0 不限 */
    launcher_dial_repeat_ref = LauncherProfile_Ramp(launcher_dial_repeat_ref,
        launcher_dial_repeat_pid.target, launcher_tune.repeat_accel_dps2 * 0.001f);
    launcher_dial_repeat_pid.target = launcher_dial_repeat_ref;
    launcher_dial.speed_target_dps = launcher_dial_repeat_pid.target;
    launcher_dial_repeat_pid.measure =
        LAUNCHER_DIAL_SPEED_SIGN *
        (float)dail_motor.KT_motor_info.rx_info.speed;
    launcher_dial_repeat_pid.err =
        launcher_dial_repeat_pid.target - launcher_dial_repeat_pid.measure;
    single_pid_ctrl(&launcher_dial_repeat_pid);

    current_output = (int16_t)constrain( /* 连发电流限幅 */
        LAUNCHER_DIAL_OUTPUT_SIGN * launcher_dial_repeat_pid.out,
        -launcher_tune.current_limit_raw,
        launcher_tune.current_limit_raw);
    Launcher_DialApplyTorque(current_output);
}

/* 制动后接管停止位置 */
static void Launcher_DialBrakeControl(void)
{
    int16_t current_output;

    if (Launcher_DialOnline() == 0u)
    {
        Launcher_DialClearPid();
        Launcher_DialApplyTorque(0);
        return;
    }

    launcher_dial_brake_pid.target = 0.0f;
    launcher_dial.speed_target_dps = 0.0f;
    launcher_dial_brake_pid.measure =
        LAUNCHER_DIAL_SPEED_SIGN *
        (float)dail_motor.KT_motor_info.rx_info.speed;
    launcher_dial_brake_pid.err =
        launcher_dial_brake_pid.target -
        launcher_dial_brake_pid.measure;
    single_pid_ctrl(&launcher_dial_brake_pid);

    current_output = (int16_t)constrain(
        LAUNCHER_DIAL_OUTPUT_SIGN * launcher_dial_brake_pid.out,
        -launcher_tune.current_limit_raw,
        launcher_tune.current_limit_raw);
    Launcher_DialApplyTorque(current_output);
}

static void Launcher_DialJamCancel(void)
{
    launcher_jam.event = 0u;
    launcher_jam.verify_tracking = 0u;
    launcher_jam.single_reverse = 0u;
    if (launcher_dial.jam_locked == 0u)
    {
        launcher_dial.jam_phase = LAUNCHER_JAM_IDLE;
    }
}

static void Launcher_DialReject(launcher_dial_reject_e reason)
{
    if ((reason != LAUNCHER_DIAL_REJECT_FRIC) &&
        (reason != LAUNCHER_DIAL_REJECT_SPEED))
    {
        launcher_keyboard_press_ready = 0u;
    }
    launcher_speed_runtime.press_single_started = 0u;
    launcher_dial.reject_reason = reason;
    launcher_dial.rejected_count++;
    launcher_dial.trigger_ready = 0u;
}

static void Launcher_DialEnterHold(uint32_t now, uint8_t capture)
{
    Launcher_DialJamCancel();
    if (capture != 0u)
    {
        launcher_dial_target = (int64_t)Launcher_DialAngle();
    }
    launcher_dial.state = LAUNCHER_READY;
    launcher_dial.state_tick = now;
    launcher_dial.settling = 0u;
    launcher.jam_tick = 0u;
    Launcher_DialClearPid();
    launcher_dial_hold_tx_tick = now - LAUNCHER_DIAL_HOLD_TX_INTERVAL_MS;
    launcher_dial_hold_active_tick = now;
}

static void Launcher_DialEnterBrake(uint32_t now)
{
    Launcher_DialJamCancel();
    launcher_click.authorized = 0u;
    launcher_keyboard_press_ready = 0u;
    launcher_speed_runtime.press_single_started = 0u;
    launcher_dial.trigger_ready = 0u;
    launcher_dial.state = LAUNCHER_STOPPING;
    launcher_dial.state_tick = now;
    launcher_dial.settling = 0u;
    launcher.jam_tick = 0u;
    launcher_dial_stop_cell = 0u;
    Launcher_DialClearPid();
}

/* 连发松手：按单发规划减速停到刹得住的下一格，避免停在半格把弹压在摩擦轮口。
   转速高时可能多推出1发；热量停发、排堵中或离线时照旧原地制动 */
static void Launcher_DialEnterRepeatStop(uint32_t now)
{
    float speed = fabsf((float)dail_motor.KT_motor_info.rx_info.speed);
    Launcher_DialEnterBrake(now);
    if ((Launcher_DialOnline() == 0u) || (launcher_dial.jam_phase != LAUNCHER_JAM_IDLE) ||
        (launcher_heat.ready == 0u) || (launcher_heat.blocked != 0u) ||
        (launcher_heat.target_rate <= 0.0f)) return;
    launcher_dial_target = LauncherProfile_StopCell((int64_t)Launcher_DialAngle(),
        launcher_dial_grid, (LAUNCHER_DIAL_DIRECTION < 0.0f) ? -1 : 1,
        (int64_t)LAUNCHER_DIAL_ONE_SHOT_ANGLE, speed, launcher_tune.single_speed_dps,
        launcher_tune.single_decel_dps2, (int64_t)LAUNCHER_DIAL_STOP_ERROR);
    launcher_dial_stop_cell = 1u;
}

/* 进入连发：斜坡从当前实测转速起步，卡滞重新计时 */
static void Launcher_DialRepeatBegin(void)
{
    launcher_dial_repeat_ref = LAUNCHER_DIAL_SPEED_SIGN *
        (float)dail_motor.KT_motor_info.rx_info.speed;
    launcher_dial_stall_active = 0u;
}

/* 死区内保留速度阻尼 */
static void Launcher_DialHoldControl(void)
{
    int16_t current_output;
    uint32_t now = HAL_GetTick();
    uint32_t tx_interval;

    launcher_dial_hold_angle_pid.target = (float)launcher_dial_target;
    launcher_dial_hold_angle_pid.measure = (float)Launcher_DialAngle();
    launcher_dial_hold_angle_pid.err =
        (float)(launcher_dial_target - (int64_t)Launcher_DialAngle());
    single_pid_ctrl(&launcher_dial_hold_angle_pid);
    launcher_dial.speed_target_dps = launcher_dial_hold_angle_pid.out;

    launcher_dial_hold_speed_pid.target = launcher_dial.speed_target_dps;
    launcher_dial_hold_speed_pid.measure = LAUNCHER_DIAL_SPEED_SIGN *
        (float)dail_motor.KT_motor_info.rx_info.speed;
    launcher_dial_hold_speed_pid.err =
        launcher_dial_hold_speed_pid.target - launcher_dial_hold_speed_pid.measure;
    single_pid_ctrl(&launcher_dial_hold_speed_pid);
    current_output = (int16_t)constrain(
        LAUNCHER_DIAL_OUTPUT_SIGN * launcher_dial_hold_speed_pid.out,
        -launcher_tune.current_limit_raw, launcher_tune.current_limit_raw);
    if ((fabsf(launcher_dial_hold_angle_pid.err) > 0.0f) ||
        (fabsf(launcher_dial_hold_speed_pid.measure) >
         (float)LAUNCHER_DIAL_SETTLE_SPEED_DPS))
    {
        launcher_dial_hold_active_tick = now;
    }

    // NOTE: 纠偏保留快速阻尼
    tx_interval = ((now - launcher_dial_hold_active_tick) <
                   LAUNCHER_DIAL_HOLD_IDLE_CONFIRM_MS) ?
                  LAUNCHER_DIAL_HOLD_ACTIVE_TX_MS :
                  LAUNCHER_DIAL_HOLD_TX_INTERVAL_MS;
    if ((now - launcher_dial_hold_tx_tick) >= tx_interval)
    {
        Launcher_DialApplyTorque(current_output);
        launcher_dial_hold_tx_tick = now;
    }
}

static uint8_t Launcher_DialHoleHoldAllowed(uint32_t now)
{
    if (launcher_shoot.is_hole != 0u)
    {
        launcher_dial_last_is_hole = 1u;
        launcher_dial_hole_release_pending = 0u;
        return 0u;
    }

    if (launcher_dial_last_is_hole != 0u)
    {
        launcher_dial_last_is_hole = 0u;
        launcher_dial_hole_release_pending = 1u;
        launcher_dial_hole_release_tick = now;
    }

    // NOTE: 恢复不依赖升降到位
    if (launcher_dial_hole_release_pending != 0u)
    {
        if ((now - launcher_dial_hole_release_tick) <
            LAUNCHER_DIAL_HOLE_RELEASE_DELAY_MS)
        {
            return 0u;
        }
        launcher_dial_hole_release_pending = 0u;
    }

    return 1u;
}

/* 锁定期间只重发停止：用0x81不用0x80，0x80关闭后0x88恢复不了出力（实测解锁后指令493、反馈电流0） */
static void Launcher_DialJamDisable(uint32_t now)
{
    Launcher_DialClearPid();
    launcher_dial.speed_target_dps = 0.0f;
    launcher_dial.output_current_raw = 0;
    launcher_dial_target_synced = 0u;
    launcher_dial.settling = 0u;
    launcher_protection.recovery_phase = 0u;
    launcher.jam_tick = 0u;
    if ((now - launcher_dial_stop_tick) >= LAUNCHER_DIAL_SAFE_STOP_RETRY_MS)
    {
        launcher_dial_stop_tick = now;
        launcher_dial.stop_tx_status = (uint8_t)((dail_motor.tx_W_cmd != NULL) ?
            dail_motor.tx_W_cmd(&dail_motor, MOTOR_STOP_ID) : HAL_ERROR);
        launcher_dial_stopped = (launcher_dial.stop_tx_status == HAL_OK) ? 1u : 0u;
    }
}

/* 失能后禁止追赶旧目标 */
static void Launcher_DialSafeStop(uint32_t now)
{
    HAL_StatusTypeDef status;

    if (launcher_dial.jam_locked != 0u)
    {
        Launcher_DialJamDisable(now);
        return;
    }
    launcher_dial.speed_target_dps = 0.0f;
    launcher_dial.output_current_raw = 0;
    if ((launcher_dial_stopped == 0u) ||
        ((now - launcher_dial_stop_tick) >= LAUNCHER_DIAL_SAFE_STOP_RETRY_MS))
    {
        status = Launcher_DialStop();
        launcher_dial.stop_tx_status = (uint8_t)status;
        if (status == HAL_OK)
        {
            launcher_dial_stopped = 1u;
            launcher_dial_stop_tick = now;
        }
        else
        {
            Launcher_DialApplyTorque(0);
        }
    }
    launcher.jam_tick = 0u;
    launcher_dial_target_synced = 0u;
    launcher_dial.settling = 0u;
    launcher_protection.recovery_phase = 0u;
    Launcher_DialJamCancel();
}

static void Launcher_ProtectStop(uint8_t reason, uint32_t now)
{
    if (launcher_protection.active == 0u)
    {
        launcher_protection.count++;
        launcher_click.mid_pending = 0u;
    }
    launcher_click.pending = 0u;
    launcher_click.authorized = 0u;
    launcher_click.recover = 0u;
    launcher_protection.active = 1u;
    launcher_protection.reason = reason;
    launcher_protection.fault_tick = now;
    launcher_protection.released = 0u;
    launcher.fault = 1u;
    launcher.state = LAUNCHER_FAULT;
    launcher_dial.wait_single = 0u;
    launcher_dial.pending_single = 0u;
    launcher_speed_runtime.reserved = 0u;
    launcher_speed_runtime.press_single_started = 0u;
    launcher_press_authorized = 0u;
    launcher_keyboard_press_ready = 0u;
    launcher_dial.reject_reason = LAUNCHER_DIAL_REJECT_PROTECT;
    Launcher_DialApplyTorque(0);
    Launcher_DialSafeStop(now);
}

static void Launcher_DialJamLock(uint32_t now)
{
    // NOTE: 置锁前实际下发零力矩
    Launcher_DialApplyTorque(0);
    launcher_dial_target = (int64_t)Launcher_DialAngle();
    launcher_click.lock_tick = now;
    launcher_click.pending = 0u;
    launcher_click.authorized = 0u;
    launcher_click.recover = 0u;
    launcher_dial.jam_locked = 1u;
    launcher_click.mid_pending = 0u;
    launcher_jam.event = 0u;
    launcher_jam.verify_tracking = 0u;
    launcher_jam.single_reverse = 0u;
    launcher_dial.jam_phase = LAUNCHER_JAM_LOCKED;
    launcher_dial.hold_allowed = 0u;
    launcher_dial.feed_allowed = 0u;
    launcher_dial.pending_single = 0u;
    launcher_dial.wait_single = 0u;
    launcher_dial.trigger_ready = 0u;
    launcher_dial.reject_reason = LAUNCHER_DIAL_REJECT_PROTECT;
    launcher_speed_runtime.reserved = 0u;
    launcher_speed_runtime.press_single_started = 0u;
    launcher_press_authorized = 0u;
    launcher_keyboard_press_ready = 0u;
    launcher_dial_stop_tick = now - LAUNCHER_DIAL_SAFE_STOP_RETRY_MS;
    Launcher_DialJamDisable(now);
    launcher_dial.state = LAUNCHER_FAULT;
}

static void Launcher_DialJamReverse(uint32_t now, uint8_t single)
{
    int64_t angle = (int64_t)Launcher_DialAngle();
    if (single != 0u)
    {
        /* 记住没到的格位：反退超过半格时就近归格会落回上一格，重推须沿用原目标 */
        launcher_dial_retry_target = launcher_dial_target;
        launcher_dial_retry_valid = 1u;
    }
    launcher_dial_target = angle - (int64_t)(LAUNCHER_DIAL_DIRECTION *
        ((single != 0u) ? launcher_tune.single_reverse_counts : LAUNCHER_DIAL_REVERSE_ANGLE));
    launcher_dial.state = LAUNCHER_REVERSE;
    launcher_dial.state_tick = now;
    launcher_dial.jam_phase = LAUNCHER_JAM_REVERSE;
    launcher_jam.event = 0u;
    launcher_jam.verify_tracking = 0u;
    launcher_jam.single_reverse = single;
    if (single == 0u)
    {
        /* 以卡住点为基准：之后越过它一格才算排除 */
        launcher_jam.resume_angle = (int32_t)angle;
        launcher_jam.resume_valid = 1u;
    }
    launcher_safety.jam_ms = 0u;
    launcher_safety.dial_moving = 0u;
    Launcher_DialClearPid();
}

static void Launcher_DialJamRetry(uint32_t now)
{
    launcher_dial.jam_attempts++;
    launcher_jam_count++;
    if (launcher_dial.jam_attempts >= LAUNCHER_DIAL_JAM_MAX_ATTEMPTS)
    {
        Launcher_DialJamLock(now);
        return;
    }
    Launcher_DialJamReverse(now, 0u);
}

static void Launcher_DialJamResetUpdate(uint32_t now, uint8_t vehicle_on)
{
    uint8_t requested;
    if ((vehicle_on == 0u) ||
        ((now - launcher_d1_tick) > LAUNCHER_INPUT_TIMEOUT_MS))
    {
        launcher_click.mid_pending = 0u;
        return;
    }
    // NOTE: S2仅由D1确认
    // NOTE: 普通回中不清失败次数
    if ((launcher_shoot.s2_mid != 0u) && ((launcher_dial.jam_locked != 0u) ||
        ((launcher_protection.active != 0u) &&
         ((launcher_protection.reason == 1u) || (launcher_protection.reason == 2u)))))
        launcher_click.mid_pending = 1u;
    requested = ((launcher_click.recover != 0u) || (launcher_click.mid_pending != 0u));
    if (launcher_protection.active != 0u) return;
    if ((requested == 0u) ||
        ((launcher_dial.jam_locked != 0u) &&
         ((now - launcher_click.lock_tick) < LAUNCHER_PROTECT_COOLDOWN_MS))) return;
    if ((Launcher_DialOnline() == 0u) ||
        ((dail_motor.KT_motor_info.rx_info.errorState & 0x09u) != 0u) ||
        (fabsf((float)dail_motor.KT_motor_info.rx_info.current) >= launcher_tune.jam_current_raw)) return;
    launcher_click.recover = 0u;
    launcher_click.mid_pending = 0u;
    launcher_click.single_failures = 0u;
    launcher_dial.jam_attempts = 0u;
    if (launcher_dial.jam_locked != 0u)
    {
        launcher_dial.jam_locked = 0u;
        Launcher_DialJamCancel();
        launcher_dial_target = (int64_t)Launcher_DialAngle();
        launcher_dial_target_synced = 0u;
        launcher_dial.state = LAUNCHER_SLEEP;
        launcher_safety.run_tick = now - LAUNCHER_RECOVER_RETRY_MS;
        launcher_dial.reject_reason = LAUNCHER_DIAL_REJECT_NONE;
    }
}

/* 反退后正向走够一格，视为卡弹已排除，清零连发堵转次数（跨多次连发也有效） */
static void Launcher_DialJamProgressClear(void)
{
    uint32_t raw_delta;
    int64_t progress;
    if ((launcher_dial.jam_attempts == 0u) || (launcher_jam.resume_valid == 0u) ||
        (launcher_dial.jam_locked != 0u))
    {
        if (launcher_dial.jam_attempts == 0u) launcher_jam.resume_valid = 0u;
        return;
    }
    raw_delta = (uint32_t)Launcher_DialAngle() - (uint32_t)launcher_jam.resume_angle;
    progress = (raw_delta <= 0x7FFFFFFFu) ? (int64_t)raw_delta :
               (int64_t)raw_delta - 4294967296LL;
    if (LAUNCHER_DIAL_DIRECTION < 0.0f) progress = -progress;
    if (progress >= (int64_t)LAUNCHER_DIAL_ONE_SHOT_ANGLE)
    {
        launcher_dial.jam_attempts = 0u;
        launcher_jam.resume_valid = 0u;
        if (launcher_dial.jam_phase == LAUNCHER_JAM_VERIFY)
        {
            launcher_dial.jam_phase = LAUNCHER_JAM_IDLE;
            launcher_jam.verify_tracking = 0u;
        }
    }
}

static void Launcher_DialJamVerify(uint32_t now)
{
    KT_motor_rx_info_t feedback;
    uint32_t irq;
    uint32_t raw_delta;
    int64_t progress;
    if ((launcher_dial.jam_phase == LAUNCHER_JAM_IDLE) &&
        (launcher_dial.jam_attempts != 0u))
    {
        launcher_dial.jam_phase = LAUNCHER_JAM_VERIFY;
        launcher_jam.verify_tracking = 0u;
        launcher_jam.verify_seq = dail_motor.KT_motor_info.rx_info.feedback_seq;
    }
    if (launcher_dial.jam_phase != LAUNCHER_JAM_VERIFY) return;
    irq = __get_PRIMASK();
    __disable_irq();
    feedback = dail_motor.KT_motor_info.rx_info;
    __set_PRIMASK(irq);
    if ((Launcher_DialOnline() == 0u) ||
        ((float)feedback.speed * LAUNCHER_DIAL_SPEED_SIGN * LAUNCHER_DIAL_DIRECTION <=
         launcher_tune.jam_speed_dps))
    {
        launcher_jam.verify_tracking = 0u;
        return;
    }
    if (feedback.feedback_seq == launcher_jam.verify_seq) return;
    launcher_jam.verify_seq = feedback.feedback_seq;
    if (launcher_jam.verify_tracking == 0u)
    {
        launcher_jam.verify_tracking = 1u;
        launcher_jam.stable_tick = now;
        launcher_jam.stable_count = feedback.encoder_sum;
    }
    // NOTE: 模减兼容累计计数回绕
    raw_delta = (uint32_t)feedback.encoder_sum - (uint32_t)launcher_jam.stable_count;
    progress = (raw_delta <= 0x7FFFFFFFu) ? (int64_t)raw_delta :
               (int64_t)raw_delta - 4294967296LL;
    if (LAUNCHER_DIAL_ANGLE_SIGN * LAUNCHER_DIAL_DIRECTION < 0.0f) progress = -progress;
    if (((now - launcher_jam.stable_tick) >= LAUNCHER_DIAL_JAM_VERIFY_MS) &&
        (progress > (int64_t)LAUNCHER_DIAL_JAM_VERIFY_COUNTS))
    {
        launcher_dial.jam_attempts = 0u;
        Launcher_DialJamCancel();
    }
}

static void Launcher_DialJamDetected(uint32_t now, uint8_t shoot_level)
{
    if ((LAUNCHER_DIAL_JAM_ENABLE != 0u) && (launcher_dial.state == LAUNCHER_REPEAT))
    {
        if ((launcher_shoot.shoot_mode != 0u) && (shoot_level != 0u))
        {
            launcher_jam.event = 1u;
        }
    }
    else if (launcher_dial.state == LAUNCHER_SINGLE)
    {
        if (launcher_click.single_failures < LAUNCHER_SINGLE_JAM_LIMIT)
            launcher_click.single_failures++;
        launcher_jam_count++;
        launcher_click.pending = 0u;
        launcher_click.authorized = 0u;
        launcher_click.recover = 0u;
        launcher_press_authorized = 0u;
        launcher_keyboard_press_ready = 0u;
        launcher_speed_runtime.reserved = 0u;
        launcher_speed_runtime.press_single_started = 0u;
        launcher_dial.trigger_ready = 0u;
        if (launcher_click.single_failures >= LAUNCHER_SINGLE_JAM_LIMIT)
            Launcher_DialJamLock(now);
        else Launcher_DialJamReverse(now, 1u);
        launcher_safety.jam_ms = 0u;
        launcher_safety.dial_moving = 0u;
    }
    else Launcher_ProtectStop(1u, now);
}

static void Launcher_ProtectionUpdate(uint32_t now, uint8_t vehicle_on, uint8_t shoot_level)
{
    KT_motor_rx_info_t feedback;
    uint32_t irq = __get_PRIMASK();
    uint32_t dt = now - launcher_safety.update_tick;
    uint8_t moving;
    uint8_t fric_request;
    uint8_t fresh;
    __disable_irq();
    feedback = dail_motor.KT_motor_info.rx_info;
    __set_PRIMASK(irq);
    launcher_safety.update_tick = now;
    launcher_jam.event = 0u;
    if (dt > 20u) dt = 20u;
    fresh = ((feedback.feedback_seq != 0u) &&
             ((now - feedback.feedback_tick) <= LAUNCHER_FEEDBACK_TIMEOUT_MS));
    if (launcher_protection.active != 0u)
    {
        uint8_t mouse_down = launcher_remote.button_bits & 0x01u;
        if ((mouse_down == 0u) && (shoot_level == 0u)) launcher_protection.released = 1u;
        if (launcher_shoot.s2_mid != 0u) launcher_protection.released = 1u;
        if ((vehicle_on != 0u) && (fresh != 0u) &&
            (Launcher_FricOnline(SHOOT_FRIC_L) != 0u) &&
            (Launcher_FricOnline(SHOOT_FRIC_R) != 0u) &&
            (launcher_protection.released != 0u) &&
            (((launcher_click.pending != 0u) && (launcher_click.recover != 0u)) ||
             ((launcher_click.mid_pending != 0u) &&
              ((launcher_protection.reason == 1u) || (launcher_protection.reason == 2u))) ||
             ((launcher_shoot.ctrl_source == 0u) && (shoot_level != 0u) &&
              (launcher.last_shoot_level == 0u))) &&
            ((now - launcher_protection.fault_tick) >= LAUNCHER_PROTECT_COOLDOWN_MS) &&
            (fabsf((float)feedback.current) < launcher_tune.jam_current_raw) &&
            (fabsf((float)rm_motor[SHOOT_FRIC_L].rx_info->torque_current_raw) < LAUNCHER_PROTECT_FRIC_CURRENT_RAW) &&
            (fabsf((float)rm_motor[SHOOT_FRIC_R].rx_info->torque_current_raw) < LAUNCHER_PROTECT_FRIC_CURRENT_RAW) &&
            ((feedback.errorState & 0x09u) == 0u))
        {
            if (launcher_dial.jam_locked == 0u)
            {
                launcher_click.recover = 0u;
                launcher_click.mid_pending = 0u;
                if ((launcher_protection.reason == 1u) || (launcher_protection.reason == 2u))
                {
                    launcher_click.single_failures = 0u;
                    launcher_dial.jam_attempts = 0u;
                }
            }
            launcher_protection.active = 0u;
            launcher.fault = 0u;
            launcher.state = LAUNCHER_SLEEP;
            launcher_safety.jam_ms = 0u;
            launcher_safety.hold_ms = 0u;
            launcher_safety.fric_jam_ms[0] = 0u;
            launcher_safety.fric_jam_ms[1] = 0u;
            launcher_safety.fric_on = 0u;
        }
        return;
    }
    if ((LAUNCHER_PROTECT_ENABLE == 0u) || (vehicle_on == 0u))
    {
        launcher_safety.dial_moving = 0u;
        launcher_safety.fric_on = 0u;
        launcher_safety.jam_ms = 0u;
        launcher_safety.hold_ms = 0u;
        launcher_safety.fric_jam_ms[0] = 0u;
        launcher_safety.fric_jam_ms[1] = 0u;
        return;
    }
    moving = ((launcher_dial.state == LAUNCHER_REPEAT) ||
              ((launcher_dial.state == LAUNCHER_SINGLE) &&
               (Launcher_DialAtTarget(launcher_dial_target) == 0u)));
    if ((moving != 0u) && (launcher_safety.dial_moving == 0u))
    {
        launcher_safety.dial_start_tick = now;
        launcher_safety.progress_tick = now;
        launcher_safety.progress_angle = feedback.encoder_sum;
        launcher_safety.jam_ms = 0u;
    }
    launcher_safety.dial_moving = moving;
    if ((fresh != 0u) && (moving != 0u) &&
        ((now - launcher_safety.dial_start_tick) >= LAUNCHER_PROTECT_START_MS))
    {
        uint8_t low = (fabsf((float)feedback.speed) <= launcher_tune.jam_speed_dps);
        if ((low != 0u) && (fabsf((float)feedback.current) >= launcher_tune.jam_current_raw))
            launcher_safety.jam_ms += dt;
        else launcher_safety.jam_ms = 0u;
        if (launcher_safety.jam_ms >= launcher_tune.jam_confirm_ms)
        {
            if ((launcher_safety.jam_ms - dt) < launcher_tune.jam_confirm_ms)
                Launcher_TuneJamRecord(1u, &feedback, now);
            Launcher_DialJamDetected(now, shoot_level);
            if ((launcher.fault != 0u) || (launcher_dial.jam_locked != 0u) ||
                (launcher_dial.state == LAUNCHER_STOPPING) ||
                (launcher_dial.state == LAUNCHER_REVERSE)) return;
        }
        if (fabsf((float)launcher_dial.output_current_raw) < launcher_tune.progress_output_raw)
        {
            launcher_safety.progress_tick = now;
            launcher_safety.progress_angle = feedback.encoder_sum;
        }
        else if ((now - launcher_safety.progress_tick) >= launcher_tune.progress_ms)
        {
            /* 只计供弹方向位移，倒转不算进展；模减兼容累计回绕 */
            uint32_t raw_delta = (uint32_t)feedback.encoder_sum -
                                 (uint32_t)launcher_safety.progress_angle;
            float progress = (raw_delta <= 0x7FFFFFFFu) ? (float)raw_delta :
                             (float)((int64_t)raw_delta - 4294967296LL);
            if ((LAUNCHER_DIAL_ANGLE_SIGN * LAUNCHER_DIAL_DIRECTION) < 0.0f) progress = -progress;
            launcher_safety.progress_tick = now;
            launcher_safety.progress_angle = feedback.encoder_sum;
            if ((low != 0u) && (progress < launcher_tune.progress_counts))
            {
                Launcher_TuneJamRecord(2u, &feedback, now);
                Launcher_DialJamDetected(now, shoot_level);
                if ((launcher.fault != 0u) || (launcher_dial.jam_locked != 0u) ||
                    (launcher_dial.state == LAUNCHER_STOPPING) ||
                    (launcher_dial.state == LAUNCHER_REVERSE)) return;
            }
        }
    }
    else launcher_safety.jam_ms = 0u;
    if ((fresh != 0u) && (launcher_dial.state == LAUNCHER_READY) &&
        (fabsf((float)feedback.current) >= LAUNCHER_PROTECT_HOLD_CURRENT_RAW))
        launcher_safety.hold_ms += dt;
    else launcher_safety.hold_ms = 0u;
    if (launcher_safety.hold_ms >= LAUNCHER_PROTECT_HOLD_MS)
    {
        Launcher_ProtectStop(2u, now);
        return;
    }
    fric_request = (launcher_shoot.launch_state != 0u);
    if ((fric_request != 0u) && (launcher_safety.fric_on == 0u)) launcher_safety.fric_start_tick = now;
    launcher_safety.fric_on = fric_request;
    for (uint8_t i = 0u; i < SHOOT_FRIC_NUM; ++i)
    {
        rm_rx_t *rx = rm_motor[i].rx_info;
        if ((fric_request != 0u) &&
            ((now - launcher_safety.fric_start_tick) >= LAUNCHER_PROTECT_FRIC_START_MS) &&
            (rx->feedback_seq != 0u) && ((now - rx->feedback_tick) <= LAUNCHER_FEEDBACK_TIMEOUT_MS) &&
            (fabsf((float)rx->encoder_speed) <= LAUNCHER_PROTECT_FRIC_RPM) &&
            (fabsf((float)rx->torque_current_raw) >= LAUNCHER_PROTECT_FRIC_CURRENT_RAW))
            launcher_safety.fric_jam_ms[i] += dt;
        else launcher_safety.fric_jam_ms[i] = 0u;
        if (launcher_safety.fric_jam_ms[i] >= LAUNCHER_PROTECT_CONFIRM_MS)
        {
            Launcher_ProtectStop(3u, now);
            return;
        }
    }
}

static void Launcher_RecoveryUpdate(uint32_t now, uint8_t allowed)
{
    KT_motor_rx_info_t *rx = &dail_motor.KT_motor_info.rx_info;
    if ((now - launcher_safety.poll_tick) >= LAUNCHER_RECOVER_POLL_MS)
    {
        launcher_safety.poll_tick = now;
        dail_motor.tx_R_cmd(&dail_motor, STATE2_ID);
        dail_motor.tx_R_cmd(&dail_motor, STATE1_ID);
    }
    if ((allowed == 0u) || (launcher_dial.jam_locked != 0u) ||
        (Launcher_DialOnline() == 0u) ||
        (launcher_safety.rebase_count != rx->rebase_count) || ((rx->errorState & 0x09u) != 0u))
    {
        launcher_protection.recovery_phase = 0u;
        launcher_safety.rebase_count = rx->rebase_count;
        launcher_dial_target_synced = 0u;
        launcher_dial.wait_single = 0u;
        launcher_dial.pending_single = 0u;
        launcher_speed_runtime.reserved = 0u;
        launcher_press_authorized = 0u;
        launcher_keyboard_press_ready = 0u;
        return;
    }
    if (launcher_protection.recovery_phase == 0u)
    {
        if ((now - launcher_safety.run_tick) < LAUNCHER_RECOVER_RETRY_MS) return;
        launcher_safety.run_tick = now;
        launcher_safety.run_seq = rx->feedback_seq;
        Launcher_DialClearPid();
        Launcher_DialApplyTorque(0);
        if (launcher_dial.torque_tx_status != HAL_OK) return;
        launcher_dial.run_tx_status = (uint8_t)Launcher_DialRun();
        if (launcher_dial.run_tx_status == HAL_OK) launcher_protection.recovery_phase = 1u;
        return;
    }
    if (launcher_protection.recovery_phase == 1u)
    {
        if (rx->feedback_seq != launcher_safety.run_seq)
        {
            launcher_protection.recovery_phase = 2u;
            launcher_dial_stopped = 0u;
            launcher_dial_target_synced = 0u;
        }
        else if ((now - launcher_safety.run_tick) >= LAUNCHER_FEEDBACK_TIMEOUT_MS)
            launcher_protection.recovery_phase = 0u;
    }
}

static void Launcher_DialUpdate(uint32_t now, uint8_t single_rising,
                                uint8_t continuous)
{
    HAL_StatusTypeDef status;
    float speed = fabsf((float)dail_motor.KT_motor_info.rx_info.speed);
    launcher_dial_reject_e reason;

    if (launcher_dial.jam_locked != 0u)
    {
        Launcher_DialJamDisable(now);
        launcher_dial.state = LAUNCHER_FAULT;
        return;
    }

    if ((launcher_dial.pending_single != 0u) &&
        ((launcher_speed.source_ready == 0u) ||
         (launcher_speed.guard_latched != 0u) ||
         (launcher_speed_runtime.fault != LAUNCHER_SPEED_OK) ||
         (launcher_speed_runtime.reserved == 0u)))
    {
        Launcher_DialReject(LAUNCHER_DIAL_REJECT_SPEED);
        launcher_dial.pending_single = 0u;
        launcher_speed_runtime.reserved = 0u;
    }

    if (launcher_dial.hold_allowed == 0u)
    {
        launcher_speed_runtime.reserved = 0u;
        launcher_speed_runtime.press_single_started = 0u;
        launcher_dial.trigger_ready = 0u;
        reason = ((Board_HeartBeat.status != DEV_ONLINE) ||
                  (launcher.dial_online == 0u)) ?
                 LAUNCHER_DIAL_REJECT_OFFLINE : LAUNCHER_DIAL_REJECT_INTERLOCK;
        if (launcher_dial.pending_single != 0u)
        {
            Launcher_DialReject(reason);
            launcher_dial.pending_single = 0u;
        }
        if (single_rising != 0u)
        {
            Launcher_DialReject(reason);
        }
        launcher_dial.state = (launcher.fault != 0u) ?
                              LAUNCHER_FAULT : LAUNCHER_SLEEP;
        if ((Board_HeartBeat.status == DEV_ONLINE) &&
            (Board_Rx_Info.state_pkt.car_state != 0u) && (launcher.fault == 0u) &&
            (launcher_shoot.is_hole == 0u) &&
            (launcher_dial_hole_release_pending == 0u))
        {
            Launcher_DialApplyTorque(0);
            launcher_dial_target_synced = 0u;
        }
        else Launcher_DialSafeStop(now);
        return;
    }

    if (launcher_dial_target_synced == 0u)
    {
        launcher.dial_zero_angle = Launcher_DialAngle();
        /* 格位基准只在上电首次和编码器重建后建立，开关摩擦轮不重置 */
        if ((launcher_dial_grid_valid == 0u) ||
            (launcher_dial_grid_rebase != dail_motor.KT_motor_info.rx_info.rebase_count))
        {
            launcher_dial_grid = (int64_t)Launcher_DialAngle();
            launcher_dial_grid_rebase = dail_motor.KT_motor_info.rx_info.rebase_count;
            launcher_dial_grid_valid = 1u;
        }
        Launcher_DialEnterHold(now, 1u);
        launcher_dial_target_synced = 1u;
    }

    if (launcher_dial.feed_allowed == 0u)
    {
        launcher_speed_runtime.reserved = 0u;
        if (launcher_dial.pending_single != 0u)
        {
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_INTERLOCK);
            launcher_dial.pending_single = 0u;
            launcher_dial.trigger_ready = 0u;
        }
        if ((launcher_dial.state == LAUNCHER_SINGLE) ||
            (launcher_dial.state == LAUNCHER_REPEAT) ||
            (launcher_dial.state == LAUNCHER_REVERSE))
        {
            launcher_dial.reject_reason = LAUNCHER_DIAL_REJECT_INTERLOCK;
            Launcher_DialEnterBrake(now);
        }
    }
    else if ((launcher_heat.ready == 0u) ||
             (launcher_heat.heat > launcher_heat.heat_limit))
    {
        launcher_speed_runtime.reserved = 0u;
        if (launcher_dial.pending_single != 0u)
        {
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_HEAT);
            launcher_dial.pending_single = 0u;
            launcher_dial.trigger_ready = 0u;
        }
        if ((launcher_dial.state == LAUNCHER_SINGLE) ||
            (launcher_dial.state == LAUNCHER_REVERSE))
        {
            launcher_dial.reject_reason = LAUNCHER_DIAL_REJECT_HEAT;
            Launcher_DialEnterBrake(now);
        }
    }

    if (single_rising != 0u)
    {
        if (launcher_dial.feed_allowed == 0u)
        {
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_INTERLOCK);
        }
        else if ((launcher_dial.state != LAUNCHER_READY) ||
                 (launcher_dial.pending_single != 0u))
        {
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_BUSY);
        }
        else if (launcher_dial.trigger_ready == 0u)
        {
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_INTERLOCK);
        }
        else if (launcher_speed.feed_ready == 0u)
        {
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_SPEED);
        }
        else if (launcher.fric_ready == 0u)
        {
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_FRIC);
        }
        else if (Launcher_SpeedReserve() == 0u)
        {
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_SPEED);
        }
        else if (Launcher_HeatReserveSingle() == 0u)
        {
            launcher_speed_runtime.reserved = 0u;
            Launcher_DialReject(LAUNCHER_DIAL_REJECT_HEAT);
        }
        else
        {
            launcher_dial.pending_single = 1u;
            launcher_dial.pending_tick = now;
            launcher_dial.accepted_count++;
            launcher_dial.reject_reason = LAUNCHER_DIAL_REJECT_NONE;
        }
    }

    if ((launcher_dial.pending_single != 0u) &&
        ((now - launcher_dial.pending_tick) >= LAUNCHER_DIAL_START_TIMEOUT_MS))
    {
        Launcher_DialReject(LAUNCHER_DIAL_REJECT_START);
        launcher_dial.start_timeout_count++;
        launcher_dial.pending_single = 0u;
        launcher_dial.trigger_ready = 0u;
        launcher_speed_runtime.reserved = 0u;
    }

    if (launcher_dial_stopped != 0u)
    {
        status = Launcher_DialRun();
        launcher_dial.run_tx_status = (uint8_t)status;
        if (status != HAL_OK)
        {
            return;
        }
        launcher_dial_stopped = 0u;
    }

    if (launcher_dial.pending_single != 0u)
    {
        launcher_dial.pending_single = 0u;
        launcher_dial_single_start = (int64_t)Launcher_DialAngle();
        launcher_dial_target = Launcher_DialNextCell();
        if (launcher_dial_retry_valid != 0u)
        {
            launcher_dial_target = LauncherProfile_RetryTarget(
                launcher_dial_single_start, launcher_dial_retry_target,
                (LAUNCHER_DIAL_DIRECTION < 0.0f) ? -1 : 1,
                (int64_t)LAUNCHER_DIAL_ONE_SHOT_ANGLE, (int64_t)LAUNCHER_DIAL_STOP_ERROR,
                launcher_dial_target);
            launcher_dial_retry_valid = 0u;
        }
        launcher_dial.state = LAUNCHER_SINGLE;
        launcher_dial.state_tick = now;
        launcher_dial.settling = 0u;
        launcher.jam_tick = 0u;
        Launcher_DialClearPid();
        Launcher_SpeedStart(now);
        launcher_tune_overshoot = 0.0f;
        launcher_tune_peak = 0.0f;
        launcher_dial_stall_active = 0u;
    }

    continuous = ((continuous != 0u) &&
                  ((launcher_dial.trigger_ready != 0u) ||
                   (launcher_keyboard_press_ready != 0u))) ? 1u : 0u;
    if ((launcher_dial.jam_phase != LAUNCHER_JAM_IDLE) && (continuous == 0u) &&
        (launcher_jam.single_reverse == 0u))
    {
        Launcher_DialEnterBrake(now);
    }
    Launcher_DialJamProgressClear();
    if ((launcher_jam.event != 0u) && (continuous != 0u) &&
        (launcher_dial.state == LAUNCHER_REPEAT))
    {
        Launcher_DialJamRetry(now);
    }
    if (launcher_dial.jam_locked != 0u) return;
    switch (launcher_dial.state)
    {
    case LAUNCHER_READY:
#if LAUNCHER_REPEAT_ENABLE
        if ((continuous != 0u) && (launcher.fric_ready != 0u))
        {
            launcher_dial.state = LAUNCHER_REPEAT;
            launcher_dial.state_tick = now;
            launcher.jam_tick = 0u;
            launcher_speed_runtime.repeat_tick = now;
            launcher_speed_runtime.repeat_ready_tick = now;
            launcher_speed_runtime.repeat_ready_seen = 1u;
            Launcher_SpeedClearSamples();
            Launcher_HeatStartRepeat();
            Launcher_DialClearPid();
            Launcher_DialRepeatBegin();
        }
#endif
        break;

    case LAUNCHER_SINGLE:
#if LAUNCHER_REPEAT_ENABLE
        // NOTE: 等待达速不占单发计时
        if ((continuous != 0u) && (launcher_keyboard_press_ready != 0u) &&
            (launcher.fric_ready == 0u))
        {
            Launcher_DialEnterHold(now, 1u);
            break;
        }
        if ((continuous != 0u) && (launcher.fric_ready != 0u))
        {
            launcher_dial.state = LAUNCHER_REPEAT;
            launcher_dial.state_tick = now;
            launcher_dial.settling = 0u;
            launcher.jam_tick = 0u;
            launcher_speed_runtime.repeat_tick = now;
            launcher_speed_runtime.repeat_ready_tick = now;
            launcher_speed_runtime.repeat_ready_seen = 1u;
            Launcher_SpeedClearSamples();
            Launcher_HeatStartRepeat();
            Launcher_DialClearPid();
            Launcher_DialRepeatBegin();
            break;
        }
#endif
        {
            /* 调参观测：越过目标量与峰值转速 */
            float past = LAUNCHER_DIAL_DIRECTION *
                (float)((int64_t)Launcher_DialAngle() - launcher_dial_target);
            if (past > launcher_tune_overshoot) launcher_tune_overshoot = past;
            if (speed > launcher_tune_peak) launcher_tune_peak = speed;
        }
        if ((Launcher_DialAtTarget(launcher_dial_target) != 0u) &&
            (speed <= launcher_tune.settle_speed_dps))
        {
            if (launcher_dial.settling == 0u)
            {
                launcher_dial.settling = 1u;
                launcher_dial.settle_tick = now;
            }
            if ((now - launcher_dial.settle_tick) >= launcher_tune.settle_ms)
            {
                launcher_tune.single_ms = now - launcher_dial.state_tick;
                launcher_tune.single_overshoot = launcher_tune_overshoot;
                launcher_tune.single_peak_dps = launcher_tune_peak;
                launcher_tune.single_progress = LAUNCHER_DIAL_DIRECTION *
                    (float)((int64_t)Launcher_DialAngle() - launcher_dial_single_start);
                launcher_dial.completed_count++;
                launcher_click.single_failures = 0u;
                Launcher_DialEnterHold(now, 0u);
                break;
            }
        }
        else
        {
            launcher_dial.settling = 0u;
        }
        /* 卡滞快速判堵：低速且电流指令持续偏高，不等500ms超时，减少顶死发热 */
        if (LauncherProfile_Stalled(&launcher_dial_stall_active, &launcher_dial_stall_tick, now,
                                    speed, fabsf((float)launcher_dial.output_current_raw),
                                    launcher_tune.single_stall_speed_dps,
                                    launcher_tune.single_stall_output_raw,
                                    launcher_tune.single_stall_ms) != 0u)
        {
            launcher_tune.single_progress = LAUNCHER_DIAL_DIRECTION *
                (float)((int64_t)Launcher_DialAngle() - launcher_dial_single_start);
            Launcher_TuneJamRecord(4u, &dail_motor.KT_motor_info.rx_info, now);
            Launcher_DialJamDetected(now, 0u);
            break;
        }
        if ((now - launcher_dial.state_tick) >= LAUNCHER_DIAL_SINGLE_TIMEOUT_MS)
        {
            launcher_dial.timeout_count++;
            launcher_dial.reject_reason = LAUNCHER_DIAL_REJECT_TIMEOUT;
            launcher_tune.single_progress = LAUNCHER_DIAL_DIRECTION *
                (float)((int64_t)Launcher_DialAngle() - launcher_dial_single_start);
            /* 超时未到位且拨盘基本不动：按单发堵转反退（默认半格），连续两次卸力锁。
               不看起点位移，反退后重推卡在原处也计一次失败 */
            if ((Launcher_DialAtTarget(launcher_dial_target) == 0u) &&
                (speed <= launcher_tune.single_stall_speed_dps))
            {
                Launcher_TuneJamRecord(3u, &dail_motor.KT_motor_info.rx_info, now);
                Launcher_DialJamDetected(now, 0u);
                break;
            }
            Launcher_DialEnterBrake(now);
            break;
        }

        break;

    case LAUNCHER_REPEAT:
        if (continuous == 0u)
        {
            if ((launcher_heat.ready == 0u) ||
                (launcher_heat.blocked != 0u) ||
                (launcher_heat.target_rate <= 0.0f))
            {
                launcher_dial.reject_reason = LAUNCHER_DIAL_REJECT_HEAT;
            }
            Launcher_DialEnterRepeatStop(now);
            break;
        }
        Launcher_DialJamVerify(now);
        /* 卡滞判堵：远低于目标转速且电流指令持续偏高；用指令不用反馈电流，
           门限低于输出限幅，留出推弹力矩余量。路径1/2保留兜底 */
        if (LauncherProfile_Stalled(&launcher_dial_stall_active, &launcher_dial_stall_tick, now,
                                    speed, fabsf((float)launcher_dial.output_current_raw),
                                    launcher_tune.repeat_stall_speed_dps,
                                    launcher_tune.repeat_stall_output_raw,
                                    launcher_tune.repeat_stall_ms) != 0u)
        {
            launcher_dial_stall_active = 0u;
            Launcher_TuneJamRecord(5u, &dail_motor.KT_motor_info.rx_info, now);
            if (LAUNCHER_DIAL_JAM_ENABLE != 0u) Launcher_DialJamRetry(now);
            else Launcher_ProtectStop(1u, now);
        }
        break;

    case LAUNCHER_REVERSE:
        if ((Launcher_DialAtTarget(launcher_dial_target) != 0u) ||
            ((now - launcher_dial.state_tick) >= LAUNCHER_DIAL_REVERSE_TIMEOUT_MS))
        {
            if (launcher_jam.single_reverse != 0u)
            {
                Launcher_DialEnterBrake(now);
                break;
            }
            launcher_dial.state = LAUNCHER_REPEAT;
            launcher_dial.state_tick = now;
            launcher_dial.jam_phase = LAUNCHER_JAM_VERIFY;
            launcher_jam.verify_tracking = 0u;
            launcher_jam.verify_seq = dail_motor.KT_motor_info.rx_info.feedback_seq;
            launcher_safety.dial_moving = 0u;
            Launcher_HeatStartRepeat();
            Launcher_DialClearPid();
            Launcher_DialRepeatBegin();
        }
        break;

    case LAUNCHER_STOPPING:
        if (launcher_dial_stop_cell != 0u)
        {
            /* 到格位交保持环；超时（多为卡住）原地保持，不再往前顶 */
            if ((Launcher_DialAtTarget(launcher_dial_target) != 0u) &&
                (speed <= launcher_tune.settle_speed_dps))
            {
                Launcher_DialEnterHold(now, 0u);
            }
            else if ((now - launcher_dial.state_tick) >= LAUNCHER_DIAL_REPEAT_STOP_TIMEOUT_MS)
            {
                Launcher_DialEnterHold(now, 1u);
            }
            break;
        }
        if ((speed <= (float)LAUNCHER_DIAL_BRAKE_STOP_SPEED_DPS) ||
            ((now - launcher_dial.state_tick) >= LAUNCHER_DIAL_BRAKE_TIMEOUT_MS))
        {
            Launcher_DialEnterHold(now, 1u);
        }
        break;

    default:
        Launcher_DialEnterBrake(now);
        break;
    }

    if (launcher_dial.jam_locked != 0u) return;
    switch (launcher_dial.state)
    {
    case LAUNCHER_READY:
        Launcher_DialHoldControl();
        break;
    case LAUNCHER_REPEAT:
        Launcher_DialSpeedControl();
        break;
    case LAUNCHER_STOPPING:
        if (launcher_dial_stop_cell != 0u) Launcher_DialProfileControl(launcher_dial_target);
        else Launcher_DialBrakeControl();
        break;
    default:
        Launcher_DialProfileControl(launcher_dial_target);
        break;
    }
}

/* 双摩擦轮速度环，离线或失能时卸力 */
static void Launcher_FricControl(uint8_t enable)
{
    uint32_t now = HAL_GetTick();
    uint8_t repeat = ((enable != 0u) && (launcher.enabled != 0u) &&
        (launcher_dial.state == LAUNCHER_REPEAT) &&
        (launcher_dial.feed_allowed != 0u) && (launcher_dial.jam_locked == 0u) &&
        (launcher_shoot.shoot_mode != 0u) && (launcher_shoot.shoot_level != 0u) &&
        (launcher_speed.feed_ready != 0u) && (launcher_heat.ready != 0u) &&
        (launcher_heat.blocked == 0u) && (launcher_heat.target_rate > 0.0f) &&
        (launcher_speed.guard_latched == 0u) && (launcher.fault == 0u) &&
        (launcher.fric_target_rpm > 0.0f) &&
        (launcher.state != LAUNCHER_STOPPING)) ? 1u : 0u;

    for (uint8_t i = 0u; i < SHOOT_FRIC_NUM; i++)
    {
        pid_ctrl_t *pid = rm_motor[i].ctrl->speed_ctrl;
        launcher_fric_control_t *observation = &launcher_fric_control[i];
        launcher_fric_runtime_t *runtime = &launcher_fric_runtime[i];
        float direction = (i == SHOOT_FRIC_L) ?
                          LAUNCHER_FRIC_L_DIRECTION :
                          LAUNCHER_FRIC_R_DIRECTION;

        observation->feedforward_raw = 0.0f;
        observation->recovery_raw = 0.0f;
        if ((enable != 0u) && (Launcher_FricOnline(i) != 0u))
        {
            float integral_before;
            float base_output;
            float requested_output;
            float recovery_output = 0.0f;
            float deficit;
            pid->target = direction * launcher.fric_target_rpm;
            pid->measure = (float)rm_motor[i].rx_info->encoder_speed;
            pid->err = pid->target - pid->measure;
            deficit = direction * pid->err;

            if (launcher.fric_target_rpm == 0.0f)
            {
                pid->integral = 0.0f;
            }

            integral_before = pid->integral;
            // NOTE: 积分按本拍总输出裁决
            pid->out = 0.0f;
            single_pid_ctrl(pid);
            if (repeat != 0u)
            {
                float fade = constrain(1.0f + deficit /
                    LAUNCHER_FRIC_REPEAT_FF_FADE_RPM, 0.0f, 1.0f);
                observation->feedforward_raw = direction *
                    LAUNCHER_FRIC_REPEAT_FF_RAW * fade * constrain(
                        launcher_heat.target_rate / LAUNCHER_FRIC_REPEAT_FF_RATE,
                        0.0f, 1.0f);
                recovery_output = direction * constrain(
                    LAUNCHER_FRIC_REPEAT_BOOST_KP *
                    (deficit - LAUNCHER_FRIC_REPEAT_BOOST_DEAD_RPM),
                    0.0f, LAUNCHER_FRIC_REPEAT_BOOST_MAX);
                if (deficit >= LAUNCHER_FRIC_REPEAT_STRONG_RPM)
                    observation->strong_active = 1u;
                else if (deficit <= LAUNCHER_FRIC_REPEAT_RELEASE_RPM)
                    observation->strong_active = 0u;
            }
            else observation->strong_active = 0u;

            base_output = pid->pout + pid->iout + pid->dout;
            requested_output = (observation->strong_active != 0u) ?
                direction * LAUNCHER_FRIC_OUT_MAX :
                base_output + observation->feedforward_raw + recovery_output;
            // NOTE: 仅阻止加深总输出饱和
            if (((requested_output >= LAUNCHER_FRIC_OUT_MAX) && (pid->err > 0.0f)) ||
                ((requested_output <= -LAUNCHER_FRIC_OUT_MAX) && (pid->err < 0.0f)))
            {
                pid->integral = integral_before;
                pid->iout = pid->ki * pid->integral;
                base_output = pid->pout + pid->iout + pid->dout;
                if (observation->strong_active == 0u)
                    requested_output = base_output + observation->feedforward_raw +
                        recovery_output;
            }
            pid->out = constrain(base_output, -pid->out_max, pid->out_max);
            observation->recovery_raw = (observation->strong_active != 0u) ?
                requested_output - base_output - observation->feedforward_raw :
                recovery_output;
            rm_motor[i].tx_info->torque = constrain(requested_output,
                -LAUNCHER_FRIC_OUT_MAX, LAUNCHER_FRIC_OUT_MAX);
        }
        else
        {
            integral_to_zero(pid);
            rm_motor[i].tx_info->torque = 0.0f;
            observation->strong_active = 0u;
        }

        if ((enable != 0u) && (launcher.fric_target_rpm > 0.0f) &&
            (direction * rm_motor[i].tx_info->torque >= LAUNCHER_FRIC_OUT_MAX))
        {
            if (runtime->saturation_active == 0u)
            {
                runtime->saturation_tick = now;
                runtime->saturation_active = 1u;
            }
            observation->forward_saturated_ms = (uint32_t)(now - runtime->saturation_tick);
        }
        else
        {
            runtime->saturation_active = 0u;
            runtime->saturation_tick = now;
            observation->forward_saturated_ms = 0u;
        }
        if (i == SHOOT_FRIC_L)
        {
            launcher.fric_l_output_raw = rm_motor[i].tx_info->torque;
        }
        else
        {
            launcher.fric_r_output_raw = rm_motor[i].tx_info->torque;
        }
    }

    RM_Group.group_set_torque(&RM_Group);
}

/* 双轮连续达速后才置就绪 */
static void Launcher_UpdateFrictionReady(uint8_t enabled)
{
    float l_speed = fabsf((float)rm_motor[SHOOT_FRIC_L].rx_info->encoder_speed); /* 左轮转速 */
    float r_speed = fabsf((float)rm_motor[SHOOT_FRIC_R].rx_info->encoder_speed); /* 右轮转速 */

    launcher.fric_l_speed_rpm = l_speed; /* 左轮反馈 */
    launcher.fric_r_speed_rpm = r_speed; /* 右轮反馈 */

    if ((enabled != 0u) &&
        (Launcher_FricOnline(SHOOT_FRIC_L) != 0u) &&
        (Launcher_FricOnline(SHOOT_FRIC_R) != 0u) &&
        (launcher.fric_target_rpm == launcher_speed.target_rpm) &&
        (((float)rm_motor[SHOOT_FRIC_L].rx_info->encoder_speed *
          LAUNCHER_FRIC_L_DIRECTION) > 0.0f) &&
        (((float)rm_motor[SHOOT_FRIC_R].rx_info->encoder_speed *
          LAUNCHER_FRIC_R_DIRECTION) > 0.0f) &&
        (fabsf(l_speed - launcher.fric_target_rpm) <=
         LAUNCHER_FRIC_READY_TOL_RPM) &&
        (fabsf(r_speed - launcher.fric_target_rpm) <=
         LAUNCHER_FRIC_READY_TOL_RPM))
    {
        if (launcher_fric_ready_count < LAUNCHER_FRIC_READY_TIME_MS)
        {
            launcher_fric_ready_count++;
        }
    }
    else
    {
        launcher_fric_ready_count = 0u;
    }

    launcher.fric_ready =
        (launcher_fric_ready_count >= LAUNCHER_FRIC_READY_TIME_MS) ? 1u : 0u;
}

/* 零速制动后撤掉电流 */
static void Launcher_FricStop(void)
{
    uint8_t stopped = 0u;
    uint32_t now = HAL_GetTick();

    launcher.enabled = 0u;
    launcher.fric_target_rpm = 0.0f;
    Launcher_UpdateFrictionReady(0u);
    if ((Launcher_FricOnline(SHOOT_FRIC_L) != 0u) &&
        (Launcher_FricOnline(SHOOT_FRIC_R) != 0u) &&
        (launcher.fric_l_speed_rpm <= LAUNCHER_FRIC_STOP_SPEED_RPM) &&
        (launcher.fric_r_speed_rpm <= LAUNCHER_FRIC_STOP_SPEED_RPM))
    {
        if (launcher_fric_stop_started == 0u)
        {
            launcher_fric_stop_started = 1u;
            launcher_fric_stop_tick = now;
        }
        stopped = ((now - launcher_fric_stop_tick) >= LAUNCHER_FRIC_STOP_CONFIRM_MS);
    }
    else launcher_fric_stop_started = 0u;

    Launcher_FricControl((stopped == 0u) ? 1u : 0u);
    if (stopped != 0u) launcher.state = LAUNCHER_SLEEP;
}

/* 初始化发射状态与控制环 */
void Launcher_Init(void)
{
    pid_ctrl_t *pid; /* 摩擦轮速度环临时指针 */

    Launcher_TuneDefault();
    memset(&launcher_heat, 0, sizeof(launcher_heat));
    memset(&launcher_heat_runtime, 0, sizeof(launcher_heat_runtime));
    memset(&launcher_dial, 0, sizeof(launcher_dial));
    memset(&launcher_speed, 0, sizeof(launcher_speed));
    memset(&launcher_speed_runtime, 0, sizeof(launcher_speed_runtime));
    memset(launcher_fric_control, 0, sizeof(launcher_fric_control));
    memset(launcher_fric_runtime, 0, sizeof(launcher_fric_runtime));
    memset(&launcher_protection, 0, sizeof(launcher_protection));
    memset(&launcher_safety, 0, sizeof(launcher_safety));
    memset(&launcher_jam, 0, sizeof(launcher_jam));
    memset(&launcher_click, 0, sizeof(launcher_click));
    launcher_press_authorized = 0u;
    launcher_keyboard_press_ready = 0u;
    launcher_speed.single_target_rpm = LAUNCHER_FRIC_TARGET_RPM;
    launcher_speed.repeat_target_rpm = LAUNCHER_FRIC_TARGET_RPM;
    launcher_speed.target_rpm = LAUNCHER_FRIC_TARGET_RPM;
    launcher_speed.block_reason = LAUNCHER_SPEED_LINK;
    launcher_dial.state = LAUNCHER_SLEEP;
    launcher_dial.run_tx_status = (uint8_t)HAL_ERROR;
    launcher_dial.torque_tx_status = (uint8_t)HAL_ERROR;
    launcher_dial.stop_tx_status = (uint8_t)HAL_ERROR;
    launcher_heat_runtime.update_tick = HAL_GetTick();
    launcher_heat.blocked = 1u;

    launcher.state = LAUNCHER_SLEEP;
    launcher.state_tick = 0u;
    launcher.last_repeat_tick = 0u;
    launcher.jam_tick = 0u;
    launcher.fric_target_rpm = 0.0f;
    launcher.fric_l_speed_rpm = 0.0f;
    launcher.fric_r_speed_rpm = 0.0f;
    launcher.fric_l_output_raw = 0.0f;
    launcher.fric_r_output_raw = 0.0f;
    launcher.dial_angle = 0;
    launcher.dial_target_angle = 0;
    launcher.dial_zero_angle = 0;
    launcher.enabled = 0u;
    launcher.fric_ready = 0u;
    launcher.dial_online = 0u;
    launcher.last_shoot_level = 0u;
    launcher.fault = 0u;

    launcher_fric_ready_count = 0u;
    launcher_jam_count = 0u;
    launcher_fric_stop_started = 0u;
    launcher_fric_stop_tick = 0u;
    launcher_dial_stopped = 1u;
    launcher_dial_stop_tick = 0u;
    launcher_dial_target_synced = 0u;
    launcher_dial_last_is_hole = 0u;
    launcher_dial_hole_release_pending = 0u;
    launcher_dial_hole_release_tick = 0u;
    launcher_dial_hold_tx_tick = 0u;
    launcher_dial_hold_active_tick = 0u;
    launcher_dial_target = 0;

    for (uint8_t i = 0u; i < SHOOT_FRIC_NUM; i++)
    {
        pid = rm_motor[i].ctrl->speed_ctrl;
        pid->kp = LAUNCHER_FRIC_KP;
        pid->ki = LAUNCHER_FRIC_KI;
        pid->kd = LAUNCHER_FRIC_KD;
        pid->integral = 0.0f;
        pid->integral_max = LAUNCHER_FRIC_INTEGRAL_MAX;
        pid->out_max = LAUNCHER_FRIC_OUT_MAX;
        pid->deadband = 0.0f;
        pid->d_filter_alpha = 0.0f;
        pid->out = 0.0f;
    }

    launcher_dial_speed_pid.kp = LAUNCHER_DIAL_SPEED_KP;
    launcher_dial_speed_pid.ki = LAUNCHER_DIAL_SPEED_KI;
    launcher_dial_speed_pid.kd = LAUNCHER_DIAL_SPEED_KD;
    launcher_dial_speed_pid.integral = 0.0f;
    launcher_dial_speed_pid.integral_max =
        LAUNCHER_DIAL_SPEED_INTEGRAL_MAX;
    launcher_dial_speed_pid.out_max = LAUNCHER_DIAL_SPEED_OUT_MAX;
    launcher_dial_speed_pid.deadband = 0.0f;
    launcher_dial_speed_pid.d_filter_alpha = 0.0f;
    launcher_dial_speed_pid.out = 0.0f;

    launcher_dial_repeat_pid.kp = LAUNCHER_DIAL_REPEAT_KP;
    launcher_dial_repeat_pid.ki = LAUNCHER_DIAL_REPEAT_KI;
    launcher_dial_repeat_pid.kd = LAUNCHER_DIAL_REPEAT_KD;
    launcher_dial_repeat_pid.integral = 0.0f;
    launcher_dial_repeat_pid.integral_max =
        LAUNCHER_DIAL_REPEAT_INTEGRAL_MAX;
    launcher_dial_repeat_pid.out_max = LAUNCHER_DIAL_REPEAT_OUT_MAX;
    launcher_dial_repeat_pid.deadband = 0.0f;
    launcher_dial_repeat_pid.d_filter_alpha = 0.0f;
    launcher_dial_repeat_pid.out = 0.0f;

    launcher_dial_brake_pid.kp = LAUNCHER_DIAL_BRAKE_KP;
    launcher_dial_brake_pid.ki = LAUNCHER_DIAL_BRAKE_KI;
    launcher_dial_brake_pid.kd = LAUNCHER_DIAL_BRAKE_KD;
    launcher_dial_brake_pid.integral = 0.0f;
    launcher_dial_brake_pid.integral_max =
        LAUNCHER_DIAL_BRAKE_INTEGRAL_MAX;
    launcher_dial_brake_pid.out_max = LAUNCHER_DIAL_BRAKE_OUT_MAX;
    launcher_dial_brake_pid.deadband = 0.0f;
    launcher_dial_brake_pid.d_filter_alpha = 0.0f;
    launcher_dial_brake_pid.out = 0.0f;

    memset(&launcher_dial_hold_angle_pid, 0, sizeof(launcher_dial_hold_angle_pid));
    launcher_dial_hold_angle_pid.out_max = (float)LAUNCHER_DIAL_MAX_SPEED_DPS;
    launcher_dial_hold_angle_pid.kp = LAUNCHER_DIAL_HOLD_ANGLE_KP;
    launcher_dial_hold_angle_pid.ki = 0.0f;
    launcher_dial_hold_angle_pid.kd = 0.0f;
    launcher_dial_hold_angle_pid.integral_max = 0.0f;
    launcher_dial_hold_angle_pid.deadband = LAUNCHER_DIAL_HOLD_DEADBAND;
    launcher_dial_hold_speed_pid = launcher_dial_speed_pid;
    launcher_dial_hold_speed_pid.kp = LAUNCHER_DIAL_HOLD_SPEED_KP;
    launcher_dial_hold_speed_pid.ki = LAUNCHER_DIAL_HOLD_SPEED_KI;
    launcher_dial_hold_speed_pid.kd = LAUNCHER_DIAL_HOLD_SPEED_KD;
}

static void Launcher_KeyboardPressUpdate(uint32_t now, uint8_t vehicle_on, uint8_t hole_allowed)
{
    uint8_t down = launcher_remote.button_bits & 1u;
    uint8_t fresh = ((vehicle_on != 0u) && (launcher_remote.valid != 0u) &&
        ((now - launcher_remote.rx_tick) <= LAUNCHER_INPUT_TIMEOUT_MS) &&
        ((now - launcher_d1_tick) <= LAUNCHER_INPUT_TIMEOUT_MS));
    uint8_t safe = ((fresh != 0u) && (hole_allowed != 0u) &&
        (launcher_shoot.is_hole == 0u) && (launcher_shoot.feed_permit != 0u));

    if (fresh == 0u)
    {
        launcher_click.seen = 0u;
        launcher_click.armed = 0u;
        launcher_click.pending = 0u;
        launcher_click.authorized = 0u;
        launcher_click.recover = 0u;
        return;
    }
    if (launcher_click.seen == 0u)
    {
        launcher_click.seen = 1u;
        launcher_click.seq = launcher_remote.press_seq;
    }
    if (down == 0u) launcher_click.armed = 1u;
    if ((launcher_remote.press_seq != launcher_click.seq) &&
        (launcher_shoot.ctrl_source == launcher_remote.shoot_source))
    {
        launcher_click.seq = launcher_remote.press_seq;
        if ((safe != 0u) && (launcher_shoot.ctrl_source == 1u) &&
            (launcher_shoot.launch_state != 0u) && (launcher_click.armed != 0u) &&
            (launcher_click.pending == 0u) &&
            (launcher_jam.single_reverse == 0u) &&
            (launcher_dial.state != LAUNCHER_SINGLE) && (launcher_dial.pending_single == 0u))
        {
            launcher_click.pending = 1u;
            launcher_click.authorized = 1u;
            launcher_click.was_long = 0u;
            launcher_click.recover = ((launcher_dial.jam_locked != 0u) ||
                (launcher_protection.active != 0u));
            launcher_click.tick = now;
        }
        launcher_click.armed = 0u;
    }
    if ((down != 0u) && (launcher_shoot.ctrl_source == 1u) &&
        (launcher_shoot.shoot_mode != 0u)) launcher_click.was_long = 1u;
    if ((launcher_click.pending != 0u) && ((now - launcher_click.tick) >= LAUNCHER_CLICK_WAIT_MS))
        Launcher_DialReject(LAUNCHER_DIAL_REJECT_WAIT);
    if ((safe == 0u) || (launcher_shoot.launch_state == 0u) ||
        ((launcher_click.pending != 0u) && ((now - launcher_click.tick) >= LAUNCHER_CLICK_WAIT_MS)))
    {
        launcher_click.pending = 0u;
        launcher_click.authorized = 0u;
        launcher_click.recover = 0u;
    }
    if (down == 0u)
    {
        launcher_click.authorized = 0u;
        if (launcher_click.was_long != 0u)
        {
            launcher_click.pending = 0u;
            launcher_click.recover = 0u;
        }
    }
}

/* 发射机构周期任务 */
void Launcher_Work(void)
{
    uint32_t now;
    uint8_t fric_on;
    uint8_t shoot_level;
    uint8_t shoot_mode;
    uint32_t input_irq;
    uint8_t single_rising;
    uint8_t continuous;
    uint8_t vehicle_on;
    uint8_t hole_hold_allowed;
    uint8_t keyboard;
    uint8_t raw_rising;
    int32_t current_angle = Launcher_DialAngle();

    Launcher_TuneClamp();
    input_irq = __get_PRIMASK();
    __disable_irq();
    launcher_shoot = Board_Rx_Info.shoot_pkt;
    launcher_remote = Board_Rx_Info.remote_cmd_pkt;
    launcher_d1_tick = board_d1_rx_tick;
    __set_PRIMASK(input_irq);
    now = HAL_GetTick();
    shoot_level = launcher_shoot.shoot_level;
    shoot_mode = launcher_shoot.shoot_mode;
    launcher.dial_angle = current_angle;
    launcher.dial_online = Launcher_DialOnline();
    Launcher_HeatUpdate(now);
    hole_hold_allowed = Launcher_DialHoleHoldAllowed(now);

    vehicle_on = ((Board_HeartBeat.status == DEV_ONLINE) &&
                  (Board_Rx_Info.state_pkt.car_state != 0u)) ? 1u : 0u;
    if ((launcher.state == LAUNCHER_FAULT) && (launcher_protection.active == 0u) &&
        (launcher.fault != 0u)) Launcher_ProtectStop(4u, now);
    Launcher_KeyboardPressUpdate(now, vehicle_on, hole_hold_allowed);
    Launcher_DialJamResetUpdate(now, vehicle_on);
    Launcher_ProtectionUpdate(now, vehicle_on, shoot_level);
    Launcher_RecoveryUpdate(now, ((vehicle_on != 0u) && (launcher.fault == 0u) &&
        (hole_hold_allowed != 0u) && (LAUNCHER_DIAL_ENABLE != 0u)) ? 1u : 0u);
    keyboard = (launcher_shoot.ctrl_source == 1u);
    fric_on = ((vehicle_on != 0u) && (launcher.fault == 0u) &&
               (launcher_shoot.launch_state != 0u) &&
               (Launcher_FricOnline(SHOOT_FRIC_L) != 0u) &&
               (Launcher_FricOnline(SHOOT_FRIC_R) != 0u)) ? 1u : 0u;

    Launcher_SpeedUpdate(now, vehicle_on,
                         launcher_shoot.launch_state, shoot_mode);

#if LAUNCHER_DIAL_ENABLE
    launcher_dial.hold_allowed = ((vehicle_on != 0u) &&
        (launcher_dial.jam_locked == 0u) &&
        (launcher.dial_online != 0u) &&
        (dail_motor.KT_motor_info.rx_info.encoder_sum_ready != 0u) &&
        (hole_hold_allowed != 0u) &&
        (launcher.fault == 0u) && (launcher_protection.recovery_phase == 2u)) ? 1u : 0u;
#else
    launcher_dial.hold_allowed = 0u;
    shoot_level = 0u;
    shoot_mode = 0u;
#endif
    launcher_dial.feed_allowed = ((launcher_dial.hold_allowed != 0u) &&
        (fric_on != 0u) && (launcher_shoot.is_hole == 0u) &&
        (launcher_shoot.feed_permit != 0u)) ? 1u : 0u;
    launcher.feed_block_reason = (vehicle_on == 0u) ? 3u :
        ((launcher.fault != 0u) ? 4u :
         ((launcher_dial.jam_locked != 0u) ? 5u :
         (((launcher_shoot.feed_permit == 0u) ||
           (launcher_shoot.is_hole != 0u) ||
           (hole_hold_allowed == 0u)) ? 2u :
          ((launcher_shoot.launch_state == 0u) ? 1u : 0u))));

    if (launcher_dial.feed_allowed == 0u)
    {
        launcher_speed_runtime.press_single_started = 0u;
        launcher_dial.trigger_ready = 0u;
    }
    else if (shoot_level == 0u)
    {
        launcher_speed_runtime.press_single_started = 0u;
        launcher_dial.trigger_ready = 1u;
    }
    raw_rising = ((shoot_level != 0u) && (launcher.last_shoot_level == 0u));
    single_rising = 0u;
    if ((launcher_speed.guard_latched != 0u) ||
        (launcher_speed_runtime.fault != LAUNCHER_SPEED_OK))
    {
        launcher_click.pending = 0u;
        launcher_click.authorized = 0u;
    }
    launcher_dial.wait_single = launcher_click.pending;
    launcher_dial.wait_tick = launcher_click.tick;
    launcher_press_authorized = launcher_click.authorized;
    launcher_keyboard_press_ready = launcher_click.authorized;
    if (keyboard != 0u)
    {
        if ((launcher_click.pending != 0u) && (launcher.fric_ready != 0u) &&
            (launcher_dial.feed_allowed != 0u) && (launcher_speed.feed_ready != 0u) &&
            (launcher_heat.ready != 0u) && (launcher_heat.blocked == 0u) &&
            (launcher_dial.state == LAUNCHER_READY))
        {
            launcher_click.pending = 0u;
            launcher_dial.wait_single = 0u;
            if (!((shoot_level != 0u) && (shoot_mode != 0u) &&
                  ((launcher_remote.button_bits & 1u) != 0u)))
            {
                launcher_dial.trigger_ready = 1u;
                single_rising = 1u;
            }
        }
    }
    else single_rising = ((raw_rising != 0u) && (shoot_mode == 0u));
    launcher.last_shoot_level = shoot_level;
    continuous = ((launcher_dial.feed_allowed != 0u) &&
        (launcher_dial.wait_single == 0u) &&
        (((keyboard != 0u) ? launcher_press_authorized : launcher_dial.trigger_ready) != 0u) &&
        (shoot_level != 0u) && (shoot_mode != 0u) &&
        ((now - launcher_d1_tick) <= LAUNCHER_INPUT_TIMEOUT_MS) &&
        ((now - launcher_remote.rx_tick) <= LAUNCHER_INPUT_TIMEOUT_MS) &&
        (launcher_remote.valid != 0u) &&
        (launcher_remote.shoot_source == launcher_shoot.ctrl_source) &&
        ((keyboard == 0u) || ((launcher_remote.button_bits & 1u) != 0u)) &&
        (launcher_speed.feed_ready != 0u) && (launcher_heat.ready != 0u) &&
        (launcher_heat.blocked == 0u) && (launcher_heat.target_rate > 0.0f)) ? 1u : 0u;

    /* 摩擦轮停机不覆盖拨盘阶段 */
    if (launcher.fault != 0u)
    {
        launcher.enabled = 0u;
        launcher.state = LAUNCHER_FAULT;
        launcher.fric_target_rpm = 0.0f;
        launcher_fric_stop_started = 0u;
        Launcher_UpdateFrictionReady(0u);
        Launcher_FricControl(0u);
    }
    else if ((vehicle_on == 0u) || (fric_on == 0u))
    {
        launcher.state = LAUNCHER_STOPPING;
        Launcher_FricStop();
    }
    else
    {
        launcher.enabled = 1u;
        launcher_fric_stop_started = 0u;
        launcher.state = LAUNCHER_READY;
        launcher.fric_target_rpm = Launcher_Ramp(
            launcher.fric_target_rpm, launcher_speed.target_rpm,
            LAUNCHER_FRIC_RAMP_RPM_PER_MS);
        Launcher_UpdateFrictionReady(1u);
    }

    if ((launcher_dial.state == LAUNCHER_READY) && (launcher.fric_ready == 0u))
    {
        continuous = 0u;
    }
    if ((keyboard != 0u) && (launcher_click.was_long != 0u) &&
        ((launcher_remote.button_bits & 1u) == 0u) &&
        ((launcher_dial.state == LAUNCHER_SINGLE) ||
         (launcher_dial.state == LAUNCHER_REPEAT) ||
         (launcher_dial.state == LAUNCHER_REVERSE)))
    {
        launcher_dial.pending_single = 0u;
        launcher_speed_runtime.reserved = 0u;
        if (launcher_dial.state == LAUNCHER_REPEAT) Launcher_DialEnterRepeatStop(now);
        else Launcher_DialEnterBrake(now);
    }
    Launcher_DialUpdate(now, single_rising, continuous);
    // NOTE: 使用供弹本拍最终阶段
    if ((vehicle_on != 0u) && (fric_on != 0u))
        Launcher_FricControl((launcher.fault == 0u) ? 1u : 0u);
    launcher_dial.target_angle = launcher_dial_target;
    launcher_dial.target_error = launcher_dial_target - (int64_t)current_angle;
    launcher.dial_target_angle = (int32_t)launcher_dial_target;
    if (fric_on != 0u)
    {
        launcher.state = ((launcher_dial.state == LAUNCHER_STOPPING) ||
                          (launcher_dial.state == LAUNCHER_SLEEP)) ?
                         LAUNCHER_READY : launcher_dial.state;
        launcher.state_tick = launcher_dial.state_tick;
    }
}
