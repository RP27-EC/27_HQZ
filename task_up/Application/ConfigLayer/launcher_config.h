#ifndef __LAUNCHER_CONFIG_H
#define __LAUNCHER_CONFIG_H

/* 摩擦轮速度控制 */
#define LAUNCHER_DIAL_ENABLE              1u // 拨盘控制使能，0/1
#define LAUNCHER_REPEAT_ENABLE            1u // 连发控制使能，0/1
#define LAUNCHER_FRIC_TARGET_RPM          6000.0f // 单连发启动基准，rpm
#define LAUNCHER_FRIC_RAMP_RPM_PER_MS     20.0f // 升速斜坡，rpm/ms
#define LAUNCHER_FRIC_STOP_SPEED_RPM      100.0f // 停转速度上限，rpm
#define LAUNCHER_FRIC_STOP_CONFIRM_MS     20u // 停转确认时间，ms
#define LAUNCHER_FRIC_READY_TOL_RPM       100.0f // 达速允许误差，rpm
#define LAUNCHER_FRIC_READY_TIME_MS       100u // 达速确认时间，ms
#define LAUNCHER_FRIC_KP                  3.0f // 比例增益，原始量/rpm
#define LAUNCHER_FRIC_KI                  1.5f // 积分增益，原始量/累积误差
#define LAUNCHER_FRIC_KD                  0.0f // 微分增益，原始量/误差差值
#define LAUNCHER_FRIC_INTEGRAL_MAX        500.0f // 积分累积上限，rpm
#define LAUNCHER_FRIC_OUT_MAX             5000.0f // 电流输出限幅，原始量
#define LAUNCHER_FRIC_L_DIRECTION         1.0f // 左轮旋向，正负1
#define LAUNCHER_FRIC_R_DIRECTION         -1.0f // 右轮旋向，正负1

/* 连发掉速恢复 */
#define LAUNCHER_FRIC_REPEAT_FF_RAW        1000.0f // 满射频负载前馈，raw
#define LAUNCHER_FRIC_REPEAT_FF_RATE       15.0f // 前馈基准射频，发/s
#define LAUNCHER_FRIC_REPEAT_FF_FADE_RPM   100.0f // 超速撤销前馈，rpm
#define LAUNCHER_FRIC_REPEAT_BOOST_KP      3.0f // 恢复增益，raw/rpm
#define LAUNCHER_FRIC_REPEAT_BOOST_DEAD_RPM 50.0f // 恢复补偿死区，rpm
#define LAUNCHER_FRIC_REPEAT_BOOST_MAX     3000.0f // 单轮恢复上限，raw
#define LAUNCHER_FRIC_REPEAT_STRONG_RPM    600.0f // 强恢复进入误差，rpm
#define LAUNCHER_FRIC_REPEAT_RELEASE_RPM   150.0f // 强恢复退出误差，rpm

/* 单发与连发弹速修正 */
#define LAUNCHER_SPEED_TARGET_MPS        22.0f // 目标弹速，m/s
#define LAUNCHER_SPEED_DEADBAND_MPS       0.3f // 修正死区，m/s
#define LAUNCHER_SPEED_GUARD_MPS         24.0f // 高弹速锁止，m/s
#define LAUNCHER_SPEED_LIMIT_MPS         25.0f // 规则上限，m/s
#define LAUNCHER_SPEED_MIN_RPM         5400.0f // 正常修正下限，rpm
#define LAUNCHER_SPEED_MAX_RPM         6000.0f // 单发修正上限，rpm
#define LAUNCHER_SPEED_GAIN              20.0f // 修正增益，rpm/(m/s)
#define LAUNCHER_SPEED_STEP_MAX_RPM      50.0f // 每组三发步长，rpm
#define LAUNCHER_SPEED_REPEAT_GAIN     100.0f // 连发增益，rpm/(m/s)
#define LAUNCHER_SPEED_REPEAT_STEP_RPM 200.0f // 连发每组步长，rpm
#define LAUNCHER_SPEED_REPEAT_TRACK_RPM 150.0f // 升速允许不足，rpm
#define LAUNCHER_SPEED_REPEAT_SAT_MS     50u // 升速阻断饱和时长，ms
#define LAUNCHER_SPEED_SAMPLE_COUNT       3u // 同目标有效样本，条
#define LAUNCHER_SPEED_WAIT_MS         1000u // 反馈学习超时，ms
#define LAUNCHER_SPEED_LINK_MS          300u // D6链路超时，ms
#define LAUNCHER_SPEED_REARM_MS        1000u // 切换后隔离旧反馈，ms
#define LAUNCHER_SPEED_GUARD_SCALE        0.9f // 锁止降速比例，0~1
#define LAUNCHER_SPEED_BULLET_TYPE        1u // 17mm弹丸类型，值1
#define LAUNCHER_SPEED_SHOOTER_NUMBER     1u // 第一17mm机构，值1

#define LAUNCHER_INPUT_TIMEOUT_MS         50u // 发射控制帧上限，ms
#define LAUNCHER_SINGLE_JAM_LIMIT          2u // 单发堵转锁定，次

/* 单发/反退：按剩余距离规划转速 v=min(巡航, sqrt(2*减速度*剩余角))，速度环出力矩 */
#define LAUNCHER_DIAL_SINGLE_SPEED_DPS     3000.0f // 巡航转速，deg/s；重构初值，待实调
#define LAUNCHER_DIAL_SINGLE_DECEL_DPS2    40000.0f // 减速度，deg/s^2；刹车距离约0.3格，待实调
#define LAUNCHER_DIAL_SINGLE_MIN_SPEED_DPS 300.0f // 最低接近转速，deg/s；防收尾爬不动，待实调
#define LAUNCHER_DIAL_SPEED_KP            0.1f // 速度增益，原始量/(deg/s)；实调，0.35空拨盘约20Hz自激
#define LAUNCHER_DIAL_SPEED_KI            0.001f // 积分增益，原始量/累积误差(每1ms累加)；实调，0.01时积分主导振荡
#define LAUNCHER_DIAL_SPEED_KD            0.0f // 微分增益，原始量/误差差值
#define LAUNCHER_DIAL_SPEED_INTEGRAL_MAX  600000.0f // 速度积分上限；iout上限=KI*此值=600raw，堵住约200ms涨满
#define LAUNCHER_DIAL_SPEED_OUT_MAX       1500.0f // 单发电流限幅，原始量

/* 待发独立阻尼 */
#define LAUNCHER_DIAL_HOLE_RELEASE_DELAY_MS 2000u // 退出过洞恢复延时，ms
#define LAUNCHER_DIAL_HOLD_TX_INTERVAL_MS  10u // 稳态发送间隔，ms，至少1
#define LAUNCHER_DIAL_HOLD_ACTIVE_TX_MS    1u // 纠偏发送间隔，ms，至少1
#define LAUNCHER_DIAL_HOLD_IDLE_CONFIRM_MS 100u // 保持稳态确认，ms
#define LAUNCHER_DIAL_HOLD_ANGLE_KP        0.04f // 位置增益，(deg/s)/count
#define LAUNCHER_DIAL_HOLD_DEADBAND        100.0f // 保持误差死区，count
#define LAUNCHER_DIAL_HOLD_SPEED_KP        0.15f // 速度增益，原始量/(deg/s)
#define LAUNCHER_DIAL_HOLD_SPEED_KI        0.0f // 积分增益，原始量/累积误差
#define LAUNCHER_DIAL_HOLD_SPEED_KD        0.0f // 微分增益，原始量/误差差值
#define LAUNCHER_DIAL_SETTLE_SPEED_DPS     20u // 到位速度上限，deg/s
#define LAUNCHER_DIAL_SETTLE_TIME_MS       20u // 连续到位确认，ms
#define LAUNCHER_DIAL_START_TIMEOUT_MS     50u // 单发启动等待上限，ms

#define LAUNCHER_DIAL_ANGLE_SIGN          1.0f // 编码器极性，正负1
#define LAUNCHER_DIAL_SPEED_SIGN          1.0f // 转速反馈极性，正负1
#define LAUNCHER_DIAL_OUTPUT_SIGN         1.0f // 电流输出极性，正负1
#define LAUNCHER_DIAL_DIRECTION           1.0f // 供弹旋向，正负1
#define LAUNCHER_DIAL_CURRENT_LIMIT       2000.0f // 拨盘电流限幅，原始量
#define LAUNCHER_DIAL_MAX_SPEED_DPS       7000u // 单发巡航与保持环速度上限，deg/s
#define LAUNCHER_DIAL_ONE_SHOT_ANGLE      65536.0f // 每发电机位移，count
#define LAUNCHER_DIAL_REVERSE_ANGLE       65536.0f // 堵转退让位移，count
#define LAUNCHER_DIAL_SINGLE_REVERSE_ANGLE 32768.0f // 单发退让位移默认，count；半格，可在线调4096~49152，重推沿用原目标
#define LAUNCHER_DIAL_STOP_ERROR          500.0f // 到位位置容差，count
#define LAUNCHER_DIAL_SINGLE_TIMEOUT_MS   500u // 单发动作上限，ms
#define LAUNCHER_DIAL_SINGLE_STALL_SPEED_DPS  100.0f // 单发卡滞转速上限，deg/s；超时时低于此值也按堵转
#define LAUNCHER_DIAL_SINGLE_STALL_OUTPUT_RAW 800.0f // 单发卡滞电流指令下限，raw；须低于kp*v+iout上限(约900)
#define LAUNCHER_DIAL_SINGLE_STALL_MS     150u // 单发卡滞连续确认，ms；实测卡住约100ms输出升到800
#define LAUNCHER_DIAL_SINGLE_SETTLE_SPEED_DPS 3000u // 单发到位转速上限，deg/s；实调，进容差即交保持环；500时带弹挣脱后在目标附近持续振荡超时
#define LAUNCHER_DIAL_SINGLE_SETTLE_MS    0u // 单发到位连续确认，ms；实调
#define LAUNCHER_DIAL_REVERSE_TIMEOUT_MS  200u // 反向退让上限，ms

/* 连发独立速度环 */
#define LAUNCHER_DIAL_REPEAT_SPEED_DPS    6000u // 连发机械速度上限，deg/s
#define LAUNCHER_DIAL_REPEAT_KP           0.1f // 速度增益，原始量/(deg/s)；实调，带弹5400dps均值误差<1%；0.35单发空拨盘自激
#define LAUNCHER_DIAL_REPEAT_KI           0.001f // 积分增益，每1ms累加误差；实调
#define LAUNCHER_DIAL_REPEAT_KD           0.0f // 微分增益，原始量/误差差值
#define LAUNCHER_DIAL_REPEAT_INTEGRAL_MAX 600000.0f // 连发误差累加上限；iout上限=ki×此值=600；实测拨盘反馈电流封顶约1000raw，加到800000推不动卡弹只多发热
#define LAUNCHER_DIAL_REPEAT_OUT_MAX      1500.0f // 连发电流限幅，原始量
#define LAUNCHER_DIAL_REPEAT_ACCEL_DPS2   20000.0f // 连发速度目标斜坡，deg/s^2；实调，40000起步冲到+25%，20000约+13%
#define LAUNCHER_DIAL_REPEAT_STALL_SPEED_DPS 200.0f // 连发卡滞转速上限，deg/s；实测19次判堵均为真卡死，无误判
#define LAUNCHER_DIAL_REPEAT_STALL_OUTPUT_RAW 800.0f // 连发卡滞电流指令下限，raw；须低于kp*v+iout上限
#define LAUNCHER_DIAL_REPEAT_STALL_MS     150u // 连发卡滞连续确认，ms；判定后反退一格重推
#define LAUNCHER_DIAL_REPEAT_STOP_TIMEOUT_MS 400u // 松手停格位上限，ms；超时原地保持

/* 可选堵转退让 */
#define LAUNCHER_DIAL_JAM_ENABLE          1u // 连发退让使能，0/1
#define LAUNCHER_DIAL_JAM_MAX_ATTEMPTS    3u // 连发堵转锁定，次
#define LAUNCHER_DIAL_JAM_VERIFY_MS       300u // 正转连续确认，ms
#define LAUNCHER_DIAL_JAM_VERIFY_COUNTS   100u // 正向进展下限，count
#define LAUNCHER_DIAL_JAM_CURRENT_RAW     1500 // 堵转电流下限，原始量
#define LAUNCHER_DIAL_JAM_SPEED_DPS       10 // 堵转速度上限，deg/s
#define LAUNCHER_DIAL_SAFE_STOP_RETRY_MS  50u // 失能停机重发间隔，ms
#define LAUNCHER_PROTECT_ENABLE          1u // 堵转停机使能，0/1
#define LAUNCHER_FEEDBACK_TIMEOUT_MS     150u // 运动反馈超时，ms
#define LAUNCHER_RECOVER_POLL_MS         50u // 状态读取间隔，ms
#define LAUNCHER_RECOVER_RETRY_MS        50u // 恢复发送间隔，ms
#define LAUNCHER_PROTECT_START_MS        100u // 拨盘启动宽限，ms
#define LAUNCHER_PROTECT_CONFIRM_MS      200u // 堵转确认时间，ms
#define LAUNCHER_PROTECT_PROGRESS_MS     300u // 无进展观察窗，ms
#define LAUNCHER_PROTECT_PROGRESS_COUNTS 100.0f // 最小运动进展，count
#define LAUNCHER_PROTECT_OUTPUT_RAW      1500.0f // 有效驱动输出，raw
#define LAUNCHER_PROTECT_COOLDOWN_MS     1000u // 保护停机冷却，ms
#define LAUNCHER_PROTECT_HOLD_CURRENT_RAW 600 // 保持过载电流，raw
#define LAUNCHER_PROTECT_HOLD_MS         1000u // 保持过载确认，ms
#define LAUNCHER_PROTECT_FRIC_START_MS   1000u // 摩擦轮启动宽限，ms
#define LAUNCHER_PROTECT_FRIC_RPM        100.0f // 摩擦轮低速阈值，rpm
#define LAUNCHER_PROTECT_FRIC_CURRENT_RAW 3000.0f // 单轮高流阈值，raw
#define LAUNCHER_CLICK_WAIT_MS           2000u // 一键待发上限，ms

/* 制动后保持停止位置 */
#define LAUNCHER_DIAL_BRAKE_KP            0.1f // 制动增益，原始量/(deg/s)
#define LAUNCHER_DIAL_BRAKE_KI            0.0f // 积分增益，原始量/累积误差
#define LAUNCHER_DIAL_BRAKE_KD            0.0f // 微分增益，原始量/误差差值
#define LAUNCHER_DIAL_BRAKE_INTEGRAL_MAX  0.0f // 制动积分上限，deg/s
#define LAUNCHER_DIAL_BRAKE_OUT_MAX       1500.0f // 制动电流限幅，原始量
#define LAUNCHER_DIAL_BRAKE_STOP_SPEED_DPS 20u // 停止速度上限，deg/s
#define LAUNCHER_DIAL_BRAKE_TIMEOUT_MS    120u // 制动等待上限，ms

/* 17 mm热量预算与限频 */
#define LAUNCHER_HEAT_PER_SHOT             10.0f // 每发增热，热量单位
#define LAUNCHER_HEAT_WARN                200.0f // 降速起点，热量单位
#define LAUNCHER_HEAT_SATURATE             50.0f // 平衡区起点，热量单位
#define LAUNCHER_HEAT_MARGIN               20.0f // 安全余量，热量单位，至少10
#define LAUNCHER_HEAT_STOP LAUNCHER_HEAT_MARGIN // 连发停发余量，热量单位
#define LAUNCHER_HEAT_RESUME               30.0f // 恢复余量，热量单位
#define LAUNCHER_HEAT_MAX_RATE             15.0f // 最高射频，发/s
#define LAUNCHER_HEAT_D3_TIMEOUT_MS        100u // 热量链路超时，ms
/* 无裁判台架调试：1=热量走本地训练估算、弹速门不查裁判源。比赛必须为0。 */
#define LAUNCHER_NO_REFEREE_DEBUG            1u // 无裁判调试，0/1
#define LAUNCHER_HEAT_TRAINING_ENABLE LAUNCHER_NO_REFEREE_DEBUG // 固定参数训练，0/1
#define LAUNCHER_HEAT_TRAINING_LIMIT     400.0f // 训练上限，热量单位；台架值，非规则值
#define LAUNCHER_HEAT_TRAINING_COOLING    80.0f // 训练冷却，热量单位/s；台架值，非规则值

#endif
