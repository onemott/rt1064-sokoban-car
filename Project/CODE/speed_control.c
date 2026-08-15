#include "My_all_headfile.h" 
#include "motion_parameter_defaults.h"
ALIGN(RT_ALIGN_SIZE)
/* ==================================================================
 * 速度环增强：目标加速度前馈 + 全 4 轮均值交叉耦合同步 (2026-06-02)
 *
 * v1 教训：起步瞬间 s_prev=0 → dTarget/dt 算出天问数字 → 前馈直接打满 MaxOut
 *         → 积分卷死 → 速度环崩溃。修法：ref_accel 加物理上限 + 默认 Kff 大幅砍低。
 * v2 教训：update_motion_ramp 有 2.5x 刹车 boost,刹车方向 FF 帮倒忙。
 *         修法：刹车方向 FF 按 SPEED_BRAKE_FF_SCALE 缩放(默认 0.0,关闭)。
 * v3 教训：v0 的"全 4 轮 avg" CC 破坏横向运动"交替符号"模式 (数学分析上),
 *         改用"对角线对 avg"理论上能消除 vx 偏置。
 *         但 2026-06-02 现场测试发现 v3 在某工况下疑似有 bug,临时回退到 v0 写法。
 * v4 教训：底盘速度层垂直锁定 (5ms 内环反解 4 轮编码器修单轴漂移)。
 *         现场实测引发速度环崩溃,根因 (1) 单位换算 bug: 把 pulse/5ms 当 m/s 用
 *         修正量被放大 200x (2) 跟角度环冲突: 角度 PID 激活时 v4 几乎一直触发。
 *         3 个 bug 叠加 + 省赛 3 天倒计时,省赛期间彻底不上 v4。
 *
 * 方案1 (FF)：applied_pwm = PID_out + g_speed_ff_gain * dTarget/dt
 *        —— 把目标值变化率作为前馈,让所有轮子在加速段拿到"等量基础推力"
 * 方案3 (CC, v0 写法)：PID_err += g_speed_cc_gain * (avg_feedback - this_feedback)
 *        —— 全 4 轮均值作为同步锚。横向平移会有 1-2cm 漂移,已知接受,
 *           靠末段 ABS 正交精修收尾。
 *
 * 调参指南（Kff 必须先验证物理可达性再加大,别照搬 PID 参数的量级）：
 *   g_speed_ff_gain : 当前 0.5；若重新启用 FF，应从 0 逐步恢复并验证物理可达性
 *   g_speed_cc_gain : 当前 0.0；若重新启用 CC，可从 0.10 起测，>0.20 易抖
 * 紧急逃生：把任一全局改成 0 重编即可单独关掉那项,不用动结构。
 * 调参模式 (PID_TUNING_EXCLUSIVE_ENABLED) 下所有增强自动绕开,避免干扰单轮辨识。
 * ================================================================== */
#define SPEED_FF_ENABLED        (0)         /* 方案1 总开关：1=启用，0=禁用 */
#define SPEED_CC_ENABLED        (0)         /* 方案3 总开关：1=启用，0=禁用 */
#define SPEED_LOOP_DT_SEC       CONTROL_LOOP_DT

/* ==========================================================================
 * 速度环闭环单位域换算 (SPEED_LOOP_DOMAIN 真源在 project_compile_switches.h)
 *   脉冲域(PULSE): 目标/反馈/误差都工作在"脉冲每控制周期"，增量式 PID 不带 dt。
 *   物理域(RAD_S): 目标/反馈/误差统一为"轮 rad/s"，增量式 PID 带 dt 归一化。
 *   换算系数 S = 脉冲/周期 -> 轮 rad/s，与 motion_model.c 的 pulse_to_regular()
 *   完全一致；增量式 PID 增益按下式换算以保证两域产生完全相同的 PWM:
 *     - Kp 项 (Δe)       : 物理 = 脉冲 / S
 *     - Ki 项 (e·dt)     : 物理 = 脉冲 / (S·dt)
 *     - Kd 项 (Δ²e / dt) : 物理 = 脉冲 · dt / S
 *   FF 增益(/S)、加速度上限/死区/阶跃幅值(×S) 同理按物理量纲换算。
 *   (对角线轮速增益无量纲, 无需换算。)
 *   PULSE 域下各 scale 恒为 1.0，行为与历史完全一致。
 * ========================================================================== */
#if SPEED_LOOP_DOMAIN == SPEED_LOOP_DOMAIN_RAD_S
#define SPEED_LOOP_PULSE_TO_WHEEL_RAD     ((2.0f * My_PI * ENCODER_GEAR_TEETH) / (ENCODER_LINES * DRIVEN_GEAR_TEETH * PID_dT))
#define SPEED_KP_GAIN_SCALE   (1.0f / SPEED_LOOP_PULSE_TO_WHEEL_RAD)
#define SPEED_KI_GAIN_SCALE   (1.0f / (SPEED_LOOP_PULSE_TO_WHEEL_RAD * SPEED_LOOP_DT_SEC))
#define SPEED_KD_GAIN_SCALE   (SPEED_LOOP_DT_SEC / SPEED_LOOP_PULSE_TO_WHEEL_RAD)
#define SPEED_FF_GAIN_SCALE   (1.0f / SPEED_LOOP_PULSE_TO_WHEEL_RAD)
#define SPEED_ACCEL_CAP_SCALE (SPEED_LOOP_PULSE_TO_WHEEL_RAD)
#define SPEED_DEADBAND_SCALE  (SPEED_LOOP_PULSE_TO_WHEEL_RAD)
#define SPEED_STEP_SCALE      (SPEED_LOOP_PULSE_TO_WHEEL_RAD)
#else
#define SPEED_LOOP_PULSE_TO_WHEEL_RAD (1.0f)
#define SPEED_KP_GAIN_SCALE   (1.0f)
#define SPEED_KI_GAIN_SCALE   (1.0f)
#define SPEED_KD_GAIN_SCALE   (1.0f)
#define SPEED_FF_GAIN_SCALE   (1.0f)
#define SPEED_ACCEL_CAP_SCALE (1.0f)
#define SPEED_DEADBAND_SCALE  (1.0f)
#define SPEED_STEP_SCALE      (1.0f)
#endif

#define SPEED_REF_ACCEL_CAP     (20.0f)     /* ref_accel 物理上限(脉冲/cycle²):
                                              *   取值 = 麦轮实测起步平均加速度上限 × 余量系数
                                              *   (典型起步可达加速度 = max_speed / 0→max 拍数,
                                              *    由 ramp 实际 profile 导出, 不写死)。
                                              *   与 5ms 周期下的 50.0f 物理等效 (目标值与
                                              *   本 cap 均随控制周期线性缩放)。
                                              *   ramp 起步首拍 dTarget/dt 通常远大于
                                              *   物理可达,这个 cap 是关键安全网。 */
#define SPEED_BRAKE_FF_SCALE    (0.0f)      /* 刹车方向 FF 缩放系数 (0.0~1.0)
                                              *   0.0 = 刹车时彻底关 FF,只让 PID 干
                                              *   0.3 = 刹车时用 30% FF 帮忙 (可选)
                                              *   1.0 = 加速/刹车用同 Kff
                                              *
                                              * 【v2 崩溃教训】update_motion_ramp 有
                                              *   2.5x 刹车 boost,ref_target 砸得比
                                              *   加速猛,FF 在刹车方向帮倒忙,Out 在
                                              *   ±MaxOut 之间反复跳 → 死循环震荡。
                                              *   当前 0.0 彻底关闭刹车 FF；若重新启用后抖动，
                                              *   先恢复 0.0,再全关 SPEED_FF_ENABLED。 */

/* 2026-06-02: 单纯前进后退时关 CC.
 *   用户观察: 直行/后退时 CC (对角线对均值同步锚) 偶尔让车抖.
 *   根因: 4 轮编码器纵向速度存在 wheel-by-wheel 偏置 (齿比/摩擦),
 *          CC 把这个纵向偏置误判为"需要修的横向漂移", 反向注入 PID 误差.
 *   修法: |body_vy| < THRESH 视为纯纵向, CC=0.
 *         横向平移或斜向 (|body_vy| >= THRESH) 保留 CC, 那是它该修的工况.
 *   单位说明: last_body_vy 是 update_motion_ramp() 之后的 ramped body-frame 速度, m/s.
 *         直行/横向平移工作区留足够余量, 阈值见 SPEED_CC_DISABLE_STRAIGHT_THRESH.
 *   关闭: 把这个宏改成一个大于任何合理 |body_vy| 的值, 或 SPEED_CC_ENABLED=0 都行. */
#define SPEED_CC_DISABLE_STRAIGHT_THRESH (0.10f)

/* [speed-bias-diag-gain] 方向档对角线轮速增益 (开环 feedforward).
 *   动机: 单轮速度环 PID 即便调到理想, 也只能让 4 轮"转速"一致; 麦轮两对角线
 *   (LF-RB 主对角线 / RF-LB 副对角线) 的摩擦/齿比差异使等转速下出力不均 →
 *   直行产生横向漂移、平移产生纵向漂移. 本增益按当前方向档/距离段, 给主对角线
 *   相对副对角线一个轮速比 (无量纲), 让两对角线"转速"人为错开以平衡出力.
 *
 *   与 CC (闭环反馈同步锚) 正交: CC 修对角线对内动态同步, 本增益修对角线间静态偏置.
 *
 *   注入点: PID_thread_entry_1 的 FF/CC 块, 零和重分配:
 *     main_diag (LF/RB): effective_target += sign(ref_target) * delta;
 *     sec_diag  (RF/LB): effective_target -= sign(ref_target) * delta;
 *     delta = (gain - 1.0) * (|t0|+|t1|+|t2|+|t3|)/4.
 *   零和保证 4 轮总轮速和与旋转(ω)不变 → 不改变目标前进距离; 只注入正交轴分量
 *   抵消对角线不对称造成的横向/纵向漂移. 默认全 1.0 → 字节级零回归.
 *
 *   三重门 (任一不满足 gain=1.0):
 *     1) SPEED_SETPOINT_BIAS_ENABLED 总开关 (紧急逃生置 0);
 *     2) tuning_active (PID 调参模式) 下绕开, 避免污染单轮辨识;
 *     3) 车身运动门: |vx|+|vy| >= SPEED_BIAS_GATE_THRESH 才注入.
 *        停车 / 原地旋转 (纯 omega) 时车身平移速度=0 → 关 → 防爬行、
 *        防干扰角度环保持. 直行/平移时车身在动 → 开.
 *
 *   符号约定: gain 是"主/副对角线轮速比", 沿各轮目标转向注入:
 *     gain>1 → 主对角线沿目标转向多给, 副对角线少给 (主略快);
 *     gain<1 → 主对角线少给, 副对角线多给 (主略慢);
 *     ref_target=0 → 不注入.
 *   调参靠观察: 直行/平移跑偏方向 → 微调对应方向档 gain (1.0 附近, 如 0.95~1.05). */
#define SPEED_SETPOINT_BIAS_ENABLED  (0)       /* All direction setpoint diagonal gains disabled (gain=1.0). */
#define SPEED_BIAS_GATE_THRESH       (0.05f)   /* 车身平移速度 L1 范数门限 (m/s), 低于此视为停车/纯旋转 */

/* 2026-07-13 [speed-static-ff] 逐方向、逐轮静摩擦 PWM 前馈.
 *   注入点位于增量式速度 PID 之后、电机 PWM 之前，不改变轮速 Target:
 *     applied_pwm = PID_out + accel_ff + sign(ref_target) * static_ff_pwm.
 *   参数是非负 PWM 幅值，目标为 0 时不注入。各方向/各轮初值见
 *   motion_parameter_defaults.h 的 MOTION_ACTIVE_SPEED_STATIC_FF_PWM_INITIALIZER；
 *   将对应项置 0 可关闭该轮该方向的补偿。
 *   PID 独占调参默认绕开；测完纯 PID 后，可临时打开 TUNING_ENABLED 对比起步同步。 */
#define SPEED_STATIC_FF_ENABLED         (0)  /* 结构总开关；表全 0 时无行为变化 */
#define SPEED_STATIC_FF_TUNING_ENABLED  (0)  /* 1=KEY4 速度阶跃也注入；0=调参模式保持纯 PID */

// --- Wheel PID auto-zero (停车归零) ---
// 增量式 PID 没有"停车归零"路径：Out 会按 Kp*Δe + Ki*e 累加，停稳后靠
// 编码器反馈慢慢收敛，但 Ki 的小残量 + 编码器零点漂移会让 Out 卡在一个
// 非零值；下一段起步时会"先按残留推力动一下"再跟上新 Target。
// 兜底：target 持续为 0 且反馈 |feedback| <= WHEEL_PID_AUTOZERO_DEADBAND_PULSE
// 累计 WHEEL_PID_AUTOZERO_DWELL_TICKS 拍后，强制把 Out 清零。
//   - 静止判定物理时长 = DWELL_TICKS × PID_dT，取值应盖过 ramp 收完 +
//     编码器衰减的物理过渡；
//   - DEADBAND 与 PID 反馈同单位（脉冲/PID 周期），换算轮缘速度 =
//     pulse_to_regular(DEADBAND) × WHEEL_RADIUS (m/s)。
// 关闭方式：把 WHEEL_PID_AUTOZERO_ENABLED 置 0 即可，不影响其他逻辑。
#define WHEEL_PID_AUTOZERO_ENABLED       (0)       // 总开关：1=启用，0=禁用
#define WHEEL_PID_AUTOZERO_DWELL_TICKS   (75u)     // 静止判定窗拍数；物理时长 = 本值 × PID_dT
#define WHEEL_PID_AUTOZERO_DEADBAND_PULSE (0.8f)   // 反馈绝对值阈值(与 PID 反馈同单位: 脉冲/PID 周期)

// Speed PID variables (Incremental)
/* 四个轮子的增量式速度PID结构体，全部初始化为0 */
PID_Incremental_t VLeft_F = {0};   /* 左前轮速度PID */
PID_Incremental_t VLeft_B = {0};   /* 左后轮速度PID */
PID_Incremental_t VRight_F = {0};  /* 右前轮速度PID */
PID_Incremental_t VRight_B = {0};  /* 右后轮速度PID */

/* Legacy menu mirrors, not formal four-direction control defaults.
 * The active defaults are centralized in motion_parameter_defaults.h. */
float speed_P = 30.39f;     /* 比例系数 */
float speed_I = 5.503f;     /* 积分系数 */
float speed_D = 0.0f;       /* 微分系数 */
float speed_max_out = 4000.0f; /* Conservative PWM output limit. */

/* 2026-07-01 [speed-pid-4way] 4 向方向档速度 PID 参数表; 2026-08-14
 *   [speed-pid-seg] 扩展为 [direction][segment][wheel].
 *   wheel 顺序: LF/RF/LB/RB. direction 用 SPEED_PID_DIR_* (motion_model.h).
 *   segment 用 BODY_COMP_SEGMENT_0/1/2 (motion_model.h) - 与 body
 *   bias/correction 同一种距离分段 (SEG0=0-50cm, SEG1=50-100cm, SEG2=>100cm),
 *   主线程在段初按本段总距离锁存进 g_body_comp_segment (motion_model.c),
 *   ISR 懒加载检测 (方向, 段) 任一变化即软切.
 *   改 motion_parameter_defaults.h 对应固件/方向/距离段的 4 个
 *   {kp,ki,kd,max_out} 后重编译即生效.
 *   消费: speed_pid_apply_direction_segment 按 (g_speed_pid_direction,
 *         g_body_comp_segment) 把对应行装进 4 个 PID 结构体;
 *         speed_pid_get_params 返回当前生效 (方向,段) 行 (供 pid_tuning
 *         snapshot 显示). */
/* [speed-bias-diag-gain] 方向档对角线轮速增益表 [direction][segment].
 *   direction 用 SPEED_PID_DIR_* (motion_model.h), 每项 = 主对角线(LF+RB)
 *   相对副对角线(RF+LB)的轮速比 (无量纲), 默认 4x3 全 1.0 = 零回归.
 *   消费: PID_thread_entry_1 FF/CC 块按 (s_speed_pid_dir_applied,
 *         s_speed_pid_seg_applied) 取该 (方向,段) 增益, 零和重分配进 effective_target
 *         (主对角线 +Δ / 副对角线 -Δ, Δ=(gain-1)*平均|轮速|; 总轮速和与旋转不变).
 *         三重门 (总开关/调参绕开/车身运动门) 见顶部宏注释.
 *   调参: 烧板后改唯一配置头对应方向/距离段的增益值重编译即生效.
 *
 * 2026-07-13 [speed-static-ff] 静摩擦 PWM 前馈表 [direction][segment][wheel].
 *   行: FORWARD/BACKWARD/LEFT/RIGHT；中段: SEG0/1/2；列: LF/RF/LB/RB；单位: PWM。
 *   每项填写非负幅值，实际正负由该轮 ref_target 决定。
 *   参数仅由用户根据实车起步阈值填写；全 0 表示严格关闭补偿。
 *
 * 静止 HOLD 小角误差下的静摩擦前馈滞回门单位为 deg；exit > enter > 0 时启用。
 * 唯一数值入口和 active alias 统一在 motion_parameter_defaults.h。
 * 下方仍是 PWA 可写的 live globals (PWA/menu 写入经 speed_pid_params_broadcast /
 * speed_setpoint_bias_broadcast 广播到全部距离段)。 */
SpeedPidParams g_speed_pid_params_dir[SPEED_PID_DIR_COUNT][BODY_COMP_SEGMENT_COUNT][4] =
    MOTION_ACTIVE_SPEED_PID_PARAMS_INITIALIZER;
float g_speed_ff_gain = MOTION_ACTIVE_SPEED_FF_GAIN;
float g_speed_cc_gain = MOTION_ACTIVE_SPEED_CC_GAIN;
float g_speed_setpoint_bias_dir[SPEED_PID_DIR_COUNT][BODY_COMP_SEGMENT_COUNT] =
    MOTION_ACTIVE_SPEED_SETPOINT_BIAS_INITIALIZER;
float g_speed_static_ff_pwm[SPEED_PID_DIR_COUNT][BODY_COMP_SEGMENT_COUNT][4] =
    MOTION_ACTIVE_SPEED_STATIC_FF_PWM_INITIALIZER;
float g_speed_static_ff_hold_enter_deg =
    MOTION_ACTIVE_SPEED_STATIC_FF_HOLD_ENTER_DEG;
float g_speed_static_ff_hold_exit_deg =
    MOTION_ACTIVE_SPEED_STATIC_FF_HOLD_EXIT_DEG;

static float s_prev_speed_target[4] = {0.0f, 0.0f, 0.0f, 0.0f};  /* 上一拍 4 轮 Target, 顺序 LF/RF/LB/RB */
static volatile int16 s_speed_applied_pwm[4] = {0, 0, 0, 0};      /* 实际送入 motor_X_pwm 的值 */
static uint8_t s_speed_static_ff_hold_blocked = 0u;

/* v4 整个功能已在本次提交彻底删除 (单位换算 bug + 跟角度环冲突)。
 * 历史代码见 git log 871197f 之前的 commit (bee0f5a / 31d2355 / be79ee7) */

float encoder_Left_F_speed  = 0.0f;
float encoder_Right_F_speed = 0.0f;
float encoder_Left_B_speed  = 0.0f;
float encoder_Right_B_speed = 0.0f;

int stop_encoder_data_gain = 10;
int32 encoder_data1_position = 0;
int32 encoder_data2_position = 0;
int32 encoder_data3_position = 0;
int32 encoder_data4_position = 0;

int8 go_flag=0;
int set_speed = -100;
float imu_gain=0.0;
int change_set_speed=0;
int change_set_speed2=0;

float step_size = 500.0f;
int32_t last_encoder_position = 0;

int angle_finish_flag = 0;

static PID_Positional_t s_pid_tuning_position_pid = {0};
static uint8_t s_pid_tuning_bootstrapped = 0u;
static float s_pid_tuning_speed_target_pulse = 0.0f;
static float s_pid_tuning_angle_target_deg = 0.0f;
static float s_pid_tuning_position_target_count = 0.0f;
static float s_pid_tuning_last_controller_output = 0.0f;
static int8_t s_pid_tuning_last_step_direction = 0;
static uint32_t s_pid_tuning_waveform_reset_token = 0u;
static uint8_t s_pid_tuning_speed_step_running = 0u;
static uint32_t s_pid_tuning_speed_step_ticks_left = 0u;
static int s_pid_tuning_speed_step_direction = SPEED_PID_DIR_RIGHT;

#define PID_TUNING_SPEED_STEP_CONTROL_TICK_MS CONTROL_LOOP_PERIOD_MS
#define PID_TUNING_SPEED_STEP_HOLD_TICKS \
    ((uint32_t)((PID_TUNING_SPEED_STEP_HOLD_MS + PID_TUNING_SPEED_STEP_CONTROL_TICK_MS - 1u) / \
                PID_TUNING_SPEED_STEP_CONTROL_TICK_MS))

static PID_Incremental_t *speed_pid_handle_by_wheel(PidTuningWheel wheel)
{
    switch (wheel) {
    case PID_TUNING_WHEEL_LF:
        return &VLeft_F;
    case PID_TUNING_WHEEL_RF:
        return &VRight_F;
    case PID_TUNING_WHEEL_LB:
        return &VLeft_B;
    case PID_TUNING_WHEEL_RB:
    default:
        return &VRight_B;
    }
}

/* 2026-07-01 [speed-pid-4way] 当前已应用到 4 个 PID 结构体的方向档 (懒加载哨兵).
 *   -1 = 未装过 (Pid_Init 前), speed_pid_get_params 守卫回退 FORWARD.
 * 2026-08-14 [speed-pid-seg] 同义的距离段哨兵: -1 = 未装过, 守卫回退 SEG0. */
static int s_speed_pid_dir_applied = -1;
static int s_speed_pid_seg_applied = -1;

static int speed_static_ff_hold_gate_allows(void)
{
#if SPEED_STATIC_FF_ENABLED
    const float enter_deg = g_speed_static_ff_hold_enter_deg;
    const float exit_deg = g_speed_static_ff_hold_exit_deg;
    const float hold_error_abs_deg = motion_static_hold_error_abs_deg();

    /* Invalid/zero thresholds disable this optional gate. Leaving static HOLD
     * also clears the latch so TURN and moving HOLD always retain feedforward. */
    if (enter_deg <= 0.0f || exit_deg <= enter_deg || hold_error_abs_deg < 0.0f) {
        s_speed_static_ff_hold_blocked = 0u;
        return 1;
    }

    if (s_speed_static_ff_hold_blocked) {
        if (hold_error_abs_deg >= exit_deg) {
            s_speed_static_ff_hold_blocked = 0u;
        }
    } else if (hold_error_abs_deg <= enter_deg) {
        s_speed_static_ff_hold_blocked = 1u;
    }

    return s_speed_static_ff_hold_blocked ? 0 : 1;
#else
    return 1;
#endif
}

int speed_static_ff_hold_gate_is_blocked(void)
{
    return s_speed_static_ff_hold_blocked ? 1 : 0;
}

static float speed_static_ff_for_target(int dir, int seg, int wheel,
                                        float ref_target,
                                        int tuning_active, int hold_gate_allows)
{
#if SPEED_STATIC_FF_ENABLED
    float magnitude;

    if ((tuning_active && !SPEED_STATIC_FF_TUNING_ENABLED) ||
        !hold_gate_allows ||
        (unsigned)dir >= (unsigned)SPEED_PID_DIR_COUNT ||
        (unsigned)seg >= (unsigned)BODY_COMP_SEGMENT_COUNT ||
        (unsigned)wheel >= 4u || ref_target == 0.0f) {
        return 0.0f;
    }

    magnitude = fabsf(g_speed_static_ff_pwm[dir][seg][wheel]);
    return (ref_target > 0.0f) ? magnitude : -magnitude;
#else
    (void)dir;
    (void)seg;
    (void)wheel;
    (void)ref_target;
    (void)tuning_active;
    (void)hold_gate_allows;
    return 0.0f;
#endif
}

const SpeedPidParams *speed_pid_get_params(PidTuningWheel wheel)
{
    uint8_t index = (uint8_t)wheel;

    if (index >= 4u) {
        index = (uint8_t)PID_TUNING_WHEEL_RB;
    }
    int dir = s_speed_pid_dir_applied;
    if (dir < 0 || dir >= SPEED_PID_DIR_COUNT) {
        dir = SPEED_PID_DIR_FORWARD;  // Pid_Init 前守卫
    }
    int seg = s_speed_pid_seg_applied;
    if (seg < 0 || seg >= BODY_COMP_SEGMENT_COUNT) {
        seg = BODY_COMP_SEGMENT_0;    // Pid_Init 前守卫
    }
    return &g_speed_pid_params_dir[dir][seg][index];
}

/* 按当前闭环单位域把"脉冲域整定"的速度 PID 增益换算成"物理域 + dt 归一化"增益。
 * PULSE 域下各 scale 恒为 1.0 原样返回；RAD_S 域下按顶部换算注释乘以 scale。 */
static void speed_pid_active_gains(const SpeedPidParams *p, float *kp, float *ki, float *kd)
{
    *kp = p->kp * SPEED_KP_GAIN_SCALE;
    *ki = p->ki * SPEED_KI_GAIN_SCALE;
    *kd = p->kd * SPEED_KD_GAIN_SCALE;
}

static void speed_pid_apply_single(PidTuningWheel wheel)
{
    const SpeedPidParams *params = speed_pid_get_params(wheel);
    float kp, ki, kd;
    speed_pid_active_gains(params, &kp, &ki, &kd);
    PID_Incremental_Init(speed_pid_handle_by_wheel(wheel), kp, ki, kd, params->max_out);
}

static void speed_pid_apply_all_configs(void)
{
    speed_pid_apply_single(PID_TUNING_WHEEL_LF);
    speed_pid_apply_single(PID_TUNING_WHEEL_RF);
    speed_pid_apply_single(PID_TUNING_WHEEL_LB);
    speed_pid_apply_single(PID_TUNING_WHEEL_RB);
}

/* 2026-08-14 [speed-pid-seg] 当前生效距离段的唯一合法化入口:
 *   g_body_comp_segment 越界时兜底 SEG0. PWA/menu 读写分段表统一走本函数取段,
 *   与 ISR 懒加载/软切保持同一段 (段初锁存语义见 motion_model.c). */
int speed_pid_segment_current(void)
{
    const int seg = g_body_comp_segment;

    return (seg >= BODY_COMP_SEGMENT_0 && seg < BODY_COMP_SEGMENT_COUNT)
               ? seg : BODY_COMP_SEGMENT_0;
}

/* 2026-07-01 [speed-pid-4way] 按方向懒加载 4 组 PID 参数到 4 个 PID 结构体;
 * 2026-08-14 [speed-pid-seg] 扩展为按 (方向, 距离段) 懒加载.
 *   软切 (bumpless): 只覆写 Kp/Ki/Kd/MaxOut, 保留 Out/Error/Error_1/Error_2.
 *   增量式 PID 的 Out 是累加器 (相当于积分项), 切档时保留它避免瞬时推力突变.
 *   Thread safety: main thread (Pid_Init/PWA) 与 2ms ISR (PID_thread_entry_1)
 *   只写 4 个 PID 结构体的增益字段 + 2 个哨兵, 无阻塞, ISR 安全. */
void speed_pid_apply_direction_segment(int dir, int seg)
{
    if (dir < 0 || dir >= SPEED_PID_DIR_COUNT) {
        dir = SPEED_PID_DIR_FORWARD;
    }
    if (seg < 0 || seg >= BODY_COMP_SEGMENT_COUNT) {
        seg = BODY_COMP_SEGMENT_0;
    }
    PID_Incremental_t *const wheels[4] = {&VLeft_F, &VRight_F, &VLeft_B, &VRight_B};
    for (int w = 0; w < 4; w++) {
        const SpeedPidParams *p = &g_speed_pid_params_dir[dir][seg][w];
        float kp, ki, kd;
        speed_pid_active_gains(p, &kp, &ki, &kd);
        wheels[w]->Kp     = kp;
        wheels[w]->Ki     = ki;
        wheels[w]->Kd     = kd;
        wheels[w]->MaxOut = p->max_out;
    }
    s_speed_pid_dir_applied = dir;
    s_speed_pid_seg_applied = seg;
}

/* 兼容包装: 方向显式给定, 段取当前锁存 g_body_comp_segment (经合法化入口). */
void speed_pid_apply_direction(int dir)
{
    speed_pid_apply_direction_segment(dir, speed_pid_segment_current());
}

/* 2026-08-14 [speed-pid-seg] PWA/menu 等外部写入的广播入口: 把 (dir, wheel) 的
 *   单个 PID 字段写到全部距离段 - 调参链路没有段选择通道, 广播保证调参值在
 *   任意段切换后仍然生效; 分段差异化数值只在本仓参数头按段改.
 *   field 用 SPEED_PID_FIELD_KP/KI/KD/MAX_OUT 选择. */
void speed_pid_params_broadcast(int dir, int wheel, int field, float val)
{
    if (dir < 0 || dir >= SPEED_PID_DIR_COUNT || wheel < 0 || wheel >= 4) {
        return;
    }
    for (int seg = 0; seg < BODY_COMP_SEGMENT_COUNT; seg++) {
        SpeedPidParams *p = &g_speed_pid_params_dir[dir][seg][wheel];
        switch (field) {
        case SPEED_PID_FIELD_KP:      p->kp = val;      break;
        case SPEED_PID_FIELD_KI:      p->ki = val;      break;
        case SPEED_PID_FIELD_KD:      p->kd = val;      break;
        case SPEED_PID_FIELD_MAX_OUT: p->max_out = val; break;
        default: break;
        }
    }
}

/* 同上, 对角线增益表广播: 把 (dir) 的增益写到全部距离段. */
void speed_setpoint_bias_broadcast(int dir, float val)
{
    if (dir < 0 || dir >= SPEED_PID_DIR_COUNT) {
        return;
    }
    for (int seg = 0; seg < BODY_COMP_SEGMENT_COUNT; seg++) {
        g_speed_setpoint_bias_dir[dir][seg] = val;
    }
}

static float pid_tuning_wrap_angle_deg(float angle_deg)
{
    // NaN/INF 守卫：与 motion_model.c 的 wrap_angle_deg 保持同样的兜底语义。
    if (isnan(angle_deg) || isinf(angle_deg)) {
        return angle_deg;
    }
    while (angle_deg >= 360.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < 0.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float pid_tuning_wrap_angle_error(float error_deg)
{
    // NaN/INF 守卫：调参模式下 target/feedback 若被外部污染，下面 while 比较恒假，
    // NaN 会被原样塞进 PID 触发后续积分污染。直接返回原值由调用者处理。
    if (isnan(error_deg) || isinf(error_deg)) {
        return error_deg;
    }
    while (error_deg > 180.0f) {
        error_deg -= 360.0f;
    }
    while (error_deg < -180.0f) {
        error_deg += 360.0f;
    }
    return error_deg;
}

static PID_Incremental_t *pid_tuning_selected_speed_pid(void)
{
    return speed_pid_handle_by_wheel(PID_TUNING_SELECTED_WHEEL);
}

static int32_t *pid_tuning_selected_position_feedback_ptr(void)
{
    switch (PID_TUNING_SELECTED_WHEEL) {
    case PID_TUNING_WHEEL_LF:
        return &encoder_data1_position;
    case PID_TUNING_WHEEL_RF:
        return &encoder_data2_position;
    case PID_TUNING_WHEEL_LB:
        return &encoder_data3_position;
    case PID_TUNING_WHEEL_RB:
    default:
        return &encoder_data4_position;
    }
}

static float pid_tuning_wheel_direction_sign(PidTuningWheel wheel)
{
    switch (wheel) {
    case PID_TUNING_WHEEL_RF:
    case PID_TUNING_WHEEL_RB:
        return -1.0f;
    case PID_TUNING_WHEEL_LF:
    case PID_TUNING_WHEEL_LB:
    default:
        return 1.0f;
    }
}

static float pid_tuning_get_encoder_feedback_raw(PidTuningWheel wheel)
{
    switch (wheel) {
    case PID_TUNING_WHEEL_LF:
        return (float)encoder_Left_F_speed;
    case PID_TUNING_WHEEL_RF:
        return (float)encoder_Right_F_speed;
    case PID_TUNING_WHEEL_LB:
        return (float)encoder_Left_B_speed;
    case PID_TUNING_WHEEL_RB:
    default:
        return (float)encoder_Right_B_speed;
    }
}

static float pid_tuning_selected_position_feedback(void)
{
    return pid_tuning_wheel_direction_sign(PID_TUNING_SELECTED_WHEEL) *
           (float)(*pid_tuning_selected_position_feedback_ptr());
}

static int pid_tuning_speed_step_default_direction_from_switch3(void)
{
    return (gpio_get(SWITCH3) == 1) ? SPEED_PID_DIR_LEFT : SPEED_PID_DIR_RIGHT;
}

static int pid_tuning_speed_step_resolve_direction(void)
{
    extern volatile int g_depart_direction;

    switch (g_depart_direction) {
    case 1:
        return SPEED_PID_DIR_BACKWARD;  /* KEY1: DOWN / backward */
    case 2:
        return SPEED_PID_DIR_FORWARD;   /* KEY3: UP / forward */
    case 3:
        return SPEED_PID_DIR_LEFT;
    case 4:
        return SPEED_PID_DIR_RIGHT;
    default:
        return pid_tuning_speed_step_default_direction_from_switch3();
    }
}

static int pid_tuning_speed_step_consume_direction_for_start(void)
{
    extern volatile int g_depart_direction;
    const int dir = pid_tuning_speed_step_resolve_direction();

    if (g_depart_direction >= 1 && g_depart_direction <= 4) {
        g_depart_direction = 0;
    }
    return dir;
}

static float pid_tuning_speed_step_target_sign_for_dir(int dir, PidTuningWheel wheel)
{
    /* KEY4 速度阶跃直接写 PID Target, 不经过 apply_mecanum_kinematics()/speed_set().
     * 这张表是速度阶跃直写链路的独立实测方向矩阵, 不从正式发车运动学矩阵推导。 */
    static const float signs[SPEED_PID_DIR_COUNT][4] = {
        /* SPEED_PID_DIR_FORWARD  */ {  1.0f, -1.0f,  1.0f, -1.0f },
        /* SPEED_PID_DIR_BACKWARD */ { -1.0f,  1.0f, -1.0f,  1.0f },
        /* SPEED_PID_DIR_LEFT     */ { -1.0f, -1.0f,  1.0f,  1.0f },
        /* SPEED_PID_DIR_RIGHT    */ {  1.0f,  1.0f, -1.0f, -1.0f },
    };

    if (dir < 0 || dir >= SPEED_PID_DIR_COUNT) {
        dir = SPEED_PID_DIR_RIGHT;
    }
    if (wheel < PID_TUNING_WHEEL_LF || wheel > PID_TUNING_WHEEL_RB) {
        wheel = PID_TUNING_WHEEL_RB;
    }
    return signs[dir][wheel];
}

static void pid_tuning_speed_step_apply_direction_to_pid(void)
{
    g_speed_pid_direction = s_pid_tuning_speed_step_direction;
    /* [speed-pid-seg] (方向, 段) 任一变化才软切; 调参独占模式车不动,
     * 段保持上次锁存值 (上电即 SEG0), 稳态零开销语义与 ISR 懒加载一致. */
    if (s_speed_pid_dir_applied != s_pid_tuning_speed_step_direction ||
        s_speed_pid_seg_applied != speed_pid_segment_current()) {
        speed_pid_apply_direction(s_pid_tuning_speed_step_direction);
    }
}

static void pid_tuning_zero_all_speed_targets(void)
{
    VLeft_F.Target = 0.0f;
    VRight_F.Target = 0.0f;
    VLeft_B.Target = 0.0f;
    VRight_B.Target = 0.0f;
}

static void pid_tuning_reset_speed_loops(void)
{
    speed_pid_apply_all_configs();
}

static float pid_tuning_current_step_amplitude(void)
{
    switch (PID_TUNING_SELECTED_MODE) {
    case PID_TUNING_MODE_WHEEL_SPEED:
        return PID_TUNING_SPEED_STEP_PULSE;
    case PID_TUNING_MODE_CHASSIS_ANGLE:
        return PID_TUNING_ANGLE_STEP_DEG;
    case PID_TUNING_MODE_WHEEL_POSITION:
        return PID_TUNING_POSITION_STEP_COUNT;
    case PID_TUNING_MODE_NONE:
    default:
        return 0.0f;
    }
}

static void pid_tuning_speed_step_stop(void)
{
    s_pid_tuning_speed_target_pulse = 0.0f;
    s_pid_tuning_speed_step_running = 0u;
    s_pid_tuning_speed_step_ticks_left = 0u;
    s_pid_tuning_last_step_direction = 0;
    s_pid_tuning_waveform_reset_token++;
}

static void pid_tuning_speed_step_start(void)
{
    s_pid_tuning_speed_step_direction = pid_tuning_speed_step_consume_direction_for_start();
    pid_tuning_speed_step_apply_direction_to_pid();
    s_pid_tuning_speed_target_pulse = PID_TUNING_SPEED_STEP_PULSE;
    s_pid_tuning_speed_step_running = 1u;
    s_pid_tuning_speed_step_ticks_left = PID_TUNING_SPEED_STEP_HOLD_TICKS;
    s_pid_tuning_last_step_direction = 1;
    s_pid_tuning_waveform_reset_token++;
}

static void pid_tuning_speed_step_service(void)
{
    if (!s_pid_tuning_speed_step_running) {
        return;
    }

    if (s_pid_tuning_speed_step_ticks_left > 0u) {
        s_pid_tuning_speed_step_ticks_left--;
    }
    if (s_pid_tuning_speed_step_ticks_left == 0u) {
        pid_tuning_speed_step_stop();
    }
}

static void pid_tuning_bootstrap_if_needed(void)
{
    if (!PID_TUNING_EXCLUSIVE_ENABLED || s_pid_tuning_bootstrapped) {
        return;
    }

    pid_tuning_reset_speed_loops();
    pid_tuning_zero_all_speed_targets();
    s_pid_tuning_last_controller_output = 0.0f;
    s_pid_tuning_last_step_direction = 0;
    s_pid_tuning_speed_step_running = 0u;
    s_pid_tuning_speed_step_ticks_left = 0u;
    s_pid_tuning_speed_step_direction = pid_tuning_speed_step_resolve_direction();
    s_pid_tuning_waveform_reset_token++;

    switch (PID_TUNING_SELECTED_MODE) {
    case PID_TUNING_MODE_WHEEL_SPEED:
        s_pid_tuning_speed_target_pulse = 0.0f;
        pid_tuning_speed_step_apply_direction_to_pid();
        break;
    case PID_TUNING_MODE_CHASSIS_ANGLE:
        if (!motion_heading_source_ready()) {
            return;
        }
        {
            rt_base_t level = rt_hw_interrupt_disable();
            current_angle_start_flag = 1;
            s_pid_tuning_angle_target_deg = pid_tuning_wrap_angle_deg(current_angle);
            AngleSetpoint = s_pid_tuning_angle_target_deg;
            motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_TURN);
            SysAnglePID_out = 0.0f;
            SysAnglePID_flag = 1;
            rt_hw_interrupt_enable(level);
        }
        break;
    case PID_TUNING_MODE_WHEEL_POSITION:
        PID_Positional_Init(&s_pid_tuning_position_pid,
                            PID_TUNING_POSITION_KP,
                            PID_TUNING_POSITION_KI,
                            PID_TUNING_POSITION_KD,
                            PID_TUNING_POSITION_MAX_INTEGRAL,
                            PID_TUNING_POSITION_MAX_SPEED_PULSE);
        s_pid_tuning_position_pid.DeadZone = 0.0f;
        s_pid_tuning_position_target_count = pid_tuning_selected_position_feedback();
        break;
    case PID_TUNING_MODE_NONE:
    default:
        break;
    }

    s_pid_tuning_bootstrapped = 1u;
}

void Pid_param_set(void) 
{
    speed_pid_apply_all_configs();
}

void Pid_Init(void)
{
    /* 2026-07-01 [speed-pid-4way] 启动装 FORWARD 组: apply_all_configs 走 PID_Incremental_Init
     *   清零状态 + 装填增益 (get_params 守卫 s_speed_pid_dir_applied=-1 → 返回 FORWARD 行),
     *   再标记哨兵 = FORWARD, ISR 首拍不会重复装.
     * 2026-08-14 [speed-pid-seg] 双哨兵: 段哨兵同步取当前锁存段 (上电即 SEG0),
     *   get_params 守卫回退 (FORWARD, SEG0) 与 ISR 懒加载首拍一致. */
    g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
    speed_pid_apply_all_configs();
    s_speed_pid_dir_applied = SPEED_PID_DIR_FORWARD;
    s_speed_pid_seg_applied = speed_pid_segment_current();
}

void encoder_init(void) {
  // 按 ENCODER_MODE_QUAD 总开关切换 4 路主动轮编码器 init (2026-06-27 增):
  //   0 = encoder_dir_init  (方向编码器, Count & Direction mode)
  //   1 = encoder_quad_init (真正交 mode, A/B 两相 4x 解码)
  // seekfree 库原 encoder_dir_init 是 encoder_quad_init 的空 shell wrapper (zf_qtimer.c:173-177),
  // 两者调用同一个 QTMR 初始化路径; 本处分两个 init 走两条路径
  // 是为了在预编译阶段就明确切换 mode 不会占位走错 (不同 mode
  // 要 pulse 顺序 + dir 顺序都不同, 实际运行时需逐轮测试方向性).
#if ENCODER_MODE_QUAD
  encoder_quad_init(ENCODER_1, ENCODER_1_LSB, ENCODER_1_DIR);
  encoder_quad_init(ENCODER_2, ENCODER_2_LSB, ENCODER_2_DIR);
  encoder_quad_init(ENCODER_3, ENCODER_3_LSB, ENCODER_3_DIR);
  encoder_quad_init(ENCODER_4, ENCODER_4_LSB, ENCODER_4_DIR);
#else
  encoder_dir_init(ENCODER_1, ENCODER_1_LSB, ENCODER_1_DIR);
  encoder_dir_init(ENCODER_2, ENCODER_2_LSB, ENCODER_2_DIR);
  encoder_dir_init(ENCODER_3, ENCODER_3_LSB, ENCODER_3_DIR);
  encoder_dir_init(ENCODER_4, ENCODER_4_LSB, ENCODER_4_DIR);
#endif
  wheel_speed_mt_init();
}
extern volatile int temp_angle,temp_speed;
// regular_to_pulse
// Mecanum wheel angular speeds feed PID Target in pulse/2ms.
// 符号约定：底盘坐标系 fwd=+x、left=+y；运动学输出的 w_fl/w_fr/w_rl/w_rr
// 已在 apply_mecanum_kinematics 内做 fwd/left 硬件方向补偿。
// 编码器读数侧 (2026-06-27 修正, 实测零速扰动响应推得):
//   * LF/LB (左侧, 已换 AB 编码器): raw 朝前为 +N, motor_pwm 与 encoder 同向,
//     PID 取 +encoder_get_count 即可形成稳定负反馈.
//   * RF/RB (右侧, 仍 DIR 编码器): raw 朝前为 +N (与左侧一致),
//     但右侧 motor 接线极性与 encoder 反相 (motor_pwm+ 驱动 encoder- 方向),
//     PID 必须取 -encoder_get_count 才能形成稳定负反馈 — 否则零速锁定下
//     轻微扰动即正反馈失稳 (实测 2026-06-27 疯转症状). 这条负号补偿的是
//     电机相对编码器反相, 不是编码器自身极性, 与左侧负号(旧约定)起源不同.
// 右半轮 Target 仍取负号: 对齐右侧电机/编码器方向约定,
//   还原为与各自轮反馈同符号的 PID 目标。
void speed_set(void) {
#if SPEED_LOOP_DOMAIN == SPEED_LOOP_DOMAIN_RAD_S
  /* 物理域: 目标 = 轮 rad/s。mecanum_wheel_speed_rpm 是电机 rad/s，除以 GEAR_RATIO
   * (=DRIVEN_GEAR_TEETH/MOTOR_GEAR_TEETH) 换算到轮，与反馈 pulse_to_regular() 同域。
   * 右半轮目标取负号对齐右侧电机/编码器接线方向约定。 */
  VLeft_F.Target  =  (mecanum_wheel_speed_rpm[0] / GEAR_RATIO);
  VRight_F.Target = -(mecanum_wheel_speed_rpm[1] / GEAR_RATIO);
  VLeft_B.Target  =  (mecanum_wheel_speed_rpm[2] / GEAR_RATIO);
  VRight_B.Target = -(mecanum_wheel_speed_rpm[3] / GEAR_RATIO);
#else
  VLeft_F.Target  =  regular_to_pulse((mecanum_wheel_speed_rpm[0])); // 左前轮 PID 目标 =  +w_fl  (脉冲/2ms)
  VRight_F.Target = -regular_to_pulse((mecanum_wheel_speed_rpm[1])); // 右前轮 PID 目标 =  -w_fr  (脉冲/2ms)
  VLeft_B.Target  =  regular_to_pulse((mecanum_wheel_speed_rpm[2])); // 左后轮 PID 目标 =  +w_rl  (脉冲/2ms)
  VRight_B.Target = -regular_to_pulse((mecanum_wheel_speed_rpm[3])); // 右后轮 PID 目标 =  -w_rr  (脉冲/2ms)
#endif
}

static uint16_t s_wheel_autozero_dwell[4] = {0u, 0u, 0u, 0u}; // 4 轮独立计数，顺序 LF/RF/LB/RB

#if OMNI_DIRECTION_EXPERIMENT_ENABLED && MOTION_HEADING_FRAME_FIX_ENABLED
int speed_pid_reset_direction_at_rest(int dir)
{
    PID_Incremental_t *const wheels[4] = {&VLeft_F, &VRight_F, &VLeft_B, &VRight_B};
    float feedbacks[4];
    rt_base_t level;
    int reset_seg;

    if ((unsigned)dir >= (unsigned)SPEED_PID_DIR_COUNT) {
        return 0;
    }
    /* [speed-pid-seg] 与 ISR 懒加载取同一段 (合法化入口), 装完双哨兵同拍一致. */
    reset_seg = speed_pid_segment_current();

    level = rt_hw_interrupt_disable();
    feedbacks[0] = encoder_Left_F_speed;
    feedbacks[1] = encoder_Right_F_speed;
    feedbacks[2] = encoder_Left_B_speed;
    feedbacks[3] = encoder_Right_B_speed;
    if (last_body_vx != 0.0f || last_body_vy != 0.0f || last_body_omega != 0.0f ||
        VLeft_F.Target != 0.0f || VRight_F.Target != 0.0f ||
        VLeft_B.Target != 0.0f || VRight_B.Target != 0.0f) {
        rt_hw_interrupt_enable(level);
        return 0;
    }
    for (int w = 0; w < 4; ++w) {
        if (fabsf((float)feedbacks[w]) > WHEEL_PID_AUTOZERO_DEADBAND_PULSE * SPEED_DEADBAND_SCALE) {
            rt_hw_interrupt_enable(level);
            return 0;
        }
    }

    for (int w = 0; w < 4; ++w) {
        const SpeedPidParams *params = &g_speed_pid_params_dir[dir][reset_seg][w];
        float kp, ki, kd;
        speed_pid_active_gains(params, &kp, &ki, &kd);
        PID_Incremental_Init(wheels[w], kp, ki, kd, params->max_out);
        s_prev_speed_target[w] = 0.0f;
        s_speed_applied_pwm[w] = 0;
        s_wheel_autozero_dwell[w] = 0u;
        mecanum_wheel_speed_rpm[w] = 0.0f;
    }
    s_speed_static_ff_hold_blocked = 0u;
    g_speed_pid_direction = dir;
    s_speed_pid_dir_applied = dir;
    s_speed_pid_seg_applied = reset_seg;

    motor_0_pwm(0);
    motor_1_pwm(0);
    motor_2_pwm(0);
    motor_3_pwm(0);
    rt_hw_interrupt_enable(level);
    return 1;
}
#endif

void PID_thread_entry_1(void *arg) {
    int16 m_pulse_cycle[WHEEL_SPEED_MT_WHEEL_COUNT];
    float speed_pulse_cycle[WHEEL_SPEED_MT_WHEEL_COUNT];

    /* 2026-07-01 [speed-pid-4way] 方向档懒加载: 主线程在切段时写 g_speed_pid_direction,
     *   ISR 每拍检测变化, 变了才软切 4 组 PID (bumpless). 稳态零开销 (一次 int 比较).
     * 2026-08-14 [speed-pid-seg] 距离段懒加载: g_body_comp_segment 与 body
     *   bias/correction 同一种分段 (段初按本段总距离锁存), (方向, 段) 任一变化即软切.
     *   两个量都是 32-bit int, ARM 上读写原子, ISR 取本地快照避免与主线程写竞争. */
    {
        const int req_dir = g_speed_pid_direction;
        const int req_seg = g_body_comp_segment;
        if (req_dir != s_speed_pid_dir_applied || req_seg != s_speed_pid_seg_applied) {
            speed_pid_apply_direction_segment(req_dir, req_seg);
        }
    }
    // 速度反馈按速度区间自适应选择 T、M/T 融合或 M；累计位置只使用真实脉冲数。
    wheel_speed_mt_sample(m_pulse_cycle, speed_pulse_cycle);
#if SPEED_LOOP_DOMAIN == SPEED_LOOP_DOMAIN_RAD_S
    /* 物理域: 反馈转轮 rad/s (pulse_to_regular 已含齿轮比 30/70 与 ENCODER_LINES/PID_dT)。 */
    encoder_Left_F_speed  = pulse_to_regular(speed_pulse_cycle[WHEEL_SPEED_MT_LF]);
    encoder_Right_F_speed = pulse_to_regular(speed_pulse_cycle[WHEEL_SPEED_MT_RF]);
    encoder_Left_B_speed  = pulse_to_regular(speed_pulse_cycle[WHEEL_SPEED_MT_LB]);
    encoder_Right_B_speed = pulse_to_regular(speed_pulse_cycle[WHEEL_SPEED_MT_RB]);
#else
    encoder_Left_F_speed  = speed_pulse_cycle[WHEEL_SPEED_MT_LF];
    encoder_Right_F_speed = speed_pulse_cycle[WHEEL_SPEED_MT_RF];
    encoder_Left_B_speed  = speed_pulse_cycle[WHEEL_SPEED_MT_LB];
    encoder_Right_B_speed = speed_pulse_cycle[WHEEL_SPEED_MT_RB];
#endif
    encoder_data1_position += m_pulse_cycle[WHEEL_SPEED_MT_LF];
    encoder_data2_position += m_pulse_cycle[WHEEL_SPEED_MT_RF];
    encoder_data3_position += m_pulse_cycle[WHEEL_SPEED_MT_LB];
    encoder_data4_position += m_pulse_cycle[WHEEL_SPEED_MT_RB];

    pid_tuning_control_pre_update();
	
    // 2ms wheel-speed inner loop:
    // 1. 对上层的平移/角速度命令做加速度斜坡；
    // 2. 将底盘速度目标换算成四轮 RPM；
    // 3. 由四个增量式 PID 跟踪轮速。
    update_motion_ramp();

    /* 调参模式标志 (FF/CC 块共用,提到外层) */
    const int tuning_active = pid_tuning_mode_is_enabled();

    // Update target speeds based on current body velocity and angle PID
    mecanum_update_closed_loop();

    pid_tuning_control_post_update();

    // Speed Loop (Incremental) + Feedforward + Cross-coupling
    // 顺序：保存原始 Target → 算 diag_pair_avg / ref_accel → 注入 err_offset 调 PID
    //      → 独立合成 applied PWM + 限幅 → 恢复 Target 字段(保留原始指令值给 debug 显示)
    {
        PID_Incremental_t *const wheels[4] = {&VLeft_F, &VRight_F, &VLeft_B, &VRight_B};
        const float feedbacks[4] = {encoder_Left_F_speed, encoder_Right_F_speed,
                                    encoder_Left_B_speed,  encoder_Right_B_speed};
        const float ref_target[4] = {VLeft_F.Target, VRight_F.Target,
                                     VLeft_B.Target,  VRight_B.Target};
        /* tuning_active 已在外层声明(FF/CC 块共用),见 update_motion_ramp() 之后 */
        /* 2026-06-02: 单纯前进后退时关 CC (见 SPEED_CC_DISABLE_STRAIGHT_THRESH 注释)
         *   |body_vy| < THRESH → cc=0 (纯纵向)
         *   |body_vy| >= THRESH → cc=g_speed_cc_gain (横向/斜向, CC 该修的工况)
         *   fabsf 因为 ramped body 速度有正负, 阈值用绝对值. */
        const float cc_gain_eff   = (SPEED_CC_ENABLED && !tuning_active &&
                                     fabsf(last_body_vy) >= SPEED_CC_DISABLE_STRAIGHT_THRESH) ? g_speed_cc_gain : 0.0f;
        /* FF 增益: RAD_S 域下 ref_accel 单位为 rad/s²，增益按 1/S 换算 (PULSE 域 scale=1.0)。 */
        const float ff_gain_eff   = (SPEED_FF_ENABLED && !tuning_active) ? (g_speed_ff_gain * SPEED_FF_GAIN_SCALE) : 0.0f;
        const int static_ff_hold_gate_allows = speed_static_ff_hold_gate_allows();

        /* 2026-07-01 [speed-bias-4way] 方向档设定值偏置门 (三重门见顶部宏注释).
         *   车身平移速度 L1 范数 < 门限 → 视为停车/纯旋转 → bias 关 (防爬行/防干扰角度保持).
         *   bias_dir/bias_seg 取本拍已懒加载装载的 (方向, 段)
         *   (s_speed_pid_dir_applied / s_speed_pid_seg_applied, 与 PID 参数行一致);
         *   unsigned cast 兜底 -1 (静态初值, 首拍懒加载后必为 [0,COUNT)) 防 OOB. */
        const float body_speed_l1   = fabsf(last_body_vx) + fabsf(last_body_vy);
        const int   bias_enabled_eff = (SPEED_SETPOINT_BIAS_ENABLED && !tuning_active &&
                                        body_speed_l1 >= SPEED_BIAS_GATE_THRESH) ? 1 : 0;
        const int   bias_dir = ((unsigned)s_speed_pid_dir_applied < (unsigned)SPEED_PID_DIR_COUNT)
                                 ? s_speed_pid_dir_applied : SPEED_PID_DIR_FORWARD;
        const int   bias_seg = ((unsigned)s_speed_pid_seg_applied < (unsigned)BODY_COMP_SEGMENT_COUNT)
                                 ? s_speed_pid_seg_applied : BODY_COMP_SEGMENT_0;

        /* 1. 对角线对均值 —— "同步锚"  (v3 写法,2026-06-02 用户决定回炉)
         *    麦轮运动学 (v_x, v_y, omega) → 4 轮:
         *      LF = ( vx - vy - L*omega) / R      RB = ( vx - vy + L*omega) / R   ← 对角线 1 (LF+RB)
         *      RF = ( vx + vy + L*omega) / R      LB = ( vx + vy - L*omega) / R   ← 对角线 2 (RF+LB)
         *    横向运动 (vy) 时,LF+RB 同号,RF+LB 反号——两对"反向",必须独立同步,
         *    拉到一起会破坏交替符号模式 → 4 轮均拉向公共偏置 → vx = 公共偏置·R ≠ 0
         *    对角线对内同步、两对之间不互相拉 → LF=RB / RF=LB 各自稳定 → vx 偏置天然为 0
         *
         * 之前 v3 在 v4 共存时被怀疑有 bug,实际 v4 才是元凶(单位换算 + 跟角度环冲突)。
         * v4 已彻底删 (commit 0e720d3),现在单独测试 v3 是否真有 bug。
         * 如果"抬起后部 + 横向拉动"测试在 v3 单独下还有 vx 偏置,再回 v0 */
        const float diag1_avg = 0.5f * ((float)feedbacks[0] + (float)feedbacks[3]);  /* LF + RB */
        const float diag2_avg = 0.5f * ((float)feedbacks[1] + (float)feedbacks[2]);  /* RF + LB */
        /* 每轮查它所属的对角线对:
         *   w=0 LF → diag1   w=1 RF → diag2
         *   w=2 LB → diag2   w=3 RB → diag1 */
        const float diag_avg[4] = {diag1_avg, diag2_avg, diag2_avg, diag1_avg};

        /* [speed-bias-diag-gain] 对角线轮速增益: 本 (方向,段) 的主对角线(LF+RB)
         *   相对副对角线(RF+LB) 的轮速比, 无量纲. 默认 1.0 = 零行为变化; 三重门关时
         *   也回 1.0. delta 零和重分配: 主对角线沿目标转向 +delta, 副对角线 -delta,
         *   delta = (gain-1)*平均|轮速| → 4 轮总轮速和与旋转(ω)不变, 只注入正交轴
         *   分量抵消对角线摩擦不对称造成的横向/纵向漂移 (不改变目标前进距离). */
        const float ref_mag_avg = 0.25f * (fabsf(ref_target[0]) + fabsf(ref_target[1])
                                         + fabsf(ref_target[2]) + fabsf(ref_target[3]));
        const float diag_gain  = bias_enabled_eff ? g_speed_setpoint_bias_dir[bias_dir][bias_seg]
                                                  : 1.0f;
        const float diag_delta = (diag_gain - 1.0f) * ref_mag_avg;

        /* 2. 逐轮：算 effective_target → 调 PID → 合成前馈 PWM → 限幅 → 恢复 Target 字段 */
        for (int w = 0; w < 4; w++) {
            /* 目标加速度前馈量 = (本拍 Target - 上拍 Target) / 控制周期
             * 【v1 崩溃修复】首拍 s_prev=0 时 dTarget/dt 会算出"天问数字"，
             * 必须用 SPEED_REF_ACCEL_CAP 把它钳到物理可达上限，
             * 否则前馈直接打满 MaxOut → 积分卷死 → 速度环崩。 */
            const float prev_target = s_prev_speed_target[w];
            float ref_accel = (ref_target[w] - prev_target) / SPEED_LOOP_DT_SEC;
            float accel_ff_pwm = 0.0f;
            float applied_pwm;
            const float ref_accel_cap = SPEED_REF_ACCEL_CAP * SPEED_ACCEL_CAP_SCALE;
            if (ref_accel >  ref_accel_cap) ref_accel =  ref_accel_cap;
            if (ref_accel < -ref_accel_cap) ref_accel = -ref_accel_cap;
            /* 对角线 CC 项 (v3):本轮"我"与所属对角线对均值的差,乘以耦合系数注入误差 */
            const float err_offset = cc_gain_eff * (diag_avg[w] - (float)feedbacks[w]);
            /* 对角线归属: w=0 LF / w=3 RB 属主对角线(+1), w=1 RF / w=2 LB 属副对角线(-1).
             * 零和重分配沿目标转向注入: 主对角线 +delta, 副对角线 -delta. 默认 gain=1.0 /
             * 门关时 delta=0 → mag_bias=0, effective_target 与原逻辑字节级一致 (零回归). */
            const float diag_polarity = (w == 0 || w == 3) ? 1.0f : -1.0f;
            const float mag_bias = (ref_target[w] > 0.0f) ? (diag_polarity * diag_delta) :
                                   ((ref_target[w] < 0.0f) ? -(diag_polarity * diag_delta) : 0.0f);
            /* effective_target = 原 Target + 耦合偏移 + 对角线增益偏置, PID 内部 Error = effective_target - Measured */
            const float effective_target = ref_target[w] + err_offset + mag_bias;
            /* 调 PID（pid->Target 会被内部覆写成 effective_target，稍后恢复） */
#if SPEED_LOOP_DOMAIN == SPEED_LOOP_DOMAIN_RAD_S
            PID_Calculate_Incremental_DT(wheels[w], effective_target, (float)feedbacks[w], SPEED_LOOP_DT_SEC);
#else
            PID_Calculate_Incremental(wheels[w], effective_target, (float)feedbacks[w]);
#endif
            /* 动态前馈作为独立输出项，不写回增量式 PID 的 Out 状态。
             * 以 |Target| 是否减小判断刹车，避免负目标起步被误判成刹车。 */
            if (ff_gain_eff != 0.0f) {
                const int braking = fabsf(ref_target[w]) < fabsf(prev_target);
                const float ff_scale = braking ? SPEED_BRAKE_FF_SCALE : 1.0f;
                accel_ff_pwm = ff_gain_eff * ff_scale * ref_accel;
            }
            applied_pwm = wheels[w]->Out + accel_ff_pwm +
                          speed_static_ff_for_target(bias_dir, bias_seg, w, ref_target[w],
                                                     tuning_active, static_ff_hold_gate_allows);
            if (wheels[w]->MaxOut > 0.0f) {
                if (applied_pwm >  wheels[w]->MaxOut) applied_pwm =  wheels[w]->MaxOut;
                if (applied_pwm < -wheels[w]->MaxOut) applied_pwm = -wheels[w]->MaxOut;
            }
            s_speed_applied_pwm[w] = (int16)applied_pwm;
            /* 恢复 Target 字段：让 wifi_display_speed_loop_debug / 后续 autzero 看到的
             * 都是"原始指令值"，不被耦合项污染。Error 字段保留 PID 实际用的耦合后值。 */
            wheels[w]->Target = ref_target[w];
            /* 保存当前 target 给下一拍算 ref_accel 用 */
            s_prev_speed_target[w] = ref_target[w];
        }
    }

#if WHEEL_PID_AUTOZERO_ENABLED
    // 停车归零：每轮独立计"target=0 且反馈 < 死区"的连续拍数，达到阈值就
    // 强制 Out=0，避免增量式 PID 残留的 Ki 推力干扰下一段起步。
    {
        PID_Incremental_t *const wheels[4] = {&VLeft_F, &VRight_F, &VLeft_B, &VRight_B};
        const float feedbacks[4] = {encoder_Left_F_speed, encoder_Right_F_speed,
                                    encoder_Left_B_speed, encoder_Right_B_speed};
        for (int w = 0; w < 4; w++) {
            if (wheels[w]->Target == 0.0f &&
                fabsf(feedbacks[w]) <= WHEEL_PID_AUTOZERO_DEADBAND_PULSE * SPEED_DEADBAND_SCALE) {
                if (s_wheel_autozero_dwell[w] < 0xFFFFu) {
                    s_wheel_autozero_dwell[w]++;
                }
                if (s_wheel_autozero_dwell[w] >= WHEEL_PID_AUTOZERO_DWELL_TICKS) {
                    wheels[w]->Out = 0.0f;
                    s_speed_applied_pwm[w] = 0;
                }
            } else {
                s_wheel_autozero_dwell[w] = 0u;
            }
        }
    }
#endif

    motor_0_pwm(s_speed_applied_pwm[PID_TUNING_WHEEL_LF]);
    motor_1_pwm(s_speed_applied_pwm[PID_TUNING_WHEEL_RF]);
    motor_3_pwm(s_speed_applied_pwm[PID_TUNING_WHEEL_RB]);
    motor_2_pwm(s_speed_applied_pwm[PID_TUNING_WHEEL_LB]);

}

void pid_timer_thread_example(void)
{
  static uint8_t s_pid_timers_started = 0u;

  if (s_pid_timers_started) {
    return;
  }
  wheel_speed_mt_reset();
  pit_interrupt_ms(PIT_CH0, CONTROL_LOOP_PERIOD_MS);
  s_pid_timers_started = 1u;

}

int pid_tuning_mode_is_enabled(void)
{
    return PID_TUNING_EXCLUSIVE_ENABLED ? 1 : 0;
}

void pid_tuning_control_pre_update(void)
{
    if (!PID_TUNING_EXCLUSIVE_ENABLED) {
        return;
    }

    pid_tuning_bootstrap_if_needed();
    move_stop();

    if (PID_TUNING_SELECTED_MODE == PID_TUNING_MODE_CHASSIS_ANGLE) {
        motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_TURN);
        SysAnglePID_flag = 1;
        AngleSetpoint = s_pid_tuning_angle_target_deg;
    } else {
        SysAnglePID_flag = 0;
    }
}

void pid_tuning_control_post_update(void)
{
    PID_Incremental_t *selected_pid;

    if (!PID_TUNING_EXCLUSIVE_ENABLED) {
        return;
    }

    pid_tuning_bootstrap_if_needed();
    selected_pid = pid_tuning_selected_speed_pid();

    switch (PID_TUNING_SELECTED_MODE) {
    case PID_TUNING_MODE_WHEEL_SPEED:
        pid_tuning_speed_step_service();
        if (!s_pid_tuning_speed_step_running && s_pid_tuning_speed_target_pulse == 0.0f) {
            s_pid_tuning_speed_step_direction = pid_tuning_speed_step_resolve_direction();
        }
        pid_tuning_speed_step_apply_direction_to_pid();
        pid_tuning_zero_all_speed_targets();
        /* 调参阶跃幅值换算到当前闭环单位域 (PULSE 域 scale=1.0，RAD_S 域 ×S)。 */
        const float step_target_active = s_pid_tuning_speed_target_pulse * SPEED_STEP_SCALE;
#if PID_TUNING_SPEED_STEP_TARGET_MODE == PID_TUNING_SPEED_STEP_TARGET_ALL
        VLeft_F.Target  = pid_tuning_speed_step_target_sign_for_dir(s_pid_tuning_speed_step_direction, PID_TUNING_WHEEL_LF) * step_target_active;
        VRight_F.Target = pid_tuning_speed_step_target_sign_for_dir(s_pid_tuning_speed_step_direction, PID_TUNING_WHEEL_RF) * step_target_active;
        VLeft_B.Target  = pid_tuning_speed_step_target_sign_for_dir(s_pid_tuning_speed_step_direction, PID_TUNING_WHEEL_LB) * step_target_active;
        VRight_B.Target = pid_tuning_speed_step_target_sign_for_dir(s_pid_tuning_speed_step_direction, PID_TUNING_WHEEL_RB) * step_target_active;
#else
        selected_pid->Target =
            pid_tuning_speed_step_target_sign_for_dir(s_pid_tuning_speed_step_direction, PID_TUNING_SELECTED_WHEEL) *
            step_target_active;
#endif
        s_pid_tuning_last_controller_output = selected_pid->Out;
        break;
    case PID_TUNING_MODE_CHASSIS_ANGLE:
        s_pid_tuning_last_controller_output = SysAnglePID_out;
        break;
    case PID_TUNING_MODE_WHEEL_POSITION:
        pid_tuning_zero_all_speed_targets();
        s_pid_tuning_last_controller_output =
            PID_Calculate_Positional(&s_pid_tuning_position_pid,
                                     s_pid_tuning_position_target_count,
                                     pid_tuning_selected_position_feedback());
        selected_pid->Target =
            pid_tuning_wheel_direction_sign(PID_TUNING_SELECTED_WHEEL) * s_pid_tuning_last_controller_output;
        break;
    case PID_TUNING_MODE_NONE:
    default:
        break;
    }
}

void pid_tuning_apply_step(int direction)
{
    if (!PID_TUNING_EXCLUSIVE_ENABLED || (direction != 1 && direction != -1)) {
        return;
    }

    pid_tuning_bootstrap_if_needed();
    s_pid_tuning_last_step_direction = (int8_t)direction;
    s_pid_tuning_waveform_reset_token++;

    switch (PID_TUNING_SELECTED_MODE) {
    case PID_TUNING_MODE_WHEEL_SPEED:
        s_pid_tuning_speed_step_direction = pid_tuning_speed_step_resolve_direction();
        pid_tuning_speed_step_apply_direction_to_pid();
        s_pid_tuning_speed_target_pulse += PID_TUNING_SPEED_STEP_PULSE;
        break;
    case PID_TUNING_MODE_CHASSIS_ANGLE:
        s_pid_tuning_angle_target_deg =
            pid_tuning_wrap_angle_deg(s_pid_tuning_angle_target_deg + direction * PID_TUNING_ANGLE_STEP_DEG);
        AngleSetpoint = s_pid_tuning_angle_target_deg;
        break;
    case PID_TUNING_MODE_WHEEL_POSITION:
        s_pid_tuning_position_target_count += direction * PID_TUNING_POSITION_STEP_COUNT;
        break;
    case PID_TUNING_MODE_NONE:
    default:
        break;
    }
}

void pid_tuning_apply_step_trigger(void)
{
    if (!PID_TUNING_EXCLUSIVE_ENABLED) {
        return;
    }

    pid_tuning_bootstrap_if_needed();

#if PID_TUNING_SPEED_STEP_TEST_ENABLED
    if (PID_TUNING_SELECTED_MODE == PID_TUNING_MODE_WHEEL_SPEED) {
        if (s_pid_tuning_speed_step_running) {
            pid_tuning_speed_step_stop();
        } else {
            pid_tuning_speed_step_start();
        }
        return;
    }
#endif

    pid_tuning_apply_step(1);
}

void pid_tuning_get_snapshot(PidTuningSnapshot *snapshot)
{
    float target = 0.0f;
    float feedback = 0.0f;
    float error = 0.0f;
    const SpeedPidParams *params;

    if (snapshot == RT_NULL) {
        return;
    }

    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->enabled = PID_TUNING_EXCLUSIVE_ENABLED ? 1u : 0u;
    snapshot->mode = (uint8_t)PID_TUNING_SELECTED_MODE;
    snapshot->wheel = (uint8_t)PID_TUNING_SELECTED_WHEEL;
    snapshot->last_step_direction = s_pid_tuning_last_step_direction;
    snapshot->step_amplitude = pid_tuning_current_step_amplitude();
    snapshot->waveform_reset_token = s_pid_tuning_waveform_reset_token;
    params = speed_pid_get_params(PID_TUNING_SELECTED_WHEEL);
    snapshot->kp = params->kp;
    snapshot->ki = params->ki;
    snapshot->kd = params->kd;
    snapshot->max_out = params->max_out;
    snapshot->speed_step_running = s_pid_tuning_speed_step_running;
    snapshot->speed_step_target_mode = (uint8_t)PID_TUNING_SPEED_STEP_TARGET_MODE;
    snapshot->speed_step_remaining_ms =
        s_pid_tuning_speed_step_ticks_left * PID_TUNING_SPEED_STEP_CONTROL_TICK_MS;

    if (!PID_TUNING_EXCLUSIVE_ENABLED) {
        return;
    }

    pid_tuning_bootstrap_if_needed();

    switch (PID_TUNING_SELECTED_MODE) {
    case PID_TUNING_MODE_WHEEL_SPEED:
        target = pid_tuning_get_wheel_target(PID_TUNING_SELECTED_WHEEL);
        feedback = pid_tuning_get_wheel_feedback(PID_TUNING_SELECTED_WHEEL);
        error = target - feedback;
        break;
    case PID_TUNING_MODE_CHASSIS_ANGLE:
        target = s_pid_tuning_angle_target_deg;
        feedback = pid_tuning_wrap_angle_deg(current_angle);
        error = pid_tuning_wrap_angle_error(target - feedback);
        break;
    case PID_TUNING_MODE_WHEEL_POSITION:
        target = s_pid_tuning_position_target_count;
        feedback = pid_tuning_selected_position_feedback();
        error = target - feedback;
        break;
    case PID_TUNING_MODE_NONE:
    default:
        break;
    }

    snapshot->target = target;
    snapshot->feedback = feedback;
    snapshot->error = error;
    snapshot->controller_output = s_pid_tuning_last_controller_output;
}

float pid_tuning_get_wheel_target(PidTuningWheel wheel)
{
    return speed_pid_handle_by_wheel(wheel)->Target;
}

float pid_tuning_get_wheel_feedback(PidTuningWheel wheel)
{
    return pid_tuning_get_encoder_feedback_raw(wheel);
}

float pid_tuning_get_wheel_error(PidTuningWheel wheel)
{
    return pid_tuning_get_wheel_target(wheel) - pid_tuning_get_wheel_feedback(wheel);
}

float pid_tuning_get_wheel_output(PidTuningWheel wheel)
{
    return speed_pid_handle_by_wheel(wheel)->Out;
}

int16 speed_control_get_applied_pwm(PidTuningWheel wheel)
{
    uint8_t index = (uint8_t)wheel;

    if (index >= 4u) {
        index = (uint8_t)PID_TUNING_WHEEL_RB;
    }
    return s_speed_applied_pwm[index];
}

float pid_tuning_get_common_speed_target(void)
{
    return s_pid_tuning_speed_target_pulse * SPEED_STEP_SCALE;
}

int pid_tuning_speed_step_direction(void)
{
    return s_pid_tuning_speed_step_direction;
}

const char *pid_tuning_speed_step_direction_name(void)
{
    switch (s_pid_tuning_speed_step_direction) {
    case SPEED_PID_DIR_FORWARD:
        return "FWD";
    case SPEED_PID_DIR_BACKWARD:
        return "BACK";
    case SPEED_PID_DIR_LEFT:
        return "LEFT";
    case SPEED_PID_DIR_RIGHT:
        return "RIGHT";
    default:
        return "UNKNOWN";
    }
}

uint8_t pid_tuning_speed_step_is_running(void)
{
    return s_pid_tuning_speed_step_running;
}

uint32_t pid_tuning_speed_step_remaining_ms(void)
{
    return s_pid_tuning_speed_step_ticks_left * PID_TUNING_SPEED_STEP_CONTROL_TICK_MS;
}

const char *pid_tuning_mode_name(void)
{
    switch (PID_TUNING_SELECTED_MODE) {
    case PID_TUNING_MODE_WHEEL_SPEED:
        return "WHEEL_SPEED";
    case PID_TUNING_MODE_CHASSIS_ANGLE:
        return "CHASSIS_ANGLE";
    case PID_TUNING_MODE_WHEEL_POSITION:
        return "WHEEL_POSITION";
    case PID_TUNING_MODE_NONE:
    default:
        return "NORMAL";
    }
}

const char *pid_tuning_wheel_name(void)
{
    switch (PID_TUNING_SELECTED_WHEEL) {
    case PID_TUNING_WHEEL_LF:
        return "LF";
    case PID_TUNING_WHEEL_RF:
        return "RF";
    case PID_TUNING_WHEEL_LB:
        return "LB";
    case PID_TUNING_WHEEL_RB:
    default:
        return "RB";
    }
}

const char *pid_tuning_last_step_name(void)
{
    if (PID_TUNING_SELECTED_MODE == PID_TUNING_MODE_WHEEL_SPEED &&
        s_pid_tuning_last_step_direction > 0) {
        return pid_tuning_speed_step_direction_name();
    }
    if (s_pid_tuning_last_step_direction > 0) {
        return "POS";
    }
    if (s_pid_tuning_last_step_direction < 0) {
        return "NEG";
    }
    return "NONE";
}

MSH_CMD_EXPORT(pid_timer_thread_example, pid_timer thread example);

/* ==================================================================
 * 速度环 WiFi 屏幕调试显示
 *
 * 布局（IPS_LINE0 ~ IPS_LINE13，共 14 行，均在用户允许的前 20 行内）:
 *   LINE0  : 标题
 *   LINE1-3: 左前轮 LF （黄色） - 目标/编码器 | 误差/输出/PWM | Kp/Ki/Kd
 *   LINE4-6: 右前轮 RF （绿色） - 同上
 *   LINE7-9: 左后轮 LB （青色） - 同上
 *   LINE10-12: 右后轮 RB （洋红） - 同上
 *   LINE13 : 编码器累计脉冲 POS (白色)
 *   LINE14 : Classic 错误诊断独占，本调试页不得写入
 *
 * 说明:
 *   - t   : VLeft_F.Target       pulse/2ms (converted from RPM)
 *   - e   : encoder_Left_F_speed pulse/2ms (current feedback)
 *   - err : VLeft_F.Error        pulse/2ms (target - measured)
 *   - out : VLeft_F.Out          浮点        (PID 运算累加输出, 已经 MaxOut 限幅)
 *   - pwm : s_speed_applied_pwm              (PID + 动态前馈 + 静摩擦前馈后的实际 PWM)
 *   - Kp/Ki/Kd : PID 三参数
 *
 * 注意:
 *   1. ipsPhone_show 内部的 mini_vsnprintf 不支持 %ld / %-5d 等格式修饰符，
 *      所有整数均强转为 int 再用 %d 输出。
 *   2. 本函数不在任何主循环/线程中被自动调用，
 *      用户需在按键2 响应逻辑中显式调用才会显示，
 *      不调用时原有屏幕内容不受任何影响。
 * ================================================================== */
void wifi_display_speed_loop_debug(void)
{
    /* 标题 */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0,  WHITE,
                  "== SPEED LOOP DEBUG ==");

    /* ---------- 左前轮 LF ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE1,  YELLOW,
                  "LF t:%.2f e:%.2f",
                  VLeft_F.Target, encoder_Left_F_speed);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE2,  YELLOW,
                  "   err:%.2f out:%d pwm:%d",
                  VLeft_F.Error, (int)VLeft_F.Out,
                  (int)speed_control_get_applied_pwm(PID_TUNING_WHEEL_LF));
    ipsPhone_show(IPS_X_LEFT, IPS_LINE3,  YELLOW,
                  "   Kp:%.2f Ki:%.2f Kd:%.2f",
                  VLeft_F.Kp, VLeft_F.Ki, VLeft_F.Kd);

    /* ---------- 右前轮 RF ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE4,  GREEN,
                  "RF t:%.2f e:%.2f",
                  VRight_F.Target, encoder_Right_F_speed);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE5,  GREEN,
                  "   err:%.2f out:%d pwm:%d",
                  VRight_F.Error, (int)VRight_F.Out,
                  (int)speed_control_get_applied_pwm(PID_TUNING_WHEEL_RF));
    ipsPhone_show(IPS_X_LEFT, IPS_LINE6,  GREEN,
                  "   Kp:%.2f Ki:%.2f Kd:%.2f",
                  VRight_F.Kp, VRight_F.Ki, VRight_F.Kd);

    /* ---------- 左后轮 LB ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE7,  CYAN,
                  "LB t:%.2f e:%.2f",
                  VLeft_B.Target, encoder_Left_B_speed);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE8,  CYAN,
                  "   err:%.2f out:%d pwm:%d",
                  VLeft_B.Error, (int)VLeft_B.Out,
                  (int)speed_control_get_applied_pwm(PID_TUNING_WHEEL_LB));
    ipsPhone_show(IPS_X_LEFT, IPS_LINE9,  CYAN,
                  "   Kp:%.2f Ki:%.2f Kd:%.2f",
                  VLeft_B.Kp, VLeft_B.Ki, VLeft_B.Kd);

    /* ---------- 右后轮 RB ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE10, MAGENTA,
                  "RB t:%.2f e:%.2f",
                  VRight_B.Target, encoder_Right_B_speed);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE11, MAGENTA,
                  "   err:%.2f out:%d pwm:%d",
                  VRight_B.Error, (int)VRight_B.Out,
                  (int)speed_control_get_applied_pwm(PID_TUNING_WHEEL_RB));
    ipsPhone_show(IPS_X_LEFT, IPS_LINE12, MAGENTA,
                  "   Kp:%.2f Ki:%.2f Kd:%.2f",
                  VRight_B.Kp, VRight_B.Ki, VRight_B.Kd);

    /* ---------- 辅助信息：累计脉冲 ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE13, WHITE,
                  "POS %d %d %d %d",
                  (int)encoder_data1_position, (int)encoder_data2_position,
                  (int)encoder_data3_position, (int)encoder_data4_position);
}
