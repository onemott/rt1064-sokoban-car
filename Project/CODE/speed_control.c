#include "My_all_headfile.h" 
ALIGN(RT_ALIGN_SIZE)

// Speed PID variables (Incremental)
/* 四个轮子的增量式速度PID结构体，全部初始化为0 */
PID_Incremental_t VLeft_F = {0};   /* 左前轮速度PID */
PID_Incremental_t VLeft_B = {0};   /* 左后轮速度PID */
PID_Incremental_t VRight_F = {0};  /* 右前轮速度PID */
PID_Incremental_t VRight_B = {0};  /* 右后轮速度PID */

/* 默认速度PID参数（全局变量，供调试或备用） */
float speed_P = 30.39f;     /* 比例系数 */
float speed_I = 5.503f;     /* 积分系数 */
float speed_D = 0.0f;       /* 微分系数 */
float speed_max_out = 8000.0f; /* 最大输出限幅，单位：脉冲/5ms */

/* 四轮统一参数表，顺序：LF、RF、LB、RB，后续可通过调参工具动态修改 */
SpeedPidParams g_speed_pid_params[4] = {
    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 左前轮 */
    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 右前轮 */
    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 左后轮 */
    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 右后轮 */
};

/* ==================================================================
 * 速度环增强：目标加速度前馈 + 对角线对交叉耦合同步 + 底盘速度层垂直锁定 (2026-06-02)
 *
 * v1 教训：起步瞬间 s_prev=0 → dTarget/dt 算出天问数字 → 前馈直接打满 MaxOut
 *         → 积分卷死 → 速度环崩溃。修法：ref_accel 加物理上限 + 默认 Kff 大幅砍低。
 * v2 教训：update_motion_ramp 有 2.5x 刹车 boost,刹车方向 FF 帮倒忙。
 *         修法：刹车方向 FF 按 SPEED_BRAKE_FF_SCALE 缩放(默认 0.3)。
 * v3 教训：v0 的"全 4 轮 avg" CC 破坏横向运动"交替符号"模式,
 *         → 横向平移时 4 轮被拉向公共偏置 → vx 偏置 = 公共偏置·R → 前进/后退多走
 *         修法：CC 改用"对角线对 avg"——LF+RB 一对,RF+LB 一对,两对之间不互相拉
 *         → 横向模式保留,前向偏置天然为 0
 * v4 教训：v3 修掉了 4 主动轮的"公共偏置",但麦轮侧滑、底盘机械不对称等
 *         物理效应仍让横向平移 40cm 时产生 1-2cm 前/后方向漂移
 *         (1-2cm 对 20cm 箱子 = 5-10% 误差,会推偏)
 *         修法：5ms 内环反解 4 主动轮编码器 → 底盘速度,等价于 s_encoder_vx_body_cmps
 *         当 last_body_vx ≈ 0 (单轴横向移动) 但实际 vx ≠ 0 时,加反向修正到 last_body_vx
 *
 * 方案1：PWM_out += g_speed_ff_gain * dTarget/dt
 *        —— 把目标值变化率作为前馈,让所有轮子在加速段拿到"等量基础推力"
 * 方案3 (v3)：PID_err += g_speed_cc_gain * (diag_pair_avg - this_feedback)
 *        —— 本轮所属对角线对内的"互差"作为误差补偿,保留横向运动"交替符号"模式
 * 方案4 (v4, 底盘速度层)：last_body_v{x,y} += -K * v{x,y}_chassis_cmps * 0.01
 *        —— 1-cycle 延迟控制,反解 4 主动轮编码器得到真实底盘速度
 *        —— 单轴移动时锁住另一方向
 *
 * 调参指南（Kff 必须先验证物理可达性再加大,别照搬 PID 参数的量级）：
 *   g_speed_ff_gain : 0 → 1(默认,已现场验证)→ 2(若仍欠推)
 *   g_speed_cc_gain : 0 → 0.10(默认)→ 0.15(v3 对角线 CC 作用更集中,
 *                                  必要时可上探到 0.20,>0.25 易抖)
 * 紧急逃生：把任一全局改成 0 重编即可单独关掉那项,不用动结构。
 * 调参模式 (PID_TUNING_EXCLUSIVE_ENABLED) 下所有增强自动绕开,避免干扰单轮辨识。
 * ================================================================== */
#define SPEED_FF_ENABLED        (1)         /* 方案1 总开关：1=启用，0=禁用 */
#define SPEED_CC_ENABLED        (1)         /* 方案3 总开关：1=启用，0=禁用 */
#define SPEED_LOOP_DT_SEC       (0.005f)    /* 5ms 控制周期(PIT_CH0) */
#define SPEED_REF_ACCEL_CAP     (50.0f)     /* ref_accel 物理上限(脉冲/cycle²)
                                              *   麦轮 + 5:1 齿比典型值:
                                              *   max_speed ~ 600 脉冲/5ms,
                                              *   0→max 约 30 拍, ≈ 20 脉冲/cycle²
                                              *   这里留 2.5x 余量 = 50。
                                              *   ramp 起步首拍 dTarget/dt 通常远大于
                                              *   物理可达,这个 cap 是关键安全网。 */
#define SPEED_BRAKE_FF_SCALE    (0.0f)      /* 刹车方向 FF 缩放系数 (0.0~1.0)
                                              *   0.0 = 刹车时彻底关 FF,只让 PID 干
                                              *   0.3 = 刹车时用 30% FF 帮忙 (默认)
                                              *   1.0 = 加速/刹车用同 Kff
                                              *
                                              * 【v2 崩溃教训】update_motion_ramp 有
                                              *   2.5x 刹车 boost,ref_target 砸得比
                                              *   加速猛,FF 在刹车方向帮倒忙,Out 在
                                              *   ±MaxOut 之间反复跳 → 死循环震荡。
                                              *   默认 0.3 留点 FF 帮忙,如果还抖:
                                              *   先 0.0,再 0(全关 SPEED_FF_ENABLED)。 */

float g_speed_ff_gain = 1.0f;        /* 前馈增益 PWM/(脉冲/cycle²), 现场验证 1.0 稳 */
float g_speed_cc_gain = 0.10f;       /* 交叉耦合, 起步 0.10, >0.20 易抖 */
static float s_prev_speed_target[4] = {0.0f, 0.0f, 0.0f, 0.0f};  /* 上一拍 4 轮 Target, 顺序 LF/RF/LB/RB */

/* ==================================================================
 * 底盘速度层垂直方向锁定 (v4, 2026-06-02)
 *
 * 解决: v3 对角线 CC 修掉了 4 主动轮"公共偏置",但麦轮侧滑、底盘机械不对称
 *       等物理效应仍会让横向平移 40cm 时产生 1-2cm 的前/后方向漂移
 *       (用户通过从动轮测出,1-2cm 对 20cm 箱子 = 5-10% 误差,会推偏)
 *
 * 思路: 5ms 内环反解 4 主动轮编码器 → 等价于 s_encoder_vx/vy_body_cmps
 *       当 last_body_vx ≈ 0 (单轴横向移动) 但实际 vx ≠ 0 时,加反向修正
 *       → 修掉横向移动时残留的前向漂移
 *
 * 公式来源: motion_model.c::update_position (line 2237-2246)
 *   v_fwd = (speed_fl + speed_fr + speed_rl + speed_rr) / 4
 *   v_left = (-speed_fl + speed_fr + speed_rl - speed_rr) / 4
 *   v_fwd = -v_fwd * FORWARD_CORRECTION   (m/s)
 *   v_left = -v_left * LATERAL_CORRECTION (m/s)
 *   vx_cmps = v_fwd * 100
 *
 * 不直接用 s_encoder_vx_body_cmps 全局(因为 update_position 没人调,那个全局是 0)
 * 也不动 update_position 避免触发 pose_observer/KF/current_position 联动(省赛前 3 天别动)
 * 公式完全等价,只在本函数内本地算
 *
 * 调参: SPEED_PERP_LOCK_GAIN 0 → 0.3 → 0.5(默认)→ 0.7,>1.0 易震荡
 * 紧急逃生: SPEED_PERP_LOCK_ENABLED 0
 * ================================================================== */
#define SPEED_PERP_LOCK_ENABLED         (1)        /* 总开关: 1=启用, 0=禁用 (默认关, 现场验证稳了再开) */
#define SPEED_PERP_LOCK_GAIN            (0.5f)     /* 反馈增益, 无量纲 0~1, 起步 0.5 */
#define SPEED_PERP_LOCK_DEADBAND_CMPS   (0.5f)     /* 死区 cm/s, 滤编码器噪声, <0.5 cm/s 不修 */
#define SPEED_PERP_LOCK_CMD_THRESHOLD_MS (0.01f)   /* |last_body_v*| < 此值视为"没指令轴向", 单位 m/s */

int encoder_Left_F_speed  = 0;
int encoder_Right_F_speed = 0;
int encoder_Left_B_speed  = 0;
int encoder_Right_B_speed = 0;
int encoder_Follower1_speed = 0;  // 右从动轮 朝前 (B18/B19)
int encoder_Follower2_speed = 0;  // 左从动轮 朝侧 (C9/C10)

int stop_encoder_data_gain = 10;
int32 encoder_data1_position = 0;
int32 encoder_data2_position = 0;
int32 encoder_data3_position = 0;
int32 encoder_data4_position = 0;
int32 encoder_data5_position = 0;  // 右从动轮 朝前
int32 encoder_data6_position = 0;  // 左从动轮 朝侧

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

const SpeedPidParams *speed_pid_get_params(PidTuningWheel wheel)
{
    uint8_t index = (uint8_t)wheel;

    if (index >= 4u) {
        index = (uint8_t)PID_TUNING_WHEEL_RB;
    }
    return &g_speed_pid_params[index];
}

static void speed_pid_apply_single(PidTuningWheel wheel)
{
    const SpeedPidParams *params = speed_pid_get_params(wheel);
    PID_Incremental_Init(speed_pid_handle_by_wheel(wheel),
                         params->kp,
                         params->ki,
                         params->kd,
                         params->max_out);
}

static void speed_pid_apply_all_configs(void)
{
    speed_pid_apply_single(PID_TUNING_WHEEL_LF);
    speed_pid_apply_single(PID_TUNING_WHEEL_RF);
    speed_pid_apply_single(PID_TUNING_WHEEL_LB);
    speed_pid_apply_single(PID_TUNING_WHEEL_RB);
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

static int pid_tuning_selected_speed_feedback(void)
{
    switch (PID_TUNING_SELECTED_WHEEL) {
    case PID_TUNING_WHEEL_LF:
        return encoder_Left_F_speed;
    case PID_TUNING_WHEEL_RF:
        return encoder_Right_F_speed;
    case PID_TUNING_WHEEL_LB:
        return encoder_Left_B_speed;
    case PID_TUNING_WHEEL_RB:
    default:
        return encoder_Right_B_speed;
    }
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

static float pid_tuning_selected_direction_sign(void)
{
    switch (PID_TUNING_SELECTED_WHEEL) {
    case PID_TUNING_WHEEL_RF:
    case PID_TUNING_WHEEL_RB:
        return -1.0f;
    case PID_TUNING_WHEEL_LF:
    case PID_TUNING_WHEEL_LB:
    default:
        return 1.0f;
    }
}

static float pid_tuning_selected_position_feedback(void)
{
    return pid_tuning_selected_direction_sign() *
           (float)(*pid_tuning_selected_position_feedback_ptr());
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

static void pid_tuning_bootstrap_if_needed(void)
{
    if (!PID_TUNING_EXCLUSIVE_ENABLED || s_pid_tuning_bootstrapped) {
        return;
    }

    pid_tuning_reset_speed_loops();
    pid_tuning_zero_all_speed_targets();
    s_pid_tuning_last_controller_output = 0.0f;
    s_pid_tuning_last_step_direction = 0;
    s_pid_tuning_waveform_reset_token++;

    switch (PID_TUNING_SELECTED_MODE) {
    case PID_TUNING_MODE_WHEEL_SPEED:
        s_pid_tuning_speed_target_pulse = 0.0f;
        break;
    case PID_TUNING_MODE_CHASSIS_ANGLE:
        s_pid_tuning_angle_target_deg = pid_tuning_wrap_angle_deg(current_angle);
        AngleSetpoint = s_pid_tuning_angle_target_deg;
        SysAnglePID_flag = 1;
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
    speed_pid_apply_all_configs();
}

void encoder_init(void) {
  encoder_dir_init(ENCODER_1, ENCODER_1_LSB, ENCODER_1_DIR);
  encoder_dir_init(ENCODER_2, ENCODER_2_LSB, ENCODER_2_DIR);
  encoder_dir_init(ENCODER_3, ENCODER_3_LSB, ENCODER_3_DIR);
  encoder_dir_init(ENCODER_4, ENCODER_4_LSB, ENCODER_4_DIR);
  
  // Follower wheels encoders: ENCODER_5(右从动轮 朝前 B18/B19), ENCODER_6(左从动轮 朝侧 C9/C10)
  encoder_dir_init(ENCODER_5, ENCODER_5_LSB, ENCODER_5_DIR);
  encoder_dir_init(ENCODER_6, ENCODER_6_LSB, ENCODER_6_DIR);
}
extern volatile int temp_angle,temp_speed;
// regular_to_pulse
// 麦轮运动学输出的 4 轮角速度 (rad/s) 喂给 PID 的 Target（脉冲/5ms）。
// 符号约定：底盘坐标系 fwd=+x、left=+y；运动学输出的 w_fl/w_fr/w_rl/w_rr 已经
// 包含"右半侧反向"的硬件接线补偿（见 apply_mecanum_kinematics 的负号）。
// 但编码器读数侧：EN_2/4（左前/左后）朝前为正，EN_1/3（右前/右后）朝前为负。
// 这里右半轮 Target 再取一次负号，作用是把 PID 的"目标方向"与编码器的"测量方向"对齐，
// 即 v_fwd>0 时，VLeft_F.Target>0 且编码器读数<0（两者同号 → error 收敛到 0）。
void speed_set(void) {
  VLeft_F.Target  =  regular_to_pulse((mecanum_wheel_speed_rpm[0])); // 左前轮 PID 目标 =  +w_fl  (脉冲/5ms)
  VRight_F.Target = -regular_to_pulse((mecanum_wheel_speed_rpm[1])); // 右前轮 PID 目标 =  -w_fr  (脉冲/5ms)
  VLeft_B.Target  =  regular_to_pulse((mecanum_wheel_speed_rpm[2])); // 左后轮 PID 目标 =  +w_rl  (脉冲/5ms)
  VRight_B.Target = -regular_to_pulse((mecanum_wheel_speed_rpm[3])); // 右后轮 PID 目标 =  -w_rr  (脉冲/5ms)
}

// --- Wheel PID auto-zero (停车归零) ---
// 增量式 PID 没有"停车归零"路径：Out 会按 Kp*Δe + Ki*e 累加，停稳后靠
// 编码器反馈慢慢收敛，但 Ki 的小残量 + 编码器零点漂移会让 Out 卡在一个
// 非零值；下一段起步时会"先按残留推力动一下"再跟上新 Target。
// 兜底：target 持续为 0 且反馈 |feedback| <= 死区（脉冲/5ms）累计 N 拍后，
// 强制把 Out 清零。N 选 30 拍 = 150ms，足以盖过 ramp 收完 (≈100ms) +
// 编码器衰减 (≈50ms) 的物理过渡。
// 关闭方式：把 WHEEL_PID_AUTOZERO_ENABLED 置 0 即可，不影响其他逻辑。
#define WHEEL_PID_AUTOZERO_ENABLED       (0)      // 总开关：1=启用，0=禁用
#define WHEEL_PID_AUTOZERO_DWELL_TICKS   (30u)    // 5ms × 30 = 150ms 静止判定窗
#define WHEEL_PID_AUTOZERO_DEADBAND_PULSE (2.0f)   // 2 脉冲/5ms ≈ 0.077 m/s 轮缘速度
static uint16_t s_wheel_autozero_dwell[4] = {0u, 0u, 0u, 0u}; // 4 轮独立计数，顺序 LF/RF/LB/RB

void PID_thread_entry_1(void *arg) {
    encoder_Left_F_speed  = -encoder_get_count(ENCODER_2);
    encoder_Right_F_speed = -encoder_get_count(ENCODER_1);
    encoder_Left_B_speed  = -encoder_get_count(ENCODER_4);
    encoder_Right_B_speed = -encoder_get_count(ENCODER_3);
    encoder_Follower1_speed = -encoder_get_count(ENCODER_5);  // 右从动轮 朝前 (B18/B19) 取反使推车向前为正
    encoder_Follower2_speed =  encoder_get_count(ENCODER_6);  // 左从动轮 朝侧 (C9/C10)

	if(func_abs(encoder_Follower1_speed)<=1)
	{
		encoder_Follower1_speed = 0;
	}
	if(func_abs(encoder_Follower2_speed)<=1)
	{
		encoder_Follower2_speed = 0;
	}
    encoder_data1_position += encoder_Left_F_speed;
    encoder_data2_position += encoder_Right_F_speed;
    encoder_data3_position += encoder_Left_B_speed;
    encoder_data4_position += encoder_Right_B_speed;
    encoder_data5_position += encoder_Follower1_speed;  // 右从动轮 朝前
    encoder_data6_position += encoder_Follower2_speed;  // 左从动轮 朝侧

    encoder_clear_count(ENCODER_1);
    encoder_clear_count(ENCODER_2);
    encoder_clear_count(ENCODER_3);
    encoder_clear_count(ENCODER_4);
    encoder_clear_count(ENCODER_5);
    encoder_clear_count(ENCODER_6);

    pid_tuning_control_pre_update();
	
    // 5ms 轮速内环：
    // 1. 对上层的平移/角速度命令做加速度斜坡；
    // 2. 将底盘速度目标换算成四轮 RPM；
    // 3. 由四个增量式 PID 跟踪轮速。
    update_motion_ramp();

    /* 调参模式标志 (v4 + v3 都要用,提上来共用) */
    const int tuning_active = pid_tuning_mode_is_enabled();

    /* v4: 底盘速度层垂直方向锁定 (5ms 内环)
     * 1-cycle 延迟控制: 本循环开头读的 encoder 是上拍 PWM 指令的实际响应,
     *                  → 反解出来的 vx/vy_chassis 是上一拍的真实车体速度
     *                  → 用它修正本拍 last_body_vx/vy → 下拍 wheel commands
     * 触发条件: |last_body_v*| < 指令阈值(说明没在指令这个轴向) 且 |v*_chassis_cmps| > 死区
     * 修正方向: 反向 → 把漂移推回 0
     *
     * 注意: 公式与 motion_model.c::update_position (line 2237-2246) 完全等价,
     *       本地算避免依赖那个"无人调用"的全局 s_encoder_vx_body_cmps */
    if (SPEED_PERP_LOCK_ENABLED && !tuning_active) {
        /* 反解 4 主动轮编码器 → 底盘速度 (cm/s, body frame) */
        float vx_chassis_cmps = ((float)encoder_Left_F_speed + (float)encoder_Right_F_speed +
                                 (float)encoder_Left_B_speed  + (float)encoder_Right_B_speed) * 0.25f;
        vx_chassis_cmps = -vx_chassis_cmps * FORWARD_CORRECTION * 100.0f;
        float vy_chassis_cmps = (-(float)encoder_Left_F_speed + (float)encoder_Right_F_speed +
                                 (float)encoder_Left_B_speed  - (float)encoder_Right_B_speed) * 0.25f;
        vy_chassis_cmps = -vy_chassis_cmps * LATERAL_CORRECTION * 100.0f;

        /* 横向移动 (last_body_vx ≈ 0): 修残余前向漂移
         * 【v4.1 符号修正】用户实测震荡不收敛 → 编码器接线方向跟运动学预期反了
         * 公式仍按 update_position 等价,但修正项符号要翻过来 */
        if (fabsf(last_body_vx) < SPEED_PERP_LOCK_CMD_THRESHOLD_MS &&
            fabsf(vx_chassis_cmps) > SPEED_PERP_LOCK_DEADBAND_CMPS) {
            last_body_vx += SPEED_PERP_LOCK_GAIN * vx_chassis_cmps * 0.01f;  /* cm/s → m/s */
        }
        /* 纵向移动 (last_body_vy ≈ 0): 修残余横向漂移 (符号同 vx) */
        if (fabsf(last_body_vy) < SPEED_PERP_LOCK_CMD_THRESHOLD_MS &&
            fabsf(vy_chassis_cmps) > SPEED_PERP_LOCK_DEADBAND_CMPS) {
            last_body_vy += SPEED_PERP_LOCK_GAIN * vy_chassis_cmps * 0.01f;
        }
    }

    // Update target speeds based on current body velocity and angle PID
    mecanum_update_closed_loop();

    pid_tuning_control_post_update();

    // Speed Loop (Incremental) + Feedforward + Cross-coupling
    // 顺序：保存原始 Target → 算 diag_pair_avg / ref_accel → 注入 err_offset 调 PID
    //      → 叠加前馈 + 限幅 → 恢复 Target 字段(保留原始指令值给 debug 显示)
    {
        PID_Incremental_t *const wheels[4] = {&VLeft_F, &VRight_F, &VLeft_B, &VRight_B};
        const int   feedbacks[4] = {encoder_Left_F_speed, encoder_Right_F_speed,
                                    encoder_Left_B_speed,  encoder_Right_B_speed};
        const float ref_target[4] = {VLeft_F.Target, VRight_F.Target,
                                     VLeft_B.Target,  VRight_B.Target};
        /* tuning_active 已在外层声明(v4 + v3 共用),见 update_motion_ramp() 之后 */
        const float cc_gain_eff   = (SPEED_CC_ENABLED && !tuning_active) ? g_speed_cc_gain : 0.0f;
        const float ff_gain_eff   = (SPEED_FF_ENABLED && !tuning_active) ? g_speed_ff_gain : 0.0f;

        /* 1. 对角线对均值 —— "同步锚"  (v3 修复,修掉横向平移时 vx 偏置)
         *    麦轮运动学 (v_x, v_y, omega) → 4 轮:
         *      LF = ( vx - vy - L*omega) / R      RB = ( vx - vy + L*omega) / R   ← 对角线 1 (LF+RB)
         *      RF = ( vx + vy + L*omega) / R      LB = ( vx + vy - L*omega) / R   ← 对角线 2 (RF+LB)
         *    横向运动 (vy) 时,LF+RB 同号,RF+LB 反号——两对"反向",必须独立同步,
         *    拉到一起会破坏交替符号模式 → 4 轮均拉向公共偏置 → vx = 公共偏置·R ≠ 0
         *    对角线对内同步、两对之间不互相拉 → LF=RB / RF=LB 各自稳定 → vx 偏置天然为 0 */
        const float diag1_avg = 0.5f * ((float)feedbacks[0] + (float)feedbacks[3]);  /* LF + RB */
        const float diag2_avg = 0.5f * ((float)feedbacks[1] + (float)feedbacks[2]);  /* RF + LB */
        /* 每轮查它所属的对角线对:
         *   w=0 LF → diag1   w=1 RF → diag2
         *   w=2 LB → diag2   w=3 RB → diag1 */
        const float diag_avg[4] = {diag1_avg, diag2_avg, diag2_avg, diag1_avg};

        /* 2. 逐轮：算 effective_target → 调 PID → 加前馈 → 限幅 → 恢复 Target 字段 */
        for (int w = 0; w < 4; w++) {
            /* 目标加速度前馈量 = (本拍 Target - 上拍 Target) / 控制周期
             * 【v1 崩溃修复】首拍 s_prev=0 时 dTarget/dt 会算出"天问数字"，
             * 必须用 SPEED_REF_ACCEL_CAP 把它钳到物理可达上限，
             * 否则前馈直接打满 MaxOut → 积分卷死 → 速度环崩。 */
            float ref_accel = (ref_target[w] - s_prev_speed_target[w]) / SPEED_LOOP_DT_SEC;
            if (ref_accel >  SPEED_REF_ACCEL_CAP) ref_accel =  SPEED_REF_ACCEL_CAP;
            if (ref_accel < -SPEED_REF_ACCEL_CAP) ref_accel = -SPEED_REF_ACCEL_CAP;
            /* 对角线 CC 项 (v3):本轮"我"与所属对角线对均值的差,乘以耦合系数注入误差 */
            const float err_offset = cc_gain_eff * (diag_avg[w] - (float)feedbacks[w]);
            /* effective_target = 原 Target + 耦合偏移，PID 内部 Error = effective_target - Measured */
            const float effective_target = ref_target[w] + err_offset;
            /* 调 PID（pid->Target 会被内部覆写成 effective_target，稍后恢复） */
            PID_Calculate_Incremental(wheels[w], effective_target, (float)feedbacks[w]);
            /* 前馈叠加（开环通路，不参与反馈稳定）
             * 【v2 崩溃修复】刹车方向 (ref_accel < 0) 用 BRAKE_FF_SCALE 缩放,
             * 默认 0 = 刹车方向彻底关 FF,避免 Out 在 ±MaxOut 之间反复跳。
             * 加速方向正常用 ff_gain_eff。 */
            if (ff_gain_eff != 0.0f) {
                const float ff_gain_signed = (ref_accel >= 0.0f) ? ff_gain_eff
                                                                 : ff_gain_eff * SPEED_BRAKE_FF_SCALE;
                wheels[w]->Out += ff_gain_signed * ref_accel;
                /* 总输出限幅：避免前馈把 Out 推过 MaxOut */
                if (wheels[w]->Out >  wheels[w]->MaxOut) wheels[w]->Out =  wheels[w]->MaxOut;
                if (wheels[w]->Out < -wheels[w]->MaxOut) wheels[w]->Out = -wheels[w]->MaxOut;
            }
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
        const int feedbacks[4] = {encoder_Left_F_speed, encoder_Right_F_speed,
                                  encoder_Left_B_speed, encoder_Right_B_speed};
        for (int w = 0; w < 4; w++) {
            if (wheels[w]->Target == 0.0f &&
                func_abs(feedbacks[w]) <= WHEEL_PID_AUTOZERO_DEADBAND_PULSE) {
                if (s_wheel_autozero_dwell[w] < 0xFFFFu) {
                    s_wheel_autozero_dwell[w]++;
                }
                if (s_wheel_autozero_dwell[w] >= WHEEL_PID_AUTOZERO_DWELL_TICKS) {
                    wheels[w]->Out = 0.0f;
                }
            } else {
                s_wheel_autozero_dwell[w] = 0u;
            }
        }
    }
#endif

    motor_0_pwm((int16)VLeft_F.Out);
    motor_1_pwm((int16)VRight_F.Out);
    motor_2_pwm((int16)VLeft_B.Out);
    motor_3_pwm((int16)VRight_B.Out);
}

void pid_timer_thread_example(void)
{
  pit_interrupt_ms(PIT_CH0, 5);
  pit_interrupt_ms(PIT_CH2, 20);
  //pit_interrupt_ms(PIT_CH3, 50);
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
        pid_tuning_zero_all_speed_targets();
        selected_pid->Target = pid_tuning_selected_direction_sign() * s_pid_tuning_speed_target_pulse;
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
            pid_tuning_selected_direction_sign() * s_pid_tuning_last_controller_output;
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
        s_pid_tuning_speed_target_pulse += direction * PID_TUNING_SPEED_STEP_PULSE;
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

    if (!PID_TUNING_EXCLUSIVE_ENABLED) {
        return;
    }

    pid_tuning_bootstrap_if_needed();

    switch (PID_TUNING_SELECTED_MODE) {
    case PID_TUNING_MODE_WHEEL_SPEED:
        target = s_pid_tuning_speed_target_pulse;
        feedback = pid_tuning_selected_direction_sign() * (float)pid_tuning_selected_speed_feedback();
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
 * 布局（IPS_LINE0 ~ IPS_LINE14，共 15 行，均在用户允许的前 20 行内）:
 *   LINE0  : 标题
 *   LINE1-3: 左前轮 LF （黄色） - 目标/编码器 | 误差/输出/PWM | Kp/Ki/Kd
 *   LINE4-6: 右前轮 RF （绿色） - 同上
 *   LINE7-9: 左后轮 LB （青色） - 同上
 *   LINE10-12: 右后轮 RB （洋红） - 同上
 *   LINE13 : 编码器累计脉冲 POS (白色)
 *   LINE14 : 四轮目标 RPM (橙色)
 *
 * 说明:
 *   - t   : VLeft_F.Target      脉冲/5ms  (速度环的目标值，由 RPM 换算而来)
 *   - e   : encoder_Left_F_speed 脉冲/5ms  (当前速度反馈)
 *   - err : VLeft_F.Error        脉冲/5ms  (PID 输入误差, = t - e_measured)
 *   - out : VLeft_F.Out          浮点        (PID 运算累加输出, 已经 MaxOut 限幅)
 *   - pwm : (int16)VLeft_F.Out               (实际写入 motor_X_pwm 的整数 PWM 值)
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
                  "LF t:%d e:%d",
                  (int)VLeft_F.Target, encoder_Left_F_speed);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE2,  YELLOW,
                  "   err:%d out:%d pwm:%d",
                  (int)VLeft_F.Error, (int)VLeft_F.Out, (int)(int16)VLeft_F.Out);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE3,  YELLOW,
                  "   Kp:%.2f Ki:%.2f Kd:%.2f",
                  VLeft_F.Kp, VLeft_F.Ki, VLeft_F.Kd);

    /* ---------- 右前轮 RF ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE4,  GREEN,
                  "RF t:%d e:%d",
                  (int)VRight_F.Target, encoder_Right_F_speed);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE5,  GREEN,
                  "   err:%d out:%d pwm:%d",
                  (int)VRight_F.Error, (int)VRight_F.Out, (int)(int16)VRight_F.Out);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE6,  GREEN,
                  "   Kp:%.2f Ki:%.2f Kd:%.2f",
                  VRight_F.Kp, VRight_F.Ki, VRight_F.Kd);

    /* ---------- 左后轮 LB ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE7,  CYAN,
                  "LB t:%d e:%d",
                  (int)VLeft_B.Target, encoder_Left_B_speed);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE8,  CYAN,
                  "   err:%d out:%d pwm:%d",
                  (int)VLeft_B.Error, (int)VLeft_B.Out, (int)(int16)VLeft_B.Out);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE9,  CYAN,
                  "   Kp:%.2f Ki:%.2f Kd:%.2f",
                  VLeft_B.Kp, VLeft_B.Ki, VLeft_B.Kd);

    /* ---------- 右后轮 RB ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE10, MAGENTA,
                  "RB t:%d e:%d",
                  (int)VRight_B.Target, encoder_Right_B_speed);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE11, MAGENTA,
                  "   err:%d out:%d pwm:%d",
                  (int)VRight_B.Error, (int)VRight_B.Out, (int)(int16)VRight_B.Out);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE12, MAGENTA,
                  "   Kp:%.2f Ki:%.2f Kd:%.2f",
                  VRight_B.Kp, VRight_B.Ki, VRight_B.Kd);

    /* ---------- 辅助信息：累计脉冲 + 轮速目标 RPM ---------- */
    ipsPhone_show(IPS_X_LEFT, IPS_LINE13, WHITE,
                  "POS %d %d %d %d",
                  (int)encoder_data1_position, (int)encoder_data2_position,
                  (int)encoder_data3_position, (int)encoder_data4_position);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE14, ORANGE,
                  "RPM %.0f %.0f %.0f %.0f",
                  mecanum_wheel_speed_rpm[0], mecanum_wheel_speed_rpm[1],
                  mecanum_wheel_speed_rpm[2], mecanum_wheel_speed_rpm[3]);
}
