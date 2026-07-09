#include "My_all_headfile.h"
// ============================================================
// 角度环参数集中区
// ------------------------------------------------------------
// DEFAULT = 上电初值, 也是 PWA combo 24/25 页面初次显示的值.
// PWA combo 24/25 改的是下方 SysAngle* 运行期变量的 RAM 值, 每拍实时生效.
// PWA 改值断电丢失; 调稳后手动把结果固化回本 DEFAULT 区.
// TURN: 旋转到指定角度, 使用角度误差 PID.
// HOLD: 行进航向保持, 使用角度误差回正 + gyro_z 角速度阻尼.
// Agent 规则: 本区是调参值, 未经用户明确要求不得擅自改数值.
// 2026-07-07: 角度环从 20ms 提到 5ms 后, 默认值按离散周期等效缩放:
// ============================================================
#define ANGLE_PID_HOLD_KP_DEFAULT        (0.875f)  //0.875f hKp: 作用在航向角度偏差 error(deg) 上, 负责把车头拉回目标航向.
#define ANGLE_PID_HOLD_KI_DEFAULT        (0.0f)   // hKi: 作用在角度偏差积分上, 用于消除长期小偏差; 0 表示关闭积分.
#define ANGLE_PID_HOLD_KD_DEFAULT        (1.45f)  //1.45f hKd: 不是角度误差差分, 而是 |hKd| * gyro_z * dt 的角速度阻尼.
#define ANGLE_PID_HOLD_MAXI_DEFAULT      (0.0f)   // hMI: 角度偏差积分限幅; hKi=0 时通常可保持 0.
#define ANGLE_PID_HOLD_MAXO_DEFAULT      (3.0f)   // hMO: HOLD 输出限幅, 最终叠加到 final_omega 作为航向修正角速度.
#define ANGLE_PID_HOLD_DEADZONE_DEFAULT  (0.0f)   // hDb: 角度偏差输入死区(deg), 死区内只保留 gyro_z 角速度阻尼.
/* HOLD is for heading retention around the current command, not for recovering
 * from arbitrary large manual rotations. Around the ±180 deg shortest-error
 * singularity, taper angle correction to zero and keep only gyro damping. */
#define ANGLE_PID_HOLD_FULL_CORRECTION_DEG  (90.0f)
#define ANGLE_PID_HOLD_ZERO_CORRECTION_DEG  (180.0f)

#define ANGLE_PID_TURN_KP_DEFAULT        (0.205f)
#define ANGLE_PID_TURN_KI_DEFAULT        (0.0f)
#define ANGLE_PID_TURN_KD_DEFAULT        (0.20f)
#define ANGLE_PID_TURN_MAXI_DEFAULT      (0.0f)
#define ANGLE_PID_TURN_MAXO_DEFAULT      (15.0f)
#define ANGLE_PID_TURN_DEADZONE_DEFAULT  (0.20f)
#define ANGLE_PID_TURN_FINE_THRESHOLD_DEG       (20.0f)

#define ANGLE_PID_TURN_FINE_KP_DEFAULT          (0.36f)
#define ANGLE_PID_TURN_FINE_KI_DEFAULT          (0.0025f)
#define ANGLE_PID_TURN_FINE_KD_DEFAULT          (0.35f)
#define ANGLE_PID_TURN_FINE_MAXI_DEFAULT        (1.0f)
#define ANGLE_PID_TURN_FINE_MAXO_DEFAULT        (7.0f)

#define ANGLE_PID_DEFAULT_MODE        (MOTION_ANGLE_PID_MODE_HOLD)

// --- Global Variables ---
MotionMode current_motion_mode = MOTION_MODE_P2P; // MOTION_MODE_P2P Set to P2P as default ，other is "MOTION_MODE_PURE_PURSUIT;"
#if PP_ENABLED
float pure_pursuit_lookahead = 15.0f; // Lookahead distance L_d (cm)
float costmap_inflation_radius = 12.0f; // Inflation radius (cm), half of diagonal
volatile int pp_debug_abort_flag = 0; // pp_stop 置位后请求中止正在运行的 pp_test 线程
#endif /* PP_ENABLED */

CurrentPosition current_position = {0};
#if ACCEL_ODOM_ENABLED
volatile AccelOdomState g_accel_odom = {0};
#endif
// 底层位置积分开关：1=持续累积编码器/里程计位移，0=临时暂停积分。
uint8_t position_integration_enabled = 1;
float g_target_board_offset_deg = 180.0f;

// 简化卡尔曼滤波器实例
SimpleKF_t g_simple_kf = {0};
#if !FOLLOWER_DISABLED
static int32_t s_follower5_last = 0;
static int32_t s_follower6_last = 0;
#endif
static float s_encoder_vx_body_cmps = 0.0f;  // 编码器反解的车体纵向速度(cm/s)
static float s_encoder_vy_body_cmps = 0.0f;  // 编码器反解的车体横向速度(cm/s)
static float s_wheel_disp_x_cm = 0.0f;  // 轮速累加位移（全局 X，cm），update 时与编码器对比
static float s_wheel_disp_y_cm = 0.0f;  // 轮速累加位移（全局 Y，cm）

// ============================================================
// 从动轮信任度覆写 (2026-06-01 升级为运行期可调)
// ============================================================
// 物理含义：
//   KF 稳态增益 K = P / (P + R)，对 R 单调反比。
//   改 R 等价于"调整 KF 对从动轮量测的信任度"：
//     R ↑ → K ↓ → KF 少采纳从动轮，多用主动轮推算
//     R ↓ → K ↑ → KF 多采纳从动轮，少用主动轮推算
//
// 公式推导：
//   设 pct ∈ (0, ∞) 为"相对现状的信任度百分比"，现状 pct=100。
//   R_eff = R_baseline × (100 / pct)，pct→0 时 R→∞ → K→0
//
// 调用入口：
//   - apply_follower_trust_override()  编译期入口 (simple_kf_init 之后)
//   - motion_set_follower_trust_pct()  运行期入口 (不改 KF 状态, 仅重写 R)
//
// 关闭时（OVERRIDE=0）：
//   整段函数体被预处理器消解，编译器看不到任何有效代码。
//   调用点仍存在但被内联成 no-op，对运行时零影响。
// ============================================================

// 运行期 trust (初值 = FOLLOWER_TRUST_PCT, 永远跟 KF init 时同步)
static int g_runtime_trust_pct = FOLLOWER_TRUST_PCT;

// 把给定的 pct 实际写入 KF 的 R_follower_diag. 纯函数, 不重置 KF 状态.
static inline void write_trust_pct_to_kf(SimpleKF_t *kf, int pct)
{
    if (!kf) return;
    // R_baseline = 0.25, 与 simple_kf_init 中的 R_follower_diag 默认值一致
    // 若 simple_kf_init 中的 0.25 被改，这里也要同步改
    const float r_baseline = 0.25f;
    // pct=0 时 (100/pct) 除零，用 1e9 模拟 R→∞ → K→0
    const float scale = (pct > 0) ? (100.0f / (float)pct) : 1.0e9f;
    kf->R_follower_diag[0] = r_baseline * scale;
    kf->R_follower_diag[1] = r_baseline * scale;
}

// 编译期入口: simple_kf_init 之后调用一次, 把 FOLLOWER_TRUST_PCT 写进 KF.
// OVERRIDE=0 时整段编译为 no-op, 行为跟现状一致.
static inline void apply_follower_trust_override(SimpleKF_t *kf)
{
#if FOLLOWER_TRUST_OVERRIDE
    if (!kf) return;
    g_runtime_trust_pct = FOLLOWER_TRUST_PCT; // 同步运行期
    write_trust_pct_to_kf(kf, g_runtime_trust_pct);
#else
    (void)kf;
#endif
}

// --- Adaptive Trust 运行期 API ---

void motion_set_follower_trust_pct(int pct)
{
    if (pct < 0) pct = 0;
    g_runtime_trust_pct = pct;
    if (g_simple_kf.initialized) {
        write_trust_pct_to_kf(&g_simple_kf, pct);
    }
}

int motion_get_follower_trust_pct(void)
{
    return g_runtime_trust_pct;
}

const char* motion_trust_pct_name(int pct)
{
    if (pct == FOLLOWER_TRUST_PCT_LONG)              return "LONG";
    if (pct == FOLLOWER_TRUST_PCT_SHORT)             return "SHORT";
    if (pct == FOLLOWER_TRUST_PCT_NORMAL)            return "NORMAL";
    if (pct == FOLLOWER_TRUST_PCT_INHERITED_ANGLE)   return "INHERITED";
    static char buf[16];
    rt_snprintf(buf, sizeof(buf), "CUSTOM(%d)", pct);
    return buf;
}

// --- Inherited-Angle 保护段计数 (二次发车后) ---

static int g_inherited_angle_segments_remaining = 0;

void motion_arm_inherited_angle_protection(void)
{
#if INHERITED_ANGLE_PROTECTION_SEGMENTS > 0
    g_inherited_angle_segments_remaining = INHERITED_ANGLE_PROTECTION_SEGMENTS;
#endif
}

int motion_get_inherited_angle_segments_remaining(void)
{
    return g_inherited_angle_segments_remaining;
}

void motion_consume_inherited_angle_protection(void)
{
    if (g_inherited_angle_segments_remaining > 0) {
        g_inherited_angle_segments_remaining--;
    }
}

int motion_trust_pct_for_segment(int bucket, int is_inherited_angle_segment)
{
#if INHERITED_ANGLE_PROTECTION_SEGMENTS > 0
    if (is_inherited_angle_segment) {
        return FOLLOWER_TRUST_PCT_INHERITED_ANGLE;
    }
#endif
    switch (bucket) {
        case MOTION_BUCKET_LONG:  return FOLLOWER_TRUST_PCT_LONG;
        case MOTION_BUCKET_SHORT: return FOLLOWER_TRUST_PCT_SHORT;
        case MOTION_BUCKET_NORMAL:
        default:                   return FOLLOWER_TRUST_PCT_NORMAL;
    }
}



void target_board_offset_init(float offset_deg)
{
    g_target_board_offset_deg = offset_deg;
}
// 位姿观测器总开关：控制系统是否优先使用 observer_pose 这条融合位姿主链。
/* g_pose_observer_switch_state removed; replaced by POSE_OBSERVER_ENABLED macro */
// 目标相关视觉 TRACK 总开关：控制整条目标视觉跟踪链是否参与工作。
VisualTargetTrackingSwitchState g_visual_target_tracking_switch_state = VISUAL_TARGET_TRACKING_ENABLED;
// A/B 调试开关：只控制 move_to_position() 里的目标相关视觉修正，不改变全局视觉链语义。
MoveTargetVisualABSwitchState g_move_target_visual_ab_switch_state = MOVE_TARGET_VISUAL_AB_ENABLED;
ObserverPose observer_pose = {0};
static PoseObserver g_pose_observer = {0};
static ObserverPose s_direct_pose_snapshot = {0};
static uint8_t s_visual_guide_axis_lock_enabled = 0u;

void set_position_integration(uint8_t enable) {
    position_integration_enabled = enable;
}
// Initial Grid Position
int initial_car_row = 0;
int initial_car_col = 0;

int g_is_long_push = 0;  // backward-compat 别名, 实际是 (bucket == MOTION_BUCKET_LONG)
int g_motion_profile_bucket = MOTION_BUCKET_NORMAL;  // 0=normal / 1=long / 2=short
// 2026-07-01 [speed-pid-4way] 速度环 4 向方向档 — 由 solver/serial_uart 在切段时写,
//   速度环 ISR 据此切 4 组 PID. 默认 FORWARD. 2 向 direction (profile 用) 改派生自本变量
//   (motion_profile_direction_from_speed_pid), 不再独立存储 (删并行全局链, step3).
int g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
// 2026-06-13 [visual-guide-dynamic-bucket] move_to_position_internal 主循环按 dist 算出的当前生效桶
//   主函数 (move_to_grid_visual_guided_float) 在段 REACHED 时读这个值 (P0-fix-3 odom 复位逻辑).
//   不重写 g_motion_profile_bucket, 也不触发 trust 重写 (避免 KF R 抖动).
int g_last_effective_bucket = MOTION_BUCKET_NORMAL;

extern char solver_next_dir;

float current_angle = 0.0f; // 由 IMU 初始化/积分更新 (zf_device_imu963ra.c)
// IMU1 健康标志. imu963ra_thread() init 成功 + PIT_CH1 注册后置 1.
// 融合模式下用于判断 IMU1 是否可作为主积分时钟; 若 IMU1 初始化失败, IMU2 PIT 可接管积分.
volatile int g_imu1_alive = 0;
#if IMU2_ENABLED
// IMU2 (第二套 IMU963RA, 2026-06-21 增) 物理独立航向, 命名 _b 后缀.
// 定义包 #if, IMU2_ENABLED=0 时**零 RAM 开销** (DCE 完全消除).
// imu963ra_b.c (PIT_CH3) 写它, imu963ra.c (PIT_CH1) 读它 (融合分支).
// 周期见 IMU_GYRO_SAMPLE_US.
float current_angle_b = 0.0f; // 由 IMU2 初始化/辅助更新 (zf_device_imu963ra_b.c)
// [imu2-fusion 2026-06-21] IMU1+IMU2 角速度融合共享变量.
//   PIT_CH3 写, PIT_CH1 读. volatile float 4-byte aligned atomic (ARM Cortex-M7).
volatile float g_gyro_z_dps_b_shared = 0.0f;
// [imu2-alive-guard 2026-06-27] IMU2 健康标志. 默认 0 = 未就绪;
//   imu963ra_b_thread() 在 imu963ra_b_init() 成功 + pit_interrupt_ms 注册后置 1.
//   PIT_CH1 融合分支据此决定: alive=1 走平均, alive=0 fallback IMU1 单独积分.
//   写一次/读频繁, 不需要任何锁; volatile int 4-byte ARM 单指令读 atomic.
volatile int g_imu2_alive = 0;
#endif
float current_angle_xunji = 0;
uint16 current_angle_start_flag = 0;

#if ACCEL_ODOM_ENABLED
#define ACCEL_ODOM_LPF_ALPHA     (0.10f)
#define ACCEL_ODOM_DEADBAND_G    (0.020f)
#define ACCEL_ODOM_G_TO_CMPS2    (980.665f)

static uint8_t s_accel_odom_last_angle_start = 0u;
static float s_accel_odom_prev_acc_x_cmps2 = 0.0f;
static float s_accel_odom_prev_acc_y_cmps2 = 0.0f;

static float accel_odom_deadband_g(float value_g)
{
    if (fabsf(value_g) < ACCEL_ODOM_DEADBAND_G) {
        return 0.0f;
    }
    return value_g;
}

static void accel_odom_clear_integral(void)
{
    g_accel_odom.vel_x_cmps = 0.0f;
    g_accel_odom.vel_y_cmps = 0.0f;
    g_accel_odom.dist_x_cm = 0.0f;
    g_accel_odom.dist_y_cm = 0.0f;
    s_accel_odom_prev_acc_x_cmps2 = 0.0f;
    s_accel_odom_prev_acc_y_cmps2 = 0.0f;
}

void accel_odom_reset(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    g_accel_odom.acc_x_g = 0.0f;
    g_accel_odom.acc_y_g = 0.0f;
    accel_odom_clear_integral();
    g_accel_odom.active = 0u;
    g_accel_odom.initialized = 0u;
    g_accel_odom.source = ACCEL_ODOM_SOURCE_NONE;
    g_accel_odom.update_count = 0u;
    s_accel_odom_last_angle_start = (current_angle_start_flag ? 1u : 0u);
    rt_hw_interrupt_enable(level);
}

AccelOdomState accel_odom_get(void)
{
    AccelOdomState snapshot;
    rt_base_t level = rt_hw_interrupt_disable();
    snapshot.acc_x_g = g_accel_odom.acc_x_g;
    snapshot.acc_y_g = g_accel_odom.acc_y_g;
    snapshot.vel_x_cmps = g_accel_odom.vel_x_cmps;
    snapshot.vel_y_cmps = g_accel_odom.vel_y_cmps;
    snapshot.dist_x_cm = g_accel_odom.dist_x_cm;
    snapshot.dist_y_cm = g_accel_odom.dist_y_cm;
    snapshot.active = g_accel_odom.active;
    snapshot.initialized = g_accel_odom.initialized;
    snapshot.source = g_accel_odom.source;
    snapshot.update_count = g_accel_odom.update_count;
    rt_hw_interrupt_enable(level);
    return snapshot;
}

void accel_odom_update(float acc_x_g, float acc_y_g, uint8_t source, float dt_s)
{
    float filtered_x;
    float filtered_y;
    float acc_x_cmps2;
    float acc_y_cmps2;
    float next_vel_x;
    float next_vel_y;
    uint8_t angle_started = (current_angle_start_flag ? 1u : 0u);
    uint8_t active = (uint8_t)(angle_started && position_integration_enabled);

    if (!g_accel_odom.initialized) {
        g_accel_odom.acc_x_g = acc_x_g;
        g_accel_odom.acc_y_g = acc_y_g;
        g_accel_odom.initialized = 1u;
    }

    filtered_x = g_accel_odom.acc_x_g +
                 ACCEL_ODOM_LPF_ALPHA * (acc_x_g - g_accel_odom.acc_x_g);
    filtered_y = g_accel_odom.acc_y_g +
                 ACCEL_ODOM_LPF_ALPHA * (acc_y_g - g_accel_odom.acc_y_g);

    g_accel_odom.acc_x_g = filtered_x;
    g_accel_odom.acc_y_g = filtered_y;
    g_accel_odom.source = source;
    g_accel_odom.update_count++;

    if (!angle_started) {
        accel_odom_clear_integral();
        g_accel_odom.active = 0u;
        s_accel_odom_last_angle_start = 0u;
        return;
    }

    if (!s_accel_odom_last_angle_start) {
        accel_odom_clear_integral();
    }
    s_accel_odom_last_angle_start = 1u;

    if (!active) {
        g_accel_odom.vel_x_cmps = 0.0f;
        g_accel_odom.vel_y_cmps = 0.0f;
        s_accel_odom_prev_acc_x_cmps2 = 0.0f;
        s_accel_odom_prev_acc_y_cmps2 = 0.0f;
        g_accel_odom.active = 0u;
        return;
    }

    if (dt_s <= 0.0f) {
        dt_s = IMU_GYRO_SAMPLE_DT_S;
    }

    acc_x_cmps2 = accel_odom_deadband_g(filtered_x) * ACCEL_ODOM_G_TO_CMPS2;
    acc_y_cmps2 = accel_odom_deadband_g(filtered_y) * ACCEL_ODOM_G_TO_CMPS2;
    next_vel_x = g_accel_odom.vel_x_cmps +
                 0.5f * (s_accel_odom_prev_acc_x_cmps2 + acc_x_cmps2) * dt_s;
    next_vel_y = g_accel_odom.vel_y_cmps +
                 0.5f * (s_accel_odom_prev_acc_y_cmps2 + acc_y_cmps2) * dt_s;

    g_accel_odom.dist_x_cm += 0.5f * (g_accel_odom.vel_x_cmps + next_vel_x) * dt_s;
    g_accel_odom.dist_y_cm += 0.5f * (g_accel_odom.vel_y_cmps + next_vel_y) * dt_s;
    g_accel_odom.vel_x_cmps = next_vel_x;
    g_accel_odom.vel_y_cmps = next_vel_y;
    s_accel_odom_prev_acc_x_cmps2 = acc_x_cmps2;
    s_accel_odom_prev_acc_y_cmps2 = acc_y_cmps2;
    g_accel_odom.active = 1u;
}
#endif /* ACCEL_ODOM_ENABLED */


// Angle PID runtime variables. Initial values are centralized in the angle PID parameter block above.
float SysAnglePID_out = 0.0f;
float SysAngleHoldPID_kp = ANGLE_PID_HOLD_KP_DEFAULT;
float SysAngleHoldPID_ki = ANGLE_PID_HOLD_KI_DEFAULT;
float SysAngleHoldPID_kd = ANGLE_PID_HOLD_KD_DEFAULT;
float SysAngleHoldPID_MaxI = ANGLE_PID_HOLD_MAXI_DEFAULT;
float SysAngleHoldPID_MaxO = ANGLE_PID_HOLD_MAXO_DEFAULT;
float SysAngleHoldPID_InputDeadZoneThr = ANGLE_PID_HOLD_DEADZONE_DEFAULT;
float SysAngleTurnPID_kp = ANGLE_PID_TURN_KP_DEFAULT;
float SysAngleTurnPID_ki = ANGLE_PID_TURN_KI_DEFAULT;
float SysAngleTurnPID_kd = ANGLE_PID_TURN_KD_DEFAULT;
float SysAngleTurnPID_MaxI = ANGLE_PID_TURN_MAXI_DEFAULT;
float SysAngleTurnPID_MaxO = ANGLE_PID_TURN_MAXO_DEFAULT;
float SysAngleTurnPID_InputDeadZoneThr = ANGLE_PID_TURN_DEADZONE_DEFAULT;
float SysAngleTurnFinePID_kp = ANGLE_PID_TURN_FINE_KP_DEFAULT;
float SysAngleTurnFinePID_ki = ANGLE_PID_TURN_FINE_KI_DEFAULT;
float SysAngleTurnFinePID_kd = ANGLE_PID_TURN_FINE_KD_DEFAULT;
float SysAngleTurnFinePID_MaxI = ANGLE_PID_TURN_FINE_MAXI_DEFAULT;
float SysAngleTurnFinePID_MaxO = ANGLE_PID_TURN_FINE_MAXO_DEFAULT;
uint8 SysAnglePID_flag = 0;
volatile int g_motion_angle_pid_mode = ANGLE_PID_DEFAULT_MODE;
float AngleSetpoint = 0.0f; // 由 IMU 初始化 (zf_device_imu963ra.c)

// Mecanum State
float mecanum_wheel_speed_rpm[4] = {0};
float last_body_vx = 0.0f, last_body_vy = 0.0f, last_body_omega = 0.0f;

// 2026-06-11 [6档-profile] 段间运动规划参数表 (方向维度的"裸"profile)
//   索引顺序: [bucket][direction] = [NORMAL/LONG/SHORT] x [FWD_BACK/LATERAL]
//   字段顺序 {v_max, a_acc, a_dec, min_profile_distance} (m/s, m/s^2, m/s^2, cm).
//   v_max 巡航速度上限 / a_acc 起步加速度上限 / a_dec 末端减速度上限 /
//   min_profile_distance 启用完整梯形约束的最小段长.
//   历史: arrive_speed 字段已删 (死字段, REACHED 改纯死区判定后从未被读);
//         3 个老单维 const (g_profile_normal_move/long_push/short_slide) 已删 (零调用方,
//         值已陈旧被 grid 取代); LATERAL_V/A_SCALE 已删 (死分支, scale=1.0 恒休眠,
//         横向调参直接改 grid 横向 cell 即可, grid 是更细粒度调参面).
MotionProfileConfig g_profile_grid[3][2] = {
    // bucket = MOTION_BUCKET_NORMAL (NORMAL x FWD_BACK / NORMAL x LATERAL)
    { {1.5f, 4.5f, 1.5f, 8.0f}, {2.0f, 4.5f, 1.5f, 8.0f} },
    // bucket = MOTION_BUCKET_LONG   (LONG x FWD_BACK / LONG x LATERAL)
    { {1.5f, 1.5f, 1.5f, 8.0f}, {1.5f, 1.5f, 1.5f, 8.0f} },
    // bucket = MOTION_BUCKET_SHORT  (SHORT x FWD_BACK / SHORT x LATERAL)
    { {1.5f, 1.5f, 1.5f, 0.0f}, {1.5f, 1.5f, 1.5f, 0.0f} },

};

float g_pos_kp = POS_KP;
float g_pos_kd = POS_KD;
float g_pos_kd_short = POS_KD_SHORT;
float g_pos_deadband_cm_normal = POS_DEADBAND_CM_NORMAL;
float g_pos_deadband_cm_long = POS_DEADBAND_CM_LONG;
float g_pos_deadband_cm_short = POS_DEADBAND_CM_SHORT;
float g_pos_taper_dist_1 = POS_KP_TAPER_DIST_1;
float g_pos_taper_dist_2 = POS_KP_TAPER_DIST_2;
float g_pos_taper_dist_3 = POS_KP_TAPER_DIST_3;
float g_pos_kp_taper_scale_1 = POS_KP_TAPER_SCALE_1;
float g_pos_kp_taper_scale_2 = POS_KP_TAPER_SCALE_2;
float g_pos_kp_taper_scale_3 = POS_KP_TAPER_SCALE_3;
float g_pos_kd_taper_scale_1 = POS_KP_TAPER_SCALE_1;
float g_pos_kd_taper_scale_2 = POS_KP_TAPER_SCALE_2;
float g_pos_kd_taper_scale_3 = POS_KP_TAPER_SCALE_3;

static float pos_taper_scale_for_dist(float dist, float scale_1, float scale_2, float scale_3)
{
    if (dist < g_pos_taper_dist_3) {
        return scale_3;
    }
    if (dist < g_pos_taper_dist_2) {
        return scale_2;
    }
    if (dist < g_pos_taper_dist_1) {
        return scale_1;
    }
    return 1.0f;
}

#if PWA_ENABLED
float g_pwa_move_delta_x_cm = 0.0f;
float g_pwa_move_delta_y_cm = 0.0f;
float g_pwa_move_target_dist_cm = 0.0f;
float g_pwa_move_speed_target_pulse = 0.0f;
#endif

// 2026-06-12 [6档-profile-fix-v5] direction 判定 helper — 数学对的标准反投影 + 虚拟车头 yaw
//   修复 commit 2807897 的 BUG (v5): 原版用 "dir==L/R" 判断横纵, 等于把全局 U/D/L/R 当车体方向,
//   但小车已经旋了 N 度, "L/R 横向" 在车体坐标系下可能是前进/后退.
//
//   v1 (04ef3eb) 错把 grid (dx,dy) 直接当 (V_X, V_Y) 喂给反变换, 漏 grid→物理的轴向映射.
//   v3 (95a59ef, 已 revert) 用了反投影但假设 "α=0 车头朝 +X", 跟现场实际 "α=0 车头朝 -Y (上)" 差 90°.
//   v4 (8acf542) 用了 α=0 车头朝 -Y 假设, 但**忘了物理车头跟虚拟车头反装 180°** — 用户 2026-06-12
//      19:15 确认: 上电时虚拟车头朝 -Y (上), 物理车头朝 +Y (下), 差 180° 由
//      target_board_offset_init(180.0f) 补偿 (motion_model.c:182-184, motion_model.c:44, 求解器
//      用的虚拟车头角度 = current_angle + g_target_board_offset_deg, 见 semantic_solver_port.cpp:6166).
//   v5: 跟 v4 同款反投影公式, 但输入用 α_virt = current_angle + g_target_board_offset_deg (默认 180).
//      任务方向基于虚拟世界, 物理 yaw 转虚拟 yaw 后再算 (跟 turn_to_angle 的处理对齐).
//
//   推导 (假设 α_virt=0 虚拟车头朝 -Y, 用户确认):
//     任意 α_virt 时车头方向 (车体 v_fwd=1) 在全局 = (sin α, -cos α).
//     车体左轴方向 = 车头方向 CCW 90° = (cos α, sin α).
//     正变换 (车体 → 全局):
//       V_X = v_fwd * sin α + v_left * cos α
//       V_Y = v_fwd * (-cos α) + v_left * sin α
//     反变换:
//       v_fwd  = V_X * sin α - V_Y * cos α
//       v_left = V_X * cos α + V_Y * sin α
//
//   Grid 坐标 → 物理坐标轴向映射:
//     - V_X = dy (col 差 → 物理右)
//     - V_Y = dx (row 差 → 物理下)
//     推导依据: motion_model.c:2061-2064 + :5632-5634
//
//   代入后 (v5 公式, 跟 v4 同款但 α = α_virt):
//     v_fwd  = dy * sin α_virt - dx * cos α_virt
//     v_left = dy * cos α_virt + dx * sin α_virt
//     其中 α_virt = current_angle + g_target_board_offset_deg
//
//   关键验证 (假设 yaw=0° 虚拟车头朝 -Y):
//     α_virt=0°,  全局 D (dx=+1, dy=0) = 物理 V_Y=+1 (下).
//       v_fwd = 0*0 - 1*1 = -1   (车体后退, 沿车头反方向) ✓
//       v_left = 0*1 + 1*0 = 0
//       |v_fwd|=1 >= |v_left|=0 → FORWARD_BACK ✓
//
//     α_virt=0°,  全局 R (dx=0, dy=+1) = 物理 V_X=+1 (右).
//       v_fwd = 1*0 - 0*1 = 0
//       v_left = 1*1 + 0*0 = +1  (车体左移) ✓
//       |v_fwd|=0 < |v_left|=1 → LATERAL ✓
//
//     α_virt=90° (虚拟车头朝 +X, 物理车头朝 -X), 全局 D (dx=+1, dy=0):
//       v_fwd = 0*1 - 1*0 = 0
//       v_left = 0*0 + 1*1 = +1  (车体左移, 车体左轴=全局 +Y) ✓
//       |v_fwd|=0 < |v_left|=1 → LATERAL ✓
//
//     α_virt=90°, 全局 R (dx=0, dy=+1) = 物理 V_X=+1 (右) = 跟虚拟车头同向 → 车体前进.
//       v_fwd = 1*1 - 0*0 = +1
//       v_left = 1*0 + 0*1 = 0
//       |v_fwd|=1 >= |v_left|=0 → FORWARD_BACK ✓
//
//   跟 v4 的关键差异: 同样 dx=+1,dy=0, 同样 v4 helper 算出 LATERAL, 但**含义不同**:
//     v4 (直接用 current_angle): "物理车头朝 +X 时去全局 D → 车体左移"
//     v5 (用 α_virt = current_angle + 180): "虚拟车头朝 +X 时去全局 D → 车体左移" (物理车头实际朝 -X)
//
//   线程: 只在主线程, 不需要加锁.
//   暴露成 extern (非 static) 是因为要跨 .cpp 调, 走 motion_model.h 的 extern "C" 声明.
// [v5] 反投影核心: grid (dx,dy) → 车体 (v_fwd, v_left). 2 向 / 4 向方向判定共享此投影.
//   任务方向基于虚拟世界, 物理 yaw 转虚拟 yaw 后再算:
//     α_virt = current_angle + g_target_board_offset_deg (物理/虚拟车头反装 180° 补偿,
//              跟 turn_to_angle semantic_solver_port.cpp:6166 对齐)
//   grid→物理: V_X = dy (col 差 → 物理右), V_Y = dx (row 差 → 物理下)
//   v_fwd  = V_X * sin α - V_Y * cos α
//   v_left = V_X * cos α + V_Y * sin α
//   完整推导 + 验证用例见上方 v5 长注释. 线程: 只在主线程, 不需要加锁.
static void motion_project_dxdy_to_body(int dx, int dy, float *v_fwd, float *v_left) {
    float alpha_virt_deg = (float)current_angle + g_target_board_offset_deg;
    float alpha_rad = alpha_virt_deg * DEGREE_TO_RAD;
    float cos_a = (float)my_cos(alpha_rad);
    float sin_a = (float)my_sin(alpha_rad);
    *v_fwd  = (float)dy * sin_a - (float)dx * cos_a;
    *v_left = (float)dy * cos_a + (float)dx * sin_a;
}

// 2026-07-01 [speed-pid-4way] 速度环 4 向方向判定 — 跟原 2 向判定同款反投影 (共享
//   motion_project_dxdy_to_body), 先取主轴 (|v_fwd| vs |v_left|, tie-break 纵向), 再按
//   主轴符号细分:
//     纵向主轴: v_fwd >= 0 → FORWARD, v_fwd < 0 → BACKWARD
//     横向主轴: v_left >= 0 → LEFT,    v_left < 0 → RIGHT
//   输入 (dx,dy) 语义跟 motion_dir_from_global_dxdy 完全一致 (grid row/col 差).
//   线程: 只在主线程 (solver / serial_uart 切段时调), 不需要加锁.
//   暴露 extern (非 static) 走 motion_model.h 的 extern "C", 供 .cpp solver 调用.
int motion_speed_pid_dir_from_global_dxdy(int dx, int dy) {
    if (dx == 0 && dy == 0) {
        return SPEED_PID_DIR_FORWARD;  // 无方向 → 默认前进 (跟旧 2 向默认 FORWARD_BACK 行为对齐)
    }
    float v_fwd, v_left;
    motion_project_dxdy_to_body(dx, dy, &v_fwd, &v_left);
    if (fabsf(v_fwd) >= fabsf(v_left)) {
        return (v_fwd >= 0.0f) ? SPEED_PID_DIR_FORWARD : SPEED_PID_DIR_BACKWARD;
    }
    return (v_left >= 0.0f) ? SPEED_PID_DIR_LEFT : SPEED_PID_DIR_RIGHT;
}

// 2026-07-01 [step3] 2 向 profile direction 派生自 4 向 g_speed_pid_direction.
//   映射: FORWARD/BACKWARD → FORWARD_BACK (纵向), LEFT/RIGHT → LATERAL (横向).
//   替代原独立全局 g_motion_profile_direction + 7 个活 setter 站点 (2 设置 + 4 重置 +
//   1 发车设置; 另有 1 处定义初始化 + 1 处死函数内赋值, 非活路径), 消除并行全局耦合.
//   线程: 主循环 20ms tick 读 (apply_direction_scale 调用点), g_speed_pid_direction 是
//   32-bit int ARM 原子读, 无锁安全 (ISR 已无锁读同一变量). 暴露 extern 供主循环用.
int motion_profile_direction_from_speed_pid(void) {
    return (g_speed_pid_direction >= SPEED_PID_DIR_LEFT)
               ? MOTION_DIR_LATERAL
               : MOTION_DIR_FORWARD_BACK;
}

// profile 选取 helper: 直接返回 grid 对应 cell (LATERAL_V/A_SCALE 死分支已删,
//   横向调参改 grid 横向 cell 即可). 线程: 只在主线程, 不需要加锁.
static const MotionProfileConfig *apply_direction_scale(int bucket, int direction)
{
    return &g_profile_grid[bucket][direction];
}

// 2026-06-11 [6档-profile] pick — 接受 bucket + direction 两个维度, 带越界保护
static const MotionProfileConfig *pick_profile_cfg_grid(int bucket, int direction)
{
    if (bucket < 0 || bucket > MOTION_BUCKET_SHORT) bucket = MOTION_BUCKET_NORMAL;
    if (direction != MOTION_DIR_FORWARD_BACK && direction != MOTION_DIR_LATERAL) {
        direction = MOTION_DIR_FORWARD_BACK;
    }
    return apply_direction_scale(bucket, direction);
}
extern int openmv_frame_dt_ms;
extern volatile uint32_t openmv_car_update_tick_ms;
extern volatile uint32_t openmv_car_update_seq;
extern int openmv_car_row;
extern int openmv_car_col;
extern float openmv_car_dr;
extern float openmv_car_dc;
extern int openmv_car_target_row;
extern int openmv_car_target_col;
extern float openmv_abs_row;
extern float openmv_abs_col;
extern int openmv_abs_car_row;
extern int openmv_abs_car_col;
extern int openmv_abs_dt_ms;
extern float openmv_abs_conf;
extern volatile uint32_t openmv_abs_update_tick_ms;
extern volatile uint32_t openmv_abs_update_seq;
static int s_visual_delay_bias_ms = VISUAL_DELAY_BIAS_MS_DEFAULT;

// --- Velocity Components (Superposition) ---
static struct {
    float vx;
    float vy;
    float omega;
} joystick_vel = {0}, manual_vel = {0};

static uint32_t s_last_live_visual_seq = 0;
static uint32_t s_last_live_global_seq = 0;
static uint32_t s_live_global_candidate_seq = 0;
static uint32_t s_visual_accept_seq_floor = 0;
static int s_visual_target_row = -1;
static int s_visual_target_col = -1;
static int s_visual_debug_target_row = -1;
static int s_visual_debug_target_col = -1;

typedef struct {
    uint32_t seq;
    uint32_t tick_ms;
    int row;
    int col;
    float dr;
    float dc;
    int target_row;
    int target_col;
    int dt_ms;
} LiveTrackSnapshot;

typedef struct {
    uint32_t seq;
    uint32_t tick_ms;
    float row;
    float col;
    int car_row;
    int car_col;
    int dt_ms;
    float conf;
} LiveGlobalSnapshot;
static int read_live_track_snapshot(LiveTrackSnapshot *snapshot);
static int read_live_global_snapshot(LiveGlobalSnapshot *snapshot);
static uint8_t s_visual_hold_mode = 0;
static volatile MoveResult s_last_move_result = MOVE_RESULT_ABORTED;
static volatile uint8_t s_motion_cancel_requested = 0u;
static VisualGuideSegmentStatus s_visual_guide_segment_status = {0};
static uint16_t s_visual_no_new_abs_relax_total = 0u;
static uint16_t s_visual_no_new_abs_relax_streak = 0u;
static MoveSegmentPreview s_move_segment_preview = {'\0', 0u};
static volatile VisualTargetProtocolMode s_visual_protocol_mode = VISUAL_TARGET_PROTOCOL_IDLE;
volatile bool g_is_calibrating = false;
static struct {
    float err_row;
    float err_col;
    uint32_t last_seq;
    int target_row;
    int target_col;
    uint8_t valid;
} s_visual_vec_filter = {0.0f, 0.0f, 0u, -1, -1, 0u};

typedef struct {
    float target_row_grid;
    float target_col_grid;
    uint8_t active;
    uint8_t used_segments;
} VisualGuideActionState;

static VisualGuideActionState s_visual_guide_action_state = {0};

typedef struct {
    uint32_t start_tick_ms;
    uint32_t last_applied_seq;
    uint32_t new_applied_frames;
    float start_x_cm;
    float start_y_cm;
    uint8_t active;
} MoveVisualLockWindow;

static float wrap_angle_deg(float angle_deg)
{
    // NaN/INF 守卫：传入非有限值时直接返回原值，避免下面的 while 死循环或污染下游 PID。
    if (isnan(angle_deg) || isinf(angle_deg)) {
        return angle_deg;
    }
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

static uint16_t resolve_visual_delay_ms(int raw_delay_ms)
{
    int delay_ms = VISUAL_DELAY_MS;

    if (raw_delay_ms > 0) {
        delay_ms = raw_delay_ms + s_visual_delay_bias_ms;
    }

    if (delay_ms < VISUAL_DELAY_MIN_MS) {
        delay_ms = VISUAL_DELAY_MIN_MS;
    } else if (delay_ms > VISUAL_DELAY_MAX_MS) {
        delay_ms = VISUAL_DELAY_MAX_MS;
    }

    return (uint16_t)delay_ms;
}

static void observer_integrate_xy(float *x_cm, float *y_cm, float vx_body_cmps, float vy_body_cmps, float theta_deg, float dt_s)
{
    float alpha_rad = theta_deg * DEGREE_TO_RAD;
    float cos_a = cosf(alpha_rad);
    float sin_a = sinf(alpha_rad);
    float v_x_g = vx_body_cmps * sin_a + vy_body_cmps * cos_a;
    float v_y_g = vx_body_cmps * cos_a - vy_body_cmps * sin_a;

    *x_cm += v_x_g * dt_s;
    *y_cm += v_y_g * dt_s;
    *x_cm = func_limit_ab(*x_cm, -1000.0f, 1000.0f);
    *y_cm = func_limit_ab(*y_cm, -1000.0f, 1000.0f);
}

static void fill_direct_pose_snapshot_locked(ObserverPose *pose, uint32_t tick_ms)
{
    if (!pose) {
        return;
    }

#if POSITION_SOURCE_KF_ENABLED
    if (simple_kf_is_initialized(&g_simple_kf)) {
        pose->x_cm = simple_kf_get_x(&g_simple_kf);
        pose->y_cm = simple_kf_get_y(&g_simple_kf);
    } else {
        pose->x_cm = current_position.x;
        pose->y_cm = current_position.y;
    }
#else
    pose->x_cm = current_position.x;
    pose->y_cm = current_position.y;
#endif
    pose->theta_deg = wrap_angle_deg(current_angle);
    pose->vx_body_cmps = position_integration_enabled ? s_encoder_vx_body_cmps : 0.0f;
    pose->vy_body_cmps = position_integration_enabled ? s_encoder_vy_body_cmps : 0.0f;
    pose->tick_ms = tick_ms;
    pose->valid = 1;
}

// 统一清理一次视觉跟踪会话，避免 OFF->ON 或校准退出后继续吃旧目标/旧序号。
static void reset_visual_tracking_session_locked(void)
{
    s_last_live_visual_seq = 0;
    s_last_live_global_seq = 0;
    s_live_global_candidate_seq = 0;
    s_visual_accept_seq_floor = 0;
    s_visual_target_row = -1;
    s_visual_target_col = -1;
    s_visual_debug_target_row = -1;
    s_visual_debug_target_col = -1;
    s_visual_hold_mode = 0;
    s_visual_protocol_mode = VISUAL_TARGET_PROTOCOL_IDLE;
    s_visual_vec_filter.err_row = 0.0f;
    s_visual_vec_filter.err_col = 0.0f;
    s_visual_vec_filter.last_seq = 0u;
    s_visual_vec_filter.target_row = -1;
    s_visual_vec_filter.target_col = -1;
    s_visual_vec_filter.valid = 0u;
}

static void reset_visual_vec_filter_for_target_locked(int target_row, int target_col)
{
    s_visual_vec_filter.err_row = 0.0f;
    s_visual_vec_filter.err_col = 0.0f;
    s_visual_vec_filter.last_seq = 0u;
    s_visual_vec_filter.target_row = target_row;
    s_visual_vec_filter.target_col = target_col;
    s_visual_vec_filter.valid = 0u;
}

static uint8_t visual_vec_filter_update(int target_row, int target_col, uint32_t visual_seq,
                                        int raw_dt_ms, float raw_err_row, float raw_err_col)
{
    if (target_row < 0 || target_col < 0 || visual_seq == 0u) {
        return 0u;
    }

    if (s_visual_vec_filter.target_row != target_row ||
        s_visual_vec_filter.target_col != target_col) {
        reset_visual_vec_filter_for_target_locked(target_row, target_col);
    }

    if (raw_dt_ms > VISUAL_VEC_RAW_DT_MAX_MS) {
        s_visual_vec_filter.valid = 0u;
        s_visual_vec_filter.last_seq = visual_seq;
        return 0u;
    }

    if (s_visual_vec_filter.last_seq == visual_seq) {
        return s_visual_vec_filter.valid;
    }

    if (!s_visual_vec_filter.valid) {
        s_visual_vec_filter.err_row = raw_err_row;
        s_visual_vec_filter.err_col = raw_err_col;
        s_visual_vec_filter.valid = 1u;
    } else {
        float delta_row = raw_err_row - s_visual_vec_filter.err_row;
        float delta_col = raw_err_col - s_visual_vec_filter.err_col;

        if (fabsf(delta_row) > VISUAL_VEC_JUMP_REJECT_GRID ||
            fabsf(delta_col) > VISUAL_VEC_JUMP_REJECT_GRID) {
            s_visual_vec_filter.valid = 0u;
            s_visual_vec_filter.last_seq = visual_seq;
            return 0u;
        }

#if VISUAL_VEC_FILTER_ENABLED
        s_visual_vec_filter.err_row += VISUAL_VEC_FILTER_ALPHA * delta_row;
        s_visual_vec_filter.err_col += VISUAL_VEC_FILTER_ALPHA * delta_col;
#else
        s_visual_vec_filter.err_row = raw_err_row;
        s_visual_vec_filter.err_col = raw_err_col;
#endif
    }

    s_visual_vec_filter.last_seq = visual_seq;
    return 1u;
}

static uint8_t visual_vec_filter_get(int target_row, int target_col, float *err_row, float *err_col)
{
    if (!err_row || !err_col) {
        return 0u;
    }

    if (!s_visual_vec_filter.valid ||
        s_visual_vec_filter.target_row != target_row ||
        s_visual_vec_filter.target_col != target_col) {
        return 0u;
    }

    *err_row = s_visual_vec_filter.err_row;
    *err_col = s_visual_vec_filter.err_col;
    return 1u;
}

static const char* visual_protocol_name_from_value(VisualTargetProtocolMode mode)
{
    switch (mode) {
    case VISUAL_TARGET_PROTOCOL_TRACK:
        return "TRACK";
    case VISUAL_TARGET_PROTOCOL_CHECK:
        return "CHECK";
    case VISUAL_TARGET_PROTOCOL_IDLE:
    default:
        return "IDLE";
    }
}

const char* move_result_name(MoveResult result)
{
    switch (result) {
    case MOVE_RESULT_REACHED:
        return "REACHED";
    case MOVE_RESULT_VISUAL_LOCKED_NOT_REACHED:
        return "VIS_LOCK_FAIL";
    case MOVE_RESULT_TIMEOUT:
        return "TIMEOUT";
    case MOVE_RESULT_STUCK:
        return "STUCK";
    case MOVE_RESULT_ABORTED:
        return "ABORTED";
    case MOVE_RESULT_CANCELED:
        return "CANCELED";
    case MOVE_RESULT_INVALID_TARGET:
        return "INVALID_TARGET";
    case MOVE_RESULT_VISUAL_GUIDE_TIMEOUT:
        return "VIS_GUIDE_TIMEOUT";
    case MOVE_RESULT_VISUAL_SEGMENT_LIMIT:
        return "VIS_SEG_LIMIT";
    case MOVE_RESULT_VISUAL_SEGMENT_STALE_ABS:
        return "VIS_SEG_STALE";
    case MOVE_RESULT_VISUAL_SEGMENT_DENIED:
        return "VIS_SEG_DENIED";
    case MOVE_RESULT_VISUAL_SEGMENT_FORCED_PASS:
        return "VIS_SEG_FORCE_PASS";
    default:
        return "UNKNOWN";
    }
}

void motion_cancel_request(void)
{
    s_motion_cancel_requested = 1u;
}

void motion_cancel_clear(void)
{
    s_motion_cancel_requested = 0u;
}

int motion_cancel_is_requested(void)
{
    return (s_motion_cancel_requested != 0u) ? 1 : 0;
}

MoveResult move_debug_get_last_result(void)
{
    return s_last_move_result;
}


static void visual_guide_debug_clear_status_locked(void)
{
    memset(&s_visual_guide_segment_status, 0, sizeof(s_visual_guide_segment_status));
    s_visual_guide_segment_status.no_new_abs_relax_total = s_visual_no_new_abs_relax_total;
    s_visual_guide_segment_status.no_new_abs_relax_streak = s_visual_no_new_abs_relax_streak;
}

static void visual_guide_no_new_abs_relax_reset_streak_locked(void)
{
    s_visual_no_new_abs_relax_streak = 0u;
    s_visual_guide_segment_status.no_new_abs_relax_total = s_visual_no_new_abs_relax_total;
    s_visual_guide_segment_status.no_new_abs_relax_streak = s_visual_no_new_abs_relax_streak;
}

static void visual_guide_no_new_abs_relax_record_locked(void)
{
    if (s_visual_no_new_abs_relax_total < 0xFFFFu) {
        s_visual_no_new_abs_relax_total++;
    }
    if (s_visual_no_new_abs_relax_streak < 0xFFFFu) {
        s_visual_no_new_abs_relax_streak++;
    }
    s_visual_guide_segment_status.no_new_abs_relax_total = s_visual_no_new_abs_relax_total;
    s_visual_guide_segment_status.no_new_abs_relax_streak = s_visual_no_new_abs_relax_streak;
}

static int visual_guide_target_to_display_1based(float target_grid)
{
    if (target_grid <= 0.0f) {
        return 0;
    }
    return (int)(target_grid + 0.5f);
}

static uint8_t visual_guide_target_match(float lhs, float rhs)
{
    return (uint8_t)(fabsf(lhs - rhs) <= 0.001f ? 1u : 0u);
}

static void visual_guide_debug_update_status_locked(uint8_t review_state,
                                                    uint8_t valid,
                                                    uint8_t can_continue,
                                                    uint8_t completed_segments,
                                                    uint8_t next_segment_index,
                                                    float remain_row_grid,
                                                    float remain_col_grid,
                                                    float sample_abs_row,
                                                    float sample_abs_col,
                                                    uint8_t hit_samples,
                                                    uint8_t total_samples,
                                                    float target_row_grid,
                                                    float target_col_grid,
                                                    uint32_t ref_seq,
                                                    uint32_t last_seq)
{
    s_visual_guide_segment_status.review_state = review_state;
    s_visual_guide_segment_status.valid = valid;
    s_visual_guide_segment_status.can_continue = can_continue;
    s_visual_guide_segment_status.completed_segments = completed_segments;
    s_visual_guide_segment_status.next_segment_index = next_segment_index;
    s_visual_guide_segment_status.remain_row_grid = remain_row_grid;
    s_visual_guide_segment_status.remain_col_grid = remain_col_grid;
    s_visual_guide_segment_status.sample_abs_row = sample_abs_row;
    s_visual_guide_segment_status.sample_abs_col = sample_abs_col;
    s_visual_guide_segment_status.hit_samples = hit_samples;
    s_visual_guide_segment_status.total_samples = total_samples;
    s_visual_guide_segment_status.target_row_1based = visual_guide_target_to_display_1based(target_row_grid);
    s_visual_guide_segment_status.target_col_1based = visual_guide_target_to_display_1based(target_col_grid);
    s_visual_guide_segment_status.target_row_grid = target_row_grid;
    s_visual_guide_segment_status.target_col_grid = target_col_grid;
    s_visual_guide_segment_status.ref_seq = ref_seq;
    s_visual_guide_segment_status.last_seq = last_seq;
    s_visual_guide_segment_status.no_new_abs_relax_total = s_visual_no_new_abs_relax_total;
    s_visual_guide_segment_status.no_new_abs_relax_streak = s_visual_no_new_abs_relax_streak;
}

void visual_guide_debug_get_status(VisualGuideSegmentStatus *status)
{
    rt_base_t level;

    if (!status) {
        return;
    }

    level = rt_hw_interrupt_disable();
    *status = s_visual_guide_segment_status;
    rt_hw_interrupt_enable(level);
}

void visual_guide_debug_clear_status(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    visual_guide_debug_clear_status_locked();
    rt_hw_interrupt_enable(level);
}

static void visual_guide_action_reset_locked(void)
{
    s_visual_guide_action_state.target_row_grid = 0.0f;
    s_visual_guide_action_state.target_col_grid = 0.0f;
    s_visual_guide_action_state.active = 0u;
    s_visual_guide_action_state.used_segments = 0u;
}

static void visual_guide_action_begin_locked(float target_row_grid, float target_col_grid)
{
    s_visual_guide_action_state.target_row_grid = target_row_grid;
    s_visual_guide_action_state.target_col_grid = target_col_grid;
    s_visual_guide_action_state.active = 1u;
    s_visual_guide_action_state.used_segments = 0u;
}

static float visual_guide_get_segment_scale(int segment_index_1based)
{
    if (segment_index_1based <= 1) {
        return VIS_GUIDE_SEGMENT_SCALE_1;
    }
    if (segment_index_1based == 2) {
        return VIS_GUIDE_SEGMENT_SCALE_2;
    }
    return VIS_GUIDE_SEGMENT_SCALE_3;
}

static float visual_guide_get_segment_arrival_threshold(int segment_index_1based)
{
    if (segment_index_1based <= 1) {
        return VIS_GUIDE_SEGMENT_ARRIVAL_1;
    }
    if (segment_index_1based == 2) {
        return VIS_GUIDE_SEGMENT_ARRIVAL_2;
    }
    return VIS_GUIDE_SEGMENT_ARRIVAL_3;
}

static void motion_debug_format_float_x100(char *buf, size_t buf_size, float value)
{
    int scaled;
    int abs_scaled;

    if (buf == RT_NULL || buf_size == 0u) {
        return;
    }

    scaled = (int)((value >= 0.0f ? value : -value) * 100.0f + 0.5f);
    abs_scaled = scaled;
    rt_snprintf(buf, buf_size, "%s%d.%02d",
                (value < 0.0f) ? "-" : "",
                abs_scaled / 100,
                abs_scaled % 100);
}

static VisualGuideReviewState visual_guide_run_post_check(float target_row_1based,
                                                          float target_col_1based,
                                                          int current_segment_index,
                                                          uint32_t ref_seq,
                                                          float *post_diff_row,
                                                          float *post_diff_col,
                                                          uint8_t *post_valid)
{
    const float tgt_row_f = (float)target_row_1based;
    const float tgt_col_f = (float)target_col_1based;
    const int target_row_display = visual_guide_target_to_display_1based(target_row_1based);
    const int target_col_display = visual_guide_target_to_display_1based(target_col_1based);
    const ObserverPose *observer_pose_now = motion_pose_get();
    uint32_t wait_start_ms = rt_tick_get();
    uint32_t stable_start_ms = 0u;
    uint32_t last_sample_seq = 0u;
    OpenmvAbsCommittedSnapshot base_snap = {0};
    uint8_t base_valid = 0u;
    float base_abs_row = 0.0f;
    float base_abs_col = 0.0f;
    float last_abs_row = 0.0f;
    float last_abs_col = 0.0f;
    float last_stale_abs_row = 0.0f;
    float last_stale_abs_col = 0.0f;
    float observer_row_grid = 0.0f;
    float observer_col_grid = 0.0f;
    uint8_t have_last_accepted = 0u;
    uint8_t stale_reject_count = 0u;
    uint8_t freshness_stale_reject_count = 0u;
    uint8_t observer_reject_count = 0u;
    uint8_t total_samples = 0u;
    uint8_t consecutive_hits = 0u;
    uint8_t reached = 0u;
    uint8_t last_stale_due_to_freshness = 0u;
    uint8_t have_last_control_snapshot = 0u;
    uint32_t last_control_seq = 0u;
    uint32_t last_control_age_ms = 0u;
    uint32_t last_control_tick_ms = 0u;
    float last_control_row = 0.0f;
    float last_control_col = 0.0f;
    OpenmvAbsDebugSnapshot final_debug_snap = {0};
    uint8_t final_debug_ready = 0u;
    VisualGuideReviewState final_state = VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME;
    #define VIS_GUIDE_POSTCHECK_SAMPLE_DELAY_MS (35u)

    if (post_diff_row) {
        *post_diff_row = 0.0f;
    }
    if (post_diff_col) {
        *post_diff_col = 0.0f;
    }
    if (post_valid) {
        *post_valid = 0u;
    }

    if (openmv_abs_committed_snapshot_read(&base_snap) &&
        base_snap.valid &&
        wait_start_ms >= base_snap.tick_ms &&
        ((wait_start_ms - base_snap.tick_ms) <= ABS_FRESHNESS_MAX_MS)) {
        base_valid = 1u;
        base_abs_row = base_snap.abs_row;
        base_abs_col = base_snap.abs_col;
    }

    if (observer_pose_now && observer_pose_now->valid) {
        observer_row_grid = observer_pose_now->y_cm / GRID_Y_UNIT;
        observer_col_grid = observer_pose_now->x_cm / GRID_X_UNIT;
    } else if (base_valid) {
        observer_row_grid = base_abs_row;
        observer_col_grid = base_abs_col;
    }

    {
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_debug_update_status_locked(VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME,
                                                0u,
                                                0u,
                                                (uint8_t)current_segment_index,
                                                (uint8_t)(current_segment_index + 1),
                                                0.0f,
                                                0.0f,
                                                0.0f,
                                                0.0f,
                                                0u,
                                                0u,
                                                target_row_1based,
                                                target_col_1based,
                                                ref_seq,
                                                0u);
        rt_hw_interrupt_enable(level);
    }

    while (1) {
        OpenmvAbsCommittedSnapshot post_snap;
        OpenmvAbsDebugSnapshot post_debug_snap;
        uint32_t now_ms = rt_tick_get();
        int post_read_ok = openmv_abs_committed_snapshot_read(&post_snap);
        int post_debug_read_ok = openmv_abs_debug_snapshot_read(&post_debug_snap);
        uint8_t snapshot_ready = 0u;

        if (post_debug_read_ok && post_debug_snap.valid) {
            final_debug_snap = post_debug_snap;
            final_debug_ready = 1u;
        }

        if (post_read_ok && post_snap.valid && now_ms >= post_snap.tick_ms) {
            have_last_control_snapshot = 1u;
            last_control_seq = post_snap.seq;
            last_control_tick_ms = post_snap.tick_ms;
            last_control_age_ms = now_ms - post_snap.tick_ms;
            last_control_row = post_snap.abs_row;
            last_control_col = post_snap.abs_col;
        }

        if (post_read_ok && post_snap.valid &&
            post_snap.seq > ref_seq &&
            post_snap.seq != last_sample_seq) {
            if (now_ms < post_snap.tick_ms ||
                (now_ms - post_snap.tick_ms) > ABS_FRESHNESS_MAX_MS) {
                stale_reject_count++;
                freshness_stale_reject_count++;
                last_stale_due_to_freshness = 1u;
                last_stale_abs_row = post_snap.abs_row;
                last_stale_abs_col = post_snap.abs_col;
                last_sample_seq = post_snap.seq;
                LOG_I("[VIS_GUIDE] seg%d post-check reject committed seq=%u stale_frame age=%u ref=%u abs=(%d,%d)\n",
                           current_segment_index,
                           (unsigned int)post_snap.seq,
                           (unsigned int)((now_ms >= post_snap.tick_ms) ? (now_ms - post_snap.tick_ms) : 0u),
                           (unsigned int)ref_seq,
                           (int)(post_snap.abs_row * 100.0f + 0.5f),
                           (int)(post_snap.abs_col * 100.0f + 0.5f));
                rt_thread_mdelay(VIS_GUIDE_POSTCHECK_SAMPLE_DELAY_MS);
                continue;
            }
            float diff_row = fabsf(post_snap.abs_row - tgt_row_f);
            float diff_col = fabsf(post_snap.abs_col - tgt_col_f);
            float jump_row = base_valid ? fabsf(post_snap.abs_row - base_abs_row) : 0.0f;
            float jump_col = base_valid ? fabsf(post_snap.abs_col - base_abs_col) : 0.0f;
            float cluster_row = have_last_accepted ? fabsf(post_snap.abs_row - last_abs_row) : 0.0f;
            float cluster_col = have_last_accepted ? fabsf(post_snap.abs_col - last_abs_col) : 0.0f;
            float observer_row = fabsf(post_snap.abs_row - observer_row_grid);
            float observer_col = fabsf(post_snap.abs_col - observer_col_grid);
            char diff_row_buf[12];
            char diff_col_buf[12];
            char jump_row_buf[12];
            char jump_col_buf[12];
            char cluster_row_buf[12];
            char cluster_col_buf[12];
            char obs_row_buf[12];
            char obs_col_buf[12];

            motion_debug_format_float_x100(diff_row_buf, sizeof(diff_row_buf), diff_row);
            motion_debug_format_float_x100(diff_col_buf, sizeof(diff_col_buf), diff_col);
            motion_debug_format_float_x100(jump_row_buf, sizeof(jump_row_buf), jump_row);
            motion_debug_format_float_x100(jump_col_buf, sizeof(jump_col_buf), jump_col);
            motion_debug_format_float_x100(cluster_row_buf, sizeof(cluster_row_buf), cluster_row);
            motion_debug_format_float_x100(cluster_col_buf, sizeof(cluster_col_buf), cluster_col);
            motion_debug_format_float_x100(obs_row_buf, sizeof(obs_row_buf), observer_row);
            motion_debug_format_float_x100(obs_col_buf, sizeof(obs_col_buf), observer_col);

            snapshot_ready = 1u;

            if ((observer_pose_now && observer_pose_now->valid) &&
                (observer_row > VIS_GUIDE_POSTCHECK_OBSERVER_MAX_GRID ||
                 observer_col > VIS_GUIDE_POSTCHECK_OBSERVER_MAX_GRID)) {
                stale_reject_count++;
                observer_reject_count++;
                last_stale_due_to_freshness = 0u;
                last_stale_abs_row = post_snap.abs_row;
                last_stale_abs_col = post_snap.abs_col;
                last_sample_seq = post_snap.seq;
                LOG_I("[VIS_GUIDE] seg%d post-check reject seq=%u stale abs=(%d,%d) obs=(%d,%d) d=(%s,%s)\n",
                           current_segment_index,
                           (unsigned int)post_snap.seq,
                           (int)(post_snap.abs_row * 100.0f + 0.5f),
                           (int)(post_snap.abs_col * 100.0f + 0.5f),
                           (int)(observer_row_grid * 100.0f + 0.5f),
                           (int)(observer_col_grid * 100.0f + 0.5f),
                           obs_row_buf,
                           obs_col_buf);
                {
                    rt_base_t level = rt_hw_interrupt_disable();
                    visual_guide_debug_update_status_locked(VISUAL_GUIDE_REVIEW_STALE_ABS,
                                                            1u,
                                                            0u,
                                                            (uint8_t)current_segment_index,
                                                            (uint8_t)(current_segment_index + 1),
                                                            diff_row,
                                                            diff_col,
                                                            post_snap.abs_row,
                                                            post_snap.abs_col,
                                                            0u,
                                                            stale_reject_count,
                                                            target_row_1based,
                                                            target_col_1based,
                                                            ref_seq,
                                                            post_snap.seq);
                    rt_hw_interrupt_enable(level);
                }
                rt_thread_mdelay(VIS_GUIDE_POSTCHECK_SAMPLE_DELAY_MS);
                continue;
            }

            if (base_valid &&
                (jump_row > VIS_GUIDE_POSTCHECK_JUMP_MAX_GRID ||
                 jump_col > VIS_GUIDE_POSTCHECK_JUMP_MAX_GRID) &&
                (!observer_pose_now || !observer_pose_now->valid)) {
                LOG_I("[VIS_GUIDE] seg%d post-check reject seq=%u jump(no_obs) target=(%d,%d) base=(%d,%d) abs=(%d,%d) jump=(%s,%s)\n",
                           current_segment_index,
                           (unsigned int)post_snap.seq,
                           target_row_display,
                           target_col_display,
                           (int)(base_abs_row * 100.0f + 0.5f),
                           (int)(base_abs_col * 100.0f + 0.5f),
                           (int)(post_snap.abs_row * 100.0f + 0.5f),
                           (int)(post_snap.abs_col * 100.0f + 0.5f),
                           jump_row_buf,
                           jump_col_buf);
                last_sample_seq = post_snap.seq;
                rt_thread_mdelay(VIS_GUIDE_POSTCHECK_SAMPLE_DELAY_MS);
                continue;
            }

            if (base_valid &&
                (jump_row > VIS_GUIDE_POSTCHECK_JUMP_MAX_GRID ||
                 jump_col > VIS_GUIDE_POSTCHECK_JUMP_MAX_GRID) &&
                (observer_pose_now && observer_pose_now->valid) &&
                (observer_row > (VIS_GUIDE_POSTCHECK_OBSERVER_MAX_GRID * 1.8f) ||   // [P0-fix-5 三次放宽] base 4.80 grid (28.8cm), outlier 阈值 = 8.64 grid (51.8cm)
                 observer_col > (VIS_GUIDE_POSTCHECK_OBSERVER_MAX_GRID * 1.8f))) {
                LOG_I("[VIS_GUIDE] seg%d post-check reject seq=%u jump(outlier) base=(%d,%d) abs=(%d,%d) jump=(%s,%s) obs=(%s,%s)\n",
                           current_segment_index,
                           (unsigned int)post_snap.seq,
                           (int)(base_abs_row * 100.0f + 0.5f),
                           (int)(base_abs_col * 100.0f + 0.5f),
                           (int)(post_snap.abs_row * 100.0f + 0.5f),
                           (int)(post_snap.abs_col * 100.0f + 0.5f),
                           jump_row_buf,
                           jump_col_buf,
                           obs_row_buf,
                           obs_col_buf);
                last_sample_seq = post_snap.seq;
                rt_thread_mdelay(VIS_GUIDE_POSTCHECK_SAMPLE_DELAY_MS);
                continue;
            }

            if (have_last_accepted &&
                (cluster_row > VIS_GUIDE_POSTCHECK_CLUSTER_MAX_GRID ||
                 cluster_col > VIS_GUIDE_POSTCHECK_CLUSTER_MAX_GRID)) {
                LOG_I("[VIS_GUIDE] seg%d post-check reject seq=%u cluster abs=(%d,%d) prev=(%d,%d) d=(%s,%s)\n",
                           current_segment_index,
                           (unsigned int)post_snap.seq,
                           (int)(post_snap.abs_row * 100.0f + 0.5f),
                           (int)(post_snap.abs_col * 100.0f + 0.5f),
                           (int)(last_abs_row * 100.0f + 0.5f),
                           (int)(last_abs_col * 100.0f + 0.5f),
                           cluster_row_buf,
                           cluster_col_buf);
                last_sample_seq = post_snap.seq;
                rt_thread_mdelay(VIS_GUIDE_POSTCHECK_SAMPLE_DELAY_MS);
                continue;
            }

            last_sample_seq = post_snap.seq;
            last_abs_row = post_snap.abs_row;
            last_abs_col = post_snap.abs_col;
            have_last_accepted = 1u;

            if (post_diff_row) {
                *post_diff_row = diff_row;
            }
            if (post_diff_col) {
                *post_diff_col = diff_col;
            }
            if (post_valid) {
                *post_valid = 1u;
            }

            if (stable_start_ms == 0u) {
                stable_start_ms = now_ms;
                LOG_I("[VIS_GUIDE] seg%d post-check accept first seq=%u after ref=%u target=(%d,%d) abs=(%d,%d)\n",
                           current_segment_index,
                           (unsigned int)post_snap.seq,
                           (unsigned int)ref_seq,
                           target_row_display,
                           target_col_display,
                           (int)(post_snap.abs_row * 100.0f + 0.5f),
                           (int)(post_snap.abs_col * 100.0f + 0.5f));
            }

            total_samples++;
            if (diff_row <= VISUAL_GRID_ARRIVAL_THRESHOLD &&
                diff_col <= VISUAL_GRID_ARRIVAL_THRESHOLD) {
                consecutive_hits++;
            } else {
                consecutive_hits = 0u;
            }

            LOG_I("[VIS_GUIDE] seg%d post-check sample%u seq=%u diff=(%s,%s) hits=%u/%u\n",
                       current_segment_index,
                       (unsigned int)total_samples,
                       (unsigned int)post_snap.seq,
                       diff_row_buf,
                       diff_col_buf,
                       (unsigned int)consecutive_hits,
                       (unsigned int)VIS_GUIDE_POSTCHECK_REQUIRED_HITS);

            {
                rt_base_t level = rt_hw_interrupt_disable();
                visual_guide_debug_update_status_locked(VISUAL_GUIDE_REVIEW_STABLE_WINDOW,
                                                        1u,
                                                        0u,
                                                        (uint8_t)current_segment_index,
                                                        (uint8_t)(current_segment_index + 1),
                                                        diff_row,
                                                        diff_col,
                                                        post_snap.abs_row,
                                                        post_snap.abs_col,
                                                        consecutive_hits,
                                                        total_samples,
                                                        target_row_1based,
                                                        target_col_1based,
                                                        ref_seq,
                                                        post_snap.seq);
                rt_hw_interrupt_enable(level);
            }

            if (consecutive_hits >= VIS_GUIDE_POSTCHECK_REQUIRED_HITS) {
                reached = 1u;
                break;
            }
        }

        if (stable_start_ms == 0u) {
            if ((now_ms - wait_start_ms) >= VIS_GUIDE_POSTCHECK_WAIT_NEW_FRAME_MS) {
                LOG_I("[VIS_GUIDE] seg%d post-check wait new committed ABS timeout ref=%u ctrl_last=%u age=%u tick=%u\n",
                           current_segment_index,
                           (unsigned int)ref_seq,
                           (unsigned int)last_control_seq,
                           (unsigned int)last_control_age_ms,
                           (unsigned int)last_control_tick_ms);
                break;
            }
        } else {
            if (total_samples >= VIS_GUIDE_POSTCHECK_MAX_SAMPLES ||
                (now_ms - stable_start_ms) >= VIS_GUIDE_POSTCHECK_STABLE_WINDOW_MS) {
                break;
            }
        }

        if (!snapshot_ready) {
            rt_thread_mdelay(VIS_GUIDE_POSTCHECK_SAMPLE_DELAY_MS);
        }
    }

    if (reached) {
        final_state = VISUAL_GUIDE_REVIEW_REACHED;
    } else if (total_samples > 0u) {
        final_state = VISUAL_GUIDE_REVIEW_DENIED;
    } else if (stale_reject_count > 0u) {
        final_state = VISUAL_GUIDE_REVIEW_STALE_ABS;
    } else if (stable_start_ms == 0u) {
        final_state = VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME;
    } else {
        final_state = VISUAL_GUIDE_REVIEW_STABLE_WINDOW;
    }

    {
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_debug_update_status_locked(final_state,
                                                (final_state == VISUAL_GUIDE_REVIEW_STALE_ABS) ? 1u : (post_valid ? *post_valid : 0u),
                                                0u,
                                                (uint8_t)current_segment_index,
                                                (uint8_t)(current_segment_index + 1),
                                                post_diff_row ? *post_diff_row : 0.0f,
                                                post_diff_col ? *post_diff_col : 0.0f,
                                                (final_state == VISUAL_GUIDE_REVIEW_STALE_ABS) ? last_stale_abs_row : ((post_valid && *post_valid) ? last_abs_row : 0.0f),
                                                (final_state == VISUAL_GUIDE_REVIEW_STALE_ABS) ? last_stale_abs_col : ((post_valid && *post_valid) ? last_abs_col : 0.0f),
                                                consecutive_hits,
                                                (final_state == VISUAL_GUIDE_REVIEW_STALE_ABS) ? stale_reject_count : total_samples,
                                                target_row_1based,
                                                target_col_1based,
                                                ref_seq,
                                                last_sample_seq);
        rt_hw_interrupt_enable(level);
    }

    if (final_state == VISUAL_GUIDE_REVIEW_STALE_ABS) {
        char abs_row_buf[12];
        char abs_col_buf[12];
        char obs_row_buf[12];
        char obs_col_buf[12];
        motion_debug_format_float_x100(abs_row_buf, sizeof(abs_row_buf), last_stale_abs_row);
        motion_debug_format_float_x100(abs_col_buf, sizeof(abs_col_buf), last_stale_abs_col);
        motion_debug_format_float_x100(obs_row_buf, sizeof(obs_row_buf), observer_row_grid);
        motion_debug_format_float_x100(obs_col_buf, sizeof(obs_col_buf), observer_col_grid);
        LOG_I("[VIS_GUIDE] seg%d stable review result=STALE_ABS target=(%d,%d) abs=(%s,%s) obs=(%s,%s) stale=%u seq=%u->%u\n",
                   current_segment_index,
                   target_row_display,
                   target_col_display,
                   abs_row_buf,
                   abs_col_buf,
                   obs_row_buf,
                   obs_col_buf,
                   (unsigned int)stale_reject_count,
                   (unsigned int)ref_seq,
                   (unsigned int)last_sample_seq);
        LOG_I("[VIS_GUIDE] seg%d stale detail source=%s freshness=%u observer=%u ctrl_last=%u age=%u\n",
                   current_segment_index,
                   last_stale_due_to_freshness ? "freshness" : "observer",
                   (unsigned int)freshness_stale_reject_count,
                   (unsigned int)observer_reject_count,
                   (unsigned int)last_control_seq,
                   (unsigned int)last_control_age_ms);
    } else if (post_valid && *post_valid) {
        char abs_row_buf[12];
        char abs_col_buf[12];
        char diff_row_buf[12];
        char diff_col_buf[12];

        motion_debug_format_float_x100(abs_row_buf, sizeof(abs_row_buf), last_abs_row);
        motion_debug_format_float_x100(abs_col_buf, sizeof(abs_col_buf), last_abs_col);
        motion_debug_format_float_x100(diff_row_buf, sizeof(diff_row_buf), post_diff_row ? *post_diff_row : 0.0f);
        motion_debug_format_float_x100(diff_col_buf, sizeof(diff_col_buf), post_diff_col ? *post_diff_col : 0.0f);
        LOG_I("[VIS_GUIDE] seg%d stable review result=%s target=(%d,%d) abs=(%s,%s) diff=(%s,%s) hits=%u/%u seq=%u->%u\n",
                   current_segment_index,
                   final_state == VISUAL_GUIDE_REVIEW_REACHED ? "REACHED" : "NOT_REACHED",
                   target_row_display,
                   target_col_display,
                   abs_row_buf,
                   abs_col_buf,
                   diff_row_buf,
                   diff_col_buf,
                   (unsigned int)consecutive_hits,
                   (unsigned int)total_samples,
                   (unsigned int)ref_seq,
                   (unsigned int)last_sample_seq);
    } else {
        char diff_row_buf[12];
        char diff_col_buf[12];

        motion_debug_format_float_x100(diff_row_buf, sizeof(diff_row_buf), post_diff_row ? *post_diff_row : 0.0f);
        motion_debug_format_float_x100(diff_col_buf, sizeof(diff_col_buf), post_diff_col ? *post_diff_col : 0.0f);
        LOG_I("[VIS_GUIDE] seg%d stable review result=%s target=(%d,%d) abs=(invalid) diff=(%s,%s) hits=%u/%u seq=%u->%u ctrl_last=%u age=%u\n",
                   current_segment_index,
                   final_state == VISUAL_GUIDE_REVIEW_REACHED ? "REACHED" : "NO_NEW_FRAME",
                   target_row_display,
                   target_col_display,
                   diff_row_buf,
                   diff_col_buf,
                   (unsigned int)consecutive_hits,
                   (unsigned int)total_samples,
                   (unsigned int)ref_seq,
                   (unsigned int)last_sample_seq,
                   (unsigned int)last_control_seq,
                   (unsigned int)last_control_age_ms);
    }

    if (final_state != VISUAL_GUIDE_REVIEW_REACHED && final_debug_ready) {
        LOG_I("[VIS_GUIDE] seg%d debug tail seq=%u parse_ok=%u fail=%u raw=%s\n",
                   current_segment_index,
                   (unsigned int)final_debug_snap.seq,
                   (unsigned int)final_debug_snap.parse_ok,
                   (unsigned int)final_debug_snap.parse_fail_count,
                   final_debug_snap.raw_line);
    }

    return final_state;
}

void move_set_segment_preview(const MoveSegmentPreview *preview)
{
    rt_base_t level = rt_hw_interrupt_disable();

    if (preview) {
        s_move_segment_preview = *preview;
    } else {
        s_move_segment_preview.next_dir = '\0';
        s_move_segment_preview.allow_corner_keep_speed = 0u;
    }

    rt_hw_interrupt_enable(level);
}

void move_clear_segment_preview(void)
{
    MoveSegmentPreview preview = {'\0', 0u};
    move_set_segment_preview(&preview);
}


static void move_visual_lock_window_reset(MoveVisualLockWindow *window,
                                          uint32_t tick_ms,
                                          const ObserverPose *pose)
{
    if (!window || !pose) {
        return;
    }

    window->start_tick_ms = tick_ms;
    window->last_applied_seq = visual_debug_get_last_applied_seq();
    window->new_applied_frames = 0u;
    window->start_x_cm = pose->x_cm;
    window->start_y_cm = pose->y_cm;
    window->active = 1u;
}

static int visual_send_target_command(const char* prefix, int target_row, int target_col)
{
    char cmd[32];

    if (!prefix || target_row < 0 || target_col < 0) {
        return -1;
    }

    snprintf(cmd, sizeof(cmd), "%s:%d,%d\n", prefix, target_row, target_col);
    uart_putstr(USART_8, (const int8*)cmd);
    return 0;
}

int visual_track_target_start(int target_row, int target_col)
{
    if (g_visual_target_tracking_switch_state != VISUAL_TARGET_TRACKING_ENABLED) {
        return -1;
    }

    if (target_row < 0 || target_col < 0) {
        return -1;
    }

    if (s_visual_protocol_mode == VISUAL_TARGET_PROTOCOL_TRACK &&
        s_visual_target_row == target_row &&
        s_visual_target_col == target_col) {
        return 0;
    }

    s_visual_target_row = target_row;
    s_visual_target_col = target_col;
    s_visual_debug_target_row = target_row;
    s_visual_debug_target_col = target_col;
    s_visual_accept_seq_floor = openmv_car_update_seq + 1u;
    s_last_live_visual_seq = 0;
    reset_visual_vec_filter_for_target_locked(target_row, target_col);
    s_visual_hold_mode = 0;
    s_visual_protocol_mode = VISUAL_TARGET_PROTOCOL_TRACK;
    return visual_send_target_command("TRACK", target_row, target_col) == 0 ? 1 : -1;
}

void visual_clear_target(void)
{
    if (s_visual_protocol_mode == VISUAL_TARGET_PROTOCOL_IDLE &&
        s_visual_target_row < 0 && s_visual_target_col < 0 &&
        s_visual_debug_target_row < 0 && s_visual_debug_target_col < 0) {
        return;
    }

    uart_putstr(USART_8, (const int8*)"CLEAR_TARGET\n");
    reset_visual_tracking_session_locked();
}

int visual_check_target_once(int target_row, int target_col)
{
    if (!VISUAL_CHECK_PROTOCOL_ENABLED) {
        s_visual_protocol_mode = VISUAL_TARGET_PROTOCOL_IDLE;
        s_visual_debug_target_row = -1;
        s_visual_debug_target_col = -1;
        return -2;
    }

    if (g_visual_target_tracking_switch_state != VISUAL_TARGET_TRACKING_ENABLED) {
        return -1;
    }

    if (target_row < 0 || target_col < 0) {
        return -1;
    }

    s_visual_debug_target_row = target_row;
    s_visual_debug_target_col = target_col;
    s_visual_protocol_mode = VISUAL_TARGET_PROTOCOL_CHECK;
    return visual_send_target_command("CHECK", target_row, target_col);
}

uint8_t visual_debug_is_hold_mode(void)
{
    return s_visual_hold_mode;
}

int visual_debug_get_target_row(void)
{
    return s_visual_debug_target_row;
}

int visual_debug_get_target_col(void)
{
    return s_visual_debug_target_col;
}

const char* visual_debug_get_protocol_name(void)
{
    return visual_protocol_name_from_value(s_visual_protocol_mode);
}

uint32_t visual_debug_get_accept_seq_floor(void)
{
    return s_visual_accept_seq_floor;
}

uint32_t visual_debug_get_last_applied_seq(void)
{
    return s_last_live_visual_seq;
}

uint8_t visual_global_debug_get_status(uint32_t *rx_seq, uint32_t *applied_seq, uint32_t *age_ms, float *conf)
{
    LiveGlobalSnapshot snapshot;
    uint32_t now_tick_ms = rt_tick_get();
    uint32_t local_rx_seq = openmv_abs_update_seq;
    uint32_t local_applied_seq = s_last_live_global_seq;
    uint32_t local_tick_ms = 0u;
    uint32_t local_age_ms = 0u;
    float local_conf = 0.0f;
    uint8_t valid = 0u;
    uint8_t has_snapshot = 0u;

    memset(&snapshot, 0, sizeof(snapshot));

    if (read_live_global_snapshot(&snapshot)) {
        has_snapshot = 1u;
        local_rx_seq = snapshot.seq;
        local_tick_ms = snapshot.tick_ms;
        local_conf = snapshot.conf;
    }

    if (now_tick_ms >= local_tick_ms) {
        local_age_ms = now_tick_ms - local_tick_ms;
    }

    if (rx_seq) {
        *rx_seq = local_rx_seq;
    }
    if (applied_seq) {
        *applied_seq = local_applied_seq;
    }
    if (age_ms) {
        *age_ms = local_age_ms;
    }
    if (conf) {
        *conf = local_conf;
    }

    if (has_snapshot &&
        local_rx_seq != 0u &&
        snapshot.row > 0.0f &&
        snapshot.col > 0.0f &&
        local_conf >= VISUAL_GLOBAL_LIVE_MIN_CONFIDENCE &&
        local_age_ms <= VISUAL_GLOBAL_LIVE_MAX_AGE_MS) {
        valid = 1u;
    }

    return valid;
}

static int read_live_track_snapshot(LiveTrackSnapshot *snapshot)
{
    uint32_t seq_begin = 0u;
    uint32_t seq_end = 0u;

    if (!snapshot) {
        return 0;
    }

    seq_begin = openmv_car_update_seq;
    if (seq_begin == 0u || (seq_begin & 0x1u) != 0u) {
        return 0;
    }

    snapshot->seq = seq_begin;
    snapshot->tick_ms = openmv_car_update_tick_ms;
    snapshot->row = openmv_car_row;
    snapshot->col = openmv_car_col;
    snapshot->dr = openmv_car_dr;
    snapshot->dc = openmv_car_dc;
    snapshot->target_row = openmv_car_target_row;
    snapshot->target_col = openmv_car_target_col;
    snapshot->dt_ms = openmv_frame_dt_ms;

    seq_end = openmv_car_update_seq;
    if (seq_begin != seq_end || (seq_end & 0x1u) != 0u) {
        return 0;
    }

    snapshot->seq = seq_end;
    return 1;
}

static int read_live_global_snapshot(LiveGlobalSnapshot *snapshot)
{
    uint32_t seq_begin = 0u;
    uint32_t seq_end = 0u;

    if (!snapshot) {
        return 0;
    }

    seq_begin = openmv_abs_update_seq;
    if (seq_begin == 0u || (seq_begin & 0x1u) != 0u) {
        return 0;
    }

    snapshot->seq = seq_begin;
    snapshot->tick_ms = openmv_abs_update_tick_ms;
    snapshot->row = openmv_abs_row;
    snapshot->col = openmv_abs_col;
    snapshot->car_row = openmv_abs_car_row;
    snapshot->car_col = openmv_abs_car_col;
    snapshot->dt_ms = openmv_abs_dt_ms;
    snapshot->conf = openmv_abs_conf;

    seq_end = openmv_abs_update_seq;
    if (seq_begin != seq_end || (seq_end & 0x1u) != 0u) {
        return 0;
    }

    snapshot->seq = seq_end;
    return 1;
}

static void visual_finish_check_debug(void)
{
    if (s_visual_protocol_mode == VISUAL_TARGET_PROTOCOL_CHECK) {
        s_visual_protocol_mode = VISUAL_TARGET_PROTOCOL_IDLE;
        s_visual_debug_target_row = -1;
        s_visual_debug_target_col = -1;
    }
}

// 这里只负责“立刻停住并撤销校准态”，不做位置提交。
static void abort_pose_calibration_locked(void)
{
    joystick_vel.vx = 0.0f;
    joystick_vel.vy = 0.0f;
    joystick_vel.omega = 0.0f;
    g_is_calibrating = false;
}

static void pose_observer_publish_locked(void)
{
    if (POSE_OBSERVER_ENABLED) {
        observer_pose = g_pose_observer.pose_now;
#if !FOLLOWER_AS_ODOM_CURRENT
        // 默认: observer_pose 反向写 current_position (4 主动轮解算来源)
        // [follower-as-odom 2026-06-03] 新路径: 从动轮积分直接喂 current_position,
        //   observer_pose 不再覆盖, 位置环读到的就是从动轮实测积分.
        current_position.x = observer_pose.x_cm;
        current_position.y = observer_pose.y_cm;
#endif
    }
}

static uint8_t request_visual_tracking_target_if_needed(int target_row, int target_col)
{
    return visual_track_target_start(target_row, target_col) > 0 ? 1 : 0;
}

static float clamp_visual_measurement_confidence(float confidence)
{
    return func_limit_ab(confidence, VISUAL_MEAS_MIN_CONFIDENCE, VISUAL_MEAS_MAX_CONFIDENCE);
}

typedef struct {
    uint16_t effective_delay_ms;
    float effective_confidence;
    float max_correction_cm;
} VisualMeasurementPolicy;

static int resolve_visual_measurement_policy(const VisionPoseMeasurement *meas, VisualMeasurementPolicy *policy)
{
    if (!meas || !policy) {
        return 0;
    }

    memset(policy, 0, sizeof(*policy));
    policy->effective_delay_ms = meas->delay_ms;
    policy->effective_confidence = clamp_visual_measurement_confidence(meas->confidence);

    switch ((VisionMeasurementType)meas->measurement_type) {
    case VISION_MEAS_TYPE_TRACK_TARGET_VEC:
        if (meas->source_type != VISION_MEAS_SOURCE_VISUAL_REL_TARGET) {
            return 0;
        }
        policy->max_correction_cm = VISUAL_TRACK_MAX_CORRECTION_CM;
        return 1;

    case VISION_MEAS_TYPE_GLOBAL_GRID:
        if (meas->source_type != VISION_MEAS_SOURCE_VISUAL_ABS_GRID &&
            meas->source_type != VISION_MEAS_SOURCE_MANUAL_RESET) {
            return 0;
        }
        policy->max_correction_cm = VISUAL_GLOBAL_MAX_CORRECTION_CM;
        return 1;

    case VISION_MEAS_TYPE_NONE:
    default:
        return 0;
    }
}

static int apply_visual_measurement(VisionPoseMeasurement *meas)
{
    if (!meas || !meas->valid) {
        return 0;
    }

    meas->confidence = clamp_visual_measurement_confidence(meas->confidence);
    return pose_observer_apply_vision(meas);
}

static int pose_observer_ingest_track_measurement(int target_row, int target_col,
                                                  uint32_t now_tick_ms,
                                                  VisionPoseMeasurement *applied_meas,
                                                  uint32_t *applied_seq)
{
    LiveTrackSnapshot snapshot;
    VisionPoseMeasurement meas;
    float filtered_err_row = 0.0f;
    float filtered_err_col = 0.0f;

    if (g_visual_target_tracking_switch_state != VISUAL_TARGET_TRACKING_ENABLED ||
        !POSE_OBSERVER_ENABLED ||
        g_is_calibrating || target_row < 0 || target_col < 0) {
        return 0;
    }

    // 目标一旦切换，当前轮直接丢弃，确保只消费新目标生效后的视觉帧。
    if (request_visual_tracking_target_if_needed(target_row, target_col)) {
        return 0;
    }

    if (!read_live_track_snapshot(&snapshot)) {
        return 0;
    }

    if (snapshot.seq == 0u || snapshot.seq == s_last_live_visual_seq) {
        return 0;
    }

    if (snapshot.seq < s_visual_accept_seq_floor) {
        return 0;
    }

    if (now_tick_ms < snapshot.tick_ms || (now_tick_ms - snapshot.tick_ms) > 250u) {
        return 0;
    }

    // 只接受显式标注为当前目标的视觉帧。旧协议或非目标帧直接跳过。
    if (snapshot.target_row != target_row || snapshot.target_col != target_col) {
        return 0;
    }

    if (!visual_vec_filter_update(target_row, target_col, snapshot.seq, snapshot.dt_ms,
                                  snapshot.dr, snapshot.dc) ||
        !visual_vec_filter_get(target_row, target_col, &filtered_err_row, &filtered_err_col)) {
        return 0;
    }

    if (build_vision_measurement_from_vec(&meas, filtered_err_row, filtered_err_col, target_row, target_col, snapshot.tick_ms) &&
        apply_visual_measurement(&meas)) {
        s_last_live_visual_seq = snapshot.seq;
        if (applied_meas) {
            *applied_meas = meas;
        }
        if (applied_seq) {
            *applied_seq = snapshot.seq;
        }
        return 1;
    }

    return 0;
}

static void try_apply_live_visual_update(int target_row, int target_col, uint32_t now_tick_ms)
{
#if VISUAL_TRACK_CORRECTION_ENABLED
    pose_observer_ingest_track_measurement(target_row, target_col, now_tick_ms, NULL, NULL);
#else
    (void)target_row; (void)target_col; (void)now_tick_ms;
#endif
}

static int try_collect_track_measurement_error(int target_row, int target_col,
                                               uint32_t now_tick_ms,
                                               uint32_t min_visual_seq,
                                               uint32_t *last_visual_seq,
                                               uint32_t *last_visual_tick_ms,
                                               uint32_t *visual_seq,
                                               float *filtered_err_row,
                                               float *filtered_err_col)
{
    LiveTrackSnapshot snapshot;

    if (!last_visual_seq || !last_visual_tick_ms || !visual_seq ||
        !filtered_err_row || !filtered_err_col) {
        return 0;
    }

    if (!read_live_track_snapshot(&snapshot)) {
        return 0;
    }

    if (snapshot.seq >= min_visual_seq && snapshot.seq != *last_visual_seq) {
        *last_visual_seq = snapshot.seq;
        *last_visual_tick_ms = snapshot.tick_ms;
        visual_vec_filter_update(target_row, target_col, snapshot.seq, snapshot.dt_ms,
                                 snapshot.dr, snapshot.dc);
    }

    if (now_tick_ms < *last_visual_tick_ms || (now_tick_ms - *last_visual_tick_ms) > 250u) {
        return 0;
    }

    if (snapshot.target_row != target_row || snapshot.target_col != target_col) {
        return 0;
    }

    if (!visual_vec_filter_get(target_row, target_col, filtered_err_row, filtered_err_col)) {
        return 0;
    }

    *visual_seq = snapshot.seq;
    return 1;
}

static void pose_observer_seed_locked(float x_cm, float y_cm, float theta_deg, uint32_t tick_ms)
{
    memset(&g_pose_observer, 0, sizeof(g_pose_observer));
    g_pose_observer.visual_delay_ms_default = VISUAL_DELAY_MS;
    g_pose_observer.history_dt_ms = (uint16_t)(CONTROL_LOOP_DT * 1000.0f);
    if (g_pose_observer.history_dt_ms == 0) {
        g_pose_observer.history_dt_ms = 5;
    }

    g_pose_observer.pose_now.x_cm = x_cm;
    g_pose_observer.pose_now.y_cm = y_cm;
    g_pose_observer.pose_now.theta_deg = wrap_angle_deg(theta_deg);
    g_pose_observer.pose_now.vx_body_cmps = 0.0f;
    g_pose_observer.pose_now.vy_body_cmps = 0.0f;
    g_pose_observer.pose_now.tick_ms = tick_ms;
    g_pose_observer.pose_now.valid = 1;

    g_pose_observer.history[0].x_cm = x_cm;
    g_pose_observer.history[0].y_cm = y_cm;
    g_pose_observer.history[0].theta_deg = wrap_angle_deg(theta_deg);
    g_pose_observer.history[0].vx_body_cmps = 0.0f;
    g_pose_observer.history[0].vy_body_cmps = 0.0f;
    g_pose_observer.history[0].tick_ms = tick_ms;
    g_pose_observer.history_head = 0;
    g_pose_observer.history_size = 1;
    g_pose_observer.initialized = 1;
    pose_observer_publish_locked();
}

void set_pose_observer_enabled(uint8_t enable)
{
    // Compile-time switch: POSE_OBSERVER_ENABLED is fixed at build time.
    // Runtime toggling disabled. Rebuild with different macro value to change.
    (void)enable;
}

uint8_t is_pose_observer_enabled(void)
{
    return (uint8_t)(POSE_OBSERVER_ENABLED);
}

void set_visual_target_tracking_enabled(uint8_t enable)
{
    rt_base_t level = rt_hw_interrupt_disable();
    VisualTargetTrackingSwitchState next_state = enable ? VISUAL_TARGET_TRACKING_ENABLED : VISUAL_TARGET_TRACKING_DISABLED;
    int need_clear = 0;

    if (g_visual_target_tracking_switch_state == next_state) {
        rt_hw_interrupt_enable(level);
        return;
    }

    if (next_state == VISUAL_TARGET_TRACKING_DISABLED) {
        need_clear = (s_visual_protocol_mode != VISUAL_TARGET_PROTOCOL_IDLE ||
                      s_visual_target_row >= 0 || s_visual_target_col >= 0 ||
                      s_visual_debug_target_row >= 0 || s_visual_debug_target_col >= 0);
        reset_visual_tracking_session_locked();
    }

    g_visual_target_tracking_switch_state = next_state;
    rt_hw_interrupt_enable(level);

    if (need_clear) {
        uart_putstr(USART_8, (const int8*)"CLEAR_TARGET\n");
    }
}

uint8_t is_visual_target_tracking_enabled(void)
{
    return (uint8_t)(g_visual_target_tracking_switch_state == VISUAL_TARGET_TRACKING_ENABLED);
}

void set_move_target_visual_ab_enabled(uint8_t enable)
{
    MoveTargetVisualABSwitchState next_state = enable ? MOVE_TARGET_VISUAL_AB_ENABLED : MOVE_TARGET_VISUAL_AB_DISABLED;
    if (g_move_target_visual_ab_switch_state == next_state) {
        return;
    }

    g_move_target_visual_ab_switch_state = next_state;
    LOG_I("[MOVE AB] target_visual=%s\n",
               next_state == MOVE_TARGET_VISUAL_AB_ENABLED ? "ON" : "OFF");
}

uint8_t is_move_target_visual_ab_enabled(void)
{
    return (uint8_t)(g_move_target_visual_ab_switch_state == MOVE_TARGET_VISUAL_AB_ENABLED);
}

static int pose_observer_find_history_index_locked(const PoseObserver *obs, uint32_t target_tick_ms)
{
    if (!obs || !obs->initialized || obs->history_size == 0) {
        return -1;
    }

    int best_index = -1;
    uint32_t best_diff = 0xFFFFFFFFu;
    const int history_capacity = (int)(sizeof(obs->history) / sizeof(obs->history[0]));
    int oldest = (obs->history_head + history_capacity - obs->history_size + 1) % history_capacity;
    uint32_t oldest_tick = obs->history[oldest].tick_ms;
    uint32_t newest_tick = obs->history[obs->history_head].tick_ms;

    if (target_tick_ms < oldest_tick || target_tick_ms > newest_tick) {
        return -1;
    }

    for (int i = 0; i < obs->history_size; ++i) {
        int index = (oldest + i) % history_capacity;
        uint32_t tick = obs->history[index].tick_ms;
        uint32_t diff = (tick > target_tick_ms) ? (tick - target_tick_ms) : (target_tick_ms - tick);
        if (diff < best_diff) {
            best_diff = diff;
            best_index = index;
        }
    }

    if (best_index >= 0 && best_diff > (obs->history_dt_ms * 2u)) {
        return -1;
    }

    return best_index;
}

static void pose_observer_replay_from_locked(PoseObserver *obs, uint16_t start_index)
{
    if (!obs || !obs->initialized || obs->history_size == 0) {
        return;
    }

    const uint16_t history_capacity = (uint16_t)(sizeof(obs->history) / sizeof(obs->history[0]));
    uint16_t prev = start_index;
    uint16_t index = (uint16_t)((start_index + 1u) % history_capacity);

    while (index != (uint16_t)((obs->history_head + 1u) % history_capacity)) {
        PoseHistoryNode *prev_node = &obs->history[prev];
        PoseHistoryNode *node = &obs->history[index];
        uint32_t dt_ms = (node->tick_ms > prev_node->tick_ms) ? (node->tick_ms - prev_node->tick_ms) : obs->history_dt_ms;

        node->x_cm = prev_node->x_cm;
        node->y_cm = prev_node->y_cm;
        observer_integrate_xy(&node->x_cm, &node->y_cm, node->vx_body_cmps, node->vy_body_cmps, node->theta_deg, (float)dt_ms / 1000.0f);

        prev = index;
        index = (uint16_t)((index + 1u) % history_capacity);
    }

    obs->pose_now.x_cm = obs->history[obs->history_head].x_cm;
    obs->pose_now.y_cm = obs->history[obs->history_head].y_cm;
    obs->pose_now.theta_deg = obs->history[obs->history_head].theta_deg;
    obs->pose_now.vx_body_cmps = obs->history[obs->history_head].vx_body_cmps;
    obs->pose_now.vy_body_cmps = obs->history[obs->history_head].vy_body_cmps;
    obs->pose_now.tick_ms = obs->history[obs->history_head].tick_ms;
    obs->pose_now.valid = 1;
    pose_observer_publish_locked();
}

void pose_observer_init(float x_cm, float y_cm, float theta_deg)
{
    if (!POSE_OBSERVER_ENABLED) {
        return;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    pose_observer_seed_locked(x_cm, y_cm, theta_deg, rt_tick_get());
    rt_hw_interrupt_enable(level);
}

void pose_observer_reset(float x_cm, float y_cm, float theta_deg)
{
    if (!POSE_OBSERVER_ENABLED) {
        return;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    pose_observer_seed_locked(x_cm, y_cm, theta_deg, rt_tick_get());
    rt_hw_interrupt_enable(level);
}

const ObserverPose* motion_pose_get(void)
{
    if (!POSE_OBSERVER_ENABLED) {
        rt_base_t level = rt_hw_interrupt_disable();
        fill_direct_pose_snapshot_locked(&s_direct_pose_snapshot, rt_tick_get());
        rt_hw_interrupt_enable(level);
        return &s_direct_pose_snapshot;
    }

    if (!g_pose_observer.initialized) {
        pose_observer_init(current_position.x, current_position.y, current_angle);
    }
    return &observer_pose;
}

const ObserverPose* pose_observer_get(void)
{
    return motion_pose_get();
}

void pose_observer_predict(float vx_body_cmps, float vy_body_cmps, float theta_deg, uint32_t tick_ms)
{
    if (!POSE_OBSERVER_ENABLED) {
        return;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    if (!g_pose_observer.initialized) {
        pose_observer_seed_locked(current_position.x, current_position.y, theta_deg, tick_ms);
    }

    if (tick_ms <= g_pose_observer.pose_now.tick_ms) {
        tick_ms = g_pose_observer.pose_now.tick_ms + g_pose_observer.history_dt_ms;
    }

    uint32_t dt_ms = tick_ms - g_pose_observer.pose_now.tick_ms;
    ObserverPose next_pose = g_pose_observer.pose_now;

    next_pose.theta_deg = wrap_angle_deg(theta_deg);
    next_pose.vx_body_cmps = vx_body_cmps;
    next_pose.vy_body_cmps = vy_body_cmps;
    next_pose.tick_ms = tick_ms;
    observer_integrate_xy(&next_pose.x_cm, &next_pose.y_cm, vx_body_cmps, vy_body_cmps, next_pose.theta_deg, (float)dt_ms / 1000.0f);

#if VISUAL_TRACK_CORRECTION_ENABLED
    g_pose_observer.history_head = (uint16_t)((g_pose_observer.history_head + 1u) % (sizeof(g_pose_observer.history) / sizeof(g_pose_observer.history[0])));
    if (g_pose_observer.history_size < (sizeof(g_pose_observer.history) / sizeof(g_pose_observer.history[0]))) {
        g_pose_observer.history_size++;
    }

    g_pose_observer.history[g_pose_observer.history_head].x_cm = next_pose.x_cm;
    g_pose_observer.history[g_pose_observer.history_head].y_cm = next_pose.y_cm;
    g_pose_observer.history[g_pose_observer.history_head].theta_deg = next_pose.theta_deg;
    g_pose_observer.history[g_pose_observer.history_head].vx_body_cmps = vx_body_cmps;
    g_pose_observer.history[g_pose_observer.history_head].vy_body_cmps = vy_body_cmps;
    g_pose_observer.history[g_pose_observer.history_head].tick_ms = tick_ms;
#endif
    g_pose_observer.pose_now = next_pose;
    g_pose_observer.pose_now.valid = 1;
    pose_observer_publish_locked();
    rt_hw_interrupt_enable(level);
}

int pose_observer_apply_vision(const VisionPoseMeasurement *meas)
{
    VisualMeasurementPolicy policy;

    if (!POSE_OBSERVER_ENABLED) {
        return 0;
    }

    if (!meas || !meas->valid) {
        return 0;
    }

    if (!resolve_visual_measurement_policy(meas, &policy)) {
        return 0;
    }

    rt_base_t level = rt_hw_interrupt_disable();
    if (!g_pose_observer.initialized) {
        pose_observer_seed_locked(current_position.x, current_position.y, current_angle, meas->arrival_tick_ms);
    }

    uint32_t target_tick_ms = (meas->arrival_tick_ms > policy.effective_delay_ms) ?
                                (meas->arrival_tick_ms - policy.effective_delay_ms) : 0;
    int history_index = pose_observer_find_history_index_locked(&g_pose_observer, target_tick_ms);
    if (history_index < 0) {
        rt_hw_interrupt_enable(level);
        return 0;
    }

    float prev_x = g_pose_observer.history[history_index].x_cm;
    float prev_y = g_pose_observer.history[history_index].y_cm;
    float residual_x = meas->meas_x_cm - prev_x;
    float residual_y = meas->meas_y_cm - prev_y;
    float confidence = policy.effective_confidence;
    float max_correction_cm = policy.max_correction_cm;

    residual_x = func_limit_ab(residual_x, -max_correction_cm, max_correction_cm);
    residual_y = func_limit_ab(residual_y, -max_correction_cm, max_correction_cm);
    residual_x *= confidence;
    residual_y *= confidence;

    g_pose_observer.history[history_index].x_cm = prev_x + residual_x;
    g_pose_observer.history[history_index].y_cm = prev_y + residual_y;
    pose_observer_replay_from_locked(&g_pose_observer, (uint16_t)history_index);
    rt_hw_interrupt_enable(level);
    return 1;
}

int motion_pose_project_grid(int *row, int *col)
{
    const ObserverPose *pose = motion_pose_get();
    if (!pose || !pose->valid) {
        return 0;
    }

    if (col) {
        *col = (int)((pose->x_cm + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1;
    }
    if (row) {
        *row = (int)((pose->y_cm + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1;
    }
    return 1;
}

int pose_observer_project_grid(int *row, int *col)
{
    return motion_pose_project_grid(row, col);
}

int build_vision_measurement_from_grid(VisionPoseMeasurement *meas, int row, int col, uint32_t now_tick_ms)
{
    if (!meas || row < 0 || col < 0) {
        return 0;
    }

    memset(meas, 0, sizeof(*meas));
    meas->meas_x_cm = (float)(col + 1) * GRID_X_UNIT;
    meas->meas_y_cm = (float)(row + 1) * GRID_Y_UNIT;
    meas->arrival_tick_ms = now_tick_ms;
    meas->delay_ms = resolve_visual_delay_ms(openmv_frame_dt_ms);
    meas->measurement_type = VISION_MEAS_TYPE_GLOBAL_GRID;
    meas->source_type = VISION_MEAS_SOURCE_VISUAL_ABS_GRID;
    meas->confidence = VISUAL_GLOBAL_MEAS_CONFIDENCE;
    meas->valid = 1;
    return 1;
}

int build_vision_measurement_from_abs(VisionPoseMeasurement *meas, float abs_row, float abs_col,
                                      int dt_ms, float conf, uint32_t now_tick_ms)
{
    if (!meas || abs_row <= 0.0f || abs_col <= 0.0f) {
        return 0;
    }

    memset(meas, 0, sizeof(*meas));
    meas->meas_x_cm = abs_col * GRID_X_UNIT;
    meas->meas_y_cm = abs_row * GRID_Y_UNIT;
    meas->arrival_tick_ms = now_tick_ms;
    meas->delay_ms = resolve_visual_delay_ms(dt_ms);
    meas->measurement_type = VISION_MEAS_TYPE_GLOBAL_GRID;
    meas->source_type = VISION_MEAS_SOURCE_VISUAL_ABS_GRID;
    meas->confidence = conf;
    meas->valid = 1;
    return 1;
}

int build_vision_measurement_from_vec(VisionPoseMeasurement *meas, float err_row, float err_col, int target_row, int target_col, uint32_t now_tick_ms)
{
    if (!meas || target_row < 0 || target_col < 0) {
        return 0;
    }

    memset(meas, 0, sizeof(*meas));
    meas->err_x_cm = err_col * GRID_X_UNIT;
    meas->err_y_cm = err_row * GRID_Y_UNIT;
    meas->meas_x_cm = (float)(target_col + 1) * GRID_X_UNIT - meas->err_x_cm;
    meas->meas_y_cm = (float)(target_row + 1) * GRID_Y_UNIT - meas->err_y_cm;
    meas->arrival_tick_ms = now_tick_ms;
    meas->delay_ms = resolve_visual_delay_ms(openmv_frame_dt_ms);
    meas->measurement_type = VISION_MEAS_TYPE_TRACK_TARGET_VEC;
    meas->source_type = VISION_MEAS_SOURCE_VISUAL_REL_TARGET;
    meas->confidence = VISUAL_TRACK_MEAS_CONFIDENCE;
    meas->valid = 1;
    return 1;
}

static int project_global_measurement_to_grid(float meas_x_cm, float meas_y_cm, int *row, int *col)
{
    if (col) {
        *col = (int)((meas_x_cm + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1;
    }
    if (row) {
        *row = (int)((meas_y_cm + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1;
    }
    return 1;
}

static void abs_apply_log_event(const char *stage, const char *reason,
                                const LiveGlobalSnapshot *snapshot, uint32_t now_tick_ms)
{
    static const char *s_last_reason = RT_NULL;
    static const char *s_last_stage = RT_NULL;
    static uint32_t s_last_tick_ms = 0u;
    uint32_t age_ms = 0u;
    uint32_t seq = 0u;
    int car_row = -1;
    int car_col = -1;
    int dt_ms = -1;
    float row = 0.0f;
    float col = 0.0f;
    float conf = 0.0f;

    if (!stage || !reason) {
        return;
    }

    if (snapshot) {
        if (now_tick_ms >= snapshot->tick_ms) {
            age_ms = now_tick_ms - snapshot->tick_ms;
        }
        seq = snapshot->seq;
        car_row = snapshot->car_row;
        car_col = snapshot->car_col;
        dt_ms = snapshot->dt_ms;
        row = snapshot->row;
        col = snapshot->col;
        conf = snapshot->conf;
    }

    if (s_last_reason == reason &&
        s_last_stage == stage &&
        now_tick_ms >= s_last_tick_ms &&
        (now_tick_ms - s_last_tick_ms) < 300u) {
        return;
    }

    s_last_reason = reason;
    s_last_stage = stage;
    s_last_tick_ms = now_tick_ms;
    LOG_I("[ABS APPLY] stage=%s reason=%s seq=%u age=%u conf=%d row_x100=%d col_x100=%d car=(%d,%d) dt=%d\n",
               stage,
               reason,
               (unsigned int)seq,
               (unsigned int)age_ms,
               (int)(conf * 100.0f),
               (int)(row * 100.0f),
               (int)(col * 100.0f),
               car_row,
               car_col,
               dt_ms);
}

static int try_build_live_global_measurement(VisionPoseMeasurement *meas,
                                             uint32_t now_tick_ms,
                                             LiveGlobalSnapshot *snapshot_out)
{
    LiveGlobalSnapshot snapshot;

    if (!meas) {
        return 0;
    }

    s_live_global_candidate_seq = 0u;
    if (!read_live_global_snapshot(&snapshot)) {
        abs_apply_log_event("build", "no_snapshot", RT_NULL, now_tick_ms);
        return 0;
    }

    if (snapshot.seq == 0u || snapshot.seq == s_last_live_global_seq) {
        abs_apply_log_event("build", "same_seq", &snapshot, now_tick_ms);
        return 0;
    }

    if (snapshot.conf < VISUAL_GLOBAL_LIVE_MIN_CONFIDENCE) {
        abs_apply_log_event("build", "low_conf", &snapshot, now_tick_ms);
        return 0;
    }

    if (now_tick_ms < snapshot.tick_ms || (now_tick_ms - snapshot.tick_ms) > VISUAL_GLOBAL_LIVE_MAX_AGE_MS) {
        abs_apply_log_event("build", "stale", &snapshot, now_tick_ms);
        return 0;
    }

    if (!build_vision_measurement_from_abs(meas, snapshot.row, snapshot.col,
                                           snapshot.dt_ms, snapshot.conf, snapshot.tick_ms)) {
        abs_apply_log_event("build", "invalid_abs", &snapshot, now_tick_ms);
        return 0;
    }

    s_live_global_candidate_seq = snapshot.seq;
    abs_apply_log_event("build", "candidate_ready", &snapshot, now_tick_ms);
    if (snapshot_out) {
        *snapshot_out = snapshot;
    }
    return 1;
}

static int pose_observer_ingest_global_measurement(uint32_t now_tick_ms,
                                                   VisionPoseMeasurement *applied_meas,
                                                   uint32_t *applied_seq,
                                                   LiveGlobalSnapshot *applied_snapshot)
{
    VisionPoseMeasurement meas;
    LiveGlobalSnapshot snapshot;

    if (!try_build_live_global_measurement(&meas, now_tick_ms, &snapshot)) {
        return 0;
    }
    if (!apply_visual_measurement(&meas)) {
        abs_apply_log_event("ingest", "apply_reject", &snapshot, now_tick_ms);
        return 0;
    }

    s_last_live_global_seq = s_live_global_candidate_seq;
    abs_apply_log_event("ingest", "applied", &snapshot, now_tick_ms);
    if (applied_meas) {
        *applied_meas = meas;
    }
    if (applied_seq) {
        *applied_seq = s_live_global_candidate_seq;
    }
    if (applied_snapshot) {
        *applied_snapshot = snapshot;
    }
    return 1;
}

// --- Helper Functions ---
float regular_to_pulse(float omigw) {
    // Input: Motor Angular Velocity (Rad/s) -> from apply_mecanum_kinematics
    // Output: Encoder Pulses per PID_dT (5ms)
    
    // 1. Motor Revs per sec
    float motor_revs_per_sec = omigw / (2.0f * My_PI);
    
    // 2. Encoder Revs per sec
    // Note: The previous assumption about gear train was incorrect.
    // Based on user feedback:
    // - Encoder gear (30T) meshes with Wheel gear (70T)
    // - Motor gear (14T) meshes with Wheel gear (70T)
    // Therefore:
    // Wheel Speed = Motor Speed * (14/70)
    // Encoder Speed = Wheel Speed * (70/30) = Motor Speed * (14/70) * (70/30) = Motor Speed * (14/30)
    
    float encoder_revs_per_sec = motor_revs_per_sec * (MOTOR_GEAR_TEETH / ENCODER_GEAR_TEETH);
    
    // 3. Pulses per sec (1024 脉冲/圈)
    float pulses_per_sec = encoder_revs_per_sec * ENCODER_LINES;

    return pulses_per_sec * PID_dT;
}

float pulse_to_regular(float pulse) {
    // Input: Encoder Pulses per PID_dT (5ms)
    // Output: Wheel Angular Velocity (Rad/s)

    // 1. Convert Pulses to Encoder Revs (1024 脉冲/圈)
    float encoder_revs = pulse / ENCODER_LINES;
    
    // 2. Convert to Wheel Revs
    // Wheel Speed = Encoder Speed * (30/70)
    float wheel_revs = encoder_revs * (ENCODER_GEAR_TEETH / DRIVEN_GEAR_TEETH);
    
    // 3. Convert to Wheel Angular Velocity (Rad/s)
    float wheel_omega = (wheel_revs / PID_dT) * 2.0f * My_PI;
    
    return wheel_omega;
}

float follower_pulse_to_cm(int32 pulses) {
#if !FOLLOWER_DISABLED
    // Direct-contact follower wheel: no motor gear train.
    // Input: encoder pulse count (accumulated over any interval)
    // Output: linear displacement in cm
    // FOLLOWER_PULSE_TO_CM = π * 5.8cm / 1024 ≈ 0.01779 cm/pulse
    return (float)pulses * FOLLOWER_PULSE_TO_CM;
#else
    // 2026-06-02 省赛: 拆了从动轮, 此函数不会被调用, 保留定义以满足 .h:629 extern
    (void)pulses;
    return 0.0f;
#endif
}

static inline float clamp_rpm(float rpm) {
    return func_limit_ab(rpm, -MAX_WHEEL_RPM, MAX_WHEEL_RPM);
}

float custom_angle_trs(int16 degree) {
    float shifted = (float)degree + 180.0f;
    float normalized = fmod(shifted, 360.0f);
    if (normalized < 0.0f) normalized += 360.0f;
    float rad = normalized * DEGREE_TO_RAD;
    rad = fmod(rad, 2*My_PI);
    if (rad > My_PI) rad -= 2*My_PI;
    else if (rad < -My_PI) rad += 2*My_PI;
    return rad;
}

static inline float motion_body_fwd_correction(float v_fwd)
{
#if DUCT_FAN_ENABLED
    if (duct_fan_is_armed()) {
        return (v_fwd >= 0.0f) ? DUCT_BODY_FWD_CORRECTION : DUCT_BODY_BACK_CORRECTION;
    }
#endif
    return (v_fwd >= 0.0f) ? BODY_FWD_CORRECTION : BODY_BACK_CORRECTION;
}

static inline float motion_body_left_correction(float v_left)
{
#if DUCT_FAN_ENABLED
    if (duct_fan_is_armed()) {
        return (v_left >= 0.0f) ? DUCT_BODY_LEFT_CORRECTION : DUCT_BODY_RIGHT_CORRECTION;
    }
#endif
    return (v_left >= 0.0f) ? BODY_LEFT_CORRECTION : BODY_RIGHT_CORRECTION;
}

// --- Positioning ---
// 把 4 轮角速度 (rad/s) → 底盘坐标系 vx_fwd / vy_left (m/s) → 全局 x/y 积分。
// 符号链（与 apply_mecanum_kinematics 对称）：
//   speed_fl/fr/rl/rr : 4 轮编码器测得角速度，正负号 = 编码器原始读数方向
//   v_fwd / v_left    : 底盘坐标系速度，fwd=+x 朝前，left=+y 朝左
//   硬件方向补偿统一为 -1（2026-07-06 正式发车实测: fwd/left 均与底盘语义反向）；
//   BODY_*_CORRECTION / DUCT_BODY_*_CORRECTION 是四向物理参数（轮径、齿比、方向摩擦）补偿系数。
void update_position(float speed_fl, float speed_fr, float speed_rl, float speed_rr, float dt) {
    // 1. Inverse Kinematics for Mecanum (Robot Frame Velocities)
    // Robot Frame: Forward (vx), Left (vy)
    float v_fwd = (speed_fl + speed_fr + speed_rl + speed_rr) / 4.0f;   // 4 轮角速度平均 → 车体纵向速度 (rad/s·r)
    float v_left = (-speed_fl + speed_fr + speed_rl - speed_rr) / 4.0f; // 麦轮反扭: 左/右侧反向求和 → 车体横向速度 (rad/s·r)
    float body_fwd = -v_fwd;
    float body_left = -v_left;

    // 四向偏差补偿 (Odometry Path: Multiply)
    v_fwd = body_fwd * motion_body_fwd_correction(body_fwd);     // 硬件方向补偿 * 物理参数修正
    v_left = body_left * motion_body_left_correction(body_left); // 硬件方向补偿 * 物理参数修正

    s_encoder_vx_body_cmps = v_fwd * 100.0f;  // m/s → cm/s，喂给位姿观测器/KF
    s_encoder_vy_body_cmps = v_left * 100.0f; // m/s → cm/s，喂给位姿观测器/KF

    if (POSE_OBSERVER_ENABLED) {
        pose_observer_predict(position_integration_enabled ? (v_fwd * 100.0f) : 0.0f,
                              position_integration_enabled ? (v_left * 100.0f) : 0.0f,
                              current_angle,
                              rt_tick_get());
    } else if (position_integration_enabled) {
        rt_base_t level = rt_hw_interrupt_disable();
        float integrate_dt = (dt > 0.0f) ? dt : CONTROL_LOOP_DT;
        observer_integrate_xy(&current_position.x,
                              &current_position.y,
                              v_fwd * 100.0f,
                              v_left * 100.0f,
                              current_angle,
                              integrate_dt);
        fill_direct_pose_snapshot_locked(&s_direct_pose_snapshot, rt_tick_get());
        rt_hw_interrupt_enable(level);
    }

    // [follower-as-odom 2026-06-03] 从动轮 5/6 编码器积分 → current_position 唯一来源
    //   5ms 周期, 跟 observer.predict 同步; 旋转期间自动跳过 (position_integration_enabled = 0).
    //   符号约定沿用 simple_kf_update_from_follower (motion_model.c:4226-4227):
    //     5 号朝前 (enc_fwd), 6 号朝侧 (enc_left), 旋转 (fwd,left) -> (x_global,y_global).
    //   KF 不参与此路径: KF.predict 继续跑 (见下面 if 块), 状态不影响 current_position.
#if !FOLLOWER_DISABLED && FOLLOWER_AS_ODOM_CURRENT
    if (position_integration_enabled) {
        rt_base_t level = rt_hw_interrupt_disable();
        int32_t d5 = encoder_data5_position - s_follower5_last;
        int32_t d6 = encoder_data6_position - s_follower6_last;
        s_follower5_last = encoder_data5_position;
        s_follower6_last = encoder_data6_position;
        float dx_local = follower_pulse_to_cm(d5); // 5 号朝前
        float dy_local = follower_pulse_to_cm(d6); // 6 号朝侧
        float theta_rad = current_angle * DEGREE_TO_RAD;
        float c = cosf(theta_rad);
        float s = sinf(theta_rad);
        current_position.x += dx_local * s + dy_local * c;
        current_position.y += dx_local * c - dy_local * s;
        rt_hw_interrupt_enable(level);
    }
#endif

    // 简化卡尔曼滤波器预测步（5ms 周期，仅 x/y，角度由陀螺仪独立给定）
    if (simple_kf_is_initialized(&g_simple_kf) && position_integration_enabled) {
        float dt_s = (dt > 0.0f) ? dt : CONTROL_LOOP_DT;
        float vx = v_fwd * 100.0f;
        float vy = v_left * 100.0f;
        simple_kf_predict(&g_simple_kf, vx, vy, current_angle, dt_s);

        // 累加轮速位移（全局坐标），供量测更新对比编码器位移
        float theta_rad = current_angle * DEGREE_TO_RAD;
        float cos_t = cosf(theta_rad);
        float sin_t = sinf(theta_rad);
        s_wheel_disp_x_cm += (vx * sin_t + vy * cos_t) * dt_s;
        s_wheel_disp_y_cm += (vx * cos_t - vy * sin_t) * dt_s;
    }
}

// --- Mecanum Control ---
// --- Internal Helper: Calculate & Apply to Motors ---
// 把底盘指令 (vx_fwd, vy_left, omega) → 4 轮角速度 (rad/s) → 喂给 speed_set()。
// 符号链（与 update_position 对称）：
//   vx / vy    : 底盘坐标系目标速度，fwd=+x、left=+y (m/s)
//   omega      : 车体自转角速度 (rad/s)，逆时针为正
//   w_fl/...   : 4 轮角速度 (rad/s)，左/右侧轮子方向在麦轮正逆解里天然反向
//   硬件方向补偿：正式发车实测 fwd/left 都与底盘语义反向, 这里统一翻正；
//   Control Path 用除法 (Divide) 还原，与 Odometry Path 的乘法 (Multiply) 对称。
static void apply_mecanum_kinematics(float vx, float vy, float omega)
{
    // 四向偏差补偿 (Control Path: Divide)
    vx = -vx / motion_body_fwd_correction(vx);   // 硬件方向补偿 / 物理参数修正
    vy = -vy / motion_body_left_correction(vy);  // 硬件方向补偿 / 物理参数修正

    float sumL = Lx + Ly;            // 车体几何半轴之和 (m)
    // 1. Inverse Kinematics (麦轮正运动学逆解)
    float w_fl = (vx - vy - sumL * omega) / WHEEL_RADIUS; // 左前轮 (rad/s)
    float w_fr = (vx + vy + sumL * omega) / WHEEL_RADIUS; // 右前轮 (rad/s)
    float w_rl = (vx + vy - sumL * omega) / WHEEL_RADIUS; // 左后轮 (rad/s)
    float w_rr = (vx - vy + sumL * omega) / WHEEL_RADIUS; // 右后轮 (rad/s)

    // 2. Apply to Motors
    // Motor Gear: 14T, Wheel Gear: 70T → Gear Ratio = 70/14 = 5.0
    // Motor Speed = Wheel Speed × 5.0
    mecanum_wheel_speed_rpm[0] = clamp_rpm(w_fl * GEAR_RATIO); // 左前轮目标 RPM
    mecanum_wheel_speed_rpm[1] = clamp_rpm(w_fr * GEAR_RATIO); // 右前轮目标 RPM
    mecanum_wheel_speed_rpm[2] = clamp_rpm(w_rl * GEAR_RATIO); // 左后轮目标 RPM
    mecanum_wheel_speed_rpm[3] = clamp_rpm(w_rr * GEAR_RATIO); // 右后轮目标 RPM

    // 3. Update Hardware
    speed_set();
}

#if PWA_ENABLED
static float pwa_planner_lf_target_pulse_from_body(float vx, float vy, float omega)
{
    vx = -vx / motion_body_fwd_correction(vx);
    vy = -vy / motion_body_left_correction(vy);

    const float sumL = Lx + Ly;
    const float w_fl = (vx - vy - sumL * omega) / WHEEL_RADIUS;
    return regular_to_pulse(clamp_rpm(w_fl * GEAR_RATIO));
}
#endif

// --- Acceleration Limiting Helper ---
// 一阶加速度限幅：每个控制周期最多把 current 朝 target 改 max_acc*dt。
// 用于底层 update_motion_ramp() 把 joystick_vel + manual_vel 的瞬时阶跃
// 平滑成物理上能达到的速度曲线。
// target   : 上层（move_to_position / 摇杆 / manual）给定的目标速度
// current  : 上一周期 ramp 后的当前速度（即 last_body_v*）
// max_acc  : 加速度上限 (m/s^2 或 rad/s^2)，由 MAX_ACC_LINEAR/ANGULAR 或
//            全零刹车时的 2.5x boost 决定
// dt       : 控制周期 (s)，固定 5ms
// 返回     : 本周期允许送出的速度（已限制变化率）
static float apply_ramp(float target, float current, float max_acc, float dt) {
    float max_change = max_acc * dt;   // 本周期最大允许变化量
    float diff = target - current;     // 目标与当前的差值（带符号）

    if (func_abs(diff) <= max_change) {
        return target;                  // 差值在限幅内 → 一步到位
    } else {
        return current + (diff > 0 ? max_change : -max_change); // 否则按最大变化率逼近
    }
}

static void motion_speed_planner_init(MotionSpeedPlanner *p,
                                      const MotionProfileConfig *cfg,
                                      float total_dist_cm)
{
    float s_acc;
    float s_dec;

    if (!p) {
        return;
    }
    memset(p, 0, sizeof(*p));
    p->target_pos = (total_dist_cm > 0.0f) ? total_dist_cm : 0.0f;
    if (cfg) {
        p->max_vel = (cfg->v_max > 0.0f) ? (cfg->v_max * 100.0f) : 0.0f;
        p->acc = (cfg->a_acc > 0.0f) ? (cfg->a_acc * 100.0f) : 0.0f;
        p->dec = (cfg->a_dec > 0.0f) ? (cfg->a_dec * 100.0f) : p->acc;
        if (cfg->min_profile_distance > 0.0f &&
            total_dist_cm < cfg->min_profile_distance) {
            p->acc = 0.0f;
            p->dec = 0.0f;
        }
    }
    p->pos_DeadZoneThr = 0.05f;
    p->vel_DeadZoneThr = 0.5f;

    if (p->target_pos <= 0.0f || p->max_vel <= 0.0f) {
        return;
    }

    if (p->acc <= 0.0f || p->dec <= 0.0f) {
        p->v_peak = p->max_vel;
        p->t_acc_s = 0.0f;
        p->t_cruise_s = p->target_pos / p->max_vel;
        p->t_dec_s = 0.0f;
        p->t_total_s = p->t_cruise_s;
        return;
    }

    s_acc = (p->max_vel * p->max_vel) / (2.0f * p->acc);
    s_dec = (p->max_vel * p->max_vel) / (2.0f * p->dec);
    if ((s_acc + s_dec) <= p->target_pos) {
        p->v_peak = p->max_vel;
        p->t_acc_s = p->v_peak / p->acc;
        p->t_dec_s = p->v_peak / p->dec;
        p->t_cruise_s = (p->target_pos - s_acc - s_dec) / p->v_peak;
    } else {
        p->v_peak = sqrtf((2.0f * p->target_pos * p->acc * p->dec) /
                          (p->acc + p->dec));
        p->t_acc_s = p->v_peak / p->acc;
        p->t_cruise_s = 0.0f;
        p->t_dec_s = p->v_peak / p->dec;
    }
    p->t_total_s = p->t_acc_s + p->t_cruise_s + p->t_dec_s;
}

static void motion_speed_planner_update(MotionSpeedPlanner *p, float dt)
{
    float t;
    float t_dec_elapsed;
    float s_acc;
    float s_cruise;

    if (!p || dt <= 0.0f || p->target_pos <= 0.0f ||
        p->max_vel <= 0.0f || p->t_total_s <= 0.0f) {
        if (p) {
            p->current_vel = 0.0f;
            p->current_acc = 0.0f;
        }
        return;
    }

    p->elapsed_s += dt;
    t = p->elapsed_s;

    if (t >= p->t_total_s) {
        p->current_pos = p->target_pos;
        p->current_vel = 0.0f;
        p->current_acc = 0.0f;
        return;
    }

    if (p->acc <= 0.0f || p->dec <= 0.0f) {
        p->current_vel = p->max_vel;
        p->current_acc = 0.0f;
        p->current_pos = p->current_vel * t;
        return;
    }

    s_acc = 0.5f * p->acc * p->t_acc_s * p->t_acc_s;
    s_cruise = p->v_peak * p->t_cruise_s;
    if (t < p->t_acc_s) {
        p->current_acc = p->acc;
        p->current_vel = p->acc * t;
        p->current_pos = 0.5f * p->acc * t * t;
    } else if (t < (p->t_acc_s + p->t_cruise_s)) {
        p->current_acc = 0.0f;
        p->current_vel = p->v_peak;
        p->current_pos = s_acc + p->v_peak * (t - p->t_acc_s);
    } else {
        t_dec_elapsed = t - p->t_acc_s - p->t_cruise_s;
        p->current_acc = -p->dec;
        p->current_vel = p->v_peak - p->dec * t_dec_elapsed;
        if (p->current_vel < 0.0f) {
            p->current_vel = 0.0f;
        }
        p->current_pos = s_acc + s_cruise +
                         p->v_peak * t_dec_elapsed -
                         0.5f * p->dec * t_dec_elapsed * t_dec_elapsed;
    }
}

// --- Public API: Direct Wheel Control (Used by WiFi Remote) ---
void mecanum_apply_wheel_speed_rpm(const float w[4])
{
    mecanum_wheel_speed_rpm[0] = w[0];
    mecanum_wheel_speed_rpm[1] = w[1];
    mecanum_wheel_speed_rpm[2] = w[2];
    mecanum_wheel_speed_rpm[3] = w[3];
    speed_set(); 
}

// --- Core Loop: Re-calculate with latest PID ---
void mecanum_update_closed_loop(void)
{
    float final_omega = last_body_omega;
    
    // Apply Angle PID Correction
    if (SysAnglePID_flag) {
        final_omega += SysAnglePID_out; 
    }

    apply_mecanum_kinematics(last_body_vx, last_body_vy, final_omega);
}

// --- Internal Helper: Update Motion State (Superposition) ---
static void update_motion_state(void)
{
    // This function is now ONLY used to trigger an immediate update of the kinematics
    // based on the CURRENT RAMPED VELOCITY (last_body_vx/vy/omega).
    // It does NOT perform ramping itself anymore.
    // Ramping is handled by update_motion_ramp() in the 5ms ISR.
    
    // We call mecanum_update_closed_loop() to ensure that if the ramp is already 
    // at the target (steady state), we don't lag behind.
    // But primarily, the ISR will drive the updates.
    
    mecanum_update_closed_loop();
}

// --- Periodic Ramp Update (Must be called every 5ms) ---
void update_motion_ramp(void)
{
    float target_vx = joystick_vel.vx + manual_vel.vx;
    float target_vy = joystick_vel.vy + manual_vel.vy;
    float target_omega = joystick_vel.omega + manual_vel.omega;
    
    float acc_lin = MAX_ACC_LINEAR;
    float acc_ang = MAX_ACC_ANGULAR;
    
    // Braking Boost (倍率与开关见 motion_model.h BRAKE_ACC_BOOST_*)
#if BRAKE_BOOST_ENABLED
    if (target_vx == 0 && target_vy == 0 && target_omega == 0) {
        acc_lin *= BRAKE_ACC_BOOST_LINEAR;
        acc_ang *= BRAKE_ACC_BOOST_ANGULAR;
    }
#endif
    
    last_body_vx = apply_ramp(target_vx, last_body_vx, acc_lin, CONTROL_LOOP_DT);
    last_body_vy = apply_ramp(target_vy, last_body_vy, acc_lin, CONTROL_LOOP_DT);
    last_body_omega = apply_ramp(target_omega, last_body_omega, acc_ang, CONTROL_LOOP_DT);
}

// --- Angle PID ---
void motion_angle_pid_set_mode(int mode)
{
    if (mode != MOTION_ANGLE_PID_MODE_TURN) {
        mode = MOTION_ANGLE_PID_MODE_HOLD;
    }
    g_motion_angle_pid_mode = mode;
}

int motion_angle_pid_get_mode(void)
{
    return g_motion_angle_pid_mode;
}

float motion_gyro_z_dps_get(void)
{
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU1_ONLY
    return gyro_z_dps;
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY
    return g_imu2_alive ? gyro_z_dps_b : 0.0f;
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
    if (g_imu1_alive && g_imu2_alive) {
        return (gyro_z_dps + g_gyro_z_dps_b_shared) * 0.5f;
    }
    if (g_imu1_alive) {
        return gyro_z_dps;
    }
    if (g_imu2_alive) {
        return gyro_z_dps_b;
    }
    return 0.0f;
#else
    return 0.0f;
#endif
}

static float motion_angle_normalize_deg(float angle_deg)
{
    angle_deg = fmodf(angle_deg, 360.0f);
    if (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    } else if (angle_deg <= -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float motion_angle_shortest_error_deg(float target_angle, float current_angle)
{
    return motion_angle_normalize_deg(target_angle - current_angle);
}

static float motion_angle_hold_error_scale(float abs_error)
{
    if (abs_error <= ANGLE_PID_HOLD_FULL_CORRECTION_DEG) {
        return 1.0f;
    }
    if (abs_error >= ANGLE_PID_HOLD_ZERO_CORRECTION_DEG) {
        return 0.0f;
    }
    return (ANGLE_PID_HOLD_ZERO_CORRECTION_DEG - abs_error) /
           (ANGLE_PID_HOLD_ZERO_CORRECTION_DEG - ANGLE_PID_HOLD_FULL_CORRECTION_DEG);
}

void SysAnglePID_Control(float target_angle, float current_angle, float dt)
{
    // NaN/INF 守卫：扩到 target_angle。原版只挡了 current_angle，
    // 若 solver 或视觉引导段把 NaN/INF 灌进 AngleSetpoint，下面的 while
    // 不会修 NaN（比较恒为 false），但会污染 angle_pid.Integral 累成 NaN。
    if (isnan(target_angle) || isinf(target_angle) ||
        isnan(current_angle) || isinf(current_angle)) {
        return;
    }

    static PID_Positional_t hold_pid;
    static PID_Positional_t turn_pid;
    static int initialized = 0;
    PID_Positional_t *pid;

    if (!initialized) {
        PID_Positional_Init(&hold_pid,
                            SysAngleHoldPID_kp,
                            SysAngleHoldPID_ki,
                            SysAngleHoldPID_kd,
                            SysAngleHoldPID_MaxI,
                            SysAngleHoldPID_MaxO);
        PID_Positional_Init(&turn_pid,
                            SysAngleTurnPID_kp,
                            SysAngleTurnPID_ki,
                            SysAngleTurnPID_kd,
                            SysAngleTurnPID_MaxI,
                            SysAngleTurnPID_MaxO);
        initialized = 1;
    }

    // Error calculation with wrap-around. TURN and HOLD both consume absolute
    // headings modulo 360; multi-turn commands are not represented here.
    float error = motion_angle_shortest_error_deg(target_angle, current_angle);

    if (g_motion_angle_pid_mode == MOTION_ANGLE_PID_MODE_TURN) {
        int use_fine = fabsf(error) < ANGLE_PID_TURN_FINE_THRESHOLD_DEG;
        pid = &turn_pid;
        pid->Kp = use_fine ? SysAngleTurnFinePID_kp : SysAngleTurnPID_kp;
        pid->Ki = use_fine ? SysAngleTurnFinePID_ki : SysAngleTurnPID_ki;
        pid->Kd = use_fine ? SysAngleTurnFinePID_kd : SysAngleTurnPID_kd;
        pid->MaxOut = use_fine ? SysAngleTurnFinePID_MaxO : SysAngleTurnPID_MaxO;
        pid->MaxIntegral = use_fine ? SysAngleTurnFinePID_MaxI : SysAngleTurnPID_MaxI;
        pid->DeadZone = SysAngleTurnPID_InputDeadZoneThr;
        // TURN: large error uses the normal TURN parameters; inside 20 deg uses the fine TURN segment.
        PID_Calculate_Positional(pid, error, 0);
    } else {
        pid = &hold_pid;
        pid->Kp = SysAngleHoldPID_kp;
        pid->Ki = SysAngleHoldPID_ki;
        pid->Kd = SysAngleHoldPID_kd;
        pid->MaxOut = SysAngleHoldPID_MaxO;
        pid->MaxIntegral = SysAngleHoldPID_MaxI;
        pid->DeadZone = SysAngleHoldPID_InputDeadZoneThr;
        // HOLD: small angle-error correction + direct gyro-rate damping.
        // Near ±180 deg, the shortest-path error has an unavoidable sign
        // discontinuity. Taper the angle term there so a lifted/manual 180 deg
        // rotation cannot make the car suddenly reverse direction at the branch cut.
        float abs_error = fabsf(error);
        float hold_scale = motion_angle_hold_error_scale(abs_error);
        float hold_error = error * hold_scale;

        // Use |Kd| as damping strength; keep the old "deg per control tick" scale with gyro_z_dps * dt.
        pid->Target = hold_error;
        pid->Measured = 0.0f;
        pid->Error = hold_error;
        if (pid->DeadZone > 0.0f &&
            pid->Error < pid->DeadZone &&
            pid->Error > -pid->DeadZone) {
            pid->Error = 0.0f;
        }

        if (hold_scale <= 0.0f) {
            pid->Integral = 0.0f;
        }
        pid->Integral += pid->Error;
        if (pid->MaxIntegral > 0.0f) {
            if (pid->Integral > pid->MaxIntegral) pid->Integral = pid->MaxIntegral;
            else if (pid->Integral < -pid->MaxIntegral) pid->Integral = -pid->MaxIntegral;
        }

        const float gyro_delta_deg = motion_gyro_z_dps_get() * dt;
        const float gyro_damping_kd = fabsf(pid->Kd);
        pid->Out = pid->Kp * pid->Error +
                   pid->Ki * pid->Integral -
                   gyro_damping_kd * gyro_delta_deg;

        if (pid->MaxOut > 0.0f) {
            if (pid->Out > pid->MaxOut) pid->Out = pid->MaxOut;
            else if (pid->Out < -pid->MaxOut) pid->Out = -pid->MaxOut;
        }
        pid->Last_Error = pid->Error;
    }

    // Output assignment
    SysAnglePID_out = pid->Out;
}

// --- High Level Moves ---

// Manual Control Functions (Update Manual Component)
void move_forward_backward(float speed, uint32_t duration_ms)//speed为正时前进，为负时后退
{
    manual_vel.vx = speed;
    manual_vel.vy = 0.0f;
    manual_vel.omega = 0.0f;
    // update_motion_state(); // Redundant, handled by ISR
    if(duration_ms) rt_thread_mdelay(duration_ms);
}

void move_sideways(float speed, uint32_t duration_ms)//speed为正时向左，为负时向右
{
    manual_vel.vx = 0.0f;
    manual_vel.vy = speed;
    manual_vel.omega = 0.0f;
    // update_motion_state();
    if(duration_ms) rt_thread_mdelay(duration_ms);
}

void spin(float angular_speed, uint32_t duration_ms)//speed为正时逆时针转，为负时顺时针转
{
    manual_vel.vx = 0.0f;
    manual_vel.vy = 0.0f;
    manual_vel.omega = angular_speed;
    // update_motion_state();
    if(duration_ms) rt_thread_mdelay(duration_ms);
}

void move_arc(float linear_speed, float radius, uint32_t duration_ms)
{
    if(radius == 0.0f) {
        spin(0.0f, duration_ms);
        return;
    }
    float omega = linear_speed / radius;
    manual_vel.vx = linear_speed;
    manual_vel.vy = 0.0f;
    manual_vel.omega = omega;
    // update_motion_state();
    if(duration_ms) rt_thread_mdelay(duration_ms);
}

void move_manual_omnidirectional(float angle_deg, float speed, float omega, uint32_t duration_ms)
{
    float rad = angle_deg * DEGREE_TO_RAD;
    manual_vel.vx = speed * my_cos(rad);
    manual_vel.vy = speed * my_sin(rad);
    manual_vel.omega = omega;
    // update_motion_state();
    if(duration_ms) rt_thread_mdelay(duration_ms);
}

void move_stop(void)
{
    manual_vel.vx = 0.0f;
    manual_vel.vy = 0.0f;
    manual_vel.omega = 0.0f;
    // update_motion_state();
}

// Joystick Control Functions (Update Joystick Component)
//
// 2026-06-11 [6档-profile] 旁路提醒:
//   move_omnidirectional / move_forward_backward / move_sideways / spin / move_arc
//   这几个手动控制函数直接写 joystick_vel.vx/vy/omega, 不调 pick_profile_cfg_grid.
//   后果: 手动模式下 LATERAL_*_SCALE 系数不生效 (方向档不被读), profile_speed_limit 不限幅.
//   当前影响面: 仅 WiFi 遥控/摇杆手动测试; 比赛求解器路径 (execute_plan_step_by_step)
//   通过 move_to_position_internal 进入, 仍受 profile 限速, 区赛不受影响.
//   未来若引入手动模式驱动比赛, 需要在这里手动接入 pick_profile_cfg_grid.
void move_omnidirectional(float angle_deg, float speed, float omega, uint32_t duration_ms)
{
    float rad = angle_deg * DEGREE_TO_RAD;
    joystick_vel.vx = speed * my_cos(rad);
    joystick_vel.vy = speed * my_sin(rad);
    joystick_vel.omega = omega;
    // update_motion_state();
    if(duration_ms) rt_thread_mdelay(duration_ms);
}



// Helper to convert global error to robot frame velocity
// Robot Frame: vx (Forward), vy (Left)
// Global Frame: X (Right), Y (Down)
// Rotation: Robot Forward aligns with Global X at Angle 0? 
// Actually, let's assume Angle 0 means Robot Forward aligns with Global Y- (Up)?
// Standard convention: Angle 0 is East (Right). Angle 90 is North (Up).
// If Global Y is Down, North is -Y.
// So Angle 90 corresponds to -Y.
// This means Angle increases CCW.
// 
// Transformation derived:
// V_X_global = v_fwd * cos(theta) - v_left * sin(theta)
// V_Y_global = -v_fwd * sin(theta) - v_left * cos(theta)
//
// Inverse (Global -> Robot):
// v_fwd = V_X * cos(theta) - V_Y * sin(theta)
// v_left = -V_X * sin(theta) - V_Y * cos(theta)

static void global_to_robot_vel(float v_x_g, float v_y_g, float current_ang, float* out_v_fwd, float* out_v_left) {
    float alpha_rad = current_ang * DEGREE_TO_RAD;
    float cos_a = my_cos(alpha_rad);
    float sin_a = my_sin(alpha_rad);
    
    // Derived Inverse Transformation (Updated for Global Down/Right model)
    // v_fwd = V_X * sin(a) + V_Y * cos(a)
    // v_left = V_X * cos(a) - V_Y * sin(a)
    
    *out_v_fwd = v_x_g * sin_a + v_y_g * cos_a;
    *out_v_left = v_x_g * cos_a - v_y_g * sin_a;
}

// 共享连续坐标闭环内核；是否要求合法网格/是否绑定视觉目标由调用方决定。
static MoveResult move_to_position_internal(float target_x, float target_y,
                                            int target_row, int target_col,
                                            uint8_t require_valid_grid_target,
                                            uint8_t enable_visual_track_target,
                                            const char *api_name) {
    const ObserverPose *pose = motion_pose_get();
    // 同步 g_is_long_push 别名 (backward-compat for any reader that still uses it)
    g_is_long_push = (g_motion_profile_bucket == MOTION_BUCKET_LONG) ? 1 : 0;
    // 2026-06-13 [visual-guide-dynamic-bucket] 主循环里按 dist 动态选 effective_bucket,
    //   但速度 profile 自 2026-07-09 起按段初档位固定, 不再随末端 SHORT 重新开曲线.
    MoveResult result = MOVE_RESULT_ABORTED;
    MotionProfileState profile_state = {0};
    float last_err_x = 0.0f;
    float last_err_y = 0.0f;
    uint32_t start_tick = rt_tick_get();
    uint32_t last_tick = start_tick;
    int first_run = 1;
    MoveVisualLockWindow visual_lock_window = {0};

    // 即使关闭退出宏，也保留这些统计变量，方便后续重新打开。
    float last_pos_x = 0.0f;
    float last_pos_y = 0.0f;
    uint32_t last_move_tick = start_tick;
    uint32_t last_cmd_log_tick = 0;

    s_visual_hold_mode = 0;

    if (!pose || !pose->valid || isnan(target_x) || isinf(target_x) ||
        isnan(target_y) || isinf(target_y)) {
        char target_x_buf[12];
        char target_y_buf[12];
        motion_debug_format_float_x100(target_x_buf, sizeof(target_x_buf), target_x);
        motion_debug_format_float_x100(target_y_buf, sizeof(target_y_buf), target_y);
        LOG_I("ERROR: %s invalid target x=%s y=%s pose_valid=%d\n",
                   api_name, target_x_buf, target_y_buf, (pose != RT_NULL) ? pose->valid : 0);
        result = MOVE_RESULT_INVALID_TARGET;
        goto exit_move_to_position;
    }

    if (require_valid_grid_target && (target_row < 0 || target_col < 0)) {
        char target_x_buf[12];
        char target_y_buf[12];
        motion_debug_format_float_x100(target_x_buf, sizeof(target_x_buf), target_x);
        motion_debug_format_float_x100(target_y_buf, sizeof(target_y_buf), target_y);
        LOG_I("ERROR: %s invalid target x=%s y=%s row=%d col=%d\n",
                   api_name, target_x_buf, target_y_buf, target_row, target_col);
        result = MOVE_RESULT_INVALID_TARGET;
        goto exit_move_to_position;
    }

    last_pos_x = pose->x_cm;
    last_pos_y = pose->y_cm;
    last_move_tick = start_tick;
    move_visual_lock_window_reset(&visual_lock_window, start_tick, pose);
    profile_state.start_x_cm = pose->x_cm;
    profile_state.start_y_cm = pose->y_cm;
    profile_state.total_dist_cm = sqrtf((target_x - pose->x_cm) * (target_x - pose->x_cm) +
                                        (target_y - pose->y_cm) * (target_y - pose->y_cm));
    profile_state.planned_dist_cm = profile_state.total_dist_cm;
    profile_state.remain_dist_cm = profile_state.total_dist_cm;
    profile_state.profile_speed_limit = 0.0f;
    profile_state.active_bucket = -1;
    profile_state.active_direction = -1;
    profile_state.valid = 1u;
    profile_state.speed_profile_valid = 0u;
#if PWA_ENABLED
    g_pwa_move_delta_x_cm = 0.0f;
    g_pwa_move_delta_y_cm = 0.0f;
    g_pwa_move_target_dist_cm = profile_state.total_dist_cm;
    g_pwa_move_speed_target_pulse = 0.0f;
#endif

    if (enable_visual_track_target) {
        request_visual_tracking_target_if_needed(target_row, target_col);
    } else {
        visual_clear_target();
    }

    while (1) {
        uint32_t current_tick = rt_tick_get();
        if (enable_visual_track_target) {
            try_apply_live_visual_update(target_row, target_col, current_tick);
        }
        pose = motion_pose_get();

        if (s_motion_cancel_requested != 0u) {
            s_motion_cancel_requested = 0u;
            LOG_I("INFO: %s canceled by external request\n", api_name);
            result = MOVE_RESULT_CANCELED;
            break;
        }

        if (!pose || !pose->valid) {
            char target_x_buf[12];
            char target_y_buf[12];
            motion_debug_format_float_x100(target_x_buf, sizeof(target_x_buf), target_x);
            motion_debug_format_float_x100(target_y_buf, sizeof(target_y_buf), target_y);
            LOG_I("ERROR: %s aborted due to invalid pose target=(%s,%s)\n",
                       api_name, target_x_buf, target_y_buf);
            result = MOVE_RESULT_ABORTED;
            break;
        }

#if MOVE_TOTAL_TIMEOUT_ENABLED
        if (current_tick - start_tick > MOVE_TOTAL_TIMEOUT_MS) {
            char target_x_buf[12];
            char target_y_buf[12];
            motion_debug_format_float_x100(target_x_buf, sizeof(target_x_buf), target_x);
            motion_debug_format_float_x100(target_y_buf, sizeof(target_y_buf), target_y);
            LOG_I("ERROR: %s timeout at (%s,%s)\n", api_name, target_x_buf, target_y_buf);
            openmv_send_remap();
            buzzer_try_send(3);
            result = MOVE_RESULT_TIMEOUT;
            break;
        }
#endif

        /* 软超时硬兜底: 仅在传统超时关闭 (MOVE_TOTAL_TIMEOUT_ENABLED=0, 即 VISUAL_LOCK_FAIL
         * 和 EXPERIMENTAL_NO_VISUAL_FAIL 模式) 时编入, 避免与上面 #if MOVE_TOTAL_TIMEOUT_ENABLED
         * 块重复比较. EXPERIMENTAL 模式三大保护全关时这是唯一 hard 兜底 — 撞墙/推不动/视觉飘飞
         * 不会再让电机永远输出。命中即静默 MOVE_RESULT_TIMEOUT 退出 (不再鸣码; 运动卡死报警已下线)。
         * 性能: hot path 内 1 个无符号减+比较, < 5 cycle/iter, 20ms loop 内忽略不计。 */
#if !MOVE_TOTAL_TIMEOUT_ENABLED
        if (current_tick - start_tick > MOVE_SOFT_TIMEOUT_MS) {
            char target_x_buf[12];
            char target_y_buf[12];
            motion_debug_format_float_x100(target_x_buf, sizeof(target_x_buf), target_x);
            motion_debug_format_float_x100(target_y_buf, sizeof(target_y_buf), target_y);
            LOG_I("ERROR: %s SOFT timeout (>%ums) at (%s,%s)\n",
                       api_name, (unsigned int)MOVE_SOFT_TIMEOUT_MS, target_x_buf, target_y_buf);
            result = MOVE_RESULT_TIMEOUT;
            break;
        }
#endif

        {
            float err_x = target_x - pose->x_cm;
            float err_y = target_y - pose->y_cm;
            float dist_sq = err_x * err_x + err_y * err_y;
            float dist = sqrtf(dist_sq);

            // 2026-06-13 [visual-guide-dynamic-bucket] 视觉引导段式闭环 (move_to_position_internal
            //   主循环, 20ms tick) 按 dist 动态切桶: dist² ≤ SHORT_BUCKET_EUCLID_MAX_GRID_SQ * GRID_X_UNIT²
            //   (即 dist ≤ √800 ≈ 28.28cm = 1 格斜对角 20√2 cm) → effective_bucket = SHORT, 否则沿用
            //   g_motion_profile_bucket. 不重写 g_motion_profile_bucket 也不触发 trust 重写
            //   (避免 KF R 抖动, 视觉引导段闭环要的就是稳定). 死区 / KD 选择继续读
            //   effective_bucket; 速度曲线则使用段初固定 profile_cfg.
            const float vis_guide_threshold_sq = (float)SHORT_BUCKET_EUCLID_MAX_GRID_SQ *
                                                 GRID_X_UNIT * GRID_X_UNIT;
            const int effective_bucket = (dist_sq <= vis_guide_threshold_sq)
                                             ? MOTION_BUCKET_SHORT
                                             : g_motion_profile_bucket;
            // 回写全局, 主函数 (move_to_grid_visual_guided_float) 在段 REACHED 时读 (P0-fix-3 odom 复位)
            g_last_effective_bucket = effective_bucket;
            // 2026-07-01 [step3] 2 向 direction 改派生自 4 向 g_speed_pid_direction (删并行全局链)
            const int profile_direction = motion_profile_direction_from_speed_pid();
            const MotionProfileConfig *profile_cfg;

            profile_state.remain_dist_cm = dist;
#if PWA_ENABLED
            g_pwa_move_delta_x_cm = pose->x_cm - profile_state.start_x_cm;
            g_pwa_move_delta_y_cm = pose->y_cm - profile_state.start_y_cm;
#endif

            // [P0-fix-1 2026-06-02 第七版] REACHED 只用 deadband 判定, 删掉速度条件
            //   之前两条 OR 速度条件都不稳:
            //     - profile_speed_limit <= arrive_speed: lim 跟 dist 强绑定, 车停稳后 dist 漂 0.2-0.7cm
            //         导致 lim 7-21 永远 > arrive_speed(4 cm/s), 条件永远 false
            //     - pose_speed_mag <= arrive_speed * 1.25: 走 s_encoder_vx_body_cmps,
            //         但 isr.c 用 encoder_get_count(累计位置) 而不是 5ms 差值, 单位本身有问题
            //   死区触发 = v_x_g = v_y_g = 0 = 车物理停稳(5ms ramp 让 last_body_v* 也归零)
            //         死区本身就是"车停稳"的充分条件, 速度条件冗余且会卡死.
            //   删掉速度条件, REACHED = 死区触发. 配合分段 KP/KD, 死区在 0.5-0.7cm 范围反复触发/漏触发,
            //         几次 20ms 周期后稳定在死区内 → REACHED.
            {
                const float stop_dist_cm = (effective_bucket == MOTION_BUCKET_SHORT)
                                          ? g_pos_deadband_cm_short
                                          : (effective_bucket == MOTION_BUCKET_LONG ? g_pos_deadband_cm_long : g_pos_deadband_cm_normal);
                if (fabsf(err_x) < stop_dist_cm && fabsf(err_y) < stop_dist_cm) {
                    result = MOVE_RESULT_REACHED;
                    break;
                }
            }

#if MOVE_VISUAL_LOCK_FAIL_ENABLED
            if (enable_visual_track_target) {
            {
                uint32_t applied_seq = visual_debug_get_last_applied_seq();
                uint8_t visual_target_matches = (openmv_car_target_row == target_row &&
                                                openmv_car_target_col == target_col);

                if (!visual_target_matches || dist_sq < (MOVE_VISUAL_LOCK_MIN_ERROR_CM * MOVE_VISUAL_LOCK_MIN_ERROR_CM)) {
                    move_visual_lock_window_reset(&visual_lock_window, current_tick, pose);
                } else {
                    if (!visual_lock_window.active) {
                        move_visual_lock_window_reset(&visual_lock_window, current_tick, pose);
                    }

                    if (applied_seq != 0u && applied_seq != visual_lock_window.last_applied_seq) {
                        visual_lock_window.last_applied_seq = applied_seq;
                        visual_lock_window.new_applied_frames++;
                    }

                    if ((current_tick - visual_lock_window.start_tick_ms) >= MOVE_VISUAL_LOCK_WINDOW_MS) {
                        float pose_dx = pose->x_cm - visual_lock_window.start_x_cm;
                        float pose_dy = pose->y_cm - visual_lock_window.start_y_cm;
                        float pose_delta_sq = pose_dx * pose_dx + pose_dy * pose_dy;

                        if (visual_lock_window.new_applied_frames >= MOVE_VISUAL_LOCK_MIN_VISUAL_FRAMES &&
                            pose_delta_sq <= (MOVE_VISUAL_LOCK_MIN_POS_DELTA_CM * MOVE_VISUAL_LOCK_MIN_POS_DELTA_CM)) {
                            char pose_x_buf[12];
                            char pose_y_buf[12];
                            char err_x_buf[12];
                            char err_y_buf[12];
                            motion_debug_format_float_x100(pose_x_buf, sizeof(pose_x_buf), pose->x_cm);
                            motion_debug_format_float_x100(pose_y_buf, sizeof(pose_y_buf), pose->y_cm);
                            motion_debug_format_float_x100(err_x_buf, sizeof(err_x_buf), err_x);
                            motion_debug_format_float_x100(err_y_buf, sizeof(err_y_buf), err_y);
                            LOG_I("ERROR: %s visual lock fail tgt=(%d,%d) pose=(%s,%s) err=(%s,%s) RX=%d AP=%d TGT=%d,%d\n",
                                       api_name,
                                       target_row, target_col,
                                       pose_x_buf, pose_y_buf,
                                       err_x_buf, err_y_buf,
                                       (int)openmv_car_update_seq,
                                       (int)applied_seq,
                                       openmv_car_target_row, openmv_car_target_col);
                            result = MOVE_RESULT_VISUAL_LOCKED_NOT_REACHED;
                            break;
                        }

                        move_visual_lock_window_reset(&visual_lock_window, current_tick, pose);
                    }
                }
            }
            }
#endif

            {
                float dist_moved_sq = (pose->x_cm - last_pos_x) * (pose->x_cm - last_pos_x) +
                                      (pose->y_cm - last_pos_y) * (pose->y_cm - last_pos_y);
                if (dist_moved_sq > (MOVE_STUCK_MIN_PROGRESS_CM * MOVE_STUCK_MIN_PROGRESS_CM)) {
                    last_pos_x = pose->x_cm;
                    last_pos_y = pose->y_cm;
                    last_move_tick = current_tick;
                }
#if MOVE_STUCK_EXIT_ENABLED
                else if (current_tick - last_move_tick > MOVE_STUCK_TIMEOUT_MS) {
                    char pose_x_buf[12];
                    char pose_y_buf[12];
                    char target_x_buf[12];
                    char target_y_buf[12];
                    motion_debug_format_float_x100(pose_x_buf, sizeof(pose_x_buf), pose->x_cm);
                    motion_debug_format_float_x100(pose_y_buf, sizeof(pose_y_buf), pose->y_cm);
                    motion_debug_format_float_x100(target_x_buf, sizeof(target_x_buf), target_x);
                    motion_debug_format_float_x100(target_y_buf, sizeof(target_y_buf), target_y);
                    LOG_I("ERROR: Robot stuck at (%s,%s) moving to (%s,%s)\n",
                               pose_x_buf, pose_y_buf, target_x_buf, target_y_buf);
                    openmv_send_remap();
                    buzzer_try_send(2);
                    result = MOVE_RESULT_STUCK;
                    break;
                }
#endif
            }

            {
                float dt = (float)(current_tick - last_tick) / 1000.0f;
                if (dt < 0.001f) {
                    dt = MOVE_OUTER_LOOP_DT_S;
                }
                last_tick = current_tick;
                // 速度 planner 只按段初计划长度推进; actual pose 不反馈进 planner 位置。
                // effective_bucket 后续可能动态切 SHORT, 但只服务死区/KD, 不重开速度曲线。
                if (!profile_state.speed_profile_valid) {
                    profile_state.planned_dist_cm = profile_state.total_dist_cm;
                    profile_state.active_bucket = effective_bucket;
                    profile_state.active_direction = profile_direction;
                    profile_cfg = apply_direction_scale(profile_state.active_bucket,
                                                        profile_state.active_direction);
                    motion_speed_planner_init(&profile_state.planner,
                                              profile_cfg,
                                              profile_state.planned_dist_cm);
                    profile_state.speed_profile_valid = 1u;
                }
                motion_speed_planner_update(&profile_state.planner, dt);
                profile_state.profile_speed_limit = profile_state.planner.current_vel / 100.0f;
#if PWA_ENABLED
                {
                    float plan_vx_g = 0.0f;
                    float plan_vy_g = 0.0f;
                    float plan_v_fwd = 0.0f;
                    float plan_v_left = 0.0f;
                    if (profile_state.planned_dist_cm > 0.1f &&
                        profile_state.profile_speed_limit > 0.0f) {
                        plan_vx_g = -((target_x - profile_state.start_x_cm) /
                                      profile_state.planned_dist_cm) *
                                    profile_state.profile_speed_limit;
                        plan_vy_g = -((target_y - profile_state.start_y_cm) /
                                      profile_state.planned_dist_cm) *
                                    profile_state.profile_speed_limit;
                        global_to_robot_vel(plan_vx_g, plan_vy_g, pose->theta_deg,
                                            &plan_v_fwd, &plan_v_left);
                    }
                    g_pwa_move_speed_target_pulse = fabsf(
                        pwa_planner_lf_target_pulse_from_body(plan_v_fwd, plan_v_left, 0.0f));
                }
#endif

                {
                    float d_err_x = first_run ? 0.0f : (err_x - last_err_x) / dt;
                    float d_err_y = first_run ? 0.0f : (err_y - last_err_y) / dt;
#if !STRICT_INNER_PD_ENABLED
                    // [strict-inner-pd 2026-06-03] 旧逻辑变量 (v_profile/v_trim 路径专用), 严格独立 PD 模式不声明避免 unused warning
                    float direction_x = 0.0f;
                    float direction_y = 0.0f;
                    float v_profile_x = 0.0f;
                    float v_profile_y = 0.0f;
                    float v_trim_x = 0.0f;
                    float v_trim_y = 0.0f;
#endif
                    float v_x_g = 0.0f;
                    float v_y_g = 0.0f;
                    float v_mag = 0.0f;
                    float r_v_fwd = 0.0f;
                    float r_v_left = 0.0f;

                    first_run = 0;
                    last_err_x = err_x;
                    last_err_y = err_y;

                    // [P0-fix-1 2026-06-02 第五版] 分段 KP/KD 软切换 + 0.707cm 死区(=POS_TOLERANCE)
                    //   三种桶 NORMAL/LONG/SHORT 各对应一个 deadband 宏, 当前值都 = 0.707 (跟 tolerance 一致).
                    //   死区 < 0.707cm 时双轴都进死区 → v_x_g=v_y_g=0, 车物理停稳.
                    //   死区 >= 0.707cm 走分段 KP/KD 软切换(连续衰减), 车缓慢滑入 tolerance 触发 REACHED.
                    //   短段桶额外: KD 用 g_pos_kd_short (初值等于 POS_KD_SHORT) 抑制 angle 抖反馈.
                    {
                        float deadband_cm;
                        if (effective_bucket == MOTION_BUCKET_SHORT) {
                            deadband_cm = g_pos_deadband_cm_short;
                        } else if (effective_bucket == MOTION_BUCKET_LONG) {
                            deadband_cm = g_pos_deadband_cm_long;
                        } else {
                            deadband_cm = g_pos_deadband_cm_normal;
                        }
                        // 分段 KP/KD: 距离目标越近越软
                        float kp_use = g_pos_kp;
                        float kd_use = (effective_bucket == MOTION_BUCKET_SHORT)
                                      ? g_pos_kd_short : g_pos_kd;
                        kp_use *= pos_taper_scale_for_dist(dist,
                                                           g_pos_kp_taper_scale_1,
                                                           g_pos_kp_taper_scale_2,
                                                           g_pos_kp_taper_scale_3);
                        kd_use *= pos_taper_scale_for_dist(dist,
                                                           g_pos_kd_taper_scale_1,
                                                           g_pos_kd_taper_scale_2,
                                                           g_pos_kd_taper_scale_3);

                        const int both_in_db = (fabsf(err_x) < deadband_cm) && (fabsf(err_y) < deadband_cm);
                        if (both_in_db) {
                            // 双轴死区 → 全清, 不让 v_profile 残值推车
                            v_x_g = 0.0f;
                            v_y_g = 0.0f;
#if !STRICT_INNER_PD_ENABLED
                            // 旧逻辑专用: 严格独立 PD 模式 v_profile/v_trim 不存在 (line 2880 #if !STRICT_INNER_PD_ENABLED 不声明)
                            v_profile_x = 0.0f;
                            v_profile_y = 0.0f;
                            v_trim_x = 0.0f;
                            v_trim_y = 0.0f;
#endif
                        } else {
#if !STRICT_INNER_PD_ENABLED
                            // 旧逻辑专用: 严格独立 PD 模式不用 v_profile (合成方向)
                            if (dist > 0.1f) {
                                direction_x = -(err_x / dist);
                                direction_y = -(err_y / dist);
                                v_profile_x = direction_x * profile_state.profile_speed_limit;
                                v_profile_y = direction_y * profile_state.profile_speed_limit;
                            }
#endif
                            const float eff_err_x   = (fabsf(err_x) < deadband_cm) ? 0.0f : err_x;
#if STRICT_INNER_PD_ENABLED
                            // [strict-inner-pd 2026-06-03] 严格独立 PD 结构:
                            //   丢弃 v_profile (合成方向), 主轴 X / 副轴 Y 各跑一套独立 PD
                            //   主轴 Kp/Kd 跟 g_pos_kp/g_pos_kd 共享 (Kp<0 沿用现状符号约定)
                            //   副轴 Kp/Kd 默认跟主轴共享, 用户可独立调 (INNER_PD_Y_KP/KD)
                            //   各自独立限幅 (X_VEL_CLAMP / Y_VEL_CLAMP), 副轴不进 v_mag 合成限幅
                            //   Y setpoint 固定 = target_y, current_y 偏离后被 PD 拉回 (轴锁语义)
                            //
                            //   [2026-06-03 审查修复 A2] 主轴 v_x 限幅改用 profile_state.profile_speed_limit
                            //     (NORMAL/LONG 桶 v_max=1.0, SHORT 桶 v_max=0.6; 起步/末端按 ramp 限, 跟现状 main move 的
                            //      v_profile = direction * speed_limit 行为一致, 修主轴跑不到满速的问题)
                            //     INNER_PD_X_VEL_CLAMP 宏保留 (给"硬上限"扩展用), 严格独立 PD 模式下不引用
                            //
                            //   [2026-06-03 审查修复 B] 短段桶主轴 Kd 增强
                            //     SHORT 桶用 g_pos_kd_short 替代 g_pos_kd,
                            //     跟现状 main move 的 kd_use 按桶选逻辑对齐, 防止短段 angle 抖反馈引起 X 位置震荡
                            {
                                const int x_in_db = (fabsf(err_x) < deadband_cm);
                                const int y_in_db = (fabsf(err_y) < g_pos_deadband_cm_normal);
                                // 主轴 X Kd 按桶选 (B): SHORT 桶增强抑制 angle 抖
                                const float kd_x_eff = (effective_bucket == MOTION_BUCKET_SHORT)
                                                       ? g_pos_kd_short : g_pos_kd;
                                // 主轴 X: 独立 PD + 限幅 (A2: 限幅用 profile_state.profile_speed_limit, 跟现状 v_profile speed_limit 联动)
                                const float eff_d_err_x = x_in_db ? 0.0f : d_err_x;
                                v_x_g = g_pos_kp * (x_in_db ? 0.0f : err_x) + kd_x_eff * eff_d_err_x;
                                if (v_x_g >  profile_state.profile_speed_limit) v_x_g =  profile_state.profile_speed_limit;
                                if (v_x_g < -profile_state.profile_speed_limit) v_x_g = -profile_state.profile_speed_limit;
                                // 副轴 Y: 独立 PD + 限幅 (轴锁, Y setpoint 固定 = target, 限幅固定 INNER_PD_Y_VEL_CLAMP 防 Y 跳变爆炸)
                                const float eff_d_err_y = y_in_db ? 0.0f : d_err_y;
                                v_y_g = g_pos_kp * (y_in_db ? 0.0f : err_y) + g_pos_kd * eff_d_err_y;
                                if (v_y_g >  INNER_PD_Y_VEL_CLAMP) v_y_g =  INNER_PD_Y_VEL_CLAMP;
                                if (v_y_g < -INNER_PD_Y_VEL_CLAMP) v_y_g = -INNER_PD_Y_VEL_CLAMP;
                            }
#else
                            // 旧逻辑: 双轴进死区 + d_err 在 eff_err=0 时被截断 (跟改动前完全一致)
                            const float eff_err_y   = (fabsf(err_y) < deadband_cm) ? 0.0f : err_y;
                            const float eff_d_err_x = (eff_err_x == 0.0f) ? 0.0f : d_err_x;
                            const float eff_d_err_y = (eff_err_y == 0.0f) ? 0.0f : d_err_y;
                            v_trim_x = eff_err_x * kp_use + eff_d_err_x * kd_use;
                            v_trim_y = eff_err_y * kp_use + eff_d_err_y * kd_use;
                            v_x_g = v_profile_x + v_trim_x;
                            v_y_g = v_profile_y + v_trim_y;
#endif
                        }
                    }

#if STRICT_INNER_PD_ENABLED
                    // [strict-inner-pd 2026-06-03] 严格独立 PD 模式: v_mag 不算 (X/Y 各自独立限幅已结束)
                    v_mag = 0.0f;
#else
                    v_mag = sqrtf(v_x_g * v_x_g + v_y_g * v_y_g);
                    if (profile_state.profile_speed_limit <= 0.0f) {
                        v_x_g = 0.0f;
                        v_y_g = 0.0f;
                        v_mag = 0.0f;
                    } else if (v_mag > 0.001f) {
                        v_x_g = (v_x_g / v_mag) * profile_state.profile_speed_limit;
                        v_y_g = (v_y_g / v_mag) * profile_state.profile_speed_limit;
                        v_mag = profile_state.profile_speed_limit;
                    }
#endif

                    global_to_robot_vel(v_x_g, v_y_g, pose->theta_deg, &r_v_fwd, &r_v_left);

                    joystick_vel.vx = r_v_fwd;
                    joystick_vel.vy = r_v_left;
                    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
                    SysAnglePID_flag = 1;
                    joystick_vel.omega = 0.0f;
                    if (last_cmd_log_tick == 0 || (current_tick - last_cmd_log_tick) >= 200) {
                        last_cmd_log_tick = current_tick;
                        LOG_I("[AUTO CMD] %s tgt_cm=(%d,%d) pose_cm=(%d,%d,%d) err_cm=(%d,%d) joy_x100=(%d,%d,%d) lim_x100=%d\n",
                                   api_name,
                                   (int)target_x, (int)target_y,
                                   (int)pose->x_cm, (int)pose->y_cm, (int)pose->theta_deg,
                                   (int)err_x, (int)err_y,
                                   (int)(joystick_vel.vx * 100.0f),
                                   (int)(joystick_vel.vy * 100.0f),
                                   (int)(joystick_vel.omega * 100.0f),
                                   (int)(profile_state.profile_speed_limit * 100.0f));
                    }
                }
            }
        }

        rt_thread_mdelay(MOVE_OUTER_LOOP_DT_MS);
    }

exit_move_to_position:
    joystick_vel.vx = 0.0f;
    joystick_vel.vy = 0.0f;
    joystick_vel.omega = 0.0f;
#if PWA_ENABLED
    g_pwa_move_speed_target_pulse = 0.0f;
#endif
    update_motion_state();
    s_visual_hold_mode = 1;
    s_last_move_result = result;
    return result;
}

MoveResult move_to_position(float target_x, float target_y) {
    int target_row = (int)((target_y + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1;
    int target_col = (int)((target_x + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1;
    uint8_t enable_visual_track_target = is_move_target_visual_ab_enabled();
    return move_to_position_internal(target_x, target_y,
                                     target_row, target_col,
                                     1u, enable_visual_track_target,
                                     "move_to_position");
}

MoveResult move_to_position_continuous(float target_x, float target_y) {
    return move_to_position_internal(target_x, target_y,
                                     -1, -1,
                                     0u, 0u,
                                     "move_to_position_continuous");
}

MoveResult move_to_grid(int row, int col) {
    float target_x = (float)(col + 1) * GRID_X_UNIT;
    float target_y = (float)(row + 1) * GRID_Y_UNIT;
    if (row < 0 || col < 0) {
        s_last_move_result = MOVE_RESULT_INVALID_TARGET;
        return MOVE_RESULT_INVALID_TARGET;
    }
    return move_to_position(target_x, target_y);
}

#if ODOM_ONLY_MOTION_ENABLED
static void odom_only_set_leg_direction(float dx_cm, float dy_cm)
{
    int grid_dx = 0;
    int grid_dy = 0;

    if (fabsf(dy_cm) >= fabsf(dx_cm)) {
        grid_dx = (dy_cm >= 0.0f) ? 1 : -1;
    } else {
        grid_dy = (dx_cm >= 0.0f) ? 1 : -1;
    }

    g_speed_pid_direction = motion_speed_pid_dir_from_global_dxdy(grid_dx, grid_dy);
}

static MoveResult move_to_odom_only_leg(float target_x, float target_y,
                                        const char *leg_name)
{
    const ObserverPose *pose = motion_pose_get();
    float dx_cm;
    float dy_cm;

    if (!pose || !pose->valid) {
        s_last_move_result = MOVE_RESULT_ABORTED;
        return MOVE_RESULT_ABORTED;
    }

    dx_cm = target_x - pose->x_cm;
    dy_cm = target_y - pose->y_cm;
    if (fabsf(dx_cm) < g_pos_deadband_cm_normal &&
        fabsf(dy_cm) < g_pos_deadband_cm_normal) {
        return MOVE_RESULT_REACHED;
    }

    odom_only_set_leg_direction(dx_cm, dy_cm);
    return move_to_position_internal(target_x, target_y,
                                     -1, -1,
                                     0u, 0u,
                                     leg_name);
}

MoveResult move_to_grid_odom_only_float(float target_row_1based, float target_col_1based)
{
    if (target_row_1based <= 0.0f || target_col_1based <= 0.0f ||
        isnan(target_row_1based) || isinf(target_row_1based) ||
        isnan(target_col_1based) || isinf(target_col_1based)) {
        char target_row_buf[12];
        char target_col_buf[12];
        motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
        motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
        LOG_I("[ODOM_ONLY] invalid target row=%s col=%s\n", target_row_buf, target_col_buf);
        s_last_move_result = MOVE_RESULT_INVALID_TARGET;
        return MOVE_RESULT_INVALID_TARGET;
    }

    {
        float target_x = target_col_1based * GRID_X_UNIT;
        float target_y = target_row_1based * GRID_Y_UNIT;
        char target_row_buf[12];
        char target_col_buf[12];
        char target_x_buf[12];
        char target_y_buf[12];

        motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
        motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
        motion_debug_format_float_x100(target_x_buf, sizeof(target_x_buf), target_x);
        motion_debug_format_float_x100(target_y_buf, sizeof(target_y_buf), target_y);
        LOG_I("[ODOM_ONLY] target grid=(%s,%s) cm=(%s,%s)\n",
              target_row_buf, target_col_buf, target_x_buf, target_y_buf);

        return move_to_position_internal(target_x, target_y,
                                         -1, -1,
                                         0u, 0u,
                                         "odom_only_grid");
    }
}

MoveResult move_to_grid_odom_only_polyline_float(float target_row_1based, float target_col_1based)
{
    if (target_row_1based <= 0.0f || target_col_1based <= 0.0f ||
        isnan(target_row_1based) || isinf(target_row_1based) ||
        isnan(target_col_1based) || isinf(target_col_1based)) {
        char target_row_buf[12];
        char target_col_buf[12];
        motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
        motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
        LOG_I("[ODOM_ONLY] invalid polyline target row=%s col=%s\n",
              target_row_buf, target_col_buf);
        s_last_move_result = MOVE_RESULT_INVALID_TARGET;
        return MOVE_RESULT_INVALID_TARGET;
    }

    {
        const ObserverPose *pose = motion_pose_get();
        float target_x = target_col_1based * GRID_X_UNIT;
        float target_y = target_row_1based * GRID_Y_UNIT;
        float dx_cm;
        float dy_cm;
        const char *path_name;
        MoveResult result = MOVE_RESULT_REACHED;
        char target_row_buf[12];
        char target_col_buf[12];

        if (!pose || !pose->valid) {
            LOG_I("[ODOM_ONLY] invalid pose before polyline grid move\n");
            s_last_move_result = MOVE_RESULT_ABORTED;
            return MOVE_RESULT_ABORTED;
        }

        dx_cm = target_x - pose->x_cm;
        dy_cm = target_y - pose->y_cm;
        path_name = (fabsf(dx_cm) >= fabsf(dy_cm)) ? "X->Y" : "Y->X";
        motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
        motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
        LOG_I("[ODOM_ONLY] polyline target grid=(%s,%s) path=%s\n",
              target_row_buf, target_col_buf,
              path_name);

        if (fabsf(dx_cm) >= fabsf(dy_cm)) {
            result = move_to_odom_only_leg(target_x, pose->y_cm, "odom_task_x");
            if (result != MOVE_RESULT_REACHED) {
                return result;
            }
            result = move_to_odom_only_leg(target_x, target_y, "odom_task_y");
        } else {
            result = move_to_odom_only_leg(pose->x_cm, target_y, "odom_task_y");
            if (result != MOVE_RESULT_REACHED) {
                return result;
            }
            result = move_to_odom_only_leg(target_x, target_y, "odom_task_x");
        }

        return result;
    }
}
#endif

void visual_guide_set_axis_lock_enabled(uint8_t enable)
{
#if STRICT_INNER_PD_ENABLED
    // [strict-inner-pd 2026-06-03] 严格独立 PD 模式: 强制关闭外层 axis_lock
    //   用户原话: "我设计的轴锁启用时, 原有的轴锁就不启用"
    //   内层独立 PD 自己锁副轴 (Y setpoint = target, current 偏离后被 PD 拉回)
    //   外层 axis_lock_enable 强制失效 -> move_to_grid_visual_guided_float:3167
    //     的 if (visual_guide_is_axis_lock_enabled() ...) 永远不进入
    //   -> target_y 永远是真目标 (不是段起点), Y 朝真目标走
    //   -> 内层独立 PD 自动用 err_y = target_y - current_y 拉回
    //   避免双重锁冲突 (外层钉 target_y + 内层独立 PD 拉回, 功能重复且语义不清)
    (void)enable;  // 严格独立 PD 模式忽略 enable 参数
    s_visual_guide_axis_lock_enabled = 0u;
#else
    s_visual_guide_axis_lock_enabled = enable ? 1u : 0u;
#endif
}

uint8_t visual_guide_is_axis_lock_enabled(void)
{
    return s_visual_guide_axis_lock_enabled;
}

MoveResult move_to_grid_visual_guided_float(float target_row_1based, float target_col_1based)
{
    const float tgt_row_f = (float)target_row_1based;
    const float tgt_col_f = (float)target_col_1based;
    const int target_row_display = visual_guide_target_to_display_1based(target_row_1based);
    const int target_col_display = visual_guide_target_to_display_1based(target_col_1based);
    const uint32_t total_start = rt_tick_get();
    int data_retry = 0;
    int current_segment_index = 1;
    float post_diff_row = 0.0f;
    float post_diff_col = 0.0f;
    uint8_t post_valid = 0u;
    uint8_t can_continue = 0u;
    VisualGuideReviewState review_state = VISUAL_GUIDE_REVIEW_DENIED;
    float initial_abs_row = 0.0f;
    float initial_abs_col = 0.0f;
    uint8_t axis_lock_enabled = 0u;
    uint8_t lock_is_horizontal = 0u;
    #define VIS_GUIDE_DATA_RETRY_MAX  (20)

    if (target_row_1based <= 0.0f || target_col_1based <= 0.0f) {
        char target_row_buf[12];
        char target_col_buf[12];
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_no_new_abs_relax_reset_streak_locked();
        rt_hw_interrupt_enable(level);
        visual_guide_debug_clear_status();
        s_last_move_result = MOVE_RESULT_INVALID_TARGET;
        motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
        motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
        LOG_I("[VIS_GUIDE] invalid target row=%s col=%s\n", target_row_buf, target_col_buf);
        return MOVE_RESULT_INVALID_TARGET;
    }

    {
        rt_base_t level = rt_hw_interrupt_disable();
        if (!s_visual_guide_action_state.active ||
            !visual_guide_target_match(s_visual_guide_action_state.target_row_grid, target_row_1based) ||
            !visual_guide_target_match(s_visual_guide_action_state.target_col_grid, target_col_1based)) {
            char target_row_buf[12];
            char target_col_buf[12];
            visual_guide_no_new_abs_relax_reset_streak_locked();
            visual_guide_action_begin_locked(target_row_1based, target_col_1based);
            visual_guide_debug_clear_status_locked();
            motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
            motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
            LOG_I("[VIS_GUIDE] new action → target grid (%s,%s)\n",
                       target_row_buf, target_col_buf);
        }
        current_segment_index = (int)s_visual_guide_action_state.used_segments + 1;
        rt_hw_interrupt_enable(level);
    }

#if !VIS_GUIDE_DEBUG_DISABLE_MAX_ITERATIONS
    if (current_segment_index > VISUAL_GUIDE_MAX_ITERATIONS) {
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_no_new_abs_relax_reset_streak_locked();
        visual_guide_action_reset_locked();
        visual_guide_debug_clear_status_locked();
        rt_hw_interrupt_enable(level);
        s_last_move_result = MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
        /* 码 7: 段迭代上限 (套娃重试 > VISUAL_GUIDE_MAX_ITERATIONS), 视觉段层套娃 */
        buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_RETRY_LOOP);
        LOG_I("[VIS_GUIDE] max iterations (%d) exhausted before segment %d\n",
                   VISUAL_GUIDE_MAX_ITERATIONS, current_segment_index);
        return MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
    }
#endif

    while (1) {
        OpenmvAbsDebugSnapshot snap;
        uint32_t now = rt_tick_get();
        int read_ok;

#if !VIS_GUIDE_DEBUG_DISABLE_OUTER_TIMEOUT
        if ((now - total_start) > VISUAL_GUIDE_TOTAL_TIMEOUT_MS) {
            rt_base_t level = rt_hw_interrupt_disable();
            visual_guide_no_new_abs_relax_reset_streak_locked();
            visual_guide_action_reset_locked();
            visual_guide_debug_clear_status_locked();
            rt_hw_interrupt_enable(level);
            s_last_move_result = MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
            /* 码 6: 视觉数据流故障 (外层 15s 总超时, 多为 ABS 链路 / 帧识别长期失败) */
            buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_DATA_FAIL);
            LOG_I("[VIS_GUIDE] total timeout before segment %d, retries=%d\n",
                       current_segment_index, data_retry);
            return MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
        }
#endif

        read_ok = openmv_abs_debug_snapshot_read(&snap);
        if (!read_ok || !snap.valid || !snap.parse_ok) {
            data_retry++;
#if !VIS_GUIDE_DEBUG_DISABLE_DATA_RETRY
            if (data_retry > VIS_GUIDE_DATA_RETRY_MAX) {
                rt_base_t level = rt_hw_interrupt_disable();
                visual_guide_no_new_abs_relax_reset_streak_locked();
                visual_guide_action_reset_locked();
                visual_guide_debug_clear_status_locked();
                rt_hw_interrupt_enable(level);
                s_last_move_result = MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
                /* 码 6: ABS snapshot 反复无效 (parse fail / CRC fail), 视觉数据流问题 */
                buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_DATA_FAIL);
                LOG_I("[VIS_GUIDE] abs data invalid %d times before segment %d, abort\n",
                           data_retry, current_segment_index);
                return MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
            }
#endif
            LOG_I("[VIS_GUIDE] abs snapshot invalid (retry %d), retrying...\n", data_retry);
            rt_thread_mdelay(150);
            continue;
        }
        if ((now - snap.tick_ms) > ABS_FRESHNESS_MAX_MS) {
            data_retry++;
#if !VIS_GUIDE_DEBUG_DISABLE_DATA_RETRY
            if (data_retry > VIS_GUIDE_DATA_RETRY_MAX) {
                rt_base_t level = rt_hw_interrupt_disable();
                visual_guide_no_new_abs_relax_reset_streak_locked();
                visual_guide_action_reset_locked();
                visual_guide_debug_clear_status_locked();
                rt_hw_interrupt_enable(level);
                s_last_move_result = MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
                /* 码 6: ABS 长期 stale (>ABS_FRESHNESS_MAX_MS) 反复重试失败, 视觉数据流断 */
                buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_DATA_FAIL);
                LOG_I("[VIS_GUIDE] abs stale %d times before segment %d, abort\n",
                           data_retry, current_segment_index);
                return MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
            }
#endif
            LOG_I("[VIS_GUIDE] abs stale age=%ums (retry %d), retrying...\n",
                       (unsigned)(now - snap.tick_ms), data_retry);
            rt_thread_mdelay(150);
            continue;
        }

        {
            float diff_row = fabsf(snap.abs_row - tgt_row_f);
            float diff_col = fabsf(snap.abs_col - tgt_col_f);
            float abs_x_cm = snap.abs_col * GRID_X_UNIT;
            float abs_y_cm = snap.abs_row * GRID_Y_UNIT;
            float scale = visual_guide_get_segment_scale(current_segment_index);
            float step_cm_x = GRID_X_UNIT * scale;
            float step_cm_y = GRID_Y_UNIT * scale;
            float seg_delta_x, seg_delta_y, seg_target_x, seg_target_y;
            MoveResult seg_result;
            float arr_thresh = visual_guide_get_segment_arrival_threshold(current_segment_index);

            if (initial_abs_row == 0.0f && initial_abs_col == 0.0f) {
                initial_abs_row = snap.abs_row;
                initial_abs_col = snap.abs_col;
                if (visual_guide_is_axis_lock_enabled() &&
                    (solver_next_dir == 'L' || solver_next_dir == 'R')) {
                    axis_lock_enabled = 1u;
                    lock_is_horizontal = 1u;
                } else if (visual_guide_is_axis_lock_enabled() &&
                           (solver_next_dir == 'U' || solver_next_dir == 'D')) {
                    axis_lock_enabled = 1u;
                    lock_is_horizontal = 0u;
                }
            }

            if (axis_lock_enabled) {
                float dominant_diff = lock_is_horizontal ? diff_col : diff_row;
                if (dominant_diff < arr_thresh) {
                    axis_lock_enabled = 0u;
                }
            }

            if (axis_lock_enabled) {
                if (lock_is_horizontal) {
                    seg_delta_x = (tgt_col_f - snap.abs_col) * step_cm_x;
                    seg_delta_y = 0.0f;
                    seg_target_x = abs_x_cm + seg_delta_x;
                    seg_target_y = initial_abs_row * GRID_Y_UNIT;
                } else {
                    seg_delta_x = 0.0f;
                    seg_delta_y = (tgt_row_f - snap.abs_row) * step_cm_y;
                    seg_target_x = initial_abs_col * GRID_X_UNIT;
                    seg_target_y = abs_y_cm + seg_delta_y;
                }
            } else {
                seg_delta_x = (tgt_col_f - snap.abs_col) * step_cm_x;
                seg_delta_y = (tgt_row_f - snap.abs_row) * step_cm_y;
                seg_target_x = abs_x_cm + seg_delta_x;
                seg_target_y = abs_y_cm + seg_delta_y;
            }

            {
                char abs_row_buf[12];
                char abs_col_buf[12];
                char diff_row_buf[12];
                char diff_col_buf[12];
                motion_debug_format_float_x100(abs_row_buf, sizeof(abs_row_buf), snap.abs_row);
                motion_debug_format_float_x100(abs_col_buf, sizeof(abs_col_buf), snap.abs_col);
                motion_debug_format_float_x100(diff_row_buf, sizeof(diff_row_buf), diff_row);
                motion_debug_format_float_x100(diff_col_buf, sizeof(diff_col_buf), diff_col);
                LOG_I("[VIS_GUIDE] seg%d: abs=(%s,%s) diff=(%s,%s)%s\n",
                           current_segment_index, abs_row_buf, abs_col_buf, diff_row_buf, diff_col_buf,
                           axis_lock_enabled ? (lock_is_horizontal ? " [lockH]" : " [lockV]") : "");
            }

            {
                uint8_t dominant_arrived = lock_is_horizontal
                    ? (diff_col < arr_thresh)
                    : (diff_row < arr_thresh);
                uint8_t full_arrived = (diff_row < arr_thresh &&
                                        diff_col < arr_thresh);
                uint8_t arrived = axis_lock_enabled ? dominant_arrived : full_arrived;

                // 轴锁只负责粗对齐主轴；若副轴仍有明显误差，必须释放轴锁继续做二维精修。
                // 否则像“水平到观察位，但终点还带纵向碰撞补偿”的情况会被提前误判为到位。
                if (axis_lock_enabled && dominant_arrived && !full_arrived) {
                    char diff_row_buf[12];
                    char diff_col_buf[12];
                    motion_debug_format_float_x100(diff_row_buf, sizeof(diff_row_buf), diff_row);
                    motion_debug_format_float_x100(diff_col_buf, sizeof(diff_col_buf), diff_col);
                    LOG_I("[VIS_GUIDE] seg%d: release axis lock for orthogonal refine diff=(%s,%s)\n",
                               current_segment_index, diff_row_buf, diff_col_buf);
                    axis_lock_enabled = 0u;
                    continue;
                }

                if (arrived) {
                    rt_base_t level = rt_hw_interrupt_disable();
                    visual_guide_no_new_abs_relax_reset_streak_locked();
                    visual_guide_action_reset_locked();
                    visual_guide_debug_clear_status_locked();
                    rt_hw_interrupt_enable(level);
                    s_last_move_result = MOVE_RESULT_REACHED;
                    char abs_row_buf[12];
                    char abs_col_buf[12];
                    char target_row_buf[12];
                    char target_col_buf[12];
                    motion_debug_format_float_x100(abs_row_buf, sizeof(abs_row_buf), snap.abs_row);
                    motion_debug_format_float_x100(abs_col_buf, sizeof(abs_col_buf), snap.abs_col);
                    motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
                    motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
                    LOG_I("[VIS_GUIDE] ARRIVED before seg%d at grid (%s,%s) abs=(%s,%s)\n",
                               current_segment_index, target_row_buf, target_col_buf,
                               abs_row_buf, abs_col_buf);
                    return MOVE_RESULT_REACHED;
                }
            }

            pose_observer_reset(abs_x_cm, abs_y_cm, current_angle);
            // 段前: KF + FLW 基线跟 ABS 同步 (跟 set_current_position_from_abs_grid 一致)
            //   让 g_simple_kf.x/y 跟 current_position 在段前完全对齐
            {
                rt_base_t level = rt_hw_interrupt_disable();
                simple_kf_init(&g_simple_kf, abs_x_cm, abs_y_cm);
#if !FOLLOWER_DISABLED
                apply_follower_trust_override(&g_simple_kf);
                s_follower5_last = encoder_data5_position;
                s_follower6_last = encoder_data6_position;
#endif
#if FOLLOWER_AS_ODOM_CURRENT
                // [follower-as-odom 2026-06-03] 段前 ABS reset 直接同步 current_position.
                //   pose_observer_publish_locked 在 5ms 周期被 #if 跳过 (新模式让位给
                //   从动轮积分), 段前显式补齐: 段起点 = ABS, 段内从动轮积分从 0 增量开始
                //   (s_follower5/6_last 上面已重置到当前编码器值). 原流程 (本宏=0) 行为
                //   完全一致: observer_pose 通过 publish_locked 写回 current_position.
                current_position.x = abs_x_cm;
                current_position.y = abs_y_cm;
#endif
                rt_hw_interrupt_enable(level);
            }
            {
                char abs_x_buf[12];
                char abs_y_buf[12];
                char scale_buf[12];
                char tgt_x_buf[12];
                char tgt_y_buf[12];
                char delta_x_buf[12];
                char delta_y_buf[12];
                motion_debug_format_float_x100(abs_x_buf, sizeof(abs_x_buf), abs_x_cm);
                motion_debug_format_float_x100(abs_y_buf, sizeof(abs_y_buf), abs_y_cm);
                motion_debug_format_float_x100(scale_buf, sizeof(scale_buf), scale);
                motion_debug_format_float_x100(tgt_x_buf, sizeof(tgt_x_buf), seg_target_x);
                motion_debug_format_float_x100(tgt_y_buf, sizeof(tgt_y_buf), seg_target_y);
                motion_debug_format_float_x100(delta_x_buf, sizeof(delta_x_buf), seg_delta_x);
                motion_debug_format_float_x100(delta_y_buf, sizeof(delta_y_buf), seg_delta_y);
                LOG_I("[VIS_GUIDE] seg%d: abs_pos=(%s,%s)cm scale=%s target=(%s,%s)cm delta=(%s,%s)cm\n",
                           current_segment_index, abs_x_buf, abs_y_buf, scale_buf,
                           tgt_x_buf, tgt_y_buf, delta_x_buf, delta_y_buf);
            }

            seg_result = move_to_position_internal(
                seg_target_x, seg_target_y,
                -1, -1,
                0u,
                0u,
                "vis_guide_seg"
            );

            LOG_I("[VIS_GUIDE] seg%d: seg_result=%s\n",
                       current_segment_index, move_result_name(seg_result));

            if (seg_result == MOVE_RESULT_ABORTED || seg_result == MOVE_RESULT_INVALID_TARGET) {
                rt_base_t level = rt_hw_interrupt_disable();
                visual_guide_action_reset_locked();
                visual_guide_debug_clear_status_locked();
                rt_hw_interrupt_enable(level);
                s_last_move_result = seg_result;
                return seg_result;
            }
        }

        break;
    }

    {
        OpenmvAbsCommittedSnapshot post_ref_snap = {0};
        uint32_t post_ref_seq = 0u;
        if (openmv_abs_committed_snapshot_read(&post_ref_snap) && post_ref_snap.valid) {
            post_ref_seq = post_ref_snap.seq;
        } else {
            post_ref_seq = openmv_abs_update_seq;
        }
        review_state = visual_guide_run_post_check(target_row_1based,
                                                   target_col_1based,
                                                   current_segment_index,
                                                   post_ref_seq,
                                                   &post_diff_row,
                                                   &post_diff_col,
                                                   &post_valid);

        if (review_state == VISUAL_GUIDE_REVIEW_REACHED) {
            // [P0-fix-3 2026-06-02] 短段完成后 odom / EKF 校正
            //   背景: 短段 (g_motion_profile_bucket == MOTION_BUCKET_SHORT) 执行过程中
            //         可能因为 PD 过激 (即便加了 P0-1 deadband) 仍残留 1-2cm odom 漂移.
            //         debug3 (9,2) 段 46 拍震荡后续 (2.75, 2.00) 长段就走偏了, 偏差 18cm 触发 STALE_ABS.
            //   修法: 段 REACHED 时读最新 committed ABS, 用它重置 observer + KF + 编码器基线.
            //         跟 line 3164 段前 reset 用的是同一逻辑, 但时机改在"段后", 抹掉本段漂移.
            //   触发条件: 短段桶才需要; 默认段 odom 稳, 不强制 reset 避免引入 ABS 噪声.
            //   容错: ABS 拿不到时跳过 (post_check 阶段不更新 commit snapshot 时发生, 极少见).
            // 2026-06-13 [visual-guide-dynamic-bucket] 改成读 g_last_effective_bucket 而不是 g_motion_profile_bucket,
            //   因为视觉引导段式闭环跑 N 段, 每段 dist 在变化, effective_bucket 在 NORMAL ↔ SHORT 之间动态切.
            //   段 REACHED 时 effective_bucket 必定是 SHORT (REACHED 判定 dist < 0.707cm 远小于 28.28cm 阈值),
            //   所以这段判断实际等价原版 (动态切桶后, 段尾总是走 odom 复位).
            if (g_last_effective_bucket == MOTION_BUCKET_SHORT) {
                OpenmvAbsCommittedSnapshot post_reset_snap = {0};
                if (openmv_abs_committed_snapshot_read(&post_reset_snap) && post_reset_snap.valid) {
                    float abs_x_cm = post_reset_snap.abs_col * GRID_X_UNIT;
                    float abs_y_cm = post_reset_snap.abs_row * GRID_Y_UNIT;
                    pose_observer_reset(abs_x_cm, abs_y_cm, current_angle);
                    rt_base_t level2 = rt_hw_interrupt_disable();
                    simple_kf_init(&g_simple_kf, abs_x_cm, abs_y_cm);
#if !FOLLOWER_DISABLED
                    apply_follower_trust_override(&g_simple_kf);
                    s_follower5_last = encoder_data5_position;
                    s_follower6_last = encoder_data6_position;
#endif
#if FOLLOWER_AS_ODOM_CURRENT
                    // [follower-as-odom 2026-06-03] 短段后 ABS reset 同步 current_position
                    //   (语义跟 3340 处段前 reset 一致, 抹掉本段从动轮累积漂移)
                    current_position.x = abs_x_cm;
                    current_position.y = abs_y_cm;
#endif
                    rt_hw_interrupt_enable(level2);
                    LOG_I("[VIS_GUIDE] [P0-fix-3] short-seg odom reset ABS=(%d,%d)cm seq=%u\n",
                               (int)abs_x_cm, (int)abs_y_cm,
                               (unsigned int)post_reset_snap.seq);
                }
            }
            rt_base_t level = rt_hw_interrupt_disable();
            visual_guide_no_new_abs_relax_reset_streak_locked();
            visual_guide_action_reset_locked();
            visual_guide_debug_clear_status_locked();
            rt_hw_interrupt_enable(level);
            s_last_move_result = MOVE_RESULT_REACHED;
            LOG_I("[VIS_GUIDE] ARRIVED after seg%d at grid (%d,%d) via stable post-check\n",
                       current_segment_index, target_row_display, target_col_display);
            return MOVE_RESULT_REACHED;
        }

#if !VIS_GUIDE_DEBUG_DISABLE_STALE_ABORT
        if (review_state == VISUAL_GUIDE_REVIEW_STALE_ABS) {
            rt_base_t level = rt_hw_interrupt_disable();
            visual_guide_no_new_abs_relax_reset_streak_locked();
            s_visual_guide_action_state.used_segments = (uint8_t)current_segment_index;
            s_visual_guide_segment_status.can_continue = 0u;
            s_visual_guide_segment_status.review_state = VISUAL_GUIDE_REVIEW_STALE_ABS;
            rt_hw_interrupt_enable(level);
            s_last_move_result = MOVE_RESULT_VISUAL_SEGMENT_STALE_ABS;
            LOG_I("[VIS_GUIDE] seg%d done, stable review saw stale ABS cluster, wait fresh review before continue\n",
                       current_segment_index);
            return MOVE_RESULT_VISUAL_SEGMENT_STALE_ABS;
        }
#endif

        if (review_state == VISUAL_GUIDE_REVIEW_DENIED &&
            current_segment_index < VIS_GUIDE_SEGMENTS_PER_ACTION &&
            current_segment_index < VISUAL_GUIDE_MAX_ITERATIONS &&
            post_valid &&
            post_diff_row <= VIS_GUIDE_CONTINUE_MAX_ERROR_GRID &&
            post_diff_col <= VIS_GUIDE_CONTINUE_MAX_ERROR_GRID) {
            can_continue = 1u;
        } else if (review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME &&
                   current_segment_index < VIS_GUIDE_SEGMENTS_PER_ACTION &&
                   current_segment_index < VISUAL_GUIDE_MAX_ITERATIONS) {
            can_continue = 1u;
        }
#if VIS_GUIDE_DEBUG_DISABLE_DENIED
        if (!can_continue && review_state == VISUAL_GUIDE_REVIEW_DENIED &&
            current_segment_index < VIS_GUIDE_SEGMENTS_PER_ACTION) {
            can_continue = 1u;
        }
#endif
    }

    {
        rt_base_t level = rt_hw_interrupt_disable();
        if (can_continue && review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
            visual_guide_no_new_abs_relax_record_locked();
        } else {
            visual_guide_no_new_abs_relax_reset_streak_locked();
        }
        s_visual_guide_action_state.used_segments = (uint8_t)current_segment_index;
        s_visual_guide_segment_status.can_continue = can_continue;
        s_visual_guide_segment_status.review_state = review_state;
        rt_hw_interrupt_enable(level);
    }

    if (can_continue) {
        s_last_move_result = MOVE_RESULT_VISUAL_SEGMENT_LIMIT;
        {
            char dr_buf[12];
            char dc_buf[12];
            char thr_buf[12];
            motion_debug_format_float_x100(dr_buf, sizeof(dr_buf), post_diff_row);
            motion_debug_format_float_x100(dc_buf, sizeof(dc_buf), post_diff_col);
            motion_debug_format_float_x100(thr_buf, sizeof(thr_buf), VIS_GUIDE_CONTINUE_MAX_ERROR_GRID);
            if (review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
                LOG_I("[VIS_GUIDE] seg%d done, no new ABS after stable review, relax continue seg%d ref=%u last=%u\n",
                           current_segment_index, current_segment_index + 1,
                           (unsigned int)s_visual_guide_segment_status.ref_seq,
                           (unsigned int)s_visual_guide_segment_status.last_seq);
            } else {
                LOG_I("[VIS_GUIDE] seg%d done, can continue seg%d after stable review (remain=%s,%s threshold<=%s)\n",
                           current_segment_index, current_segment_index + 1,
                           dr_buf, dc_buf, thr_buf);
            }
        }
        return MOVE_RESULT_VISUAL_SEGMENT_LIMIT;
    }

    {
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_no_new_abs_relax_reset_streak_locked();
        visual_guide_action_reset_locked();
        rt_hw_interrupt_enable(level);
    }

    if (current_segment_index >= VIS_GUIDE_SEGMENTS_PER_ACTION ||
        current_segment_index >= VISUAL_GUIDE_MAX_ITERATIONS) {
        s_last_move_result = MOVE_RESULT_VISUAL_SEGMENT_FORCED_PASS;
        {
            char dr_buf[12];
            char dc_buf[12];
            motion_debug_format_float_x100(dr_buf, sizeof(dr_buf), post_diff_row);
            motion_debug_format_float_x100(dc_buf, sizeof(dc_buf), post_diff_col);
            LOG_I("[VIS_GUIDE] seg%d done, no segment budget left after stable review, force pass remain=(%s,%s) valid=%d\n",
                       current_segment_index, dr_buf, dc_buf, post_valid ? 1 : 0);
        }
        return MOVE_RESULT_VISUAL_SEGMENT_FORCED_PASS;
    }

    s_last_move_result = MOVE_RESULT_VISUAL_SEGMENT_DENIED;
    {
        char dr_buf[12];
        char dc_buf[12];
        char thr_buf[12];
        motion_debug_format_float_x100(dr_buf, sizeof(dr_buf), post_diff_row);
        motion_debug_format_float_x100(dc_buf, sizeof(dc_buf), post_diff_col);
        motion_debug_format_float_x100(thr_buf, sizeof(thr_buf), VIS_GUIDE_CONTINUE_MAX_ERROR_GRID);
        LOG_I("[VIS_GUIDE] seg%d done, continue denied after stable review remain=(%s,%s) valid=%d threshold<=%s\n",
                   current_segment_index, dr_buf, dc_buf,
                   post_valid ? 1 : 0, thr_buf);
    }
    return MOVE_RESULT_VISUAL_SEGMENT_DENIED;
}

MoveResult move_to_grid_visual_guided(int target_row_1based, int target_col_1based)
{
    return move_to_grid_visual_guided_float((float)target_row_1based,
                                            (float)target_col_1based);
}

// 位置校验函数：与OpenMV通信校正位置
// 返回值：1=MATCH, 0=MISMATCH并已校正, -1=超时失败
// Position interpolation helper for Pure Pursuit
#if PP_ENABLED
static PathPoint get_lookahead_point(PathPoint* path, int num_points, float current_x, float current_y, float L_d, int* current_segment) {
    PathPoint target = path[*current_segment];
    float best_dist = 0;
    
    // Search forward from the current segment
    for (int i = *current_segment; i < num_points - 1; i++) {
        PathPoint p1 = path[i];
        PathPoint p2 = path[i+1];
        
        // Vector from p1 to p2
        float dx = p2.x - p1.x;
        float dy = p2.y - p1.y;
        float len2 = dx*dx + dy*dy;
        
        if (len2 < 1e-4f) continue;
        
        // Vector from p1 to current position
        float fx = p1.x - current_x;
        float fy = p1.y - current_y;
        
        // Solve quadratic equation for intersection of circle (radius L_d) with line segment
        float a = len2;
        float b = 2.0f * (fx * dx + fy * dy);
        float c = (fx * fx + fy * fy) - L_d * L_d;
        
        float discriminant = b * b - 4.0f * a * c;
        if (discriminant >= 0) {
            discriminant = sqrtf(discriminant);
            float t1 = (-b - discriminant) / (2.0f * a);
            float t2 = (-b + discriminant) / (2.0f * a);
            
            // We want the furthest point on the segment
            if (t2 >= 0.0f && t2 <= 1.0f) {
                target.x = p1.x + t2 * dx;
                target.y = p1.y + t2 * dy;
                *current_segment = i;
                return target;
            } else if (t1 >= 0.0f && t1 <= 1.0f) {
                target.x = p1.x + t1 * dx;
                target.y = p1.y + t1 * dy;
                *current_segment = i;
                return target;
            }
        }
    }
    
    // If no intersection found, just return the end of the path if we are close
    target = path[num_points - 1];
    return target;
}
#endif /* get_lookahead_point */

#if PP_ENABLED
void move_pure_pursuit(PathPoint* path, int num_points) {
    if (num_points < 1) return;
    const ObserverPose *pose = motion_pose_get();
    int target_row = (int)((path[num_points - 1].y + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1;
    int target_col = (int)((path[num_points - 1].x + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1;
    
    int current_segment = 0;
    PathPoint final_point = path[num_points - 1];
    
    uint32_t start_tick = rt_tick_get();
    uint32_t last_tick = start_tick;
    
    float last_pos_x = pose->x_cm;
    float last_pos_y = pose->y_cm;
    uint32_t last_move_tick = start_tick;

    request_visual_tracking_target_if_needed(target_row, target_col);

    while (1) {
        uint32_t current_tick = rt_tick_get();
        try_apply_live_visual_update(target_row, target_col, current_tick);
        pose = motion_pose_get();
        
        // Abort flag check (set by pp_stop command)
        if (pp_debug_abort_flag) {
            LOG_I("move_pure_pursuit: aborted by pp_stop\n");
            break;
        }
        
        // Total timeout (e.g. 30 seconds for a whole path)
        if (current_tick - start_tick > 30000) {
            LOG_I("ERROR: move_pure_pursuit timeout\n");
            openmv_send_remap();
            buzzer_try_send(3);
            break;
        }

        float err_x = final_point.x - pose->x_cm;
        float err_y = final_point.y - pose->y_cm;
        float dist_sq = err_x*err_x + err_y*err_y;
        
        // Reached the final point
        if (dist_sq < (POS_TOLERANCE * POS_TOLERANCE)) {
            break;
        }
        
        // Stuck detection
        float dist_moved_sq = (pose->x_cm - last_pos_x)*(pose->x_cm - last_pos_x) +
                             (pose->y_cm - last_pos_y)*(pose->y_cm - last_pos_y);
        if (dist_moved_sq > 0.25f) {
            last_pos_x = pose->x_cm;
            last_pos_y = pose->y_cm;
            last_move_tick = current_tick;
        } else if (current_tick - last_move_tick > 2000) {
            char pose_x_buf[12];
            char pose_y_buf[12];
            motion_debug_format_float_x100(pose_x_buf, sizeof(pose_x_buf), pose->x_cm);
            motion_debug_format_float_x100(pose_y_buf, sizeof(pose_y_buf), pose->y_cm);
            LOG_I("ERROR: Robot stuck in pure pursuit at (%s, %s)\n", pose_x_buf, pose_y_buf);
            openmv_send_remap();
            buzzer_try_send(2);
            break; 
        }

        // Get lookahead point
        PathPoint lookahead = get_lookahead_point(path, num_points, pose->x_cm, pose->y_cm, pure_pursuit_lookahead, &current_segment);
        
        // Calculate velocity vector towards lookahead point
        float lx = lookahead.x - pose->x_cm;
        float ly = lookahead.y - pose->y_cm;
        float l_dist = sqrtf(lx*lx + ly*ly);
        
        float v_x_g = 0;
        float v_y_g = 0;
        
        if (l_dist > 0.1f) {
            // Normalize and scale by max speed
            float max_speed = 1.0f;
            if (g_is_long_push) {
                max_speed = 0.4f;
            }
            
            // Near the end, decelerate smoothly
            float dist_to_end = sqrtf(dist_sq);
            float speed_cmd = max_speed;
            if (dist_to_end < 20.0f) {
                speed_cmd = max_speed * (dist_to_end / 20.0f);
                if (speed_cmd < 0.2f) speed_cmd = 0.2f; // min speed
            }
            
            v_x_g = (lx / l_dist) * speed_cmd;
            v_y_g = (ly / l_dist) * speed_cmd;
        }

        float r_v_fwd, r_v_left;
        global_to_robot_vel(v_x_g, v_y_g, pose->theta_deg, &r_v_fwd, &r_v_left);

        // Second abort check: narrow the window between pp_stop and velocity write
        if (pp_debug_abort_flag) {
            LOG_I("move_pure_pursuit: aborted by pp_stop (pre-write)\n");
            break;
        }

        joystick_vel.vx = r_v_fwd;
        joystick_vel.vy = r_v_left;
        motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
        SysAnglePID_flag = 1;
        joystick_vel.omega = 0.0f; 
        
        rt_thread_mdelay(20);
    }
    
    joystick_vel.vx = 0;
    joystick_vel.vy = 0;
    joystick_vel.omega = 0;
    update_motion_state();
    s_visual_hold_mode = 1;
}
#endif /* move_pure_pursuit */

int verify_position_with_openmv(int target_row, int target_col) {
    LOG_I("[VERIFY] enter target=(%d,%d) obs=%d vis_track=%d abs_seq=%d car_seq=%d\n",
               target_row, target_col,
               POSE_OBSERVER_ENABLED ? 1 : 0,
               g_visual_target_tracking_switch_state == VISUAL_TARGET_TRACKING_ENABLED ? 1 : 0,
               (int)openmv_abs_update_seq,
               (int)openmv_car_update_seq);
    if (POSE_OBSERVER_ENABLED) {
        LiveGlobalSnapshot global_snapshot;
        VisionPoseMeasurement global_meas;
        int real_row = -1;
        int real_col = -1;

        if (pose_observer_ingest_global_measurement(rt_tick_get(), &global_meas, NULL, &global_snapshot)) {
            real_row = global_snapshot.car_row;
            real_col = global_snapshot.car_col;
            if (real_row < 0 || real_col < 0) {
                project_global_measurement_to_grid(global_meas.meas_x_cm, global_meas.meas_y_cm,
                                                   &real_row, &real_col);
            }
            LOG_I("[VERIFY] ABS target=(%d,%d) actual=(%d,%d) conf_x100=%d delay=%dms\n",
                       target_row, target_col, real_row, real_col,
                       (int)(global_meas.confidence * 100.0f), global_meas.delay_ms);
            return (real_row == target_row && real_col == target_col) ? 1 : 0;
        }
    }

    if (!VISUAL_CHECK_PROTOCOL_ENABLED) {
        LOG_I("位置校验已跳过: CHECK 协议宏已禁用\n");
        return -2;
    }

    if (g_visual_target_tracking_switch_state != VISUAL_TARGET_TRACKING_ENABLED) {
        LOG_I("位置校验已跳过: 视觉目标跟踪开关=OFF\n");
        return -2;
    }
    int max_attempts = 3;
    
    for (int attempt = 0; attempt < max_attempts; attempt++) {
        // 1. 清除上次响应
        position_check_response_ready = false;
        position_check_response_type = 0;
        
        // 2. 发送校验请求
        if (visual_check_target_once(target_row, target_col) != 0) {
            visual_finish_check_debug();
            LOG_I("[VERIFY] CHECK send failed target=(%d,%d)\n", target_row, target_col);
            return -1;
        }
        LOG_I("[VERIFY] CHECK sent target=(%d,%d) attempt=%d/%d\n",
                   target_row, target_col, attempt + 1, max_attempts);
        
        // 3. 等待响应（超时1500ms）
        int timeout_ms = 1500;
        int waited = 0;
        while (!position_check_response_ready && waited < timeout_ms) {
            rt_thread_mdelay(10);
            waited += 10;
        }
        
        if (!position_check_response_ready) {
            LOG_I("[VERIFY] CHECK timeout attempt=%d/%d target=(%d,%d)\n",
                       attempt + 1, max_attempts, target_row, target_col);
            visual_finish_check_debug();
            openmv_send_remap(); // 单次通信超时尝试重置视觉状态
            continue;
        }
        
        // 4. 处理响应
        if (position_check_response_type == 1) {
            visual_finish_check_debug();
            LOG_I("[VERIFY] CHECK match target=(%d,%d)\n", target_row, target_col);
            return 1;
        } 
        else if (position_check_response_type == 2) {
            int real_row = position_check_real_row;
            int real_col = position_check_real_col;
            VisionPoseMeasurement meas;
            
            LOG_I("[VERIFY] CHECK mismatch target=(%d,%d) actual=(%d,%d)\n", 
                      target_row, target_col, real_row, real_col);

            if (POSE_OBSERVER_ENABLED &&
                build_vision_measurement_from_grid(&meas, real_row, real_col, rt_tick_get()) &&
                apply_visual_measurement(&meas)) {
                visual_finish_check_debug();
                LOG_I("[VERIFY] observer corrected delay=%dms conf_x100=%d\n",
                           meas.delay_ms, (int)(meas.confidence * 100.0f));
                return 0;
            }

            visual_finish_check_debug();
            if (POSE_OBSERVER_ENABLED) {
                LOG_I("警告: 观测器视觉校正未生效，等待下一帧重试\n");
            } else {
                LOG_I("位置观测完成: 观测器总开关=OFF，本次仅显示/记录，不做融合\n");
                return 0;
            }
        }
    }
    
    visual_finish_check_debug();
    LOG_I("[VERIFY] failed after retries, request remap\n");
    openmv_send_remap(); // 最终校验失败强制重扫地图
    return -1;
}

MoveResult move_by_string(const char* cmd_str) {
    MoveResult result = MOVE_RESULT_REACHED;

    if (!cmd_str) {
        s_last_move_result = MOVE_RESULT_INVALID_TARGET;
        return MOVE_RESULT_INVALID_TARGET;
    }
    
    // Determine current grid estimation
    int cur_row = 0;
    int cur_col = 0;
    if (!motion_pose_project_grid(&cur_row, &cur_col)) {
        cur_col = (int)((current_position.x + GRID_X_UNIT/2) / GRID_X_UNIT) - 1;
        cur_row = (int)((current_position.y + GRID_Y_UNIT/2) / GRID_Y_UNIT) - 1;
    }
    
    const char* p = cmd_str;
    while (*p) {
        char dir = *p;
        int count = 0;
        
        // Count consecutive identical moves
        const char* q = p;
        while (*q == dir) {
            count++;
            q++;
        }
        
        // Update target based on count
        if (dir == 'U') cur_row -= count;
        else if (dir == 'D') cur_row += count;
        else if (dir == 'L') cur_col -= count;
        else if (dir == 'R') cur_col += count;
        else {
            LOG_I("ERROR: move_by_string invalid dir='%c' cmd=%s\n", dir, cmd_str);
            s_last_move_result = MOVE_RESULT_INVALID_TARGET;
            return MOVE_RESULT_INVALID_TARGET;
        }
        
        // Execute long move
        result = move_to_grid(cur_row, cur_col);
        if (result != MOVE_RESULT_REACHED) {
            LOG_I("ERROR: move_by_string stop dir=%c target=(%d,%d) result=%s\n",
                       dir, cur_row, cur_col, move_result_name(result));
            s_last_move_result = result;
            return result;
        }
        
        // Advance pointer
        p += count;
    }

    s_last_move_result = result;
    return result;
}

void calibrate_position_with_openart(int target_row, int target_col) {
    if (!POSE_OBSERVER_ENABLED) {
        LOG_I("停车精校准已跳过: 位姿观测器总开关=OFF\n");
        return;
    }

    // 0. Ensure no manual velocity interference
    move_stop();
    g_is_calibrating = true;
    uint32_t start_tick = rt_tick_get();
    uint32_t last_visual_tick = openmv_car_update_tick_ms;
    uint32_t min_visual_seq = openmv_car_update_seq + 1u;
    uint32_t last_visual_seq = (min_visual_seq > 0u) ? (min_visual_seq - 1u) : 0u;
    uint32_t stable_visual_seq = 0;
    int stable_count = 0;
    int success = 0;
    int aborted_by_switch = 0;
    int use_track_measurement = 0;
    float filtered_err_row = 0.0f;
    float filtered_err_col = 0.0f;

    // 1. 若目标相关视觉链路可用，则继续维持 TRACK；否则退回为仅依赖全局 ABS 观测。
    if (g_visual_target_tracking_switch_state == VISUAL_TARGET_TRACKING_ENABLED) {
        if (visual_track_target_start(target_row, target_col) < 0) {
            LOG_I("校准启动警告: TRACK target=(%d,%d) 失败，回退为仅用全局 ABS\n",
                       target_row, target_col);
        } else {
            use_track_measurement = 1;
            min_visual_seq = s_visual_accept_seq_floor;
            last_visual_seq = (min_visual_seq > 0u) ? (min_visual_seq - 1u) : 0u;
        }
    } else {
        LOG_I("校准提示: 视觉目标链路=OFF，仅尝试全局 ABS 观测\n");
    }

    // 2. 优先使用 GlobalMeasurement；若当前没有新鲜 ABS，则回退到 TrackMeasurement。
    while (1) {
        uint32_t now_tick = rt_tick_get();
        uint32_t visual_seq = 0u;
        VisionPoseMeasurement global_meas;
        float err_x = 0.0f;
        float err_y = 0.0f;

        if (!POSE_OBSERVER_ENABLED) {
            aborted_by_switch = 1;
            LOG_I("校准中止: 位姿观测器总开关在运行中被关闭\n");
            break;
        }

        if (now_tick - start_tick > 4000u) {
            LOG_I("校准超时: target=(%d,%d)\n", target_row, target_col);
            break;
        }

        if (pose_observer_ingest_global_measurement(now_tick, &global_meas, &visual_seq, NULL)) {
            err_x = (float)(target_col + 1) * GRID_X_UNIT - global_meas.meas_x_cm;
            err_y = (float)(target_row + 1) * GRID_Y_UNIT - global_meas.meas_y_cm;
        } else if (use_track_measurement) {
            if (!try_collect_track_measurement_error(target_row, target_col, now_tick,
                                                     min_visual_seq, &last_visual_seq, &last_visual_tick,
                                                     &visual_seq, &filtered_err_row, &filtered_err_col)) {
                joystick_vel.vx = 0;
                joystick_vel.vy = 0;
                joystick_vel.omega = 0;
                stable_count = 0;
                stable_visual_seq = 0;
                rt_thread_mdelay(10);
                continue;
            }

            // row 误差对应全局 y，col 误差对应全局 x。
            err_y = filtered_err_row * GRID_Y_UNIT;
            err_x = filtered_err_col * GRID_X_UNIT;
        } else {
            joystick_vel.vx = 0;
            joystick_vel.vy = 0;
            joystick_vel.omega = 0;
            stable_count = 0;
            stable_visual_seq = 0;
            rt_thread_mdelay(10);
            continue;
        }

        if (fabs(err_x) < 1.0f && fabs(err_y) < 1.0f) {
            if (visual_seq != stable_visual_seq) {
                stable_visual_seq = visual_seq;
                stable_count++;
                if (stable_count >= 10) {
                    success = 1;
                    break;
                }
            }
        } else {
            stable_count = 0;
            stable_visual_seq = 0;
        }

        // P Control for Calibration
        float v_x_g = err_x * CALIB_POS_KP;
        float v_y_g = err_y * CALIB_POS_KP; 
        
        // Limit speed to a safe value for fine calibration
        float v_mag = sqrtf(v_x_g*v_x_g + v_y_g*v_y_g);
        if (v_mag > 0.3f) {
            v_x_g = (v_x_g / v_mag) * 0.3f;
            v_y_g = (v_y_g / v_mag) * 0.3f;
        }

        float r_v_fwd = 0.0f, r_v_left = 0.0f;
        global_to_robot_vel(v_x_g, v_y_g, current_angle, &r_v_fwd, &r_v_left);

        {
            rt_base_t level = rt_hw_interrupt_disable();
            // 速度真正落到控制量前再做一次检查，堵住“刚关开关又被写回速度”的竞态窗口。
            if (!POSE_OBSERVER_ENABLED || !g_is_calibrating) {
                abort_pose_calibration_locked();
                rt_hw_interrupt_enable(level);
                aborted_by_switch = 1;
                LOG_I("校准中止: 位姿观测器总开关在速度提交前被关闭\n");
                break;
            }
            joystick_vel.vx = r_v_fwd;
            joystick_vel.vy = r_v_left;
            joystick_vel.omega = 0;
            motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
            SysAnglePID_flag = 1;
            rt_hw_interrupt_enable(level);
        }

        rt_thread_mdelay(10);
    }

    // 3. Stop
    joystick_vel.vx = 0;
    joystick_vel.vy = 0;
    joystick_vel.omega = 0;
    g_is_calibrating = false;
    visual_clear_target();

    if (aborted_by_switch) {
        return;
    }

    if (!success) {
        LOG_I("校准未完成，保持观测器当前位置\n");
        return;
    }

    // 4. Reset internal position exactly to theoretical grid center
    {
        rt_base_t level = rt_hw_interrupt_disable();
        // 提交校准结果前把开关检查和位置提交放进同一个临界区，避免日志说丢弃但位置已写入。
        if (!POSE_OBSERVER_ENABLED) {
            rt_hw_interrupt_enable(level);
            LOG_I("校准结果丢弃: 位姿观测器总开关已关闭\n");
            return;
        }
        current_position.x = (float)(target_col + 1) * GRID_X_UNIT;
        current_position.y = (float)(target_row + 1) * GRID_Y_UNIT;
        pose_observer_seed_locked(current_position.x, current_position.y, current_angle, rt_tick_get());
        rt_hw_interrupt_enable(level);
    }
}

void set_current_position_from_grid(int row, int col) {
    initial_car_row = row;
    initial_car_col = col;
    
    // Sync OpenMV "Real" coordinates to initial guess until actual data arrives
    openmv_car_row = row;
    openmv_car_col = col;
    
    current_position.x = (float)(col + 1) * GRID_X_UNIT;
    current_position.y = (float)(row + 1) * GRID_Y_UNIT;
    if (POSE_OBSERVER_ENABLED) {
        pose_observer_reset(current_position.x, current_position.y, current_angle);
    }
#if ACCEL_ODOM_ENABLED
    accel_odom_reset();
#endif

    // 初始化简化卡尔曼滤波器（关中断防止 ISR 并发访问 KF）
    {
        rt_base_t level = rt_hw_interrupt_disable();
        simple_kf_init(&g_simple_kf, current_position.x, current_position.y);
        // 从动轮信任度覆写：仅在 OVERRIDE=1 时生效, 关闭时编译为 no-op
        // 详见 motion_model.h 顶部说明和 apply_follower_trust_override 定义
#if !FOLLOWER_DISABLED
        apply_follower_trust_override(&g_simple_kf);
        s_follower5_last = encoder_data5_position;
        s_follower6_last = encoder_data6_position;
#endif
        rt_hw_interrupt_enable(level);
    }

    // 方案B：pos_reset 语义是"我确认从这个网格出发"，此时理应让陀螺仪角度积分开始工作，
    // 否则 Angle PID 误差恒为 0，车身不会自稳。只置 1，不清 0，避免干扰运行时的其他关闭流程。
    // 同时打开 SysAnglePID_flag，保证两个开关同时生效才能真正自稳。
    {
        rt_base_t level = rt_hw_interrupt_disable();
        current_angle_start_flag = 1;
        motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
        SysAnglePID_flag = 1;
        rt_hw_interrupt_enable(level);
    }

    LOG_I("Position synced to Grid(%d, %d), Angle: %d\n", row, col, (int)current_angle);
}

void set_current_position_from_abs_grid(float row_1based, float col_1based) {
    if (row_1based <= 0.0f || col_1based <= 0.0f) {
        LOG_I("Position sync from ABS skipped: invalid abs=(%.2f, %.2f)\n",
                   row_1based, col_1based);
        return;
    }

    current_position.x = col_1based * GRID_X_UNIT;
    current_position.y = row_1based * GRID_Y_UNIT;
    if (POSE_OBSERVER_ENABLED) {
        pose_observer_reset(current_position.x, current_position.y, current_angle);
    }
#if ACCEL_ODOM_ENABLED
    accel_odom_reset();
#endif

    // 初始化简化卡尔曼滤波器（关中断防止 ISR 并发访问 KF）
    {
        rt_base_t level = rt_hw_interrupt_disable();
        simple_kf_init(&g_simple_kf, current_position.x, current_position.y);
        // 从动轮信任度覆写：仅在 OVERRIDE=1 时生效, 关闭时编译为 no-op
        // 详见 motion_model.h 顶部说明和 apply_follower_trust_override 定义
#if !FOLLOWER_DISABLED
        apply_follower_trust_override(&g_simple_kf);
        s_follower5_last = encoder_data5_position;
        s_follower6_last = encoder_data6_position;
#endif
        rt_hw_interrupt_enable(level);
    }


    {
        rt_base_t level = rt_hw_interrupt_disable();
        current_angle_start_flag = 1;
        motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
        SysAnglePID_flag = 1;
        rt_hw_interrupt_enable(level);
    }

    LOG_I("Position and EKF synced to ABS(%.2f, %.2f) -> CM(%.1f, %.1f), Angle: %d\n",
               row_1based, col_1based,
               current_position.x, current_position.y,
               (int)current_angle);
}

// 二次发车里程计对齐 (2026-06-01)
//   - 清零 encoder_data1~6_position (4 主驱动 + 2 从动) 到 0
//   - reset pose observer + simple KF + 从动轮基线 s_follower5/6_last
//   - 不动 current_angle (用户要求继承第一关完成后的航向)
//
// 整体效果: 二次发车起跑时里程计状态与"开机后第一次发车"完全对齐,
// 消除 fallback (无 fresh ABS) 路径下编码器累加器和 KF P 协方差的累积残留。
//
// 调用时机: start_zone_handoff_prepare_for_restart() (serial_uart.c),
// 此时 current_position 已经是 dock 网格中心 (返航动作已设过去),
// 车已经停在发车区。
void reset_odometry_for_second_departure(void)
{
    // 1. 清零 6 个编码器累加器 (PID_thread_entry_1 每 5ms 写,必须关中断)
    {
        rt_base_t level = rt_hw_interrupt_disable();
        encoder_data1_position = 0;
        encoder_data2_position = 0;
        encoder_data3_position = 0;
        encoder_data4_position = 0;
#if !FOLLOWER_DISABLED
        encoder_data5_position = 0;
        encoder_data6_position = 0;
#endif
        rt_hw_interrupt_enable(level);
    }

    // 2. Reset pose observer + simple KF + 从动轮 last 基线
    //    current_position 已经是 dock 网格中心; current_angle 故意不动
    if (POSE_OBSERVER_ENABLED) {
        pose_observer_reset(current_position.x, current_position.y, current_angle);
    }
#if ACCEL_ODOM_ENABLED
    accel_odom_reset();
#endif
    {
        rt_base_t level = rt_hw_interrupt_disable();
        simple_kf_init(&g_simple_kf, current_position.x, current_position.y);
#if !FOLLOWER_DISABLED
        apply_follower_trust_override(&g_simple_kf);
        s_follower5_last = encoder_data5_position;  // 已经是 0
        s_follower6_last = encoder_data6_position;  // 已经是 0
#endif
        rt_hw_interrupt_enable(level);
    }

    // 3. 保持陀螺仪/角度 PID flag 开 (与 set_current_position_from_abs_grid 一致)
    {
        rt_base_t level = rt_hw_interrupt_disable();
        current_angle_start_flag = 1;
        motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
        SysAnglePID_flag = 1;
        rt_hw_interrupt_enable(level);
    }

    LOG_I("[ODO-RESET] second departure: encoders=0, KF/observer reset, "
               "pos=(%.1f,%.1f) angle=%d (KEPT)\n",
               current_position.x, current_position.y, (int)current_angle);

    // 2026-06-01: 二次发车后, current_angle 继承值可能含 IMU 累积漂移
    // (整个关卡一推过箱子 + 转弯 + 长推的累加). 开启"继承航向"保护段
    // 让首 N 段 (宏 INHERITED_ANGLE_PROTECTION_SEGMENTS) 强制用
    // FOLLOWER_TRUST_PCT_INHERITED_ANGLE (默认 150, 折中信任度),
    // 之后按桶号 (normal/long/short) 自动恢复. 宏=0 时本行为整体关闭.
    motion_arm_inherited_angle_protection();
}

void move_debug(int argc, char** argv) {
    if (argc > 1) {
        MoveResult result = move_by_string(argv[1]);
        LOG_I("move_debug result=%s\n", move_result_name(result));
    } else {
        LOG_I("Usage: move_debug [UUUDDRL]\n");
    }
}
MSH_CMD_EXPORT(move_debug, manual grid move debug);

void simple_kf_update_from_follower(void)
{
#if !FOLLOWER_DISABLED
    if (!simple_kf_is_initialized(&g_simple_kf)) {
        return;
    }

    // 编码器增量（车体坐标系，自上次调用以来的位移）
    int32_t delta5 = encoder_data5_position - s_follower5_last;
    int32_t delta6 = encoder_data6_position - s_follower6_last;

    // 轮速累加位移（同一时间段内，全局坐标）
    float wheel_dx = s_wheel_disp_x_cm;
    float wheel_dy = s_wheel_disp_y_cm;

    // 始终重置累加器和编码器基线，避免恢复积分后出现累积大跳变
    s_wheel_disp_x_cm = 0.0f;
    s_wheel_disp_y_cm = 0.0f;
    s_follower5_last = encoder_data5_position;
    s_follower6_last = encoder_data6_position;

    // 旋转期间暂停 KF 量测更新，避免协方差 P 被反复缩减
    if (!position_integration_enabled) {
        return;
    }

    float enc_fwd = follower_pulse_to_cm(delta5);
    float enc_left = follower_pulse_to_cm(delta6);

    // 编码器位移转到全局坐标系
    float theta_rad = current_angle * DEGREE_TO_RAD;
    float cos_t = cosf(theta_rad);
    float sin_t = sinf(theta_rad);
    float enc_dx = enc_fwd * sin_t + enc_left * cos_t;
    float enc_dy = enc_fwd * cos_t - enc_left * sin_t;

    // KF 量测更新：编码器位移 vs 轮速位移，H=I
    simple_kf_update_displacement(&g_simple_kf, enc_dx, enc_dy, wheel_dx, wheel_dy);
#else
    // 2026-06-02 省赛: FOLLOWER_DISABLED=1, 拆了从动轮, KF 不再采纳从动轮量测
    // 函数保留是因为 .h:606 声明 + extern API, 链接需要; 实际效果 no-op
    (void)0;
#endif
}

const SimpleKF_t* simple_kf_get_pose(void)
{
    return &g_simple_kf;
}

void pos_status(void) {
    const ObserverPose *pose = motion_pose_get();
    int obs_row = -1;
    int obs_col = -1;
    int visual_delay_use_ms = resolve_visual_delay_ms(openmv_frame_dt_ms);
    motion_pose_project_grid(&obs_row, &obs_col);
    LOG_I("Current Position: X=%d, Y=%d (cm)\n", (int)current_position.x, (int)current_position.y);
    LOG_I("Estimated Grid: Row=%d, Col=%d\n",
              (int)((current_position.y + GRID_Y_UNIT/2) / GRID_Y_UNIT) - 1,
              (int)((current_position.x + GRID_X_UNIT/2) / GRID_X_UNIT) - 1);
    LOG_I("Pose Observer Switch: %s\n", is_pose_observer_enabled() ? "ON" : "OFF");
    LOG_I("Observer Pose: X=%d, Y=%d, A=%d (cm/deg)\n", (int)pose->x_cm, (int)pose->y_cm, (int)pose->theta_deg);
    LOG_I("Observer Grid: Row=%d, Col=%d\n", obs_row, obs_col);
    LOG_I("Current Angle: %d (deg)\n", (int)current_angle);
    LOG_I("Angle PID: %s, Setpoint: %d\n", SysAnglePID_flag ? "ON" : "OFF", (int)AngleSetpoint);
    LOG_I("Gyro Integrate: %s (current_angle_start_flag=%d)\n",
               current_angle_start_flag ? "ON" : "OFF",
               (int)current_angle_start_flag);
    LOG_I("Visual Delay: raw=%d bias=%d use=%d (ms)\n", openmv_frame_dt_ms, s_visual_delay_bias_ms, visual_delay_use_ms);
    if (simple_kf_is_initialized(&g_simple_kf)) {
        LOG_I("SimpleKF: X=%d, Y=%d (cm)\n",
                   (int)g_simple_kf.x, (int)g_simple_kf.y);
    } else {
        LOG_I("SimpleKF: NOT initialized\n");
    }
}
MSH_CMD_EXPORT(pos_status, get current position status);

void visual_delay_bias(int argc, char** argv)
{
    if (argc < 2) {
        LOG_I("visual_delay_bias: raw=%d bias=%d use=%d fallback=%d (ms)\n",
                   openmv_frame_dt_ms,
                   s_visual_delay_bias_ms,
                   resolve_visual_delay_ms(openmv_frame_dt_ms),
                   VISUAL_DELAY_MS);
        return;
    }

    int bias_ms = atoi(argv[1]);
    if (bias_ms < 0 || bias_ms > VISUAL_DELAY_MAX_MS) {
        LOG_I("Usage: visual_delay_bias <0-%d>\n", VISUAL_DELAY_MAX_MS);
        return;
    }

    s_visual_delay_bias_ms = bias_ms;
    LOG_I("visual_delay_bias set: raw=%d bias=%d use=%d (ms)\n",
               openmv_frame_dt_ms,
               s_visual_delay_bias_ms,
               resolve_visual_delay_ms(openmv_frame_dt_ms));
}
MSH_CMD_EXPORT(visual_delay_bias, get/set visual delay bias ms);

void pos_reset(int argc, char** argv) {
    if (argc < 3) {
        LOG_I("Usage: pos_reset <row> <col>\n");
        return;
    }
    int row = atoi(argv[1]);
    int col = atoi(argv[2]);
    set_current_position_from_grid(row, col);
}
MSH_CMD_EXPORT(pos_reset, reset position to grid);

void pos_goto(int argc, char** argv) {
    if (argc < 3) {
        LOG_I("Usage: pos_goto <row> <col>\n");
        return;
    }
    int row = atoi(argv[1]);
    int col = atoi(argv[2]);
    LOG_I("Moving to Grid(%d, %d)...\n", row, col);
    {
        MoveResult result = move_to_grid(row, col);
        LOG_I("Move result: %s\n", move_result_name(result));
    }
}
MSH_CMD_EXPORT(pos_goto, move to target grid);

void trust_set(int argc, char** argv) {
    if (argc < 2) {
        LOG_I("Usage: trust_set <pct>  e.g. trust_set 300\n");
        LOG_I("  presets: LONG=%d SHORT=%d NORMAL=%d INHERITED=%d DEFAULT=%d\n",
                   FOLLOWER_TRUST_PCT_LONG, FOLLOWER_TRUST_PCT_SHORT,
                   FOLLOWER_TRUST_PCT_NORMAL, FOLLOWER_TRUST_PCT_INHERITED_ANGLE,
                   FOLLOWER_TRUST_PCT);
        LOG_I("  current: %d (%s)\n",
                   motion_get_follower_trust_pct(),
                   motion_trust_pct_name(motion_get_follower_trust_pct()));
        return;
    }
    int pct = atoi(argv[1]);
    motion_set_follower_trust_pct(pct);
}
MSH_CMD_EXPORT(trust_set, Set follower trust pct at runtime: trust_set <pct>);

void pose_observer_switch(int argc, char** argv)
{
    if (argc < 2) {
        LOG_I("pose_observer_switch: current = %s (compile-time POSE_OBSERVER_ENABLED=%d)\n",
                   is_pose_observer_enabled() ? "ON" : "OFF",
                   (int)POSE_OBSERVER_ENABLED);
        return;
    }

    LOG_I("pose_observer_switch: 运行时切换已移除。"
               "请修改 motion_model.h 中 POSE_OBSERVER_ENABLED 宏并重新编译。\n");
    LOG_I("  当前值: %s (POSE_OBSERVER_ENABLED=%d)\n",
               is_pose_observer_enabled() ? "ON" : "OFF",
               (int)POSE_OBSERVER_ENABLED);
}
MSH_CMD_EXPORT(pose_observer_switch, pose observer compile-time switch (see POSE_OBSERVER_ENABLED macro));

// 方案C：独立的陀螺仪角度积分开关，用于调试时手动清零/开启。
// 含义和 IMU 中断内的分支一致：
//   flag = 1：current_angle 由 gyro_z_dps 积分更新，Angle PID 才能工作。
//   flag = 0：IMU else 分支会把 current_angle 和 AngleSetpoint 强制回写为 g_imu_heading_default_deg。
void angle_integrate(int argc, char** argv)
{
    if (argc < 2) {
        LOG_I("angle_integrate: current_angle_start_flag = %d (%s)\n",
                   (int)current_angle_start_flag,
                   current_angle_start_flag ? "ON" : "OFF");
        LOG_I("  OFF -> IMU 中断会把 current_angle / AngleSetpoint 钉在默认航向(set_boot_angle)\n");
        LOG_I("  ON  -> current_angle 由陀螺仪积分，Angle PID 可自稳\n");
        LOG_I("Usage: angle_integrate <0|1>\n");
        return;
    }
    int enable = atoi(argv[1]);
    if (enable != 0 && enable != 1) {
        LOG_I("Usage: angle_integrate <0|1>\n");
        return;
    }
    {
        rt_base_t level = rt_hw_interrupt_disable();
        current_angle_start_flag = (uint16)enable;
        rt_hw_interrupt_enable(level);
    }
    LOG_I("angle_integrate set to %s\n", current_angle_start_flag ? "ON" : "OFF");
    if (!current_angle_start_flag) {
        LOG_I("[warn] 陀螺仪积分已关闭，current_angle 将按 IMU 采样周期被钉回默认航向\n");
    }
}
MSH_CMD_EXPORT(angle_integrate, get/set gyro angle integration flag: 0=OFF 1=ON);

// 方案C-对称件：角度PID输出叠加开关的独立 MSH 入口。
// 含义和 isr.c 中的分支一致：
//   flag = 1：SysAnglePID_Control 会被调用，输出叠加到 final_omega，开启自稳。
//   flag = 0：SysAnglePID_out 被强制置 0，仅依靠上层给的 omega 控制车身角速度。
// 注意：自稳需要本 flag 与 current_angle_start_flag 同时为 1，只开一个无效。
void angle_pid_switch(int argc, char** argv)
{
    if (argc < 2) {
        LOG_I("angle_pid_switch: SysAnglePID_flag = %d (%s)\n",
                   (int)SysAnglePID_flag,
                   SysAnglePID_flag ? "ON" : "OFF");
        LOG_I("  配合 angle_integrate 同时为 ON 才能自稳。\n");
        LOG_I("Usage: angle_pid_switch <0|1>\n");
        return;
    }
    int enable = atoi(argv[1]);
    if (enable != 0 && enable != 1) {
        LOG_I("Usage: angle_pid_switch <0|1>\n");
        return;
    }
    {
        rt_base_t level = rt_hw_interrupt_disable();
        SysAnglePID_flag = (uint8)enable;
        rt_hw_interrupt_enable(level);
    }
    LOG_I("angle_pid_switch set to %s\n", SysAnglePID_flag ? "ON" : "OFF");
    if (SysAnglePID_flag && !current_angle_start_flag) {
        LOG_I("[warn] current_angle_start_flag=0，Angle PID 误差将恒为 0，需先执行 angle_integrate 1 或 pose_observer_switch 1\n");
    }
}
MSH_CMD_EXPORT(angle_pid_switch, get/set angle PID output flag: 0=OFF 1=ON);

// ============================================================
#if PP_ENABLED
// Pure Pursuit Debug MSH Commands
// ============================================================

// --- pp_test thread context ---
#define PP_TEST_MAX_POINTS 16
static PathPoint s_pp_test_path[PP_TEST_MAX_POINTS];
static int       s_pp_test_num_points = 0;
static volatile int s_pp_test_running = 0;

static void pp_test_thread_entry(void* param) {
    s_pp_test_running = 1;
    LOG_I("[pp_test] thread started, %d points\n", s_pp_test_num_points);
    move_pure_pursuit(s_pp_test_path, s_pp_test_num_points);
    LOG_I("[pp_test] thread finished\n");
    s_pp_test_running = 0;
}

void pp_test(int argc, char** argv) {
    // argv[1..] are pairs: row col row col ...
    if (argc < 3 || (argc - 1) % 2 != 0) {
        LOG_I("Usage: pp_test <row1> <col1> [row2 col2 ...]\n");
        LOG_I("  Example: pp_test 0 0 1 0 2 0\n");
        return;
    }

    int num_pts = (argc - 1) / 2;
    if (num_pts > PP_TEST_MAX_POINTS) {
        LOG_I("[pp_test] ERROR: too many points (max %d)\n", PP_TEST_MAX_POINTS);
        return;
    }

    for (int i = 0; i < num_pts; i++) {
        int row = atoi(argv[1 + i * 2]);
        int col = atoi(argv[2 + i * 2]);
        // Grid -> World coordinate (same convention as move_to_grid)
        s_pp_test_path[i].x = (float)(col + 1) * GRID_X_UNIT;
        s_pp_test_path[i].y = (float)(row + 1) * GRID_Y_UNIT;
        {
            char world_x_buf[12];
            char world_y_buf[12];
            motion_debug_format_float_x100(world_x_buf, sizeof(world_x_buf), s_pp_test_path[i].x);
            motion_debug_format_float_x100(world_y_buf, sizeof(world_y_buf), s_pp_test_path[i].y);
            LOG_I("  [pp_test] point[%d]: grid(%d,%d) -> world(%s, %s)cm\n",
                       i, row, col, world_x_buf, world_y_buf);
        }
    }
    s_pp_test_num_points = num_pts;

    // Guard: reject if a previous pp_test thread is still running
    if (s_pp_test_running) {
        LOG_I("[pp_test] pp_test is already running, use pp_stop first\n");
        return;
    }

    // Ensure abort flag is clean before starting a new run
    pp_debug_abort_flag = 0;

    // Create a detached thread to run pure pursuit without blocking MSH
    rt_thread_t tid = rt_thread_create("pp_test",
                                       pp_test_thread_entry,
                                       RT_NULL,
                                       2048,
                                       10,
                                       20);
    if (tid == RT_NULL) {
        LOG_I("[pp_test] ERROR: failed to create thread\n");
        return;
    }
    rt_thread_startup(tid);
    LOG_I("[pp_test] thread launched (use pp_stop to abort)\n");
}
MSH_CMD_EXPORT(pp_test, pure pursuit path test: pp_test row1 col1 [row2 col2 ...]);

void pp_lookahead(int argc, char** argv) {
    if (argc < 2) {
        char lookahead_buf[12];
        motion_debug_format_float_x100(lookahead_buf, sizeof(lookahead_buf), pure_pursuit_lookahead);
        LOG_I("pp_lookahead: current = %s cm\n", lookahead_buf);
    } else {
        float val = (float)atof(argv[1]);
        if (val <= 0.0f) {
            LOG_I("[pp_lookahead] ERROR: distance must be > 0\n");
            return;
        }
        pure_pursuit_lookahead = val;
        {
            char lookahead_buf[12];
            motion_debug_format_float_x100(lookahead_buf, sizeof(lookahead_buf), pure_pursuit_lookahead);
            LOG_I("[pp_lookahead] set to %s cm\n", lookahead_buf);
        }
    }
}
MSH_CMD_EXPORT(pp_lookahead, get/set pure pursuit lookahead distance (cm));
#endif /* PP_ENABLED (pp_test + pp_lookahead) */

void motion_mode(int argc, char** argv) {
    if (argc < 2) {
        LOG_I("motion_mode: current = %d (%s)\n",
                   (int)current_motion_mode,
                   (current_motion_mode == MOTION_MODE_P2P) ? "P2P" : "PurePursuit");
    } else {
        int mode = atoi(argv[1]);
        if (mode == 0) {
            current_motion_mode = MOTION_MODE_P2P;
            LOG_I("[motion_mode] set to P2P (0)\n");
#if PP_ENABLED
        } else if (mode == 1) {
            current_motion_mode = MOTION_MODE_PURE_PURSUIT;
            LOG_I("[motion_mode] set to PurePursuit (1)\n");
#endif
        } else {
            LOG_I("[motion_mode] ERROR: invalid mode (0=P2P, 1=PurePursuit)\n");
        }
    }
}
MSH_CMD_EXPORT(motion_mode, get/set motion mode: 0=P2P 1=PurePursuit);

#if PP_ENABLED
void pp_stop(void) {
    pp_debug_abort_flag = 1;
    // Immediately zero velocities
    joystick_vel.vx = 0.0f;
    joystick_vel.vy = 0.0f;
    joystick_vel.omega = 0.0f;
    manual_vel.vx = 0.0f;
    manual_vel.vy = 0.0f;
    manual_vel.omega = 0.0f;
    update_motion_state();
    LOG_I("[pp_stop] abort flag set, velocities zeroed\n");
}
MSH_CMD_EXPORT(pp_stop, emergency stop pure pursuit and zero velocities);

void pp_status(void) {
    const ObserverPose *pose = motion_pose_get();
    LOG_I("--- Pure Pursuit Status ---\n");
    LOG_I("Motion Mode  : %d (%s)\n",
               (int)current_motion_mode,
               (current_motion_mode == MOTION_MODE_P2P) ? "P2P" : "PurePursuit");
    {
        char lookahead_buf[12];
        char odom_x_buf[12];
        char odom_y_buf[12];
        char obs_x_buf[12];
        char obs_y_buf[12];
        char raw_angle_buf[12];
        char obs_angle_buf[12];
        char setpoint_buf[12];
        char body_vx_buf[12];
        char body_vy_buf[12];
        char body_omega_buf[12];

        motion_debug_format_float_x100(lookahead_buf, sizeof(lookahead_buf), pure_pursuit_lookahead);
        motion_debug_format_float_x100(odom_x_buf, sizeof(odom_x_buf), current_position.x);
        motion_debug_format_float_x100(odom_y_buf, sizeof(odom_y_buf), current_position.y);
        motion_debug_format_float_x100(obs_x_buf, sizeof(obs_x_buf), pose->x_cm);
        motion_debug_format_float_x100(obs_y_buf, sizeof(obs_y_buf), pose->y_cm);
        motion_debug_format_float_x100(raw_angle_buf, sizeof(raw_angle_buf), current_angle);
        motion_debug_format_float_x100(obs_angle_buf, sizeof(obs_angle_buf), pose->theta_deg);
        motion_debug_format_float_x100(setpoint_buf, sizeof(setpoint_buf), AngleSetpoint);
        motion_debug_format_float_x100(body_vx_buf, sizeof(body_vx_buf), last_body_vx);
        motion_debug_format_float_x100(body_vy_buf, sizeof(body_vy_buf), last_body_vy);
        motion_debug_format_float_x100(body_omega_buf, sizeof(body_omega_buf), last_body_omega);

        LOG_I("Lookahead    : %s cm\n", lookahead_buf);
        LOG_I("Abort Flag   : %d\n", pp_debug_abort_flag);
        LOG_I("Pose Switch  : %s\n", is_pose_observer_enabled() ? "ON" : "OFF");
        LOG_I("Position     : Odom(%s, %s) Obs(%s, %s)\n",
                   odom_x_buf, odom_y_buf, obs_x_buf, obs_y_buf);
        LOG_I("Est. Grid    : Row=%d, Col=%d\n",
                   (int)((current_position.y + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1,
                   (int)((current_position.x + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1);
        LOG_I("Angle        : raw=%s obs=%s deg\n", raw_angle_buf, obs_angle_buf);
        LOG_I("AnglePID     : %s, Setpoint=%s deg\n",
                   SysAnglePID_flag ? "ON" : "OFF", setpoint_buf);
        LOG_I("Body Vel     : vx=%s vy=%s omega=%s\n",
                   body_vx_buf, body_vy_buf, body_omega_buf);
    }
    LOG_I("---------------------------\n");
}
MSH_CMD_EXPORT(pp_status, print pure pursuit runtime status);

#endif /* PP_ENABLED (pp_test/pp_lookahead/pp_stop/pp_status) */

int motion_model_test(void) {
  return 0;
}
MSH_CMD_EXPORT(motion_model_test, motion_model_test);
