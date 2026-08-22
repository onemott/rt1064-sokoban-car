#include "My_all_headfile.h"
#include "motion_parameter_defaults.h"
#include "motion_s_curve.h"
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
#include "visual_guide_odom_recheck_policy.h"
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
#include "visual_guide_diagonal_recheck_policy.h"
#endif
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
#include "visual_guide_odom_abs_mismatch_policy.h"
#endif
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
#include <float.h>
#endif
/* NORMAL/DUCT tunable defaults and all active aliases live in
 * motion_parameter_defaults.h. These shared thresholds remain common policy. */
/* HOLD is for heading retention around the current command, not for recovering
 * from arbitrary large manual rotations. Around the ±180 deg shortest-error
 * singularity, taper angle correction to zero and keep only gyro damping. */
#define ANGLE_PID_HOLD_FULL_CORRECTION_DEG  (90.0f)
#define ANGLE_PID_HOLD_ZERO_CORRECTION_DEG  (180.0f)
#define ANGLE_PID_TURN_FINE_THRESHOLD_DEG       (20.0f)

/* [angle-min-speed 2026-08-10] TURN 死区内最小角速度推进：
 *   角度环 TURN 死区 (ANGLE_PID_TURN_DEADZONE) 内 PID Error 被清零 → Out=0 → 车停；
 *   若 |err| 仍 > 到位阈值 (TURN_ARRIVAL_THRESHOLD_DEG) 会卡死到超时。
 *   死区内改输出 sign(锁存方向)*TURN_MIN_ANG_SPEED_RADPS 恒定角速度，把车推进到位阈值内。
 *   数值 TURN_MIN_ANG_SPEED_RADPS 见 motion_parameter_defaults.h；结构开关 TURN_MIN_ANG_SPEED_ENABLED
 *   见 project_compile_switches.h。 */

#define ANGLE_PID_DEFAULT_MODE        (MOTION_ANGLE_PID_MODE_HOLD)

// --- Global Variables ---
CurrentPosition current_position = {0};
#if ACCEL_ODOM_ENABLED
volatile AccelOdomState g_accel_odom = {0};
#endif
// 底层位置积分开关：1=持续累积编码器/里程计位移，0=临时暂停积分。
uint8_t position_integration_enabled = 1;
float g_target_board_offset_deg = 180.0f;

static float s_encoder_vx_body_cmps = 0.0f;  // 编码器反解的车体纵向速度(cm/s)
static float s_encoder_vy_body_cmps = 0.0f;  // 编码器反解的车体横向速度(cm/s)
void target_board_offset_init(float offset_deg)
{
    g_target_board_offset_deg = offset_deg;
}
// 位姿观测器总开关：控制系统是否优先使用 observer_pose 这条融合位姿主链。
/* g_pose_observer_switch_state removed; replaced by POSE_OBSERVER_ENABLED macro */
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

int g_motion_profile_bucket = MOTION_BUCKET_NORMAL;  // 0=normal / 1=long / 2=short
int g_body_comp_segment = BODY_COMP_SEGMENT_0;       // 补偿/距离系数距离段，段初锁存，默认 0-50cm 段
// 2026-07-01 [speed-pid-4way] 速度环 4 向方向档 — 由 solver/serial_uart 在切段时写,
//   速度环 ISR 据此切 4 组 PID. 默认 FORWARD. 2 向 direction (profile 用) 改派生自本变量
//   (motion_profile_direction_from_speed_pid), 不再独立存储 (删并行全局链, step3).
int g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
// 2026-06-13 [visual-guide-dynamic-bucket] move_to_position_internal 主循环按 dist 算出的当前生效桶
//   主函数 (move_to_grid_visual_guided_float) 在段 REACHED 时读这个值 (P0-fix-3 odom 复位逻辑).
//   不重写 g_motion_profile_bucket.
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
float SysAngleHoldPID_kp = MOTION_ACTIVE_ANGLE_PID_HOLD_KP;
float SysAngleHoldPID_ki = MOTION_ACTIVE_ANGLE_PID_HOLD_KI;
float SysAngleHoldPID_kd = MOTION_ACTIVE_ANGLE_PID_HOLD_KD;
float SysAngleHoldPID_MaxI = MOTION_ACTIVE_ANGLE_PID_HOLD_MAXI;
float SysAngleHoldPID_MaxO = MOTION_ACTIVE_ANGLE_PID_HOLD_MAXO;
float SysAngleHoldPID_InputDeadZoneThr = MOTION_ACTIVE_ANGLE_PID_HOLD_DEADZONE;
float SysAngleTurnPID_kp = MOTION_ACTIVE_ANGLE_PID_TURN_KP;
float SysAngleTurnPID_ki = MOTION_ACTIVE_ANGLE_PID_TURN_KI;
float SysAngleTurnPID_kd = MOTION_ACTIVE_ANGLE_PID_TURN_KD;
float SysAngleTurnPID_MaxI = MOTION_ACTIVE_ANGLE_PID_TURN_MAXI;
float SysAngleTurnPID_MaxO = MOTION_ACTIVE_ANGLE_PID_TURN_MAXO;
float SysAngleTurnPID_InputDeadZoneThr = MOTION_ACTIVE_ANGLE_PID_TURN_DEADZONE;
float SysAngleTurnFinePID_kp = MOTION_ACTIVE_ANGLE_PID_FINE_KP;
float SysAngleTurnFinePID_ki = MOTION_ACTIVE_ANGLE_PID_FINE_KI;
float SysAngleTurnFinePID_kd = MOTION_ACTIVE_ANGLE_PID_FINE_KD;
float SysAngleTurnFinePID_MaxI = MOTION_ACTIVE_ANGLE_PID_FINE_MAXI;
float SysAngleTurnFinePID_MaxO = MOTION_ACTIVE_ANGLE_PID_FINE_MAXO;
uint8 SysAnglePID_flag = 0;
volatile int g_motion_angle_pid_mode = ANGLE_PID_DEFAULT_MODE;
static volatile int s_motion_angle_turn_runtime_limit_enabled = 0;
/* [angle-min-speed 2026-08-10] TURN 死区最小角速度推进的方向锁存 (0=未锁存, ±1=锁存方向)。 */
static int s_turn_min_speed_dir = 0;
float AngleSetpoint = 0.0f; // 由 IMU 初始化 (zf_device_imu963ra.c)

// Mecanum State
float mecanum_wheel_speed_rpm[4] = {0};
float last_body_vx = 0.0f, last_body_vy = 0.0f, last_body_omega = 0.0f;
float g_max_acc_linear = MOTION_ACTIVE_MAX_ACC_LINEAR;
float g_max_acc_angular = MOTION_ACTIVE_MAX_ACC_ANGULAR;
float g_brake_acc_boost_linear = MOTION_ACTIVE_BRAKE_BOOST_LINEAR;
float g_brake_acc_boost_angular = MOTION_ACTIVE_BRAKE_BOOST_ANGULAR;

// 2026-06-11 [6档-profile] 段间运动规划参数表 (方向维度的"裸"profile)
//   索引顺序: [segment][direction] = [SEG0/SEG1/SEG2] x [FWD_BACK/LATERAL]
//             (SEG 与 body bias/correction、速度 PID 同一种距离分段, 段初由
//              g_body_comp_segment 锁存; 不再按 NORMAL/LONG/SHORT 动作类型分档)
//   字段顺序 {v_max, a_acc, a_dec, min_profile_distance, j_acc, j_dec}
//            (m/s, m/s^2, m/s^2, cm, m/s^3, m/s^3).
//   v_max 巡航速度上限 / a_acc 起步峰值加速度 / a_dec 末端峰值减速度 /
//   min_profile_distance 启用 S 曲线起步约束的最小段长.
//   历史: arrive_speed 字段已删 (死字段, REACHED 改纯死区判定后从未被读);
//         3 个老单维 const (g_profile_normal_move/long_push/short_slide) 已删 (零调用方,
//         值已陈旧被 grid 取代); LATERAL_V/A_SCALE 已删 (死分支, scale=1.0 恒休眠,
//         横向调参直接改 grid 横向 cell 即可, grid 是更细粒度调参面).
MotionProfileConfig g_profile_grid[3][2] =
    MOTION_ACTIVE_PROFILE_GRID_INITIALIZER;

#if MOTION_PARAMETER_VARIANT == MOTION_PARAMETER_VARIANT_DUCT
static const MotionProfileConfig
s_duct_profile_grid_by_level[MOTION_PROFILE_GAME_LEVEL_COUNT][3][2] = {
    DUCT_LEVEL_1_MOTION_PROFILE_GRID_INITIALIZER,
    DUCT_LEVEL_2_MOTION_PROFILE_GRID_INITIALIZER,
    DUCT_LEVEL_3_MOTION_PROFILE_GRID_INITIALIZER
};
#endif

void motion_profile_apply_game_level(uint8_t game_level_1based)
{
#if MOTION_PARAMETER_VARIANT == MOTION_PARAMETER_VARIANT_DUCT
    unsigned int segment;
    unsigned int direction;
    rt_base_t irq_level;

    if (game_level_1based < 1u ||
        game_level_1based > MOTION_PROFILE_GAME_LEVEL_COUNT) {
        return;
    }

    irq_level = rt_hw_interrupt_disable();
    for (segment = 0u; segment < 3u; ++segment) {
        for (direction = 0u; direction < 2u; ++direction) {
            g_profile_grid[segment][direction] =
                s_duct_profile_grid_by_level[game_level_1based - 1u][segment][direction];
        }
    }
    rt_hw_interrupt_enable(irq_level);
#else
    (void)game_level_1based;
#endif
}

float g_pos_kp = MOTION_ACTIVE_POS_KP;
float g_pos_kd = MOTION_ACTIVE_POS_KD;
float g_pos_kd_short = MOTION_ACTIVE_POS_KD_SHORT;
float g_pos_profile_ff_gain = MOTION_ACTIVE_POS_PROFILE_FF_GAIN;
float g_pos_deadband_cm_normal = MOTION_ACTIVE_POS_DEADBAND_NORMAL;
float g_pos_deadband_cm_long = MOTION_ACTIVE_POS_DEADBAND_LONG;
float g_pos_deadband_cm_short = MOTION_ACTIVE_POS_DEADBAND_SHORT;
float g_pos_taper_dist_1 = MOTION_ACTIVE_POS_TAPER_DIST_1;
float g_pos_taper_dist_2 = MOTION_ACTIVE_POS_TAPER_DIST_2;
float g_pos_taper_dist_3 = MOTION_ACTIVE_POS_TAPER_DIST_3;
float g_pos_kp_taper_scale_1 = MOTION_ACTIVE_POS_KP_SCALE_1;
float g_pos_kp_taper_scale_2 = MOTION_ACTIVE_POS_KP_SCALE_2;
float g_pos_kp_taper_scale_3 = MOTION_ACTIVE_POS_KP_SCALE_3;
float g_pos_kd_taper_scale_1 = MOTION_ACTIVE_POS_KD_SCALE_1;
float g_pos_kd_taper_scale_2 = MOTION_ACTIVE_POS_KD_SCALE_2;
float g_pos_kd_taper_scale_3 = MOTION_ACTIVE_POS_KD_SCALE_3;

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

#if MOTION_PROFILE_TRACE_ENABLED && RTT_LOG_ENABLED
static int motion_profile_trace_kd_x1000_for_dist(int control_bucket, float dist_cm)
{
    float kd = (control_bucket == MOTION_BUCKET_SHORT)
                   ? g_pos_kd_short
                   : g_pos_kd;
#if !STRICT_INNER_PD_ENABLED
    kd *= pos_taper_scale_for_dist(dist_cm,
                                  g_pos_kd_taper_scale_1,
                                  g_pos_kd_taper_scale_2,
                                  g_pos_kd_taper_scale_3);
#endif
    return (int)(kd * 1000.0f);
}
#endif

#if PWA_ENABLED
float g_pwa_move_delta_x_cm = 0.0f;
float g_pwa_move_delta_y_cm = 0.0f;
float g_pwa_move_target_dist_cm = 0.0f;
float g_pwa_move_speed_target_pulse = 0.0f;
#endif

#if MOTION_HEADING_FRAME_FIX_ENABLED
float motion_heading_wrap_frame_deg(float angle_deg)
{
    if (isnan(angle_deg) || isinf(angle_deg) ||
        (angle_deg >= -180.0f && angle_deg <= 180.0f)) {
        return angle_deg;
    }

    angle_deg = fmodf(angle_deg, 360.0f);
    if (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    } else if (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static int motion_frame_trig_make(float raw_heading_deg,
                                  float *sin_heading,
                                  float *cos_heading)
{
    float frame_heading_deg;
    float heading_rad;
    float sin_value;
    float cos_value;

    if (sin_heading != RT_NULL) *sin_heading = 0.0f;
    if (cos_heading != RT_NULL) *cos_heading = 0.0f;
    if (sin_heading == RT_NULL || cos_heading == RT_NULL ||
        isnan(raw_heading_deg) || isinf(raw_heading_deg)) {
        return 0;
    }

    frame_heading_deg = motion_heading_wrap_frame_deg(raw_heading_deg);
    heading_rad = frame_heading_deg * DEGREE_TO_RAD;
    cos_value = (float)my_cos(heading_rad);
    sin_value = (float)my_sin(heading_rad);
    if (isnan(sin_value) || isinf(sin_value) ||
        isnan(cos_value) || isinf(cos_value)) {
        return 0;
    }

    *sin_heading = sin_value;
    *cos_heading = cos_value;
    return 1;
}

int motion_body_to_global_planar(float body_fwd, float body_left,
                                 float raw_heading_deg,
                                 float *global_x, float *global_y)
{
    float sin_heading;
    float cos_heading;

    if (global_x != RT_NULL) *global_x = 0.0f;
    if (global_y != RT_NULL) *global_y = 0.0f;
    if (global_x == RT_NULL || global_y == RT_NULL ||
        isnan(body_fwd) || isinf(body_fwd) ||
        isnan(body_left) || isinf(body_left) ||
        !motion_frame_trig_make(raw_heading_deg, &sin_heading, &cos_heading)) {
        return 0;
    }

    *global_x = body_fwd * sin_heading + body_left * cos_heading;
    *global_y = body_fwd * cos_heading - body_left * sin_heading;
    return 1;
}

int motion_global_to_body_planar(float global_x, float global_y,
                                 float raw_heading_deg,
                                 float *body_fwd, float *body_left)
{
    float sin_heading;
    float cos_heading;

    if (body_fwd != RT_NULL) *body_fwd = 0.0f;
    if (body_left != RT_NULL) *body_left = 0.0f;
    if (body_fwd == RT_NULL || body_left == RT_NULL ||
        isnan(global_x) || isinf(global_x) ||
        isnan(global_y) || isinf(global_y) ||
        !motion_frame_trig_make(raw_heading_deg, &sin_heading, &cos_heading)) {
        return 0;
    }

    *body_fwd = global_x * sin_heading + global_y * cos_heading;
    *body_left = global_x * cos_heading - global_y * sin_heading;
    return 1;
}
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
#if MOTION_HEADING_FRAME_FIX_ENABLED
static int motion_project_dxdy_to_body(int dx, int dy, float *v_fwd, float *v_left) {
    const float raw_heading_deg = (float)current_angle;
    float physical_heading_deg;
    float alpha_virt_deg;
    float alpha_rad;
    float cos_a;
    float sin_a;

    if (v_fwd != RT_NULL) *v_fwd = 0.0f;
    if (v_left != RT_NULL) *v_left = 0.0f;
    if (v_fwd == RT_NULL || v_left == RT_NULL ||
        isnan(raw_heading_deg) || isinf(raw_heading_deg)) {
        return 0;
    }

    // 健康域内 physical_heading_deg 与 raw current_angle 逐位相同；virtual 角不二次 wrap。
    physical_heading_deg = motion_heading_wrap_frame_deg(raw_heading_deg);
    alpha_virt_deg = physical_heading_deg + g_target_board_offset_deg;
    alpha_rad = alpha_virt_deg * DEGREE_TO_RAD;
    cos_a = (float)my_cos(alpha_rad);
    sin_a = (float)my_sin(alpha_rad);
    if (isnan(cos_a) || isinf(cos_a) || isnan(sin_a) || isinf(sin_a)) {
        return 0;
    }

    *v_fwd  = (float)dy * sin_a - (float)dx * cos_a;
    *v_left = (float)dy * cos_a + (float)dx * sin_a;
    return 1;
}
#else
static void motion_project_dxdy_to_body(int dx, int dy, float *v_fwd, float *v_left) {
    float alpha_virt_deg = (float)current_angle + g_target_board_offset_deg;
    float alpha_rad = alpha_virt_deg * DEGREE_TO_RAD;
    float cos_a = (float)my_cos(alpha_rad);
    float sin_a = (float)my_sin(alpha_rad);
    *v_fwd  = (float)dy * sin_a - (float)dx * cos_a;
    *v_left = (float)dy * cos_a + (float)dx * sin_a;
}
#endif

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
#if MOTION_HEADING_FRAME_FIX_ENABLED
    if (!motion_project_dxdy_to_body(dx, dy, &v_fwd, &v_left)) {
        return SPEED_PID_DIR_FORWARD;
    }
#else
    motion_project_dxdy_to_body(dx, dy, &v_fwd, &v_left);
#endif
    if (fabsf(v_fwd) >= fabsf(v_left)) {
        return (v_fwd >= 0.0f) ? SPEED_PID_DIR_FORWARD : SPEED_PID_DIR_BACKWARD;
    }
    return (v_left >= 0.0f) ? SPEED_PID_DIR_LEFT : SPEED_PID_DIR_RIGHT;
}

// 2026-07-01 [step3] 2 向 profile direction 派生自 4 向 g_speed_pid_direction.
//   映射: FORWARD/BACKWARD → FORWARD_BACK (纵向), LEFT/RIGHT → LATERAL (横向).
//   替代原独立全局 g_motion_profile_direction + 7 个活 setter 站点 (2 设置 + 4 重置 +
//   1 发车设置; 另有 1 处定义初始化 + 1 处死函数内赋值, 非活路径), 消除并行全局耦合.
//   线程: move_to_position_internal 在物理段入口读取一次, g_speed_pid_direction 是
//   32-bit int ARM 原子读, 无锁安全 (ISR 已无锁读同一变量). 暴露 extern 供入口锁存用.
int motion_profile_direction_from_speed_pid(void) {
    return (g_speed_pid_direction >= SPEED_PID_DIR_LEFT)
               ? MOTION_DIR_LATERAL
               : MOTION_DIR_FORWARD_BACK;
}

// 统一切段 helper：按 (dx_grid, dy_grid) 设 bucket + 4 向 direction。
// action_class 用 VisualGuideSolverActionClass（MOVE / PUSH_EXPLODE）。
// 桶判定与 solver 原始逻辑一致：PUSH/EXPLODE 且距离 > SHORT 阈值 → LONG；
// 距离 <= SHORT 阈值 → SHORT；否则 NORMAL。
void motion_set_segment_profile(int dx_grid, int dy_grid, int action_class)
{
    const int euclid_sq = dx_grid * dx_grid + dy_grid * dy_grid;
    const int is_push = (action_class == VIS_GUIDE_SOLVER_ACTION_CLASS_PUSH_EXPLODE);

    if (euclid_sq > SHORT_BUCKET_EUCLID_MAX_GRID_SQ && is_push) {
        g_motion_profile_bucket = MOTION_BUCKET_LONG;
    } else if (euclid_sq <= SHORT_BUCKET_EUCLID_MAX_GRID_SQ) {
        g_motion_profile_bucket = MOTION_BUCKET_SHORT;
    } else {
        g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
    }
    g_speed_pid_direction = motion_speed_pid_dir_from_global_dxdy(dx_grid, dy_grid);
}

// 统一切段清理：恢复 NORMAL + FORWARD。
void motion_clear_segment_profile(void)
{
    g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
    g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
}

// Profile 选择只在主线程发生；锁存 global cell 指针，因此 PWA 仍可逐拍更新 cell 内容。
// LATERAL_V/A_SCALE 死分支已删，横向参数直接使用 grid 横向 cell。

// 调用方请求桶的唯一合法化入口。
static int motion_profile_bucket_sanitize(int bucket)
{
    if (bucket < MOTION_BUCKET_NORMAL || bucket > MOTION_BUCKET_SHORT) {
        return MOTION_BUCKET_NORMAL;
    }
    return bucket;
}

// 每个物理调用只选择一次桶。显式 SHORT 始终保留；小范围独立纠偏从入口起用 SHORT。
static int motion_profile_segment_bucket(int requested_bucket,
                                         float initial_dist_sq_cm)
{
    const float short_threshold_sq =
        (float)SHORT_BUCKET_EUCLID_MAX_GRID_SQ * GRID_X_UNIT * GRID_X_UNIT;
    const int bucket = motion_profile_bucket_sanitize(requested_bucket);

    if (bucket == MOTION_BUCKET_SHORT ||
        initial_dist_sq_cm <= short_threshold_sq) {
        return MOTION_BUCKET_SHORT;
    }
    return bucket;
}

// 补偿/距离系数按单段总距离分档：<=50cm→SEG0，<=100cm→SEG1，>100cm→SEG2。
// 公开：OMNI 标定日志复用同一分类，保证日志显示的段与运动层实际应用一致。
int body_comp_segment_for_dist_cm(float dist_cm)
{
    if (dist_cm <= BODY_COMP_SEGMENT_DIST_0_CM) {
        return BODY_COMP_SEGMENT_0;
    }
    if (dist_cm <= BODY_COMP_SEGMENT_DIST_1_CM) {
        return BODY_COMP_SEGMENT_1;
    }
    return BODY_COMP_SEGMENT_2;
}

// 2026-08-14 [profile-dist-segment] pick — 接受 distance segment + direction 两个维度,
//   带越界保护。segment 用 BODY_COMP_SEGMENT_0/1/2 (与 body bias/correction、速度 PID
//   同一种距离分段); NORMAL/LONG/SHORT bucket 不再参与速度 cell 选择。
static const MotionProfileConfig *pick_profile_cfg_grid(int segment, int direction)
{
    if (segment < BODY_COMP_SEGMENT_0 || segment >= BODY_COMP_SEGMENT_COUNT) {
        segment = BODY_COMP_SEGMENT_0;
    }
    if (direction != MOTION_DIR_FORWARD_BACK && direction != MOTION_DIR_LATERAL) {
        direction = MOTION_DIR_FORWARD_BACK;
    }
    return &g_profile_grid[segment][direction];
}
extern volatile uint32_t openmv_abs_update_seq;

// --- Velocity Components (Superposition) ---
static struct {
    float vx;
    float vy;
    float omega;
} joystick_vel = {0}, manual_vel = {0};

static uint32_t s_last_live_global_seq = 0;
static uint32_t s_live_global_candidate_seq = 0;

typedef struct {
    uint32_t seq;
    uint32_t tick_ms;
    float row;
    float col;
    int car_row;
    int car_col;
} LiveGlobalSnapshot;
static int read_live_global_snapshot(LiveGlobalSnapshot *snapshot);
static volatile MoveResult s_last_move_result = MOVE_RESULT_ABORTED;
static volatile uint8_t s_motion_cancel_requested = 0u;
static VisualGuideSegmentStatus s_visual_guide_segment_status = {0};
static uint16_t s_visual_no_new_abs_relax_total = 0u;
static uint16_t s_visual_no_new_abs_relax_streak = 0u;
static MoveSegmentPreview s_move_segment_preview = {0};
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
static VisualGuideOdomRecheckPolicy s_visual_guide_odom_recheck_policy = {0};
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
static VisualGuideDiagonalRecheckPolicy s_visual_guide_diagonal_recheck_policy = {0};
#endif
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
static uint8_t s_visual_guide_force_premove_abs_after_mismatch = 0u;
static uint8_t s_visual_guide_live_mismatch_watch_enabled = 0u;
static VisualGuideOdomAbsSettleState s_visual_guide_live_abs_settle = {0};
static uint32_t s_visual_guide_live_abs_last_seq = 0u;
static float s_visual_guide_live_start_row = 0.0f;
static float s_visual_guide_live_start_col = 0.0f;
static uint8_t s_visual_guide_live_start_valid = 0u;
#endif
volatile bool g_is_calibrating = false;

typedef struct {
    float target_row_grid;
    float target_col_grid;
    uint32_t start_tick_ms;
    uint8_t active;
    uint8_t used_segments;
    uint8_t stale_rechecks;
    uint8_t distance_classified;
    uint8_t short_distance_mode;
    uint8_t solver_planned_action_steps;
    uint8_t solver_action_class;
    int solver_start_row_1based;
    int solver_start_col_1based;
    uint8_t solver_start_cell_valid;
#if VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    uint8_t skip_recheck_on_corner; /* 本动作是否命中"绕箱转折"判定，命中则跳过视觉复检 */
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED || VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED
    uint8_t is_diagonal_segment;
#endif
} VisualGuideActionState;

static VisualGuideActionState s_visual_guide_action_state = {0};

static float wrap_angle_deg(float angle_deg)
{
#if MOTION_HEADING_FRAME_FIX_ENABLED
    return motion_heading_wrap_frame_deg(angle_deg);
#else
    // NaN/INF 守卫：传入非有限值时直接返回原值，避免下面的 while 死循环或污染下游 PID。
    if (isnan(angle_deg) || isinf(angle_deg)) {
        return angle_deg;
    }
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
#endif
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

    pose->x_cm = current_position.x;
    pose->y_cm = current_position.y;
    pose->theta_deg = wrap_angle_deg(current_angle);
    pose->vx_body_cmps = position_integration_enabled ? s_encoder_vx_body_cmps : 0.0f;
    pose->vy_body_cmps = position_integration_enabled ? s_encoder_vy_body_cmps : 0.0f;
    pose->tick_ms = tick_ms;
    pose->valid = 1;
}

const char* move_result_name(MoveResult result)
{
    switch (result) {
    case MOVE_RESULT_REACHED:
        return "REACHED";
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
    case MOVE_RESULT_VISUAL_DEGRADED_PASS:
        return "VIS_DEGRADED_PASS";
    case MOVE_RESULT_VISUAL_ODOM_ABS_MISMATCH:
        return "VIS_ODOM_ABS_MISMATCH";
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
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    visual_guide_odom_recheck_reset(&s_visual_guide_odom_recheck_policy);
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    visual_guide_diagonal_recheck_reset(&s_visual_guide_diagonal_recheck_policy);
#endif
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
    s_visual_guide_force_premove_abs_after_mismatch = 0u;
    s_visual_guide_live_mismatch_watch_enabled = 0u;
    visual_guide_odom_abs_settle_reset(&s_visual_guide_live_abs_settle);
    s_visual_guide_live_abs_last_seq = 0u;
    s_visual_guide_live_start_row = 0.0f;
    s_visual_guide_live_start_col = 0.0f;
    s_visual_guide_live_start_valid = 0u;
#endif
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

#if VIS_GUIDE_POSTCHECK_ENABLED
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
#endif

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

#if VIS_GUIDE_POSTCHECK_ENABLED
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
#endif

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
    s_visual_guide_action_state.start_tick_ms = 0u;
    s_visual_guide_action_state.active = 0u;
    s_visual_guide_action_state.used_segments = 0u;
    s_visual_guide_action_state.stale_rechecks = 0u;
    s_visual_guide_action_state.distance_classified = 0u;
    s_visual_guide_action_state.short_distance_mode = 0u;
    s_visual_guide_action_state.solver_planned_action_steps = 0u;
    s_visual_guide_action_state.solver_action_class = VIS_GUIDE_SOLVER_ACTION_CLASS_NONE;
    s_visual_guide_action_state.solver_start_row_1based = 0;
    s_visual_guide_action_state.solver_start_col_1based = 0;
    s_visual_guide_action_state.solver_start_cell_valid = 0u;
#if VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    s_visual_guide_action_state.skip_recheck_on_corner = 0u;
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED || VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED
    s_visual_guide_action_state.is_diagonal_segment = 0u;
#endif
}

static void visual_guide_action_begin_locked(float target_row_grid,
                                             float target_col_grid,
                                             uint32_t start_tick_ms)
{
    s_visual_guide_action_state.target_row_grid = target_row_grid;
    s_visual_guide_action_state.target_col_grid = target_col_grid;
    s_visual_guide_action_state.start_tick_ms = start_tick_ms;
    s_visual_guide_action_state.active = 1u;
    s_visual_guide_action_state.used_segments = 0u;
    s_visual_guide_action_state.stale_rechecks = 0u;
    s_visual_guide_action_state.distance_classified = 0u;
    s_visual_guide_action_state.short_distance_mode = 0u;
    s_visual_guide_action_state.solver_planned_action_steps =
        s_move_segment_preview.solver_planned_action_steps;
    s_visual_guide_action_state.solver_action_class =
        s_move_segment_preview.solver_action_class;
    s_visual_guide_action_state.solver_start_row_1based =
        s_move_segment_preview.solver_start_row_1based;
    s_visual_guide_action_state.solver_start_col_1based =
        s_move_segment_preview.solver_start_col_1based;
    s_visual_guide_action_state.solver_start_cell_valid =
        s_move_segment_preview.solver_start_cell_valid;
#if VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    s_visual_guide_action_state.skip_recheck_on_corner =
        s_move_segment_preview.allow_corner_keep_speed;
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED || VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED
    s_visual_guide_action_state.is_diagonal_segment =
        s_move_segment_preview.is_diagonal_segment;
#endif
}

static float visual_guide_get_segment_scale(int segment_index_1based,
                                            uint8_t short_distance_mode,
                                            uint8_t solver_planned_action_steps,
                                            uint8_t solver_action_class)
{
    if (segment_index_1based <= 1) {
        if (solver_planned_action_steps == 1u) {
            if (solver_action_class == VIS_GUIDE_SOLVER_ACTION_CLASS_MOVE) {
                return VIS_GUIDE_SOLVER_ONE_GRID_MOVE_SEGMENT_SCALE_1;
            }
            if (solver_action_class == VIS_GUIDE_SOLVER_ACTION_CLASS_PUSH_EXPLODE) {
                return VIS_GUIDE_SOLVER_ONE_GRID_PUSH_EXPLODE_SEGMENT_SCALE_1;
            }
        }
        if (solver_planned_action_steps == 2u) {
            if (solver_action_class == VIS_GUIDE_SOLVER_ACTION_CLASS_MOVE) {
                return VIS_GUIDE_SOLVER_TWO_GRID_MOVE_SEGMENT_SCALE_1;
            }
            if (solver_action_class == VIS_GUIDE_SOLVER_ACTION_CLASS_PUSH_EXPLODE) {
                return VIS_GUIDE_SOLVER_TWO_GRID_PUSH_EXPLODE_SEGMENT_SCALE_1;
            }
        }
    }

    if (short_distance_mode) {
        if (segment_index_1based <= 1) {
            return VIS_GUIDE_SHORT_SEGMENT_SCALE_1;
        }
        if (segment_index_1based == 2) {
            return VIS_GUIDE_SHORT_SEGMENT_SCALE_2;
        }
        return VIS_GUIDE_SHORT_SEGMENT_SCALE_3;
    }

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

#if VIS_GUIDE_POSTCHECK_ENABLED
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
    uint16_t examined_frames = 0u;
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

#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
        if ((now_ms - wait_start_ms) >= VIS_GUIDE_POSTCHECK_HARD_TIMEOUT_MS ||
            examined_frames >= VIS_GUIDE_POSTCHECK_MAX_EXAMINED_FRAMES) {
            LOG_I("[VIS_GUIDE] seg%d post-check hard bound elapsed=%ums examined=%u/%u ref=%u\n",
                       current_segment_index,
                       (unsigned int)(now_ms - wait_start_ms),
                       (unsigned int)examined_frames,
                       (unsigned int)VIS_GUIDE_POSTCHECK_MAX_EXAMINED_FRAMES,
                       (unsigned int)ref_seq);
            break;
        }
#endif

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
#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
            examined_frames++;
#endif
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
#if VIS_GUIDE_POSTCHECK_HIT_BEEP_ENABLED
                if (consecutive_hits == 1u) {
                    buzzer_try_send(1);   /* 调试: 复检第一帧命中, 响一声 */
                }
#endif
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
#endif

void move_set_segment_preview(const MoveSegmentPreview *preview)
{
    rt_base_t level = rt_hw_interrupt_disable();

    if (preview) {
        s_move_segment_preview = *preview;
    } else {
        s_move_segment_preview.next_dir = '\0';
        s_move_segment_preview.allow_corner_keep_speed = 0u;
        s_move_segment_preview.solver_planned_action_steps = 0u;
        s_move_segment_preview.solver_action_class = VIS_GUIDE_SOLVER_ACTION_CLASS_NONE;
        s_move_segment_preview.solver_start_row_1based = 0;
        s_move_segment_preview.solver_start_col_1based = 0;
        s_move_segment_preview.solver_start_cell_valid = 0u;
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED || VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED
        s_move_segment_preview.is_diagonal_segment = 0u;
#endif
    }

    rt_hw_interrupt_enable(level);
}

void move_clear_segment_preview(void)
{
    MoveSegmentPreview preview = {0};
    move_set_segment_preview(&preview);
}


uint8_t visual_global_debug_get_status(uint32_t *rx_seq, uint32_t *applied_seq, uint32_t *age_ms)
{
    LiveGlobalSnapshot snapshot;
    uint32_t now_tick_ms = rt_tick_get();
    uint32_t local_rx_seq = openmv_abs_update_seq;
    uint32_t local_applied_seq = s_last_live_global_seq;
    uint32_t local_tick_ms = 0u;
    uint32_t local_age_ms = 0u;
    uint8_t valid = 0u;
    uint8_t has_snapshot = 0u;

    memset(&snapshot, 0, sizeof(snapshot));

    if (read_live_global_snapshot(&snapshot)) {
        has_snapshot = 1u;
        local_rx_seq = snapshot.seq;
        local_tick_ms = snapshot.tick_ms;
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
    if (has_snapshot &&
        local_rx_seq != 0u &&
        snapshot.row > 0.0f &&
        snapshot.col > 0.0f &&
        local_age_ms <= VISUAL_GLOBAL_LIVE_MAX_AGE_MS) {
        valid = 1u;
    }

    return valid;
}

static int read_live_global_snapshot(LiveGlobalSnapshot *snapshot)
{
    OpenmvAbsCommittedSnapshot committed;

    if (!snapshot) {
        return 0;
    }

    if (!openmv_abs_committed_snapshot_read(&committed) || !committed.valid) {
        return 0;
    }

    snapshot->seq = committed.seq;
    snapshot->tick_ms = committed.tick_ms;
    snapshot->row = committed.abs_row;
    snapshot->col = committed.abs_col;
    snapshot->car_row = committed.car_row;
    snapshot->car_col = committed.car_col;
    return 1;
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
        // observer_pose 反向写 current_position，保持四主动轮 + ABS 观测器单一位姿源。
        current_position.x = observer_pose.x_cm;
        current_position.y = observer_pose.y_cm;
    }
}

static int apply_visual_measurement(const VisionPoseMeasurement *meas)
{
    if (!meas || !meas->valid) {
        return 0;
    }

    pose_observer_reset(meas->meas_x_cm, meas->meas_y_cm, current_angle);
    return 1;
}

static void pose_observer_seed_locked(float x_cm, float y_cm, float theta_deg, uint32_t tick_ms)
{
    memset(&g_pose_observer, 0, sizeof(g_pose_observer));
    g_pose_observer.pose_now.x_cm = x_cm;
    g_pose_observer.pose_now.y_cm = y_cm;
    g_pose_observer.pose_now.theta_deg = wrap_angle_deg(theta_deg);
    g_pose_observer.pose_now.vx_body_cmps = 0.0f;
    g_pose_observer.pose_now.vy_body_cmps = 0.0f;
    g_pose_observer.pose_now.tick_ms = tick_ms;
    g_pose_observer.pose_now.valid = 1;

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
        current_position.z = 0.0f;
        return;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    current_position.z = 0.0f;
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
        tick_ms = g_pose_observer.pose_now.tick_ms + (uint32_t)(CONTROL_LOOP_DT * 1000.0f);
    }

    uint32_t dt_ms = tick_ms - g_pose_observer.pose_now.tick_ms;
    ObserverPose next_pose = g_pose_observer.pose_now;

    next_pose.theta_deg = wrap_angle_deg(theta_deg);
    next_pose.vx_body_cmps = vx_body_cmps;
    next_pose.vy_body_cmps = vy_body_cmps;
    next_pose.tick_ms = tick_ms;
    observer_integrate_xy(&next_pose.x_cm, &next_pose.y_cm, vx_body_cmps, vy_body_cmps, next_pose.theta_deg, (float)dt_ms / 1000.0f);

    g_pose_observer.pose_now = next_pose;
    g_pose_observer.pose_now.valid = 1;
    pose_observer_publish_locked();
    rt_hw_interrupt_enable(level);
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

int build_vision_measurement_from_abs(VisionPoseMeasurement *meas, float abs_row, float abs_col,
                                      uint32_t now_tick_ms)
{
    if (!meas || abs_row <= 0.0f || abs_col <= 0.0f) {
        return 0;
    }

    memset(meas, 0, sizeof(*meas));
    meas->meas_x_cm = abs_col * GRID_X_UNIT;
    meas->meas_y_cm = abs_row * GRID_Y_UNIT;
    meas->arrival_tick_ms = now_tick_ms;
    meas->measurement_type = VISION_MEAS_TYPE_GLOBAL_GRID;
    meas->source_type = VISION_MEAS_SOURCE_VISUAL_ABS_GRID;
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
    float row = 0.0f;
    float col = 0.0f;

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
        row = snapshot->row;
        col = snapshot->col;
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
    LOG_I("[ABS APPLY] stage=%s reason=%s seq=%u age=%u row_x100=%d col_x100=%d car=(%d,%d)\n",
               stage,
               reason,
               (unsigned int)seq,
               (unsigned int)age_ms,
               (int)(row * 100.0f),
               (int)(col * 100.0f),
               car_row,
               car_col);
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

    if (now_tick_ms < snapshot.tick_ms || (now_tick_ms - snapshot.tick_ms) > VISUAL_GLOBAL_LIVE_MAX_AGE_MS) {
        abs_apply_log_event("build", "stale", &snapshot, now_tick_ms);
        return 0;
    }

    if (!build_vision_measurement_from_abs(meas, snapshot.row, snapshot.col,
                                           snapshot.tick_ms)) {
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
    // Output: encoder pulses per PID_dT (2ms).
    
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
    // ENCODER_LINES is the active hardware's actual QTIMER CNTR count/rev.
    float pulses_per_sec = encoder_revs_per_sec * ENCODER_LINES;

    return pulses_per_sec * PID_dT;
}

float pulse_to_regular(float pulse) {
    // Input: encoder pulses per PID_dT (2ms).
    // Output: Wheel Angular Velocity (Rad/s)

    // 1. Convert Pulses to Encoder Revs (1024 脉冲/圈)
    // Use the same active count scale as regular_to_pulse() above.
    float encoder_revs = pulse / ENCODER_LINES;
    
    // 2. Convert to Wheel Revs
    // Wheel Speed = Encoder Speed * (30/70)
    float wheel_revs = encoder_revs * (ENCODER_GEAR_TEETH / DRIVEN_GEAR_TEETH);
    
    // 3. Convert to Wheel Angular Velocity (Rad/s)
    float wheel_omega = (wheel_revs / PID_dT) * 2.0f * My_PI;
    
    return wheel_omega;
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
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
    if (motion_move_rotate_is_pending()) {
        return (v_fwd >= 0.0f) ? MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG0
                               : MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG0;
    }
#endif
    return (v_fwd >= 0.0f) ? MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG0
                           : MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG0;
}

static inline float motion_body_left_correction(float v_left)
{
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
    if (motion_move_rotate_is_pending()) {
        return (v_left >= 0.0f) ? MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG0
                                : MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG0;
    }
#endif
    return (v_left >= 0.0f) ? MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG0
                            : MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG0;
}

#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED || BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
// bias/correction 共用的物理方向 + 距离段 selection：
//   bit0..3 = FWD/BACK/LEFT/RIGHT，bit4..5 = 距离段 SEG0/1/2，0=identity。
//   MOVE_ROTATE_BODY_CORRECTION_ENABLED=1 时 bit6 = 边移边转独立距离系数表。
//   段与方向（及表源）一起编码，随 pending/odometry 一拍滞后交接，保证控制/里程计同拍同段同向同表。
// 保留历史命名以保证 correction 开关关闭时的符号与产物稳定。
#define BODY_STRAIGHT_SELECTION_IDENTITY       (0u)
#define BODY_STRAIGHT_SELECTION_BIT(direction) (1u << (uint32_t)(direction))
#define BODY_STRAIGHT_SELECTION_FWD            BODY_STRAIGHT_SELECTION_BIT(SPEED_PID_DIR_FORWARD)
#define BODY_STRAIGHT_SELECTION_BACK           BODY_STRAIGHT_SELECTION_BIT(SPEED_PID_DIR_BACKWARD)
#define BODY_STRAIGHT_SELECTION_LEFT           BODY_STRAIGHT_SELECTION_BIT(SPEED_PID_DIR_LEFT)
#define BODY_STRAIGHT_SELECTION_RIGHT          BODY_STRAIGHT_SELECTION_BIT(SPEED_PID_DIR_RIGHT)
#define BODY_STRAIGHT_SELECTION_DIRECTION_MASK ((1u << SPEED_PID_DIR_COUNT) - 1u)
#define BODY_COMP_SEGMENT_BITS                 (2u)
#define BODY_COMP_SEGMENT_SHIFT                (SPEED_PID_DIR_COUNT)
#define BODY_COMP_SEGMENT_MASK                 (((1u << BODY_COMP_SEGMENT_BITS) - 1u) << BODY_COMP_SEGMENT_SHIFT)
#define BODY_COMP_SELECTION_SEGMENT(seg)       (((uint32_t)(seg)) << BODY_COMP_SEGMENT_SHIFT)
#define BODY_COMP_SELECTION_SEGMENT_OF(sel)    ((int)(((sel) & BODY_COMP_SEGMENT_MASK) >> BODY_COMP_SEGMENT_SHIFT))
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
/* selection bit6: 本拍控制除法用的是边移边转独立距离系数表；随 pending 一拍交给里程计。 */
#define BODY_COMP_TABLE_SHIFT                  (SPEED_PID_DIR_COUNT + BODY_COMP_SEGMENT_BITS)
#define BODY_COMP_SELECTION_MOVE_ROTATE        (1u << BODY_COMP_TABLE_SHIFT)
#define BODY_COMP_SELECTION_IS_MOVE_ROTATE(sel) (((sel) & BODY_COMP_SELECTION_MOVE_ROTATE) != 0u)
#define BODY_STRAIGHT_SELECTION_VALID_MASK     (BODY_STRAIGHT_SELECTION_DIRECTION_MASK | \
                                                BODY_COMP_SEGMENT_MASK | \
                                                BODY_COMP_SELECTION_MOVE_ROTATE)
#else
#define BODY_STRAIGHT_SELECTION_VALID_MASK     (BODY_STRAIGHT_SELECTION_DIRECTION_MASK | BODY_COMP_SEGMENT_MASK)
#endif

typedef struct {
    float fwd;
    float left;
} PhysicalBodyPlanarVelocity;

#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
typedef struct {
    float tangent;
    uint8 valid;
} BodyStraightBiasTangent;

// 距离段 × 方向的 bias 角度常量表（编译期 active 值）；tangent 在 init 时缓存。
static const float s_body_straight_bias_deg[BODY_COMP_SEGMENT_COUNT][SPEED_PID_DIR_COUNT] = {
    { MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG0, MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG0,
      MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG0, MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG0 },
    { MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG1, MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG1,
      MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG1, MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG1 },
    { MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG2, MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG2,
      MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG2, MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG2 },
};
static BodyStraightBiasTangent s_body_straight_bias_tangent[BODY_COMP_SEGMENT_COUNT][SPEED_PID_DIR_COUNT];
static volatile uint32_t s_body_straight_bias_pending_selection = BODY_STRAIGHT_SELECTION_IDENTITY;
static volatile uint32_t s_body_straight_bias_odometry_selection = BODY_STRAIGHT_SELECTION_IDENTITY;
static uint8 s_body_straight_bias_initialized = 0u;
#endif

static PhysicalBodyPlanarVelocity motion_physical_body_from_legacy(float legacy_vx,
                                                                    float legacy_vy)
{
    PhysicalBodyPlanarVelocity physical;

    physical.fwd = -legacy_vx;
    physical.left = -legacy_vy;
    return physical;
}

static void motion_physical_body_to_legacy(const PhysicalBodyPlanarVelocity *physical,
                                           float *legacy_vx,
                                           float *legacy_vy)
{
    if (physical == RT_NULL || legacy_vx == RT_NULL || legacy_vy == RT_NULL) {
        return;
    }
    *legacy_vx = -physical->fwd;
    *legacy_vy = -physical->left;
}

#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
void motion_body_straight_bias_init(void)
{
    for (int segment = 0; segment < BODY_COMP_SEGMENT_COUNT; segment++) {
        for (int direction = 0; direction < SPEED_PID_DIR_COUNT; direction++) {
            const float bias_rad = s_body_straight_bias_deg[segment][direction] * DEGREE_TO_RAD;
            const float cos_value = (float)my_cos(bias_rad);
            const float sin_value = (float)my_sin(bias_rad);
            float tangent = 0.0f;
            uint8 valid = 0u;

            if (!isnan(cos_value) && !isinf(cos_value) &&
                !isnan(sin_value) && !isinf(sin_value) &&
                fabsf(cos_value) > FLT_EPSILON) {
                tangent = sin_value / cos_value;
                if (!isnan(tangent) && !isinf(tangent)) {
                    valid = 1u;
                }
            }
            s_body_straight_bias_tangent[segment][direction].tangent = tangent;
            s_body_straight_bias_tangent[segment][direction].valid = valid;
        }
    }
    s_body_straight_bias_pending_selection = BODY_STRAIGHT_SELECTION_IDENTITY;
    s_body_straight_bias_odometry_selection = BODY_STRAIGHT_SELECTION_IDENTITY;
    s_body_straight_bias_initialized = 1u;
}
#endif

static uint32_t motion_body_straight_bias_selection(const PhysicalBodyPlanarVelocity *physical)
{
    uint32_t selection = BODY_STRAIGHT_SELECTION_IDENTITY;

    if (physical == RT_NULL) {
        return selection;
    }
    if (physical->fwd > 0.0f) {
        selection |= BODY_STRAIGHT_SELECTION_FWD;
    } else if (physical->fwd < 0.0f) {
        selection |= BODY_STRAIGHT_SELECTION_BACK;
    }
    if (physical->left > 0.0f) {
        selection |= BODY_STRAIGHT_SELECTION_LEFT;
    } else if (physical->left < 0.0f) {
        selection |= BODY_STRAIGHT_SELECTION_RIGHT;
    }
    return selection;
}

static int motion_body_straight_bias_selection_valid(uint32_t selection)
{
    const uint32_t directions = selection & BODY_STRAIGHT_SELECTION_DIRECTION_MASK;
    const int segment = BODY_COMP_SELECTION_SEGMENT_OF(selection);

    if ((selection & ~BODY_STRAIGHT_SELECTION_VALID_MASK) != 0u ||
        (selection != BODY_STRAIGHT_SELECTION_IDENTITY && directions == 0u) ||
        (directions & (BODY_STRAIGHT_SELECTION_FWD | BODY_STRAIGHT_SELECTION_BACK)) ==
            (BODY_STRAIGHT_SELECTION_FWD | BODY_STRAIGHT_SELECTION_BACK) ||
        (directions & (BODY_STRAIGHT_SELECTION_LEFT | BODY_STRAIGHT_SELECTION_RIGHT)) ==
            (BODY_STRAIGHT_SELECTION_LEFT | BODY_STRAIGHT_SELECTION_RIGHT) ||
        segment >= BODY_COMP_SEGMENT_COUNT) {
        return 0;
    }
    return 1;
}

#if BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
// 距离段 × 方向的 correction 常量表（编译期 active 值）。
static const float s_body_correction[BODY_COMP_SEGMENT_COUNT][SPEED_PID_DIR_COUNT] = {
    { MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG0, MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG0,
      MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG0, MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG0 },
    { MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG1, MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG1,
      MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG1, MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG1 },
    { MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG2, MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG2,
      MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG2, MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG2 },
};
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
/* 边移边转挂起期独立距离系数表；分段/方向与 s_body_correction 相同。 */
static const float s_move_rotate_body_correction[BODY_COMP_SEGMENT_COUNT][SPEED_PID_DIR_COUNT] = {
    { MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG0, MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG0,
      MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG0, MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG0 },
    { MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG1, MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG1,
      MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG1, MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG1 },
    { MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG2, MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG2,
      MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG2, MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG2 },
};
#endif
static volatile uint32_t s_body_correction_pending_selection = BODY_STRAIGHT_SELECTION_IDENTITY;
static volatile uint32_t s_body_correction_odometry_selection = BODY_STRAIGHT_SELECTION_IDENTITY;

void motion_body_correction_init(void)
{
    s_body_correction_pending_selection = BODY_STRAIGHT_SELECTION_IDENTITY;
    s_body_correction_odometry_selection = BODY_STRAIGHT_SELECTION_IDENTITY;
}

static float motion_body_correction_fwd_from_selection(uint32_t selection)
{
    const int segment = BODY_COMP_SELECTION_SEGMENT_OF(selection);
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
    if (BODY_COMP_SELECTION_IS_MOVE_ROTATE(selection)) {
        if ((selection & BODY_STRAIGHT_SELECTION_FWD) != 0u) {
            return s_move_rotate_body_correction[segment][SPEED_PID_DIR_FORWARD];
        }
        if ((selection & BODY_STRAIGHT_SELECTION_BACK) != 0u) {
            return s_move_rotate_body_correction[segment][SPEED_PID_DIR_BACKWARD];
        }
        return 1.0f;
    }
#endif
    if ((selection & BODY_STRAIGHT_SELECTION_FWD) != 0u) {
        return s_body_correction[segment][SPEED_PID_DIR_FORWARD];
    }
    if ((selection & BODY_STRAIGHT_SELECTION_BACK) != 0u) {
        return s_body_correction[segment][SPEED_PID_DIR_BACKWARD];
    }
    return 1.0f;
}

static float motion_body_correction_left_from_selection(uint32_t selection)
{
    const int segment = BODY_COMP_SELECTION_SEGMENT_OF(selection);
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
    if (BODY_COMP_SELECTION_IS_MOVE_ROTATE(selection)) {
        if ((selection & BODY_STRAIGHT_SELECTION_LEFT) != 0u) {
            return s_move_rotate_body_correction[segment][SPEED_PID_DIR_LEFT];
        }
        if ((selection & BODY_STRAIGHT_SELECTION_RIGHT) != 0u) {
            return s_move_rotate_body_correction[segment][SPEED_PID_DIR_RIGHT];
        }
        return 1.0f;
    }
#endif
    if ((selection & BODY_STRAIGHT_SELECTION_LEFT) != 0u) {
        return s_body_correction[segment][SPEED_PID_DIR_LEFT];
    }
    if ((selection & BODY_STRAIGHT_SELECTION_RIGHT) != 0u) {
        return s_body_correction[segment][SPEED_PID_DIR_RIGHT];
    }
    return 1.0f;
}

// 纯计算：按 post-shear 物理分量选择同名 correction 并执行控制侧除法。
// 段号由调用方(apply_mecanum_kinematics / PWA 镜像)从 g_body_comp_segment 传入并编码进 selection。
// MOVE_ROTATE_BODY_CORRECTION_ENABLED=1 且挂起期时额外编码独立表源，供同拍里程计复用。
static uint32_t motion_body_correction_apply_control(PhysicalBodyPlanarVelocity *physical, int segment)
{
    uint32_t selection;

    if (physical == RT_NULL) {
        return BODY_STRAIGHT_SELECTION_IDENTITY;
    }
    selection = motion_body_straight_bias_selection(physical);
    if (selection == BODY_STRAIGHT_SELECTION_IDENTITY) {
        return BODY_STRAIGHT_SELECTION_IDENTITY;
    }
    selection |= BODY_COMP_SELECTION_SEGMENT(segment);
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
    if (motion_move_rotate_is_pending()) {
        selection |= BODY_COMP_SELECTION_MOVE_ROTATE;
    }
#endif
    physical->fwd /= motion_body_correction_fwd_from_selection(selection);
    physical->left /= motion_body_correction_left_from_selection(selection);
    return selection;
}

static void motion_body_correction_publish_pending(uint32_t selection)
{
    s_body_correction_pending_selection =
        motion_body_straight_bias_selection_valid(selection)
            ? selection : BODY_STRAIGHT_SELECTION_IDENTITY;
}

static void motion_body_correction_apply_odometry(float *v_fwd, float *v_left)
{
    uint32_t selection = s_body_correction_odometry_selection;
    const uint32_t fwd_back_mask = BODY_STRAIGHT_SELECTION_FWD |
                                   BODY_STRAIGHT_SELECTION_BACK;
    const uint32_t left_right_mask = BODY_STRAIGHT_SELECTION_LEFT |
                                     BODY_STRAIGHT_SELECTION_RIGHT;

    if (v_fwd != RT_NULL && v_left != RT_NULL) {
        PhysicalBodyPlanarVelocity physical;

        physical.fwd = *v_fwd;
        physical.left = *v_left;
        if (!motion_body_straight_bias_selection_valid(selection)) {
            selection = BODY_STRAIGHT_SELECTION_IDENTITY;
        }
        if ((selection & fwd_back_mask) == 0u) {
            if (physical.fwd > 0.0f) {
                selection |= BODY_STRAIGHT_SELECTION_FWD;
            } else if (physical.fwd < 0.0f) {
                selection |= BODY_STRAIGHT_SELECTION_BACK;
            }
        }
        if ((selection & left_right_mask) == 0u) {
            if (physical.left > 0.0f) {
                selection |= BODY_STRAIGHT_SELECTION_LEFT;
            } else if (physical.left < 0.0f) {
                selection |= BODY_STRAIGHT_SELECTION_RIGHT;
            }
        }
        physical.fwd *= motion_body_correction_fwd_from_selection(selection);
        physical.left *= motion_body_correction_left_from_selection(selection);
        *v_fwd = physical.fwd;
        *v_left = physical.left;
    }

    s_body_correction_odometry_selection = s_body_correction_pending_selection;
}
#endif

#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
static int motion_body_straight_bias_tangents(uint32_t selection,
                                              float *t_long,
                                              float *t_lat)
{
    const int segment = BODY_COMP_SELECTION_SEGMENT_OF(selection);

    if (!s_body_straight_bias_initialized || t_long == RT_NULL || t_lat == RT_NULL ||
        !motion_body_straight_bias_selection_valid(selection)) {
        return 0;
    }

    *t_long = 0.0f;
    *t_lat = 0.0f;
    if ((selection & BODY_STRAIGHT_SELECTION_FWD) != 0u) {
        if (!s_body_straight_bias_tangent[segment][SPEED_PID_DIR_FORWARD].valid) return 0;
        *t_long = s_body_straight_bias_tangent[segment][SPEED_PID_DIR_FORWARD].tangent;
    } else if ((selection & BODY_STRAIGHT_SELECTION_BACK) != 0u) {
        if (!s_body_straight_bias_tangent[segment][SPEED_PID_DIR_BACKWARD].valid) return 0;
        *t_long = s_body_straight_bias_tangent[segment][SPEED_PID_DIR_BACKWARD].tangent;
    }
    if ((selection & BODY_STRAIGHT_SELECTION_LEFT) != 0u) {
        if (!s_body_straight_bias_tangent[segment][SPEED_PID_DIR_LEFT].valid) return 0;
        *t_lat = s_body_straight_bias_tangent[segment][SPEED_PID_DIR_LEFT].tangent;
    } else if ((selection & BODY_STRAIGHT_SELECTION_RIGHT) != 0u) {
        if (!s_body_straight_bias_tangent[segment][SPEED_PID_DIR_RIGHT].valid) return 0;
        *t_lat = s_body_straight_bias_tangent[segment][SPEED_PID_DIR_RIGHT].tangent;
    }
    return 1;
}

// 纯计算 helper：PWA 镜像可复用，但只有实际控制出口负责发布 pending selection。
// 段号由调用方从 g_body_comp_segment 传入并编码进 selection。
static uint32_t motion_body_straight_bias_apply_control(PhysicalBodyPlanarVelocity *physical, int segment)
{
    PhysicalBodyPlanarVelocity input;
    PhysicalBodyPlanarVelocity output;
    uint32_t selection;
    float t_long;
    float t_lat;
    float det;

    if (!s_body_straight_bias_initialized || physical == RT_NULL) {
        return BODY_STRAIGHT_SELECTION_IDENTITY;
    }
    input = *physical;
    selection = motion_body_straight_bias_selection(&input);
    if (selection == BODY_STRAIGHT_SELECTION_IDENTITY) {
        return BODY_STRAIGHT_SELECTION_IDENTITY;
    }
    selection |= BODY_COMP_SELECTION_SEGMENT(segment);
    if (!motion_body_straight_bias_tangents(selection, &t_long, &t_lat)) {
        return BODY_STRAIGHT_SELECTION_IDENTITY;
    }
    det = 1.0f + t_long * t_lat;
    if (isnan(det) || isinf(det) || fabsf(det) <= FLT_EPSILON) {
        return BODY_STRAIGHT_SELECTION_IDENTITY;
    }

    output.fwd = input.fwd - t_lat * input.left;
    output.left = input.left + t_long * input.fwd;
    if (isnan(output.fwd) || isinf(output.fwd) ||
        isnan(output.left) || isinf(output.left)) {
        return BODY_STRAIGHT_SELECTION_IDENTITY;
    }
    *physical = output;
    return selection;
}

static void motion_body_straight_bias_publish_pending(uint32_t selection)
{
    s_body_straight_bias_pending_selection =
        motion_body_straight_bias_selection_valid(selection)
            ? selection : BODY_STRAIGHT_SELECTION_IDENTITY;
}

static void motion_body_straight_bias_apply_inverse(PhysicalBodyPlanarVelocity *physical,
                                                    uint32_t selection)
{
    PhysicalBodyPlanarVelocity input;
    PhysicalBodyPlanarVelocity output;
    float t_long;
    float t_lat;
    float det;

    if (!s_body_straight_bias_initialized || physical == RT_NULL ||
        selection == BODY_STRAIGHT_SELECTION_IDENTITY ||
        !motion_body_straight_bias_tangents(selection, &t_long, &t_lat)) {
        return;
    }
    det = 1.0f + t_long * t_lat;
    if (isnan(det) || isinf(det) || fabsf(det) <= FLT_EPSILON) {
        return;
    }

    input = *physical;
    output.fwd = (input.fwd + t_lat * input.left) / det;
    output.left = (input.left - t_long * input.fwd) / det;
    if (isnan(output.fwd) || isinf(output.fwd) ||
        isnan(output.left) || isinf(output.left)) {
        return;
    }
    *physical = output;
}

static void motion_body_straight_bias_apply_odometry(float *v_fwd, float *v_left)
{
    // 里程计消费上一拍实际方向 + 距离段；变体(NORMAL/DUCT)在编译期固定，段在段初锁存。
    const uint32_t odometry_selection = s_body_straight_bias_odometry_selection;
    PhysicalBodyPlanarVelocity physical;

    if (v_fwd != RT_NULL && v_left != RT_NULL) {
        physical.fwd = *v_fwd;
        physical.left = *v_left;
        motion_body_straight_bias_apply_inverse(&physical, odometry_selection);
        *v_fwd = physical.fwd;
        *v_left = physical.left;
    }

    // 当前编码器帧消费完后，才把本拍新轮目标的方向晋升给下一帧。
    s_body_straight_bias_odometry_selection = s_body_straight_bias_pending_selection;
}
#endif
#endif

// --- Positioning ---
// 把 4 轮轮缘线速度 (m/s) → 物理车体 fwd/left/omega → 位姿积分。
// 符号链：
//   speed_fl/fr/rl/rr : 4 轮编码器测得角速度，正负号 = 编码器原始读数方向
//   body_fwd/body_left: 麦轮反解后统一取负，恢复物理 fwd>0 前进、left>0 左移
//   MOTION_ACTIVE_BODY_*_CORRECTION 是当前固件四向物理参数（轮径、齿比、方向摩擦）补偿系数。
//   新路径按上一拍控制发布的 post-shear 物理方向乘同名 correction，再做 bias 精确逆变换；
//   correction 结构开关关闭时保留历史按编码器物理符号即时选档的乘法路径。
void update_position(float speed_fl, float speed_fr, float speed_rl, float speed_rr, float dt) {
    // 1. Inverse Kinematics for Mecanum (Robot Frame Velocities)
    // Robot Frame: Forward (vx), Left (vy)
    float v_fwd = (speed_fl + speed_fr + speed_rl + speed_rr) / 4.0f;   // 4 轮角速度平均 → 车体纵向速度 (rad/s·r)
    float v_left = (-speed_fl + speed_fr + speed_rl - speed_rr) / 4.0f; // 麦轮反扭: 左/右侧反向求和 → 车体横向速度 (rad/s·r)
    float integrate_dt = (dt > 0.0f) ? dt : CONTROL_LOOP_DT;
    float body_fwd = -v_fwd;
    float body_left = -v_left;

    // 四向偏差补偿 (Odometry Path: Multiply)
#if BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
    v_fwd = body_fwd;
    v_left = body_left;
    motion_body_correction_apply_odometry(&v_fwd, &v_left);
#else
    v_fwd = body_fwd * motion_body_fwd_correction(body_fwd);     // 硬件方向补偿 * 物理参数修正
    v_left = body_left * motion_body_left_correction(body_left); // 硬件方向补偿 * 物理参数修正
#endif
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
    motion_body_straight_bias_apply_odometry(&v_fwd, &v_left);
#endif

    s_encoder_vx_body_cmps = v_fwd * 100.0f;  // m/s → cm/s，喂给位姿观测器
    s_encoder_vy_body_cmps = v_left * 100.0f; // m/s → cm/s，喂给位姿观测器

    if (POSE_OBSERVER_ENABLED) {
        pose_observer_predict(position_integration_enabled ? (v_fwd * 100.0f) : 0.0f,
                              position_integration_enabled ? (v_left * 100.0f) : 0.0f,
                              current_angle,
                              rt_tick_get());
    } else if (position_integration_enabled) {
        rt_base_t level = rt_hw_interrupt_disable();
        observer_integrate_xy(&current_position.x,
                              &current_position.y,
                              v_fwd * 100.0f,
                              v_left * 100.0f,
                              current_angle,
                              integrate_dt);
        fill_direct_pose_snapshot_locked(&s_direct_pose_snapshot, rt_tick_get());
        rt_hw_interrupt_enable(level);
    }

}

// --- Mecanum Control ---
// --- Internal Helper: Calculate & Apply to Motors ---
// 把 ramp 后 legacy 平移命令 (vx,vy) → 4 轮角速度 (rad/s) → 喂给 speed_set()。
// 正式位置链中 legacy vx/vy 与物理 fwd/left 反号。新 correction 路径建立
// physical=(-vx,-vy)，可选 bias 剪切后按 post-shear 物理方向选同名 correction；
// correction 开关关闭时完整保留历史“转回 legacy 后按 legacy 符号选档”的路径。
//
// 符号链：
//   vx / vy    : ramp 后 legacy 平移命令 (m/s)
//   omega      : 车体自转角速度 (rad/s)，逆时针为正
//   w_fl/...   : 4 轮角速度 (rad/s)，左/右侧轮子方向在麦轮正逆解里天然反向
//   新路径直接把 correction 后的 physical 分量送入轮公式；不改变 omega。
static void apply_mecanum_kinematics(float vx, float vy, float omega)
{
#if BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
    PhysicalBodyPlanarVelocity physical = motion_physical_body_from_legacy(vx, vy);
    const int comp_segment = g_body_comp_segment;
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
    const uint32_t straight_bias_selection = motion_body_straight_bias_apply_control(&physical, comp_segment);
    motion_body_straight_bias_publish_pending(straight_bias_selection);
#endif
    const uint32_t correction_selection = motion_body_correction_apply_control(&physical, comp_segment);
    motion_body_correction_publish_pending(correction_selection);
    vx = physical.fwd;
    vy = physical.left;
#else
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
    PhysicalBodyPlanarVelocity physical = motion_physical_body_from_legacy(vx, vy);
    const uint32_t straight_bias_selection = motion_body_straight_bias_apply_control(&physical, BODY_COMP_SEGMENT_0);
    motion_physical_body_to_legacy(&physical, &vx, &vy);
    motion_body_straight_bias_publish_pending(straight_bias_selection);
#endif
    // 四向偏差补偿 (Control Path: Divide)
    vx = -vx / motion_body_fwd_correction(vx);   // 硬件方向补偿 / 物理参数修正
    vy = -vy / motion_body_left_correction(vy);  // 硬件方向补偿 / 物理参数修正
#endif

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
#if BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
    PhysicalBodyPlanarVelocity physical = motion_physical_body_from_legacy(vx, vy);
    const int comp_segment = g_body_comp_segment;
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
    (void)motion_body_straight_bias_apply_control(&physical, comp_segment);
#endif
    (void)motion_body_correction_apply_control(&physical, comp_segment);
    vx = physical.fwd;
    vy = physical.left;
#else
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
    PhysicalBodyPlanarVelocity physical = motion_physical_body_from_legacy(vx, vy);
    (void)motion_body_straight_bias_apply_control(&physical, BODY_COMP_SEGMENT_0);
    motion_physical_body_to_legacy(&physical, &vx, &vy);
#endif
    vx = -vx / motion_body_fwd_correction(vx);
    vy = -vy / motion_body_left_correction(vy);
#endif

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
// dt       : control period (s), fixed at 2ms.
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

// --- Public API: Direct Wheel Control (Used by WiFi Remote) ---
void mecanum_apply_wheel_speed_rpm(const float w[4])
{
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
    // 当前无活调用者。identity 只是防御性清理，不定义未来异步直接轮目标的完整里程计时序。
    motion_body_straight_bias_publish_pending(BODY_STRAIGHT_SELECTION_IDENTITY);
#endif
#if BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
    motion_body_correction_publish_pending(BODY_STRAIGHT_SELECTION_IDENTITY);
#endif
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
    // Ramping is handled by update_motion_ramp() in the 2ms ISR.
    
    // We call mecanum_update_closed_loop() to ensure that if the ramp is already 
    // at the target (steady state), we don't lag behind.
    // But primarily, the ISR will drive the updates.
    
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED || BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
    // 主线程的即时轮目标与 selection 必须原子提交，避免 PIT 在两者之间抢占。
    rt_base_t level = rt_hw_interrupt_disable();
    mecanum_update_closed_loop();
    rt_hw_interrupt_enable(level);
#else
    mecanum_update_closed_loop();
#endif
}

// --- Periodic Ramp Update (must be called every 2ms) ---
void update_motion_ramp(void)
{
    float target_vx = joystick_vel.vx + manual_vel.vx;
    float target_vy = joystick_vel.vy + manual_vel.vy;
    float target_omega = joystick_vel.omega + manual_vel.omega;
    
    float acc_lin = g_max_acc_linear;
    float acc_ang = g_max_acc_angular;
    
    // Braking Boost (倍率与开关见 motion_model.h BRAKE_ACC_BOOST_*)
#if BRAKE_BOOST_ENABLED
    if (target_vx == 0 && target_vy == 0 && target_omega == 0) {
        acc_lin *= g_brake_acc_boost_linear;
        acc_ang *= g_brake_acc_boost_angular;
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
#if TURN_MIN_ANG_SPEED_ENABLED
    if (mode == MOTION_ANGLE_PID_MODE_TURN) {
        s_turn_min_speed_dir = 0;  /* [angle-min-speed] 新 TURN 开始时清方向锁存, 避免残留方向误推 */
    }
#endif
    g_motion_angle_pid_mode = mode;
}

int motion_angle_pid_get_mode(void)
{
    return g_motion_angle_pid_mode;
}

int motion_angle_turn_runtime_limit_set(int enabled)
{
    const int previous = s_motion_angle_turn_runtime_limit_enabled;
    s_motion_angle_turn_runtime_limit_enabled = enabled ? 1 : 0;
    return previous;
}

#if MOVE_ROTATE_COMBINED_ENABLED
// --- 边移动边旋转 (move-rotate combined) ---
// 挂起状态由 semantic_solver_port.cpp 观察接近链管理：
//   prepare 挂起 → 后续移动段（同一接近链的多段平移）在平移同时 TURN 到目标物理航向；
//   接近链完成/失败后 clear 复位。挂起期跨移动段保留（多段接近链全程旋转），
//   SysAnglePID_Control 据此用独立限幅 MOVE_ROTATE_TURN_MAXO_LIMIT。
//   [move-rotate-hold] 角度接近到位（|err| <= MOVE_ROTATE_HOLD_HANDOVER_THRESHOLD_DEG
//   边移边转 HOLD 接管阈值，距离可能尚未到位）后由航向保持环 HOLD 接管，接管一次性锁存到 clear 复位。
static float g_move_rotate_target_heading_deg = 0.0f;
static uint8_t g_move_rotate_pending = 0u;
static uint8_t g_move_rotate_runtime_limit_active = 0u;
static uint8_t g_move_rotate_in_hold = 0u;
static uint32_t s_move_rotate_log_tick = 0u;
#if MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED
static uint8_t g_move_rotate_start_anchor_pending = 0u;  /* 链首强制锚定标志: prepare 置位, 首个引导 run 消费后清 0, clear 兜底复位 */
#endif
#if MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED
static float s_move_rotate_end_comp_target_row = 0.0f;   /* 本链最终引导目标(1基浮点格, 含观察余量偏移), 引导函数每次有效调用刷新 */
static float s_move_rotate_end_comp_target_col = 0.0f;
static uint8_t s_move_rotate_end_comp_target_valid = 0u; /* prepare 作废/引导调用置位, 链末补偿据此判断本链是否真有引导目标 */
#endif

void motion_move_rotate_prepare(float target_heading_deg)
{
    g_move_rotate_target_heading_deg = motion_heading_snap_cardinal_deg(target_heading_deg);
    g_move_rotate_pending = 1u;
    g_move_rotate_runtime_limit_active = 1u;
    g_move_rotate_in_hold = 0u;  /* 新接近链先由 TURN 重新捕捉, 清掉上一链的 HOLD 接管锁存 */
#if MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED
    g_move_rotate_start_anchor_pending = 1u;  /* 链首 run 强制走段前 ABS 停稳+observer 重锚 */
#endif
#if MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED
    s_move_rotate_end_comp_target_valid = 0u;  /* 新链先作废上一链的最终目标捕获, 未经引导的链不做链末补偿 */
#endif
#if MOVE_ROTATE_START_BEEP_ENABLED
    buzzer_try_send(1);
#endif
    LOG_I("[MOVE-ROTATE] prepare target_phys=%.1f current_phys=%.1f\n",
          (double)g_move_rotate_target_heading_deg, (double)current_angle);
}

void motion_move_rotate_clear(void)
{
    LOG_I("[MOVE-ROTATE] clear pending=%u target_phys=%.1f current_phys=%.1f\n",
          (unsigned int)g_move_rotate_pending,
          (double)g_move_rotate_target_heading_deg,
          (double)current_angle);
#if MOVE_ROTATE_END_BEEP_ENABLED
    if (g_move_rotate_pending) {
        buzzer_try_send(1);
    }
#endif
    g_move_rotate_pending = 0u;
    g_move_rotate_runtime_limit_active = 0u;
    g_move_rotate_in_hold = 0u;
#if MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED
    g_move_rotate_start_anchor_pending = 0u;  /* 链中断时复位链首锚定请求, 防止残留到下一条链 */
#endif
    /* [move-rotate-hold] 复位挂起时把角度环交还给 HOLD：挂起期最后一拍可能是 TURN，
     *   若不恢复，观察转向 turn_to_angle 的 solver_turn_pid_enter/leave 会原样
     *   保存/恢复 TURN，静止观察期一直留在 TURN（死区最小角速度推进 TURN_MIN_ANG_SPEED_RADPS
     *   会让静止车微幅来回旋转）。恢复到 HOLD 后，solver 侧模式恢复链与未开本开关时一致。
     *   HOLD 设定值锁到当前朝向最近整数倍 MOTION_HEADING_CARDINAL_STEP_DEG。 */
    motion_angle_hold_lock_cardinal();
}

int motion_move_rotate_is_pending(void)
{
    return (int)g_move_rotate_pending;
}
#endif

float motion_gyro_z_dps_get(void)
{
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU1_ONLY
    // [gyro-source-symmetry] 与 IMU2_ONLY 分支保持对称: 源未存活时返回 0.0f,
    //   而不是返回校准/上次残留值, 避免 IMU1 失败时读到 stale 角速度.
    return g_imu1_alive ? gyro_z_dps : 0.0f;
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY
    return g_imu2_alive ? gyro_z_dps_b : 0.0f;
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
    /* HOLD 阻尼必须与积分同一份融合 ω，禁止再裸平均。未发布或双源都死返回 0。 */
    if ((g_imu1_alive || g_imu2_alive) && g_gyro_z_published_valid) {
        return g_gyro_z_published_dps;
    }
    return 0.0f;
#else
    /* CROSSCHECK_ACTIVE=0：历史三路 alive 分支，与 pit_handler 裸平均一致。 */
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
#endif
#else
    return 0.0f;
#endif
}

#if MOTION_HEADING_FRAME_FIX_ENABLED
int motion_heading_source_ready(void)
{
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU1_ONLY
    return g_imu1_alive ? 1 : 0;
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY
    return g_imu2_alive ? 1 : 0;
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
    return (g_imu1_alive || g_imu2_alive) ? 1 : 0;
#else
    return 0;
#endif
}
#endif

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

float motion_heading_snap_cardinal_deg(float heading_deg)
{
    float wrapped;
    float snapped;
    const float step = MOTION_HEADING_CARDINAL_STEP_DEG;
    const float half_step = MOTION_HEADING_CARDINAL_STEP_DEG * 0.5f;

    if (isnan(heading_deg) || isinf(heading_deg)) {
        return 0.0f;
    }
    wrapped = fmodf(heading_deg, 360.0f);
    if (wrapped <= -180.0f) {
        wrapped += 360.0f;
    } else if (wrapped > 180.0f) {
        wrapped -= 360.0f;
    }
    if (wrapped >= 0.0f) {
        snapped = (float)((int)((wrapped + half_step) / step)) * step;
    } else {
        snapped = (float)((int)((wrapped - half_step) / step)) * step;
    }
    if (snapped <= -180.0f) {
        snapped += 360.0f;
    } else if (snapped > 180.0f) {
        snapped -= 360.0f;
    }
    return snapped;
}

void motion_angle_hold_lock_heading(float heading_deg)
{
    rt_base_t level = rt_hw_interrupt_disable();
    AngleSetpoint = motion_heading_snap_cardinal_deg(heading_deg);
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
    SysAnglePID_flag = 1;
    rt_hw_interrupt_enable(level);
}

void motion_angle_hold_lock_cardinal(void)
{
    motion_angle_hold_lock_heading(current_angle);
}

void motion_heading_prepare_for_solver(void)
{
    imu_heading_default_set_deg(current_angle);
    if (!current_angle_start_flag) {
        current_angle_start_flag = 1;
    }
    motion_angle_hold_lock_cardinal();
}

static float motion_angle_shortest_error_deg(float target_angle, float current_angle)
{
    return motion_angle_normalize_deg(target_angle - current_angle);
}

float motion_static_hold_error_abs_deg(void)
{
    const int command_is_zero =
        joystick_vel.vx == 0.0f && joystick_vel.vy == 0.0f && joystick_vel.omega == 0.0f &&
        manual_vel.vx == 0.0f && manual_vel.vy == 0.0f && manual_vel.omega == 0.0f;
    const int ramp_is_zero =
        last_body_vx == 0.0f && last_body_vy == 0.0f && last_body_omega == 0.0f;

    if (!SysAnglePID_flag ||
        g_motion_angle_pid_mode != MOTION_ANGLE_PID_MODE_HOLD ||
        !command_is_zero || !ramp_is_zero ||
        isnan(AngleSetpoint) || isinf(AngleSetpoint) ||
        isnan(current_angle) || isinf(current_angle)) {
        return -1.0f;
    }

    return fabsf(motion_angle_shortest_error_deg(AngleSetpoint, current_angle));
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

#if MOTION_HEADING_FRAME_FIX_ENABLED
static PID_Positional_t s_motion_angle_hold_pid;
static PID_Positional_t s_motion_angle_turn_pid;
static int s_motion_angle_pid_initialized = 0;

static void motion_angle_pid_ensure_initialized(void)
{
    if (s_motion_angle_pid_initialized) {
        return;
    }
    PID_Positional_Init(&s_motion_angle_hold_pid,
                        SysAngleHoldPID_kp,
                        SysAngleHoldPID_ki,
                        SysAngleHoldPID_kd,
                        SysAngleHoldPID_MaxI,
                        SysAngleHoldPID_MaxO);
    PID_Positional_Init(&s_motion_angle_turn_pid,
                        SysAngleTurnPID_kp,
                        SysAngleTurnPID_ki,
                        SysAngleTurnPID_kd,
                        SysAngleTurnPID_MaxI,
                        SysAngleTurnPID_MaxO);
    s_motion_angle_pid_initialized = 1;
}

#if OMNI_DIRECTION_EXPERIMENT_ENABLED
int motion_angle_hold_capture_and_reset(float raw_heading_deg)
{
    rt_base_t level;

    if (isnan(raw_heading_deg) || isinf(raw_heading_deg)) {
        return 0;
    }

    level = rt_hw_interrupt_disable();
    if (!motion_heading_source_ready() || !current_angle_start_flag) {
        rt_hw_interrupt_enable(level);
        return 0;
    }
    motion_angle_pid_ensure_initialized();
    PID_Positional_Init(&s_motion_angle_hold_pid,
                        SysAngleHoldPID_kp,
                        SysAngleHoldPID_ki,
                        SysAngleHoldPID_kd,
                        SysAngleHoldPID_MaxI,
                        SysAngleHoldPID_MaxO);
    AngleSetpoint = motion_heading_snap_cardinal_deg(raw_heading_deg);
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
    SysAnglePID_out = 0.0f;
    SysAnglePID_flag = 1;
    rt_hw_interrupt_enable(level);
    return 1;
}

void motion_angle_hold_release_for_manual_rotation(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    SysAnglePID_flag = 0;
    SysAnglePID_out = 0.0f;
    rt_hw_interrupt_enable(level);
}
#endif
#endif

void SysAnglePID_Control(float target_angle, float current_angle, float dt)
{
    // NaN/INF 守卫：扩到 target_angle。原版只挡了 current_angle，
    // 若 solver 或视觉引导段把 NaN/INF 灌进 AngleSetpoint，下面的 while
    // 不会修 NaN（比较恒为 false），但会污染 angle_pid.Integral 累成 NaN。
    if (isnan(target_angle) || isinf(target_angle) ||
        isnan(current_angle) || isinf(current_angle)) {
        return;
    }

#if MOTION_HEADING_FRAME_FIX_ENABLED
    PID_Positional_t *pid;

    motion_angle_pid_ensure_initialized();
#else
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
#endif

    // Error calculation with wrap-around. TURN and HOLD both consume absolute
    // headings modulo 360; multi-turn commands are not represented here.
    float error = motion_angle_shortest_error_deg(target_angle, current_angle);

    if (g_motion_angle_pid_mode == MOTION_ANGLE_PID_MODE_TURN) {
        int use_fine = fabsf(error) < ANGLE_PID_TURN_FINE_THRESHOLD_DEG;
        float max_out = use_fine ? SysAngleTurnFinePID_MaxO : SysAngleTurnPID_MaxO;
#if MOTION_HEADING_FRAME_FIX_ENABLED
        pid = &s_motion_angle_turn_pid;
#else
        pid = &turn_pid;
#endif
        pid->Kp = use_fine ? SysAngleTurnFinePID_kp : SysAngleTurnPID_kp;
        pid->Ki = use_fine ? SysAngleTurnFinePID_ki : SysAngleTurnPID_ki;
        pid->Kd = use_fine ? SysAngleTurnFinePID_kd : SysAngleTurnPID_kd;
#if MOVE_ROTATE_COMBINED_ENABLED
        // [move-rotate 2026-08-12] 边移动边旋转挂起期: 角度环用独立限幅
        //   MOVE_ROTATE_TURN_MAXO_LIMIT (区别于 solver TURN 的
        //   ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT 银行门控), 平移期旋转速度受控,
        //   避免过速旋转在接近末段偏离观察位或在到位前无法收敛。
        if (g_move_rotate_runtime_limit_active &&
            max_out > MOVE_ROTATE_TURN_MAXO_LIMIT) {
            max_out = MOVE_ROTATE_TURN_MAXO_LIMIT;
        } else
#endif
        if (s_motion_angle_turn_runtime_limit_enabled &&
            max_out > ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT) {
            max_out = ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT;
        }
        pid->MaxOut = max_out;
        pid->MaxIntegral = use_fine ? SysAngleTurnFinePID_MaxI : SysAngleTurnPID_MaxI;
        pid->DeadZone = SysAngleTurnPID_InputDeadZoneThr;
        // TURN: large error uses the normal TURN parameters; inside 20 deg uses the fine TURN segment.
        PID_Calculate_Positional(pid, error, 0);
#if TURN_MIN_ANG_SPEED_ENABLED
        // [angle-min-speed 2026-08-10] 死区内 (|error| < DeadZone) 最小角速度推进：
        //   PID 死区把 Error 清零导致 Out=0 → 车停; 若尚未判到位 (solver 循环 |err| 仍 > 到位阈值)
        //   会卡死到超时。死区内改输出 sign(锁存方向)*TURN_MIN_ANG_SPEED_RADPS 恒定角速度，
        //   把车推到位阈值内；方向锁存避免死区内噪声翻转来回抖；|error| 被推出死区则清锁存恢复 PID。
        if (pid->DeadZone > 0.0f && fabsf(error) < pid->DeadZone) {
            if (s_turn_min_speed_dir == 0 && error != 0.0f) {
                s_turn_min_speed_dir = (error > 0.0f) ? 1 : -1;
            }
            if (s_turn_min_speed_dir != 0) {
                pid->Out = (float)s_turn_min_speed_dir * TURN_MIN_ANG_SPEED_RADPS;
            }
        } else {
            s_turn_min_speed_dir = 0;
        }
#endif
    } else {
#if MOTION_HEADING_FRAME_FIX_ENABLED
        pid = &s_motion_angle_hold_pid;
#else
        pid = &hold_pid;
#endif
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
// 唯一写入口：写 manual_vel 三件套 + 可选延时。所有手动函数都收敛到这里。
static void move_set_manual(float vx, float vy, float omega, uint32_t duration_ms)
{
    manual_vel.vx = vx;
    manual_vel.vy = vy;
    manual_vel.omega = omega;
    // update_motion_state(); // Redundant, handled by ISR
    if(duration_ms) rt_thread_mdelay(duration_ms);
}

void move_forward_backward(float speed, uint32_t duration_ms)//speed为正时前进，为负时后退
{
    move_set_manual(speed, 0.0f, 0.0f, duration_ms);
}

void move_sideways(float speed, uint32_t duration_ms)//speed为正时向左，为负时向右
{
    move_set_manual(0.0f, speed, 0.0f, duration_ms);
}

void spin(float angular_speed, uint32_t duration_ms)//speed为正时逆时针转，为负时顺时针转
{
    move_set_manual(0.0f, 0.0f, angular_speed, duration_ms);
}

void move_arc(float linear_speed, float radius, uint32_t duration_ms)
{
    if(radius == 0.0f) {
        move_set_manual(0.0f, 0.0f, 0.0f, duration_ms);
        return;
    }
    move_set_manual(linear_speed, 0.0f, linear_speed / radius, duration_ms);
}

void move_manual_omnidirectional(float angle_deg, float speed, float omega, uint32_t duration_ms)
{
    float rad = angle_deg * DEGREE_TO_RAD;
    move_set_manual(speed * my_cos(rad), speed * my_sin(rad), omega, duration_ms);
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



// 全局平移向量 → 车体轴分量的数学变换。
// 权威坐标: Global +X 向右、+Y 向下；theta=0 时物理 FWD→+Y、LEFT→+X。
//   fwd = global_x * sin(theta) + global_y * cos(theta)
//   left = global_x * cos(theta) - global_y * sin(theta)
// 本 helper 只做坐标变换，不定义输入向量是 physical 还是 legacy；正式位置环调用点
// 输入的是历史负号控制量，因此其输出仍是 legacy，物理语义在麦轮 choke point 恢复。

#if MOTION_HEADING_FRAME_FIX_ENABLED
static int global_to_robot_vel(float v_x_g, float v_y_g, float current_ang,
                               float* out_v_fwd, float* out_v_left) {
    return motion_global_to_body_planar(v_x_g, v_y_g, current_ang,
                                        out_v_fwd, out_v_left);
}
#else
static void global_to_robot_vel(float v_x_g, float v_y_g, float current_ang, float* out_v_fwd, float* out_v_left) {
    float alpha_rad = current_ang * DEGREE_TO_RAD;
    float cos_a = my_cos(alpha_rad);
    float sin_a = my_sin(alpha_rad);
    
    *out_v_fwd = v_x_g * sin_a + v_y_g * cos_a;
    *out_v_left = v_x_g * cos_a - v_y_g * sin_a;
}
#endif

#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
static uint8_t visual_guide_live_mismatch_poll(const ObserverPose *pose);
#endif

// 共享连续坐标闭环内核；是否要求合法网格由调用方决定。
static MoveResult move_to_position_internal(float target_x, float target_y,
                                            int target_row, int target_col,
                                            uint8_t require_valid_grid_target,
                                            const char *api_name) {
    const ObserverPose *pose = motion_pose_get();
    float initial_dist_sq_cm = 0.0f;
    int requested_profile_bucket = MOTION_BUCKET_NORMAL;
    int segment_profile_bucket = MOTION_BUCKET_NORMAL;
    int segment_profile_direction = MOTION_DIR_FORWARD_BACK;
    const MotionProfileConfig *segment_profile_cfg = RT_NULL;
    MotionSCurvePlan segment_s_curve = {0};
    float segment_s_curve_start_lead_m = 0.0f;
#if MOTION_PROFILE_TRACE_ENABLED && RTT_LOG_ENABLED
    uint8_t motion_profile_trace_started = 0u;
    uint8_t motion_profile_trace_tail_logged = 0u;
    int motion_profile_trace_control_bucket = MOTION_BUCKET_NORMAL;
    int motion_profile_trace_kd_x1000 = 0;
#endif

    // g_motion_profile_bucket 是调用方请求 (仅服务 KD/deadband/涵道风扇/视觉复位兼容路径);
    // 速度 cell 改按距离段 g_body_comp_segment 锁存, 方向 cell 由 g_speed_pid_direction 派生。
    // 阈值区 terminal bucket 在阶段一只保留给 KD/deadband/视觉复位兼容路径。
    MoveResult result = MOVE_RESULT_ABORTED;
    MotionProfileState profile_state = {0};
    float last_err_x = 0.0f;
    float last_err_y = 0.0f;
    uint32_t start_tick = rt_tick_get();
    uint32_t last_tick = start_tick;
    int first_run = 1;

    // 即使关闭退出宏，也保留这些统计变量，方便后续重新打开。
    float last_pos_x = 0.0f;
    float last_pos_y = 0.0f;
    uint32_t last_move_tick = start_tick;
    uint32_t last_cmd_log_tick = 0;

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
#if MOTION_HEADING_FRAME_FIX_ENABLED
    if (isnan(pose->x_cm) || isinf(pose->x_cm) ||
        isnan(pose->y_cm) || isinf(pose->y_cm) ||
        isnan(pose->theta_deg) || isinf(pose->theta_deg)) {
        LOG_I("ERROR: %s invalid pose heading\n", api_name);
        result = MOVE_RESULT_INVALID_TARGET;
        goto exit_move_to_position;
    }
#endif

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
    profile_state.start_x_cm = pose->x_cm;
    profile_state.start_y_cm = pose->y_cm;
#if MOVE_ROTATE_COMBINED_ENABLED
    if (!g_move_rotate_pending) {
        motion_angle_hold_lock_cardinal();
    }
#else
    motion_angle_hold_lock_cardinal();
#endif
#if MOVE_ARRIVE_OVERSHOOT_ENABLED
    // [overshoot 2026-08-10] 闭环目标点沿起点→目标方向偏移 POS_OVERSHOOT_CM：
    //   S 曲线规划终点 = 原目标+POS_OVERSHOOT_CM → 车必然穿越原目标后才判到位
    //   (REACHED 死区相对偏移目标判定)，最终停在过冲侧 目标+POS_OVERSHOOT_CM±POS_TOLERANCE
    //   (当前两宏同值 → [目标, 目标+2×POS_OVERSHOOT_CM])。
    //   起点即目标 (d_len≈0) 时不偏移，走下方 total_dist<=0 的 REACHED 分支。
    //   segment_profile_bucket/方向/s_curve 全基于偏移后目标，仅多走 POS_OVERSHOOT_CM，无其他影响。
    {
        const float d_x = target_x - pose->x_cm;
        const float d_y = target_y - pose->y_cm;
        const float d_len = sqrtf(d_x * d_x + d_y * d_y);
        if (d_len > 0.001f) {
            const float ov = POS_OVERSHOOT_CM;
            target_x += (d_x / d_len) * ov;
            target_y += (d_y / d_len) * ov;
        }
    }
#endif
    initial_dist_sq_cm = (target_x - pose->x_cm) * (target_x - pose->x_cm) +
                         (target_y - pose->y_cm) * (target_y - pose->y_cm);
    profile_state.total_dist_cm = sqrtf(initial_dist_sq_cm);
    profile_state.remain_dist_cm = profile_state.total_dist_cm;
    // [profile-dist-segment] 速度 profile 按单段总距离分档, 与 body bias/correction、
    //   速度 PID 同一种 SEG0/1/2 分段; 段初锁存 g_body_comp_segment, 速度 cell 全程不变。
    g_body_comp_segment = body_comp_segment_for_dist_cm(profile_state.total_dist_cm);
    requested_profile_bucket = motion_profile_bucket_sanitize(g_motion_profile_bucket);
    // bucket (NORMAL/LONG/SHORT) 仅保留给 KD/deadband/涵道风扇/视觉复位兼容路径,
    //   不再参与速度 profile 的 cell 选择。
    segment_profile_bucket = motion_profile_segment_bucket(requested_profile_bucket,
                                                           initial_dist_sq_cm);
    segment_profile_direction = motion_profile_direction_from_speed_pid();
    segment_profile_cfg = pick_profile_cfg_grid(g_body_comp_segment,
                                                segment_profile_direction);
    profile_state.profile_speed_limit = 0.0f;
    profile_state.valid = 1u;
    if (profile_state.total_dist_cm <= 0.0f) {
        result = MOVE_RESULT_REACHED;
        goto exit_move_to_position;
    }
    if (!motion_s_curve_plan_init(&segment_s_curve,
                                  segment_profile_cfg->v_max,
                                  segment_profile_cfg->a_acc,
                                  segment_profile_cfg->a_dec,
                                  segment_profile_cfg->j_acc,
                                  segment_profile_cfg->j_dec,
                                  segment_profile_cfg->min_profile_distance,
                                  profile_state.total_dist_cm / 100.0f)) {
        LOG_I("ERROR: %s invalid S-curve profile\n", api_name);
        result = MOVE_RESULT_ABORTED;
        goto exit_move_to_position;
    }
    segment_s_curve_start_lead_m = motion_s_curve_accel_distance_for_speed(
        &segment_s_curve,
        segment_profile_cfg->a_acc * MOVE_OUTER_LOOP_DT_S);
#if MOTION_PROFILE_TRACE_ENABLED && RTT_LOG_ENABLED
    motion_profile_trace_started = 1u;
    motion_profile_trace_control_bucket = segment_profile_bucket;
    motion_profile_trace_kd_x1000 =
        motion_profile_trace_kd_x1000_for_dist(segment_profile_bucket, profile_state.total_dist_cm);
    LOG_I("[MPROF] start api=%s requested_bucket=%d segment_bucket=%d speed_segment=%d control_bucket=%d direction=%d total_x100=%d remain_x100=%d limit_x100=%d kd_x1000=%d result=%d\n",
          api_name ? api_name : "?", requested_profile_bucket, segment_profile_bucket,
          g_body_comp_segment, motion_profile_trace_control_bucket, segment_profile_direction,
          (int)(profile_state.total_dist_cm * 100.0f), (int)(profile_state.remain_dist_cm * 100.0f),
          0, motion_profile_trace_kd_x1000, -1);
#endif
#if PWA_ENABLED
    g_pwa_move_delta_x_cm = 0.0f;
    g_pwa_move_delta_y_cm = 0.0f;
    g_pwa_move_target_dist_cm = profile_state.total_dist_cm;
    g_pwa_move_speed_target_pulse = 0.0f;
#endif

    while (1) {
        uint32_t current_tick = rt_tick_get();
        pose = motion_pose_get();

        if (s_motion_cancel_requested != 0u) {
            s_motion_cancel_requested = 0u;
            LOG_I("INFO: %s canceled by external request\n", api_name);
            result = MOVE_RESULT_CANCELED;
            break;
        }

#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
        if (visual_guide_live_mismatch_poll(pose)) {
            result = MOVE_RESULT_VISUAL_ODOM_ABS_MISMATCH;
            break;
        }
#endif

        if (!pose || !pose->valid
#if MOTION_HEADING_FRAME_FIX_ENABLED
            || isnan(pose->x_cm) || isinf(pose->x_cm)
            || isnan(pose->y_cm) || isinf(pose->y_cm)
            || isnan(pose->theta_deg) || isinf(pose->theta_deg)
#endif
            ) {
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
            float traveled_cm = sqrtf((pose->x_cm - profile_state.start_x_cm) * (pose->x_cm - profile_state.start_x_cm) +
                                      (pose->y_cm - profile_state.start_y_cm) * (pose->y_cm - profile_state.start_y_cm));

            // 阶段一仅为位置控制和视觉复位兼容保留末端 terminal bucket：
            // 当前剩余距离进入 SHORT_BUCKET_EUCLID_MAX_GRID_SQ 对应阈值后，KD/deadband 仍切 SHORT。
            // 速度始终读取段入口锁存的 segment_profile_cfg，并继续用实际 traveled/remain 重算限速。
            // 不重写调用方请求 g_motion_profile_bucket；g_last_effective_bucket 暂存 terminal 结果。
            // PWA updates to the latched RAM cell are visible on the next 10ms outer tick.
            const float vis_guide_threshold_sq = (float)SHORT_BUCKET_EUCLID_MAX_GRID_SQ *
                                                 GRID_X_UNIT * GRID_X_UNIT;
            const int terminal_bucket = (dist_sq <= vis_guide_threshold_sq)
                                             ? MOTION_BUCKET_SHORT
                                             : segment_profile_bucket;
            // 回写全局, 主函数 (move_to_grid_visual_guided_float) 在段 REACHED 时读 (P0-fix-3 odom 复位)
            g_last_effective_bucket = terminal_bucket;
            // 2026-07-01 [step3] 2 向 direction 改派生自 4 向 g_speed_pid_direction (删并行全局链)

            profile_state.remain_dist_cm = dist;
#if PWA_ENABLED
            g_pwa_move_delta_x_cm = pose->x_cm - profile_state.start_x_cm;
            g_pwa_move_delta_y_cm = pose->y_cm - profile_state.start_y_cm;
#endif
            profile_state.profile_speed_limit =
                motion_s_curve_speed_limit(
                    &segment_s_curve,
                    traveled_cm / 100.0f + segment_s_curve_start_lead_m,
                    dist / 100.0f);
#if MOTION_PROFILE_TRACE_ENABLED && RTT_LOG_ENABLED
            motion_profile_trace_control_bucket = terminal_bucket;
            motion_profile_trace_kd_x1000 =
                motion_profile_trace_kd_x1000_for_dist(terminal_bucket, dist);
            if (!motion_profile_trace_tail_logged && dist_sq <= vis_guide_threshold_sq) {
                motion_profile_trace_tail_logged = 1u;
                LOG_I("[MPROF] tail api=%s requested_bucket=%d segment_bucket=%d speed_segment=%d control_bucket=%d direction=%d total_x100=%d remain_x100=%d limit_x100=%d kd_x1000=%d result=%d\n",
                      api_name ? api_name : "?", requested_profile_bucket, segment_profile_bucket,
                      g_body_comp_segment, terminal_bucket, segment_profile_direction,
                      (int)(profile_state.total_dist_cm * 100.0f), (int)(dist * 100.0f),
                      (int)(profile_state.profile_speed_limit * 100.0f), motion_profile_trace_kd_x1000, -1);
            }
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
                const float stop_dist_cm = (terminal_bucket == MOTION_BUCKET_SHORT)
                                          ? g_pos_deadband_cm_short
                                          : (terminal_bucket == MOTION_BUCKET_LONG ? g_pos_deadband_cm_long : g_pos_deadband_cm_normal);
                if (fabsf(err_x) < stop_dist_cm && fabsf(err_y) < stop_dist_cm) {
#if MOVE_ARRIVE_BEEP_ENABLED
                    buzzer_try_send(1);   /* 调试: 每段移动到位, 响一声 */
#endif
                    result = MOVE_RESULT_REACHED;
                    break;
                }
            }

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
#if PWA_ENABLED
                {
                    float plan_vx_g = 0.0f;
                    float plan_vy_g = 0.0f;
                    float plan_v_fwd = 0.0f;
                    float plan_v_left = 0.0f;
                    if (profile_state.total_dist_cm > 0.1f &&
                        profile_state.profile_speed_limit > 0.0f) {
                        plan_vx_g = -((target_x - profile_state.start_x_cm) /
                                      profile_state.total_dist_cm) *
                                    profile_state.profile_speed_limit;
                        plan_vy_g = -((target_y - profile_state.start_y_cm) /
                                      profile_state.total_dist_cm) *
                                    profile_state.profile_speed_limit;
#if MOTION_HEADING_FRAME_FIX_ENABLED
                        (void)global_to_robot_vel(plan_vx_g, plan_vy_g, pose->theta_deg,
                                                  &plan_v_fwd, &plan_v_left);
#else
                        global_to_robot_vel(plan_vx_g, plan_vy_g, pose->theta_deg,
                                            &plan_v_fwd, &plan_v_left);
#endif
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

                    // [P0-fix-1 2026-06-02 第五版] 分段 KP/KD 软切换 + 死区(=POS_TOLERANCE)
                    //   三种桶 NORMAL/LONG/SHORT 各对应一个 deadband 宏, 当前值都 = POS_TOLERANCE (❗EXCEPTION❗ 2026-08-10,
                    //   原 0.707; 缩小配合 POS_OVERSHOOT_CM 偏移保证穿越原目标, 见 motion_parameter_defaults.h).
                    //   死区 < POS_TOLERANCE 时双轴都进死区 → v_x_g=v_y_g=0, 车物理停稳.
                    //   死区 >= POS_TOLERANCE 走分段 KP/KD 软切换(连续衰减), 车缓慢滑入 tolerance 触发 REACHED.
                    //   短段桶额外: KD 用 g_pos_kd_short (初值等于 POS_KD_SHORT) 抑制 angle 抖反馈.
                    {
                        float deadband_cm;
                        if (terminal_bucket == MOTION_BUCKET_SHORT) {
                            deadband_cm = g_pos_deadband_cm_short;
                        } else if (terminal_bucket == MOTION_BUCKET_LONG) {
                            deadband_cm = g_pos_deadband_cm_long;
                        } else {
                            deadband_cm = g_pos_deadband_cm_normal;
                        }
                        // 分段 KP/KD: 距离目标越近越软
                        float kp_use = g_pos_kp;
                        float kd_use = (terminal_bucket == MOTION_BUCKET_SHORT)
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
                                v_profile_x = direction_x * profile_state.profile_speed_limit *
                                              g_pos_profile_ff_gain;
                                v_profile_y = direction_y * profile_state.profile_speed_limit *
                                              g_pos_profile_ff_gain;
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
                                const float kd_x_eff = (terminal_bucket == MOTION_BUCKET_SHORT)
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
                    if (v_mag > profile_state.profile_speed_limit &&
                        profile_state.profile_speed_limit > 0.0f) {
                        v_x_g = (v_x_g / v_mag) * profile_state.profile_speed_limit;
                        v_y_g = (v_y_g / v_mag) * profile_state.profile_speed_limit;
                        v_mag = profile_state.profile_speed_limit;
                    }
#endif

#if POS_MIN_PUSH_ENABLED
                    // [pos-min-push 2026-08-10] 位置环最小推进：死区外合成速度太小时，
                    //   沿当前方向把速度提升到 POS_MIN_PUSH_CMPS，保证末端蠕动进死区判到位，
                    //   避免"err 小 → v 小 → 轮子推不动 → 迟迟不到位"。
                    //   进死区后 v 已清 0 (both_in_db) → v_push==0 不触发；
                    //   REACHED 仍由死区判定 → 不破坏到位精度。
                    {
                        const float v_push = sqrtf(v_x_g * v_x_g + v_y_g * v_y_g);
                        if (v_push > 0.0f && v_push < POS_MIN_PUSH_CMPS) {
                            const float push_scale = POS_MIN_PUSH_CMPS / v_push;
                            v_x_g *= push_scale;
                            v_y_g *= push_scale;
                        }
                    }
#endif

#if MOTION_HEADING_FRAME_FIX_ENABLED
                    if (!global_to_robot_vel(v_x_g, v_y_g, pose->theta_deg,
                                             &r_v_fwd, &r_v_left)) {
                        result = MOVE_RESULT_ABORTED;
                        goto exit_move_to_position;
                    }
#else
                    global_to_robot_vel(v_x_g, v_y_g, pose->theta_deg, &r_v_fwd, &r_v_left);
#endif

                    joystick_vel.vx = r_v_fwd;
                    joystick_vel.vy = r_v_left;
#if MOVE_ROTATE_COMBINED_ENABLED
                    // [move-rotate 2026-08-12] 边移动边旋转挂起期: 平移命令不变,
                    //   角度环并行 TURN 到挂起航向。mecanum 平移/旋转解耦, 直线轨迹
                    //   不变, 只改变行进中航向; 旋转速度由 SysAnglePID_Control 内的
                    //   独立限幅 MOVE_ROTATE_TURN_MAXO_LIMIT 控制。
                    if (g_move_rotate_pending) {
                        AngleSetpoint = g_move_rotate_target_heading_deg;
                        // [move-rotate-hold 2026-08-13] 角度接近到位 (|err| <=
                        //   MOVE_ROTATE_HOLD_HANDOVER_THRESHOLD_DEG 边移边转 HOLD 接管
                        //   阈值, 可宽于独立旋转到位阈值 TURN_ARRIVAL_THRESHOLD_DEG
                        //   (剩余误差交 HOLD 满幅修正), 距离可能尚未到位) 后
                        //   立即由航向保持环 HOLD 接管角度环: TURN 死区最小角速度推进
                        //   (TURN_MIN_ANG_SPEED_RADPS) 不再于剩余平移期反复扫过目标,
                        //   剩余平移由 HOLD 保持正对目标航向; 接管一次性锁存到 clear
                        //   复位 (prepare 新链同样复位), 后续 execute_observation_turn
                        //   仅剩微小余量校准。
                        const float move_rotate_err_deg = motion_angle_shortest_error_deg(
                            AngleSetpoint, pose->theta_deg);
                        if (!g_move_rotate_in_hold &&
                            fabsf(move_rotate_err_deg) <= MOVE_ROTATE_HOLD_HANDOVER_THRESHOLD_DEG) {
                            g_move_rotate_in_hold = 1u;
                            LOG_I("[MOVE-ROTATE] handover->HOLD err=%.2f target=%.1f angle=%.1f\n",
                                  (double)move_rotate_err_deg,
                                  (double)AngleSetpoint, (double)pose->theta_deg);
                        }
                        motion_angle_pid_set_mode(g_move_rotate_in_hold
                                                  ? MOTION_ANGLE_PID_MODE_HOLD
                                                  : MOTION_ANGLE_PID_MODE_TURN);
                        if (s_move_rotate_log_tick == 0u ||
                            (current_tick - s_move_rotate_log_tick) >= 200u) {
                            s_move_rotate_log_tick = current_tick;
                            LOG_I("[MOVE-ROTATE] active target=%.1f angle=%.1f err=%.1f out=%.2f mode=%d hold=%d flag=%d\n",
                                  (double)AngleSetpoint, (double)pose->theta_deg,
                                  (double)move_rotate_err_deg,
                                  (double)SysAnglePID_out,
                                  (int)g_motion_angle_pid_mode,
                                  (int)g_move_rotate_in_hold,
                                  (int)SysAnglePID_flag);
                        }
                    } else {
                        motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
                    }
#else
                    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
#endif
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
#if MOTION_PROFILE_TRACE_ENABLED && RTT_LOG_ENABLED
    if (motion_profile_trace_started) {
        LOG_I("[MPROF] end api=%s requested_bucket=%d segment_bucket=%d speed_segment=%d control_bucket=%d direction=%d total_x100=%d remain_x100=%d limit_x100=%d kd_x1000=%d result=%d\n",
              api_name ? api_name : "?", requested_profile_bucket, segment_profile_bucket,
              g_body_comp_segment, motion_profile_trace_control_bucket, segment_profile_direction,
              (int)(profile_state.total_dist_cm * 100.0f), (int)(profile_state.remain_dist_cm * 100.0f),
              (int)(profile_state.profile_speed_limit * 100.0f), motion_profile_trace_kd_x1000, (int)result);
    }
#endif
    update_motion_state();
    s_last_move_result = result;
    return result;
}

MoveResult move_to_position(float target_x, float target_y) {
    int target_row = (int)((target_y + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1;
    int target_col = (int)((target_x + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1;
    return move_to_position_internal(target_x, target_y,
                                     target_row, target_col,
                                     1u,
                                     "move_to_position");
}

MoveResult move_to_position_continuous(float target_x, float target_y) {
    return move_to_position_internal(target_x, target_y,
                                     -1, -1,
                                     0u,
                                     "move_to_position_continuous");
}

#if OMNI_DIRECTION_EXPERIMENT_ENABLED && MOTION_HEADING_FRAME_FIX_ENABLED
int motion_body_offset_prepare(float body_fwd_cm, float body_left_cm,
                               MotionBodyOffsetTrace *trace)
{
    const ObserverPose *pose;
    float delta_x_cm = 0.0f;
    float delta_y_cm = 0.0f;
    rt_base_t level;

    if (trace == RT_NULL) {
        return 0;
    }
    memset(trace, 0, sizeof(*trace));
    if (isnan(body_fwd_cm) || isinf(body_fwd_cm) ||
        isnan(body_left_cm) || isinf(body_left_cm)) {
        return 0;
    }

    pose = motion_pose_get();
    if (pose == RT_NULL) {
        return 0;
    }

    level = rt_hw_interrupt_disable();
    if (!pose->valid ||
        isnan(pose->x_cm) || isinf(pose->x_cm) ||
        isnan(pose->y_cm) || isinf(pose->y_cm) ||
        isnan(pose->theta_deg) || isinf(pose->theta_deg) ||
        isnan(current_angle) || isinf(current_angle)) {
        rt_hw_interrupt_enable(level);
        return 0;
    }
    trace->start_x_cm = pose->x_cm;
    trace->start_y_cm = pose->y_cm;
    trace->raw_heading_deg = current_angle;
    rt_hw_interrupt_enable(level);

    trace->frame_heading_deg = motion_heading_wrap_frame_deg(trace->raw_heading_deg);
    if (isnan(trace->frame_heading_deg) || isinf(trace->frame_heading_deg)) {
        memset(trace, 0, sizeof(*trace));
        return 0;
    }
    if (!motion_body_to_global_planar(body_fwd_cm, body_left_cm,
                                      trace->raw_heading_deg,
                                      &delta_x_cm, &delta_y_cm)) {
        memset(trace, 0, sizeof(*trace));
        return 0;
    }

    trace->target_x_cm = trace->start_x_cm + delta_x_cm;
    trace->target_y_cm = trace->start_y_cm + delta_y_cm;
    if (isnan(trace->target_x_cm) || isinf(trace->target_x_cm) ||
        isnan(trace->target_y_cm) || isinf(trace->target_y_cm)) {
        memset(trace, 0, sizeof(*trace));
        return 0;
    }
    return 1;
}

MoveResult move_by_body_offset_continuous(const MotionBodyOffsetTrace *trace)
{
    if (trace == RT_NULL ||
        isnan(trace->target_x_cm) || isinf(trace->target_x_cm) ||
        isnan(trace->target_y_cm) || isinf(trace->target_y_cm)) {
        return MOVE_RESULT_INVALID_TARGET;
    }
    return move_to_position_continuous(trace->target_x_cm, trace->target_y_cm);
}
#endif

MoveResult move_to_grid(int row, int col) {
    float target_x = (float)(col + 1) * GRID_X_UNIT;
    float target_y = (float)(row + 1) * GRID_Y_UNIT;
    if (row < 0 || col < 0) {
        s_last_move_result = MOVE_RESULT_INVALID_TARGET;
        return MOVE_RESULT_INVALID_TARGET;
    }
    return move_to_position(target_x, target_y);
}

#if ODOM_ONLY_MOTION_ENABLED || VIS_GUIDE_TEMP_FAIL_OPEN_MODE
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
                                     0u,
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
                                         0u,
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

#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
static MoveResult visual_guide_finish_degraded_pass(const char *reason,
                                                    int current_segment_index)
{
    rt_base_t level = rt_hw_interrupt_disable();
    visual_guide_no_new_abs_relax_reset_streak_locked();
    visual_guide_action_reset_locked();
    s_visual_guide_segment_status.can_continue = 0u;
    s_visual_guide_segment_status.completed_segments = (uint8_t)current_segment_index;
    s_visual_guide_segment_status.review_state = VISUAL_GUIDE_REVIEW_DEGRADED_PASS;
    rt_hw_interrupt_enable(level);

    s_last_move_result = MOVE_RESULT_VISUAL_DEGRADED_PASS;
    LOG_I("[VIS_GUIDE] seg%d degraded pass reason=%s\n",
               current_segment_index, reason ? reason : "unknown");
    return MOVE_RESULT_VISUAL_DEGRADED_PASS;
}

static MoveResult visual_guide_fail_open_to_odom(float target_row_1based,
                                                 float target_col_1based,
                                                 int current_segment_index,
                                                 const char *reason)
{
    MoveResult odom_result;

    LOG_I("[VIS_GUIDE] seg%d fail-open to odom reason=%s axis_lock=%u\n",
               current_segment_index, reason ? reason : "unknown",
               (unsigned int)visual_guide_is_axis_lock_enabled());

    odom_result = visual_guide_is_axis_lock_enabled()
        ? move_to_grid_odom_only_polyline_float(target_row_1based, target_col_1based)
        : move_to_grid_odom_only_float(target_row_1based, target_col_1based);

    if (odom_result == MOVE_RESULT_REACHED) {
        return visual_guide_finish_degraded_pass(reason, current_segment_index);
    }

    {
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_no_new_abs_relax_reset_streak_locked();
        visual_guide_action_reset_locked();
        s_visual_guide_segment_status.can_continue = 0u;
        rt_hw_interrupt_enable(level);
    }
    s_last_move_result = odom_result;
    LOG_I("[VIS_GUIDE] seg%d odom fallback failed result=%s reason=%s\n",
               current_segment_index, move_result_name(odom_result),
               reason ? reason : "unknown");
    return odom_result;
}
#endif

#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED
/* [move-rotate-end-comp] 边移边转观察链成功结束时的一次 ABS 补偿 (独立于
 *   ABS_COMPENSATION_MOVE_ENABLED, 即使其为 0 也执行)。
 *   复用段入口补偿链的结构与数值宏: 逐轴 |d| <= ABS_COMPENSATION_MIN_GRID 死区
 *   只锚定; 超死区且 |d| < ABS_COMPENSATION_SAME_CELL_MAX_GRID 同格守卫内才按
 *   ABS_COMPENSATION_MOVE_GAIN 走补偿腿; 跨格只锚定不补偿; 先
 *   pose_observer_reset 锚定再补腿。
 *   基准差异: 段入口链 theo = 整数格心; 本处基准 = 本链最终引导目标 (观察格心 +
 *   防撞余量偏移), 避免补偿腿把观察余量抹掉把车拖向箱子; 目标为纯格心时两者一致。
 *   补偿腿挂起期仍受 pending 约束 (角度环继续 TURN/HOLD 到观察航向); 补偿腿失败
 *   只记日志不失败整链 (锚定已完成, 尽力而为, 后续动作自会再锚定)。 */
void motion_move_rotate_end_compensation(void)
{
    OpenmvAbsDebugSnapshot snap;
    const uint32_t now = rt_tick_get();

    if (!s_move_rotate_end_comp_target_valid) {
        LOG_I("[MOVE-ROTATE] end-comp: no guided target captured this chain, skip\n");
        return;
    }
    if (!openmv_abs_debug_snapshot_read(&snap) ||
        !snap.valid || !snap.parse_ok ||
        now < snap.tick_ms || (now - snap.tick_ms) > ABS_FRESHNESS_MAX_MS) {
        LOG_I("[MOVE-ROTATE] end-comp: no fresh ABS snapshot, skip\n");
        return;
    }

    {
        const float abs_x_cm = snap.abs_col * GRID_X_UNIT;
        const float abs_y_cm = snap.abs_row * GRID_Y_UNIT;
        const float d_col = snap.abs_col - s_move_rotate_end_comp_target_col;
        const float d_row = snap.abs_row - s_move_rotate_end_comp_target_row;
        const uint8_t trig_x =
            (fabsf(d_col) > ABS_COMPENSATION_MIN_GRID_X &&
             fabsf(d_col) < ABS_COMPENSATION_SAME_CELL_MAX_GRID) ? 1u : 0u;
        const uint8_t trig_y =
            (fabsf(d_row) > ABS_COMPENSATION_MIN_GRID_Y &&
             fabsf(d_row) < ABS_COMPENSATION_SAME_CELL_MAX_GRID) ? 1u : 0u;

        pose_observer_reset(abs_x_cm, abs_y_cm, current_angle);

        if (!trig_x && !trig_y) {
            LOG_I("[MOVE-ROTATE] end-comp: anchor-only target=(%.2f,%.2f) abs=(%.2f,%.2f) d=(%.2f,%.2f) grid\n",
                  (double)s_move_rotate_end_comp_target_row,
                  (double)s_move_rotate_end_comp_target_col,
                  (double)snap.abs_row, (double)snap.abs_col,
                  (double)d_row, (double)d_col);
            return;
        }

        {
            const float comp_apply_dx_cm = trig_x
                ? ((s_move_rotate_end_comp_target_col * GRID_X_UNIT - abs_x_cm) *
                   ABS_COMPENSATION_MOVE_GAIN_X)
                : 0.0f;
            const float comp_apply_dy_cm = trig_y
                ? ((s_move_rotate_end_comp_target_row * GRID_Y_UNIT - abs_y_cm) *
                   ABS_COMPENSATION_MOVE_GAIN_Y)
                : 0.0f;
            MoveResult comp_result;

            LOG_I("[MOVE-ROTATE] end-comp: target=(%.2f,%.2f) abs=(%.2f,%.2f) d=(%.2f,%.2f) apply=(%.2f,%.2f)cm\n",
                  (double)s_move_rotate_end_comp_target_row,
                  (double)s_move_rotate_end_comp_target_col,
                  (double)snap.abs_row, (double)snap.abs_col,
                  (double)d_row, (double)d_col,
                  (double)comp_apply_dx_cm, (double)comp_apply_dy_cm);

            comp_result = move_to_position_internal(
                abs_x_cm + comp_apply_dx_cm,
                abs_y_cm + comp_apply_dy_cm,
                -1, -1, 0u, "abs_comp_end");
            LOG_I("[MOVE-ROTATE] end-comp: leg result=%s\n",
                  move_result_name(comp_result));
        }
    }
}
#endif

#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
static uint8_t visual_guide_read_fresh_abs(OpenmvAbsDebugSnapshot *snap)
{
    uint32_t now;

    if (!snap) {
        return 0u;
    }
    now = rt_tick_get();
    if (!openmv_abs_debug_snapshot_read(snap) ||
        !snap->valid || !snap->parse_ok ||
        now < snap->tick_ms ||
        (now - snap->tick_ms) > ABS_FRESHNESS_MAX_MS) {
        return 0u;
    }
    return 1u;
}

static void visual_guide_live_mismatch_watch_begin(uint32_t abs_seq_before_move)
{
    const ObserverPose *start_pose = motion_pose_get();

    visual_guide_odom_abs_settle_reset(&s_visual_guide_live_abs_settle);
    s_visual_guide_live_abs_last_seq = abs_seq_before_move;
    s_visual_guide_live_start_valid = 0u;
    if (start_pose && start_pose->valid) {
        s_visual_guide_live_start_row = start_pose->y_cm / GRID_Y_UNIT;
        s_visual_guide_live_start_col = start_pose->x_cm / GRID_X_UNIT;
        s_visual_guide_live_start_valid = 1u;
    }
    s_visual_guide_live_mismatch_watch_enabled = 1u;
}

static void visual_guide_live_mismatch_watch_end(void)
{
    s_visual_guide_live_mismatch_watch_enabled = 0u;
    visual_guide_odom_abs_settle_reset(&s_visual_guide_live_abs_settle);
    s_visual_guide_live_start_valid = 0u;
}

static uint8_t visual_guide_live_mismatch_poll(const ObserverPose *pose)
{
    OpenmvAbsDebugSnapshot snap;

    if (!s_visual_guide_live_mismatch_watch_enabled ||
        !pose || !pose->valid) {
        return 0u;
    }
    if (!visual_guide_read_fresh_abs(&snap) ||
        snap.seq <= s_visual_guide_live_abs_last_seq) {
        return 0u;
    }

    s_visual_guide_live_abs_last_seq = snap.seq;
    if (!visual_guide_odom_abs_settle_record(
            &s_visual_guide_live_abs_settle,
            snap.abs_row,
            snap.abs_col,
            VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_MAX_GRID,
            VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_FRAMES)) {
        return 0u;
    }

    {
        const float odom_row = pose->y_cm / GRID_Y_UNIT;
        const float odom_col = pose->x_cm / GRID_X_UNIT;

        if (!visual_guide_odom_abs_live_stuck(
                1,
                odom_row,
                odom_col,
                s_visual_guide_live_abs_settle.cluster_row,
                s_visual_guide_live_abs_settle.cluster_col,
                s_visual_guide_live_start_row,
                s_visual_guide_live_start_col,
                s_visual_guide_live_start_valid ? 1 : 0,
                VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_GRID)) {
            return 0u;
        }

        LOG_I("[VIS_GUIDE] live odom-abs stuck odom=(%.2f,%.2f) abs=(%.2f,%.2f)\n",
              (double)odom_row, (double)odom_col,
              (double)s_visual_guide_live_abs_settle.cluster_row,
              (double)s_visual_guide_live_abs_settle.cluster_col);
    }
    return 1u;
}

static MoveResult visual_guide_retreat_to_segment_start(
    float start_x_cm,
    float start_y_cm,
    int current_segment_index)
{
    float retreat_x_cm = start_x_cm;
    float retreat_y_cm = start_y_cm;
    MoveResult retreat_result;

    visual_guide_live_mismatch_watch_end();
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    visual_guide_odom_recheck_reset(&s_visual_guide_odom_recheck_policy);
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    visual_guide_diagonal_recheck_reset(&s_visual_guide_diagonal_recheck_policy);
#endif

    visual_guide_odom_abs_mismatch_retreat_target_cm(
        start_x_cm, start_y_cm, &retreat_x_cm, &retreat_y_cm);
    {
        const ObserverPose *now_pose = motion_pose_get();
        if (now_pose && now_pose->valid) {
            const float dx_cm = retreat_x_cm - now_pose->x_cm;
            const float dy_cm = retreat_y_cm - now_pose->y_cm;
            const int grid_dx = (dy_cm > 0.001f) ? 1 : ((dy_cm < -0.001f) ? -1 : 0);
            const int grid_dy = (dx_cm > 0.001f) ? 1 : ((dx_cm < -0.001f) ? -1 : 0);
            motion_set_segment_profile(grid_dx, grid_dy,
                                       VIS_GUIDE_SOLVER_ACTION_CLASS_MOVE);
        }
    }
    retreat_result = move_to_position_continuous(retreat_x_cm, retreat_y_cm);
    if (retreat_result != MOVE_RESULT_REACHED) {
        LOG_I("[VIS_GUIDE] seg%d odom-abs retreat failed %s\n",
              current_segment_index, move_result_name(retreat_result));
        return retreat_result;
    }

    s_visual_guide_force_premove_abs_after_mismatch = 1u;
    LOG_I("[VIS_GUIDE] seg%d odom-abs retreated to start, retry after ABS re-anchor\n",
          current_segment_index);
    return MOVE_RESULT_VISUAL_ODOM_ABS_MISMATCH;
}
#endif

MoveResult move_to_grid_visual_guided_float(float target_row_1based, float target_col_1based)
{
    const float tgt_row_f = (float)target_row_1based;
    const float tgt_col_f = (float)target_col_1based;
    const int target_row_display = visual_guide_target_to_display_1based(target_row_1based);
    const int target_col_display = visual_guide_target_to_display_1based(target_col_1based);
    const uint32_t call_start = rt_tick_get();
    uint32_t action_start = call_start;
    int data_retry = 0;
    int current_segment_index = 1;
#if VIS_GUIDE_POSTCHECK_ENABLED
    float post_diff_row = 0.0f;
    float post_diff_col = 0.0f;
    uint8_t post_valid = 0u;
    uint8_t can_continue = 0u;
    VisualGuideReviewState review_state = VISUAL_GUIDE_REVIEW_DENIED;
#else
    OpenmvAbsDebugSnapshot pre_move_abs_selected_snap = {0};
    uint8_t pre_move_abs_selected = 0u;
#endif
    float initial_abs_row = 0.0f;
    float initial_abs_col = 0.0f;
    uint8_t axis_lock_enabled = 0u;
    uint8_t lock_is_horizontal = 0u;
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
    float physical_start_x_cm = 0.0f;
    float physical_start_y_cm = 0.0f;
    uint8_t physical_start_valid = 0u;
    uint32_t abs_seq_before_move = 0u;
#endif
    #define VIS_GUIDE_DATA_RETRY_MAX  (20)

    if (target_row_1based <= 0.0f || target_col_1based <= 0.0f ||
        isnan(target_row_1based) || isinf(target_row_1based) ||
        isnan(target_col_1based) || isinf(target_col_1based)) {
        char target_row_buf[12];
        char target_col_buf[12];
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_no_new_abs_relax_reset_streak_locked();
        visual_guide_action_reset_locked();
        rt_hw_interrupt_enable(level);
        visual_guide_debug_clear_status();
        s_last_move_result = MOVE_RESULT_INVALID_TARGET;
        motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
        motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
        LOG_I("[VIS_GUIDE] invalid target row=%s col=%s\n", target_row_buf, target_col_buf);
        return MOVE_RESULT_INVALID_TARGET;
    }

#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED
    /* [move-rotate-end-comp] 记录本链最新引导目标(1基浮点格, 含观察余量偏移),
     *   链末补偿以此为基准 (最后一次有效调用 = 链最终目标)。 */
    s_move_rotate_end_comp_target_row = target_row_1based;
    s_move_rotate_end_comp_target_col = target_col_1based;
    s_move_rotate_end_comp_target_valid = 1u;
#endif

    {
        uint8_t new_action_started = 0u;
        rt_base_t level = rt_hw_interrupt_disable();
        if (!s_visual_guide_action_state.active ||
            !visual_guide_target_match(s_visual_guide_action_state.target_row_grid, target_row_1based) ||
            !visual_guide_target_match(s_visual_guide_action_state.target_col_grid, target_col_1based)) {
            visual_guide_no_new_abs_relax_reset_streak_locked();
            visual_guide_action_begin_locked(target_row_1based,
                                             target_col_1based,
                                             call_start);
            visual_guide_debug_clear_status_locked();
            new_action_started = 1u;
        }
        current_segment_index = (int)s_visual_guide_action_state.used_segments + 1;
        action_start = s_visual_guide_action_state.start_tick_ms;
        rt_hw_interrupt_enable(level);

        if (new_action_started) {
            char target_row_buf[12];
            char target_col_buf[12];
            motion_debug_format_float_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
            motion_debug_format_float_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
            LOG_I("[VIS_GUIDE] new action → target grid (%s,%s)\n",
                       target_row_buf, target_col_buf);
        }
    }

#if !VIS_GUIDE_DEBUG_DISABLE_MAX_ITERATIONS
    if (current_segment_index > VISUAL_GUIDE_MAX_ITERATIONS) {
#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
        buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_RETRY_LOOP);
        LOG_I("[VIS_GUIDE] max iterations (%d) exhausted before segment %d, degrade to odom\n",
                   VISUAL_GUIDE_MAX_ITERATIONS, current_segment_index);
        return visual_guide_fail_open_to_odom(target_row_1based,
                                              target_col_1based,
                                              current_segment_index,
                                              "max_iterations");
#else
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
#endif
    }
#endif

#if !VIS_GUIDE_POSTCHECK_ENABLED
#if VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    uint8_t allow_corner_odom_bypass =
        s_visual_guide_action_state.skip_recheck_on_corner;
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED
    if (allow_corner_odom_bypass &&
        !visual_guide_odom_recheck_should_bypass(
            &s_visual_guide_odom_recheck_policy,
            1,
            VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS)) {
        allow_corner_odom_bypass = 0u;
        LOG_I("[VIS_GUIDE] seg%d force stable ABS correction after %u pure-odom segments\n",
              current_segment_index,
              s_visual_guide_odom_recheck_policy.consecutive_odom_segments);
    }
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED
    if (allow_corner_odom_bypass &&
        !visual_guide_diagonal_recheck_should_bypass(
            &s_visual_guide_diagonal_recheck_policy, 1)) {
        allow_corner_odom_bypass = 0u;
        LOG_I("[VIS_GUIDE] seg%d force stable ABS correction after diagonal move\n",
              current_segment_index);
    }
#endif
#if VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED
    if (allow_corner_odom_bypass &&
        s_visual_guide_action_state.is_diagonal_segment) {
        allow_corner_odom_bypass = 0u;
        LOG_I("[VIS_GUIDE] seg%d diagonal move: force premove ABS settle+anchor\n",
              current_segment_index);
    }
#endif
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED
    /* [move-rotate-start-anchor] 边移边转挂起链的首个移动 run 强制拒绝纯 odom
     *   旁路, 复用既有段前 ABS 停稳等待与 observer 重锚建立基准; 链内后续
     *   run 不受影响 (标志读后清 0, prepare 每链重新置位)。 */
    if (allow_corner_odom_bypass && g_move_rotate_start_anchor_pending) {
        allow_corner_odom_bypass = 0u;
        LOG_I("[VIS_GUIDE] seg%d move-rotate start: force premove ABS settle+anchor\n",
              current_segment_index);
    }
    g_move_rotate_start_anchor_pending = 0u;
#endif
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
    if (allow_corner_odom_bypass && s_visual_guide_force_premove_abs_after_mismatch) {
        allow_corner_odom_bypass = 0u;
        LOG_I("[VIS_GUIDE] seg%d force premove ABS after odom-abs retreat\n",
              current_segment_index);
    }
    s_visual_guide_force_premove_abs_after_mismatch = 0u;
#endif
    if (allow_corner_odom_bypass) {
        /* 连续单格换向 run 链的后续 run（solver 已保证这是链内续段，链入口走
         * 正常判稳+ABS 锚定路径建立基准）。
         * 本 run 无需判稳等待、无需 ABS 锚定，直接从当前里程计 pose 出发，
         * 按当前 run 到目标的网格 delta × scale 走 move_to_position_continuous()
         * （纯 odom 闭环），走完即回 REACHED。 */
        const ObserverPose *odom_pose = motion_pose_get();
        float odom_target_x;
        float odom_target_y;
        MoveResult odom_seg_result;

        if (!odom_pose || !odom_pose->valid) {
            LOG_I("[VIS_GUIDE] seg%d corner-turn skip: odom pose invalid, fallback main loop\n",
                       current_segment_index);
        } else {
            float odom_diff_row = tgt_row_f - odom_pose->y_cm / GRID_Y_UNIT;
            float odom_diff_col = tgt_col_f - odom_pose->x_cm / GRID_X_UNIT;
            float odom_scale = visual_guide_get_segment_scale(
                current_segment_index,
                (uint8_t)(s_visual_guide_action_state.short_distance_mode),
                (uint8_t)(s_visual_guide_action_state.solver_planned_action_steps),
                (uint8_t)(s_visual_guide_action_state.solver_action_class));
            float odom_step_cm_x = GRID_X_UNIT * odom_scale;
            float odom_step_cm_y = GRID_Y_UNIT * odom_scale;
            odom_target_x = odom_pose->x_cm + odom_diff_col * odom_step_cm_x;
            odom_target_y = odom_pose->y_cm + odom_diff_row * odom_step_cm_y;
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
            {
                OpenmvAbsDebugSnapshot pre_odom_snap;

                physical_start_x_cm = odom_pose->x_cm;
                physical_start_y_cm = odom_pose->y_cm;
                physical_start_valid = 1u;
                abs_seq_before_move = 0u;
                if (visual_guide_read_fresh_abs(&pre_odom_snap)) {
                    abs_seq_before_move = pre_odom_snap.seq;
                }
                visual_guide_live_mismatch_watch_begin(abs_seq_before_move);
            }
#endif

            odom_seg_result = move_to_position_continuous(odom_target_x, odom_target_y);
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
            visual_guide_live_mismatch_watch_end();
            if (odom_seg_result == MOVE_RESULT_VISUAL_ODOM_ABS_MISMATCH &&
                physical_start_valid) {
                odom_seg_result = visual_guide_retreat_to_segment_start(
                    physical_start_x_cm,
                    physical_start_y_cm,
                    current_segment_index);
            }
#endif
            if (odom_seg_result != MOVE_RESULT_REACHED) {
                rt_base_t level = rt_hw_interrupt_disable();
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED
                visual_guide_odom_recheck_reset(&s_visual_guide_odom_recheck_policy);
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED
                visual_guide_diagonal_recheck_reset(&s_visual_guide_diagonal_recheck_policy);
#endif
                visual_guide_action_reset_locked();
                visual_guide_debug_clear_status_locked();
                rt_hw_interrupt_enable(level);
                s_last_move_result = odom_seg_result;
                return odom_seg_result;
            }

            rt_base_t level = rt_hw_interrupt_disable();
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED
            visual_guide_odom_recheck_record_bypass(&s_visual_guide_odom_recheck_policy);
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED
            if (s_visual_guide_action_state.is_diagonal_segment) {
                visual_guide_diagonal_recheck_record_segment(
                    &s_visual_guide_diagonal_recheck_policy);
            }
#endif
            visual_guide_no_new_abs_relax_reset_streak_locked();
            visual_guide_action_reset_locked();
            visual_guide_debug_clear_status_locked();
            rt_hw_interrupt_enable(level);
            s_last_move_result = MOVE_RESULT_REACHED;
            LOG_I("[VIS_GUIDE] seg%d corner-turn pure-odom move reached\n",
                       current_segment_index);
            return MOVE_RESULT_REACHED;
        }
    } else
#endif
    {
        uint32_t pre_move_abs_wait_start = rt_tick_get();
        uint32_t pre_move_abs_stable_start = 0u;
        uint32_t pre_move_abs_last_seq = 0u;
        OpenmvAbsDebugSnapshot pre_move_abs_last_snap = {0};
        uint8_t pre_move_abs_have_last = 0u;

        while (1) {
            OpenmvAbsDebugSnapshot pre_move_snap;
            uint32_t now = rt_tick_get();
            int pre_move_read_ok = openmv_abs_debug_snapshot_read(&pre_move_snap);

            if (pre_move_read_ok &&
                pre_move_snap.valid &&
                pre_move_snap.parse_ok &&
                now >= pre_move_snap.tick_ms &&
                (now - pre_move_snap.tick_ms) <= ABS_FRESHNESS_MAX_MS &&
                (!pre_move_abs_have_last || pre_move_snap.seq > pre_move_abs_last_seq)) {
                if (!pre_move_abs_have_last) {
                    pre_move_abs_last_snap = pre_move_snap;
                    pre_move_abs_last_seq = pre_move_snap.seq;
                    pre_move_abs_have_last = 1u;
                    LOG_I("[VIS_GUIDE] seg%d pre-move ABS settle baseline seq=%u\n",
                               current_segment_index,
                               (unsigned int)pre_move_abs_last_seq);
                } else {
                    float delta_row = fabsf(pre_move_snap.abs_row - pre_move_abs_last_snap.abs_row);
                    float delta_col = fabsf(pre_move_snap.abs_col - pre_move_abs_last_snap.abs_col);

                    pre_move_abs_last_snap = pre_move_snap;
                    pre_move_abs_last_seq = pre_move_snap.seq;

                    if (delta_row <= VIS_GUIDE_PREMOVE_ABS_SETTLE_DELTA_MAX_GRID &&
                        delta_col <= VIS_GUIDE_PREMOVE_ABS_SETTLE_DELTA_MAX_GRID) {
                        if (pre_move_abs_stable_start == 0u) {
                            pre_move_abs_stable_start = now;
                        }
                        if ((now - pre_move_abs_stable_start) >=
                            VIS_GUIDE_PREMOVE_ABS_SETTLE_STABLE_MS) {
                            pre_move_abs_selected_snap = pre_move_snap;
                            pre_move_abs_selected = 1u;
                            LOG_I("[VIS_GUIDE] seg%d pre-move ABS settled seq=%u stable=%ums elapsed=%ums\n",
                                       current_segment_index,
                                       (unsigned int)pre_move_snap.seq,
                                       (unsigned int)(now - pre_move_abs_stable_start),
                                       (unsigned int)(now - pre_move_abs_wait_start));
                            break;
                        }
                    } else {
                        pre_move_abs_stable_start = 0u;
                    }
                }
            }

#if !VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED
            if ((now - pre_move_abs_wait_start) >= VIS_GUIDE_POSTCHECK_HARD_TIMEOUT_MS) {
                LOG_I("[VIS_GUIDE] seg%d pre-move ABS settle timeout last=%u stable=%ums elapsed=%ums, continue current ABS\n",
                           current_segment_index,
                           (unsigned int)pre_move_abs_last_seq,
                           (unsigned int)((pre_move_abs_stable_start != 0u)
                                              ? (now - pre_move_abs_stable_start)
                                              : 0u),
                           (unsigned int)(now - pre_move_abs_wait_start));
                break;
            }
#endif

            rt_thread_mdelay(VIS_GUIDE_PREMOVE_ABS_SETTLE_POLL_MS);
        }
    }
#endif

    while (1) {
        OpenmvAbsDebugSnapshot snap;
        uint32_t now = rt_tick_get();
        int read_ok;

#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
        if ((now - action_start) > VIS_GUIDE_ACTION_RETRY_DEADLINE_MS) {
            openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_GUIDE_TOTAL_TIMEOUT);
            LOG_I("[VIS_GUIDE] action retry deadline before segment %d, retries=%d elapsed=%ums\n",
                       current_segment_index, data_retry,
                       (unsigned int)(now - action_start));
            return visual_guide_fail_open_to_odom(target_row_1based,
                                                  target_col_1based,
                                                  current_segment_index,
                                                  "action_timeout");
        }
#endif

#if !VIS_GUIDE_DEBUG_DISABLE_OUTER_TIMEOUT
        if ((now - call_start) > VISUAL_GUIDE_TOTAL_TIMEOUT_MS) {
#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
            openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_GUIDE_TOTAL_TIMEOUT);
            LOG_I("[VIS_GUIDE] call timeout before segment %d, retries=%d; degrade to odom\n",
                       current_segment_index, data_retry);
            return visual_guide_fail_open_to_odom(target_row_1based,
                                                  target_col_1based,
                                                  current_segment_index,
                                                  "call_timeout");
#else
            rt_base_t level = rt_hw_interrupt_disable();
            visual_guide_no_new_abs_relax_reset_streak_locked();
            visual_guide_action_reset_locked();
            visual_guide_debug_clear_status_locked();
            rt_hw_interrupt_enable(level);
            s_last_move_result = MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
            /* 码 6: 视觉数据流故障 (外层 15s 总超时, 多为 ABS 链路 / 帧识别长期失败) */
            openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_GUIDE_TOTAL_TIMEOUT);
            LOG_I("[VIS_GUIDE] total timeout before segment %d, retries=%d\n",
                       current_segment_index, data_retry);
            return MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
#endif
        }
#endif

#if !VIS_GUIDE_POSTCHECK_ENABLED
        if (pre_move_abs_selected) {
            snap = pre_move_abs_selected_snap;
            pre_move_abs_selected = 0u;
            read_ok = 1;
        } else
#endif
        {
            read_ok = openmv_abs_debug_snapshot_read(&snap);
        }
        if (!read_ok || !snap.valid || !snap.parse_ok) {
            data_retry++;
#if !VIS_GUIDE_DEBUG_DISABLE_DATA_RETRY
            if (data_retry > VIS_GUIDE_DATA_RETRY_MAX) {
#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
                openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_GUIDE_INVALID_SNAPSHOT);
                LOG_I("[VIS_GUIDE] abs data invalid %d times before segment %d, degrade to odom\n",
                           data_retry, current_segment_index);
                return visual_guide_fail_open_to_odom(target_row_1based,
                                                      target_col_1based,
                                                      current_segment_index,
                                                      "invalid_abs");
#else
                rt_base_t level = rt_hw_interrupt_disable();
                visual_guide_no_new_abs_relax_reset_streak_locked();
                visual_guide_action_reset_locked();
                visual_guide_debug_clear_status_locked();
                rt_hw_interrupt_enable(level);
                s_last_move_result = MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
                /* 码 6: ABS snapshot 反复无效 (parse fail / CRC fail), 视觉数据流问题 */
                openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_GUIDE_INVALID_SNAPSHOT);
                LOG_I("[VIS_GUIDE] abs data invalid %d times before segment %d, abort\n",
                           data_retry, current_segment_index);
                return MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
#endif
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
#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
                openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_GUIDE_STALE_RETRY);
                LOG_I("[VIS_GUIDE] abs stale %d times before segment %d, degrade to odom\n",
                           data_retry, current_segment_index);
                return visual_guide_fail_open_to_odom(target_row_1based,
                                                      target_col_1based,
                                                      current_segment_index,
                                                      "stale_abs");
#else
                rt_base_t level = rt_hw_interrupt_disable();
                visual_guide_no_new_abs_relax_reset_streak_locked();
                visual_guide_action_reset_locked();
                visual_guide_debug_clear_status_locked();
                rt_hw_interrupt_enable(level);
                s_last_move_result = MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
                /* 码 6: ABS 长期 stale (>ABS_FRESHNESS_MAX_MS) 反复重试失败, 视觉数据流断 */
                openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_GUIDE_STALE_RETRY);
                LOG_I("[VIS_GUIDE] abs stale %d times before segment %d, abort\n",
                           data_retry, current_segment_index);
                return MOVE_RESULT_VISUAL_GUIDE_TIMEOUT;
#endif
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
            float action_distance_grid = 0.0f;
            float scale;
            float step_cm_x;
            float step_cm_y;
            float seg_delta_x, seg_delta_y, seg_target_x, seg_target_y;
            MoveResult seg_result;
            float arr_thresh = visual_guide_get_segment_arrival_threshold(current_segment_index);
#if ABS_COMPENSATION_MOVE_ENABLED
            int theo_col = 0;
            int theo_row = 0;
            uint8_t theo_valid = 0u;
            uint8_t theo_same_cell_x = 0u;
            uint8_t theo_same_cell_y = 0u;
#endif
            uint8_t short_distance_mode;
            uint8_t solver_planned_action_steps;
            uint8_t solver_action_class;
            uint8_t distance_classified_now = 0u;

            {
                rt_base_t level = rt_hw_interrupt_disable();
                uint8_t distance_classified = s_visual_guide_action_state.distance_classified;
                short_distance_mode = s_visual_guide_action_state.short_distance_mode;
                solver_planned_action_steps = s_visual_guide_action_state.solver_planned_action_steps;
                solver_action_class = s_visual_guide_action_state.solver_action_class;
                rt_hw_interrupt_enable(level);

                if (!distance_classified) {
                    uint8_t use_solver_steps =
                        (solver_planned_action_steps == 1u || solver_planned_action_steps == 2u) ? 1u : 0u;
                    if (use_solver_steps) {
                        action_distance_grid = (float)solver_planned_action_steps;
                    } else {
                        float action_diff_row = tgt_row_f - snap.abs_row;
                        float action_diff_col = tgt_col_f - snap.abs_col;
                        action_distance_grid = sqrtf(action_diff_row * action_diff_row +
                                                     action_diff_col * action_diff_col);
                    }

                    level = rt_hw_interrupt_disable();
                    if (!s_visual_guide_action_state.distance_classified) {
                        s_visual_guide_action_state.short_distance_mode =
                            use_solver_steps
                                ? 1u
                                : ((action_distance_grid <= VIS_GUIDE_FALLBACK_SHORT_DISTANCE_MAX_GRID) ? 1u : 0u);
                        s_visual_guide_action_state.distance_classified = 1u;
                        distance_classified_now = use_solver_steps ? 0u : 1u;
                    }
                    short_distance_mode = s_visual_guide_action_state.short_distance_mode;
                    rt_hw_interrupt_enable(level);
                }
            }

            if (distance_classified_now) {
                char distance_buf[12];
                char threshold_buf[12];
                motion_debug_format_float_x100(distance_buf, sizeof(distance_buf), action_distance_grid);
                motion_debug_format_float_x100(threshold_buf, sizeof(threshold_buf),
                                               VIS_GUIDE_FALLBACK_SHORT_DISTANCE_MAX_GRID);
                LOG_I("[VIS_GUIDE] action distance=%s grid threshold=%s scale_set=%s\n",
                      distance_buf, threshold_buf,
                      short_distance_mode ? "SHORT" : "CURRENT");
            }

            scale = visual_guide_get_segment_scale(current_segment_index,
                                                   short_distance_mode,
                                                   solver_planned_action_steps,
                                                   solver_action_class);
            step_cm_x = GRID_X_UNIT * scale;
            step_cm_y = GRID_Y_UNIT * scale;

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
                if (visual_guide_is_axis_lock_enabled() && !axis_lock_enabled) {
                    LOG_I("[VIS_GUIDE] axis lock requested but solver_next_dir='%c'(%d) invalid, lock silently skipped\n",
                          solver_next_dir, (int)solver_next_dir);
                }
            }

            if (axis_lock_enabled) {
                float dominant_diff = lock_is_horizontal ? diff_col : diff_row;
                if (dominant_diff < arr_thresh) {
                    axis_lock_enabled = 0u;
                }
            }

#if ABS_COMPENSATION_MOVE_ENABLED
            {
                if (current_segment_index <= 1 &&
                    s_visual_guide_action_state.solver_start_cell_valid &&
                    s_visual_guide_action_state.solver_start_row_1based > 0 &&
                    s_visual_guide_action_state.solver_start_col_1based > 0) {
                    theo_row = s_visual_guide_action_state.solver_start_row_1based;
                    theo_col = s_visual_guide_action_state.solver_start_col_1based;
                    theo_valid = 1u;
                    theo_same_cell_x =
                        (fabsf(snap.abs_col - (float)theo_col) < ABS_COMPENSATION_SAME_CELL_MAX_GRID) ? 1u : 0u;
                    theo_same_cell_y =
                        (fabsf(snap.abs_row - (float)theo_row) < ABS_COMPENSATION_SAME_CELL_MAX_GRID) ? 1u : 0u;
                }
            }
            float base_col = (theo_valid && theo_same_cell_x) ? (float)theo_col : snap.abs_col;
            float base_row = (theo_valid && theo_same_cell_y) ? (float)theo_row : snap.abs_row;
#else
            float base_col = snap.abs_col;
            float base_row = snap.abs_row;
#endif

            if (axis_lock_enabled) {
                if (lock_is_horizontal) {
                    seg_delta_x = (tgt_col_f - base_col) * step_cm_x;
                    seg_delta_y = 0.0f;
                    seg_target_x = abs_x_cm + seg_delta_x;
                    seg_target_y = initial_abs_row * GRID_Y_UNIT;
                } else {
                    seg_delta_x = 0.0f;
                    seg_delta_y = (tgt_row_f - base_row) * step_cm_y;
                    seg_target_x = initial_abs_col * GRID_X_UNIT;
                    seg_target_y = abs_y_cm + seg_delta_y;
                }
            } else {
                seg_delta_x = (tgt_col_f - base_col) * step_cm_x;
                seg_delta_y = (tgt_row_f - base_row) * step_cm_y;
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
#if (VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED || VIS_GUIDE_DIAGONAL_RECHECK_ENABLED) && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED
                    visual_guide_odom_recheck_record_visual_correction(
                        &s_visual_guide_odom_recheck_policy);
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED
                    visual_guide_diagonal_recheck_reset(
                        &s_visual_guide_diagonal_recheck_policy);
#endif
#endif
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

#if ABS_COMPENSATION_MOVE_ENABLED
            {
                // 段入口第一段：theo = 锁存的求解器出发格；基准增量按出发格心起算
                // (tgt − 出发格)，补偿量 D = 出发格心 pose − ABS (同一 cm 量纲)。
                // X/Y 各自 |d| 超 ABS_COMPENSATION_MIN_GRID 且同格
                // (|d| < ABS_COMPENSATION_SAME_CELL_MAX_GRID) 时按轴独立乘各自增益；
                // 触发时先锚定 ABS 再单独移动到出发格心 (abs + D*gain)，到位后再走本段。
                // 无有效出发格、非第一段或跨格轴只锚定 ABS、不走补偿腿。
                float comp_dx_cm = 0.0f;
                float comp_dy_cm = 0.0f;
                uint8_t comp_triggered = 0u;
                float comp_way_x = abs_x_cm;
                float comp_way_y = abs_y_cm;

                if (theo_valid) {
                    float d_col = snap.abs_col - (float)theo_col;
                    float d_row = snap.abs_row - (float)theo_row;

                    comp_dx_cm = (float)theo_col * GRID_X_UNIT - abs_x_cm;
                    comp_dy_cm = (float)theo_row * GRID_Y_UNIT - abs_y_cm;

                    uint8_t trig_x = (theo_same_cell_x &&
                                      fabsf(d_col) > ABS_COMPENSATION_MIN_GRID_X) ? 1u : 0u;
                    uint8_t trig_y = (theo_same_cell_y &&
                                      fabsf(d_row) > ABS_COMPENSATION_MIN_GRID_Y) ? 1u : 0u;

                    if (!theo_same_cell_x || !theo_same_cell_y) {
                        char abs_row_buf[12];
                        char abs_col_buf[12];
                        char d_row_buf[12];
                        char d_col_buf[12];
                        motion_debug_format_float_x100(abs_row_buf, sizeof(abs_row_buf), snap.abs_row);
                        motion_debug_format_float_x100(abs_col_buf, sizeof(abs_col_buf), snap.abs_col);
                        motion_debug_format_float_x100(d_row_buf, sizeof(d_row_buf), d_row);
                        motion_debug_format_float_x100(d_col_buf, sizeof(d_col_buf), d_col);
                        LOG_I("[VIS_GUIDE] seg%d: abs-compensate cross-cell skip abs=(%s,%s) start=(%d,%d) solver d=(%s,%s)\n",
                              current_segment_index, abs_row_buf, abs_col_buf,
                              theo_row, theo_col, d_row_buf, d_col_buf);
                    }

                    if (trig_x || trig_y) {
                        float comp_apply_dx_cm = trig_x ? (comp_dx_cm * ABS_COMPENSATION_MOVE_GAIN_X) : 0.0f;
                        float comp_apply_dy_cm = trig_y ? (comp_dy_cm * ABS_COMPENSATION_MOVE_GAIN_Y) : 0.0f;
                        char abs_row_buf[12];
                        char abs_col_buf[12];
                        char d_row_buf[12];
                        char d_col_buf[12];
                        char comp_dx_buf[12];
                        char comp_dy_buf[12];
                        char apply_dx_buf[12];
                        char apply_dy_buf[12];
                        motion_debug_format_float_x100(abs_row_buf, sizeof(abs_row_buf), snap.abs_row);
                        motion_debug_format_float_x100(abs_col_buf, sizeof(abs_col_buf), snap.abs_col);
                        motion_debug_format_float_x100(d_row_buf, sizeof(d_row_buf), d_row);
                        motion_debug_format_float_x100(d_col_buf, sizeof(d_col_buf), d_col);
                        motion_debug_format_float_x100(comp_dx_buf, sizeof(comp_dx_buf), comp_dx_cm);
                        motion_debug_format_float_x100(comp_dy_buf, sizeof(comp_dy_buf), comp_dy_cm);
                        motion_debug_format_float_x100(apply_dx_buf, sizeof(apply_dx_buf), comp_apply_dx_cm);
                        motion_debug_format_float_x100(apply_dy_buf, sizeof(apply_dy_buf), comp_apply_dy_cm);
                        LOG_I("[VIS_GUIDE] seg%d: abs-compensate abs=(%s,%s) start=(%d,%d) solver d=(%s,%s) drift=(%s,%s)cm apply=(%s,%s)cm\n",
                                   current_segment_index, abs_row_buf, abs_col_buf,
                                   theo_row, theo_col, d_row_buf, d_col_buf, comp_dx_buf, comp_dy_buf,
                                   apply_dx_buf, apply_dy_buf);

                        comp_way_x = abs_x_cm + comp_apply_dx_cm;
                        comp_way_y = abs_y_cm + comp_apply_dy_cm;
                        comp_triggered = 1u;
                        seg_delta_x += comp_apply_dx_cm;
                        seg_delta_y += comp_apply_dy_cm;
                        seg_target_x += comp_apply_dx_cm;
                        seg_target_y += comp_apply_dy_cm;
                    }
                }
                pose_observer_reset(abs_x_cm, abs_y_cm, current_angle);
                if (comp_triggered) {
                    MoveResult comp_result = move_to_position_internal(
                        comp_way_x, comp_way_y,
                        -1, -1, 0u, "abs_comp_correct");
                    if (comp_result != MOVE_RESULT_REACHED) {
                        rt_base_t level = rt_hw_interrupt_disable();
                        visual_guide_action_reset_locked();
                        visual_guide_debug_clear_status_locked();
                        rt_hw_interrupt_enable(level);
                        s_last_move_result = comp_result;
                        LOG_I("[VIS_GUIDE] seg%d: abs-compensate correct-move failed %s\n",
                                   current_segment_index, move_result_name(comp_result));
                        return comp_result;
                    }
                }
            }
#else
            pose_observer_reset(abs_x_cm, abs_y_cm, current_angle);
#endif
#if (VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED || VIS_GUIDE_DIAGONAL_RECHECK_ENABLED) && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
            {
                rt_base_t level = rt_hw_interrupt_disable();
#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED
                visual_guide_odom_recheck_record_visual_correction(
                    &s_visual_guide_odom_recheck_policy);
#endif
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED
                visual_guide_diagonal_recheck_reset(
                    &s_visual_guide_diagonal_recheck_policy);
#endif
                rt_hw_interrupt_enable(level);
            }
#endif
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
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
            {
                const ObserverPose *start_pose = motion_pose_get();
                OpenmvAbsDebugSnapshot pre_seg_snap;

                if (start_pose && start_pose->valid) {
                    physical_start_x_cm = start_pose->x_cm;
                    physical_start_y_cm = start_pose->y_cm;
                    physical_start_valid = 1u;
                }
                abs_seq_before_move = snap.seq;
                if (visual_guide_read_fresh_abs(&pre_seg_snap)) {
                    abs_seq_before_move = pre_seg_snap.seq;
                }
                visual_guide_live_mismatch_watch_begin(abs_seq_before_move);
            }
#endif

            seg_result = move_to_position_internal(
                seg_target_x, seg_target_y,
                -1, -1,
                0u,
                "vis_guide_seg"
            );
#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
            visual_guide_live_mismatch_watch_end();
            if (seg_result == MOVE_RESULT_VISUAL_ODOM_ABS_MISMATCH &&
                physical_start_valid) {
                seg_result = visual_guide_retreat_to_segment_start(
                    physical_start_x_cm,
                    physical_start_y_cm,
                    current_segment_index);
            }
#endif

            LOG_I("[VIS_GUIDE] seg%d: seg_result=%s\n",
                       current_segment_index, move_result_name(seg_result));

            if (seg_result != MOVE_RESULT_REACHED) {
                rt_base_t level = rt_hw_interrupt_disable();
                visual_guide_action_reset_locked();
                visual_guide_debug_clear_status_locked();
                rt_hw_interrupt_enable(level);
                s_last_move_result = seg_result;
                return seg_result;
            }
#if VIS_GUIDE_DIAGONAL_RECHECK_ENABLED && \
    !VIS_GUIDE_POSTCHECK_ENABLED && \
    VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
            if (s_visual_guide_action_state.is_diagonal_segment) {
                rt_base_t level = rt_hw_interrupt_disable();
                visual_guide_diagonal_recheck_record_segment(
                    &s_visual_guide_diagonal_recheck_policy);
                rt_hw_interrupt_enable(level);
            }
#endif
        }

        break;
    }

#if !VIS_GUIDE_POSTCHECK_ENABLED
    {
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_no_new_abs_relax_reset_streak_locked();
        visual_guide_action_reset_locked();
        visual_guide_debug_clear_status_locked();
        rt_hw_interrupt_enable(level);
    }
    s_last_move_result = MOVE_RESULT_REACHED;
    LOG_I("[VIS_GUIDE] seg%d reached, post-check bypassed\n",
               current_segment_index);
    return MOVE_RESULT_REACHED;
#else

#if VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
    if (s_visual_guide_action_state.skip_recheck_on_corner) {
        /* 绕箱转折段：跳过段后完整 ABS 复检，直接按位置环到位结果放行。
         * 与 POSTCHECK=0 的旁路一致，也只更新动作复位状态后返回 REACHED。 */
        rt_base_t level = rt_hw_interrupt_disable();
        visual_guide_no_new_abs_relax_reset_streak_locked();
        visual_guide_action_reset_locked();
        visual_guide_debug_clear_status_locked();
        rt_hw_interrupt_enable(level);
        s_last_move_result = MOVE_RESULT_REACHED;
        LOG_I("[VIS_GUIDE] seg%d corner-turn skip post-check, reached\n",
                   current_segment_index);
        return MOVE_RESULT_REACHED;
    }
#endif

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

#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
        while (review_state == VISUAL_GUIDE_REVIEW_STALE_ABS) {
            uint8_t retry_post_check = 0u;
            rt_base_t level = rt_hw_interrupt_disable();
            if (s_visual_guide_action_state.stale_rechecks < VIS_GUIDE_STALE_RECHECK_MAX) {
                s_visual_guide_action_state.stale_rechecks++;
                retry_post_check = 1u;
            }
            rt_hw_interrupt_enable(level);

            if (!retry_post_check) {
                break;
            }

            if (openmv_abs_committed_snapshot_read(&post_ref_snap) && post_ref_snap.valid) {
                post_ref_seq = post_ref_snap.seq;
            } else {
                post_ref_seq = openmv_abs_update_seq;
            }
            LOG_I("[VIS_GUIDE] seg%d stale review-only retry ref=%u (physical segment will not rerun)\n",
                       current_segment_index, (unsigned int)post_ref_seq);
            review_state = visual_guide_run_post_check(target_row_1based,
                                                       target_col_1based,
                                                       current_segment_index,
                                                       post_ref_seq,
                                                       &post_diff_row,
                                                       &post_diff_col,
                                                       &post_valid);
        }
#endif

        if (review_state == VISUAL_GUIDE_REVIEW_REACHED) {
            // [P0-fix-3 2026-06-02] 短段完成后 odom 校正
            //   背景: 短段 (g_motion_profile_bucket == MOTION_BUCKET_SHORT) 执行过程中
            //         可能因为 PD 过激 (即便加了 P0-1 deadband) 仍残留 1-2cm odom 漂移.
            //         debug3 (9,2) 段 46 拍震荡后续 (2.75, 2.00) 长段就走偏了, 偏差 18cm 触发 STALE_ABS.
            //   修法: 段 REACHED 时读最新 committed ABS, 用它重置 observer.
            //         跟 line 3164 段前 reset 用的是同一逻辑, 但时机改在"段后", 抹掉本段漂移.
            //   触发条件: 短段桶才需要; 默认段 odom 稳, 不强制 reset 避免引入 ABS 噪声.
            //   容错: ABS 拿不到时跳过 (post_check 阶段不更新 commit snapshot 时发生, 极少见).
            // 阶段一仍用 g_last_effective_bucket 保存末端 terminal bucket，维持旧视觉复位条件。
            // 当前 deadband 远小于 SHORT 物理阈值，段 REACHED 时 terminal bucket 必为 SHORT，
            // 所以该判断与改前行为等价；速度 profile 已与这项兼容状态解耦。
            // 后续视觉清理阶段会把 reset 绑定到稳定复检获准的同一 ABS snapshot。
            if (g_last_effective_bucket == MOTION_BUCKET_SHORT) {
                OpenmvAbsCommittedSnapshot post_reset_snap = {0};
                if (openmv_abs_committed_snapshot_read(&post_reset_snap) && post_reset_snap.valid) {
                    float abs_x_cm = post_reset_snap.abs_col * GRID_X_UNIT;
                    float abs_y_cm = post_reset_snap.abs_row * GRID_Y_UNIT;
                    pose_observer_reset(abs_x_cm, abs_y_cm, current_angle);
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

#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
        if (review_state == VISUAL_GUIDE_REVIEW_STALE_ABS) {
            return visual_guide_finish_degraded_pass("postcheck_stale",
                                                     current_segment_index);
        }
        if (review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
            return visual_guide_finish_degraded_pass("postcheck_no_new_frame",
                                                     current_segment_index);
        }
#endif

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

#if VIS_GUIDE_TEMP_FAIL_OPEN_MODE
    if (review_state == VISUAL_GUIDE_REVIEW_DENIED &&
        current_segment_index < VIS_GUIDE_SEGMENTS_PER_ACTION &&
        current_segment_index < VISUAL_GUIDE_MAX_ITERATIONS) {
        return visual_guide_finish_degraded_pass("postcheck_large_residual",
                                                 current_segment_index);
    }
#endif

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
#endif
}

MoveResult move_to_grid_visual_guided(int target_row_1based, int target_col_1based)
{
    return move_to_grid_visual_guided_float((float)target_row_1based,
                                            (float)target_col_1based);
}

// 位置校验函数：与OpenMV通信校正位置
// 返回值：1=MATCH, 0=MISMATCH并已校正, -1=超时失败

int verify_position_with_openmv(int target_row, int target_col) {
    LOG_I("[VERIFY] enter target=(%d,%d) obs=%d abs_seq=%d\n",
          target_row, target_col,
          POSE_OBSERVER_ENABLED ? 1 : 0,
          (int)openmv_abs_update_seq);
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
            LOG_I("[VERIFY] ABS target=(%d,%d) actual=(%d,%d) anchor=current_abs\n",
                       target_row, target_col, real_row, real_col);
            return (real_row == target_row && real_col == target_col) ? 1 : 0;
        }
    }
    LOG_I("[VERIFY] no fresh ABS measurement\n");
    return -2;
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
    motion_angle_hold_lock_cardinal();
    g_is_calibrating = true;
    uint32_t start_tick = rt_tick_get();
    uint32_t stable_visual_seq = 0;
    int stable_count = 0;
    int success = 0;
    int aborted_by_switch = 0;
#if MOTION_HEADING_FRAME_FIX_ENABLED
    int aborted_by_transform = 0;
#endif
    // 1. 校准只使用全局 ABS 观测。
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
#if MOTION_HEADING_FRAME_FIX_ENABLED
        if (!global_to_robot_vel(v_x_g, v_y_g, current_angle, &r_v_fwd, &r_v_left)) {
            aborted_by_transform = 1;
            LOG_I("校准中止: 航向坐标变换输入非法\n");
            break;
        }
#else
        global_to_robot_vel(v_x_g, v_y_g, current_angle, &r_v_fwd, &r_v_left);
#endif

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

    // 2. Stop
    joystick_vel.vx = 0;
    joystick_vel.vy = 0;
    joystick_vel.omega = 0;
    g_is_calibrating = false;

    if (aborted_by_switch
#if MOTION_HEADING_FRAME_FIX_ENABLED
        || aborted_by_transform
#endif
        ) {
        return;
    }

    if (!success) {
        LOG_I("校准未完成，保持观测器当前位置\n");
        return;
    }

    // 3. Reset internal position exactly to theoretical grid center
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
        current_position.z = 0.0f;
        pose_observer_seed_locked(current_position.x, current_position.y, current_angle, rt_tick_get());
        rt_hw_interrupt_enable(level);
    }
}

void set_current_position_from_grid(int row, int col) {
    initial_car_row = row;
    initial_car_col = col;
    
    current_position.x = (float)(col + 1) * GRID_X_UNIT;
    current_position.y = (float)(row + 1) * GRID_Y_UNIT;
    current_position.z = 0.0f;
    if (POSE_OBSERVER_ENABLED) {
        pose_observer_reset(current_position.x, current_position.y, current_angle);
    }
#if ACCEL_ODOM_ENABLED
    accel_odom_reset();
#endif

    // 方案B：pos_reset 语义是"我确认从这个网格出发"，此时理应让陀螺仪角度积分开始工作，
    // 否则 Angle PID 误差恒为 0，车身不会自稳。只置 1，不清 0，避免干扰运行时的其他关闭流程。
    // 同时打开 SysAnglePID_flag，保证两个开关同时生效才能真正自稳。
    {
        rt_base_t level = rt_hw_interrupt_disable();
        current_angle_start_flag = 1;
        rt_hw_interrupt_enable(level);
    }
    motion_angle_hold_lock_cardinal();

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
    current_position.z = 0.0f;
    if (POSE_OBSERVER_ENABLED) {
        pose_observer_reset(current_position.x, current_position.y, current_angle);
    }
#if ACCEL_ODOM_ENABLED
    accel_odom_reset();
#endif

    {
        rt_base_t level = rt_hw_interrupt_disable();
        current_angle_start_flag = 1;
        rt_hw_interrupt_enable(level);
    }
    motion_angle_hold_lock_cardinal();

    LOG_I("Position and EKF synced to ABS(%.2f, %.2f) -> CM(%.1f, %.1f), Angle: %d\n",
               row_1based, col_1based,
               current_position.x, current_position.y,
               (int)current_angle);
}

// 二次发车里程计对齐 (2026-06-01)
//   - 清零四主动轮 encoder_data1~4_position
//   - reset pose observer
//   - 不动 current_angle (用户要求继承第一关完成后的航向)
//
// 整体效果: 二次发车起跑时里程计状态与"开机后第一次发车"完全对齐,
// 消除 fallback (无 fresh ABS) 路径下编码器累加器的累积残留。
//
// 调用时机: start_zone_handoff_prepare_for_restart() (serial_uart.c),
// 此时 current_position 已经是 dock 网格中心 (返航动作已设过去),
// 车已经停在发车区。
void reset_odometry_for_second_departure(void)
{
    // 1. Clear four-wheel accumulators (written every 2ms by PID_thread_entry_1).
    {
        rt_base_t level = rt_hw_interrupt_disable();
        encoder_data1_position = 0;
        encoder_data2_position = 0;
        encoder_data3_position = 0;
        encoder_data4_position = 0;
        current_position.z = 0.0f;
        rt_hw_interrupt_enable(level);
    }

    // 2. Reset pose observer
    //    current_position 已经是 dock 网格中心; current_angle 故意不动
    if (POSE_OBSERVER_ENABLED) {
        pose_observer_reset(current_position.x, current_position.y, current_angle);
    }
#if ACCEL_ODOM_ENABLED
    accel_odom_reset();
#endif

    // 3. 保持陀螺仪/角度 PID flag 开 (与 set_current_position_from_abs_grid 一致)
    {
        rt_base_t level = rt_hw_interrupt_disable();
        current_angle_start_flag = 1;
        rt_hw_interrupt_enable(level);
    }
    motion_angle_hold_lock_cardinal();

    LOG_I("[ODO-RESET] second departure: encoders=0, observer reset, "
               "pos=(%.1f,%.1f) angle=%d (KEPT)\n",
               current_position.x, current_position.y, (int)current_angle);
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

void pos_status(void) {
    const ObserverPose *pose = motion_pose_get();
    int obs_row = -1;
    int obs_col = -1;
    motion_pose_project_grid(&obs_row, &obs_col);
    LOG_I("Current Position: X=%d, Y=%d, Z=%d (cm/cm/deg)\n",
              (int)current_position.x,
              (int)current_position.y,
              (int)current_position.z);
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
    LOG_I("ABS Policy: direct-anchor (current ABS reset)\n");
}
MSH_CMD_EXPORT(pos_status, get current position status);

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
//   flag = 0：IMU else 分支只把 AngleSetpoint 钉到默认航向最近的整数倍
//             MOTION_HEADING_CARDINAL_STEP_DEG，不改写 current_angle。
void angle_integrate(int argc, char** argv)
{
    if (argc < 2) {
        LOG_I("angle_integrate: current_angle_start_flag = %d (%s)\n",
                   (int)current_angle_start_flag,
                   current_angle_start_flag ? "ON" : "OFF");
        LOG_I("  OFF -> IMU 中断会把 AngleSetpoint 钉在默认航向最近整数倍 MOTION_HEADING_CARDINAL_STEP_DEG(set_boot_angle)\n");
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
        LOG_I("[warn] 陀螺仪积分已关闭，AngleSetpoint 将按 IMU 采样周期钉到默认航向最近整数倍 MOTION_HEADING_CARDINAL_STEP_DEG；current_angle 保持真实值\n");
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


int motion_model_test(void) {
  return 0;
}
MSH_CMD_EXPORT(motion_model_test, motion_model_test);
