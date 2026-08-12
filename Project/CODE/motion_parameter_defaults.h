#ifndef _MOTION_PARAMETER_DEFAULTS_H_
#define _MOTION_PARAMETER_DEFAULTS_H_

#include "project_compile_switches.h"

/*
 * NORMAL / DUCT motion tuning single source of truth.
 *
 * Tune numeric defaults only in the two explicit sections below. The active
 * aliases at the end are compile-time selectors, not an additional parameter
 * set. Runtime/PWA code continues to edit the existing mutable live globals.
 *
 * Fixed ordering for all table initializers:
 *   direction: FWD, BACK, LEFT, RIGHT
 *   wheel:     LF, RF, LB, RB
 *   profile:   NORMAL, LONG, SHORT x FWD_BACK, LATERAL
 *   fields:    v_max, a_acc, a_dec, min_distance, j_acc, j_dec
 */

/*
 * Jerk default helpers. The default jerk is derived at compile time from the
 * peak accel/decel and v_max via j = a^2 / v_max, so that tuning a_acc/a_dec
 * (or v_max) in a cell keeps its S-curve self-consistent without editing two
 * numbers. To tune jerk independently, replace JERK_ACC(...)/JERK_DEC(...) for
 * that cell with a hand-written literal; do not change these helpers.
 */
#define JERK_ACC(v_max, a_acc)  (((a_acc) * (a_acc)) / (v_max))
#define JERK_DEC(v_max, a_dec)  (((a_dec) * (a_dec)) / (v_max))

/* ========================================================================== */
/* NORMAL firmware defaults                                                   */
/* ========================================================================== */

/* Body straight-bias, degrees. */
#define NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG               (0.0f)
#define NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG              (0.0f)
#define NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG              (0.7f)//负值是促使向车头偏
#define NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG             (0.5f)//    负值是促使向车尾偏

/* Body direction correction. */
#define NORMAL_BODY_FWD_CORRECTION                       (0.9748755075)
#define NORMAL_BODY_BACK_CORRECTION                      (0.97482425)
#define NORMAL_BODY_LEFT_CORRECTION                      (0.879745753361347)//小车向自身左侧移动
#define NORMAL_BODY_RIGHT_CORRECTION                     (0.873898909439345)

/* HOLD angle loop defaults. */
#define NORMAL_ANGLE_PID_HOLD_KP_DEFAULT                 (0.875f)
#define NORMAL_ANGLE_PID_HOLD_KI_DEFAULT                 (0.0f)
#define NORMAL_ANGLE_PID_HOLD_KD_DEFAULT                 (1.45f)
#define NORMAL_ANGLE_PID_HOLD_MAXI_DEFAULT               (0.0f)
#define NORMAL_ANGLE_PID_HOLD_MAXO_DEFAULT               (5.0f)
#define NORMAL_ANGLE_PID_HOLD_DEADZONE_DEFAULT           (0.0f)

/* TURN angle loop defaults. */
#define NORMAL_ANGLE_PID_TURN_KP_DEFAULT                 (0.205f)
#define NORMAL_ANGLE_PID_TURN_KI_DEFAULT                 (0.0f)
#define NORMAL_ANGLE_PID_TURN_KD_DEFAULT                 (0.20f)
#define NORMAL_ANGLE_PID_TURN_MAXI_DEFAULT               (0.0f)
#define NORMAL_ANGLE_PID_TURN_MAXO_DEFAULT               (15.0f)
#define NORMAL_ANGLE_PID_TURN_DEADZONE_DEFAULT           (0.20f)
#define NORMAL_ANGLE_PID_TURN_FINE_KP_DEFAULT            (0.33f)
#define NORMAL_ANGLE_PID_TURN_FINE_KI_DEFAULT            (0.0025f)
#define NORMAL_ANGLE_PID_TURN_FINE_KD_DEFAULT            (0.32f)
#define NORMAL_ANGLE_PID_TURN_FINE_MAXI_DEFAULT          (1.0f)
#define NORMAL_ANGLE_PID_TURN_FINE_MAXO_DEFAULT          (7.0f)
/* TURN 动作执行期最大角速度安全限幅 (rad/s)，此前硬编码于 motion_model.h。 */
#define NORMAL_ANGLE_PID_TURN_RUNTIME_MAXO_DEFAULT       (5.0f)

/* Position loop defaults. NORMAL_POS_KP aligned to DUCT. */
#define NORMAL_POS_KP_DEFAULT                            (-0.35f)
#define NORMAL_POS_KD_DEFAULT                            (-0.06f)
#define NORMAL_POS_KD_SHORT_DEFAULT                      (-0.01f)
/* [overshoot 2026-08-10] 死区 0.707 -> 0.35 (用户给定值, ❗EXCEPTION❗)：
 *   配合 POS_OVERSHOOT_CM (当前 == POS_TOLERANCE) 让落点 = 目标+POS_OVERSHOOT_CM±POS_TOLERANCE
 *   = [目标, 目标+2×POS_OVERSHOOT_CM]，必然穿越原目标。
 *   历史 0.707 是为防到位震荡 (P0-fix-1)；缩小后需板测确认不震荡。 */
#define NORMAL_POS_DEADBAND_CM_NORMAL_DEFAULT            (0.35f)
#define NORMAL_POS_DEADBAND_CM_LONG_DEFAULT              (0.35f)
#define NORMAL_POS_DEADBAND_CM_SHORT_DEFAULT             (0.35f)
/* [overshoot 2026-08-10] 到位穿越过冲 + 末端最小推进 (NORMAL 档, 数值唯一入口)。
 *   POS_OVERSHOOT_CM: 平移闭环目标沿方向偏移量 (配合死区=POS_TOLERANCE 保证穿越原目标);
 *   POS_MIN_PUSH_CMPS: 位置环死区外末端最小推进速度 (当前速度环无 static FF 补偿);
 *   TURN_OVERSHOOT_DEG: 旋转目标角沿旋转方向多转量;
 *   TURN_ARRIVAL_THRESHOLD_DEG: 旋转到位阈值 (落点 = 目标+TURN_OVERSHOOT_DEG±本值);
 *   TURN_MIN_ANG_SPEED_RADPS: 旋转死区内最小角速度推进。
 *   对应总开关见 project_compile_switches.h (POS_MIN_PUSH_ENABLED / TURN_MIN_ANG_SPEED_ENABLED /
 *   MOVE_ARRIVE_OVERSHOOT_ENABLED)。 */
#define NORMAL_POS_OVERSHOOT_CM_DEFAULT                  (0.35f)  /* 平移闭环目标沿方向偏移量(cm): 保证穿越原目标, 落点=目标+本值±POS_TOLERANCE; 需 ≥ 死区才能保证不欠冲 */
#define NORMAL_POS_MIN_PUSH_CMPS_DEFAULT                 (0.3f)   /* 位置环死区外末端最小推进(cm/s): 避免 err小→v小→轮子推不动→迟迟不到位; [2026-08-10 板测❗EXCEPTION❗] 1.0→0.3 消除到位前~1cm 往返震荡(原 1.0 clamp 冲进 0.35 死区过冲); 需板测确认 0.3 仍能推动轮子 */
#define NORMAL_TURN_OVERSHOOT_DEG_DEFAULT                (0.05f)  /* 旋转目标角沿旋转方向多转量(°): 保证过转, 落点=目标+本值±TURN_ARRIVAL_THRESHOLD_DEG */
#define NORMAL_TURN_ARRIVAL_THRESHOLD_DEG_DEFAULT        (0.05f)  /* 旋转到位阈值(°): 原 0.1 缩严到 0.05(提高精度, ❗EXCEPTION❗), 角度环 Fine PID 需收敛到本值 */
#define NORMAL_TURN_MIN_ANG_SPEED_RADPS_DEFAULT          (0.05f)  /* 旋转死区内最小角速度推进(rad/s): 修复"死区0.2°>到位阈值0.05°"卡死盲区; 板测调(太小推不动/太大过冲) */
#define NORMAL_POS_TAPER_DIST_1_DEFAULT                  (6.0f)
#define NORMAL_POS_TAPER_DIST_2_DEFAULT                  (3.0f)
#define NORMAL_POS_TAPER_DIST_3_DEFAULT                  (1.5f)
#define NORMAL_POS_KP_TAPER_SCALE_1_DEFAULT              (1.0f)
#define NORMAL_POS_KP_TAPER_SCALE_2_DEFAULT              (1.0f)
#define NORMAL_POS_KP_TAPER_SCALE_3_DEFAULT              (1.0f)
#define NORMAL_POS_KD_TAPER_SCALE_1_DEFAULT              (1.0f)
#define NORMAL_POS_KD_TAPER_SCALE_2_DEFAULT              (1.0f)
#define NORMAL_POS_KD_TAPER_SCALE_3_DEFAULT              (1.0f)

/* Motion ramp and braking defaults. */
#define NORMAL_MAX_ACC_LINEAR_DEFAULT                    (15.0f)
#define NORMAL_MAX_ACC_ANGULAR_DEFAULT                   (8.0f)
#define NORMAL_BRAKE_ACC_BOOST_LINEAR_DEFAULT            (1.0f)
#define NORMAL_BRAKE_ACC_BOOST_ANGULAR_DEFAULT           (1.5f)

/* Motion profile grid: NORMAL/LONG/SHORT x FWD_BACK/LATERAL. */
#define NORMAL_MOTION_PROFILE_GRID_INITIALIZER                           \
{                                                                       \
    { {2.3f, 5.5f, 3.5f, 0.0f, JERK_ACC(2.3f, 5.5f), 1.5*JERK_DEC(2.3f, 3.5f)}, \
      {2.2f, 4.0f, 3.0f, 0.0f, JERK_ACC(2.2f, 4.0f), 1.0*JERK_DEC(2.2f, 3.0f)} },  /* NORMAL: FWD_BACK, LATERAL */ \
    { {2.3f, 5.0f, 3.5f, 0.0f, JERK_ACC(2.3f, 5.0f), 1.5*JERK_DEC(2.3f, 3.5f)}, \
      {2.2f, 4.0f, 3.0f, 0.0f, JERK_ACC(2.2f, 4.0f), 1.0*JERK_DEC(2.2f, 3.0f)} },  /* LONG: FWD_BACK, LATERAL */ \
    { {1.0f, 5.0f, 3.5f, 0.0f, JERK_ACC(1.0f, 5.0f), 1.5*JERK_DEC(1.0f, 3.5f)}, \
      {1.0f, 4.0f, 3.0f, 0.0f, JERK_ACC(1.0f, 4.0f), 1.0*JERK_DEC(1.0f, 3.0f)} }   /* SHORT: FWD_BACK, LATERAL */ \
}

/* Four-direction x four-wheel speed PID defaults. */
/* [2026-08-12] 速度环 PID 参数表: 行=方向档 (FWD/BACK/LEFT/RIGHT, SPEED_PID_DIR_* 0..3),
 *   列=轮 (LF/RF/LB/RB, 与 speed_control.c wheels[4] 顺序一致).
 *   每轮元组 {kp, ki, kd, max_out}; 当前四轮同参, 可逐轮差异化补偿轮间不对称. */
#define NORMAL_SPEED_PID_PARAMS_INITIALIZER                              \
{                                                                       \
    { {8.07f, 1.53f, 0.0f, 8000.0f}, {8.07f, 1.53f, 0.0f, 8000.0f}, \
      {8.07f, 1.53f, 0.0f, 8000.0f}, {6.57f, 1.53f, 0.0f, 8000.0f} },  /* FWD:  LF, RF, LB, RB */ \
    { {8.07f, 1.53f, 0.0f, 8000.0f}, {8.07f, 1.53f, 0.0f, 8000.0f}, \
      {8.07f, 1.53f, 0.0f, 8000.0f}, {6.57f, 1.53f, 0.0f, 8000.0f} },  /* BACK: LF, RF, LB, RB */ \
    { {8.07f, 1.53f, 0.0f, 8000.0f}, {8.07f, 1.53f, 0.0f, 8000.0f}, \
      {8.07f, 1.53f, 0.0f, 8000.0f}, {6.57f, 1.53f, 0.0f, 8000.0f} },  /* LEFT: LF, RF, LB, RB */ \
    { {8.07f, 1.53f, 0.0f, 8000.0f}, {8.07f, 1.53f, 0.0f, 8000.0f}, \
      {8.07f, 1.53f, 0.0f, 8000.0f}, {6.57f, 1.53f, 0.0f, 8000.0f} }   /* RIGHT: LF, RF, LB, RB */ \
}

#define NORMAL_SPEED_FF_GAIN_DEFAULT                    (0.5f)
#define NORMAL_SPEED_CC_GAIN_DEFAULT                    (0.0f)
/* [2026-08-12] 轮间设定值偏置表: 行=方向档 (FWD/BACK/LEFT/RIGHT, SPEED_PID_DIR_* 0..3),
 *   列=轮 (LF/RF/LB/RB, 与 speed_control.c wheels[4] 顺序一致), 单位 脉冲/5ms.
 *   正偏置 = 该轮沿当前目标转向多给速度 (bias>0 目标幅值增大); 全 0 = 关闭. */
#define NORMAL_SPEED_SETPOINT_BIAS_INITIALIZER                           \
{                                                                       \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* FWD:  LF, RF, LB, RB */             \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* BACK: LF, RF, LB, RB */             \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* LEFT: LF, RF, LB, RB */             \
    {0.0f, 0.0f, 0.0f, 0.0f}   /* RIGHT: LF, RF, LB, RB */            \
}

/* [2026-08-12] 静摩擦 PWM 前馈表: 行=方向档 (FWD/BACK/LEFT/RIGHT, SPEED_PID_DIR_* 0..3),
 *   列=轮 (LF/RF/LB/RB, 与 speed_control.c wheels[4] 顺序一致).
 *   每项为非负 PWM 幅值, 实际正负由该轮 ref_target 决定; 全 0 = 关闭.
 *   注入点: 增量 PID 输出之后、电机 PWM 之前 (speed_control.c [speed-static-ff]). */
#define NORMAL_SPEED_STATIC_FF_PWM_INITIALIZER                           \
{                                                                       \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* FWD:  LF, RF, LB, RB */          \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* BACK: LF, RF, LB, RB */          \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* LEFT: LF, RF, LB, RB */          \
    {0.0f, 0.0f, 0.0f, 0.0f}   /* RIGHT: LF, RF, LB, RB */         \
}

#define NORMAL_SPEED_STATIC_FF_HOLD_ENTER_DEG_DEFAULT   (0.0f)
#define NORMAL_SPEED_STATIC_FF_HOLD_EXIT_DEG_DEFAULT    (0.0f)

/* ========================================================================== */
/* DUCT firmware defaults                                                     */
/* ========================================================================== */

/* Body straight-bias, degrees. */
#define DUCT_BODY_STRAIGHT_FWD_BIAS_DEG                 (0.0f)
#define DUCT_BODY_STRAIGHT_BACK_BIAS_DEG                (0.0f)
#define DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG                (0.7f)//    负值是促使向车头偏
#define DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG               (0.5f)//    负值是促使向车尾偏

/* Body direction correction. */
#define DUCT_BODY_FWD_CORRECTION                         (0.9748755075)
#define DUCT_BODY_BACK_CORRECTION                        (0.97482425)
#define DUCT_BODY_LEFT_CORRECTION                        (0.879745753361347)//小车向自身左侧移动
#define DUCT_BODY_RIGHT_CORRECTION                       (0.873898909439345)

/* HOLD angle loop defaults. */
#define DUCT_ANGLE_PID_HOLD_KP_DEFAULT                   (0.875f)
#define DUCT_ANGLE_PID_HOLD_KI_DEFAULT                   (0.0f)
#define DUCT_ANGLE_PID_HOLD_KD_DEFAULT                   (1.45f)
#define DUCT_ANGLE_PID_HOLD_MAXI_DEFAULT                 (0.0f)
#define DUCT_ANGLE_PID_HOLD_MAXO_DEFAULT                 (5.0f)
#define DUCT_ANGLE_PID_HOLD_DEADZONE_DEFAULT             (0.0f)

/* TURN angle loop defaults. */
#define DUCT_ANGLE_PID_TURN_KP_DEFAULT                   (0.205f)
#define DUCT_ANGLE_PID_TURN_KI_DEFAULT                   (0.0f)
#define DUCT_ANGLE_PID_TURN_KD_DEFAULT                   (0.20f)
#define DUCT_ANGLE_PID_TURN_MAXI_DEFAULT                 (0.0f)
#define DUCT_ANGLE_PID_TURN_MAXO_DEFAULT                 (15.0f)
#define DUCT_ANGLE_PID_TURN_DEADZONE_DEFAULT             (0.20f)
#define DUCT_ANGLE_PID_TURN_FINE_KP_DEFAULT              (0.33f)
#define DUCT_ANGLE_PID_TURN_FINE_KI_DEFAULT              (0.0025f)
#define DUCT_ANGLE_PID_TURN_FINE_KD_DEFAULT              (0.32f)
#define DUCT_ANGLE_PID_TURN_FINE_MAXI_DEFAULT            (1.0f)
#define DUCT_ANGLE_PID_TURN_FINE_MAXO_DEFAULT            (7.0f)
/* TURN 动作执行期最大角速度安全限幅 (rad/s)，此前硬编码于 motion_model.h。 */
#define DUCT_ANGLE_PID_TURN_RUNTIME_MAXO_DEFAULT         (5.0f)

/* Position loop defaults. */
#define DUCT_POS_KP_DEFAULT                              (-0.35f)
#define DUCT_POS_KD_DEFAULT                              (-0.06f)
#define DUCT_POS_KD_SHORT_DEFAULT                        (-0.01f)
/* [overshoot 2026-08-10] 死区 0.707 -> 0.35 (用户给定值, ❗EXCEPTION❗)，见 NORMAL 同注释。 */
#define DUCT_POS_DEADBAND_CM_NORMAL_DEFAULT              (0.35f)
#define DUCT_POS_DEADBAND_CM_LONG_DEFAULT                (0.35f)
#define DUCT_POS_DEADBAND_CM_SHORT_DEFAULT               (0.35f)
/* [overshoot 2026-08-10] 到位穿越过冲 + 末端最小推进 (DUCT 档, 数值唯一入口)，见 NORMAL 同注释。 */
#define DUCT_POS_OVERSHOOT_CM_DEFAULT                    (0.35f)  /* 平移闭环目标沿方向偏移量(cm): 保证穿越原目标, 落点=目标+本值±POS_TOLERANCE; 需 ≥ 死区才能保证不欠冲 */
#define DUCT_POS_MIN_PUSH_CMPS_DEFAULT                   (0.3f)   /* 位置环死区外末端最小推进(cm/s): 避免 err小→v小→轮子推不动→迟迟不到位; [2026-08-10 板测❗EXCEPTION❗] 1.0→0.3 消除到位前~1cm 往返震荡(原 1.0 clamp 冲进 0.35 死区过冲); 需板测确认 0.3 仍能推动轮子 */
#define DUCT_TURN_OVERSHOOT_DEG_DEFAULT                  (0.05f)  /* 旋转目标角沿旋转方向多转量(°): 保证过转, 落点=目标+本值±TURN_ARRIVAL_THRESHOLD_DEG */
#define DUCT_TURN_ARRIVAL_THRESHOLD_DEG_DEFAULT          (0.05f)  /* 旋转到位阈值(°): 原 0.1 缩严到 0.05(提高精度, ❗EXCEPTION❗), 角度环 Fine PID 需收敛到本值 */
#define DUCT_TURN_MIN_ANG_SPEED_RADPS_DEFAULT            (0.05f)  /* 旋转死区内最小角速度推进(rad/s): 修复"死区0.2°>到位阈值0.05°"卡死盲区; 板测调(太小推不动/太大过冲) */
#define DUCT_POS_TAPER_DIST_1_DEFAULT                    (6.0f)
#define DUCT_POS_TAPER_DIST_2_DEFAULT                    (3.0f)
#define DUCT_POS_TAPER_DIST_3_DEFAULT                    (1.5f)
#define DUCT_POS_KP_TAPER_SCALE_1_DEFAULT                (1.0f)
#define DUCT_POS_KP_TAPER_SCALE_2_DEFAULT                (1.0f)
#define DUCT_POS_KP_TAPER_SCALE_3_DEFAULT                (1.0f)
#define DUCT_POS_KD_TAPER_SCALE_1_DEFAULT                (1.0f)
#define DUCT_POS_KD_TAPER_SCALE_2_DEFAULT                (1.0f)
#define DUCT_POS_KD_TAPER_SCALE_3_DEFAULT                (1.0f)

/* Motion ramp and braking defaults. */
#define DUCT_MAX_ACC_LINEAR_DEFAULT                      (15.0f)
#define DUCT_MAX_ACC_ANGULAR_DEFAULT                     (8.0f)
#define DUCT_BRAKE_ACC_BOOST_LINEAR_DEFAULT              (1.0f)
#define DUCT_BRAKE_ACC_BOOST_ANGULAR_DEFAULT             (1.5f)

/* [2026-08-12] DUCT 运动 profile 网格: 行=[bucket][direction], 每行两格 (FWD_BACK / LATERAL).
 *   索引: [bucket][direction] = [NORMAL/LONG/SHORT][FWD_BACK/LATERAL]
 *         (bucket 用 MOTION_BUCKET_*, direction 用 profile 2 向, 见 motion_model.h).
 *   每格字段 {v_max, a_acc, a_dec, min_profile_distance, j_acc, j_dec}:
 *         v_max                  巡航速度上限 (m/s)
 *         a_acc                  起步峰值加速度 (m/s²)
 *         a_dec                  末端峰值减速度 (m/s²)
 *         min_profile_distance   启用 S 曲线起步约束的最小段长 (cm); 0 = 恒启用
 *         j_acc / j_dec          起步/末端 jerk (m/s³), 由 JERK_ACC/JERK_DEC 宏
 *                                按 a²/v_max 自动推导; 纵向 (FWD_BACK) 额外 ×1.5
 *                                增强末端制动 jerk, 横向 (LATERAL) ×1.0 保持默认.
 *   消费: pick_profile_cfg_grid(bucket, direction) 锁存 cell 指针, 供
 *         move_to_position_internal 生成 MotionSCurvePlan (见 motion_model.c
 *         [6档-profile] 注释). PWA combo 27/28/29 可分别调 NORMAL/LONG/SHORT 两轴 jerk. */
#define DUCT_MOTION_PROFILE_GRID_INITIALIZER                             \
{                                                                       \
    { {2.3f, 5.5f, 3.5f, 0.0f, JERK_ACC(2.3f, 5.5f), 1.5*JERK_DEC(2.3f, 3.5f)}, \
      {2.2f, 4.0f, 3.0f, 0.0f, JERK_ACC(2.2f, 4.0f), 1.0*JERK_DEC(2.2f, 3.0f)} },  /* NORMAL: FWD_BACK, LATERAL */ \
    { {2.3f, 5.0f, 3.5f, 0.0f, JERK_ACC(2.3f, 5.0f), 1.5*JERK_DEC(2.3f, 3.5f)}, \
      {2.2f, 4.0f, 3.0f, 0.0f, JERK_ACC(2.2f, 4.0f), 1.0*JERK_DEC(2.2f, 3.0f)} },  /* LONG: FWD_BACK, LATERAL */ \
    { {1.0f, 5.0f, 3.5f, 0.0f, JERK_ACC(1.0f, 5.0f), 1.5*JERK_DEC(1.0f, 3.5f)}, \
      {1.0f, 4.0f, 3.0f, 0.0f, JERK_ACC(1.0f, 4.0f), 1.0*JERK_DEC(1.0f, 3.0f)} }   /* SHORT: FWD_BACK, LATERAL */ \
}

/* Four-direction x four-wheel speed PID defaults. */
/* [2026-08-12] 速度环 PID 参数表: 行=方向档 (FWD/BACK/LEFT/RIGHT, SPEED_PID_DIR_* 0..3),
 *   列=轮 (LF/RF/LB/RB, 与 speed_control.c wheels[4] 顺序一致).
 *   每轮元组 {kp, ki, kd, max_out}; 当前四轮同参, 可逐轮差异化补偿轮间不对称. */
#define DUCT_SPEED_PID_PARAMS_INITIALIZER                                \
{                                                                       \
    { {8.07f, 1.53f, 0.0f, 8000.0f}, {8.07f, 1.53f, 0.0f, 8000.0f}, \
      {8.07f, 1.53f, 0.0f, 8000.0f}, {6.57f, 1.53f, 0.0f, 8000.0f} },  /* FWD:  LF, RF, LB, RB */ \
    { {8.07f, 1.53f, 0.0f, 8000.0f}, {8.07f, 1.53f, 0.0f, 8000.0f}, \
      {8.07f, 1.53f, 0.0f, 8000.0f}, {6.57f, 1.53f, 0.0f, 8000.0f} },  /* BACK: LF, RF, LB, RB */ \
    { {8.07f, 1.53f, 0.0f, 8000.0f}, {8.07f, 1.53f, 0.0f, 8000.0f}, \
      {8.07f, 1.53f, 0.0f, 8000.0f}, {6.57f, 1.53f, 0.0f, 8000.0f} },  /* LEFT: LF, RF, LB, RB */ \
    { {8.07f, 1.53f, 0.0f, 8000.0f}, {8.07f, 1.53f, 0.0f, 8000.0f}, \
      {8.07f, 1.53f, 0.0f, 8000.0f}, {6.57f, 1.53f, 0.0f, 8000.0f} }   /* RIGHT: LF, RF, LB, RB */ \
}

#define DUCT_SPEED_FF_GAIN_DEFAULT                      (0.5f)
#define DUCT_SPEED_CC_GAIN_DEFAULT                      (0.0f)
/* [2026-08-12] 轮间设定值偏置表: 行=方向档 (FWD/BACK/LEFT/RIGHT, SPEED_PID_DIR_* 0..3),
 *   列=轮 (LF/RF/LB/RB, 与 speed_control.c wheels[4] 顺序一致), 单位 脉冲/5ms.
 *   正偏置 = 该轮沿当前目标转向多给速度 (bias>0 目标幅值增大); 全 0 = 关闭.
 *   注入符号/三重门见 speed_control.c [speed-bias-4way] 顶部宏注释. */
#define DUCT_SPEED_SETPOINT_BIAS_INITIALIZER                             \
{                                                                       \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* FWD:  LF, RF, LB, RB */             \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* BACK: LF, RF, LB, RB */             \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* LEFT: LF, RF, LB, RB */             \
    {0.0f, 0.0f, 0.0f, 0.0f}   /* RIGHT: LF, RF, LB, RB */            \
}

/* [2026-08-12] 静摩擦 PWM 前馈表: 行=方向档 (FWD/BACK/LEFT/RIGHT, SPEED_PID_DIR_* 0..3),
 *   列=轮 (LF/RF/LB/RB, 与 speed_control.c wheels[4] 顺序一致).
 *   每项为非负 PWM 幅值, 实际正负由该轮 ref_target 决定; 全 0 = 关闭.
 *   注入点: 增量 PID 输出之后、电机 PWM 之前 (speed_control.c [speed-static-ff]). */
#define DUCT_SPEED_STATIC_FF_PWM_INITIALIZER                             \
{                                                                       \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* FWD:  LF, RF, LB, RB */          \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* BACK: LF, RF, LB, RB */          \
    {0.0f, 0.0f, 0.0f, 0.0f},  /* LEFT: LF, RF, LB, RB */          \
    {0.0f, 0.0f, 0.0f, 0.0f}   /* RIGHT: LF, RF, LB, RB */         \
}

#define DUCT_SPEED_STATIC_FF_HOLD_ENTER_DEG_DEFAULT     (0.0f)
#define DUCT_SPEED_STATIC_FF_HOLD_EXIT_DEG_DEFAULT      (0.0f)

/* Legacy NORMAL names remain aliases so existing non-active references keep
 * their exact behavior while every numeric value stays in this file. */
#define BODY_STRAIGHT_FWD_BIAS_DEG              NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG
#define BODY_STRAIGHT_BACK_BIAS_DEG             NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG
#define BODY_STRAIGHT_LEFT_BIAS_DEG             NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG
#define BODY_STRAIGHT_RIGHT_BIAS_DEG            NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG
#define BODY_FWD_CORRECTION                      NORMAL_BODY_FWD_CORRECTION
#define BODY_BACK_CORRECTION                     NORMAL_BODY_BACK_CORRECTION
#define BODY_LEFT_CORRECTION                     NORMAL_BODY_LEFT_CORRECTION
#define BODY_RIGHT_CORRECTION                    NORMAL_BODY_RIGHT_CORRECTION
#define ANGLE_PID_HOLD_KP_DEFAULT                NORMAL_ANGLE_PID_HOLD_KP_DEFAULT
#define ANGLE_PID_HOLD_KI_DEFAULT                NORMAL_ANGLE_PID_HOLD_KI_DEFAULT
#define ANGLE_PID_HOLD_KD_DEFAULT                NORMAL_ANGLE_PID_HOLD_KD_DEFAULT
#define ANGLE_PID_HOLD_MAXI_DEFAULT              NORMAL_ANGLE_PID_HOLD_MAXI_DEFAULT
#define ANGLE_PID_HOLD_MAXO_DEFAULT              NORMAL_ANGLE_PID_HOLD_MAXO_DEFAULT
#define ANGLE_PID_HOLD_DEADZONE_DEFAULT          NORMAL_ANGLE_PID_HOLD_DEADZONE_DEFAULT
#define ANGLE_PID_TURN_KP_DEFAULT                NORMAL_ANGLE_PID_TURN_KP_DEFAULT
#define ANGLE_PID_TURN_KI_DEFAULT                NORMAL_ANGLE_PID_TURN_KI_DEFAULT
#define ANGLE_PID_TURN_KD_DEFAULT                NORMAL_ANGLE_PID_TURN_KD_DEFAULT
#define ANGLE_PID_TURN_MAXI_DEFAULT              NORMAL_ANGLE_PID_TURN_MAXI_DEFAULT
#define ANGLE_PID_TURN_MAXO_DEFAULT              NORMAL_ANGLE_PID_TURN_MAXO_DEFAULT
#define ANGLE_PID_TURN_DEADZONE_DEFAULT          NORMAL_ANGLE_PID_TURN_DEADZONE_DEFAULT
#define ANGLE_PID_TURN_FINE_KP_DEFAULT           NORMAL_ANGLE_PID_TURN_FINE_KP_DEFAULT
#define ANGLE_PID_TURN_FINE_KI_DEFAULT           NORMAL_ANGLE_PID_TURN_FINE_KI_DEFAULT
#define ANGLE_PID_TURN_FINE_KD_DEFAULT           NORMAL_ANGLE_PID_TURN_FINE_KD_DEFAULT
#define ANGLE_PID_TURN_FINE_MAXI_DEFAULT         NORMAL_ANGLE_PID_TURN_FINE_MAXI_DEFAULT
#define ANGLE_PID_TURN_FINE_MAXO_DEFAULT         NORMAL_ANGLE_PID_TURN_FINE_MAXO_DEFAULT
#define POS_KP                                   NORMAL_POS_KP_DEFAULT
#define POS_KD                                   NORMAL_POS_KD_DEFAULT
#define POS_KD_SHORT                             NORMAL_POS_KD_SHORT_DEFAULT
#define POS_DEADBAND_CM_NORMAL                   NORMAL_POS_DEADBAND_CM_NORMAL_DEFAULT
#define POS_DEADBAND_CM_LONG                     NORMAL_POS_DEADBAND_CM_LONG_DEFAULT
#define POS_DEADBAND_CM_SHORT                    NORMAL_POS_DEADBAND_CM_SHORT_DEFAULT
#define POS_KP_TAPER_DIST_1                      NORMAL_POS_TAPER_DIST_1_DEFAULT
#define POS_KP_TAPER_DIST_2                      NORMAL_POS_TAPER_DIST_2_DEFAULT
#define POS_KP_TAPER_DIST_3                      NORMAL_POS_TAPER_DIST_3_DEFAULT
#define POS_KP_TAPER_SCALE_1                     NORMAL_POS_KP_TAPER_SCALE_1_DEFAULT
#define POS_KP_TAPER_SCALE_2                     NORMAL_POS_KP_TAPER_SCALE_2_DEFAULT
#define POS_KP_TAPER_SCALE_3                     NORMAL_POS_KP_TAPER_SCALE_3_DEFAULT
#define POS_KD_TAPER_SCALE_1                     NORMAL_POS_KD_TAPER_SCALE_1_DEFAULT
#define POS_KD_TAPER_SCALE_2                     NORMAL_POS_KD_TAPER_SCALE_2_DEFAULT
#define POS_KD_TAPER_SCALE_3                     NORMAL_POS_KD_TAPER_SCALE_3_DEFAULT
#define MAX_ACC_LINEAR                           NORMAL_MAX_ACC_LINEAR_DEFAULT
#define MAX_ACC_ANGULAR                          NORMAL_MAX_ACC_ANGULAR_DEFAULT
#define BRAKE_ACC_BOOST_LINEAR                   NORMAL_BRAKE_ACC_BOOST_LINEAR_DEFAULT
#define BRAKE_ACC_BOOST_ANGULAR                  NORMAL_BRAKE_ACC_BOOST_ANGULAR_DEFAULT

/* Compile-time active aliases. Do not tune values in this selector block. */
#if MOTION_PARAMETER_VARIANT == MOTION_PARAMETER_VARIANT_DUCT
#define MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG       DUCT_BODY_STRAIGHT_FWD_BIAS_DEG
#define MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG      DUCT_BODY_STRAIGHT_BACK_BIAS_DEG
#define MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG      DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG
#define MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG     DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG
#define MOTION_ACTIVE_BODY_FWD_CORRECTION               DUCT_BODY_FWD_CORRECTION
#define MOTION_ACTIVE_BODY_BACK_CORRECTION              DUCT_BODY_BACK_CORRECTION
#define MOTION_ACTIVE_BODY_LEFT_CORRECTION              DUCT_BODY_LEFT_CORRECTION
#define MOTION_ACTIVE_BODY_RIGHT_CORRECTION             DUCT_BODY_RIGHT_CORRECTION
#define MOTION_ACTIVE_ANGLE_PID_HOLD_KP                 DUCT_ANGLE_PID_HOLD_KP_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_KI                 DUCT_ANGLE_PID_HOLD_KI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_KD                 DUCT_ANGLE_PID_HOLD_KD_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_MAXI               DUCT_ANGLE_PID_HOLD_MAXI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_MAXO               DUCT_ANGLE_PID_HOLD_MAXO_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_DEADZONE           DUCT_ANGLE_PID_HOLD_DEADZONE_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_KP                 DUCT_ANGLE_PID_TURN_KP_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_KI                 DUCT_ANGLE_PID_TURN_KI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_KD                 DUCT_ANGLE_PID_TURN_KD_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_MAXI               DUCT_ANGLE_PID_TURN_MAXI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_MAXO               DUCT_ANGLE_PID_TURN_MAXO_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_DEADZONE           DUCT_ANGLE_PID_TURN_DEADZONE_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_KP                 DUCT_ANGLE_PID_TURN_FINE_KP_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_KI                 DUCT_ANGLE_PID_TURN_FINE_KI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_KD                 DUCT_ANGLE_PID_TURN_FINE_KD_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_MAXI               DUCT_ANGLE_PID_TURN_FINE_MAXI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_MAXO               DUCT_ANGLE_PID_TURN_FINE_MAXO_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_RUNTIME_MAXO       DUCT_ANGLE_PID_TURN_RUNTIME_MAXO_DEFAULT
#define MOTION_ACTIVE_POS_KP                            DUCT_POS_KP_DEFAULT
#define MOTION_ACTIVE_POS_KD                            DUCT_POS_KD_DEFAULT
#define MOTION_ACTIVE_POS_KD_SHORT                      DUCT_POS_KD_SHORT_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_NORMAL               DUCT_POS_DEADBAND_CM_NORMAL_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_LONG                 DUCT_POS_DEADBAND_CM_LONG_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_SHORT                DUCT_POS_DEADBAND_CM_SHORT_DEFAULT
#define MOTION_ACTIVE_POS_OVERSHOOT_CM                  DUCT_POS_OVERSHOOT_CM_DEFAULT
#define MOTION_ACTIVE_POS_MIN_PUSH_CMPS                 DUCT_POS_MIN_PUSH_CMPS_DEFAULT
#define MOTION_ACTIVE_TURN_OVERSHOOT_DEG                DUCT_TURN_OVERSHOOT_DEG_DEFAULT
#define MOTION_ACTIVE_TURN_ARRIVAL_THRESHOLD_DEG        DUCT_TURN_ARRIVAL_THRESHOLD_DEG_DEFAULT
#define MOTION_ACTIVE_TURN_MIN_ANG_SPEED_RADPS          DUCT_TURN_MIN_ANG_SPEED_RADPS_DEFAULT
#define MOTION_ACTIVE_POS_TAPER_DIST_1                  DUCT_POS_TAPER_DIST_1_DEFAULT
#define MOTION_ACTIVE_POS_TAPER_DIST_2                  DUCT_POS_TAPER_DIST_2_DEFAULT
#define MOTION_ACTIVE_POS_TAPER_DIST_3                  DUCT_POS_TAPER_DIST_3_DEFAULT
#define MOTION_ACTIVE_POS_KP_SCALE_1                    DUCT_POS_KP_TAPER_SCALE_1_DEFAULT
#define MOTION_ACTIVE_POS_KP_SCALE_2                    DUCT_POS_KP_TAPER_SCALE_2_DEFAULT
#define MOTION_ACTIVE_POS_KP_SCALE_3                    DUCT_POS_KP_TAPER_SCALE_3_DEFAULT
#define MOTION_ACTIVE_POS_KD_SCALE_1                    DUCT_POS_KD_TAPER_SCALE_1_DEFAULT
#define MOTION_ACTIVE_POS_KD_SCALE_2                    DUCT_POS_KD_TAPER_SCALE_2_DEFAULT
#define MOTION_ACTIVE_POS_KD_SCALE_3                    DUCT_POS_KD_TAPER_SCALE_3_DEFAULT
#define MOTION_ACTIVE_MAX_ACC_LINEAR                    DUCT_MAX_ACC_LINEAR_DEFAULT
#define MOTION_ACTIVE_MAX_ACC_ANGULAR                   DUCT_MAX_ACC_ANGULAR_DEFAULT
#define MOTION_ACTIVE_BRAKE_BOOST_LINEAR                DUCT_BRAKE_ACC_BOOST_LINEAR_DEFAULT
#define MOTION_ACTIVE_BRAKE_BOOST_ANGULAR               DUCT_BRAKE_ACC_BOOST_ANGULAR_DEFAULT
#define MOTION_ACTIVE_PROFILE_GRID_INITIALIZER          DUCT_MOTION_PROFILE_GRID_INITIALIZER
#define MOTION_ACTIVE_SPEED_PID_PARAMS_INITIALIZER      DUCT_SPEED_PID_PARAMS_INITIALIZER
#define MOTION_ACTIVE_SPEED_FF_GAIN                     DUCT_SPEED_FF_GAIN_DEFAULT
#define MOTION_ACTIVE_SPEED_CC_GAIN                     DUCT_SPEED_CC_GAIN_DEFAULT
#define MOTION_ACTIVE_SPEED_SETPOINT_BIAS_INITIALIZER   DUCT_SPEED_SETPOINT_BIAS_INITIALIZER
#define MOTION_ACTIVE_SPEED_STATIC_FF_PWM_INITIALIZER   DUCT_SPEED_STATIC_FF_PWM_INITIALIZER
#define MOTION_ACTIVE_SPEED_STATIC_FF_HOLD_ENTER_DEG    DUCT_SPEED_STATIC_FF_HOLD_ENTER_DEG_DEFAULT
#define MOTION_ACTIVE_SPEED_STATIC_FF_HOLD_EXIT_DEG     DUCT_SPEED_STATIC_FF_HOLD_EXIT_DEG_DEFAULT
#else
#define MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG       NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG
#define MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG      NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG
#define MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG      NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG
#define MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG     NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG
#define MOTION_ACTIVE_BODY_FWD_CORRECTION               NORMAL_BODY_FWD_CORRECTION
#define MOTION_ACTIVE_BODY_BACK_CORRECTION              NORMAL_BODY_BACK_CORRECTION
#define MOTION_ACTIVE_BODY_LEFT_CORRECTION              NORMAL_BODY_LEFT_CORRECTION
#define MOTION_ACTIVE_BODY_RIGHT_CORRECTION             NORMAL_BODY_RIGHT_CORRECTION
#define MOTION_ACTIVE_ANGLE_PID_HOLD_KP                 NORMAL_ANGLE_PID_HOLD_KP_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_KI                 NORMAL_ANGLE_PID_HOLD_KI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_KD                 NORMAL_ANGLE_PID_HOLD_KD_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_MAXI               NORMAL_ANGLE_PID_HOLD_MAXI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_MAXO               NORMAL_ANGLE_PID_HOLD_MAXO_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_HOLD_DEADZONE           NORMAL_ANGLE_PID_HOLD_DEADZONE_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_KP                 NORMAL_ANGLE_PID_TURN_KP_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_KI                 NORMAL_ANGLE_PID_TURN_KI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_KD                 NORMAL_ANGLE_PID_TURN_KD_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_MAXI               NORMAL_ANGLE_PID_TURN_MAXI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_MAXO               NORMAL_ANGLE_PID_TURN_MAXO_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_DEADZONE           NORMAL_ANGLE_PID_TURN_DEADZONE_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_KP                 NORMAL_ANGLE_PID_TURN_FINE_KP_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_KI                 NORMAL_ANGLE_PID_TURN_FINE_KI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_KD                 NORMAL_ANGLE_PID_TURN_FINE_KD_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_MAXI               NORMAL_ANGLE_PID_TURN_FINE_MAXI_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_FINE_MAXO               NORMAL_ANGLE_PID_TURN_FINE_MAXO_DEFAULT
#define MOTION_ACTIVE_ANGLE_PID_TURN_RUNTIME_MAXO       NORMAL_ANGLE_PID_TURN_RUNTIME_MAXO_DEFAULT
#define MOTION_ACTIVE_POS_KP                            NORMAL_POS_KP_DEFAULT
#define MOTION_ACTIVE_POS_KD                            NORMAL_POS_KD_DEFAULT
#define MOTION_ACTIVE_POS_KD_SHORT                      NORMAL_POS_KD_SHORT_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_NORMAL               NORMAL_POS_DEADBAND_CM_NORMAL_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_LONG                 NORMAL_POS_DEADBAND_CM_LONG_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_SHORT                NORMAL_POS_DEADBAND_CM_SHORT_DEFAULT
#define MOTION_ACTIVE_POS_OVERSHOOT_CM                  NORMAL_POS_OVERSHOOT_CM_DEFAULT
#define MOTION_ACTIVE_POS_MIN_PUSH_CMPS                 NORMAL_POS_MIN_PUSH_CMPS_DEFAULT
#define MOTION_ACTIVE_TURN_OVERSHOOT_DEG                NORMAL_TURN_OVERSHOOT_DEG_DEFAULT
#define MOTION_ACTIVE_TURN_ARRIVAL_THRESHOLD_DEG        NORMAL_TURN_ARRIVAL_THRESHOLD_DEG_DEFAULT
#define MOTION_ACTIVE_TURN_MIN_ANG_SPEED_RADPS          NORMAL_TURN_MIN_ANG_SPEED_RADPS_DEFAULT
#define MOTION_ACTIVE_POS_TAPER_DIST_1                  NORMAL_POS_TAPER_DIST_1_DEFAULT
#define MOTION_ACTIVE_POS_TAPER_DIST_2                  NORMAL_POS_TAPER_DIST_2_DEFAULT
#define MOTION_ACTIVE_POS_TAPER_DIST_3                  NORMAL_POS_TAPER_DIST_3_DEFAULT
#define MOTION_ACTIVE_POS_KP_SCALE_1                    NORMAL_POS_KP_TAPER_SCALE_1_DEFAULT
#define MOTION_ACTIVE_POS_KP_SCALE_2                    NORMAL_POS_KP_TAPER_SCALE_2_DEFAULT
#define MOTION_ACTIVE_POS_KP_SCALE_3                    NORMAL_POS_KP_TAPER_SCALE_3_DEFAULT
#define MOTION_ACTIVE_POS_KD_SCALE_1                    NORMAL_POS_KD_TAPER_SCALE_1_DEFAULT
#define MOTION_ACTIVE_POS_KD_SCALE_2                    NORMAL_POS_KD_TAPER_SCALE_2_DEFAULT
#define MOTION_ACTIVE_POS_KD_SCALE_3                    NORMAL_POS_KD_TAPER_SCALE_3_DEFAULT
#define MOTION_ACTIVE_MAX_ACC_LINEAR                    NORMAL_MAX_ACC_LINEAR_DEFAULT
#define MOTION_ACTIVE_MAX_ACC_ANGULAR                   NORMAL_MAX_ACC_ANGULAR_DEFAULT
#define MOTION_ACTIVE_BRAKE_BOOST_LINEAR                NORMAL_BRAKE_ACC_BOOST_LINEAR_DEFAULT
#define MOTION_ACTIVE_BRAKE_BOOST_ANGULAR               NORMAL_BRAKE_ACC_BOOST_ANGULAR_DEFAULT
#define MOTION_ACTIVE_PROFILE_GRID_INITIALIZER          NORMAL_MOTION_PROFILE_GRID_INITIALIZER
#define MOTION_ACTIVE_SPEED_PID_PARAMS_INITIALIZER      NORMAL_SPEED_PID_PARAMS_INITIALIZER
#define MOTION_ACTIVE_SPEED_FF_GAIN                     NORMAL_SPEED_FF_GAIN_DEFAULT
#define MOTION_ACTIVE_SPEED_CC_GAIN                     NORMAL_SPEED_CC_GAIN_DEFAULT
#define MOTION_ACTIVE_SPEED_SETPOINT_BIAS_INITIALIZER   NORMAL_SPEED_SETPOINT_BIAS_INITIALIZER
#define MOTION_ACTIVE_SPEED_STATIC_FF_PWM_INITIALIZER   NORMAL_SPEED_STATIC_FF_PWM_INITIALIZER
#define MOTION_ACTIVE_SPEED_STATIC_FF_HOLD_ENTER_DEG    NORMAL_SPEED_STATIC_FF_HOLD_ENTER_DEG_DEFAULT
#define MOTION_ACTIVE_SPEED_STATIC_FF_HOLD_EXIT_DEG     NORMAL_SPEED_STATIC_FF_HOLD_EXIT_DEG_DEFAULT
#endif

/* [overshoot 2026-08-10] 短名兼容别名 → active value。
 *   数值唯一入口在上方 NORMAL/DUCT 分区；POS_TOLERANCE 语义 = 到位容差 = active NORMAL deadband。
 *   调参请改上方 NORMAL/DUCT 分区的 *_DEFAULT，本区只做映射。 */
#define POS_OVERSHOOT_CM              MOTION_ACTIVE_POS_OVERSHOOT_CM              /* 平移过冲偏移(cm): 定义见 *_POS_OVERSHOOT_CM_DEFAULT */
#define POS_TOLERANCE                 MOTION_ACTIVE_POS_DEADBAND_NORMAL           /* 到位容差(cm)=active NORMAL 死区: 定义见 *_POS_DEADBAND_CM_*_DEFAULT */
#define POS_MIN_PUSH_CMPS             MOTION_ACTIVE_POS_MIN_PUSH_CMPS             /* 移动末端最小推进(cm/s): 定义见 *_POS_MIN_PUSH_CMPS_DEFAULT */
#define TURN_OVERSHOOT_DEG            MOTION_ACTIVE_TURN_OVERSHOOT_DEG            /* 旋转过转偏移(°): 定义见 *_TURN_OVERSHOOT_DEG_DEFAULT */
#define TURN_ARRIVAL_THRESHOLD_DEG    MOTION_ACTIVE_TURN_ARRIVAL_THRESHOLD_DEG    /* 旋转到位阈值(°): 定义见 *_TURN_ARRIVAL_THRESHOLD_DEG_DEFAULT */
#define TURN_MIN_ANG_SPEED_RADPS      MOTION_ACTIVE_TURN_MIN_ANG_SPEED_RADPS      /* 旋转死区最小角速度推进(rad/s): 定义见 *_TURN_MIN_ANG_SPEED_RADPS_DEFAULT */

#endif /* _MOTION_PARAMETER_DEFAULTS_H_ */
