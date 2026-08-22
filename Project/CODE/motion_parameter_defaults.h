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
 *   segment:   SEG0, SEG1, SEG2 (speed PID / setpoint bias / static FF tables;
 *              same distance segmentation as body bias/correction, thresholds
 *              in motion_model.h BODY_COMP_SEGMENT_*)
 *   wheel:     LF, RF, LB, RB
 *   profile:   SEG0, SEG1, SEG2 x FWD_BACK, LATERAL (same distance
 *              segmentation as body bias/correction + speed PID tables)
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

/* Body straight-bias (degrees) + direction correction (ratio), per distance segment.
 *   SEG0 = 0-50cm, SEG1 = 50-100cm, SEG2 = >100cm (阈值见 motion_model.h)。
 *   三段数值各自独立，直接改本处字面数值即可。 */
#define NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG_SEG0           (0.0f)
#define NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG_SEG1           (0.0f)
#define NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG_SEG2           (0.0f)
#define NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG_SEG0          (0.0f)
#define NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG_SEG1          (0.0f)
#define NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG_SEG2          (0.0f)
#define NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG0          (0.0f)
#define NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG1          (0.0f)
#define NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG2          (0.0f)
#define NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG0         (0.0f)
#define NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG1         (0.0f)
#define NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG2         (0.0f)
#define NORMAL_BODY_FWD_CORRECTION_SEG0                  (0.968921489f)
#define NORMAL_BODY_FWD_CORRECTION_SEG1                  (0.968921489f)
#define NORMAL_BODY_FWD_CORRECTION_SEG2                  (0.968921489f)
#define NORMAL_BODY_BACK_CORRECTION_SEG0                 (0.9748032055f)
#define NORMAL_BODY_BACK_CORRECTION_SEG1                 (0.9748032055f)
#define NORMAL_BODY_BACK_CORRECTION_SEG2                 (0.9748032055f)
#define NORMAL_BODY_LEFT_CORRECTION_SEG0                 (0.87999609f)
#define NORMAL_BODY_LEFT_CORRECTION_SEG1                 (0.87999609f)
#define NORMAL_BODY_LEFT_CORRECTION_SEG2                 (0.87999609f)
#define NORMAL_BODY_RIGHT_CORRECTION_SEG0                (0.865936f)
#define NORMAL_BODY_RIGHT_CORRECTION_SEG1                (0.865936f)
#define NORMAL_BODY_RIGHT_CORRECTION_SEG2                (0.865936f)

#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
/* 边移边转挂起期独立距离系数。分段/方向与上方 BODY_*_CORRECTION 相同
 *   （SEG0/SEG1/SEG2 × FWD/BACK/LEFT/RIGHT，阈值见 motion_model.h
 *   BODY_COMP_SEGMENT_*）。仅 MOVE_ROTATE_BODY_CORRECTION_ENABLED=1 时编译。
 *   初值逐字复制对应 BODY_*_CORRECTION，开启宏后未改字面值前与原表等价。 */
#define NORMAL_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG0      NORMAL_BODY_FWD_CORRECTION_SEG0
#define NORMAL_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG1      NORMAL_BODY_FWD_CORRECTION_SEG1
#define NORMAL_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG2      NORMAL_BODY_FWD_CORRECTION_SEG2
#define NORMAL_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG0     NORMAL_BODY_BACK_CORRECTION_SEG0
#define NORMAL_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG1     NORMAL_BODY_BACK_CORRECTION_SEG1
#define NORMAL_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG2     NORMAL_BODY_BACK_CORRECTION_SEG2
#define NORMAL_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG0     NORMAL_BODY_LEFT_CORRECTION_SEG0
#define NORMAL_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG1     NORMAL_BODY_LEFT_CORRECTION_SEG1
#define NORMAL_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG2     NORMAL_BODY_LEFT_CORRECTION_SEG2
#define NORMAL_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG0    NORMAL_BODY_RIGHT_CORRECTION_SEG0
#define NORMAL_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG1    NORMAL_BODY_RIGHT_CORRECTION_SEG1
#define NORMAL_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG2    NORMAL_BODY_RIGHT_CORRECTION_SEG2
#endif

/* HOLD angle loop defaults. */
#define NORMAL_ANGLE_PID_HOLD_KP_DEFAULT                 (0.80f)
#define NORMAL_ANGLE_PID_HOLD_KI_DEFAULT                 (0.0f)
#define NORMAL_ANGLE_PID_HOLD_KD_DEFAULT                 (0.0f)
#define NORMAL_ANGLE_PID_HOLD_MAXI_DEFAULT               (0.0f)
#define NORMAL_ANGLE_PID_HOLD_MAXO_DEFAULT               (1.5f)
#define NORMAL_ANGLE_PID_HOLD_DEADZONE_DEFAULT           (0.0f)

/* TURN angle loop defaults. */
#define NORMAL_ANGLE_PID_TURN_KP_DEFAULT                 (0.15f)
#define NORMAL_ANGLE_PID_TURN_KI_DEFAULT                 (0.0f)
#define NORMAL_ANGLE_PID_TURN_KD_DEFAULT                 (0.25f)
#define NORMAL_ANGLE_PID_TURN_MAXI_DEFAULT               (0.0f)
#define NORMAL_ANGLE_PID_TURN_MAXO_DEFAULT               (4.0f)
#define NORMAL_ANGLE_PID_TURN_DEADZONE_DEFAULT           (0.20f)
#define NORMAL_ANGLE_PID_TURN_FINE_KP_DEFAULT            (0.20f)
#define NORMAL_ANGLE_PID_TURN_FINE_KI_DEFAULT            (0.0005f)
#define NORMAL_ANGLE_PID_TURN_FINE_KD_DEFAULT            (0.40f)
#define NORMAL_ANGLE_PID_TURN_FINE_MAXI_DEFAULT          (0.5f)
#define NORMAL_ANGLE_PID_TURN_FINE_MAXO_DEFAULT          (3.0f)
/* TURN 动作执行期最大角速度安全限幅 (rad/s)，此前硬编码于 motion_model.h。 */
#define NORMAL_ANGLE_PID_TURN_RUNTIME_MAXO_DEFAULT       (5.0f)

/* Position loop defaults. NORMAL_POS_KP carries the user's current -0.31f. */
#define NORMAL_POS_KP_DEFAULT                            (-0.31f)
#define NORMAL_POS_KD_DEFAULT                            (-0.05f)
#define NORMAL_POS_KD_SHORT_DEFAULT                      (-0.01f)
#define NORMAL_POS_PROFILE_FF_GAIN_DEFAULT               (0.20f)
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
#define NORMAL_MOVE_ROTATE_HOLD_HANDOVER_DEG_DEFAULT     (1.0f)   /* 边移边转 HOLD 接管阈值(°): 挂起期 |err|<=本值即由 HOLD 接管剩余平移, 独立于 TURN_ARRIVAL_THRESHOLD_DEG(独立旋转到位阈值, 保持不变); 前者可适当放宽(剩余误差交 HOLD 满幅修正), 用户暂定 1.0 板测调 */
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

/* Motion profile grid: SEG0/SEG1/SEG2 x FWD_BACK/LATERAL.
 *   SEG 与 body bias/correction、速度 PID 同一种距离分段
 *   (SEG0=0-50cm, SEG1=50-100cm, SEG2=>100cm, 阈值见 motion_model.h BODY_COMP_SEGMENT_*)。
 *   速度 profile 按单段总距离分档 (段初由 g_body_comp_segment 锁存)。
 *   NORMAL 三段初值当前一致 (= 原 NORMAL/LONG/SHORT 单档值, 零回归)。 */
#define NORMAL_MOTION_PROFILE_GRID_INITIALIZER                           \
{                                                                       \
    { {2.5f, 1.6f, 2.2f, 0.0f, JERK_ACC(2.5f, 1.6f), JERK_DEC(2.5f, 2.2f)}, \
      {2.2f, 1.6f, 2.2f, 0.0f, JERK_ACC(2.2f, 1.6f), JERK_DEC(2.2f, 2.2f)} },  /* SEG0 (0-50cm): FWD_BACK, LATERAL */ \
    { {2.5f, 1.6f, 2.2f, 0.0f, JERK_ACC(2.5f, 1.6f), JERK_DEC(2.5f, 2.2f)}, \
      {2.2f, 1.6f, 2.2f, 0.0f, JERK_ACC(2.2f, 1.6f), JERK_DEC(2.2f, 2.2f)} },  /* SEG1 (50-100cm): FWD_BACK, LATERAL */ \
    { {2.5f, 1.6f, 2.2f, 0.0f, JERK_ACC(2.5f, 1.6f), JERK_DEC(2.5f, 2.2f)}, \
      {2.2f, 1.6f, 2.2f, 0.0f, JERK_ACC(2.2f, 1.6f), JERK_DEC(2.2f, 2.2f)} }   /* SEG2 (>100cm): FWD_BACK, LATERAL */ \
}

/* Conservative four-direction x four-wheel speed PID defaults for 2ms,
 * per distance segment. Layout: [direction FWD/BACK/LEFT/RIGHT]
 * [segment SEG0/SEG1/SEG2][wheel LF/RF/LB/RB]. SEG 定义与 body bias/correction
 * 同一种分段 (SEG0=0-50cm, SEG1=50-100cm, SEG2=>100cm, 阈值见 motion_model.h；
 * 段号运行期由 g_body_comp_segment 段初锁存)。三段初值当前一致 (= 原单段值,
 * 零回归)；按段差异化直接改本处对应段的字面数值即可。 */
#define NORMAL_SPEED_PID_PARAMS_INITIALIZER                              \
{                                                                       \
    { /* FWD */                                                         \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} }, /* SEG0 */ \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} }, /* SEG1 */ \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} } }, /* SEG2 */ \
    { /* BACK */                                                        \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} }, /* SEG0 */ \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} }, /* SEG1 */ \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} } }, /* SEG2 */ \
    { /* LEFT */                                                        \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} }, /* SEG0 */ \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} }, /* SEG1 */ \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} } }, /* SEG2 */ \
    { /* RIGHT */                                                       \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} }, /* SEG0 */ \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} }, /* SEG1 */ \
      { {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f}, \
        {20.5f, 0.5f, 0.0f, 6000.0f}, {20.5f, 0.5f, 0.0f, 6000.0f} } }  /* SEG2 */ \
}

#define NORMAL_SPEED_FF_GAIN_DEFAULT                    (0.5f)
#define NORMAL_SPEED_CC_GAIN_DEFAULT                    (0.0f)
/* [speed-bias-diag-gain] 对角线轮速增益表 [direction][segment], 无量纲.
 *   每项 = 主对角线(LF+RB) 相对副对角线(RF+LB) 的轮速比; SEG 定义同 body
 *   bias/correction 分段. 三段初值当前一致 (1.0 = 零回归, 主/副对角线同速). */
#define NORMAL_SPEED_SETPOINT_BIAS_INITIALIZER                           \
{                                                                       \
    { 1.0f, 1.0f, 1.0f },   /* FWD  SEG0/SEG1/SEG2 */                   \
    { 1.0f, 1.0f, 1.0f },   /* BACK SEG0/SEG1/SEG2 */                   \
    { 1.0f, 1.0f, 1.0f },   /* LEFT SEG0/SEG1/SEG2 */                   \
    { 1.0f, 1.0f, 1.0f }    /* RIGHT SEG0/SEG1/SEG2 */                  \
}

/* Static friction FF PWM table [direction][segment][wheel], unit PWM.
 * SEG 定义同上；三段初值当前一致 (零回归)。 */
#define NORMAL_SPEED_STATIC_FF_PWM_INITIALIZER                           \
{                                                                       \
    { {50.0f, 50.0f, 50.0f, 50.0f},   /* FWD SEG0 */                    \
      {50.0f, 50.0f, 50.0f, 50.0f},   /* FWD SEG1 */                    \
      {50.0f, 50.0f, 50.0f, 50.0f} }, /* FWD SEG2 */                    \
    { {50.0f, 50.0f, 50.0f, 50.0f},   /* BACK SEG0 */                   \
      {50.0f, 50.0f, 50.0f, 50.0f},   /* BACK SEG1 */                   \
      {50.0f, 50.0f, 50.0f, 50.0f} }, /* BACK SEG2 */                   \
    { {50.0f, 50.0f, 50.0f, 50.0f},   /* LEFT SEG0 */                   \
      {50.0f, 50.0f, 50.0f, 50.0f},   /* LEFT SEG1 */                   \
      {50.0f, 50.0f, 50.0f, 50.0f} }, /* LEFT SEG2 */                   \
    { {50.0f, 50.0f, 50.0f, 50.0f},   /* RIGHT SEG0 */                  \
      {50.0f, 50.0f, 50.0f, 50.0f},   /* RIGHT SEG1 */                  \
      {50.0f, 50.0f, 50.0f, 50.0f} }  /* RIGHT SEG2 */                  \
}

#define NORMAL_SPEED_STATIC_FF_HOLD_ENTER_DEG_DEFAULT   (0.0f)
#define NORMAL_SPEED_STATIC_FF_HOLD_EXIT_DEG_DEFAULT    (0.0f)

/* ========================================================================== */
/* DUCT firmware defaults                                                     */
/* ========================================================================== */

/* Body straight-bias (degrees) + direction correction (ratio), per distance segment.
 *   SEG0 = 0-50cm, SEG1 = 50-100cm, SEG2 = >100cm (阈值见 motion_model.h)。
 *   三段数值各自独立，直接改本处字面数值即可。
FWD 正偏置 → 向左、BACK 正偏置 → 向右
LEFT 正偏置 → 向后、RIGHT 正偏置 → 向前

 *   偏置符号: LEFT 负值促使向车头偏, RIGHT 负值促使向车尾偏；LEFT correction=向自身左侧移动系数。 */
#define DUCT_BODY_STRAIGHT_FWD_BIAS_DEG_SEG0             (0.0f)
#define DUCT_BODY_STRAIGHT_FWD_BIAS_DEG_SEG1             (0.0f)
#define DUCT_BODY_STRAIGHT_FWD_BIAS_DEG_SEG2             (0.0f)

#define DUCT_BODY_STRAIGHT_BACK_BIAS_DEG_SEG0            (0.0f)
#define DUCT_BODY_STRAIGHT_BACK_BIAS_DEG_SEG1            (0.0f)
#define DUCT_BODY_STRAIGHT_BACK_BIAS_DEG_SEG2            (0.0f)

#define DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG0            (0.8f)
#define DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG1            (0.8f)
#define DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG2            (0.8f)

#define DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG0           (0.6f)
#define DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG1           (0.6f)
#define DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG2           (0.6f)

#define DUCT_BODY_FWD_CORRECTION_SEG0                 (0.9690026135)//
#define DUCT_BODY_FWD_CORRECTION_SEG1                 (0.9725755075)//
#define DUCT_BODY_FWD_CORRECTION_SEG2                 (0.971763687290)//
													  //
#define DUCT_BODY_BACK_CORRECTION_SEG0                 (0.9741558)//
#define DUCT_BODY_BACK_CORRECTION_SEG1                 (0.97495490394736)//
#define DUCT_BODY_BACK_CORRECTION_SEG2                 (0.9800935702702)//
													  //
#define DUCT_BODY_LEFT_CORRECTION_SEG0                (0.864454228)//
#define DUCT_BODY_LEFT_CORRECTION_SEG1                (0.88236546785272251052)//
#define DUCT_BODY_LEFT_CORRECTION_SEG2                (0.886342094878516)//
													  //
#define DUCT_BODY_RIGHT_CORRECTION_SEG0               (0.8633978104455)//
#define DUCT_BODY_RIGHT_CORRECTION_SEG1               (0.877697313272597815)//
#define DUCT_BODY_RIGHT_CORRECTION_SEG2               (0.88570835416149)//

#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
/* 边移边转挂起期独立距离系数。分段/方向与上方 BODY_*_CORRECTION 相同
 *   （SEG0/SEG1/SEG2 × FWD/BACK/LEFT/RIGHT，阈值见 motion_model.h
 *   BODY_COMP_SEGMENT_*）。仅 MOVE_ROTATE_BODY_CORRECTION_ENABLED=1 时编译。
 *   初值逐字复制对应 BODY_*_CORRECTION，开启宏后未改字面值前与原表等价。 */
#define DUCT_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG0        DUCT_BODY_FWD_CORRECTION_SEG0
#define DUCT_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG1        DUCT_BODY_FWD_CORRECTION_SEG1
#define DUCT_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG2        DUCT_BODY_FWD_CORRECTION_SEG2
#define DUCT_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG0       DUCT_BODY_BACK_CORRECTION_SEG0
#define DUCT_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG1       DUCT_BODY_BACK_CORRECTION_SEG1
#define DUCT_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG2       DUCT_BODY_BACK_CORRECTION_SEG2
#define DUCT_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG0       DUCT_BODY_LEFT_CORRECTION_SEG0
#define DUCT_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG1       DUCT_BODY_LEFT_CORRECTION_SEG1
#define DUCT_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG2       DUCT_BODY_LEFT_CORRECTION_SEG2
#define DUCT_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG0      DUCT_BODY_RIGHT_CORRECTION_SEG0
#define DUCT_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG1      DUCT_BODY_RIGHT_CORRECTION_SEG1
#define DUCT_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG2      DUCT_BODY_RIGHT_CORRECTION_SEG2
#endif

/* HOLD angle loop defaults. */
#define DUCT_ANGLE_PID_HOLD_KP_DEFAULT                   (0.655f)
#define DUCT_ANGLE_PID_HOLD_KI_DEFAULT                   (0.0f)
#define DUCT_ANGLE_PID_HOLD_KD_DEFAULT                   (1.3f)
#define DUCT_ANGLE_PID_HOLD_MAXI_DEFAULT                 (0.0f)
#define DUCT_ANGLE_PID_HOLD_MAXO_DEFAULT                 (5.0f)
#define DUCT_ANGLE_PID_HOLD_DEADZONE_DEFAULT             (0.0f)

/* TURN angle loop defaults. */
#define DUCT_ANGLE_PID_TURN_KP_DEFAULT                   (0.35f)
#define DUCT_ANGLE_PID_TURN_KI_DEFAULT                   (0.0f)
#define DUCT_ANGLE_PID_TURN_KD_DEFAULT                   (0.30f)
#define DUCT_ANGLE_PID_TURN_MAXI_DEFAULT                 (0.0f)
#define DUCT_ANGLE_PID_TURN_MAXO_DEFAULT                 (10.0f)
#define DUCT_ANGLE_PID_TURN_DEADZONE_DEFAULT             (0.20f)

#define DUCT_ANGLE_PID_TURN_FINE_KP_DEFAULT              (0.25f)
#define DUCT_ANGLE_PID_TURN_FINE_KI_DEFAULT              (0.0005f)
#define DUCT_ANGLE_PID_TURN_FINE_KD_DEFAULT              (0.40f)
#define DUCT_ANGLE_PID_TURN_FINE_MAXI_DEFAULT            (0.5f)
#define DUCT_ANGLE_PID_TURN_FINE_MAXO_DEFAULT            (10.0f)
/* TURN 动作执行期最大角速度安全限幅 (rad/s)，此前硬编码于 motion_model.h。 */
#define DUCT_ANGLE_PID_TURN_RUNTIME_MAXO_DEFAULT         (5.0f)

/* Position loop defaults. */
#define DUCT_POS_KP_DEFAULT                              (-0.35f)
#define DUCT_POS_KD_DEFAULT                              (-0.06f)
#define DUCT_POS_KD_SHORT_DEFAULT                        (-0.01f)
#define DUCT_POS_PROFILE_FF_GAIN_DEFAULT                 (0.40f)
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
#define DUCT_MOVE_ROTATE_HOLD_HANDOVER_DEG_DEFAULT       (0.5f)   /* 边移边转 HOLD 接管阈值(°): 语义见 NORMAL 同名注释 */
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

/* Level 1 motion profile grid: SEG0/SEG1/SEG2 x FWD_BACK/LATERAL.
 *   SEG 与 body bias/correction、速度 PID 同一种距离分段
 *   (SEG0=0-50cm, SEG1=50-100cm, SEG2=>100cm, 阈值见 motion_model.h BODY_COMP_SEGMENT_*)。
 *   [profile-dist-segment] 速度 profile 按单段总距离分档, 不再按 NORMAL/LONG/SHORT
 *   动作类型分档; 段初由 body_comp_segment_for_dist_cm 锁存 g_body_comp_segment,
 *   速度 cell 全程不变。初值映射自原三档 (零新值): SEG0←SHORT, SEG1/SEG2←NORMAL/LONG。
 *   三关初值当前完全一致, 只建立独立调参面; 按关卡/段差异化时直接改对应宏的字面值。 */
#define DUCT_LEVEL_1_MOTION_PROFILE_GRID_INITIALIZER                     \
{                                                                       \
    { {1.0f, 4.5f, 3.5f, 0.0f, JERK_ACC(1.0f, 4.5f), 1.5*JERK_DEC(1.0f, 3.5f)}, \
      {1.0f, 4.5f, 3.5f, 0.0f, JERK_ACC(1.0f, 4.5f), 1.0*JERK_DEC(1.0f, 3.5f)} },  /* SEG0 (0-50cm): FWD_BACK, LATERAL */ \
    { {1.8f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.5*JERK_DEC(2.0f, 3.5f)}, \
      {1.8f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.0*JERK_DEC(2.0f, 3.5f)} },  /* SEG1 (50-100cm): FWD_BACK, LATERAL */ \
    { {1.8f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.5*JERK_DEC(2.0f, 3.5f)}, \
      {1.8f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.0*JERK_DEC(2.0f, 3.5f)} }   /* SEG2 (>100cm): FWD_BACK, LATERAL */ \
}

#define DUCT_LEVEL_2_MOTION_PROFILE_GRID_INITIALIZER                     \
{                                                                       \
    { {1.0f, 4.5f, 3.5f, 0.0f, JERK_ACC(1.0f, 4.5f), 1.5*JERK_DEC(1.0f, 3.5f)}, \
      {1.0f, 4.5f, 3.5f, 0.0f, JERK_ACC(1.0f, 4.5f), 1.0*JERK_DEC(1.0f, 3.5f)} },  /* SEG0 (0-50cm): FWD_BACK, LATERAL */ \
    { {1.5f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.5*JERK_DEC(2.0f, 3.5f)}, \
      {1.5f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.0*JERK_DEC(2.0f, 3.5f)} },  /* SEG1 (50-100cm): FWD_BACK, LATERAL */ \
    { {1.5f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.5*JERK_DEC(2.0f, 3.5f)}, \
      {1.5f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.0*JERK_DEC(2.0f, 3.5f)} }   /* SEG2 (>100cm): FWD_BACK, LATERAL */ \
}

#define DUCT_LEVEL_3_MOTION_PROFILE_GRID_INITIALIZER                     \
{                                                                       \
    { {1.0f, 4.5f, 3.5f, 0.0f, JERK_ACC(1.0f, 4.5f), 1.5*JERK_DEC(1.0f, 3.5f)}, \
      {1.0f, 4.5f, 3.5f, 0.0f, JERK_ACC(1.0f, 4.5f), 1.0*JERK_DEC(1.0f, 3.5f)} },  /* SEG0 (0-50cm): FWD_BACK, LATERAL */ \
    { {1.5f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.5*JERK_DEC(2.0f, 3.5f)}, \
      {1.5f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.0*JERK_DEC(2.0f, 3.5f)} },  /* SEG1 (50-100cm): FWD_BACK, LATERAL */ \
    { {1.5f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.5*JERK_DEC(2.0f, 3.5f)}, \
      {1.5f, 4.5f, 3.5f, 0.0f, JERK_ACC(2.0f, 4.5f), 1.0*JERK_DEC(2.0f, 3.5f)} }   /* SEG2 (>100cm): FWD_BACK, LATERAL */ \
}

/* Compatibility/default startup alias: the active grid always starts at level 1. */
#define DUCT_MOTION_PROFILE_GRID_INITIALIZER \
    DUCT_LEVEL_1_MOTION_PROFILE_GRID_INITIALIZER

/* Conservative four-direction x four-wheel speed PID defaults for 2ms,
 * per distance segment. Layout: [direction FWD/BACK/LEFT/RIGHT]
 * [segment SEG0/SEG1/SEG2][wheel LF/RF/LB/RB]. SEG 定义与 body bias/correction
 * 同一种分段 (SEG0=0-50cm, SEG1=50-100cm, SEG2=>100cm, 阈值见 motion_model.h；
 * 段号运行期由 g_body_comp_segment 段初锁存)。三段初值当前一致 (= 原单段值,
 * 零回归)；按段差异化直接改本处对应段的字面数值即可。 */
#define DUCT_SPEED_PID_PARAMS_INITIALIZER                                \
{                                                                       \
    { /* FWD */                                                         \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} }, /* SEG0 */ \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} }, /* SEG1 */ \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} } }, /* SEG2 */ \
    { /* BACK */                                                        \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} }, /* SEG0 */ \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} }, /* SEG1 */ \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} } }, /* SEG2 */ \
    { /* LEFT */                                                        \
      { {22.05f, 1.45f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {22.05f, 1.45f, 0.0f, 8000.0f} }, /* SEG0 */ \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} }, /* SEG1 */ \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} } }, /* SEG2 */ \
    { /* RIGHT */                                                       \
      { {22.05f, 1.65f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {22.05f, 1.65f, 0.0f, 8000.0f} }, /* SEG0 */ \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} }, /* SEG1 */ \
      { {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f}, \
        {18.05f, 1.35f, 0.0f, 8000.0f}, {18.05f, 1.35f, 0.0f, 8000.0f} } }  /* SEG2 */ \
}

/* [speed-bias-diag-gain] 对角线轮速增益表 [direction][segment], 无量纲.
 *   每项 = 主对角线(LF+RB) 相对副对角线(RF+LB) 的轮速比; SEG 定义同 body
 *   bias/correction 分段. 三段初值当前一致 (1.0 = 零回归, 主/副对角线同速). */
#define DUCT_SPEED_SETPOINT_BIAS_INITIALIZER                             \
{                                                                       \
    { 1.0f, 1.0f, 1.0f },   /* FWD  SEG0/SEG1/SEG2 */                   \
    { 1.0f, 1.0f, 1.0f },   /* BACK SEG0/SEG1/SEG2 */                   \
    { 1.0f, 1.0f, 1.0f },   /* LEFT SEG0/SEG1/SEG2 */                   \
    { 1.0f, 1.0f, 1.0f }    /* RIGHT SEG0/SEG1/SEG2 */                  \
}

/* Static friction FF PWM table [direction][segment][wheel], unit PWM.
 * SEG 定义同上；三段初值当前一致 (零回归)。 */
#define DUCT_SPEED_STATIC_FF_PWM_INITIALIZER                             \
{                                                                       \
    { {0.0f, 0.0f, 0.0f, 0.0f},   /* FWD SEG0 */                        \
      {0.0f, 0.0f, 0.0f, 0.0f},   /* FWD SEG1 */                        \
      {0.0f, 0.0f, 0.0f, 0.0f} }, /* FWD SEG2 */                        \
    { {0.0f, 0.0f, 0.0f, 0.0f},   /* BACK SEG0 */                       \
      {0.0f, 0.0f, 0.0f, 0.0f},   /* BACK SEG1 */                       \
      {0.0f, 0.0f, 0.0f, 0.0f} }, /* BACK SEG2 */                       \
    { {0.0f, 0.0f, 0.0f, 0.0f},   /* LEFT SEG0 */                       \
      {0.0f, 0.0f, 0.0f, 0.0f},   /* LEFT SEG1 */                       \
      {0.0f, 0.0f, 0.0f, 0.0f} }, /* LEFT SEG2 */                       \
    { {0.0f, 0.0f, 0.0f, 0.0f},   /* RIGHT SEG0 */                      \
      {0.0f, 0.0f, 0.0f, 0.0f},   /* RIGHT SEG1 */                      \
      {0.0f, 0.0f, 0.0f, 0.0f} }  /* RIGHT SEG2 */                      \
}
#define DUCT_SPEED_FF_GAIN_DEFAULT                      (0.0f)
#define DUCT_SPEED_CC_GAIN_DEFAULT                      (0.0f)

#define DUCT_SPEED_STATIC_FF_HOLD_ENTER_DEG_DEFAULT     (0.0f)
#define DUCT_SPEED_STATIC_FF_HOLD_EXIT_DEG_DEFAULT      (0.0f)

/* Legacy NORMAL names remain aliases so existing non-active references keep
 * their exact behavior while every numeric value stays in this file. */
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
#define MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG0   DUCT_BODY_STRAIGHT_FWD_BIAS_DEG_SEG0
#define MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG1   DUCT_BODY_STRAIGHT_FWD_BIAS_DEG_SEG1
#define MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG2   DUCT_BODY_STRAIGHT_FWD_BIAS_DEG_SEG2
#define MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG0  DUCT_BODY_STRAIGHT_BACK_BIAS_DEG_SEG0
#define MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG1  DUCT_BODY_STRAIGHT_BACK_BIAS_DEG_SEG1
#define MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG2  DUCT_BODY_STRAIGHT_BACK_BIAS_DEG_SEG2
#define MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG0  DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG0
#define MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG1  DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG1
#define MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG2  DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG2
#define MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG0 DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG0
#define MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG1 DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG1
#define MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG2 DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG2
#define MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG0          DUCT_BODY_FWD_CORRECTION_SEG0
#define MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG1          DUCT_BODY_FWD_CORRECTION_SEG1
#define MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG2          DUCT_BODY_FWD_CORRECTION_SEG2
#define MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG0         DUCT_BODY_BACK_CORRECTION_SEG0
#define MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG1         DUCT_BODY_BACK_CORRECTION_SEG1
#define MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG2         DUCT_BODY_BACK_CORRECTION_SEG2
#define MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG0         DUCT_BODY_LEFT_CORRECTION_SEG0
#define MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG1         DUCT_BODY_LEFT_CORRECTION_SEG1
#define MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG2         DUCT_BODY_LEFT_CORRECTION_SEG2
#define MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG0        DUCT_BODY_RIGHT_CORRECTION_SEG0
#define MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG1        DUCT_BODY_RIGHT_CORRECTION_SEG1
#define MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG2        DUCT_BODY_RIGHT_CORRECTION_SEG2
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG0   DUCT_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG0
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG1   DUCT_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG1
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG2   DUCT_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG2
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG0  DUCT_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG0
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG1  DUCT_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG1
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG2  DUCT_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG2
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG0  DUCT_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG0
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG1  DUCT_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG1
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG2  DUCT_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG2
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG0 DUCT_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG0
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG1 DUCT_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG1
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG2 DUCT_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG2
#endif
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
#define MOTION_ACTIVE_POS_PROFILE_FF_GAIN               DUCT_POS_PROFILE_FF_GAIN_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_NORMAL               DUCT_POS_DEADBAND_CM_NORMAL_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_LONG                 DUCT_POS_DEADBAND_CM_LONG_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_SHORT                DUCT_POS_DEADBAND_CM_SHORT_DEFAULT
#define MOTION_ACTIVE_POS_OVERSHOOT_CM                  DUCT_POS_OVERSHOOT_CM_DEFAULT
#define MOTION_ACTIVE_POS_MIN_PUSH_CMPS                 DUCT_POS_MIN_PUSH_CMPS_DEFAULT
#define MOTION_ACTIVE_TURN_OVERSHOOT_DEG                DUCT_TURN_OVERSHOOT_DEG_DEFAULT
#define MOTION_ACTIVE_TURN_ARRIVAL_THRESHOLD_DEG        DUCT_TURN_ARRIVAL_THRESHOLD_DEG_DEFAULT
#define MOTION_ACTIVE_TURN_MIN_ANG_SPEED_RADPS          DUCT_TURN_MIN_ANG_SPEED_RADPS_DEFAULT
#define MOTION_ACTIVE_MOVE_ROTATE_HOLD_HANDOVER_DEG     DUCT_MOVE_ROTATE_HOLD_HANDOVER_DEG_DEFAULT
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
#define MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG0   NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG_SEG0
#define MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG1   NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG_SEG1
#define MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG2   NORMAL_BODY_STRAIGHT_FWD_BIAS_DEG_SEG2
#define MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG0  NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG_SEG0
#define MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG1  NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG_SEG1
#define MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG2  NORMAL_BODY_STRAIGHT_BACK_BIAS_DEG_SEG2
#define MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG0  NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG0
#define MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG1  NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG1
#define MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG2  NORMAL_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG2
#define MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG0 NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG0
#define MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG1 NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG1
#define MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG2 NORMAL_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG2
#define MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG0          NORMAL_BODY_FWD_CORRECTION_SEG0
#define MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG1          NORMAL_BODY_FWD_CORRECTION_SEG1
#define MOTION_ACTIVE_BODY_FWD_CORRECTION_SEG2          NORMAL_BODY_FWD_CORRECTION_SEG2
#define MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG0         NORMAL_BODY_BACK_CORRECTION_SEG0
#define MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG1         NORMAL_BODY_BACK_CORRECTION_SEG1
#define MOTION_ACTIVE_BODY_BACK_CORRECTION_SEG2         NORMAL_BODY_BACK_CORRECTION_SEG2
#define MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG0         NORMAL_BODY_LEFT_CORRECTION_SEG0
#define MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG1         NORMAL_BODY_LEFT_CORRECTION_SEG1
#define MOTION_ACTIVE_BODY_LEFT_CORRECTION_SEG2         NORMAL_BODY_LEFT_CORRECTION_SEG2
#define MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG0        NORMAL_BODY_RIGHT_CORRECTION_SEG0
#define MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG1        NORMAL_BODY_RIGHT_CORRECTION_SEG1
#define MOTION_ACTIVE_BODY_RIGHT_CORRECTION_SEG2        NORMAL_BODY_RIGHT_CORRECTION_SEG2
#if MOVE_ROTATE_COMBINED_ENABLED && MOVE_ROTATE_BODY_CORRECTION_ENABLED
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG0   NORMAL_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG0
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG1   NORMAL_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG1
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG2   NORMAL_MOVE_ROTATE_BODY_FWD_CORRECTION_SEG2
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG0  NORMAL_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG0
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG1  NORMAL_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG1
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG2  NORMAL_MOVE_ROTATE_BODY_BACK_CORRECTION_SEG2
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG0  NORMAL_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG0
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG1  NORMAL_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG1
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG2  NORMAL_MOVE_ROTATE_BODY_LEFT_CORRECTION_SEG2
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG0 NORMAL_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG0
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG1 NORMAL_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG1
#define MOTION_ACTIVE_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG2 NORMAL_MOVE_ROTATE_BODY_RIGHT_CORRECTION_SEG2
#endif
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
#define MOTION_ACTIVE_POS_PROFILE_FF_GAIN               NORMAL_POS_PROFILE_FF_GAIN_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_NORMAL               NORMAL_POS_DEADBAND_CM_NORMAL_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_LONG                 NORMAL_POS_DEADBAND_CM_LONG_DEFAULT
#define MOTION_ACTIVE_POS_DEADBAND_SHORT                NORMAL_POS_DEADBAND_CM_SHORT_DEFAULT
#define MOTION_ACTIVE_POS_OVERSHOOT_CM                  NORMAL_POS_OVERSHOOT_CM_DEFAULT
#define MOTION_ACTIVE_POS_MIN_PUSH_CMPS                 NORMAL_POS_MIN_PUSH_CMPS_DEFAULT
#define MOTION_ACTIVE_TURN_OVERSHOOT_DEG                NORMAL_TURN_OVERSHOOT_DEG_DEFAULT
#define MOTION_ACTIVE_TURN_ARRIVAL_THRESHOLD_DEG        NORMAL_TURN_ARRIVAL_THRESHOLD_DEG_DEFAULT
#define MOTION_ACTIVE_TURN_MIN_ANG_SPEED_RADPS          NORMAL_TURN_MIN_ANG_SPEED_RADPS_DEFAULT
#define MOTION_ACTIVE_MOVE_ROTATE_HOLD_HANDOVER_DEG     NORMAL_MOVE_ROTATE_HOLD_HANDOVER_DEG_DEFAULT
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
#define MOVE_ROTATE_HOLD_HANDOVER_THRESHOLD_DEG    MOTION_ACTIVE_MOVE_ROTATE_HOLD_HANDOVER_DEG    /* 边移边转 HOLD 接管阈值(°): 定义见 *_MOVE_ROTATE_HOLD_HANDOVER_DEG_DEFAULT; 区别于 TURN_ARRIVAL_THRESHOLD_DEG(独立旋转到位) */

#endif /* _MOTION_PARAMETER_DEFAULTS_H_ */
