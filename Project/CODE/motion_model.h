#ifndef _MOTION_MODEL_H_
#define _MOTION_MODEL_H_
#include "project_compile_switches.h"
#include "common.h"
#include "PID.h"
#include "matrix_math.h"
#include "simple_kf.h"

// ============================================================================
// ENCODER_MODE_QUAD — 编码器模式总开关 (2026-06-27 增).
//   默认在 zf_qtimer.h 里定义为 0 (方向编码器); 这里 #ifndef 防护
//   是为了 paw3395.c / semantic_solver_port.h 这些不经 My_all_headfile.h
//   而直接 #include motion_model.h 的 .c 文件能看到该宏.
//   实际 mode 切换位于 zf_qtimer.c, 本 header 只负责应 ENCODER_LINES
//   的 1024/4096 选择 (真正交 mode 下 IP 4x 解码, 物理线不变
//   但 CNTR 寄存器每转多 4 倍, 所以 ENCODER_LINES 应跟着×4).
// ============================================================================
#ifndef ENCODER_MODE_QUAD
#define ENCODER_MODE_QUAD  (0)
#endif
#ifdef __cplusplus
extern "C" {
#endif
	

// ============================================================================
// USER-TUNABLE PARAMETER ZONE (concentrated at top, recompile after edit)
// ============================================================================
//   6 sections (Sec 5 details in note below):
//     Sec 1  Mode switches (POSE_OBSERVER / PP / MOVE_EXIT / VIS_GUIDE_DEBUG)
//     Sec 2  Geometry & hardware
//     Sec 3  Motion (timing / accel)
//     Sec 4  Position loop
//     Sec 6  Vision
//     Sec 7  Motion bucket
//
// Note 1: Sec 5 (MOVE_*_TIMEOUT_MS) stays in the mid-file #if MOVE_EXIT_MODE
//         block (depends on Sec 1 MOVE_EXIT_MODE macro + #if nesting).
//
// Note 2: PP_ENABLED / VIS_GUIDE_DEBUG_PURE_MODE / MOVE_EXIT_MODE macros
//         are individually lifted to Sec 1. Their #if conditional blocks
//         stay in place (C preprocessor sees them globally, order-independent).
//
// Note 3: #if FOLLOWER_DISABLED block (POSITION_SOURCE_KF_ENABLED /
//         FOLLOWER_TRUST_PCT_*) stays in place (FOLLOWER_DISABLED macro
//         is already at the top of this file).

// ----------------------------------------------------------------------------
// SECTION 1: Mode Switches (POSE_OBSERVER / PP / MOVE_EXIT / VIS_GUIDE_DEBUG)
// ----------------------------------------------------------------------------
#define POSE_OBSERVER_ENABLED (1)
#define VISUAL_TRACK_CORRECTION_ENABLED (0)
#define PP_ENABLED (0)
#define ODOM_ONLY_MOTION_ENABLED (1)   // 1=任务点位执行走纯里程计位置环；0=保持视觉引导+里程计位置环现状
#define MOVE_EXIT_MODE                            MOVE_EXIT_MODE_EXPERIMENTAL_NO_VISUAL_FAIL
#define VIS_GUIDE_DEBUG_PURE_MODE               (0)
// [pwa-osc-layout] PWA 示波器 8 通道布局
//   PWA_OSC_LAYOUT_DEFAULT:
//     原速度/全局位移布局: |planner_target| / |LF| / |RF| / |LB| / |RB| / move_dx_cm / |LF_target| / target_dist_cm
//   PWA_OSC_LAYOUT_ANGLE_PID:
//     角度环布局: current_angle / AngleSetpoint / error / gyro_z / SysAnglePID_out / mode / flags
//     HOLD/TURN 共用; mode=0 表示 HOLD, mode=1 表示 TURN.
//   PWA_OSC_LAYOUT_SPEED_STEP_SUMMARY:
//     速度阶跃总览: common target / LF / RF / LB / RB / running / remaining_ms
//     用于四轮宏观看响应一致性; 通常搭配 PID_TUNING_SPEED_STEP_TARGET_ALL.
//   PWA_OSC_LAYOUT_SPEED_STEP_SINGLE:
//     速度阶跃单轮: target / feedback / error / PID out / wheel / running / remaining_ms
//     用于单轮细调; 观察轮由 speed_control.h::PID_TUNING_SPEED_STEP_VIEW_WHEEL 选择.
//   PWA_OSC_LAYOUT_IMU_RAW:
//     IMU+里程对照: gyro_z / filtered acc_x/y / current_angle / current_position x/y / accel_odom x/y.
#define PWA_OSC_LAYOUT_DEFAULT                  (0)
#define PWA_OSC_LAYOUT_ANGLE_PID                (1)
#define PWA_OSC_LAYOUT_SPEED_STEP_SUMMARY       (2)
#define PWA_OSC_LAYOUT_SPEED_STEP_SINGLE        (3)
#define PWA_OSC_LAYOUT_IMU_RAW                  (4)
#define PWA_OSC_LAYOUT_MODE                     PWA_OSC_LAYOUT_DEFAULT
// [key-turn-pid-debug] KEY1 TURN-only 调试入口
//   1 = KEY1 走 solver_test_turn_angle_only 前自动打开角度积分 + TURN 角度环。
//   0 = KEY1 不触发 TURN-only 调试。调 HOLD 航向保持时保持 0, 改用 ENABLE_DEPART_DIR_KEYS 选发车方向。
//   注意:
//     - ENABLE_DEPART_DIR_KEYS=1 时 KEY1/KEY3 优先作为发车方向键, 本入口不会生效。
//     - PID_TUNING_SELECTED_MODE != PID_TUNING_MODE_NONE 时主循环进入 PID 调参路由, 本入口也不会生效。
#define KEY_TURN_PID_DEBUG_ENABLED              (0)
// [position-loop-experiment] KEY5 位置闭环动作序列实验入口
//   0 = 关闭: KEY5 保持原发车流程, 编译后行为与原先一致。
//   1 = 打开: KEY5 不触发发车, 改为执行 POSITION_LOOP_EXPERIMENT_SEQUENCE。
//   序列语义:
//     U/D/L/R + 距离(cm): 全局坐标位移, U=Y-, D=Y+, L=X-, R=X+。
//     T/F + 角度(deg): 相对当前虚拟航向旋转, T=顺时针, F=逆时针。
//   执行链路: 平移走 move_to_position_continuous(), 转向走 solver 的 turn_to_angle 同款包装；
//   每段平移前按正式 execute_plan_step_by_step 同款规则设置 bucket / speed PID direction / trust。
#define POSITION_LOOP_EXPERIMENT_ENABLED        (0)
#define POSITION_LOOP_EXPERIMENT_SEQUENCE       "U100R100D100L100"//U100R100D100L100
// [start-zone-key-control-simple 2026-06-12] main.c KEY1/3 触发块里发车方向预编译开关
//   0 = 屏蔽. KEY1/3 走老调试逻辑 (solver_test_turn_angle_only / semantic_manual_continue)
//   1 = 启用. KEY1 → g_depart_direction = 1 (BACK, 全局 -Y, 日志 UP),
//              KEY3 → 2 (FWD,  全局 +Y, 日志 DOWN)
//       未按 KEY1/KEY3 时: SWITCH3=HIGH → 左侧发车区向全局 RIGHT 移出;
//                         SWITCH3=LOW  → 右侧发车区向全局 LEFT 移出.
//       当前用于 HOLD 航向保持调试: 选方向后按 KEY5 发车, PWA 示波器看 mode=0.
//       若 PID_TUNING_SELECTED_MODE != PID_TUNING_MODE_NONE, KEY1/KEY3 仍只写方向选择,
//       但 KEY5 发车被 PID 独占调参屏蔽; 完整 HOLD 发车测试需关闭 PID 调参模式.
//        serial_uart.c 决策块读 g_depart_direction, 非 0 时覆盖 SWITCH3 (首次) / g_last_return_zone_is_right (二次+)
//   正常任务模式下 KEY5 / KEY4 / 老发车逻辑不变; PID 调参模式下 KEY4 归 PID step 使用、KEY5 被屏蔽。
//   volatile int g_depart_direction 声明. 0=none, 1=back/up, 2=fwd/down, 3=left, 4=right. 不用 enum (跨 C/C++ 链接简单)
//   0/1/2/3/4 跟 v1 一样的语义, 只是类型从 enum 简化为 int
#define ENABLE_DEPART_DIR_KEYS (1)
// [strict-inner-pd 2026-06-03] 严格独立内层 PD 总开关 (预编译, 替代旧 AXIS_LOCK_INNER_PD_ENABLED)
//   1=开启: 丢弃 v_profile (合成方向), 主轴 X/副轴 Y 各跑一套独立 PD, 各有限幅, 副轴不参与 v_mag 合成限幅
//        主轴 err_x = target_x - current_x, v_x = Kp_x * err + Kd_x * d_err
//        副轴 err_y = target_y - current_y, v_y = Kp_y * err + Kd_y * d_err (Y setpoint 固定 = target, current 偏离后被 PD 拉回)
//   0=关闭: 旧逻辑 (v_profile + v_trim 合成, 双轴 v_mag 限幅, 双轴进死区, 行为与改动前完全一致)
//   关闭 = 与改动前完全等价, 仅靠 #if 控制代码路径, 不动 POS_KP/POS_KD/DEADBAND/POS_KP_TAPER 等参数
#define STRICT_INNER_PD_ENABLED (0)

// [strict-inner-pd 2026-06-03] 严格独立 PD 副轴参数 (用户自行调, 默认给保守值, 不动 POS_KP/POS_KD)
//   Y_KP/Y_KD: 默认跟主轴共享 POS_KP/POS_KD, 用户可改成独立值 (例如想让副轴更激进拉回)
//   Y_VEL_CLAMP: 副轴 v_y 独立限幅, 防止 Y 跳变 (KF reseed / observer 量测更新 / 编码器尖刺) 时 v_y 爆炸
//                推荐范围 0.2-0.4 m/s, 默认 0.3 m/s
//   Y_DEADBAND_CM: 副轴死区, 0=严格锁 (任何漂移都响应), 0.7=容忍噪声 (跟主轴死区一致)
//                  [2026-06-03 审查修复 A1] 默认 0.7cm (POS_DEADBAND_CM_NORMAL) 修车到位抖
//                  (0.0f 时 y_in_db 永远 false, both_in_db 不触发, 副轴 err=0 但 d_err_y 仍可能输出 v_y 抖动)
#define INNER_PD_Y_KP            (POS_KP)
#define INNER_PD_Y_KD            (POS_KD)
#define INNER_PD_Y_VEL_CLAMP     (0.3f)
#define INNER_PD_Y_DEADBAND_CM   (POS_DEADBAND_CM_NORMAL)
// [strict-inner-pd 2026-06-03] 严格独立 PD 主轴参数
//   X_KP/X_KD: 默认跟 POS_KP/POS_KD 共享 (主环沿用现状符号约定, Kp<0)
//   X_VEL_CLAMP: 主轴 v_x 独立限幅, 默认 0.5 m/s (跟 profile_speed_limit 同量级, 保持原"满速"能力)
#define INNER_PD_X_KP            (POS_KP)
#define INNER_PD_X_KD            (POS_KD)
#define INNER_PD_X_VEL_CLAMP     (0.5f)


// ----------------------------------------------------------------------------
// SECTION 2: Geometry & Hardware
// ----------------------------------------------------------------------------
#define WHEEL_RADIUS        (0.0315f) // 麦轮半径 63mm Ø (m)
#define Lx                  (0.0900f)  // 车体几何参数(m)：纵向半轴
#define Ly                  (0.1000f)  // 车体几何参数(m)：横向半轴
#define GRID_X_UNIT         (20.0f)    // 地图 X 方向单格尺寸(cm)
#define GRID_Y_UNIT         (20.0f)    // 地图 Y 方向单格尺寸(cm)
// 四向车体校准系数：无涵道基线, 分别对应小车自身前/后/左/右移动距离比例。
#define BODY_FWD_CORRECTION    (0.9443f) // v_fwd > 0: 小车实际前进
#define BODY_BACK_CORRECTION   (0.95f) // v_fwd < 0: 小车实际后退
#define BODY_LEFT_CORRECTION   (0.84194f) // v_left > 0: 小车实际左移
#define BODY_RIGHT_CORRECTION  (0.85398f) // v_left < 0: 小车实际右移
// 涵道风扇武装后的四向车体校准系数：KEY2 开启涵道后自动使用。
// 初始值等于无涵道基线, 后续开涵道实测后只改这四项。
#define DUCT_BODY_FWD_CORRECTION    (0.9443f*201/200) // duct on, v_fwd > 0
#define DUCT_BODY_BACK_CORRECTION   (0.95f) // duct on, v_fwd < 0
#define DUCT_BODY_LEFT_CORRECTION   (0.84194f) // duct on, v_left > 0
#define DUCT_BODY_RIGHT_CORRECTION  (0.85398f) // duct on, v_left < 0
/*
实车实际走了 100cm，里程计只显示 90cm：对应方向系数调大，约 旧值 * 100 / 90
实车实际走了 100cm，里程计显示 110cm：对应方向系数调小，约 旧值 * 100 / 110
*/
// ENCODER_LINES 按 ENCODER_MODE_QUAD 切换 (2026-06-27 增):
//   0 = 1024 (原值, 方向编码器下 IP 只数 PULSE 上升沿, 1 物理线 = 1 计数)
//   1 = 4096 (真正交 mode 下 IP 4x 解码, 1 物理线 = 4 计数)
//   原始具体作用: motion_model.c:2368 `encoder_revs = pulse / ENCODER_LINES`,
//   pulse = encoder_get_count() = CNTR 寄存器读数, 所以 ENCODER_LINES 与 IP
//   解码倍数 严格对应. 改动上下 4x 以保证
//   encoder_revs 与物理转数一致.
#if ENCODER_MODE_QUAD
#define ENCODER_LINES       (4096.0f)
#else
#define ENCODER_LINES       (1024.0f)
#endif
#define MOTOR_GEAR_TEETH    (14.0f)
#define DRIVEN_GEAR_TEETH   (70.0f)
#define ENCODER_GEAR_TEETH  (30.0f) // M Model Encoder Gear
#define GEAR_RATIO          (DRIVEN_GEAR_TEETH / MOTOR_GEAR_TEETH) // 5.0
#define FOLLOWER_WHEEL_DIAMETER_CM  (5.8f)
#define FOLLOWER_PULSE_TO_CM        ((My_PI * FOLLOWER_WHEEL_DIAMETER_CM) / ENCODER_LINES)
#define MAX_WHEEL_RPM       (8000.0f)


// ----------------------------------------------------------------------------
// SECTION 3: Motion (Timing / Accel)
// ----------------------------------------------------------------------------
#define CONTROL_LOOP_DT        (0.005f) // 5ms 轮速内环节拍(s)
#define ANGLE_PID_LOOP_DT      (0.005f) // 5ms 姿态环节拍(s), 与速度环同拍
#define ODOM_LOOP_DT           (0.020f) // 20ms 里程/位置积分节拍(s)
#define MOVE_OUTER_LOOP_DT_MS  (20u)    // move_to_position_internal() 线程节拍(ms)
#define MOVE_OUTER_LOOP_DT_S   (0.020f) // move_to_position_internal() 线程节拍(s)
#define MAX_ACC_LINEAR      (15.0f)  // 底盘线速度命令斜坡上限(m/s^2)，作用于所有来源的 vx/vy 命令
#define MAX_ACC_ANGULAR     (8.0f)  // 底盘角速度命令斜坡上限(rad/s^2)，作用于所有来源的 omega 命令
// --- 刹车 Boost (Braking Boost) ---
// 触发条件: joystick+manual 全零指令 (target_vx==0 && target_vy==0 && target_omega==0)
// 即任何"停车"瞬态都触发, 不只到位停车 (含松手/段间停顿/视觉段切换)。
// 倍率作用于 update_motion_ramp() 的 acc_lin/acc_ang, 1.0=不 boost 回到匀减速。
// 调试: 觉得刹车太猛先降 BRAKE_ACC_BOOST_ANGULAR (角加速度阶跃最易饱和轮速环);
//       设 BRAKE_BOOST_ENABLED=0 可一键回退匀减速做 A/B 对比。
#define BRAKE_BOOST_ENABLED         (1)     // 1=启用刹车 boost, 0=关闭回到匀减速
#define BRAKE_ACC_BOOST_LINEAR      (1.0f)  // 全零指令时线加速度倍率
#define BRAKE_ACC_BOOST_ANGULAR     (1.5f)  // 全零指令时角加速度倍率
#define PID_dT              (0.005f) // 5ms speed loop


// ----------------------------------------------------------------------------
// SECTION 4: Position Loop
// ----------------------------------------------------------------------------
#define INHERITED_ANGLE_PROTECTION_SEGMENTS  (2)     // 二次发车后强制 INHERITED_ANGLE 的段数, 0=关闭
#define POS_KP      (-0.35f)   // 将位置误差(cm)映射为平移速度修正的比例增益
#define POS_KD      (-0.01f)  // 将误差变化率映射为平移速度修正的微分增益
#define POS_TOLERANCE (0.707f)  // 到位容差(cm)：约合半格对角线
#define POS_DEADBAND_CM_NORMAL  (0.707f)
#define POS_DEADBAND_CM_LONG    (0.707f)   // 长推箱: a_acc=6 起步软, 跟 NORMAL 共享 deadband
#define POS_DEADBAND_CM_SHORT   (0.707f)
#define POS_KP_TAPER_DIST_1     (6.0F)//(6.0f)
#define POS_KP_TAPER_DIST_2     (3.0F)//(3.0f)
#define POS_KP_TAPER_DIST_3     (1.5F)//(1.5f)
#define POS_KP_TAPER_SCALE_1    (1.0F)//(0.5f)
#define POS_KP_TAPER_SCALE_2    (1.0F)//(0.3f)
#define POS_KP_TAPER_SCALE_3    (1.0F)//(0.2f)
#define POS_KD_SHORT            (-0.01f)//-0.05
#define CALIB_POS_KP (0.01f)


// ----------------------------------------------------------------------------
// SECTION 6: Vision
// ----------------------------------------------------------------------------
#define VISUAL_DELAY_MS  (50)
// 视觉端发来的 DT 仅表示这帧测量在发送时的原始帧龄，MCU 侧再叠加固定残余链路延迟。
#define VISUAL_DELAY_BIAS_MS_DEFAULT  (20)
#define VISUAL_DELAY_MIN_MS           (20)
#define VISUAL_DELAY_MAX_MS           (100)
#define VISUAL_VEC_FILTER_ENABLED      (1)   // 视觉向量滤波开关：1=启用，0=禁用
#define VISUAL_CHECK_PROTOCOL_ENABLED  (0)   // 视觉协议检查开关：1=启用，0=禁用
#define VISUAL_VEC_FILTER_ALPHA        (0.40f) // EMA滤波系数，越小越平滑但延迟越大
#define VISUAL_VEC_RAW_DT_MAX_MS       (500)   // 允许的最大原始帧龄，超时报错
#define VISUAL_VEC_JUMP_REJECT_GRID    (1.50f) // 跳变门限：超过1.5格即拒绝该帧
#define VISUAL_TRACK_MEAS_CONFIDENCE   (0.70f) // 目标相关视觉观测默认置信度
#define VISUAL_GLOBAL_MEAS_CONFIDENCE  (0.95f) // 全局网格视觉观测默认置信度
#define VISUAL_GLOBAL_LIVE_MIN_CONFIDENCE (0.30f) // 串口 ABS 实时接入的最低置信度
#define VISUAL_GLOBAL_LIVE_MAX_AGE_MS  (500u)  // 串口 ABS 包在 MCU 侧允许的最大滞留时间
#define VISUAL_TRACK_MAX_CORRECTION_CM (30.0f) // 目标相关观测单次最大修正
#define VISUAL_GLOBAL_MAX_CORRECTION_CM (50.0f) // 全局观测单次最大修正
#define VISUAL_MEAS_MIN_CONFIDENCE     (0.05f)
#define VISUAL_MEAS_MAX_CONFIDENCE     (1.00f)
#define VISUAL_GRID_ARRIVAL_THRESHOLD   (0.30f)  // 到位阈值(格)：abs 与目标网格差 < 此值视为到达
#define VISUAL_GUIDE_MAX_ITERATIONS     (5)      // 最大视觉引导段数
#define VISUAL_GUIDE_SEGMENT_TIMEOUT_MS (10000u)  // 单段内层闭环超时(ms)
#define VISUAL_GUIDE_TOTAL_TIMEOUT_MS   (15000u) // 外层总超时(ms)
#define ABS_FRESHNESS_MAX_MS            (3000u)   // abs 快照最大允许年龄(ms)
#define VIS_GUIDE_SEGMENTS_PER_ACTION   (2)      // 单次高层动作内，视觉引导最多允许执行的段数
#define VIS_GUIDE_CONTINUE_MAX_ERROR_GRID (1.2f) // 允许续跑下一段的最大剩余网格误差(每轴)

#define VIS_GUIDE_SEGMENT_SCALE_1       (1.05f)  // 第1段：近满比例吃掉当前网格误差
#define VIS_GUIDE_SEGMENT_SCALE_2       (0.7f)  // 第2段：默认吃掉一半剩余网格误差
#define VIS_GUIDE_SEGMENT_SCALE_3       (0.5f)  // 第3段及兜底默认沿用最后一个显式配置
#define VIS_GUIDE_SEGMENT_ARRIVAL_1    (0.30f) // 第1段到位+轴锁释放阈值(格)
#define VIS_GUIDE_SEGMENT_ARRIVAL_2    (0.30f) // 第2段到位+轴锁释放阈值(格)
#define VIS_GUIDE_SEGMENT_ARRIVAL_3    (0.20f) // 第3段及兜底到位+轴锁释放阈值(格)
#define VIS_GUIDE_POSTCHECK_WAIT_NEW_FRAME_MS (5000u) // 段结束后等待新 ABS 帧的最长时长
#define VIS_GUIDE_POSTCHECK_STABLE_WINDOW_MS  (400u) // 停稳复检窗口时长
#define VIS_GUIDE_POSTCHECK_REQUIRED_HITS     (1u)   // 判定“到位”所需的连续命中帧数
#define VIS_GUIDE_POSTCHECK_MAX_SAMPLES       (10u)   // 稳定窗口内最多采样的新帧数
#define VIS_GUIDE_POSTCHECK_JUMP_MAX_GRID     (3.50f) // 仅用于拦截明显离群样本的单轴大跳变
#define VIS_GUIDE_POSTCHECK_CLUSTER_MAX_GRID  (1.5f) // 连续接受样本之间单轴允许的最大离散
#define VIS_GUIDE_POSTCHECK_OBSERVER_MAX_GRID (4.80f) // [P0-fix-5 2026-06-02 第三次放宽] 1.80 -> 2.40 -> 3.20 -> 4.80


// ----------------------------------------------------------------------------
// SECTION 7: Motion Bucket + Direction
// ----------------------------------------------------------------------------
// Bucket: 按距离 + 动作类型切档 (long_push / normal_move / short_slide)
#define MOTION_BUCKET_NORMAL  (0)
#define MOTION_BUCKET_LONG    (1)
#define MOTION_BUCKET_SHORT   (2)

// 2026-06-13 [bucket-judgment-euclid] SHORT 桶判定的欧几里得距离阈值 (dx²+dy²)
//   旧规则: dist == 1 (格数 / manhattan) 进 SHORT.
//   新规则: dx² + dy² ≤ SHORT_BUCKET_EUCLID_MAX_GRID_SQ.
//   当前值 2 = √2 格 (1 格斜对角) = 用户口径「≤ 20√2 cm」在
//     GRID_X_UNIT/GRID_Y_UNIT=20cm 下的直接映射:
//       √(1²+1²) × 20cm = √2 × 20cm = 20√2 cm ≈ 28.28cm. ✓ 数字对齐.
//   覆盖: 直 1 格 (dx²+dy²=1) + 斜 1 格 (dx²+dy²=2).
//   不覆盖: 直 2 格 (dx²+dy²=4).
//   当前行为变化: 零. 调研确认:
//     - solver 仅输出 UDLR 直行 (line 5094-5097), 直 1 格 dx²+dy²=1 等价 dist==1, 桶判定结果一致.
//     - 发车段实际距离 45/40cm → 四舍五入到 grid 整数 2 (serial_uart.c:2498) → dx²+dy²=4 → NORMAL,
//       跟旧强制 NORMAL 一致.
//     - 视觉引导段式闭环 (move_to_grid_visual_guided_float) 跑视觉引导时**不读切桶公式**, 沿用
//       g_motion_profile_bucket 当前值. 跟切桶判定公式无关.
//     - dock 拉回 (4+ grid 斜向, line 6568 注释) 走 visual_guided_float + NORMAL 桶, 不走切桶公式.
//   改动范围: solver 两处切桶判定 (semantic_solver_port.cpp:5117-5128 / 5600-5611)
//     + serial_uart.c 发车段 (2490+). 失败清理路径 (5670-5735 强制 NORMAL) 不动.
//   未来加斜向 solver action 类型时, 本阈值会自动覆盖 (无需再改).
#define SHORT_BUCKET_EUCLID_MAX_GRID_SQ  (2)

// Direction: 按当前运动方向正交切档 (forward_back / lateral)
//   2026-06-11: 加这个维度是为了承认麦轮平移比直行慢 (橡胶辊轴向滑动摩擦 vs 纯滚动),
//   让横向 v_max/a_acc 可以跟纵向独立 (直接改 g_profile_grid 横向 cell).
//   direction 是辅助维度, 不替代 bucket. profile 选择 = pick(bucket, direction).
//   2026-06-12 修复 v5: 之前判定按全局 U/D/L/R 字符, 等于把全局方向当车体方向, 但小车已旋 N 度,
//   车体坐标系下的 "前进/后退" 跟全局 U/D 已经不是一回事. 改成用 motion_dir_from_global_dxdy()
//   按 (dx,dy) × 车体 yaw 数学对的标准反投影, 按 |v_fwd_body| vs |v_left_body| 比较 (tie-break 纵向).
//   v5 关键点: 任务方向基于虚拟世界, 物理 yaw 转虚拟 yaw (α_virt = current_angle +
//   g_target_board_offset_deg 默认 180) 后再代入反投影, 跟 turn_to_angle 用的表达式对齐. 这样小车
//   旋了 90° 后, 全局 "D" (虚拟车体后退方向) 判定为 FORWARD_BACK, 跟车体坐标系物理意义一致.
//   历史: v1 (04ef3eb) 漏 grid→物理映射 + 沿用 line 2741-2742 不互逆反变换;
//         v3 (95a59ef, 已 revert) 反投影矩阵错 (假设 α=0 车头朝 +X);
//         v4 (8acf542) 公式对但忘了物理车头跟虚拟车头反装 180°, 没用 α_virt.
#define MOTION_DIR_FORWARD_BACK  (0)  // 纵向: 车体前进/后退方向 (|v_fwd_body| >= |v_left_body|)
#define MOTION_DIR_LATERAL       (1)  // 横向: 车体左右平移方向 (|v_left_body| >  |v_fwd_body|)

// 2026-07-01 [step3] 2 向 profile direction 派生自 4 向 g_speed_pid_direction — 不再独立存储.
//   motion_profile_direction_from_speed_pid() 映射 FORWARD/BACKWARD→FORWARD_BACK, LEFT/RIGHT→LATERAL.
//   历史: 原 g_motion_profile_direction 独立全局 + motion_dir_from_global_dxdy 判定函数已删
//   (9 个 setter 站点跟 4 向同步写入, 派生后冗余; 判定逻辑被 4 向 motion_speed_pid_dir_from_global_dxdy 覆盖).
extern int motion_profile_direction_from_speed_pid(void);

// 2026-07-01 [speed-pid-4way] 速度环 4 向 PID 方向档 (车体坐标系)
//   服务轮速环 Kp/Ki/Kd 按方向切换. 4 组参数 (前进/后退/左平移/右平移) 各含 4 轮, 由 solver/serial_uart
//   在切段时写入 g_speed_pid_direction, 速度环 ISR (PID_thread_entry_1) 据此懒加载对应 PID 组
//   (软切, 不清 Out/Error 状态, bumpless). profile 链路 (v_max/a_acc) 通过派生 helper 复用本变量.
//   判定: motion_speed_pid_dir_from_global_dxdy 走 grid→物理→车体反投影, 先取主轴 (|v_fwd| vs
//         |v_left|, tie-break 纵向), 再按主轴符号细分前后/左右.
#define SPEED_PID_DIR_FORWARD   (0)  // 前进  (主轴纵向, v_fwd  >= 0)
#define SPEED_PID_DIR_BACKWARD  (1)  // 后退  (主轴纵向, v_fwd  <  0)
#define SPEED_PID_DIR_LEFT      (2)  // 左平移 (主轴横向, v_left >= 0)
#define SPEED_PID_DIR_RIGHT     (3)  // 右平移 (主轴横向, v_left <  0)
#define SPEED_PID_DIR_COUNT     (4)
extern int g_speed_pid_direction;  // 默认 SPEED_PID_DIR_FORWARD, 跟现状行为一致
extern int motion_speed_pid_dir_from_global_dxdy(int dx, int dy);

// 当前比赛配置: 拆从动轮, 用纯 4 主动轮里程计
// FOLLOWER_DISABLED = 1 → 屏蔽从动轮相关代码路径, KF 位置源强制 0, 信任度调度强制 0
// FOLLOWER_DISABLED = 0 → 恢复从动轮 + KF 融合
// 改完重新编译即生效, 不需要动其他宏
// 历史: 2026-06-02 切换为 1 (拆从动轮); 调回 0 即可恢复从动轮 + KF 融合
#define FOLLOWER_DISABLED (1)

// [follower-as-odom 2026-06-03] 省赛 4 天倒计时实验路径 (跟 FOLLOWER_DISABLED 解耦)
//   1 = 从动轮 5/6 编码器积分直接作为 current_position 唯一来源
//       - 替代 observer_pose (4 主动轮解算) 反向写 current_position
//       - KF 不参与此路径 (KF.predict 仍跑, 状态不影响 current_position)
//       - 必须配合 FOLLOWER_DISABLED = 0 (否则 speed_control.c 把 encoder_data5/6 强制清零)
//       - 旋转期间 (position_integration_enabled = 0) 自动跳过
//   0 = 现状, current_position 来源 = observer_pose (4 主动轮解算) [默认]
//   终极回退 (任选, 改宏重编烧录即可):
//     A. 只回退新路径: 本宏改回 0
//     B. 回到省赛拆从动轮: FOLLOWER_DISABLED=1 + 本宏=0
//     C. 回到原版 (省赛前): 本宏=0 + FOLLOWER_DISABLED=0 + KF 信任度宏恢复原值
//   ⚠️ 配对警告: 本宏=1 时 FOLLOWER_DISABLED 必须=0, 否则两路 #if 互锁导致
//     current_position 永远不更新 (车停在原位不动). 现场改完务必重编后看
//     sdbg_pos_status 验证 X/Y 跟着主动轮动起来.
#define FOLLOWER_AS_ODOM_CURRENT (0)

// ============================================================
// 旋转陀螺仪漂移补偿 (2026-06-03) — C 兼容镜像
// ------------------------------------------------------------
// 完整说明见 semantic_solver_port.h 顶部。这里放一份 #ifndef 副本
// (默认值 0) 是为了: motion_model.h 是 My_all_headfile.h 链中的
// 纯 C 兼容头, .c 文件 (e.g. main.c) 都能 include 到 —
// semantic_solver_port.h 含 C++ class 定义, 不能被 .c 文件直接 include。
//
// 用户改宏: 改下面 4 行才是权威位置。
//   semantic_solver_port.h 那份是给 C++ 文件看的, .c 文件 (main.c) 走
//   My_all 链只能拿到这里这 4 行。改上面那 4 个值, 编译即生效。
// ============================================================
#ifndef ENABLE_TURN_DRIFT_CORRECTION
#define ENABLE_TURN_DRIFT_CORRECTION   0     // 0=关闭(默认), 1=启用
#endif
#ifndef TURN_DRIFT_K
#define TURN_DRIFT_K                   (0.005f)
#endif
#ifndef TURN_DRIFT_RETURN_THRESHOLD_DEG
#define TURN_DRIFT_RETURN_THRESHOLD_DEG (2.0f)
#endif
#ifndef TURN_DRIFT_RETURN_TIMEOUT_MS
#define TURN_DRIFT_RETURN_TIMEOUT_MS    (4000u)
#endif

#if FOLLOWER_DISABLED
// 拆从动轮模式: 位姿用 current_position (纯主动轮), KF 信任度强制 0
#define POSITION_SOURCE_KF_ENABLED (0)
#define FOLLOWER_TRUST_OVERRIDE    (0)
#define FOLLOWER_TRUST_PCT         (0)
#define FOLLOWER_TRUST_PCT_NORMAL  (0)
#define FOLLOWER_TRUST_PCT_LONG    (0)
#define FOLLOWER_TRUST_PCT_SHORT   (0)
#define FOLLOWER_TRUST_PCT_INHERITED_ANGLE (0)
#else
// 正常模式 (省赛后恢复): 用 KF 融合位姿, 信任度调度开启
#define POSITION_SOURCE_KF_ENABLED (1)
#define FOLLOWER_TRUST_OVERRIDE    (1)
#define FOLLOWER_TRUST_PCT         (100)
#define FOLLOWER_TRUST_PCT_NORMAL  (200)
#define FOLLOWER_TRUST_PCT_LONG    (300)
#define FOLLOWER_TRUST_PCT_SHORT   (80)
#define FOLLOWER_TRUST_PCT_INHERITED_ANGLE (150)
#endif

// ============================================================
// 从动轮信任度档位（调度层, 编译期可调, 运行期可改）
// ============================================================
// 背景：
//   当前的 simple_kf 是 2 状态（x, y）线性 KF：
//     - 预测步：4 个主动轮 → 麦轮逆运动学 → v_fwd/v_left → 推算位姿
//               系统承认"推算有偏"，每步把不确定性 P 涨 Q·dt
//     - 更新步：从动轮（5 号朝前、6 号朝侧）脉冲 → 实测位移 → 修正位姿
//               系统承认"实测有噪声"，用 R 表达对从动轮的"信任度"
//   KF 稳态增益 K = P / (P + R) 对 R 单调反比：
//     R ↑ → K ↓ → KF 越信主动轮推算（少采纳从动轮实测）
//     R ↓ → K ↑ → KF 越信从动轮实测
//   所以"调 R"等价于"调从动轮信任度"。
//
// 4 档分别对应调度层的 4 种段间场景：
//   NORMAL         默认段间（折中）
//   LONG           长距离 / 长推箱（信任从动轮 — 起步摩擦稳定, 数据干净）
//   SHORT          短贴箱侧移（降信 — 起步/摩擦不均, 从动轮抖动大）
//   INHERITED_ANGLE 二次发车后首 N 段（降信 — current_angle 继承偏差）
//
// 用法：
//   1. 改 FOLLOWER_TRUST_PCT_* 宏 → 重新编译即生效（全局调音）。
//   2. 调 motion_set_follower_trust_pct(pct) → 运行期改（不重置 KF）。
//   3. 串口 trust_set <pct> → 实时改, 调试用。
//
// 参考表（dt=0.02s 推算, 仅 X 轴, r_baseline=0.25）：
//   pct=0    → R=∞    → K_x≈0    → 纯主动轮里程计
//   pct=50   → R=0.50 → K_x≈0.80 → 主轮:从动 ≈ 20:80
//   pct=100  → R=0.25 → K_x≈0.88 → 现状
//   pct=150  → R=0.17 → K_x≈0.91
//   pct=200  → R=0.125→ K_x≈0.93
//   pct=300  → R=0.083→ K_x≈0.95 → 接近纯从动轮
//
// 影响范围：
//   - 仅缩放 R_follower_diag，Q_diag 保持原值
//   - KF init/reset 时用 FOLLOWER_TRUST_PCT 初值；运行期 motion_set_*
//     会原地重写 R_follower_diag, 不动 KF 状态 (P/x/y 不重置)
//   - 不影响视觉引导 / 位姿观测器 / 主动轮 PID 任何其他路径
//
// 2026-06-02 省赛: 当 FOLLOWER_DISABLED=1 时, 上面 5 个 PCT 宏被强制为 0
// (见顶部 #if FOLLOWER_DISABLED 块), 信任度调度自动失效.
// ============================================================

// --- Grid Motion ---


// [P0-fix-1 2026-06-02 第五版] 死区直接 = POS_TOLERANCE (0.707cm)
//   用户提议: 死区跟 tolerance 一致, 单一阈值, 逻辑统一.
//   死区范围 0.707cm 比之前 0.4/0.6cm 更宽, 控制律归零区更大, 震荡概率更低.
//   短段精度 = tolerance = 0.707cm, 直接是设计目标, 没有"deadband 0.4 vs tolerance 0.707"的余量.
//   三种桶 NORMAL/LONG/SHORT 各一个宏, 显式区分(虽然当前值都 = tolerance).

// [P0-fix-2 2026-06-02 替代方案] 分段 KP/KD 增益
//   背景: KF 滞后 0.3-0.5cm + KP=0.22 组合导致接近 0.7cm tolerance 时容易擦边死锁.
//         单纯放宽死区会牺牲精度(短段 ±1.5cm), 不如让接近时降速.
//   方案: 距离目标越近, KP/KD 越小. 软切换是控制论的正解, 比硬切 0 更优雅.
//   阈值: 6cm 内 0.5x, 3cm 内 0.15x, 1.5cm 内 0.03x. 最后 0.6cm 由 deadband 兜底.
//   效果: 1.5cm 内 KP=0.0066, err=0.5cm → P=0.33 cm/s, 5ms 移动 0.017cm, 远小于 ramp 7.5cm/s
//         车以 0.3 cm/s "舔"进 0.707 tolerance, KF 滞后 0.3cm 来得及收敛, 不擦边死锁.

// [P0-fix-2 2026-06-02] 短段 D 项增强
//   背景: 短段 (9,2) 无 lockH/lockV 标记, angle 在 84-89° 持续 ±2° 抖.
//         angle 误差通过 global_to_robot_vel 旋转矩阵反馈到 X 方向, 放大 X 位置震荡.
//   修法: 短段桶时把 KD 从 0.02 提到 0.05, 抑制 d_err 项 (即速度误差) 的抖动.
//         默认段不增强, 避免长段 over-damp 起步慢.

// 移动退出策略模式：
// 1. SAFE_CLASSIC：保留传统总超时 + 卡死保护，不启用视觉锁定失败。
// 2. VISUAL_LOCK_FAIL：关闭传统超时/卡死，启用视觉锁定失败。适合你当前“视觉判真值”的主工作模式。
// 3. EXPERIMENTAL_NO_VISUAL_FAIL：关闭传统超时/卡死，也关闭视觉锁定失败。适合观察“持续对抗收敛”。
#define MOVE_EXIT_MODE_SAFE_CLASSIC               (0)
#define MOVE_EXIT_MODE_VISUAL_LOCK_FAIL           (1)
#define MOVE_EXIT_MODE_EXPERIMENTAL_NO_VISUAL_FAIL (2)

#if MOVE_EXIT_MODE == MOVE_EXIT_MODE_SAFE_CLASSIC
#define MOVE_TOTAL_TIMEOUT_ENABLED          (1)     // 总超时保护开关：1=开启
#define MOVE_STUCK_EXIT_ENABLED             (1)     // 卡死退出开关：1=开启
#define MOVE_VISUAL_LOCK_FAIL_ENABLED       (0)     // 视觉锁定失败检测开关：0=关闭
#elif MOVE_EXIT_MODE == MOVE_EXIT_MODE_VISUAL_LOCK_FAIL
#define MOVE_TOTAL_TIMEOUT_ENABLED          (0)     // 总超时保护开关：0=关闭
#define MOVE_STUCK_EXIT_ENABLED             (0)     // 卡死退出开关：0=关闭
#define MOVE_VISUAL_LOCK_FAIL_ENABLED       (1)     // 视觉锁定失败检测开关：1=开启
#elif MOVE_EXIT_MODE == MOVE_EXIT_MODE_EXPERIMENTAL_NO_VISUAL_FAIL
#define MOVE_TOTAL_TIMEOUT_ENABLED          (0)     // 总超时保护开关：0=关闭
#define MOVE_STUCK_EXIT_ENABLED             (0)     // 卡死退出开关：0=关闭
#define MOVE_VISUAL_LOCK_FAIL_ENABLED       (0)     // 视觉锁定失败检测开关：0=关闭
#else
#error "Invalid MOVE_EXIT_MODE"
#endif

#define MOVE_TOTAL_TIMEOUT_MS               (15000u) // 总超时时间：15 秒
#define MOVE_STUCK_TIMEOUT_MS               (2000u)  // 卡死判定时间：2 秒
#define MOVE_STUCK_MIN_PROGRESS_CM          (0.5f)   // 卡死最小进度：0.5 cm
/* 软超时硬兜底: 无论 MOVE_EXIT_MODE 怎么选, 单段 move_to_position_internal
 * 都不允许跑超过 20 秒. EXPERIMENTAL_NO_VISUAL_FAIL 模式把传统超时全关了,
 * 这里是最后一道防线, 命中即 buzzer 莫斯码 51 + motion_cancel + ABORTED 退出.
 * 阈值 > MOVE_TOTAL_TIMEOUT_MS (15s), 老模式下永远先走 buzzer_try_send(3),
 * 该兜底只在实验模式下兜出沉默死循环. */
#define MOVE_SOFT_TIMEOUT_MS                (20000u) // 软超时硬兜底：20 秒
#define MOVE_VISUAL_LOCK_WINDOW_MS          (1200u)  // 视觉锁定判定窗口：1.2 秒
#define MOVE_VISUAL_LOCK_MIN_VISUAL_FRAMES  (4u)     // 最小有效视觉帧数：4 帧
#define MOVE_VISUAL_LOCK_MIN_POS_DELTA_CM   (0.5f)   // 最小位置变化：0.5 cm
#define MOVE_VISUAL_LOCK_MIN_ERROR_CM       (3.0f)   // 视觉误差门限：3 cm

// 视觉校准微调专用 P 增益

// 无逐帧 DT 时使用的默认总视觉延迟估计 (ms)。
// 用于位姿观测器历史队列回查的兜底值。
// 视觉连续偏差预处理：先做目标一致性/帧龄/跳变门控，再做轻量 EMA。
// 这里故意保持低延迟，主目标是给位姿观测器喂“低偏置、低抖动”的测量，
// 而不是把视觉链路做成重滤波器。

// --- 视觉引导段式闭环参数 ---
// 外层用 abs_row/abs_col 视觉锚定 + 到位判定；内层用纯编码器 PD 闭环。
                                                    //   1 grid ≈ 6cm 物理(屏幕比例压缩), 4.80 grid ≈ 28.8cm
                                                    //   背景: 新地图 debug.log 走 dock 引导 (11,14.25) [lockH] 段时 ABS 持续 stale
                                                    //         abs=(9.86, 10.10)  obs=(10.84, 14.74)  偏差 (0.98, 4.64) grid = (5.9cm, 27.8cm)
                                                    //         3.20 grid (19.2cm) 仍挡不住 4.64 grid (27.8cm), 4 秒 timeout 后 STALE_ABS continue denied.
                                                    //   治标: 把阈值拉到 4.80 grid, 给 4.64 grid 留 ~0.16 grid (0.96cm) 余量, 让 27.8cm 偏差能过.
                                                    //   副作用: 偏差 19-28cm 的 ABS 也会被信任, 位置精度大幅牺牲. 省赛先求不卡死, 赛后调 OpenART tracker.
                                                    //   同步调整: line 957-958 的 * 1.8f outlier 阈值等比放大 (5.76 -> 8.64 grid ≈ 51.8cm)

// ============================================================
// 纯视觉引导调试模式
// 总开关置 1 后，以下独立子开关逐项关闭干扰因素，
// 方便单独观察 N 段式视觉引导+里程计位置环的效果。
// ============================================================

#if VIS_GUIDE_DEBUG_PURE_MODE
#define VIS_GUIDE_DEBUG_SEGMENTS_N              (1)
#define VIS_GUIDE_DEBUG_DISABLE_OUTER_TIMEOUT   (1)
#define VIS_GUIDE_DEBUG_DISABLE_DATA_RETRY      (1)
#define VIS_GUIDE_DEBUG_DISABLE_MAX_ITERATIONS  (1)
#define VIS_GUIDE_DEBUG_DISABLE_DENIED          (1)
#define VIS_GUIDE_DEBUG_DISABLE_STALE_ABORT     (1)
#define VIS_GUIDE_DEBUG_DISABLE_POSE_DESYNC     (1)
#else
// 省赛临时 (2026-06-01): 7 个 abort 开关全开, 不管视觉/位姿/超时/段耗尽都继续推
// 用户决策: 推错位顶多罚时 30s/箱, 卡死直接 0 分 -> 推比不推强, 出问题手动抓车
// 配套行为: handle_pose_sync_after_motion 短路 return true (semantic_solver_port.cpp:5791),
//           move_to_grid_visual_guided_float 段间继续, SOFT_SYNC 静默纠位姿仍生效
// 副作用: 小车可能无限循环 (推完发现错位, 重新规划又偏, 再推)
// 回滚: 7 行 (1) 改回 (0), 7 行 diff
#define VIS_GUIDE_DEBUG_SEGMENTS_N              (2)
#define VIS_GUIDE_DEBUG_DISABLE_OUTER_TIMEOUT   (1)
#define VIS_GUIDE_DEBUG_DISABLE_DATA_RETRY      (1)
#define VIS_GUIDE_DEBUG_DISABLE_MAX_ITERATIONS  (1)
#define VIS_GUIDE_DEBUG_DISABLE_DENIED          (1)
#define VIS_GUIDE_DEBUG_DISABLE_STALE_ABORT     (1)
#define VIS_GUIDE_DEBUG_DISABLE_POSE_DESYNC     (1)
#endif

#if VIS_GUIDE_DEBUG_PURE_MODE
#undef  VIS_GUIDE_SEGMENTS_PER_ACTION
#define VIS_GUIDE_SEGMENTS_PER_ACTION           (VIS_GUIDE_DEBUG_SEGMENTS_N)
#endif

// --- 目标板安装朝向偏移（运行时） ---
// 目标板相对小车正前方的安装偏移角度（度）
// 0.0 = 目标板正装，180.0 = 目标板反装180°
// 不影响 IMU 航向，不影响底盘运动学。
// 仅用于 solver 虚拟航向与物理 IMU 航向之间的转换（turn_to_angle 等旋转逻辑）。
extern float g_target_board_offset_deg;

// 设置目标板安装偏移。
// 必须在 IMU 初始化后、首次 solver 旋转操作前调用一次。
// IMU 航向不受此函数影响，始终表示小车真实物理朝向。
void target_board_offset_init(float offset_deg);

// --- Constants ---

// 运动补偿系数（基于实验数据）

// --- 位姿观测器开关说明 ---
// POSE_OBSERVER_ENABLED: 观测器基础设施（死推算 + pose_observer_reset ABS 段间锚定
//   + motion_pose_get 位姿读取）。关停后停车精校准跳过、observer_pose 不从观测器同步。
// VISUAL_TRACK_CORRECTION_ENABLED: CAR rewind-replay 修正注入 + 160 帧历史写入。
//   仅当 POSE_OBSERVER_ENABLED=1 时生效。关停后观测器退化为「从 ABS 锚定点出发纯靠
//   编码器往前推」的里程计，视觉引导模式不受影响。
// 两个宏独立控制，运行时不可切换，改后重新编译。

// Control Loop Timing

// Acceleration Limits
// joystick_vel/manual_vel/last_body_v* 为底盘速度命令，按下游运动学使用 m/s / rad/s 解释。
// 这里限制的是 5ms update_motion_ramp() 里“命令变化率”的上限，属于底层执行器保护/平滑层，
// 不等于外层 move_to_position() 使用的 MotionProfileConfig.a_acc / a_dec。
// 两层关系应满足：
// 1. MotionProfileConfig 决定“这段路理论上希望怎样加减速”；
// 2. MAX_ACC_* 决定“底盘每个控制周期最多允许把命令改多快”。
// 因此 MAX_ACC_LINEAR 若大于外层 a_acc，通常不会成为瓶颈；若小于外层 a_acc，
// 实际起步会比规划更肉，表现为“规划想冲，但底盘命令被慢慢放出来”。
// current_position 与 observer_pose 坐标链路保持 cm；二者通过位置增益做量纲映射。

// Gearbox and Encoder Parameters

// Follower wheel direct-contact encoder constants
// Wheel: 58mm diameter, Encoder: 1024 pulses/rev
// Per-pulse displacement = π * 5.8cm / 1024 ≈ 0.01779 cm


// --- Data Structures ---
typedef struct {
    float x;
    float y;
    float z;
} CurrentPosition;

typedef struct {
    float x_cm;
    float y_cm;
    float theta_deg;
    float vx_body_cmps;
    float vy_body_cmps;
    uint32_t tick_ms;
    uint8_t valid;
} ObserverPose;

typedef struct {
    float x_cm;
    float y_cm;
    float theta_deg;
    float vx_body_cmps;
    float vy_body_cmps;
    uint32_t tick_ms;
} PoseHistoryNode;

typedef struct {
    float meas_x_cm;
    float meas_y_cm;
    float err_x_cm;
    float err_y_cm;
    uint32_t arrival_tick_ms;
    uint16_t delay_ms;
    uint8_t measurement_type;
    uint8_t source_type;
    float confidence;
    uint8_t valid;
} VisionPoseMeasurement;

typedef enum {
    VISION_MEAS_TYPE_NONE = 0,
    VISION_MEAS_TYPE_GLOBAL_GRID = 1,
    VISION_MEAS_TYPE_TRACK_TARGET_VEC = 2
} VisionMeasurementType;

typedef enum {
    VISION_MEAS_SOURCE_NONE = 0,
    VISION_MEAS_SOURCE_VISUAL_REL_TARGET = 1,
    VISION_MEAS_SOURCE_VISUAL_ABS_GRID = 2,
    VISION_MEAS_SOURCE_MANUAL_RESET = 3
} VisionMeasurementSourceType;

typedef enum {
    VISUAL_TARGET_PROTOCOL_IDLE = 0,
    VISUAL_TARGET_PROTOCOL_TRACK,
    VISUAL_TARGET_PROTOCOL_CHECK
} VisualTargetProtocolMode;

typedef struct {
    ObserverPose pose_now;
    PoseHistoryNode history[160];
    uint16_t history_head;
    uint16_t history_size;
    uint16_t history_dt_ms;
    uint16_t visual_delay_ms_default;
    uint8_t initialized;
} PoseObserver;

// --- Global Variables ---
typedef enum {
    MOTION_MODE_P2P = 0,
    MOTION_MODE_PURE_PURSUIT
} MotionMode;

// Pure Pursuit 预编译开关：置 0 从固件中完全移除 PP 代码

typedef enum {
    MOVE_RESULT_REACHED = 0,
    MOVE_RESULT_VISUAL_LOCKED_NOT_REACHED,
    MOVE_RESULT_TIMEOUT,
    MOVE_RESULT_STUCK,
    MOVE_RESULT_ABORTED,
    MOVE_RESULT_CANCELED,
    MOVE_RESULT_INVALID_TARGET,
    MOVE_RESULT_VISUAL_GUIDE_TIMEOUT,
    MOVE_RESULT_VISUAL_SEGMENT_LIMIT,
    MOVE_RESULT_VISUAL_SEGMENT_STALE_ABS,
    MOVE_RESULT_VISUAL_SEGMENT_DENIED,
    MOVE_RESULT_VISUAL_SEGMENT_FORCED_PASS
} MoveResult;

typedef struct {
    float v_max;                  // 巡航速度上限(m/s)
    float a_acc;                  // 起步加速度上限(m/s^2)
    float a_dec;                  // 末端减速度上限(m/s^2)
    float min_profile_distance;   // 启用完整梯形约束的最小段长(cm)
} MotionProfileConfig;

extern MotionProfileConfig g_profile_grid[3][2];
extern float g_pos_kp;
extern float g_pos_kd;
extern float g_pos_kd_short;
extern float g_pos_deadband_cm_normal;
extern float g_pos_deadband_cm_long;
extern float g_pos_deadband_cm_short;
extern float g_pos_taper_dist_1;
extern float g_pos_taper_dist_2;
extern float g_pos_taper_dist_3;
extern float g_pos_kp_taper_scale_1;
extern float g_pos_kp_taper_scale_2;
extern float g_pos_kp_taper_scale_3;
extern float g_pos_kd_taper_scale_1;
extern float g_pos_kd_taper_scale_2;
extern float g_pos_kd_taper_scale_3;
#if PWA_ENABLED
extern float g_pwa_move_delta_x_cm;
extern float g_pwa_move_delta_y_cm;
extern float g_pwa_move_target_dist_cm;
extern float g_pwa_move_speed_target_pulse;
#endif

typedef struct {
    float pos_DeadZoneThr;
    float vel_DeadZoneThr;
    float current_pos;
    float current_vel;
    float current_acc;
    float target_pos;
    float max_vel;
    float acc;
    float dec;
    float elapsed_s;
    float t_acc_s;
    float t_cruise_s;
    float t_dec_s;
    float t_total_s;
    float v_peak;
} MotionSpeedPlanner;

typedef struct {
    float start_x_cm;
    float start_y_cm;
    float total_dist_cm;
    float planned_dist_cm;
    float remain_dist_cm;
    float profile_speed_limit;
    MotionSpeedPlanner planner;
    int active_bucket;
    int active_direction;
    uint8_t valid;
    uint8_t speed_profile_valid;
} MotionProfileState;


typedef enum {
    VISUAL_GUIDE_REVIEW_IDLE = 0,
    VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME,
    VISUAL_GUIDE_REVIEW_STABLE_WINDOW,
    VISUAL_GUIDE_REVIEW_CAN_CONTINUE,
    VISUAL_GUIDE_REVIEW_STALE_ABS,
    VISUAL_GUIDE_REVIEW_DENIED,
    VISUAL_GUIDE_REVIEW_REACHED
} VisualGuideReviewState;

typedef struct {
    float remain_row_grid;
    float remain_col_grid;
    float sample_abs_row;
    float sample_abs_col;
    uint8_t valid;
    uint8_t can_continue;
    uint8_t completed_segments;
    uint8_t next_segment_index;
    uint8_t review_state;
    uint8_t hit_samples;
    uint8_t total_samples;
    int target_row_1based;
    int target_col_1based;
    float target_row_grid;
    float target_col_grid;
    uint32_t ref_seq;
    uint32_t last_seq;
    uint16_t no_new_abs_relax_total;
    uint16_t no_new_abs_relax_streak;
} VisualGuideSegmentStatus;

typedef struct {
    char next_dir;
    uint8_t allow_corner_keep_speed;
} MoveSegmentPreview;

// 位姿观测器编译期开关（独立控制观测器基础设施）：
// (1)=ON : 死推算 + pose_observer_reset ABS 锚定 + motion_pose_get 位姿读取
// (0)=OFF: 观测器完全关闭，纯编码器直通（停车精校准、视觉引导 ABS 锚定等失效）

// 视觉跟踪 CAR 修正注入开关（依赖 POSE_OBSERVER_ENABLED=1）：
// (1)=ON : move 循环中每 20ms 注入 OpenMV CAR rewind-replay 修正 + 160 帧历史写入
// (0)=OFF: 仅跳过 CAR 修正和 160 帧历史，观测器退化为纯编码器里程计（当前状态）

typedef enum {
    VISUAL_TARGET_TRACKING_DISABLED = 0,
    VISUAL_TARGET_TRACKING_ENABLED = 1
} VisualTargetTrackingSwitchState;

typedef enum {
    MOVE_TARGET_VISUAL_AB_DISABLED = 0,
    MOVE_TARGET_VISUAL_AB_ENABLED = 1
} MoveTargetVisualABSwitchState;

extern MotionMode current_motion_mode;
#if PP_ENABLED
extern float pure_pursuit_lookahead;
extern float costmap_inflation_radius;
extern volatile int pp_debug_abort_flag; // pp_stop 置位后用于中止正在运行的 pp_test 线程
#endif /* PP_ENABLED */

typedef struct {
    float x;
    float y;
} PathPoint;

extern CurrentPosition current_position;
#if ACCEL_ODOM_ENABLED
#define ACCEL_ODOM_SOURCE_NONE  (0u)
#define ACCEL_ODOM_SOURCE_IMU1  (1u)
#define ACCEL_ODOM_SOURCE_IMU2  (2u)

typedef struct {
    float acc_x_g;          /* filtered, offset-removed body X acceleration */
    float acc_y_g;          /* filtered, offset-removed body Y acceleration */
    float vel_x_cmps;       /* acceleration-integrated X velocity */
    float vel_y_cmps;       /* acceleration-integrated Y velocity */
    float dist_x_cm;        /* acceleration-integrated X distance for current active run */
    float dist_y_cm;        /* acceleration-integrated Y distance for current active run */
    uint8_t active;         /* current_angle_start_flag && position_integration_enabled */
    uint8_t initialized;    /* filter has received at least one sample */
    uint8_t source;         /* ACCEL_ODOM_SOURCE_* */
    uint32_t update_count;  /* accepted IMU acceleration samples */
} AccelOdomState;

extern volatile AccelOdomState g_accel_odom;
#endif
extern float current_angle;
extern float current_angle_xunji;
extern uint16 current_angle_start_flag;
// IMU1 init 成功 + PIT_CH1 注册后置 1. 融合模式下 IMU2 可据此在 IMU1 故障时接管积分.
extern volatile int g_imu1_alive;
#if IMU2_ENABLED
// IMU2 (第二套 IMU963RA, 2026-06-21 增) 物理独立, 命名 _b 后缀.
// current_angle_b / IMU_offset_b / gyro_*_dps_b 等 IMU2 全局仅在 IMU2_ENABLED=1 时存在.
//   extern + 定义都包 #if, IMU2_ENABLED=0 时**零 RAM / 零 ROM 开销** (DCE 完全消除).
// IMU_offset_b / gyro_*_dps_b 等 IMU2 专属全局仅在 imu963ra_b.h extern (跟随 IMU2_ENABLED),
//   因为 motion_model.c 不引用它们, 不需要在 motion_model.h 重复 extern.
// 共用 current_angle_start_flag 启停积分. 业务层姿态角始终是 current_angle;
// current_angle_b 只保留作 IMU2 自身默认角/监控辅助, solver 不直接读取它.
extern float current_angle_b;
// [陀螺源选择 2026-07-07] IMU2 角速度共享值.
//   PIT_CH3 (IMU2) 写入; FUSION 模式 PIT_CH1 读取求平均, IMU2_ONLY 模式用于调试显示.
//   volatile 保证可见性,
//   float 4 字节 ARM Cortex-M7 对齐读 atomic (单指令读, 无撕裂).
extern volatile float g_gyro_z_dps_b_shared;
// [IMU2 存活保护 2026-06-27] IMU2 init 成功后才置 1; FUSION 路径仅在 alive=1 时取
//   平均, 否则 fallback IMU1 单独积分. IMU2_ONLY 下 alive=0 表示没有可用角速度源.
//   写: imu963ra_b_thread, init 成功 + pit_interrupt_ms 返回后置 1.
//   读: PIT_CH1/PIT_CH3/调试 helper, volatile int ARM 单指令读 atomic.
extern volatile int g_imu2_alive;
#endif
float motion_gyro_z_dps_get(void);
extern uint8_t position_integration_enabled;
extern SimpleKF_t g_simple_kf;
// POSE_OBSERVER_ENABLED 宏（编译期常量），运行时不可切换。
// g_pose_observer_switch_state 已移除，改为 POSE_OBSERVER_ENABLED 宏。
extern VisualTargetTrackingSwitchState g_visual_target_tracking_switch_state;
extern MoveTargetVisualABSwitchState g_move_target_visual_ab_switch_state;
extern ObserverPose observer_pose;

// 角度 PID 变量
extern float SysAnglePID_out;
extern float SysAngleHoldPID_kp, SysAngleHoldPID_ki, SysAngleHoldPID_kd;
extern float SysAngleHoldPID_MaxI, SysAngleHoldPID_MaxO;
extern float SysAngleHoldPID_InputDeadZoneThr;
extern float SysAngleTurnPID_kp, SysAngleTurnPID_ki, SysAngleTurnPID_kd;
extern float SysAngleTurnPID_MaxI, SysAngleTurnPID_MaxO;
extern float SysAngleTurnPID_InputDeadZoneThr;
extern float SysAngleTurnFinePID_kp, SysAngleTurnFinePID_ki, SysAngleTurnFinePID_kd;
extern float SysAngleTurnFinePID_MaxI, SysAngleTurnFinePID_MaxO;
extern uint8 SysAnglePID_flag;
extern float AngleSetpoint;

// 麦轮状态
extern float mecanum_wheel_speed_rpm[4];
extern float last_body_vx, last_body_vy, last_body_omega;

// 当前生效桶 (运行期, 由 execute_plan_step_by_step 入口按 action 设置)
//   0 = NORMAL  默认段间
//   1 = LONG    PUSH dist>1
//   2 = SHORT   PUSH/MOVE dist<=1, 贴箱侧移
// g_is_long_push 仍保留为 backward-compat 别名 (只在 motion_model.c 内部使用).
extern int g_motion_profile_bucket;

// 2026-06-13 [visual-guide-dynamic-bucket] move_to_position_internal 主循环 (20ms tick)
//   按当前 dist 动态算 effective_bucket (dist ≤ √800 cm ≈ 28.28cm = SHORT, 否则沿用 g_motion_profile_bucket).
//   主函数 (move_to_grid_visual_guided_float) 在段 REACHED 时读这个值, 决定是否做 odom 复位
//   (P0-fix-3 短段后 odom/EKF 校正逻辑). 不重写 g_motion_profile_bucket 也不触发 trust 重写
//   (避免 KF R 抖动). 线程: 只在主线程读写, 无需加锁 (跟 g_motion_profile_bucket 同套约定).
extern int g_last_effective_bucket;

// --- Core Motion Functions ---
#if ACCEL_ODOM_ENABLED
void accel_odom_reset(void);
void accel_odom_update(float acc_x_g, float acc_y_g, uint8_t source, float dt_s);
AccelOdomState accel_odom_get(void);
#endif
void update_position(float speed_fl, float speed_fr, float speed_rl, float speed_rr, float dt);
void mecanum_apply_wheel_speed_rpm(const float w[4]);
void mecanum_update_closed_loop(void);
void update_motion_ramp(void); // 周期性速度 ramp 更新函数

// --- PID Control ---
#define MOTION_ANGLE_PID_MODE_HOLD  (0)
#define MOTION_ANGLE_PID_MODE_TURN  (1)
// TURN 动作执行期安全限幅:
//   PWA 的 tMO(SysAngleTurnPID_MaxO) 是 TURN 模式运行期变量;
//   turn_to_angle / turn_to_physical_angle / 旋转漂移归位会临时用本限幅让原地转向更柔,
//   退出时恢复 PWA 调出的 tMO。
#define ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT  (7.0f)
extern volatile int g_motion_angle_pid_mode;
void motion_angle_pid_set_mode(int mode);
int motion_angle_pid_get_mode(void);
void SysAnglePID_Control(float target_angle, float current_angle, float dt);
#if POSITION_LOOP_EXPERIMENT_ENABLED
int solver_turn_to_virtual_angle(float target_angle);
#endif

// --- High Level Move API ---
// 手动控制函数 (更新 manual 分量)
void move_forward_backward(float speed, uint32_t duration_ms);
void move_sideways(float speed, uint32_t duration_ms);
void spin(float angular_speed, uint32_t duration_ms);
void move_arc(float linear_speed, float radius, uint32_t duration_ms);
void move_manual_omnidirectional(float angle_deg, float speed, float omega, uint32_t duration_ms);
void move_stop(void); // 只停止手动运动

// 摇杆控制函数 (更新 joystick 分量)
void move_omnidirectional(float angle_deg, float speed, float omega, uint32_t duration_ms);
void motion_cancel_request(void);
void motion_cancel_clear(void);
int motion_cancel_is_requested(void);

// --- Grid Motion ---
MoveResult move_to_position(float target_x, float target_y);
// 连续坐标闭环，不要求目标可投影到合法网格，也不会请求视觉 TRACK 目标。
// 目前优先给 NOMAP 发车/离开发车区这类动作使用。
MoveResult move_to_position_continuous(float target_x, float target_y);
MoveResult move_to_grid(int row, int col);
// 视觉引导段式闭环：外层读 abs 视觉锚定 + 到位判定，内层纯编码器 PD。
// target_row_1based / target_col_1based 为 1-based 网格坐标（与 solver_next_target 同坐标系）。
MoveResult move_to_grid_visual_guided(int target_row_1based, int target_col_1based);
// 浮点网格版视觉引导：用于返航等需要直接对偏移后终点闭环的场景。
MoveResult move_to_grid_visual_guided_float(float target_row_1based, float target_col_1based);
#if ODOM_ONLY_MOTION_ENABLED
// 纯里程计浮点格点闭环：不读取/请求视觉，只复用当前位姿估计和位置环。
MoveResult move_to_grid_odom_only_float(float target_row_1based, float target_col_1based);
// 推箱任务用纯里程计折线闭环：把二维目标拆成 X/Y 两段，返航不走此入口。
MoveResult move_to_grid_odom_only_polyline_float(float target_row_1based, float target_col_1based);
#endif
// 单轴锁定仅建议在真实推箱段启用；非推箱动作应关闭以允许双轴共同收敛。
void visual_guide_set_axis_lock_enabled(uint8_t enable);
uint8_t visual_guide_is_axis_lock_enabled(void);
MoveResult move_by_string(const char* cmd_str);
#if PP_ENABLED
void move_pure_pursuit(PathPoint* path, int num_points);
#endif /* PP_ENABLED */
void set_current_position_from_grid(int row, int col);
void set_current_position_from_abs_grid(float row_1based, float col_1based);
int verify_position_with_openmv(int target_row, int target_col);
void calibrate_position_with_openart(int target_row, int target_col);
void visual_guide_debug_get_status(VisualGuideSegmentStatus *status);
void visual_guide_debug_clear_status(void);
void move_set_segment_preview(const MoveSegmentPreview *preview);
void move_clear_segment_preview(void);
const char* move_result_name(MoveResult result);
MoveResult move_debug_get_last_result(void);

// 二次发车里程计对齐 (2026-06-01): 清零 6 个编码器累加器 + reset KF/观测器。
// current_angle (陀螺仪航向) 保持不动,继承第一关完成后的值。
// 调用时机: 关卡完成、g_auto_run_count++ 之后,
//          start_zone_handoff_prepare_for_restart() (serial_uart.c) 内。
// 实现: 见 motion_model.c::reset_odometry_for_second_departure
void reset_odometry_for_second_departure(void);

// --- Pose Observer ---
// 编译期开关: POSE_OBSERVER_ENABLED（观测器基础设施）和 VISUAL_TRACK_CORRECTION_ENABLED（CAR 修正注入）
// 当前: 观测器运行（死推算 + 视觉引导 ABS 锚定），CAR rewind-replay 修正关闭。
void set_pose_observer_enabled(uint8_t enable);  // 已退化 no-op（编译期 POSE_OBSERVER_ENABLED）
uint8_t is_pose_observer_enabled(void);          // 返回 POSE_OBSERVER_ENABLED 宏值
// 读取”当前生效位姿”: motion_pose_get() / motion_pose_project_grid()
const ObserverPose* motion_pose_get(void);
// 推荐的新统一格点投影口，语义与 motion_pose_get 一致。
int motion_pose_project_grid(int *row, int *col);
// 以下 pose_observer_* 接口保留给现有代码兼容；
// 若写新代码，优先通过上面的统一读口/投影口接入当前生效位姿。
void pose_observer_init(float x_cm, float y_cm, float theta_deg);
void pose_observer_reset(float x_cm, float y_cm, float theta_deg);
const ObserverPose* pose_observer_get(void);
void pose_observer_predict(float vx_body_cmps, float vy_body_cmps, float theta_deg, uint32_t tick_ms);
int pose_observer_apply_vision(const VisionPoseMeasurement *meas);
int pose_observer_project_grid(int *row, int *col);
int build_vision_measurement_from_grid(VisionPoseMeasurement *meas, int row, int col, uint32_t now_tick_ms);
int build_vision_measurement_from_abs(VisionPoseMeasurement *meas, float abs_row, float abs_col, int dt_ms, float conf, uint32_t now_tick_ms);
int build_vision_measurement_from_vec(VisionPoseMeasurement *meas, float err_row, float err_col, int target_row, int target_col, uint32_t now_tick_ms);
void set_visual_target_tracking_enabled(uint8_t enable);
uint8_t is_visual_target_tracking_enabled(void);
void set_move_target_visual_ab_enabled(uint8_t enable);
uint8_t is_move_target_visual_ab_enabled(void);
int visual_track_target_start(int target_row, int target_col);
void visual_clear_target(void);
int visual_check_target_once(int target_row, int target_col);
uint8_t visual_debug_is_hold_mode(void);
int visual_debug_get_target_row(void);
int visual_debug_get_target_col(void);
const char* visual_debug_get_protocol_name(void);
uint32_t visual_debug_get_accept_seq_floor(void);
uint32_t visual_debug_get_last_applied_seq(void);
uint8_t visual_global_debug_get_status(uint32_t *rx_seq, uint32_t *applied_seq, uint32_t *age_ms, float *conf);

// --- Simple KF ---
void simple_kf_update_from_follower(void);
const SimpleKF_t* simple_kf_get_pose(void);

// --- Adaptive Trust (运行期从动轮信任度调度) ---
// 改 KF 当前 R_follower_diag, 不动 KF 状态 (P/x/y 不重置).
// pct<=0 时 R=∞ → 完全不信从动轮 (K=0). pct=300 → 现状.
void  motion_set_follower_trust_pct(int pct);
int   motion_get_follower_trust_pct(void);
// 把 trust pct 翻译成档位名 ("LONG" / "SHORT" / "NORMAL" / "INHERITED" / "CUSTOM(N)").
// 返回 static buffer, 不要长期持有.
const char* motion_trust_pct_name(int pct);
// 二次发车后"继承航向"保护段数: arm/consume 由 reset_odometry_for_second_departure
// 与 execute_plan_step_by_step 调度层调用.
void  motion_arm_inherited_angle_protection(void);
int   motion_get_inherited_angle_segments_remaining(void);
void  motion_consume_inherited_angle_protection(void);
// 把"段间桶 + 是否在保护段"翻译成要写入 KF 的 trust pct.
int   motion_trust_pct_for_segment(int bucket, int is_inherited_angle_segment);

// --- Helper Functions ---
void speed_set(void);
float regular_to_pulse(float omigw);
float pulse_to_regular(float pulse);
float follower_pulse_to_cm(int32 pulses);
float custom_angle_trs(int16 degree);

#ifdef __cplusplus
}
#endif

#endif
