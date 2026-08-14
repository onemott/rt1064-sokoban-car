#ifndef _SPEED_CONTROL_H_
#define _SPEED_CONTROL_H_
#include "common.h"
#include <PID.h>

#define ENCODER_1 (QTIMER2_ENCODER1)//右前轮
#define ENCODER_1_LSB (QTIMER2_ENCODER1_CH1_C3)
#define ENCODER_1_DIR (QTIMER2_ENCODER1_CH2_C4)
#define ENCODER_2 (QTIMER2_ENCODER2)//左前轮
#define ENCODER_2_LSB (QTIMER2_ENCODER2_CH1_C5)
#define ENCODER_2_DIR (QTIMER2_ENCODER2_CH2_C25)
#define ENCODER_3 (QTIMER1_ENCODER1)//右后轮
#define ENCODER_3_LSB (QTIMER1_ENCODER1_CH1_C0)
#define ENCODER_3_DIR (QTIMER1_ENCODER1_CH2_C1)
#define ENCODER_4 (QTIMER1_ENCODER2)//左后轮
#define ENCODER_4_LSB (QTIMER1_ENCODER2_CH1_C2)
#define ENCODER_4_DIR (QTIMER1_ENCODER2_CH2_C24)
// [pid-tuning-exclusive] 速度/角度/位置环独占调试模式
//   PID_TUNING_MODE_NONE           : 关闭调参独占模式, 正常比赛/任务流程; KEY5 可发车
//   PID_TUNING_MODE_WHEEL_SPEED    : 速度环调试; KEY4 走 one-shot 阶跃, KEY2 仍是涵道 toggle
//   PID_TUNING_MODE_CHASSIS_ANGLE  : 车身角度调试; KEY4 正向步进
//   PID_TUNING_MODE_WHEEL_POSITION : 单轮位置调试; KEY4 正向步进
//   调参独占模式下:
//     - KEY1/KEY3 在 ENABLE_DEPART_DIR_KEYS=1 时仍只做方向选择, 不触发速度阶跃
//       速度阶跃按车体方向解释: KEY3=FWD, KEY1=BACK;
//       未按 KEY1/KEY3 时: SWITCH3=HIGH -> 车体 LEFT, SWITCH3=LOW -> 车体 RIGHT
//     - KEY5 不启动发车流程; 若要用 KEY1/KEY3 + KEY5 调 HOLD 航向保持, 先设为 PID_TUNING_MODE_NONE
#define PID_TUNING_SELECTED_MODE            PID_TUNING_MODE_NONE

// [pid-tuning-wheel] 调试对象轮子
//   PID_TUNING_WHEEL_LF : 左前轮
//   PID_TUNING_WHEEL_RF : 右前轮
//   PID_TUNING_WHEEL_LB : 左后轮
//   PID_TUNING_WHEEL_RB : 右后轮
#define PID_TUNING_SELECTED_WHEEL           PID_TUNING_WHEEL_LF

// [speed-step-test] 速度环 one-shot 阶跃测试
//   KEY4: 空闲时按当前方向触发一次阶跃; 运行中再次按下立即归零取消
//   KEY1/KEY3: 若 ENABLE_DEPART_DIR_KEYS=1, 保持发车方向选择语义; 速度阶跃解释为 KEY3=FWD, KEY1=BACK
//   未按 KEY1/KEY3: SWITCH3=HIGH 时按小车自身 LEFT, SWITCH3=LOW 时按小车自身 RIGHT 平移阶跃
//   KEY2: 始终保留涵道风扇 toggle, 不参与速度阶跃
#define PID_TUNING_SPEED_STEP_PULSE         (20.0f)   // Same physical step as 50 pulse/5ms.
#define PID_TUNING_SPEED_STEP_TEST_ENABLED  (1)        // 1=启用 KEY4 one-shot; 0=退回 KEY4 手动累加 step
#define PID_TUNING_SPEED_STEP_HOLD_MS       (1000u)    // 单次阶跃保持时间, 到时自动 target=0

// [speed-step-target-mode] 阶跃目标施加方式
//   PID_TUNING_SPEED_STEP_TARGET_SELECTED : 只驱动 PID_TUNING_SELECTED_WHEEL, 适合单轮架空微调
//   PID_TUNING_SPEED_STEP_TARGET_ALL      : 四轮按共同逻辑目标同时阶跃, 适合带载宏观看一致性
#define PID_TUNING_SPEED_STEP_TARGET_SELECTED (0)
#define PID_TUNING_SPEED_STEP_TARGET_ALL      (1)
#define PID_TUNING_SPEED_STEP_TARGET_MODE     PID_TUNING_SPEED_STEP_TARGET_ALL

// [speed-step-view-wheel] PWA 单轮速度阶跃布局观察对象
//   可填 PID_TUNING_WHEEL_LF/RF/LB/RB; 默认跟随 PID_TUNING_SELECTED_WHEEL
//   仅 PWA_OSC_LAYOUT_MODE=PWA_OSC_LAYOUT_SPEED_STEP_SINGLE 时使用
#define PID_TUNING_SPEED_STEP_VIEW_WHEEL      PID_TUNING_SELECTED_WHEEL
#define PID_TUNING_ANGLE_STEP_DEG           (90.0f)
#define PID_TUNING_POSITION_STEP_COUNT      (800.0f)
#define PID_TUNING_POSITION_KP              (0.35f)
#define PID_TUNING_POSITION_KI              (0.000f)
#define PID_TUNING_POSITION_KD              (0.020f)
#define PID_TUNING_POSITION_MAX_INTEGRAL    (4000.0f)
#define PID_TUNING_POSITION_MAX_SPEED_PULSE (240.0f)

#if (PID_TUNING_SELECTED_MODE < PID_TUNING_MODE_NONE) || \
    (PID_TUNING_SELECTED_MODE > PID_TUNING_MODE_WHEEL_POSITION)
#error "PID_TUNING_SELECTED_MODE is invalid."
#endif

#if (PID_TUNING_SELECTED_WHEEL < PID_TUNING_WHEEL_LF) || \
    (PID_TUNING_SELECTED_WHEEL > PID_TUNING_WHEEL_RB)
#error "PID_TUNING_SELECTED_WHEEL is invalid."
#endif

#if (PID_TUNING_SPEED_STEP_TARGET_MODE != PID_TUNING_SPEED_STEP_TARGET_SELECTED) && \
    (PID_TUNING_SPEED_STEP_TARGET_MODE != PID_TUNING_SPEED_STEP_TARGET_ALL)
#error "PID_TUNING_SPEED_STEP_TARGET_MODE is invalid."
#endif

#define PID_TUNING_EXCLUSIVE_ENABLED (PID_TUNING_SELECTED_MODE != PID_TUNING_MODE_NONE)


extern float imu_gain;
extern float encoder_Left_F_speed ;
extern float encoder_Right_F_speed ;
extern float encoder_Left_B_speed  ;
extern float encoder_Right_B_speed ;

extern int32 encoder_data1_position ,encoder_data2_position ,encoder_data3_position ,encoder_data4_position;

// Updated PID Externs
extern PID_Incremental_t VLeft_F, VRight_F, VLeft_B, VRight_B;

typedef enum {
    PID_TUNING_MODE_NONE = 0,
    PID_TUNING_MODE_WHEEL_SPEED = 1,
    PID_TUNING_MODE_CHASSIS_ANGLE = 2,
    PID_TUNING_MODE_WHEEL_POSITION = 3,
} PidTuningMode;

typedef enum {
    PID_TUNING_WHEEL_LF = 0,
    PID_TUNING_WHEEL_RF = 1,
    PID_TUNING_WHEEL_LB = 2,
    PID_TUNING_WHEEL_RB = 3,
} PidTuningWheel;

typedef struct {
    float kp;
    float ki;
    float kd;
    float max_out;
} SpeedPidParams;


typedef struct {
    uint8_t enabled;
    uint8_t mode;
    uint8_t wheel;
    int8_t last_step_direction;
    float step_amplitude;
    float target;
    float feedback;
    float error;
    float controller_output;
    float kp;
    float ki;
    float kd;
    float max_out;
    uint32_t waveform_reset_token;
    uint8_t speed_step_running;
    uint8_t speed_step_target_mode;
    uint32_t speed_step_remaining_ms;
} PidTuningSnapshot;

extern int8 go_flag;
void Pid_Init(void);
void encoder_init(void);
extern int change_set_speed2;

extern int set_speed;
extern int change_set_speed;
void speed_set(void) ;

extern float step_size;
extern int32_t last_encoder_position;

void Pid_param_set(void) ;

void PID_thread_entry_1(void *arg);

extern float speed_P,speed_I,speed_D;
extern float speed_max_out;

// 2026-07-01 [speed-pid-4way] 4 向方向档速度 PID 参数表 — 索引 [direction][segment][wheel]. segment 用 BODY_COMP_SEGMENT_0/1/2
//   (motion_model.h) - 与 body bias/correction 同一种距离分段
//   (SEG0=0-50cm, SEG1=50-100cm, SEG2=>100cm), 运行期由 g_body_comp_segment 段初锁存.
//   wheel 顺序 LF/RF/LB/RB. direction 用 SPEED_PID_DIR_* (motion_model.h).
//   当前 FWD/BACK 两行相同，LEFT/RIGHT 保留各自实测差异；四个方向均独立存储.
//   speed_pid_get_params 返回当前生效 (方向,段) 行 (双哨兵守卫).
//   [4]/[3] 用字面量而非 SPEED_PID_DIR_COUNT/BODY_COMP_SEGMENT_COUNT
//   ([3] 必须等于 motion_model.h 的 BODY_COMP_SEGMENT_COUNT), 避免本头被未含
//   motion_model.h 的 TU 直接包含时编译失败.
extern SpeedPidParams g_speed_pid_params_dir[4][3][4];
// 按方向懒加载对应 PID 组到 4 个 PID 结构体 (软切: 只改 Kp/Ki/Kd/MaxOut, 保留 Out/Error 状态,
//   避免切段瞬间输出跳变). 由 Pid_Init 调一次 + ISR 检测到方向变化时调.
void speed_pid_apply_direction(int dir);
// [speed-pid-seg] 按 (方向, 距离段) 懒加载 - speed_pid_apply_direction 是其兼容包装
//   (段取 speed_pid_segment_current()). ISR 懒加载检测 (方向, 段) 任一变化时调本函数.
void speed_pid_apply_direction_segment(int dir, int seg);
// [speed-pid-seg] 当前生效距离段的唯一合法化入口 (g_body_comp_segment 越界兜底 SEG0).
//   PWA/menu 读写分段表统一走本函数取段.
int speed_pid_segment_current(void);
// [speed-pid-seg] PWA/menu 写入的广播入口: 单个 PID 字段广播到全部距离段
//   (调参链路无段选择通道, 广播保证任意段切换后调参值仍生效;
//   分段差异化数值只在 motion_parameter_defaults.h 按段改).
#define SPEED_PID_FIELD_KP      (0)
#define SPEED_PID_FIELD_KI      (1)
#define SPEED_PID_FIELD_KD      (2)
#define SPEED_PID_FIELD_MAX_OUT (3)
void speed_pid_params_broadcast(int dir, int wheel, int field, float val);
// 同上, bias 表广播: (dir, wheel) 偏置写到全部距离段.
void speed_setpoint_bias_broadcast(int dir, int wheel, float val);
#if OMNI_DIRECTION_EXPERIMENT_ENABLED && MOTION_HEADING_FRAME_FIX_ENABLED
// 仅供四向实验：四轮、ramp 和反馈均静止时，按本次方向把增量 PID 历史清零。
int speed_pid_reset_direction_at_rest(int dir);
#endif

// 2026-07-01 [speed-bias-4way] 方向档轮间设定值偏置表 [direction][segment][wheel].
//   wheel order LF/RF/LB/RB, in pulse/2ms (same frame as PID Target).
//   默认 4x3x4 全 0 = 零回归. 三重门 (总开关/调参绕开/车身运动门) 见 speed_control.c 顶部宏.
//   [4]/[3] 用字面量同 g_speed_pid_params_dir, 避免本头被未含 motion_model.h 的 TU 直接包含时编译失败.
extern float g_speed_setpoint_bias_dir[4][3][4];

// 2026-07-13 [speed-static-ff] 逐方向、逐轮静摩擦 PWM 前馈表 [direction][segment][wheel].
//   行顺序 FORWARD/BACKWARD/LEFT/RIGHT，中段 SEG0/1/2，列顺序 LF/RF/LB/RB，单位 PWM。
//   参数填非负幅值，实际符号跟随该轮 Target；初值由 motion_parameter_defaults.h 的
//   MOTION_ACTIVE_SPEED_STATIC_FF_PWM_INITIALIZER 决定，置 0 可关闭对应项。
extern float g_speed_static_ff_pwm[4][3][4];
/* Static HOLD feedforward hysteresis, in degrees. The gate is enabled only
 * when exit_deg > enter_deg > 0; zero defaults preserve current behavior. */
extern float g_speed_static_ff_hold_enter_deg;
extern float g_speed_static_ff_hold_exit_deg;
int speed_static_ff_hold_gate_is_blocked(void);

/* 速度环增强：前馈增益 + 交叉耦合增益 (2026-06-02)
 * 当前源码初值：g_speed_ff_gain=0.5f, g_speed_cc_gain=0.0f；两个结构总开关均为 0
 * 详见 speed_control.c 顶部注释 */
extern float g_speed_ff_gain;
extern float g_speed_cc_gain;

extern  int angle_finish_flag ;
void pid_timer_thread_example(void);

int pid_tuning_mode_is_enabled(void);
void pid_tuning_control_pre_update(void);
void pid_tuning_control_post_update(void);
void pid_tuning_apply_step(int direction);
void pid_tuning_apply_step_trigger(void);
void pid_tuning_get_snapshot(PidTuningSnapshot *snapshot);
const char *pid_tuning_mode_name(void);
const char *pid_tuning_wheel_name(void);
float pid_tuning_get_wheel_target(PidTuningWheel wheel);
float pid_tuning_get_wheel_feedback(PidTuningWheel wheel);
float pid_tuning_get_wheel_error(PidTuningWheel wheel);
float pid_tuning_get_wheel_output(PidTuningWheel wheel);
int16 speed_control_get_applied_pwm(PidTuningWheel wheel);
float pid_tuning_get_common_speed_target(void);
int pid_tuning_speed_step_direction(void);
const char *pid_tuning_speed_step_direction_name(void);
uint8_t pid_tuning_speed_step_is_running(void);
uint32_t pid_tuning_speed_step_remaining_ms(void);
const char *pid_tuning_last_step_name(void);
const SpeedPidParams *speed_pid_get_params(PidTuningWheel wheel);

/* ------------------------------------------------------------------
 * 速度环 WiFi 屏幕调试显示
 *   - 在 IPS_LINE0 ~ IPS_LINE13 行打印四轮速度环的目标/编码器/误差/
 *     PID 参数/运算输出/最终 PWM 等调试量；IPS_LINE14 保留给 Classic 错误诊断；
 *   - 不在任何主循环自动调用，按需在按键2 响应处独立触发；
 *   - 每次调用以相同坐标覆盖写入，无需额外清屏。
 * ------------------------------------------------------------------ */
void wifi_display_speed_loop_debug(void);

#endif
