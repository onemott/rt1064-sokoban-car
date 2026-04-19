#ifndef _MOTION_MODEL_H_
#define _MOTION_MODEL_H_
#include "common.h"
#include "PID.h"
#include "matrix_math.h"
#include "ekf_positioning.h"
#ifdef __cplusplus
extern "C" {
#endif

// --- Grid Motion ---

#define POS_KP      (-0.1f)  // 位置环比例增益（加入前馈后已减小）
#define POS_KD      (-0.01f)     // 位置环微分增益（速度曲线由前馈处理）
#define POS_TOLERANCE (0.707f)  // 到位容差：0.707 cm，约合半格对角线

// 移动退出策略模式：
// 1. SAFE_CLASSIC：保留传统总超时 + 卡死保护，不启用视觉锁定失败。
// 2. VISUAL_LOCK_FAIL：关闭传统超时/卡死，启用视觉锁定失败。适合你当前“视觉判真值”的主工作模式。
// 3. EXPERIMENTAL_NO_VISUAL_FAIL：关闭传统超时/卡死，也关闭视觉锁定失败。适合观察“持续对抗收敛”。
#define MOVE_EXIT_MODE_SAFE_CLASSIC               (0)
#define MOVE_EXIT_MODE_VISUAL_LOCK_FAIL           (1)
#define MOVE_EXIT_MODE_EXPERIMENTAL_NO_VISUAL_FAIL (2)
#define MOVE_EXIT_MODE                            MOVE_EXIT_MODE_EXPERIMENTAL_NO_VISUAL_FAIL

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
#define MOVE_VISUAL_LOCK_WINDOW_MS          (1200u)  // 视觉锁定判定窗口：1.2 秒
#define MOVE_VISUAL_LOCK_MIN_VISUAL_FRAMES  (4u)     // 最小有效视觉帧数：4 帧
#define MOVE_VISUAL_LOCK_MIN_POS_DELTA_CM   (0.5f)   // 最小位置变化：0.5 cm
#define MOVE_VISUAL_LOCK_MIN_ERROR_CM       (3.0f)   // 视觉误差门限：3 cm

// 前馈制动减速度
#define FF_DECEL    (0.0f)     // m/s^2, feedforward deceleration for v=sqrt(2*a*d)

// 视觉校准微调专用 P 增益
#define CALIB_POS_KP (0.01f)

// 无逐帧 DT 时使用的默认总视觉延迟估计 (ms)。
// 用于位姿观测器历史队列回查的兜底值。
#define VISUAL_DELAY_MS  (200)
// 视觉端发来的 DT 仅表示这帧测量在发送时的原始帧龄，MCU 侧再叠加固定残余链路延迟。
#define VISUAL_DELAY_BIAS_MS_DEFAULT  (150)
#define VISUAL_DELAY_MIN_MS           (20)
#define VISUAL_DELAY_MAX_MS           (400)
// 视觉连续偏差预处理：先做目标一致性/帧龄/跳变门控，再做轻量 EMA。
// 这里故意保持低延迟，主目标是给位姿观测器喂“低偏置、低抖动”的测量，
// 而不是把视觉链路做成重滤波器。
#define VISUAL_VEC_FILTER_ENABLED      (1)   // 视觉向量滤波开关：1=启用，0=禁用
#define VISUAL_CHECK_PROTOCOL_ENABLED  (0)   // 视觉协议检查开关：1=启用，0=禁用
#define VISUAL_VEC_FILTER_ALPHA        (0.40f) // EMA滤波系数，越小越平滑但延迟越大
#define VISUAL_VEC_RAW_DT_MAX_MS       (250)   // 允许的最大原始帧龄，超时报错
#define VISUAL_VEC_JUMP_REJECT_GRID    (1.50f) // 跳变门限：超过1.5格即拒绝该帧
#define VISUAL_TRACK_MEAS_CONFIDENCE   (0.70f) // 目标相关视觉观测默认置信度
#define VISUAL_GLOBAL_MEAS_CONFIDENCE  (0.95f) // 全局网格视觉观测默认置信度
#define VISUAL_GLOBAL_LIVE_MIN_CONFIDENCE (0.30f) // 串口 ABS 实时接入的最低置信度
#define VISUAL_GLOBAL_LIVE_MAX_AGE_MS  (250u)  // 串口 ABS 包在 MCU 侧允许的最大滞留时间
#define VISUAL_TRACK_MAX_CORRECTION_CM (12.0f) // 目标相关观测单次最大修正
#define VISUAL_GLOBAL_MAX_CORRECTION_CM (40.0f) // 全局观测单次最大修正
#define VISUAL_MEAS_MIN_CONFIDENCE     (0.05f)
#define VISUAL_MEAS_MAX_CONFIDENCE     (1.00f)

// --- Constants ---
#define WHEEL_RADIUS        (0.10316f) // 校准值：原始0.0315f * (65.5/20)
#define Lx                  (0.0900f) // 18cm / 2 = 9cm
#define Ly                  (0.1000f) // 20cm / 2 = 10cm
#define GRID_X_UNIT         (20.0f)   // 20cm per grid
#define GRID_Y_UNIT         (20.0f)   // 20cm per grid

// 运动补偿系数（基于实验数据）
#define FORWARD_CORRECTION  (1.0875f+0.02) // 纵向校准：实际45.5 / 理论40  越小越远
#define LATERAL_CORRECTION  (1.0563f+0.05) // 横向校准：实际84.5 / 理论80

// --- 位姿观测器总开关使用说明 ---
// 1. 统一开关入口: set_pose_observer_enabled(0/1)。
// 2. ENABLED 时，控制/格点投影/视觉修正按观测器主通道工作。
// 3. DISABLED 时，系统回退到 current_position + current_angle 直通位姿。
// 4. 新代码若要读取“当前生效位姿”，优先使用 motion_pose_get()/motion_pose_project_grid()。
// 5. verify_position_with_openmv() 和 calibrate_position_with_openart() 也受该开关约束。

// Acceleration Limits
#define MAX_ACC_LINEAR      (5.0f)    // m/s^2 (Increased for faster response)
#define MAX_ACC_ANGULAR     (8.0f)    // rad/s^2
#define CONTROL_LOOP_DT     (0.005f)  // 5ms Control Loop

// Gearbox and Encoder Parameters
#define ENCODER_LINES       (1024.0f)
#define MOTOR_GEAR_TEETH    (14.0f)
#define DRIVEN_GEAR_TEETH   (70.0f)
#define ENCODER_GEAR_TEETH  (30.0f) // M Model Encoder Gear
#define GEAR_RATIO          (DRIVEN_GEAR_TEETH / MOTOR_GEAR_TEETH) // 5.0
#define PID_dT              (0.005f) // 5ms speed loop

#define MAX_WHEEL_RPM       (8000.0f)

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

typedef enum {
    MOVE_RESULT_REACHED = 0,
    MOVE_RESULT_VISUAL_LOCKED_NOT_REACHED,
    MOVE_RESULT_TIMEOUT,
    MOVE_RESULT_STUCK,
    MOVE_RESULT_ABORTED,
    MOVE_RESULT_INVALID_TARGET
} MoveResult;

// 位姿观测器总开关:
// ENABLED  = 控制/投影/视觉修正走观测器主通道；
// DISABLED = 回退到 current_position + current_angle 直通位姿。
typedef enum {
    POSE_OBSERVER_DISABLED = 0,
    POSE_OBSERVER_ENABLED = 1
} PoseObserverSwitchState;

typedef enum {
    VISUAL_TARGET_TRACKING_DISABLED = 0,
    VISUAL_TARGET_TRACKING_ENABLED = 1
} VisualTargetTrackingSwitchState;

extern MotionMode current_motion_mode;
extern float pure_pursuit_lookahead;
extern float costmap_inflation_radius;
extern volatile int pp_debug_abort_flag; // Set by pp_stop to abort running pp_test thread

typedef struct {
    float x;
    float y;
} PathPoint;

extern EKF_t global_ekf;
extern CurrentPosition current_position;
extern float current_angle;
extern float current_angle_xunji;
extern uint16 current_angle_start_flag;
extern uint8_t position_integration_enabled;
// 当前总开关状态，建议通过 set_pose_observer_enabled()/is_pose_observer_enabled() 访问。
extern PoseObserverSwitchState g_pose_observer_switch_state;
extern VisualTargetTrackingSwitchState g_visual_target_tracking_switch_state;
extern ObserverPose observer_pose;

// Angle PID Variables
extern float SysAnglePID_out;
extern float SysAnglePID_kp, SysAnglePID_ki, SysAnglePID_kd;
extern float SysAPID_MaxI, SysAPID_MaxO;
extern float SysAnglePID_InputDeadZoneThr;
extern uint8 SysAnglePID_flag;
extern float AngleSetpoint;

// Mecanum State
extern float mecanum_wheel_speed_rpm[4];
extern float last_body_vx, last_body_vy, last_body_omega;

// --- Core Motion Functions ---
void update_position(float speed_fl, float speed_fr, float speed_rl, float speed_rr, float dt);
void mecanum_apply_wheel_speed_rpm(const float w[4]);
void mecanum_update_closed_loop(void);
void update_motion_ramp(void); // New periodic ramp function

// --- PID Control ---
void SysAnglePID_Control(float target_angle, float current_angle, float dt);

// --- High Level Move API ---
// Manual Control Functions (Update Manual Component)
void move_forward_backward(float speed, uint32_t duration_ms);
void move_sideways(float speed, uint32_t duration_ms);
void spin(float angular_speed, uint32_t duration_ms);
void move_arc(float linear_speed, float radius, uint32_t duration_ms);
void move_manual_omnidirectional(float angle_deg, float speed, float omega, uint32_t duration_ms);
void move_stop(void); // Stops manual movement only

// Joystick Control Functions (Update Joystick Component)
void move_omnidirectional(float angle_deg, float speed, float omega, uint32_t duration_ms);

// --- Grid Motion ---
MoveResult move_to_position(float target_x, float target_y);
// 连续坐标闭环，不要求目标可投影到合法网格，也不会请求视觉 TRACK 目标。
// 目前优先给 NOMAP 发车/离开发车区这类动作使用。
MoveResult move_to_position_continuous(float target_x, float target_y);
MoveResult move_to_grid(int row, int col);
MoveResult move_by_string(const char* cmd_str);
void move_pure_pursuit(PathPoint* path, int num_points);
void set_current_position_from_grid(int row, int col);
int verify_position_with_openmv(int target_row, int target_col);
void calibrate_position_with_openart(int target_row, int target_col);
const char* move_result_name(MoveResult result);
MoveResult move_debug_get_last_result(void);

// --- Pose Observer ---
// 统一开关入口：
// 1=启用观测器主通道；0=退回直通位姿。
// 会影响控制读取、格点投影、运动中的视觉更新，以及停车精校准入口。
void set_pose_observer_enabled(uint8_t enable);
uint8_t is_pose_observer_enabled(void);
// 推荐的新统一读口。
// 上层控制、规划、状态显示若想拿“当前生效位姿”，优先用它而不是直接读 observer_pose。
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

// --- Helper Functions ---
void speed_set(void);
float regular_to_pulse(float omigw);
float pulse_to_regular(float pulse);
float custom_angle_trs(int16 degree);

#ifdef __cplusplus
}
#endif

#endif
