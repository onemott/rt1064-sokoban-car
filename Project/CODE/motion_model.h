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

#define POS_KP      (-0.1f)  // Position P Gain (Reduced after adding feedforward)
#define POS_KD      (-0.01f)     // Position D Gain (Feedforward handles velocity profile)
#define POS_TOLERANCE (0.707f)  //

// 前馈制动减速度
#define FF_DECEL    (0.0f)     // m/s^2, feedforward deceleration for v=sqrt(2*a*d)

// 视觉校准微调专用 P 增益
#define CALIB_POS_KP (0.01f)
// --- Constants ---
#define WHEEL_RADIUS        (0.10316f) // 校准值：原始0.0315f * (65.5/20)
#define Lx                  (0.0900f) // 18cm / 2 = 9cm
#define Ly                  (0.1000f) // 20cm / 2 = 10cm
#define GRID_X_UNIT         (20.0f)   // 20cm per grid
#define GRID_Y_UNIT         (20.0f)   // 20cm per grid

// 运动补偿系数（基于实验数据）
#define FORWARD_CORRECTION  (1.0875f) // 纵向校准：实际45.5 / 理论40  越小越远
#define LATERAL_CORRECTION  (1.0563f) // 横向校准：实际84.5 / 理论80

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

// --- Global Variables ---
typedef enum {
    MOTION_MODE_P2P = 0,
    MOTION_MODE_PURE_PURSUIT
} MotionMode;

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
void move_to_position(float target_x, float target_y);
void move_to_grid(int row, int col);
void move_by_string(const char* cmd_str);
void move_pure_pursuit(PathPoint* path, int num_points);
void set_current_position_from_grid(int row, int col);
int verify_position_with_openmv(int target_row, int target_col);
void calibrate_position_with_openart(int target_row, int target_col);

// --- Helper Functions ---
void speed_set(void);
float regular_to_pulse(float omigw);
float pulse_to_regular(float pulse);
float custom_angle_trs(int16 degree);

#ifdef __cplusplus
}
#endif

#endif
