#include "My_all_headfile.h"

// --- Global Variables ---
MotionMode current_motion_mode = MOTION_MODE_PURE_PURSUIT; // Set to P2P as default ，other is "MOTION_MODE_PURE_PURSUIT;"
float pure_pursuit_lookahead = 15.0f; // Lookahead distance L_d (cm)
float costmap_inflation_radius = 12.0f; // Inflation radius (cm), half of diagonal
volatile int pp_debug_abort_flag = 0; // Set by pp_stop to request abort of running pp_test thread

EKF_t global_ekf;
CurrentPosition current_position = {0};
uint8_t position_integration_enabled = 1; // Default enabled

void set_position_integration(uint8_t enable) {
    position_integration_enabled = enable;
}
// Initial Grid Position
int initial_car_row = 0;
int initial_car_col = 0;

int g_is_long_push = 0;

float current_angle = 0.0f; // Initialized by IMU (zf_device_imu963ra.c)
float current_angle_xunji = 0;
uint16 current_angle_start_flag = 0;

// Angle PID Variables
float SysAnglePID_out = 0;
float SysAnglePID_kp = 0.5f;
float SysAnglePID_ki = 0.0f;
float SysAnglePID_kd = 0.04f;
float SysAPID_MaxI = 5.0f;
float SysAPID_MaxO = 20.0f;
uint8 SysAnglePID_flag = 0;
float AngleSetpoint = 0.0f; // Initialized by IMU (zf_device_imu963ra.c)

// PID Internal Config
float SysAnglePID_InputDeadZoneThr = 0.1f;

// Mecanum State
float mecanum_wheel_speed_rpm[4] = {0};
float last_body_vx = 0.0f, last_body_vy = 0.0f, last_body_omega = 0.0f;

// --- Velocity Components (Superposition) ---
static struct {
    float vx;
    float vy;
    float omega;
} joystick_vel = {0}, manual_vel = {0};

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
    
    // 3. Pulses per sec
    float pulses_per_sec = encoder_revs_per_sec * (ENCODER_LINES * 4.0f);
    
    return pulses_per_sec * PID_dT;
}

float pulse_to_regular(float pulse) {
    // Input: Encoder Pulses per PID_dT (5ms)
    // Output: Wheel Angular Velocity (Rad/s)
    
    // 1. Convert Pulses to Encoder Revs
    float encoder_revs = pulse / (ENCODER_LINES * 4.0f);
    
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

// --- Positioning ---
void update_position(float speed_fl, float speed_fr, float speed_rl, float speed_rr, float dt) {
    // 1. Inverse Kinematics for Mecanum (Robot Frame Velocities)
    // Robot Frame: Forward (vx), Left (vy)
    float v_fwd = (speed_fl + speed_fr + speed_rl + speed_rr) / 4.0f;
    float v_left = (-speed_fl + speed_fr + speed_rl - speed_rr) / 4.0f;

    // 底盘旋转180度修正：由于底盘物理反转，编码器反馈的速度方向也是反的
    // 并根据实验数据进行纵向和横向偏差补偿 (Odometry Path: Multiply)
    v_fwd = -v_fwd * FORWARD_CORRECTION;
    v_left = -v_left * LATERAL_CORRECTION;

    // 2. Direct Odometry Integration (High Stability)
    if (position_integration_enabled) {
        float alpha_rad = current_angle * DEGREE_TO_RAD;
        float cos_a = cosf(alpha_rad);
        float sin_a = sinf(alpha_rad);
        
        // Robot -> Global Transformation (matches prediction model)
        // Global X = Robot Fwd * sin(a) + Robot Left * cos(a)
        // Global Y = Robot Fwd * cos(a) - Robot Left * sin(a)
        float v_x_g = v_fwd * sin_a + v_left * cos_a;
        float v_y_g = v_fwd * cos_a - v_left * sin_a;
        
        // Integrate (cm/unit, 1m = 100 units)
        current_position.x += v_x_g * dt * 100.0f;
        current_position.y += v_y_g * dt * 100.0f;
        
        // Safety Clamping (10m range)
        current_position.x = func_limit_ab(current_position.x, -1000.0f, 1000.0f);
        current_position.y = func_limit_ab(current_position.y, -1000.0f, 1000.0f);
    }
}

// --- Mecanum Control ---
// --- Internal Helper: Calculate & Apply to Motors ---
static void apply_mecanum_kinematics(float vx, float vy, float omega)
{
    // 底盘旋转180度修正：由于底盘整体相对于车头旋转了180度，
    // 需要反转线速度 vx 和 vy 的方向。
    // 并根据实验数据进行纵向和横向偏差补偿 (Control Path: Divide)
    vx = -vx / FORWARD_CORRECTION;
    vy = -vy / LATERAL_CORRECTION;

    float sumL = Lx + Ly;
    // 1. Inverse Kinematics
    float w_fl = (vx - vy - sumL * omega) / WHEEL_RADIUS;
    float w_fr = (vx + vy + sumL * omega) / WHEEL_RADIUS;
    float w_rl = (vx + vy - sumL * omega) / WHEEL_RADIUS;
    float w_rr = (vx - vy + sumL * omega) / WHEEL_RADIUS;

    // 2. Apply to Global State (with Clamping & Gear Ratio)
    // IMPORTANT: The Gear Ratio here is for the MOTOR driving the WHEEL.
    // Motor Gear: 14T, Wheel Gear: 70T
    // Ratio = 70 / 14 = 5.0
    // Motor Speed = Wheel Speed * 5.0
    
    // BUT WAIT: The user observed spin(0.2, 2000) resulted in 90 deg rotation.
    // Theoretical: 0.2 rad/s * 2s = 0.4 rad = 22.9 deg.
    // Actual: 90 deg = 1.57 rad.
    // Discrepancy Factor: 1.57 / 0.4 = ~3.925 => ~4.0
    
    // This means the motors are spinning 4x FASTER than we think, OR the wheels are spinning 4x faster.
    // Why?
    // Maybe GEAR_RATIO definition was inverted or applied wrong?
    // clamp_rpm(w_fl * GEAR_RATIO) -> Sets target RPM.
    // If actual speed is 4x higher, maybe GEAR_RATIO should be smaller?
    // No, if we tell motor to spin at 100 RPM, and it results in 4x wheel speed...
    // Wait, the PID targets pulses.
    // Target Pulse = regular_to_pulse(Target Motor Speed).
    // regular_to_pulse uses (MOTOR/ENCODER) ratio.
    
    // Let's look at regular_to_pulse again.
    // encoder_revs = motor_revs * (14/30). (Motor 14T, Encoder 30T, both on Wheel 70T?? No)
    // Re-read user input: "Encoder gear (30T) meshes with Wheel gear (70T)"
    // Motor gear (14T) meshes with Wheel gear (70T).
    // So:
    // Wheel Speed = Motor Speed * (14/70) = Motor / 5
    // Wheel Speed = Encoder Speed * (30/70) = Encoder / 2.33
    // Therefore:
    // Motor / 5 = Encoder / 2.33
    // Encoder = Motor * (2.33 / 5) = Motor * (70/30 * 14/70) = Motor * (14/30).
    // So Encoder turns SLOWER than Motor (approx 0.46x).
    
    // If our code assumes Encoder = Motor * (14/30),
    // And we set Target Pulse based on this.
    // Pulse = Motor * (14/30) * ...
    
    // The spin discrepancy (4x faster) suggests we are feeding the PID a target that is too high, OR the feedback is too low.
    // Actually, if we want 0.2 rad/s wheel speed:
    // Motor Speed = 0.2 * 5 = 1.0 rad/s.
    // Target Pulse (per 5ms) = ...
    
    // Let's adjust the manual velocity command scale instead of the low-level physics if physics is correct.
    // User says "spin(0.2...)" -> 90 deg.
    // It implies the robot is overly sensitive.
    // This usually means the Wheel Radius or Gear Ratio in the Kinematics is wrong.
    // But we verified Radius and Dimensions.
    
    // Could it be the "regular_to_pulse" formula is wrong?
    // If "regular_to_pulse" returns a value 4x smaller than it should, the PID will drive the motor 4x faster to match it?
    // No, regular_to_pulse sets the TARGET. If target is small, motor is slow.
    // If target is big, motor is fast.
    // We are getting FAST motion (90 deg >> 23 deg).
    // So Target Pulse is TOO BIG.
    // Why is Target Pulse too big?
    // pulses = motor_speed * (14/30) * ...
    // Maybe the encoder is NOT 1024 lines? Maybe it's 512?
    // Or maybe the gear mesh is different?
    
    // Let's apply a heuristic correction factor to the KINEMATICS to match reality.
    // We will scale down the applied RPM by 4.0.
    
    float correction_factor = 1.0f; // 1.0 / 4.0
    mecanum_wheel_speed_rpm[0] = clamp_rpm(w_fl * GEAR_RATIO * correction_factor);
    mecanum_wheel_speed_rpm[1] = clamp_rpm(w_fr * GEAR_RATIO * correction_factor);
    mecanum_wheel_speed_rpm[2] = clamp_rpm(w_rl * GEAR_RATIO * correction_factor);
    mecanum_wheel_speed_rpm[3] = clamp_rpm(w_rr * GEAR_RATIO * correction_factor);


    // 3. Update Hardware
    speed_set();
}

// --- Acceleration Limiting Helper ---
static float apply_ramp(float target, float current, float max_acc, float dt) {
    float max_change = max_acc * dt;
    float diff = target - current;
    
    if (func_abs(diff) <= max_change) {
        return target;
    } else {
        return current + (diff > 0 ? max_change : -max_change);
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
    
    // Braking Boost
    if (target_vx == 0 && target_vy == 0 && target_omega == 0) {
        acc_lin *= 4.0f;
        acc_ang *= 4.0f;
    }
    
    last_body_vx = apply_ramp(target_vx, last_body_vx, acc_lin, CONTROL_LOOP_DT);
    last_body_vy = apply_ramp(target_vy, last_body_vy, acc_lin, CONTROL_LOOP_DT);
    last_body_omega = apply_ramp(target_omega, last_body_omega, acc_ang, CONTROL_LOOP_DT);
}

// --- Angle PID ---
void SysAnglePID_Control(float target_angle, float current_angle, float dt)
{
    if (isnan(current_angle) || isinf(current_angle)) return;
    
    static PID_Positional_t angle_pid;
    static int initialized = 0;
    
    // Check if params changed (simple check)
    static float last_kp=0;
    if (!initialized || last_kp != SysAnglePID_kp) {
        PID_Positional_Init(&angle_pid, SysAnglePID_kp, SysAnglePID_ki, SysAnglePID_kd, SysAPID_MaxI, SysAPID_MaxO);
        angle_pid.DeadZone = SysAnglePID_InputDeadZoneThr;
        initialized = 1;
        last_kp = SysAnglePID_kp;
    }
    
    // Force update dynamic parameters
    angle_pid.MaxOut = SysAPID_MaxO;
    angle_pid.MaxIntegral = SysAPID_MaxI;
    
    // Error calculation with wrap-around
    float error = target_angle - current_angle;
    while (error > 180) error -= 360;
    while (error < -180) error += 360;
    
    PID_Calculate_Positional(&angle_pid, error, 0);
    
    // Output assignment
    SysAnglePID_out = angle_pid.Out;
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

void move_to_position(float target_x, float target_y) {
    float last_err_x = 0;
    float last_err_y = 0;
    uint32_t start_tick = rt_tick_get();
    uint32_t last_tick = start_tick;
    int first_run = 1;

    // Stuck detection
    float last_pos_x = current_position.x;
    float last_pos_y = current_position.y;
    uint32_t last_move_tick = start_tick;

    while (1) {
        uint32_t current_tick = rt_tick_get();
        
        // 1. Total Timeout (15 seconds per grid move)
        if (current_tick - start_tick > 15000) {
            rt_kprintf("ERROR: move_to_position timeout at (%.1f, %.1f)\n", target_x, target_y);
            openmv_send_remap(); // 触发视觉端重扫地图
            buzzer_try_send(3); // Triple beep for error
            break;
        }

        float err_x = target_x - current_position.x;
        float err_y = target_y - current_position.y;
        float dist_sq = err_x*err_x + err_y*err_y;
        
        if (dist_sq < (POS_TOLERANCE * POS_TOLERANCE)) {
            break;
        }

        // 2. Stuck Detection (If moved less than 0.5cm in 2 seconds)
        float dist_moved_sq = (current_position.x - last_pos_x)*(current_position.x - last_pos_x) + 
                             (current_position.y - last_pos_y)*(current_position.y - last_pos_y);
        if (dist_moved_sq > 0.25f) { // 0.5cm threshold
            last_pos_x = current_position.x;
            last_pos_y = current_position.y;
            last_move_tick = current_tick;
        } else if (current_tick - last_move_tick > 2000) {
            rt_kprintf("ERROR: Robot stuck at (%.1f, %.1f) moving to (%.1f, %.1f)\n", 
                      current_position.x, current_position.y, target_x, target_y);
            openmv_send_remap(); // 卡死时触发视觉端重扫地图
            buzzer_try_send(2); // Double beep
            break; 
        }
        
        float dt = (float)(current_tick - last_tick) / 1000.0f; 
        if (dt < 0.001f) dt = 0.02f;
        last_tick = current_tick;

        float d_err_x = (first_run) ? 0.0f : (err_x - last_err_x) / dt;
        float d_err_y = (first_run) ? 0.0f : (err_y - last_err_y) / dt;
        first_run = 0;
        
        last_err_x = err_x;
        last_err_y = err_y;

        // --- Velocity Feedforward ---
        // 制动曲线: v = sqrt(2 * a * d)，物理含义：当前距离下能刹停的最大速度
        float dist = sqrtf(err_x * err_x + err_y * err_y);
        float max_speed = g_is_long_push ? 0.4f : 1.0f;
        float ff_speed = sqrtf(2.0f * FF_DECEL * dist);
        if (ff_speed > max_speed) ff_speed = max_speed;
        float v_ff_x = 0.0f, v_ff_y = 0.0f;
        if (dist > 0.1f) {
            v_ff_x = -(err_x / dist) * ff_speed;
            v_ff_y = -(err_y / dist) * ff_speed;
        }

        // --- Feedforward + Feedback ---
        float v_x_g = v_ff_x + err_x * POS_KP + d_err_x * POS_KD;
        float v_y_g = v_ff_y + err_y * POS_KP + d_err_y * POS_KD;
        
        // --- Speed Limit (Safety) ---
        float v_mag = sqrtf(v_x_g*v_x_g + v_y_g*v_y_g);
        if (v_mag > max_speed) {
            v_x_g = (v_x_g / v_mag) * max_speed;
            v_y_g = (v_y_g / v_mag) * max_speed;
        }
        
        float r_v_fwd, r_v_left;
        global_to_robot_vel(v_x_g, v_y_g, current_angle, &r_v_fwd, &r_v_left);
        
        joystick_vel.vx = r_v_fwd;
        joystick_vel.vy = r_v_left;
        SysAnglePID_flag = 1;
        joystick_vel.omega = 0.0f; 
        rt_thread_mdelay(20);
    }
    
    joystick_vel.vx = 0;
    joystick_vel.vy = 0;
    joystick_vel.omega = 0;
    update_motion_state();
}

void move_to_grid(int row, int col) {
    float target_x = (float)(col + 1) * GRID_X_UNIT;
    float target_y = (float)(row + 1) * GRID_Y_UNIT;
    move_to_position(target_x, target_y);
}

// 位置校验函数：与OpenMV通信校正位置
// 返回值：1=MATCH, 0=MISMATCH并已校正, -1=超时失败
// Position interpolation helper for Pure Pursuit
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

void move_pure_pursuit(PathPoint* path, int num_points) {
    if (num_points < 1) return;
    
    int current_segment = 0;
    PathPoint final_point = path[num_points - 1];
    
    uint32_t start_tick = rt_tick_get();
    uint32_t last_tick = start_tick;
    
    float last_pos_x = current_position.x;
    float last_pos_y = current_position.y;
    uint32_t last_move_tick = start_tick;

    while (1) {
        uint32_t current_tick = rt_tick_get();
        
        // Abort flag check (set by pp_stop command)
        if (pp_debug_abort_flag) {
            rt_kprintf("move_pure_pursuit: aborted by pp_stop\n");
            break;
        }
        
        // Total timeout (e.g. 30 seconds for a whole path)
        if (current_tick - start_tick > 30000) {
            rt_kprintf("ERROR: move_pure_pursuit timeout\n");
            openmv_send_remap();
            buzzer_try_send(3);
            break;
        }

        float err_x = final_point.x - current_position.x;
        float err_y = final_point.y - current_position.y;
        float dist_sq = err_x*err_x + err_y*err_y;
        
        // Reached the final point
        if (dist_sq < (POS_TOLERANCE * POS_TOLERANCE)) {
            break;
        }
        
        // Stuck detection
        float dist_moved_sq = (current_position.x - last_pos_x)*(current_position.x - last_pos_x) + 
                             (current_position.y - last_pos_y)*(current_position.y - last_pos_y);
        if (dist_moved_sq > 0.25f) {
            last_pos_x = current_position.x;
            last_pos_y = current_position.y;
            last_move_tick = current_tick;
        } else if (current_tick - last_move_tick > 2000) {
            rt_kprintf("ERROR: Robot stuck in pure pursuit at (%.1f, %.1f)\n", current_position.x, current_position.y);
            openmv_send_remap();
            buzzer_try_send(2);
            break; 
        }

        // Get lookahead point
        PathPoint lookahead = get_lookahead_point(path, num_points, current_position.x, current_position.y, pure_pursuit_lookahead, &current_segment);
        
        // Calculate velocity vector towards lookahead point
        float lx = lookahead.x - current_position.x;
        float ly = lookahead.y - current_position.y;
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
        global_to_robot_vel(v_x_g, v_y_g, current_angle, &r_v_fwd, &r_v_left);

        // Second abort check: narrow the window between pp_stop and velocity write
        if (pp_debug_abort_flag) {
            rt_kprintf("move_pure_pursuit: aborted by pp_stop (pre-write)\n");
            break;
        }

        joystick_vel.vx = r_v_fwd;
        joystick_vel.vy = r_v_left;
        SysAnglePID_flag = 1;
        joystick_vel.omega = 0.0f; 
        
        rt_thread_mdelay(20);
    }
    
    joystick_vel.vx = 0;
    joystick_vel.vy = 0;
    joystick_vel.omega = 0;
    update_motion_state();
}

int verify_position_with_openmv(int target_row, int target_col) {
    char cmd[32];
    int max_attempts = 3;
    
    for (int attempt = 0; attempt < max_attempts; attempt++) {
        // 1. 清除上次响应
        position_check_response_ready = false;
        position_check_response_type = 0;
        
        // 2. 发送校验请求
        snprintf(cmd, sizeof(cmd), "$CHECK$%d,%d\n", target_row, target_col);
        uart_putstr(USART_8, (const int8*)cmd);
        
        // 3. 等待响应（超时1500ms）
        int timeout_ms = 1500;
        int waited = 0;
        while (!position_check_response_ready && waited < timeout_ms) {
            rt_thread_mdelay(10);
            waited += 10;
        }
        
        if (!position_check_response_ready) {
            rt_kprintf("位置校验超时(尝试%d/%d)\n", attempt + 1, max_attempts);
            openmv_send_remap(); // 单次通信超时尝试重置视觉状态
            continue;
        }
        
        // 4. 处理响应
        if (position_check_response_type == 1) {
            rt_kprintf("位置校验成功: (%d,%d)\n", target_row, target_col);
            return 1;
        } 
        else if (position_check_response_type == 2) {
            int real_row = position_check_real_row;
            int real_col = position_check_real_col;
            
            rt_kprintf("位置校正: 期望(%d,%d) 实际(%d,%d)\n", 
                      target_row, target_col, real_row, real_col);
            
            // 简单直接的位置重置逻辑
            current_position.x = (float)(real_col + 1) * GRID_X_UNIT;
            current_position.y = (float)(real_row + 1) * GRID_Y_UNIT;
            
            // 同时更新 EKF 作为备份观察（可选）
            ekf_init_async(&global_ekf, current_position.x / 100.0f, current_position.y / 100.0f, current_angle * DEGREE_TO_RAD);
            return 0;
        }
    }
    
    rt_kprintf("警告: 位置校验失败，继续重试\n");
    openmv_send_remap(); // 最终校验失败强制重扫地图
    return -1;
}

void move_by_string(const char* cmd_str) {
    if (!cmd_str) return;
    
    // Determine current grid estimation
    int cur_col = (int)((current_position.x + GRID_X_UNIT/2) / GRID_X_UNIT) - 1;
    int cur_row = (int)((current_position.y + GRID_Y_UNIT/2) / GRID_Y_UNIT) - 1;
    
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
        
        // Execute long move
        move_to_grid(cur_row, cur_col);
        
        // Advance pointer
        p += count;
    }
}

extern int openmv_car_row;
extern int openmv_car_col;
extern float openmv_car_dr;
extern float openmv_car_dc;

volatile bool g_is_calibrating = false;

void calibrate_position_with_openart(int target_row, int target_col) {
    // 0. Ensure no manual velocity interference
    move_stop();
    g_is_calibrating = true;

    // 1. Tell OpenART the target
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "$CHECK$%d,%d\n", target_row, target_col);
    uart_putstr(USART_8, (const int8*)cmd);

    // 2. Loop and read VEC from openmv_car_dr, openmv_car_dc
    int stable_count = 0;
    
    while (1) {
        // openmv_car_dr is row error (y direction), openmv_car_dc is col error (x direction)
        float err_y = openmv_car_dr * GRID_Y_UNIT;
        float err_x = openmv_car_dc * GRID_X_UNIT;

        if (fabs(err_x) < 1.0f && fabs(err_y) < 1.0f) {
            stable_count++;
            if (stable_count >= 10) {
                break;
            }
        } else {
            stable_count = 0;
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

        joystick_vel.vx = r_v_fwd;
        joystick_vel.vy = r_v_left;
        joystick_vel.omega = 0;
        SysAnglePID_flag = 1;

        rt_thread_mdelay(10);
    }

    // 3. Stop
    joystick_vel.vx = 0;
    joystick_vel.vy = 0;
    joystick_vel.omega = 0;
    g_is_calibrating = false;

    // 4. Reset internal position exactly to theoretical grid center
    current_position.x = (float)(target_col + 1) * GRID_X_UNIT;
    current_position.y = (float)(target_row + 1) * GRID_Y_UNIT;
}

void set_current_position_from_grid(int row, int col) {
    initial_car_row = row;
    initial_car_col = col;
    
    // Sync OpenMV "Real" coordinates to initial guess until actual data arrives
    openmv_car_row = row;
    openmv_car_col = col;
    
    current_position.x = (float)(col + 1) * GRID_X_UNIT;
    current_position.y = (float)(row + 1) * GRID_Y_UNIT;
    
    // 关键修复：同步网格坐标到 EKF 状态机 (cm -> m)
    // 使用当前角度作为 EKF 初始航向
    // 使用异步初始化，避免在中断线程中直接修改导致 EKF 线程矩阵运算异常
    ekf_init_async(&global_ekf, current_position.x / 100.0f, current_position.y / 100.0f, current_angle * DEGREE_TO_RAD);
    
    rt_kprintf("Position and EKF synced to Grid(%d, %d), Angle: %d\n", row, col, (int)current_angle);
}

void move_debug(int argc, char** argv) {
    if (argc > 1) {
        move_by_string(argv[1]);
    } else {
        rt_kprintf("Usage: move_debug [UUUDDRL]\n");
    }
}
MSH_CMD_EXPORT(move_debug, manual grid move debug);

void pos_status(void) {
    rt_kprintf("Current Position: X=%d, Y=%d (cm)\n", (int)current_position.x, (int)current_position.y);
    rt_kprintf("Estimated Grid: Row=%d, Col=%d\n", 
              (int)((current_position.y + GRID_Y_UNIT/2) / GRID_Y_UNIT) - 1,
              (int)((current_position.x + GRID_X_UNIT/2) / GRID_X_UNIT) - 1);
    rt_kprintf("Current Angle: %d (deg)\n", (int)current_angle);
    rt_kprintf("Angle PID: %s, Setpoint: %d\n", SysAnglePID_flag ? "ON" : "OFF", (int)AngleSetpoint);
}
MSH_CMD_EXPORT(pos_status, get current position status);

void pos_reset(int argc, char** argv) {
    if (argc < 3) {
        rt_kprintf("Usage: pos_reset <row> <col>\n");
        return;
    }
    int row = atoi(argv[1]);
    int col = atoi(argv[2]);
    set_current_position_from_grid(row, col);
}
MSH_CMD_EXPORT(pos_reset, reset position to grid);

void pos_goto(int argc, char** argv) {
    if (argc < 3) {
        rt_kprintf("Usage: pos_goto <row> <col>\n");
        return;
    }
    int row = atoi(argv[1]);
    int col = atoi(argv[2]);
    rt_kprintf("Moving to Grid(%d, %d)...\n", row, col);
    move_to_grid(row, col);
    rt_kprintf("Arrival at target.\n");
}
MSH_CMD_EXPORT(pos_goto, move to target grid);

// ============================================================
// Pure Pursuit Debug MSH Commands
// ============================================================

// --- pp_test thread context ---
#define PP_TEST_MAX_POINTS 16
static PathPoint s_pp_test_path[PP_TEST_MAX_POINTS];
static int       s_pp_test_num_points = 0;
static volatile int s_pp_test_running = 0;

static void pp_test_thread_entry(void* param) {
    s_pp_test_running = 1;
    rt_kprintf("[pp_test] thread started, %d points\n", s_pp_test_num_points);
    move_pure_pursuit(s_pp_test_path, s_pp_test_num_points);
    rt_kprintf("[pp_test] thread finished\n");
    s_pp_test_running = 0;
}

void pp_test(int argc, char** argv) {
    // argv[1..] are pairs: row col row col ...
    if (argc < 3 || (argc - 1) % 2 != 0) {
        rt_kprintf("Usage: pp_test <row1> <col1> [row2 col2 ...]\n");
        rt_kprintf("  Example: pp_test 0 0 1 0 2 0\n");
        return;
    }

    int num_pts = (argc - 1) / 2;
    if (num_pts > PP_TEST_MAX_POINTS) {
        rt_kprintf("[pp_test] ERROR: too many points (max %d)\n", PP_TEST_MAX_POINTS);
        return;
    }

    for (int i = 0; i < num_pts; i++) {
        int row = atoi(argv[1 + i * 2]);
        int col = atoi(argv[2 + i * 2]);
        // Grid -> World coordinate (same convention as move_to_grid)
        s_pp_test_path[i].x = (float)(col + 1) * GRID_X_UNIT;
        s_pp_test_path[i].y = (float)(row + 1) * GRID_Y_UNIT;
        rt_kprintf("  [pp_test] point[%d]: grid(%d,%d) -> world(%.1f, %.1f)cm\n",
                   i, row, col, s_pp_test_path[i].x, s_pp_test_path[i].y);
    }
    s_pp_test_num_points = num_pts;

    // Guard: reject if a previous pp_test thread is still running
    if (s_pp_test_running) {
        rt_kprintf("[pp_test] pp_test is already running, use pp_stop first\n");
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
        rt_kprintf("[pp_test] ERROR: failed to create thread\n");
        return;
    }
    rt_thread_startup(tid);
    rt_kprintf("[pp_test] thread launched (use pp_stop to abort)\n");
}
MSH_CMD_EXPORT(pp_test, pure pursuit path test: pp_test row1 col1 [row2 col2 ...]);

void pp_lookahead(int argc, char** argv) {
    if (argc < 2) {
        rt_kprintf("pp_lookahead: current = %.2f cm\n", pure_pursuit_lookahead);
    } else {
        float val = (float)atof(argv[1]);
        if (val <= 0.0f) {
            rt_kprintf("[pp_lookahead] ERROR: distance must be > 0\n");
            return;
        }
        pure_pursuit_lookahead = val;
        rt_kprintf("[pp_lookahead] set to %.2f cm\n", pure_pursuit_lookahead);
    }
}
MSH_CMD_EXPORT(pp_lookahead, get/set pure pursuit lookahead distance (cm));

void motion_mode(int argc, char** argv) {
    if (argc < 2) {
        rt_kprintf("motion_mode: current = %d (%s)\n",
                   (int)current_motion_mode,
                   (current_motion_mode == MOTION_MODE_P2P) ? "P2P" : "PurePursuit");
    } else {
        int mode = atoi(argv[1]);
        if (mode == 0) {
            current_motion_mode = MOTION_MODE_P2P;
            rt_kprintf("[motion_mode] set to P2P (0)\n");
        } else if (mode == 1) {
            current_motion_mode = MOTION_MODE_PURE_PURSUIT;
            rt_kprintf("[motion_mode] set to PurePursuit (1)\n");
        } else {
            rt_kprintf("[motion_mode] ERROR: invalid mode (0=P2P, 1=PurePursuit)\n");
        }
    }
}
MSH_CMD_EXPORT(motion_mode, get/set motion mode: 0=P2P 1=PurePursuit);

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
    rt_kprintf("[pp_stop] abort flag set, velocities zeroed\n");
}
MSH_CMD_EXPORT(pp_stop, emergency stop pure pursuit and zero velocities);

void pp_status(void) {
    rt_kprintf("--- Pure Pursuit Status ---\n");
    rt_kprintf("Motion Mode  : %d (%s)\n",
               (int)current_motion_mode,
               (current_motion_mode == MOTION_MODE_P2P) ? "P2P" : "PurePursuit");
    rt_kprintf("Lookahead    : %.2f cm\n", pure_pursuit_lookahead);
    rt_kprintf("Abort Flag   : %d\n", pp_debug_abort_flag);
    rt_kprintf("Position     : X=%.1f cm, Y=%.1f cm\n",
               current_position.x, current_position.y);
    rt_kprintf("Est. Grid    : Row=%d, Col=%d\n",
               (int)((current_position.y + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1,
               (int)((current_position.x + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1);
    rt_kprintf("Angle        : %.1f deg\n", current_angle);
    rt_kprintf("AnglePID     : %s, Setpoint=%.1f deg\n",
               SysAnglePID_flag ? "ON" : "OFF", AngleSetpoint);
    rt_kprintf("Body Vel     : vx=%.3f vy=%.3f omega=%.3f\n",
               last_body_vx, last_body_vy, last_body_omega);
    rt_kprintf("---------------------------\n");
}
MSH_CMD_EXPORT(pp_status, print pure pursuit runtime status);

int motion_model_test(void) {
  return 0;
}
MSH_CMD_EXPORT(motion_model_test, motion_model_test);
