#include "My_all_headfile.h"

// --- Global Variables ---
MotionMode current_motion_mode = MOTION_MODE_P2P; // MOTION_MODE_P2P Set to P2P as default ，other is "MOTION_MODE_PURE_PURSUIT;"
float pure_pursuit_lookahead = 15.0f; // Lookahead distance L_d (cm)
float costmap_inflation_radius = 12.0f; // Inflation radius (cm), half of diagonal
volatile int pp_debug_abort_flag = 0; // Set by pp_stop to request abort of running pp_test thread

EKF_t global_ekf;
CurrentPosition current_position = {0};
uint8_t position_integration_enabled = 1; // Default enabled
PoseObserverSwitchState g_pose_observer_switch_state = POSE_OBSERVER_ENABLED;
VisualTargetTrackingSwitchState g_visual_target_tracking_switch_state = VISUAL_TARGET_TRACKING_ENABLED;
ObserverPose observer_pose = {0};
static PoseObserver g_pose_observer = {0};
static ObserverPose s_direct_pose_snapshot = {0};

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
float SysAnglePID_kp = 0.105f;//0.125f
float SysAnglePID_ki = 0.0f;
float SysAnglePID_kd = 0.06f;
float SysAPID_MaxI = 5.0f;
float SysAPID_MaxO = 15.0f;
uint8 SysAnglePID_flag = 0;
float AngleSetpoint = 0.0f; // Initialized by IMU (zf_device_imu963ra.c)

// PID Internal Config
float SysAnglePID_InputDeadZoneThr = 0.1f;

// Mecanum State
float mecanum_wheel_speed_rpm[4] = {0};
float last_body_vx = 0.0f, last_body_vy = 0.0f, last_body_omega = 0.0f;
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
    uint32_t start_tick_ms;
    uint32_t last_applied_seq;
    uint32_t new_applied_frames;
    float start_x_cm;
    float start_y_cm;
    uint8_t active;
} MoveVisualLockWindow;

static float wrap_angle_deg(float angle_deg)
{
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

    pose->x_cm = current_position.x;
    pose->y_cm = current_position.y;
    pose->theta_deg = wrap_angle_deg(current_angle);
    pose->vx_body_cmps = position_integration_enabled ? (last_body_vx * 100.0f) : 0.0f;
    pose->vy_body_cmps = position_integration_enabled ? (last_body_vy * 100.0f) : 0.0f;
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
    case MOVE_RESULT_INVALID_TARGET:
        return "INVALID_TARGET";
    default:
        return "UNKNOWN";
    }
}

MoveResult move_debug_get_last_result(void)
{
    return s_last_move_result;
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
    observer_pose = g_pose_observer.pose_now;
    if (g_pose_observer_switch_state == POSE_OBSERVER_ENABLED) {
        current_position.x = observer_pose.x_cm;
        current_position.y = observer_pose.y_cm;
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
        g_pose_observer_switch_state != POSE_OBSERVER_ENABLED ||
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
    pose_observer_ingest_track_measurement(target_row, target_col, now_tick_ms, NULL, NULL);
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
    rt_base_t level = rt_hw_interrupt_disable();
    PoseObserverSwitchState next_state = enable ? POSE_OBSERVER_ENABLED : POSE_OBSERVER_DISABLED;

    if (g_pose_observer_switch_state == next_state) {
        if (next_state == POSE_OBSERVER_DISABLED) {
            fill_direct_pose_snapshot_locked(&s_direct_pose_snapshot, rt_tick_get());
        }
        rt_hw_interrupt_enable(level);
        return;
    }

    g_pose_observer_switch_state = next_state;
    if (next_state == POSE_OBSERVER_ENABLED) {
        pose_observer_seed_locked(current_position.x, current_position.y, current_angle, rt_tick_get());
    } else {
        if (g_is_calibrating) {
            abort_pose_calibration_locked();
        }
        fill_direct_pose_snapshot_locked(&s_direct_pose_snapshot, rt_tick_get());
    }
    rt_hw_interrupt_enable(level);
}

uint8_t is_pose_observer_enabled(void)
{
    return (uint8_t)(g_pose_observer_switch_state == POSE_OBSERVER_ENABLED);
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
    if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED) {
        return;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    pose_observer_seed_locked(x_cm, y_cm, theta_deg, rt_tick_get());
    rt_hw_interrupt_enable(level);
}

void pose_observer_reset(float x_cm, float y_cm, float theta_deg)
{
    if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED) {
        return;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    pose_observer_seed_locked(x_cm, y_cm, theta_deg, rt_tick_get());
    rt_hw_interrupt_enable(level);
}

const ObserverPose* motion_pose_get(void)
{
    if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED) {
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
    if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED) {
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
    g_pose_observer.pose_now = next_pose;
    g_pose_observer.pose_now.valid = 1;
    pose_observer_publish_locked();
    rt_hw_interrupt_enable(level);
}

int pose_observer_apply_vision(const VisionPoseMeasurement *meas)
{
    VisualMeasurementPolicy policy;

    if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED) {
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
        return 0;
    }

    if (snapshot.seq == 0u || snapshot.seq == s_last_live_global_seq) {
        return 0;
    }

    if (snapshot.conf < VISUAL_GLOBAL_LIVE_MIN_CONFIDENCE) {
        return 0;
    }

    if (now_tick_ms < snapshot.tick_ms || (now_tick_ms - snapshot.tick_ms) > VISUAL_GLOBAL_LIVE_MAX_AGE_MS) {
        return 0;
    }

    if (!build_vision_measurement_from_abs(meas, snapshot.row, snapshot.col,
                                           snapshot.dt_ms, snapshot.conf, snapshot.tick_ms)) {
        return 0;
    }

    s_live_global_candidate_seq = snapshot.seq;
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

    if (!try_build_live_global_measurement(&meas, now_tick_ms, &snapshot) ||
        !apply_visual_measurement(&meas)) {
        return 0;
    }

    s_last_live_global_seq = s_live_global_candidate_seq;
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

    if (g_pose_observer_switch_state == POSE_OBSERVER_ENABLED) {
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

// 共享连续坐标闭环内核；是否要求合法网格/是否绑定视觉目标由调用方决定。
static MoveResult move_to_position_internal(float target_x, float target_y,
                                            int target_row, int target_col,
                                            uint8_t require_valid_grid_target,
                                            uint8_t enable_visual_track_target,
                                            const char *api_name) {
    const ObserverPose *pose = motion_pose_get();
    MoveResult result = MOVE_RESULT_ABORTED;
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

    s_visual_hold_mode = 0;

    if (!pose || !pose->valid || isnan(target_x) || isinf(target_x) ||
        isnan(target_y) || isinf(target_y)) {
        rt_kprintf("ERROR: %s invalid target x=%.1f y=%.1f pose_valid=%d\n",
                   api_name, target_x, target_y, (pose != RT_NULL) ? pose->valid : 0);
        result = MOVE_RESULT_INVALID_TARGET;
        goto exit_move_to_position;
    }

    if (require_valid_grid_target && (target_row < 0 || target_col < 0)) {
        rt_kprintf("ERROR: %s invalid target x=%.1f y=%.1f row=%d col=%d\n",
                   api_name, target_x, target_y, target_row, target_col);
        result = MOVE_RESULT_INVALID_TARGET;
        goto exit_move_to_position;
    }

    last_pos_x = pose->x_cm;
    last_pos_y = pose->y_cm;
    last_move_tick = start_tick;
    move_visual_lock_window_reset(&visual_lock_window, start_tick, pose);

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

        if (!pose || !pose->valid) {
            rt_kprintf("ERROR: %s aborted due to invalid pose target=(%.1f, %.1f)\n",
                       api_name, target_x, target_y);
            result = MOVE_RESULT_ABORTED;
            break;
        }

#if MOVE_TOTAL_TIMEOUT_ENABLED
        if (current_tick - start_tick > MOVE_TOTAL_TIMEOUT_MS) {
            rt_kprintf("ERROR: %s timeout at (%.1f, %.1f)\n", api_name, target_x, target_y);
            openmv_send_remap();
            buzzer_try_send(3);
            result = MOVE_RESULT_TIMEOUT;
            break;
        }
#endif

        {
            float err_x = target_x - pose->x_cm;
            float err_y = target_y - pose->y_cm;
            float dist_sq = err_x * err_x + err_y * err_y;

            if (dist_sq < (POS_TOLERANCE * POS_TOLERANCE)) {
                result = MOVE_RESULT_REACHED;
                break;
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
                            rt_kprintf("ERROR: %s visual lock fail tgt=(%d,%d) pose=(%.1f,%.1f) err=(%.1f,%.1f) RX=%d AP=%d TGT=%d,%d\n",
                                       api_name,
                                       target_row, target_col,
                                       pose->x_cm, pose->y_cm,
                                       err_x, err_y,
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
                    rt_kprintf("ERROR: Robot stuck at (%.1f, %.1f) moving to (%.1f, %.1f)\n",
                               pose->x_cm, pose->y_cm, target_x, target_y);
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
                    dt = 0.02f;
                }
                last_tick = current_tick;

                {
                    float d_err_x = first_run ? 0.0f : (err_x - last_err_x) / dt;
                    float d_err_y = first_run ? 0.0f : (err_y - last_err_y) / dt;
                    float dist = sqrtf(dist_sq);
                    float max_speed = g_is_long_push ? 0.4f : 1.0f;
                    float ff_speed = sqrtf(2.0f * FF_DECEL * dist);
                    float v_ff_x = 0.0f;
                    float v_ff_y = 0.0f;
                    float v_x_g = 0.0f;
                    float v_y_g = 0.0f;
                    float v_mag = 0.0f;
                    float r_v_fwd = 0.0f;
                    float r_v_left = 0.0f;

                    first_run = 0;
                    last_err_x = err_x;
                    last_err_y = err_y;

                    if (ff_speed > max_speed) {
                        ff_speed = max_speed;
                    }
                    if (dist > 0.1f) {
                        v_ff_x = -(err_x / dist) * ff_speed;
                        v_ff_y = -(err_y / dist) * ff_speed;
                    }

                    v_x_g = v_ff_x + err_x * POS_KP + d_err_x * POS_KD;
                    v_y_g = v_ff_y + err_y * POS_KP + d_err_y * POS_KD;

                    v_mag = sqrtf(v_x_g * v_x_g + v_y_g * v_y_g);
                    if (v_mag > max_speed) {
                        v_x_g = (v_x_g / v_mag) * max_speed;
                        v_y_g = (v_y_g / v_mag) * max_speed;
                    }

                    global_to_robot_vel(v_x_g, v_y_g, pose->theta_deg, &r_v_fwd, &r_v_left);

                    joystick_vel.vx = r_v_fwd;
                    joystick_vel.vy = r_v_left;
                    SysAnglePID_flag = 1;
                    joystick_vel.omega = 0.0f;
                }
            }
        }

        rt_thread_mdelay(20);
    }

exit_move_to_position:
    joystick_vel.vx = 0.0f;
    joystick_vel.vy = 0.0f;
    joystick_vel.omega = 0.0f;
    update_motion_state();
    s_visual_hold_mode = 1;
    s_last_move_result = result;
    return result;
}

MoveResult move_to_position(float target_x, float target_y) {
    int target_row = (int)((target_y + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1;
    int target_col = (int)((target_x + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1;
    return move_to_position_internal(target_x, target_y,
                                     target_row, target_col,
                                     1u, 1u,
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
            rt_kprintf("ERROR: Robot stuck in pure pursuit at (%.1f, %.1f)\n", pose->x_cm, pose->y_cm);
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
    s_visual_hold_mode = 1;
}

int verify_position_with_openmv(int target_row, int target_col) {
    if (g_pose_observer_switch_state == POSE_OBSERVER_ENABLED) {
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
            rt_kprintf("位置校验(ABS): 期望(%d,%d) 实际(%d,%d) conf=%.2f delay=%dms\n",
                       target_row, target_col, real_row, real_col,
                       global_meas.confidence, global_meas.delay_ms);
            return (real_row == target_row && real_col == target_col) ? 1 : 0;
        }
    }

    if (!VISUAL_CHECK_PROTOCOL_ENABLED) {
        rt_kprintf("位置校验已跳过: CHECK 协议宏已禁用\n");
        return -2;
    }

    if (g_visual_target_tracking_switch_state != VISUAL_TARGET_TRACKING_ENABLED) {
        rt_kprintf("位置校验已跳过: 视觉目标跟踪开关=OFF\n");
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
            rt_kprintf("位置校验请求发送失败: (%d,%d)\n", target_row, target_col);
            return -1;
        }
        
        // 3. 等待响应（超时1500ms）
        int timeout_ms = 1500;
        int waited = 0;
        while (!position_check_response_ready && waited < timeout_ms) {
            rt_thread_mdelay(10);
            waited += 10;
        }
        
        if (!position_check_response_ready) {
            rt_kprintf("位置校验超时(尝试%d/%d)\n", attempt + 1, max_attempts);
            visual_finish_check_debug();
            openmv_send_remap(); // 单次通信超时尝试重置视觉状态
            continue;
        }
        
        // 4. 处理响应
        if (position_check_response_type == 1) {
            visual_finish_check_debug();
            rt_kprintf("位置校验成功: (%d,%d)\n", target_row, target_col);
            return 1;
        } 
        else if (position_check_response_type == 2) {
            int real_row = position_check_real_row;
            int real_col = position_check_real_col;
            VisionPoseMeasurement meas;
            
            rt_kprintf("位置校正: 期望(%d,%d) 实际(%d,%d)\n", 
                      target_row, target_col, real_row, real_col);

            if (g_pose_observer_switch_state == POSE_OBSERVER_ENABLED &&
                build_vision_measurement_from_grid(&meas, real_row, real_col, rt_tick_get()) &&
                apply_visual_measurement(&meas)) {
                visual_finish_check_debug();
                rt_kprintf("观测器已应用全局视觉校正, delay=%dms conf=%.2f\n", meas.delay_ms, meas.confidence);
                return 0;
            }

            visual_finish_check_debug();
            if (g_pose_observer_switch_state == POSE_OBSERVER_ENABLED) {
                rt_kprintf("警告: 观测器视觉校正未生效，等待下一帧重试\n");
            } else {
                rt_kprintf("位置观测完成: 观测器总开关=OFF，本次仅显示/记录，不做融合\n");
                return 0;
            }
        }
    }
    
    visual_finish_check_debug();
    rt_kprintf("警告: 位置校验失败，继续重试\n");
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
            rt_kprintf("ERROR: move_by_string invalid dir='%c' cmd=%s\n", dir, cmd_str);
            s_last_move_result = MOVE_RESULT_INVALID_TARGET;
            return MOVE_RESULT_INVALID_TARGET;
        }
        
        // Execute long move
        result = move_to_grid(cur_row, cur_col);
        if (result != MOVE_RESULT_REACHED) {
            rt_kprintf("ERROR: move_by_string stop dir=%c target=(%d,%d) result=%s\n",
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
    if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED) {
        rt_kprintf("停车精校准已跳过: 位姿观测器总开关=OFF\n");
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
            rt_kprintf("校准启动警告: TRACK target=(%d,%d) 失败，回退为仅用全局 ABS\n",
                       target_row, target_col);
        } else {
            use_track_measurement = 1;
            min_visual_seq = s_visual_accept_seq_floor;
            last_visual_seq = (min_visual_seq > 0u) ? (min_visual_seq - 1u) : 0u;
        }
    } else {
        rt_kprintf("校准提示: 视觉目标链路=OFF，仅尝试全局 ABS 观测\n");
    }

    // 2. 优先使用 GlobalMeasurement；若当前没有新鲜 ABS，则回退到 TrackMeasurement。
    while (1) {
        uint32_t now_tick = rt_tick_get();
        uint32_t visual_seq = 0u;
        VisionPoseMeasurement global_meas;
        float err_x = 0.0f;
        float err_y = 0.0f;

        if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED) {
            aborted_by_switch = 1;
            rt_kprintf("校准中止: 位姿观测器总开关在运行中被关闭\n");
            break;
        }

        if (now_tick - start_tick > 4000u) {
            rt_kprintf("校准超时: target=(%d,%d)\n", target_row, target_col);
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
            if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED || !g_is_calibrating) {
                abort_pose_calibration_locked();
                rt_hw_interrupt_enable(level);
                aborted_by_switch = 1;
                rt_kprintf("校准中止: 位姿观测器总开关在速度提交前被关闭\n");
                break;
            }
            joystick_vel.vx = r_v_fwd;
            joystick_vel.vy = r_v_left;
            joystick_vel.omega = 0;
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
        rt_kprintf("校准未完成，保持观测器当前位置\n");
        return;
    }

    // 4. Reset internal position exactly to theoretical grid center
    {
        rt_base_t level = rt_hw_interrupt_disable();
        // 提交校准结果前把开关检查和位置提交放进同一个临界区，避免日志说丢弃但位置已写入。
        if (g_pose_observer_switch_state != POSE_OBSERVER_ENABLED) {
            rt_hw_interrupt_enable(level);
            rt_kprintf("校准结果丢弃: 位姿观测器总开关已关闭\n");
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
    if (g_pose_observer_switch_state == POSE_OBSERVER_ENABLED) {
        pose_observer_reset(current_position.x, current_position.y, current_angle);
    }
    
    // 关键修复：同步网格坐标到 EKF 状态机 (cm -> m)
    // 使用当前角度作为 EKF 初始航向
    // 使用异步初始化，避免在中断线程中直接修改导致 EKF 线程矩阵运算异常
    ekf_init_async(&global_ekf, current_position.x / 100.0f, current_position.y / 100.0f, current_angle * DEGREE_TO_RAD);
    
    rt_kprintf("Position and EKF synced to Grid(%d, %d), Angle: %d\n", row, col, (int)current_angle);
}

void move_debug(int argc, char** argv) {
    if (argc > 1) {
        MoveResult result = move_by_string(argv[1]);
        rt_kprintf("move_debug result=%s\n", move_result_name(result));
    } else {
        rt_kprintf("Usage: move_debug [UUUDDRL]\n");
    }
}
MSH_CMD_EXPORT(move_debug, manual grid move debug);

void pos_status(void) {
    const ObserverPose *pose = motion_pose_get();
    int obs_row = -1;
    int obs_col = -1;
    int visual_delay_use_ms = resolve_visual_delay_ms(openmv_frame_dt_ms);
    motion_pose_project_grid(&obs_row, &obs_col);
    rt_kprintf("Current Position: X=%d, Y=%d (cm)\n", (int)current_position.x, (int)current_position.y);
    rt_kprintf("Estimated Grid: Row=%d, Col=%d\n", 
              (int)((current_position.y + GRID_Y_UNIT/2) / GRID_Y_UNIT) - 1,
              (int)((current_position.x + GRID_X_UNIT/2) / GRID_X_UNIT) - 1);
    rt_kprintf("Pose Observer Switch: %s\n", is_pose_observer_enabled() ? "ON" : "OFF");
    rt_kprintf("Observer Pose: X=%d, Y=%d, A=%d (cm/deg)\n", (int)pose->x_cm, (int)pose->y_cm, (int)pose->theta_deg);
    rt_kprintf("Observer Grid: Row=%d, Col=%d\n", obs_row, obs_col);
    rt_kprintf("Current Angle: %d (deg)\n", (int)current_angle);
    rt_kprintf("Angle PID: %s, Setpoint: %d\n", SysAnglePID_flag ? "ON" : "OFF", (int)AngleSetpoint);
    rt_kprintf("Visual Delay: raw=%d bias=%d use=%d (ms)\n", openmv_frame_dt_ms, s_visual_delay_bias_ms, visual_delay_use_ms);
}
MSH_CMD_EXPORT(pos_status, get current position status);

void visual_delay_bias(int argc, char** argv)
{
    if (argc < 2) {
        rt_kprintf("visual_delay_bias: raw=%d bias=%d use=%d fallback=%d (ms)\n",
                   openmv_frame_dt_ms,
                   s_visual_delay_bias_ms,
                   resolve_visual_delay_ms(openmv_frame_dt_ms),
                   VISUAL_DELAY_MS);
        return;
    }

    int bias_ms = atoi(argv[1]);
    if (bias_ms < 0 || bias_ms > VISUAL_DELAY_MAX_MS) {
        rt_kprintf("Usage: visual_delay_bias <0-%d>\n", VISUAL_DELAY_MAX_MS);
        return;
    }

    s_visual_delay_bias_ms = bias_ms;
    rt_kprintf("visual_delay_bias set: raw=%d bias=%d use=%d (ms)\n",
               openmv_frame_dt_ms,
               s_visual_delay_bias_ms,
               resolve_visual_delay_ms(openmv_frame_dt_ms));
}
MSH_CMD_EXPORT(visual_delay_bias, get/set visual delay bias ms);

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
    {
        MoveResult result = move_to_grid(row, col);
        rt_kprintf("Move result: %s\n", move_result_name(result));
    }
}
MSH_CMD_EXPORT(pos_goto, move to target grid);

void pose_observer_switch(int argc, char** argv)
{
    if (argc < 2) {
        rt_kprintf("pose_observer_switch: current = %s\n", is_pose_observer_enabled() ? "ON" : "OFF");
        return;
    }

    int enable = atoi(argv[1]);
    if (enable != 0 && enable != 1) {
        rt_kprintf("Usage: pose_observer_switch <0|1>\n");
        return;
    }

    set_pose_observer_enabled((uint8_t)enable);
    rt_kprintf("pose_observer_switch set to %s\n", is_pose_observer_enabled() ? "ON" : "OFF");
}
MSH_CMD_EXPORT(pose_observer_switch, get/set pose observer master switch: 0=OFF 1=ON);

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
    const ObserverPose *pose = motion_pose_get();
    rt_kprintf("--- Pure Pursuit Status ---\n");
    rt_kprintf("Motion Mode  : %d (%s)\n",
               (int)current_motion_mode,
               (current_motion_mode == MOTION_MODE_P2P) ? "P2P" : "PurePursuit");
    rt_kprintf("Lookahead    : %.2f cm\n", pure_pursuit_lookahead);
    rt_kprintf("Abort Flag   : %d\n", pp_debug_abort_flag);
    rt_kprintf("Pose Switch  : %s\n", is_pose_observer_enabled() ? "ON" : "OFF");
    rt_kprintf("Position     : Odom(%.1f, %.1f) Obs(%.1f, %.1f)\n",
               current_position.x, current_position.y, pose->x_cm, pose->y_cm);
    rt_kprintf("Est. Grid    : Row=%d, Col=%d\n",
               (int)((current_position.y + GRID_Y_UNIT / 2.0f) / GRID_Y_UNIT) - 1,
               (int)((current_position.x + GRID_X_UNIT / 2.0f) / GRID_X_UNIT) - 1);
    rt_kprintf("Angle        : raw=%.1f obs=%.1f deg\n", current_angle, pose->theta_deg);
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
