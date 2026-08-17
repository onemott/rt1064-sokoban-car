#include "My_all_headfile.h"
#include "fault_monitor.h"
#include "semantic_manual_bridge.h"

#if OMNI_DIRECTION_EXPERIMENT_ENABLED || BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
typedef char body_straight_bias_requires_pid_tuning_mode_none[
    (PID_TUNING_SELECTED_MODE == PID_TUNING_MODE_NONE) ? 1 : -1];
#endif

//这是的工程标记！--0809-
void sokoban_run_demo(void);
volatile int temp_angle = 0, temp_speed = 0;

bool wifi_enabled = true;
bool display_enabled = true;

static void depart_direction_select(int direction, const char *key_name, const char *direction_name)
{
#if ENABLE_DEPART_DIR_KEYS
    extern volatile int g_depart_direction;
    g_depart_direction = direction;
    LOG_I("[DEPART_DIR] %s select %s (pid_tuning=%d)\r\n",
          key_name,
          direction_name,
          pid_tuning_mode_is_enabled());
    buzzer_try_send(1);
#else
    (void)direction;
    (void)key_name;
    (void)direction_name;
#endif
}

static int depart_direction_try_handle_key(rt_sem_t key_sem,
                                           int direction,
                                           const char *key_name,
                                           const char *direction_name)
{
    if (rt_sem_trytake(key_sem) == RT_EOK) {
#if ENABLE_DEPART_DIR_KEYS
        depart_direction_select(direction, key_name, direction_name);
#else
        (void)direction;
        (void)direction_name;
        LOG_I("[DEPART_DIR] %s ignored because ENABLE_DEPART_DIR_KEYS=0\r\n", key_name);
        buzzer_try_send(2);
#endif
        return 1;
    }
    return 0;
}

static void kprintf_signed_x100(float value, char *sign_buf, rt_size_t sign_buf_size, int *int_part, int *frac_part)
{
    int scaled = (int)(fabsf(value) * 100.0f + 0.5f);

    if (sign_buf != RT_NULL && sign_buf_size > 0) {
        rt_snprintf(sign_buf, sign_buf_size, "%s", (value < 0.0f) ? "-" : "");
    }
    if (int_part != RT_NULL) {
        *int_part = scaled / 100;
    }
    if (frac_part != RT_NULL) {
        *frac_part = scaled % 100;
    }
}

static void pid_tuning_handle_key_steps(void)
{
    PidTuningSnapshot snapshot = {0};
    char target_sign[2] = {0};
    char feedback_sign[2] = {0};
    char error_sign[2] = {0};
    int target_int = 0, target_frac = 0;
    int feedback_int = 0, feedback_frac = 0;
    int error_int = 0, error_frac = 0;

    if (rt_sem_trytake(key4_sem) == RT_EOK) {
        pid_tuning_apply_step_trigger();
        pid_tuning_get_snapshot(&snapshot);
        kprintf_signed_x100(snapshot.target, target_sign, sizeof(target_sign), &target_int, &target_frac);
        kprintf_signed_x100(snapshot.feedback, feedback_sign, sizeof(feedback_sign), &feedback_int, &feedback_frac);
        kprintf_signed_x100(snapshot.error, error_sign, sizeof(error_sign), &error_int, &error_frac);
        LOG_I("[PID_TUNING] KEY4 step mode=%s dir=%s wheel=%s target=%s%d.%02d feedback=%s%d.%02d error=%s%d.%02d run=%d remain=%ums\r\n",
                   pid_tuning_mode_name(),
                   pid_tuning_speed_step_direction_name(),
                   pid_tuning_wheel_name(),
                   target_sign, target_int, target_frac,
                   feedback_sign, feedback_int, feedback_frac,
                   error_sign, error_int, error_frac,
                   (int)snapshot.speed_step_running,
                   (unsigned int)snapshot.speed_step_remaining_ms);
        buzzer_try_send(1);
    } else if (rt_sem_trytake(key2_sem) == RT_EOK) {
        int armed = duct_fan_toggle();
        LOG_I("[DUCT_FAN] KEY2 toggle -> %s\r\n", armed ? "ARMED (on)" : "DISARMED (off)");
        buzzer_try_send(1);
    } else if (depart_direction_try_handle_key(key1_sem, 1, "KEY1", "BACK")) {
        /* handled by ENABLE_DEPART_DIR_KEYS */
    } else if (depart_direction_try_handle_key(key3_sem, 2, "KEY3", "FWD")) {
        /* handled by ENABLE_DEPART_DIR_KEYS */
    } else if (rt_sem_trytake(key5_sem) == RT_EOK) {
        LOG_I("[PID_TUNING] KEY5 depart ignored in exclusive tuning mode; set PID_TUNING_SELECTED_MODE=NONE for depart test.\r\n");
        buzzer_try_send(2);
    }
}

#if OMNI_DIRECTION_EXPERIMENT_ENABLED
#if RTT_LOG_ENABLED
/* 按段+方向取 active bias 角度(度)，供 OMNI 标定日志显示实际生效段的值。 */
static float omni_bias_deg_for_direction(int segment, int direction)
{
    switch (direction) {
        case SPEED_PID_DIR_FORWARD:
            return (segment == BODY_COMP_SEGMENT_1) ? MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG1
                 : (segment == BODY_COMP_SEGMENT_2) ? MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG2
                 : MOTION_ACTIVE_BODY_STRAIGHT_FWD_BIAS_DEG_SEG0;
        case SPEED_PID_DIR_BACKWARD:
            return (segment == BODY_COMP_SEGMENT_1) ? MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG1
                 : (segment == BODY_COMP_SEGMENT_2) ? MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG2
                 : MOTION_ACTIVE_BODY_STRAIGHT_BACK_BIAS_DEG_SEG0;
        case SPEED_PID_DIR_LEFT:
            return (segment == BODY_COMP_SEGMENT_1) ? MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG1
                 : (segment == BODY_COMP_SEGMENT_2) ? MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG2
                 : MOTION_ACTIVE_BODY_STRAIGHT_LEFT_BIAS_DEG_SEG0;
        case SPEED_PID_DIR_RIGHT:
            return (segment == BODY_COMP_SEGMENT_1) ? MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG1
                 : (segment == BODY_COMP_SEGMENT_2) ? MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG2
                 : MOTION_ACTIVE_BODY_STRAIGHT_RIGHT_BIAS_DEG_SEG0;
        default:
            return 0.0f;
    }
}
#endif
static int omni_direction_experiment_run(void)
{
    extern volatile int g_depart_direction;
    int selected_direction;
    int speed_pid_direction = SPEED_PID_DIR_FORWARD;
    int return_code = -1;
    const char *selection_source = "KEY";
    const char *direction_name = "UNKNOWN";
#if MOTION_HEADING_FRAME_FIX_ENABLED
    MotionBodyOffsetTrace body_trace = {0};
    int heading_transaction_active = 0;
#else
    const ObserverPose *pose;
#endif
    MoveResult move_result = MOVE_RESULT_ABORTED;
    float body_fwd_unit = 0.0f;
    float body_left_unit = 0.0f;
    float distance_cm = 0.0f;
#if RTT_LOG_ENABLED
    float bias_deg = 0.0f;
#endif
    float body_fwd_cm;
    float body_left_cm;
#if !MOTION_HEADING_FRAME_FIX_ENABLED
    float hold_heading_deg;
    float heading_rad;
    float sin_heading;
    float cos_heading;
    float delta_x_cm;
    float delta_y_cm;
    float start_x_cm;
    float start_y_cm;
    float target_x_cm;
    float target_y_cm;
#endif
    float body_grid_unit_cm;
    float short_threshold_cm_sq;
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    selected_direction = g_depart_direction;
    g_depart_direction = 0;
    rt_hw_interrupt_enable(level);
    if (selected_direction == 0) {
        int switch3_high = (gpio_get(SWITCH3) == 1);
        selected_direction = switch3_high ? 3 : 4;
        selection_source = switch3_high ? "SWITCH3_HIGH" : "SWITCH3_LOW";
    }
    switch (selected_direction) {
        case 1:
            direction_name = "BACK";
            speed_pid_direction = SPEED_PID_DIR_BACKWARD;
            body_fwd_unit = -1.0f;
            body_left_unit = 0.0f;
            distance_cm = OMNI_DIRECTION_EXPERIMENT_BACK_DISTANCE_CM;
            break;
        case 2:
            direction_name = "FWD";
            speed_pid_direction = SPEED_PID_DIR_FORWARD;
            body_fwd_unit = 1.0f;
            body_left_unit = 0.0f;
            distance_cm = OMNI_DIRECTION_EXPERIMENT_FWD_DISTANCE_CM;
            break;
        case 3:
            direction_name = "LEFT";
            speed_pid_direction = SPEED_PID_DIR_LEFT;
            body_fwd_unit = 0.0f;
            body_left_unit = 1.0f;
            distance_cm = OMNI_DIRECTION_EXPERIMENT_LEFT_DISTANCE_CM;
            break;
        case 4:
            direction_name = "RIGHT";
            speed_pid_direction = SPEED_PID_DIR_RIGHT;
            body_fwd_unit = 0.0f;
            body_left_unit = -1.0f;
            distance_cm = OMNI_DIRECTION_EXPERIMENT_RIGHT_DISTANCE_CM;
            break;
        default:
            LOG_I("[OMNI-DIR-EXP] invalid direction=%d; command ignored\r\n",
                  selected_direction);
            goto omni_direction_experiment_cleanup;
    }

    if (distance_cm <= 0.0f || isnan(distance_cm) || isinf(distance_cm)) {
        LOG_I("[OMNI-DIR-EXP] invalid configured distance dir=%s\r\n", direction_name);
        return_code = -2;
        goto omni_direction_experiment_cleanup;
    }

#if RTT_LOG_ENABLED
    {
        /* 与运动层段分类一致：MOVE_ARRIVE_OVERSHOOT_ENABLED 时目标沿方向偏移 POS_OVERSHOOT_CM。 */
#if MOVE_ARRIVE_OVERSHOOT_ENABLED
        const float comp_dist_cm = distance_cm + POS_OVERSHOOT_CM;
#else
        const float comp_dist_cm = distance_cm;
#endif
        bias_deg = omni_bias_deg_for_direction(
            body_comp_segment_for_dist_cm(comp_dist_cm), speed_pid_direction);
    }
#endif

    set_pose_observer_enabled(1);
#if MOTION_HEADING_FRAME_FIX_ENABLED
    body_fwd_cm = body_fwd_unit * distance_cm;
    body_left_cm = body_left_unit * distance_cm;

    body_grid_unit_cm = (speed_pid_direction >= SPEED_PID_DIR_LEFT)
                            ? GRID_X_UNIT : GRID_Y_UNIT;
    short_threshold_cm_sq = (float)SHORT_BUCKET_EUCLID_MAX_GRID_SQ *
                            body_grid_unit_cm * body_grid_unit_cm;
    g_motion_profile_bucket = (distance_cm * distance_cm <= short_threshold_cm_sq)
                                  ? MOTION_BUCKET_SHORT : MOTION_BUCKET_NORMAL;
    move_clear_segment_preview();
    motion_cancel_clear();

    if (!motion_heading_source_ready() || !current_angle_start_flag) {
        LOG_I("[OMNI-DIR-EXP] heading source not armed dir=%s\r\n", direction_name);
        return_code = -3;
        goto omni_direction_experiment_cleanup;
    }

    move_stop();
    move_omnidirectional(0.0f, 0.0f, 0.0f, 0u);
    if (!speed_pid_reset_direction_at_rest(speed_pid_direction)) {
        LOG_I("[OMNI-DIR-EXP] chassis not at rest dir=%s\r\n", direction_name);
        return_code = -4;
        goto omni_direction_experiment_cleanup;
    }

    if (!motion_body_offset_prepare(body_fwd_cm, body_left_cm, &body_trace)) {
        LOG_I("[OMNI-DIR-EXP] invalid pose/heading dir=%s\r\n", direction_name);
        return_code = -5;
        goto omni_direction_experiment_cleanup;
    }

    if (!motion_angle_hold_capture_and_reset(body_trace.raw_heading_deg)) {
        LOG_I("[OMNI-DIR-EXP] heading capture failed dir=%s\r\n", direction_name);
        return_code = -6;
        goto omni_direction_experiment_cleanup;
    }
    heading_transaction_active = 1;
#else
    pose = motion_pose_get();
    if (pose == RT_NULL || !pose->valid) {
        LOG_I("[OMNI-DIR-EXP] invalid pose dir=%s\r\n", direction_name);
        return_code = -3;
        goto omni_direction_experiment_cleanup;
    }

    level = rt_hw_interrupt_disable();
    start_x_cm = pose->x_cm;
    start_y_cm = pose->y_cm;
    hold_heading_deg = current_angle;
    AngleSetpoint = hold_heading_deg;
    current_angle_start_flag = 1;
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
    SysAnglePID_flag = 1;
    rt_hw_interrupt_enable(level);

    body_fwd_cm = body_fwd_unit * distance_cm;
    body_left_cm = body_left_unit * distance_cm;
    heading_rad = hold_heading_deg * DEGREE_TO_RAD;
    sin_heading = (float)my_sin(heading_rad);
    cos_heading = (float)my_cos(heading_rad);
    delta_x_cm = body_fwd_cm * sin_heading + body_left_cm * cos_heading;
    delta_y_cm = body_fwd_cm * cos_heading - body_left_cm * sin_heading;
    target_x_cm = start_x_cm + delta_x_cm;
    target_y_cm = start_y_cm + delta_y_cm;
    body_grid_unit_cm = (speed_pid_direction >= SPEED_PID_DIR_LEFT)
                            ? GRID_X_UNIT : GRID_Y_UNIT;
    short_threshold_cm_sq = (float)SHORT_BUCKET_EUCLID_MAX_GRID_SQ *
                            body_grid_unit_cm * body_grid_unit_cm;
    g_motion_profile_bucket = (distance_cm * distance_cm <= short_threshold_cm_sq)
                                  ? MOTION_BUCKET_SHORT : MOTION_BUCKET_NORMAL;
    g_speed_pid_direction = speed_pid_direction;
    move_clear_segment_preview();
    motion_cancel_clear();
#endif

#if RTT_LOG_ENABLED
    LOG_I("[OMNI-DIR-EXP] start source=%s dir=%s dist_x100=%d variant=%s bias_x100=%d hold_x100=%d "
          "from_x100=(%d,%d) target_x100=(%d,%d) bucket=%d speed_dir=%d\r\n",
          selection_source,
          direction_name,
          (int)(distance_cm * 100.0f),
          MOTION_PARAMETER_VARIANT_NAME,
          (int)(bias_deg * 100.0f),
#if MOTION_HEADING_FRAME_FIX_ENABLED
          (int)(body_trace.raw_heading_deg * 100.0f),
          (int)(body_trace.start_x_cm * 100.0f),
          (int)(body_trace.start_y_cm * 100.0f),
          (int)(body_trace.target_x_cm * 100.0f),
          (int)(body_trace.target_y_cm * 100.0f),
#else
          (int)(hold_heading_deg * 100.0f),
          (int)(start_x_cm * 100.0f),
          (int)(start_y_cm * 100.0f),
          (int)(target_x_cm * 100.0f),
          (int)(target_y_cm * 100.0f),
#endif
          g_motion_profile_bucket,
          g_speed_pid_direction);
#endif
#if MOTION_HEADING_FRAME_FIX_ENABLED
    move_result = move_by_body_offset_continuous(&body_trace);
    return_code = (move_result == MOVE_RESULT_REACHED) ? 0 : -7;
#else
    move_result = move_to_position_continuous(target_x_cm, target_y_cm);
    return_code = (move_result == MOVE_RESULT_REACHED) ? 0 : -4;
#endif

omni_direction_experiment_cleanup:
    move_stop();
    move_omnidirectional(0.0f, 0.0f, 0.0f, 0u);
    motion_clear_segment_profile();
    move_clear_segment_preview();
#if MOTION_HEADING_FRAME_FIX_ENABLED
    if (heading_transaction_active) {
        motion_angle_hold_release_for_manual_rotation();
        current_angle_start_flag = 1;
    }
#endif
    LOG_I("[OMNI-DIR-EXP] complete dir=%s result=%s ret=%d\r\n",
          direction_name, move_result_name(move_result), return_code);
    return return_code;
}
#endif

#if POSITION_LOOP_EXPERIMENT_ENABLED
static int position_loop_exp_is_space(char ch)
{
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
}

static char position_loop_exp_upper(char ch)
{
    if (ch >= 'a' && ch <= 'z') {
        return (char)(ch - 'a' + 'A');
    }
    return ch;
}

static const char *position_loop_exp_parse_number(const char *p, float *out_value)
{
    int has_digit = 0;
    float value = 0.0f;
    float frac_scale = 0.1f;

    while (position_loop_exp_is_space(*p)) {
        ++p;
    }
    while (*p >= '0' && *p <= '9') {
        has_digit = 1;
        value = value * 10.0f + (float)(*p - '0');
        ++p;
    }
    if (*p == '.') {
        ++p;
        while (*p >= '0' && *p <= '9') {
            has_digit = 1;
            value += (float)(*p - '0') * frac_scale;
            frac_scale *= 0.1f;
            ++p;
        }
    }
    if (!has_digit || out_value == RT_NULL) {
        return RT_NULL;
    }
    *out_value = value;
    return p;
}

static int position_loop_exp_grid_delta_from_cm(float delta_cm, float grid_unit_cm)
{
    if (delta_cm >= 0.0f) {
        return (int)(delta_cm / grid_unit_cm + 0.5f);
    }
    return (int)(delta_cm / grid_unit_cm - 0.5f);
}

static float position_loop_exp_normalize_heading(float angle_deg)
{
    angle_deg = fmodf(angle_deg, 360.0f);
    if (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    } else if (angle_deg <= -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static void position_loop_exp_prepare_move(float delta_x_cm, float delta_y_cm)
{
    int dx_grid = position_loop_exp_grid_delta_from_cm(delta_y_cm, GRID_Y_UNIT);
    int dy_grid = position_loop_exp_grid_delta_from_cm(delta_x_cm, GRID_X_UNIT);
    motion_set_segment_profile(dx_grid, dy_grid, VIS_GUIDE_SOLVER_ACTION_CLASS_MOVE);
    LOG_I("[POS-EXP] prep dx_grid=%d dy_grid=%d bucket=%d speed_dir=%d\r\n",
          dx_grid, dy_grid, g_motion_profile_bucket, g_speed_pid_direction);
}

static void position_loop_exp_finish_move_segment(void)
{
    motion_clear_segment_profile();
    move_clear_segment_preview();
}

static int position_loop_experiment_run_sequence(const char *sequence)
{
    const char *p = sequence;
    int step = 0;
    MoveResult move_result = MOVE_RESULT_REACHED;

    if (sequence == RT_NULL || sequence[0] == '\0') {
        LOG_I("[POS-EXP] empty sequence\r\n");
        return -1;
    }

    current_angle_start_flag = 0;
    SysAnglePID_flag = 0;
    rt_thread_delay(100);
    current_angle_start_flag = 1;
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
    SysAnglePID_flag = 1;
    set_pose_observer_enabled(1);
    motion_cancel_clear();

    LOG_I("[POS-EXP] KEY5 sequence start: %s\r\n", sequence);
    while (*p != '\0') {
        char op;
        float value = 0.0f;
        const char *next;

        while (position_loop_exp_is_space(*p)) {
            ++p;
        }
        if (*p == '\0') {
            break;
        }

        op = position_loop_exp_upper(*p++);
        next = position_loop_exp_parse_number(p, &value);
        if (next == RT_NULL) {
            LOG_I("[POS-EXP] parse error at step=%d op=%c tail=%s\r\n", step + 1, op, p);
            motion_clear_segment_profile();
            move_clear_segment_preview();
            move_stop();
            return -2;
        }
        p = next;
        ++step;

        if (op == 'U' || op == 'D' || op == 'L' || op == 'R') {
            float delta_x = 0.0f;
            float delta_y = 0.0f;
            float target_x;
            float target_y;

            if (op == 'U') {
                delta_y = -value;
            } else if (op == 'D') {
                delta_y = value;
            } else if (op == 'L') {
                delta_x = -value;
            } else {
                delta_x = value;
            }

            target_x = current_position.x + delta_x;
            target_y = current_position.y + delta_y;
            LOG_I("[POS-EXP] step %d move %c%.1f from=(%.1f,%.1f) target=(%.1f,%.1f)\r\n",
                  step, op, (double)value,
                  (double)current_position.x, (double)current_position.y,
                  (double)target_x, (double)target_y);
            position_loop_exp_prepare_move(delta_x, delta_y);
            move_result = move_to_position_continuous(target_x, target_y);
            move_stop();
            position_loop_exp_finish_move_segment();
            if (move_result != MOVE_RESULT_REACHED) {
                LOG_I("[POS-EXP] step %d move failed: %s\r\n", step, move_result_name(move_result));
                return -3;
            }
        } else if (op == 'T' || op == 'F') {
            float current_virtual = position_loop_exp_normalize_heading(current_angle + g_target_board_offset_deg);
            float signed_delta = (op == 'T') ? value : -value;
            float target_virtual = position_loop_exp_normalize_heading(current_virtual + signed_delta);

            LOG_I("[POS-EXP] step %d turn %c%.1f virtual %.1f -> %.1f\r\n",
                  step, op, (double)value, (double)current_virtual, (double)target_virtual);
            solver_turn_to_virtual_angle(target_virtual);
            motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
            SysAnglePID_flag = 1;
        } else {
            LOG_I("[POS-EXP] invalid op=%c at step=%d sequence=%s\r\n", op, step, sequence);
            motion_clear_segment_profile();
            move_clear_segment_preview();
            move_stop();
            return -4;
        }
    }

    motion_clear_segment_profile();
    move_clear_segment_preview();
    move_stop();
    LOG_I("[POS-EXP] sequence done steps=%d pose=(%.1f,%.1f) virtual_heading=%.1f\r\n",
          step,
          (double)current_position.x,
          (double)current_position.y,
          (double)position_loop_exp_normalize_heading(current_angle + g_target_board_offset_deg));
    return 0;
}
#endif

// paw_dx, paw_dy, paw_x_mm, paw_y_mm 已在 paw3395.c 中定义并初始化

// 外部变量 for display
extern int initial_car_row;
extern int initial_car_col;
extern float openmv_digit_fps_get(void);
extern float openmv_object_fps_get(void);
extern float openmv_map_fps_get(void);
extern uint32_t openmv_abs_break_count_get(void);
extern int8_t openmv_abs_break_last_reason_get(void);
extern const char* openmv_abs_break_reason_label(int8_t code);

extern int solver_next_target_row;
extern int solver_next_target_col;
extern char solver_next_dir;
extern int solver_current_row;
extern int solver_current_col;
extern int g_classic_error_code;  // Classic 模式错误码 (CLS_ERR_*)，定义于 semantic_solver_port.cpp
extern int second_departure_error_code_get(void);
extern const char* second_departure_error_label(int code);
extern void solve_now(void);
extern int semantic_manual_continue(void);
extern void semantic_manual_on_wait_map(void);
extern void semantic_config_from_switch4(int switch4_level);
extern const char* semantic_manual_get_state_name(void);
extern const char* semantic_manual_get_hint(void);
extern int semantic_manual_is_waiting_visual_segment(void);
extern void semantic_debug_cycle_game_mode(void);
extern void openmv_request_first_observation(uint8_t is_target);
extern uint8_t is_pose_observer_enabled(void);

static int display_grid_g1_from_g0(int g0_value)
{
    return (g0_value >= 0) ? (g0_value + 1) : -1;
}

static void display_format_grid_value_x100(char *buf, int buf_size, float value)
{
    int scaled = (int)(fabsf(value) * 100.0f + 0.5f);

    if (buf == RT_NULL || buf_size <= 0) {
        return;
    }

    rt_snprintf(buf, buf_size, "%d.%02d", scaled / 100, scaled % 100);
}

static void display_build_manual_hint(char *buf, int buf_size, const OpenmvAbsDebugSnapshot *current_abs)
{
    const char *manual_hint = semantic_manual_get_hint();
    VisualGuideSegmentStatus status = {0};
    char review_detail[48] = {0};
    char current_detail[32] = {0};

    if (buf == RT_NULL || buf_size <= 0) {
        return;
    }

    visual_guide_debug_get_status(&status);
    if (status.target_row_grid > 0.0f && status.target_col_grid > 0.0f) {
        char abs_row_buf[12];
        char abs_col_buf[12];
        char target_row_buf[12];
        char target_col_buf[12];

        display_format_grid_value_x100(abs_row_buf, sizeof(abs_row_buf), status.sample_abs_row);
        display_format_grid_value_x100(abs_col_buf, sizeof(abs_col_buf), status.sample_abs_col);
        display_format_grid_value_x100(target_row_buf, sizeof(target_row_buf), status.target_row_grid);
        display_format_grid_value_x100(target_col_buf, sizeof(target_col_buf), status.target_col_grid);
        rt_snprintf(review_detail, sizeof(review_detail), "T%s,%s R%s,%s Q%u>%u",
                    target_row_buf,
                    target_col_buf,
                    abs_row_buf,
                    abs_col_buf,
                    (unsigned int)status.ref_seq,
                    (unsigned int)status.last_seq);
    }

    if (current_abs != RT_NULL && current_abs->valid && current_abs->parse_ok) {
        char cur_row_buf[12];
        char cur_col_buf[12];

        display_format_grid_value_x100(cur_row_buf, sizeof(cur_row_buf), current_abs->abs_row);
        display_format_grid_value_x100(cur_col_buf, sizeof(cur_col_buf), current_abs->abs_col);
        rt_snprintf(current_detail, sizeof(current_detail), "C%s,%s Q%u",
                    cur_row_buf,
                    cur_col_buf,
                    (unsigned int)current_abs->seq);
    }

    if (manual_hint && manual_hint[0] != '\0') {
        if (review_detail[0] != '\0' && current_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%s\n%s\n%s", manual_hint, review_detail, current_detail);
        } else if (review_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%s\n%s", manual_hint, review_detail);
        } else if (current_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%s\n%s", manual_hint, current_detail);
        } else {
            rt_snprintf(buf, buf_size, "%s", manual_hint);
        }
        return;
    }

    if (status.review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
        if (status.can_continue) {
            if (review_detail[0] != '\0' && current_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段无新ABS 放行续跑\n%s\n%s",
                            (int)status.completed_segments,
                            review_detail,
                            current_detail);
            } else if (review_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段无新ABS 放行续跑\n%s",
                            (int)status.completed_segments,
                            review_detail);
            } else if (current_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段无新ABS 放行续跑\n%s",
                            (int)status.completed_segments,
                            current_detail);
            } else {
                rt_snprintf(buf, buf_size, "%d段无新ABS 放行续跑",
                            (int)status.completed_segments);
            }
            return;
        }
        if (review_detail[0] != '\0' && current_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%d段稳检 等新帧\n%s\n%s",
                        (int)status.completed_segments,
                        review_detail,
                        current_detail);
        } else if (review_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%d段稳检 等新帧\n%s",
                        (int)status.completed_segments,
                        review_detail);
        } else if (current_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%d段稳检 等新帧\n%s",
                        (int)status.completed_segments,
                        current_detail);
        } else {
            rt_snprintf(buf, buf_size, "%d段稳检 等新帧",
                        (int)status.completed_segments);
        }
        return;
    }

    if (status.review_state == VISUAL_GUIDE_REVIEW_STALE_ABS) {
        char dr_buf[12];
        char dc_buf[12];

        display_format_grid_value_x100(dr_buf, sizeof(dr_buf), status.remain_row_grid);
        display_format_grid_value_x100(dc_buf, sizeof(dc_buf), status.remain_col_grid);
        if (review_detail[0] != '\0' && current_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%d段旧簇 等更新 dr%s dc%s\n%s\n%s",
                        (int)status.completed_segments,
                        dr_buf,
                        dc_buf,
                        review_detail,
                        current_detail);
        } else if (review_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%d段旧簇 等更新 dr%s dc%s\n%s",
                        (int)status.completed_segments,
                        dr_buf,
                        dc_buf,
                        review_detail);
        } else if (current_detail[0] != '\0') {
            rt_snprintf(buf, buf_size, "%d段旧簇 等更新 dr%s dc%s\n%s",
                        (int)status.completed_segments,
                        dr_buf,
                        dc_buf,
                        current_detail);
        } else {
            rt_snprintf(buf, buf_size, "%d段旧簇 等更新 dr%s dc%s",
                        (int)status.completed_segments,
                        dr_buf,
                        dc_buf);
        }
        return;
    }

    if (status.review_state == VISUAL_GUIDE_REVIEW_STABLE_WINDOW) {
        if (status.valid) {
            char dr_buf[12];
            char dc_buf[12];

            display_format_grid_value_x100(dr_buf, sizeof(dr_buf), status.remain_row_grid);
            display_format_grid_value_x100(dc_buf, sizeof(dc_buf), status.remain_col_grid);
            if (review_detail[0] != '\0' && current_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段稳检 %u/%u dr%s dc%s\n%s\n%s",
                            (int)status.completed_segments,
                            (unsigned int)status.total_samples,
                            (unsigned int)VIS_GUIDE_POSTCHECK_MAX_SAMPLES,
                            dr_buf,
                            dc_buf,
                            review_detail,
                            current_detail);
            } else if (review_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段稳检 %u/%u dr%s dc%s\n%s",
                            (int)status.completed_segments,
                            (unsigned int)status.total_samples,
                            (unsigned int)VIS_GUIDE_POSTCHECK_MAX_SAMPLES,
                            dr_buf,
                            dc_buf,
                            review_detail);
            } else if (current_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段稳检 %u/%u dr%s dc%s\n%s",
                            (int)status.completed_segments,
                            (unsigned int)status.total_samples,
                            (unsigned int)VIS_GUIDE_POSTCHECK_MAX_SAMPLES,
                            dr_buf,
                            dc_buf,
                            current_detail);
            } else {
                rt_snprintf(buf, buf_size, "%d段稳检 %u/%u dr%s dc%s",
                            (int)status.completed_segments,
                            (unsigned int)status.total_samples,
                            (unsigned int)VIS_GUIDE_POSTCHECK_MAX_SAMPLES,
                            dr_buf,
                            dc_buf);
            }
        } else {
            if (review_detail[0] != '\0' && current_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段稳检 采样中\n%s\n%s",
                            (int)status.completed_segments,
                            review_detail,
                            current_detail);
            } else if (review_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段稳检 采样中\n%s",
                            (int)status.completed_segments,
                            review_detail);
            } else if (current_detail[0] != '\0') {
                rt_snprintf(buf, buf_size, "%d段稳检 采样中\n%s",
                            (int)status.completed_segments,
                            current_detail);
            } else {
                rt_snprintf(buf, buf_size, "%d段稳检 采样中",
                            (int)status.completed_segments);
            }
        }
        return;
    }

    buf[0] = '\0';
}

static void display_format_grid_pair(char *buf, int buf_size, int row, int col)
{
    if (buf == RT_NULL || buf_size <= 0) {
        return;
    }

    if (row < 0 || col < 0) {
        rt_snprintf(buf, buf_size, "--,--");
        return;
    }

    rt_snprintf(buf, buf_size, "%d,%d", row, col);
}

static void display_format_grid_pair_g1_from_g0(char *buf, int buf_size, int row_g0, int col_g0)
{
    display_format_grid_pair(buf,
                             buf_size,
                             display_grid_g1_from_g0(row_g0),
                             display_grid_g1_from_g0(col_g0));
}

static void display_compact_single_line(char *dst, int dst_size, const char *src)
{
    int di = 0;
    int last_was_space = 1;

    if (dst == RT_NULL || dst_size <= 0) {
        return;
    }

    if (src == RT_NULL || src[0] == '\0') {
        rt_snprintf(dst, dst_size, "--");
        return;
    }

    while (*src != '\0' && di < (dst_size - 1)) {
        char ch = *src++;
        if (ch == '\r' || ch == '\n' || ch == '\t') {
            ch = ' ';
        }

        if (ch == ' ') {
            if (last_was_space) {
                continue;
            }
            last_was_space = 1;
        } else {
            last_was_space = 0;
        }

        dst[di++] = ch;
    }

    while (di > 0 && dst[di - 1] == ' ') {
        di--;
    }
    dst[di] = '\0';

    if (di == 0) {
        rt_snprintf(dst, dst_size, "--");
    }
}

typedef enum
{
    DISPLAY_MODE_DIAGNOSTIC = 0,
    DISPLAY_MODE_RACE = 1
} DisplayOverlayMode;

static DisplayOverlayMode g_display_overlay_mode = DISPLAY_MODE_DIAGNOSTIC;

static const char* display_overlay_mode_name(DisplayOverlayMode mode)
{
    return (mode == DISPLAY_MODE_RACE) ? "比赛态" : "诊断态";
}

static void display_overlay_toggle_mode(void)
{
    g_display_overlay_mode = (g_display_overlay_mode == DISPLAY_MODE_DIAGNOSTIC) ?
                             DISPLAY_MODE_RACE :
                             DISPLAY_MODE_DIAGNOSTIC;
    LOG_I("[DISPLAY] overlay mode => %s\r\n",
               display_overlay_mode_name(g_display_overlay_mode));
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "显示:%s",
                  display_overlay_mode_name(g_display_overlay_mode));
    buzzer_try_send(1);
}

static void display_clear_overlay_lines(int start_index, int end_index)
{
    static const uint16 line_y_table[] = {
        IPS_LINE0, IPS_LINE1, IPS_LINE2, IPS_LINE3, IPS_LINE4, IPS_LINE5,
        IPS_LINE6, IPS_LINE7, IPS_LINE8, IPS_LINE9, IPS_LINE10, IPS_LINE11,
        IPS_LINE12, IPS_LINE13, IPS_LINE14, IPS_LINE15, IPS_LINE16, IPS_LINE17,
        IPS_LINE18, IPS_LINE19, IPS_LINE20, IPS_LINE21, IPS_LINE22, IPS_LINE23
    };
    int i;

    if (start_index < 0) {
        start_index = 0;
    }
    if (end_index > 23) {
        end_index = 23;
    }
    if (start_index > end_index) {
        return;
    }

    for (i = start_index; i <= end_index; ++i) {
        /* LINE14 由下方 Classic 错误诊断块独占，通用清屏不得覆盖。 */
        if (line_y_table[i] == IPS_LINE14) {
            continue;
        }
        ipsPhone_show(IPS_X_LEFT, line_y_table[i], BLACK, " ");
    }
}

static const char* display_openmv_ident_label(char id)
{
    static const char *object_labels[] = {
        "米老鼠", "皮卡丘", "海绵宝宝", "喜羊羊",
        "唐老鸭", "哪吒", "大头儿子", "猪猪侠",
        "葫芦娃", "灰太狼"
    };
    static const char *digit_labels[] = {
        "数字0", "数字1", "数字2", "数字3", "数字4",
        "数字5", "数字6", "数字7", "数字8", "数字9"
    };

    if (id >= 'A' && id <= 'J') {
        return object_labels[id - 'A'];
    }
    if (id >= '0' && id <= '9') {
        return digit_labels[id - '0'];
    }
    if (id == 'N') {
        return "背景/无";
    }
    if (id == 'S') {
        return "非Classic";
    }
    return "未知";
}

static const uint8_t ABS_STAT_LOG_ENABLED = 0u;

typedef struct
{
    uint32_t sample_count;
    int age_min;
    int age_max;
    int age_sum;
    uint32_t interval_count;
    int frame_adv_min;
    int frame_adv_max;
    int frame_adv_sum;
    int period_est_min;
    int period_est_max;
    int period_est_sum;
    uint32_t first_seq;
    uint32_t last_seq;
    uint32_t prev_seq;
    uint32_t prev_tick_ms;
    uint32_t seq_stall_count;
    uint32_t seq_odd_delta_count;
    uint32_t seq_small_delta_count;
    uint8_t has_prev_seq;
} AbsTimingStats;

static void abs_timing_stats_reset(AbsTimingStats *stats)
{
    if (stats == RT_NULL) {
        return;
    }

    memset(stats, 0, sizeof(*stats));
    stats->age_min = 0x7fffffff;
    stats->frame_adv_min = 0x7fffffff;
    stats->period_est_min = 0x7fffffff;
}

static void abs_timing_stats_update_and_maybe_print(AbsTimingStats *stats,
                                                    int age_ms,
                                                    uint32_t abs_seq,
                                                    uint32_t snapshot_tick_ms)
{
    int age_avg;
    int frame_adv_avg = 0;
    int period_est_avg = 0;

    if (stats == RT_NULL || age_ms < 0) {
        return;
    }

    if (stats->sample_count == 0u) {
        stats->first_seq = abs_seq;
    }

    stats->sample_count++;
    stats->last_seq = abs_seq;
    stats->age_sum += age_ms;

    if (age_ms < stats->age_min) {
        stats->age_min = age_ms;
    }
    if (age_ms > stats->age_max) {
        stats->age_max = age_ms;
    }
    if (stats->has_prev_seq) {
        uint32_t seq_delta = abs_seq - stats->prev_seq;
        uint32_t tick_delta = snapshot_tick_ms - stats->prev_tick_ms;

        if (abs_seq == stats->prev_seq) {
            stats->seq_stall_count++;
        } else {
            if ((seq_delta & 1u) != 0u) {
                stats->seq_odd_delta_count++;
            }

            if (seq_delta < 2u) {
                stats->seq_small_delta_count++;
            } else {
                int frame_adv = (int)(seq_delta / 2u);
                int period_est_ms = (frame_adv > 0) ? (int)(tick_delta / (uint32_t)frame_adv) : 0;

                stats->interval_count++;
                stats->frame_adv_sum += frame_adv;
                stats->period_est_sum += period_est_ms;

                if (frame_adv < stats->frame_adv_min) {
                    stats->frame_adv_min = frame_adv;
                }
                if (frame_adv > stats->frame_adv_max) {
                    stats->frame_adv_max = frame_adv;
                }
                if (period_est_ms < stats->period_est_min) {
                    stats->period_est_min = period_est_ms;
                }
                if (period_est_ms > stats->period_est_max) {
                    stats->period_est_max = period_est_ms;
                }
            }
        }
    }

    stats->prev_seq = abs_seq;
    stats->prev_tick_ms = snapshot_tick_ms;
    stats->has_prev_seq = 1u;

    if (stats->sample_count < 20u) {
        return;
    }

    age_avg = stats->age_sum / (int)stats->sample_count;
    if (stats->interval_count > 0u) {
        frame_adv_avg = stats->frame_adv_sum / (int)stats->interval_count;
        period_est_avg = stats->period_est_sum / (int)stats->interval_count;
    }

    LOG_I("[ABS STAT] n=%d age=%d/%d/%d frame=%d/%d/%d per=%d/%d/%d seq=%d->%d stall=%d odd=%d small=%d\r\n",
               (int)stats->sample_count,
               stats->age_min, age_avg, stats->age_max,
               (stats->interval_count > 0u) ? stats->frame_adv_min : 0,
               frame_adv_avg,
               (stats->interval_count > 0u) ? stats->frame_adv_max : 0,
               (stats->interval_count > 0u) ? stats->period_est_min : 0,
               period_est_avg,
               (stats->interval_count > 0u) ? stats->period_est_max : 0,
               (int)stats->first_seq, (int)stats->last_seq,
               (int)stats->seq_stall_count,
               (int)stats->seq_odd_delta_count,
               (int)stats->seq_small_delta_count);

    abs_timing_stats_reset(stats);
}
	
void main(void)
{
  rt_thread_mdelay(300);
  
	gpio_init(SWITCH1,GPI,1,GPI_PULL_UP);
	gpio_init(SWITCH2,GPI,1,GPI_PULL_UP);
	gpio_init(SWITCH3,GPI,1,GPI_PULL_UP); 
	gpio_init(SWITCH4,GPI,1,GPI_PULL_UP); 

#if PWA_MONITOR_ONLY_ENABLED
  // 监视固件始终启动 WiFi，只发送 ADC/轮速波形，不接管实体按键控制。
  wifi_enabled = true;
#else
  // 根据拨码开关状态决定是否启用 WiFi
  wifi_enabled = (gpio_get(SWITCH1) != 0);  //打开开关是低电平，关闭是高电平
#endif
  display_enabled = (gpio_get(SWITCH2) != 0);
  // SWITCH4: 低电平=手动调试模式, 高电平=自动求解模式
  semantic_config_from_switch4(gpio_get(SWITCH4));

  if (pid_tuning_mode_is_enabled()) {
#if PWA_ENABLED
    // PID 调参需要 PWA 线程负责 WiFi 示波器和 IPS 调参页; 只在非 PWA 旧 joystick 链路下关 WiFi.
    wifi_enabled = true;
#else
    wifi_enabled = false;
#endif
  }

  gpio_init(BUZZER_PIN, GPO, 0, GPO_PUSH_PULL);
  buzzer_init();
  
  if (wifi_enabled) {
    wifi_spi_demo();
  }
  
  button_init();

  motor_control_init();
  encoder_init();
  Pid_Init();
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED
  motion_body_straight_bias_init();  // PIT_CH0 启动前缓存当前固件四向 tangent 并清方向流水
#endif
#if BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
  motion_body_correction_init();     // 与 bias 独立：PIT_CH0 启动前清 correction 一拍方向流水
#endif
#if DRIVER_CURRENT_ADC_ENABLED
  i_loop_ctrl_init();  // 四路驱动电流 ADC: LF=B21, RF=B20, LB=B22, RB=B23
#endif
#if DUCT_FAN_ENABLED
  duct_fan_init();    // 涵道风扇 PWM 初始化 (motor_control_init 后, pit_init 前)
#endif
  pit_init();
#if IMU1_ENABLED
  imu963ra_thread();
#endif
#if IMU2_ENABLED
  imu963ra_b_thread();  // IMU2 (第二套 IMU963RA, SPI3/B0~B3, PIT_CH3 按 IMU_GYRO_SAMPLE_US 调度)
#endif
  target_board_offset_init(180.0f);  // 目标板安装偏移：0.0=正装, 180.0=反装180°
#if OMNI_DIRECTION_EXPERIMENT_ENABLED && MOTION_HEADING_FRAME_FIX_ENABLED
  if (motion_heading_source_ready()) {
    current_angle_start_flag = 1;
    SysAnglePID_flag = 0;
    SysAnglePID_out = 0.0f;
  } else {
    current_angle_start_flag = 0;
    SysAnglePID_flag = 0;
    SysAnglePID_out = 0.0f;
    LOG_I("[OMNI-DIR-EXP] heading source unavailable at boot; KEY5 remains disarmed\r\n");
  }
#endif
  pid_timer_thread_example();
  EnableGlobalIRQ(0);
  rt_thread_mdelay(300);

  #if 0
  sokoban_run_demo();
  #endif
  if (!pid_tuning_mode_is_enabled()) {
    serial_uart_init();
  } else {
    LOG_I("[PID_TUNING] exclusive mode enabled. mode=%s wheel=%s display=%d wifi=%d\r\n",
               pid_tuning_mode_name(),
               pid_tuning_wheel_name(),
               display_enabled ? 1 : 0,
               wifi_enabled ? 1 : 0);
    LOG_I("[PID_TUNING] keys: KEY4=dir-step KEY2=duct KEY3=FWD KEY1=BACK SWITCH3(H/L)=LEFT/RIGHT default KEY5=ignored\r\n");
  }
  
  if (display_enabled) {
#if PWA_ENABLED && !PWA_MONITOR_ONLY_ENABLED
    // PWA 调参模式由 PWA 线程独占显示，避免与 display 线程并发。
#else
    display_demo();
#endif
  }

    AbsTimingStats abs_timing_stats;

    abs_timing_stats_reset(&abs_timing_stats);
  //------------------------------------------------
    while (1)
    {
        if (pid_tuning_mode_is_enabled()) {
            pid_tuning_handle_key_steps();
            rt_thread_delay(20);
            continue;
        }

        if(rt_sem_trytake(key1_sem) == RT_EOK)
        {

#if ENABLE_DEPART_DIR_KEYS
            // 2026-07-06 [start-zone-key-control-simple] KEY1 = BACK (全局 -Y, 日志 UP)
            //   调 HOLD 航向保持时, KEY1/KEY3 只负责选发车方向; 再按 KEY5 启动发车看角度环波形
            //   跟 solver_test_turn_angle_only 是不同功能, #if 互斥
            //   g_depart_direction 设了之后立刻按 KEY5 启动发车, 方向生效
            //   二次发车时如果想再换方向, 重新按 KEY1 (覆盖上次设置, 不清)
            depart_direction_select(1, "KEY1", "BACK");  // 1=BACK/UP
#elif KEY_TURN_PID_DEBUG_ENABLED
            // 任务执行中单次角度旋转测试 (无 anchor / 无延时 / 无归位)
            // 现场按一次按键1, 走一次 turn_to_angle, 看 sdbg 日志:
            //   rotated  : 1=真的转了, 0=已在 TURN_ARRIVAL_THRESHOLD_DEG 内没动
            //   final_heading : 旋转结束后 current_angle 残值
            // 改 target_angle 验证不同角度: 90.0f / 180.0f / -90.0f
            // 注意: ENABLE_DEPART_DIR_KEYS=1 时 KEY1 优先作为发车方向键, 本分支不会编译进来
            extern void solver_test_turn_angle_only(float target_angle);
			static int i = 0;
            current_angle_start_flag = 1;
            motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_TURN);
            SysAnglePID_flag = 1;
            solver_test_turn_angle_only(90.0f*(++i));

#endif
        }
        else if(rt_sem_trytake(key2_sem) == RT_EOK)
        {
#if KEY2_MODEL_REQ_ENABLED
            // KEY2: 模拟发送物体+数字模型识别请求 (预编译开关 KEY2_MODEL_REQ_ENABLED)
            openmv_request_object_identification();
            openmv_request_digit_identification();
            ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "request Both");
            buzzer_try_send(1);
#else
            // KEY2: 涵道风扇开关 toggle (上电默认关, 发车前按一次开启, 再按一次关闭)
            //   起步瞬间涵道已在作用, 两全其美: 既按需开启, 又保证发车即有下压力.
            int armed = duct_fan_toggle();
            LOG_I("[DUCT_FAN] KEY2 toggle -> %s\r\n", armed ? "ARMED (on)" : "DISARMED (off)");
            buzzer_try_send(1);
#endif
        }
        else if(rt_sem_trytake(key3_sem) == RT_EOK)
        {
#if ENABLE_DEPART_DIR_KEYS
            // 2026-07-06 [start-zone-key-control-simple] KEY3 = FWD (全局 +Y, 日志 DOWN)
            //   调 HOLD 航向保持时, KEY1/KEY3 只负责选发车方向; 再按 KEY5 启动发车看角度环波形
            //   跟原来 semantic_manual_continue 是不同功能, #if 互斥
            //   跟 KEY1 同源: g_depart_direction 设了之后立刻按 KEY5 启动发车
            depart_direction_select(2, "KEY3", "FWD");  // 2=FWD/DOWN
#else
            // 单步调试：继续推进到下一个自然动作断点
            int ret = semantic_manual_continue();
            if (ret == 0) {
                LOG_I("[MANUAL] KEY3 continue natural step. state=%s solver=%d,%d->%d,%d obs=%d\r\n",
                      semantic_manual_get_state_name(),
                      solver_current_row, solver_current_col,
                      solver_next_target_row, solver_next_target_col,
                      is_pose_observer_enabled());
                buzzer_try_send(1);
            } else {
                LOG_I("[MANUAL] KEY3 ignored. ret=%d state=%s obs=%d\r\n",
                      ret, semantic_manual_get_state_name(), is_pose_observer_enabled());
                buzzer_try_send(2);
            }
#endif
        }
        else if(rt_sem_trytake(key4_sem) == RT_EOK)
        {
            if (semantic_manual_is_waiting_visual_segment()) {
                int ret = semantic_manual_continue();
                if (ret == 0) {
                    LOG_I("[MANUAL] KEY4 continue visual segment. state=%s solver=%d,%d->%d,%d obs=%d\r\n",
                          semantic_manual_get_state_name(),
                          solver_current_row, solver_current_col,
                          solver_next_target_row, solver_next_target_col,
                          is_pose_observer_enabled());
                    buzzer_try_send(1);
                } else {
                    LOG_I("[MANUAL] KEY4 segment continue ignored. ret=%d state=%s obs=%d\r\n",
                          ret, semantic_manual_get_state_name(), is_pose_observer_enabled());
                    buzzer_try_send(2);
                }
            } else {
                // 单步调试：基于已缓存地图，启动 Phase0 并跑到第一个观测点后停下
                fault_monitor_mark(FAULT_BC_KEY4_MAIN, "key4_main");
                uint32_t key4_now_tick = rt_tick_get();
                OpenmvAbsDebugSnapshot key4_abs_debug = {0};
                int key4_abs_ok = openmv_abs_debug_snapshot_read(&key4_abs_debug);
                LOG_I("[KEY4 MAIN] src=phy/manual state=%s abs_rx=%d abs_ok=%d abs_seq=%d\r\n",
                           semantic_manual_get_state_name(),
                           key4_abs_ok ? key4_abs_debug.valid : 0,
                           key4_abs_ok ? key4_abs_debug.parse_ok : 0,
                           key4_abs_ok ? (int)key4_abs_debug.seq : 0);
                int ret = semantic_manual_request_phase0_start_from_source("phy/manual", key4_now_tick);
                if (ret == 0) {
                    LOG_I("[MANUAL] KEY4 phase0 start. state=%s solver=%d,%d->%d,%d obs=%d\r\n",
                          semantic_manual_get_state_name(),
                          solver_current_row, solver_current_col,
                          solver_next_target_row, solver_next_target_col,
                          is_pose_observer_enabled());
                    buzzer_try_send(1);
                } else {
                    LOG_I("[MANUAL] KEY4 ignored. ret=%d state=%s obs=%d\r\n",
                          ret, semantic_manual_get_state_name(), is_pose_observer_enabled());
                    buzzer_try_send(2);
                }
            }
        }
        else if(rt_sem_trytake(key5_sem) == RT_EOK)
        {
#if OMNI_DIRECTION_EXPERIMENT_ENABLED
            int ret = omni_direction_experiment_run();
            buzzer_try_send(ret == 0 ? 1 : 2);
#else
#if POSITION_LOOP_EXPERIMENT_ENABLED
            int ret = position_loop_experiment_run_sequence(POSITION_LOOP_EXPERIMENT_SEQUENCE);
            buzzer_try_send(ret == 0 ? 1 : 2);
#else
            // 单步调试第 1 步：
            // 离开发车区 -> 请求视觉端重新寻图 -> 拿到稳定有效地图后停车等待按键4
			current_angle_start_flag = 0;
			SysAnglePID_flag = 0;
			rt_thread_delay(100);
			current_angle_start_flag = 1;
			motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
			SysAnglePID_flag = 1;
			rt_thread_mdelay(START_ZONE_KEY5_HOLD_PREMOVE_MS);
			set_pose_observer_enabled(1);//启动位姿观测器
			extern void trigger_leave_start_zone(void);
			semantic_manual_on_wait_map();
			trigger_leave_start_zone();
			buzzer_try_send(1);
#endif
#endif
        }

        uint32_t now_tick = rt_tick_get();
        OpenmvAbsDebugSnapshot abs_debug = {0};
        int abs_debug_age_ms = -1;
        int abs_effective_age_ms = -1;
        int pose_row_g0 = -1;
        int pose_col_g0 = -1;
        int abs_car_row_g0 = -1;
        int abs_car_col_g0 = -1;
        char pose_g1[16] = {0};
        char abs_g1[16] = {0};
        char hint_text[128] = {0};
        char hint_line[128] = {0};
        char vis_banner[96] = {0};
        char ident_line[64] = {0};
        char move_text[32] = {0};
        char manual_state[32] = {0};
        VisualGuideSegmentStatus vis_status = {0};
        OpenmvIdentificationSnapshot object_ident_snap = {0};
        OpenmvIdentificationSnapshot digit_ident_snap = {0};
        int object_ident_age_ms = -1;
        int digit_ident_age_ms = -1;

        if (openmv_abs_debug_snapshot_read(&abs_debug)) {
            abs_debug_age_ms = (int)(now_tick - abs_debug.tick_ms);
            if (ABS_STAT_LOG_ENABLED && abs_debug.valid && abs_debug.parse_ok) {
                abs_timing_stats_update_and_maybe_print(&abs_timing_stats,
                                                        abs_debug_age_ms,
                                                        abs_debug.seq,
                                                        abs_debug.tick_ms);
            } else if (!ABS_STAT_LOG_ENABLED) {
                abs_timing_stats_reset(&abs_timing_stats);
            }
        }
        if (abs_debug_age_ms >= 0) {
            abs_effective_age_ms = abs_debug_age_ms;
        }

        motion_pose_project_grid(&pose_row_g0, &pose_col_g0);
        if (abs_debug.valid && abs_debug.parse_ok) {
            abs_car_row_g0 = abs_debug.car_row;
            abs_car_col_g0 = abs_debug.car_col;
        }

        display_format_grid_pair_g1_from_g0(pose_g1, sizeof(pose_g1), pose_row_g0, pose_col_g0);
        display_format_grid_pair_g1_from_g0(abs_g1, sizeof(abs_g1), abs_car_row_g0, abs_car_col_g0);
        if (openmv_object_identification_snapshot_read(&object_ident_snap)) {
            object_ident_age_ms = (int)(now_tick - object_ident_snap.tick_ms);
        }
        if (openmv_digit_identification_snapshot_read(&digit_ident_snap)) {
            digit_ident_age_ms = (int)(now_tick - digit_ident_snap.tick_ms);
        }
        if (object_ident_age_ms >= 0 || digit_ident_age_ms >= 0) {
            rt_snprintf(ident_line, sizeof(ident_line), "O:%c(%s) D:%c(%s)",
                        object_ident_snap.valid ? object_ident_snap.id : '-',
                        object_ident_snap.valid ? display_openmv_ident_label(object_ident_snap.id) : "--",
                        digit_ident_snap.valid ? digit_ident_snap.id : '-',
                        digit_ident_snap.valid ? display_openmv_ident_label(digit_ident_snap.id) : "--");
        }
        float digit_fps = openmv_digit_fps_get();
        float object_fps = openmv_object_fps_get();
        float map_fps = openmv_map_fps_get();
        display_compact_single_line(manual_state, sizeof(manual_state), semantic_manual_get_state_name());

        if (vis_status.can_continue &&
            !vis_status.valid &&
            vis_status.review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
            rt_snprintf(vis_banner, sizeof(vis_banner),
                        "稳检无新ABS 已放行 %d->%d Q%u>%u",
                        (int)vis_status.completed_segments,
                        (int)vis_status.next_segment_index,
                        (unsigned int)vis_status.ref_seq,
                        (unsigned int)vis_status.last_seq);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW, "%s", vis_banner);
        } else {
            ipsPhone_show(IPS_X_LEFT, IPS_LINE1, BLACK, " ");
        }

        if (vis_status.no_new_abs_relax_total > 0u) {
            ipsPhone_show(IPS_X_LEFT, IPS_LINE2,
                          vis_status.no_new_abs_relax_streak > 0u ? YELLOW : CYAN,
                          "放行计数 总:%u 连:%u",
                          (unsigned int)vis_status.no_new_abs_relax_total,
                          (unsigned int)vis_status.no_new_abs_relax_streak);
        } else {
            ipsPhone_show(IPS_X_LEFT, IPS_LINE2, BLACK, " ");
        }

        if (object_ident_age_ms >= 0 || digit_ident_age_ms >= 0) {
            int show_age = (object_ident_age_ms >= 0) ? object_ident_age_ms : digit_ident_age_ms;
            ipsPhone_show(IPS_X_LEFT, IPS_LINE23,
                          show_age <= 1000 ? CYAN : YELLOW,
                          "%s", ident_line);
        } else {
            ipsPhone_show(IPS_X_LEFT, IPS_LINE23, BLACK, " ");
        }

        /* Four-wheel adaptive speed feedback, in pulse/2ms. */
        ipsPhone_show(IPS_X_LEFT, IPS_LINE3, PINK,
                      "ENC %.2f/%.2f/%.2f/%.2f",
                      encoder_Left_F_speed, encoder_Right_F_speed,
                      encoder_Left_B_speed, encoder_Right_B_speed);
        /* 四轮解算 current_position 对比 */
        ipsPhone_show(IPS_X_LEFT, IPS_LINE4, PINK,
                      "POS x:%.1f y:%.1f a:%.1f",
                      current_position.x, current_position.y, current_angle);

        if (g_display_overlay_mode == DISPLAY_MODE_RACE) {
            ipsPhone_show(IPS_X_LEFT, IPS_LINE4, YELLOW, "模式:比赛 运动:%s",
                          move_text);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE5, YELLOW, "位姿:%s 角:%.1f",
                          pose_g1, current_angle);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE6, GREEN, "视觉:%s 浮:%.2f,%.2f",
                          abs_g1, abs_debug.abs_row, abs_debug.abs_col);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE7, YELLOW, "目标:%d,%d->%d,%d %c",
                          solver_current_row, solver_current_col,
                          solver_next_target_row, solver_next_target_col, solver_next_dir);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE8, CYAN, "协议:ABS+CRC+ADIAG");
            ipsPhone_show(IPS_X_LEFT, IPS_LINE9, YELLOW, "总龄:%dms Q:%d",
                          abs_effective_age_ms, (int)abs_debug.seq);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE10, GREEN, "车体cm:%.1f,%.1f",
                          current_position.x, current_position.y);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE11, GREEN, "视觉cm:%.1f,%.1f",
                          abs_debug.abs_col * GRID_X_UNIT, abs_debug.abs_row * GRID_Y_UNIT);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE12, CYAN, "提示:%s",
                          hint_line);
            display_clear_overlay_lines(13, 15);
            display_clear_overlay_lines(18, 18);
        } else {
//            ipsPhone_show(IPS_X_LEFT, IPS_LINE4, YELLOW, "模式:诊断 ABS:%d/%d F:%d",
//                          abs_debug.valid, abs_debug.parse_ok, abs_debug.parse_fail_count);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE5, GREEN, "ABS:%s 浮:%.2f,%.2f",
                          abs_g1, abs_debug.abs_row, abs_debug.abs_col);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE6, YELLOW, "位姿:%s 角:%.1f",
                          pose_g1, current_angle);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE7, CYAN, "ODO x:%.1f y:%.1f",
                          current_position.x, current_position.y);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE8, YELLOW, "解算:%d,%d->%d,%d %c",
                          solver_current_row, solver_current_col,
                          solver_next_target_row, solver_next_target_col, solver_next_dir);
//            ipsPhone_show(IPS_X_LEFT, IPS_LINE11, YELLOW, "运动:%s",
//                          move_text);
//            ipsPhone_show(IPS_X_LEFT, IPS_LINE12, GREEN, "车体cm:%.1f,%.1f",
//                          current_position.x, current_position.y);
//            ipsPhone_show(IPS_X_LEFT, IPS_LINE13, GREEN, "视觉cm:%.1f,%.1f",
//                          abs_debug.abs_col * GRID_X_UNIT, abs_debug.abs_row * GRID_Y_UNIT);
//            ipsPhone_show(IPS_X_LEFT, IPS_LINE15, CYAN, "提示:%s",
//                          hint_line);
//            display_clear_overlay_lines(18, 18);
        }

        ipsPhone_show(IPS_X_LEFT, IPS_LINE17, CYAN,
                      "数字模型FPS:%.1f", (double)digit_fps);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE18, CYAN,
                      "物体模型FPS:%.1f", (double)object_fps);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE16, CYAN,
                      "地图FPS:%.1f", (double)map_fps);

        {
            uint32_t break_cnt = openmv_abs_break_count_get();
            ipsPhone_show(IPS_X_LEFT, IPS_LINE13,
                          break_cnt > 0u ? YELLOW : CYAN,
                          "ABS断流:%d(%s)", (int)break_cnt,
                          openmv_abs_break_reason_label(openmv_abs_break_last_reason_get()));
        }
        {
            /* Classic mode error code (CLS_ERR_*), 0=normal */
            if (g_classic_error_code != 0) {
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                ClassicExecDiagSnapshot classic_diag = {0};
                if (classic_exec_diag_snapshot_read(&classic_diag)) {
                    if (classic_diag.stage == CLASSIC_EXEC_DIAG_POSE_SYNC &&
                        classic_diag.target_row > 0 && classic_diag.target_col > 0 &&
                        classic_diag.observed_row > 0 && classic_diag.observed_col > 0) {
                        ipsPhone_show(IPS_X_LEFT, IPS_LINE14, RED,
                                      "C%d:POSE E%d,%d A%d,%d",
                                      g_classic_error_code,
                                      classic_diag.target_row, classic_diag.target_col,
                                      classic_diag.observed_row, classic_diag.observed_col);
                    } else if (classic_diag.target_row > 0 && classic_diag.target_col > 0) {
                        ipsPhone_show(IPS_X_LEFT, IPS_LINE14, RED,
                                      "C%d:%s/%s T%d,%d",
                                      g_classic_error_code,
                                      classic_exec_diag_stage_label(classic_diag.stage),
                                      classic_exec_diag_result_label(classic_diag.move_result),
                                      classic_diag.target_row, classic_diag.target_col);
                    } else {
                        ipsPhone_show(IPS_X_LEFT, IPS_LINE14, RED,
                                      "C%d:%s/%s",
                                      g_classic_error_code,
                                      classic_exec_diag_stage_label(classic_diag.stage),
                                      classic_exec_diag_result_label(classic_diag.move_result));
                    }
                } else
#endif
                {
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE14, RED,
                                  "ClsErr:%d", g_classic_error_code);
                }
            } else {
                ipsPhone_show(IPS_X_LEFT, IPS_LINE14, CYAN,
                              "ClsErr:0");
            }
        }
        {
            /* 二次发车错误码 (SD_ERR_*), 0=正常 */
            int sd_err = second_departure_error_code_get();
            if (sd_err != 0) {
                ipsPhone_show(IPS_X_LEFT, IPS_LINE15, RED,
                              "SDErr:%d(%s)", sd_err, second_departure_error_label(sd_err));
            } else {
                ipsPhone_show(IPS_X_LEFT, IPS_LINE15, CYAN,
                              "SDErr:0");
            }
        }
				rt_thread_delay(100);
		}
}
