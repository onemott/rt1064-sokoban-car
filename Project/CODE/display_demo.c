#include "My_all_headfile.h"

// PAW3395 motion data shared with main.c
extern volatile int16_t paw_dx;
extern volatile int16_t paw_dy;
extern volatile float   paw_x_mm;
extern volatile float   paw_y_mm;

#if OPENART_FINDMAP_FPS_ENABLED
/* 找图帧率监控页 (2026-08-18 增, 逻辑页 14):
 * IPS200PRO 物理页上限 10 (zf_device_ips200pro.c MAX_ID_PAGE), 非 PID 模式
 * init 链已用满, 本页 page_create 预期失败 (与 page9-13 现状一致); 其 label
 * 与编码器监控页 (Page13) 共用宿主物理页 (page_id[8] 创建的物理页 10),
 * 页切换时靠 set_hidden 互斥显隐 (参照报警详情页复用宿主页先例)。 */
#define FPS_MONITOR_PAGE_INDEX 14
#define NORMAL_PAGE_COUNT 15
#else
#define NORMAL_PAGE_COUNT 14
#endif
#if BUZZER_IPS200PRO_DETAIL_ENABLED
#define ALARM_DISPLAY_PAGE_INDEX NORMAL_PAGE_COUNT
#define TOTAL_PAGES  (NORMAL_PAGE_COUNT + 1)
#if IPS200PRO_ALARM_ONLY_ENABLED
#define ALARM_DISPLAY_FIXED_ROWS          3u
#define ALARM_DISPLAY_IDS_PER_ROW         4u
#if (BUZZER_ALARM_DISPLAY_ROWS <= ALARM_DISPLAY_FIXED_ROWS)
#error "BUZZER_ALARM_DISPLAY_ROWS must leave room for alarm history"
#endif
#define ALARM_DISPLAY_EVENT_ROWS          (BUZZER_ALARM_DISPLAY_ROWS - ALARM_DISPLAY_FIXED_ROWS)
#define ALARM_DISPLAY_POSITION_ROW        ALARM_DISPLAY_EVENT_ROWS
#define ALARM_DISPLAY_ADC_FRONT_ROW       (ALARM_DISPLAY_POSITION_ROW + 1u)
#define ALARM_DISPLAY_ADC_REAR_ROW        (ALARM_DISPLAY_POSITION_ROW + 2u)
#else
#define ALARM_DISPLAY_EVENT_ROWS     BUZZER_ALARM_DISPLAY_ROWS
#endif
#else
#define TOTAL_PAGES  NORMAL_PAGE_COUNT
#endif
#define PID_TUNING_PAGE_INDEX 1
#define PID_TUNING_PAGE2_INDEX 2
#if !IPS200PRO_ALARM_ONLY_ENABLED
#define ALARM_DISPLAY_HOST_PAGE_INDEX 9
#endif
#define ENCODER_MONITOR_PAGE_INDEX 13   // 2026-06-27: 开机默认页 (硬件验证用)
#define PID_TUNING_PARAM_LABEL_COUNT 10
#define PID_TUNING_PAGE2_LABEL_COUNT 1
#define PID_TUNING_PARAM_TEXT_WIDTH 320
#define PID_TUNING_IMAGE_X 8
#define PID_TUNING_IMAGE_Y 30
#define PID_TUNING_IMAGE_WIDTH 304
#define PID_TUNING_IMAGE_HEIGHT 176
#define PID_TUNING_IMAGE_HISTORY_CAPACITY PID_TUNING_IMAGE_WIDTH
#define PID_TUNING_IMAGE_REFRESH_TICKS 1u
#define PID_TUNING_IMAGE_RANGE_MARGIN 1.20f
#define PID_TUNING_IMAGE_RANGE_EXPAND_ALPHA 0.35f
#define PID_TUNING_IMAGE_RANGE_SHRINK_ALPHA 0.12f
#define PID_TUNING_IMAGE_RANGE_EPSILON 0.05f
#define PID_TUNING_IMAGE_RECT_ID_FRAME 1u
#define PID_TUNING_IMAGE_LINE_ID_BASELINE 1u
#define PID_TUNING_IMAGE_LINE_ID_WAVE 2u
#define PID_TUNING_IMAGE_LINE_ID_STEP_MARKER 3u

uint16 page_id[TOTAL_PAGES];
uint16 label_id[10];
uint16 table_id[2];
uint16 meter_id[2];
uint16 clock_id;
uint16 progress_bar_id[4];
uint16 calendar_id;
uint16 waveform_id;
uint16 image_id;
uint16 container_id[3];
static uint16 system_label_id[8];
static uint16 encoder_label_id[12];  // 2026-08-11: page 13 (0=header 1-4=LF/RF/LB/RB 5=footer 6,9=段头 7-8,10-11=里程计速度/位置)
#if OPENART_FINDMAP_FPS_ENABLED
// Page14 找图帧率页: 0=标题 1=MFPS值 2=数据年龄 3=累计报文数 4=无数据提示
#define FPS_MONITOR_LABEL_COUNT 5
#define FPS_MONITOR_HOST_PAGE_INDEX 8   /* 宿主物理页 = init_page8_drawing 创建的物理页 10 */
static uint16 fps_monitor_label_id[FPS_MONITOR_LABEL_COUNT];
#endif
static uint16 pid_tuning_param_label_id[PID_TUNING_PARAM_LABEL_COUNT];
static uint16 pid_tuning_page2_label_id[PID_TUNING_PAGE2_LABEL_COUNT];
static uint16 pid_tuning_page2_image_id = 0;
static uint32_t pid_tuning_image_seen_reset_token = 0xFFFFFFFFu;
static uint16_t pid_tuning_image_sample_count = 0u;
static uint16_t pid_tuning_image_refresh_tick = 0u;
static float pid_tuning_image_display_range = 1.0f;
static uint8_t pid_tuning_page2_initialized = 0u;
static uint8_t pid_tuning_image_dirty = 0u;
static uint8_t pid_tuning_image_step_marker_pending = 0u;
static int16_t pid_tuning_image_step_marker_index = -1;
static float pid_tuning_image_history[PID_TUNING_IMAGE_HISTORY_CAPACITY];
static ips200pro_image_line_uint16_struct pid_tuning_image_wave_points[PID_TUNING_IMAGE_HISTORY_CAPACITY];
static ips200pro_image_line_uint16_struct pid_tuning_image_baseline_points[2];
static ips200pro_image_line_uint16_struct pid_tuning_image_step_marker_points[2];

#if BUZZER_IPS200PRO_DETAIL_ENABLED
#if IPS200PRO_ALARM_ONLY_ENABLED
static uint16 alarm_display_label_id[BUZZER_ALARM_DISPLAY_ROWS];
#else
static uint16 alarm_display_table_id = 0u;
static volatile int alarm_display_return_page = ENCODER_MONITOR_PAGE_INDEX;
#endif
static volatile uint8_t alarm_display_page_latched = 0u;
static uint32_t alarm_display_rendered_generation = 0xFFFFFFFFu;
static uint8_t alarm_display_page_ready = 0u;
#endif

volatile uint32 system_ms_counter = 0;

int16 wave_value = 0;
int8 wave_direction = 1;
uint8 progress_value = 0;
int8 progress_dir = 1;

int current_page = ENCODER_MONITOR_PAGE_INDEX;

void page_display_paw3395(void) {}
void page_display_basic_param(void) {}
void page_display_velocity(void) {}
void page_display_left_island_parameter(void) {}
void page_display_right_island_parameter(void) {}
void page_display_crossroad_parameter(void) {}
void page_display_sensors(void) {}
void page_display_image(void) {}
void page_display_track_translate_approach_box(void) {}

static float pid_tuning_image_quantize_range(float raw_range)
{
    float scale = 1.0f;
    float normalized = raw_range;
    float quantized;

    if (normalized < 1.0f) {
        normalized = 1.0f;
    }

    while (normalized > 10.0f) {
        normalized /= 10.0f;
        scale *= 10.0f;
    }

    if (normalized <= 1.0f) {
        quantized = 1.0f;
    } else if (normalized <= 1.5f) {
        quantized = 1.5f;
    } else if (normalized <= 2.0f) {
        quantized = 2.0f;
    } else if (normalized <= 3.0f) {
        quantized = 3.0f;
    } else if (normalized <= 5.0f) {
        quantized = 5.0f;
    } else if (normalized <= 8.0f) {
        quantized = 8.0f;
    } else {
        quantized = 10.0f;
    }

    return quantized * scale;
}

static float pid_tuning_image_base_abs(const PidTuningSnapshot *snapshot)
{
    float base_range = PID_TUNING_SPEED_STEP_PULSE;

    if (snapshot != RT_NULL && snapshot->step_amplitude > 1.0f) {
        base_range = snapshot->step_amplitude;
    }
    if (base_range < 1.0f) {
        base_range = 1.0f;
    }
    return base_range;
}

static float pid_tuning_image_observed_abs(const PidTuningSnapshot *snapshot)
{
    float max_abs = pid_tuning_image_base_abs(snapshot);
    uint16_t index;

    if (snapshot != RT_NULL) {
        float target_abs = fabsf(snapshot->target);
        float feedback_abs = fabsf(snapshot->feedback);

        if (target_abs > max_abs) {
            max_abs = target_abs;
        }
        if (feedback_abs > max_abs) {
            max_abs = feedback_abs;
        }
    }

    for (index = 0u; index < pid_tuning_image_sample_count; index++) {
        float sample_abs = fabsf(pid_tuning_image_history[index]);
        if (sample_abs > max_abs) {
            max_abs = sample_abs;
        }
    }

    if (max_abs < 1.0f) {
        max_abs = 1.0f;
    }
    return max_abs;
}

static float pid_tuning_image_range_abs(const PidTuningSnapshot *snapshot)
{
    float base_abs;

    if (snapshot == RT_NULL) {
        return 1.0f;
    }

    base_abs = pid_tuning_image_observed_abs(snapshot) * PID_TUNING_IMAGE_RANGE_MARGIN;
    if (base_abs < 1.0f) {
        base_abs = 1.0f;
    }
    return pid_tuning_image_quantize_range(base_abs);
}

static float pid_tuning_image_current_abs(void)
{
    if (pid_tuning_image_display_range < 1.0f) {
        pid_tuning_image_display_range = 1.0f;
    }
    return pid_tuning_image_display_range;
}

static uint16_t pid_tuning_image_encode_y(float value)
{
    float max_abs = pid_tuning_image_current_abs();
    float normalized = value;
    float drawable_half_height = (PID_TUNING_IMAGE_HEIGHT / 2.0f) - 6.0f;
    float center_y = (PID_TUNING_IMAGE_HEIGHT - 1) / 2.0f;
    int16_t pixel_y;

    if (drawable_half_height < 1.0f) {
        drawable_half_height = 1.0f;
    }
    if (normalized > max_abs) {
        normalized = max_abs;
    } else if (normalized < -max_abs) {
        normalized = -max_abs;
    }

    pixel_y = (int16_t)(center_y - (normalized * (drawable_half_height / max_abs)));
    if (pixel_y < 1) {
        pixel_y = 1;
    } else if (pixel_y > (PID_TUNING_IMAGE_HEIGHT - 2)) {
        pixel_y = PID_TUNING_IMAGE_HEIGHT - 2;
    }
    return (uint16_t)pixel_y;
}

static void pid_tuning_page2_reset_state(void)
{
    pid_tuning_image_seen_reset_token = 0xFFFFFFFFu;
    pid_tuning_image_sample_count = 0u;
    pid_tuning_image_refresh_tick = 0u;
    pid_tuning_image_display_range = 1.0f;
    pid_tuning_page2_initialized = 0u;
    pid_tuning_image_dirty = 1u;
    pid_tuning_image_step_marker_pending = 0u;
    pid_tuning_image_step_marker_index = -1;
}

static void pid_tuning_page2_prepare_for_entry(void)
{
    pid_tuning_image_sample_count = 0u;
    pid_tuning_image_refresh_tick = 0u;
    pid_tuning_page2_initialized = 0u;
    pid_tuning_image_dirty = 1u;
    pid_tuning_image_step_marker_pending = 0u;
    pid_tuning_image_step_marker_index = -1;
}

static void pid_tuning_image_append_feedback(float feedback)
{
    uint16_t index;

    if (pid_tuning_image_sample_count < PID_TUNING_IMAGE_HISTORY_CAPACITY) {
        pid_tuning_image_history[pid_tuning_image_sample_count++] = feedback;
    } else {
        for (index = 1u; index < PID_TUNING_IMAGE_HISTORY_CAPACITY; index++) {
            pid_tuning_image_history[index - 1u] = pid_tuning_image_history[index];
        }
        pid_tuning_image_history[PID_TUNING_IMAGE_HISTORY_CAPACITY - 1u] = feedback;
        if (pid_tuning_image_step_marker_index >= 0) {
            pid_tuning_image_step_marker_index--;
        }
    }

    if (pid_tuning_image_step_marker_pending) {
        pid_tuning_image_step_marker_pending = 0u;
        pid_tuning_image_step_marker_index = (int16_t)(pid_tuning_image_sample_count - 1u);
    } else if (pid_tuning_image_step_marker_index >= (int16_t)pid_tuning_image_sample_count) {
        pid_tuning_image_step_marker_index = (int16_t)(pid_tuning_image_sample_count - 1u);
    }

    pid_tuning_image_dirty = 1u;
}

static void pid_tuning_image_update_display_range(const PidTuningSnapshot *snapshot)
{
    float desired_range;
    float current_range;
    float alpha;
    float next_range;

    if (snapshot == RT_NULL) {
        return;
    }

    desired_range = pid_tuning_image_range_abs(snapshot);
    current_range = pid_tuning_image_current_abs();

    if (fabsf(desired_range - current_range) <= PID_TUNING_IMAGE_RANGE_EPSILON) {
        return;
    }

    alpha = (desired_range > current_range) ?
            PID_TUNING_IMAGE_RANGE_EXPAND_ALPHA :
            PID_TUNING_IMAGE_RANGE_SHRINK_ALPHA;
    next_range = current_range + (desired_range - current_range) * alpha;

    if (next_range < 1.0f) {
        next_range = 1.0f;
    }
    if (fabsf(desired_range - next_range) <= PID_TUNING_IMAGE_RANGE_EPSILON) {
        next_range = desired_range;
    }

    pid_tuning_image_display_range = next_range;
    pid_tuning_image_dirty = 1u;
}

static uint16_t pid_tuning_image_build_wave_points(void)
{
    uint16_t index;

    if (pid_tuning_image_sample_count == 0u) {
        pid_tuning_image_wave_points[0].x = 1u;
        pid_tuning_image_wave_points[0].y = PID_TUNING_IMAGE_HEIGHT / 2u;
        pid_tuning_image_wave_points[1] = pid_tuning_image_wave_points[0];
        return 2u;
    }

    for (index = 0u; index < pid_tuning_image_sample_count; index++) {
        pid_tuning_image_wave_points[index].x = (uint16_t)(index + 1u);
        pid_tuning_image_wave_points[index].y = pid_tuning_image_encode_y(pid_tuning_image_history[index]);
    }

    if (pid_tuning_image_sample_count == 1u) {
        pid_tuning_image_wave_points[1] = pid_tuning_image_wave_points[0];
        pid_tuning_image_wave_points[1].x++;
        return 2u;
    }

    return pid_tuning_image_sample_count;
}

static void pid_tuning_page2_draw_wave(void)
{
    uint16_t point_count;
    uint16_t marker_x;
    uint16_t marker_color;

    if (pid_tuning_page2_image_id == 0) {
        return;
    }

    pid_tuning_image_baseline_points[0].x = 1u;
    pid_tuning_image_baseline_points[0].y = PID_TUNING_IMAGE_HEIGHT / 2u;
    pid_tuning_image_baseline_points[1].x = PID_TUNING_IMAGE_WIDTH - 2u;
    pid_tuning_image_baseline_points[1].y = PID_TUNING_IMAGE_HEIGHT / 2u;

    point_count = pid_tuning_image_build_wave_points();

    ips200pro_image_draw_rectangle(pid_tuning_page2_image_id,
                                   PID_TUNING_IMAGE_RECT_ID_FRAME,
                                   0,
                                   0,
                                   PID_TUNING_IMAGE_WIDTH - 1u,
                                   PID_TUNING_IMAGE_HEIGHT - 1u,
                                   RGB565_WHITE);
    ips200pro_image_draw_line(pid_tuning_page2_image_id,
                              PID_TUNING_IMAGE_LINE_ID_BASELINE,
                              pid_tuning_image_baseline_points,
                              2u,
                              IMAGE_LINE_TYPE_UINT16,
                              IPS200PRO_RGB888_TO_RGB565(80, 80, 80));
    ips200pro_image_draw_line(pid_tuning_page2_image_id,
                              PID_TUNING_IMAGE_LINE_ID_WAVE,
                              pid_tuning_image_wave_points,
                              point_count,
                              IMAGE_LINE_TYPE_UINT16,
                              RGB565_CYAN);
    if (pid_tuning_image_step_marker_index >= 0 &&
        pid_tuning_image_step_marker_index < (int16_t)pid_tuning_image_sample_count) {
        marker_x = (uint16_t)(pid_tuning_image_step_marker_index + 1);
        if (marker_x > (PID_TUNING_IMAGE_WIDTH - 2u)) {
            marker_x = PID_TUNING_IMAGE_WIDTH - 2u;
        }
        pid_tuning_image_step_marker_points[0].x = marker_x;
        pid_tuning_image_step_marker_points[0].y = 1u;
        pid_tuning_image_step_marker_points[1].x = marker_x;
        pid_tuning_image_step_marker_points[1].y = PID_TUNING_IMAGE_HEIGHT - 2u;
        marker_color = RGB565_YELLOW;
    } else {
        // Overwrite the previous marker with a harmless hidden point when no marker is active.
        pid_tuning_image_step_marker_points[0].x = 0u;
        pid_tuning_image_step_marker_points[0].y = 0u;
        pid_tuning_image_step_marker_points[1] = pid_tuning_image_step_marker_points[0];
        marker_color = RGB565_BLACK;
    }
    ips200pro_image_draw_line(pid_tuning_page2_image_id,
                              PID_TUNING_IMAGE_LINE_ID_STEP_MARKER,
                              pid_tuning_image_step_marker_points,
                              2u,
                              IMAGE_LINE_TYPE_UINT16,
                              marker_color);
    ips200pro_image_refresh(pid_tuning_page2_image_id);
    pid_tuning_image_dirty = 0u;
}

static int pid_tuning_is_valid_page(int page)
{
    return (page == PID_TUNING_PAGE_INDEX) || (page == PID_TUNING_PAGE2_INDEX);
}

static void pid_tuning_drain_key3_sem(void);

#if BUZZER_IPS200PRO_DETAIL_ENABLED
static void init_alarm_display_page(void)
{
#if IPS200PRO_ALARM_ONLY_ENABLED
    uint8_t row;

    if (page_id[ALARM_DISPLAY_PAGE_INDEX] == 0u) {
        LOG_I("[ALARM_DISPLAY] init page failed\r\n");
        return;
    }

    for (row = 0u; row < BUZZER_ALARM_DISPLAY_ROWS; row++) {
        alarm_display_label_id[row] = ips200pro_label_create(0,
                                                             (int16)(row * 20u),
                                                             220u,
                                                             20u);
        if (alarm_display_label_id[row] == 0u) {
            LOG_I("[ALARM_DISPLAY] label create failed row=%u\r\n",
                       (unsigned int)(row + 1u));
            return;
        }
        ips200pro_label_printf(alarm_display_label_id[row], "");
        ips200pro_set_color(alarm_display_label_id[row], COLOR_FOREGROUND, RGB565_WHITE);
        ips200pro_set_color(alarm_display_label_id[row], COLOR_BACKGROUND, COLOR_FOREGROUND);
        ips200pro_set_font(alarm_display_label_id[row], FONT_SIZE_16);
    }
    ips200pro_set_color(alarm_display_label_id[ALARM_DISPLAY_POSITION_ROW],
                        COLOR_FOREGROUND,
                        RGB565_GREEN);
    ips200pro_set_font(alarm_display_label_id[ALARM_DISPLAY_POSITION_ROW], FONT_SIZE_14);
    alarm_display_page_ready = 1u;
    LOG_I("[ALARM_DISPLAY] ready page=1 labels=1-14\r\n");
#else
    uint16 width = pid_tuning_mode_is_enabled() ? 320u : 220u;
    ips200pro_font_size_enum font = pid_tuning_mode_is_enabled() ? FONT_SIZE_14 : FONT_SIZE_16;
    int host_page = pid_tuning_mode_is_enabled() ?
        PID_TUNING_PAGE2_INDEX : ALARM_DISPLAY_HOST_PAGE_INDEX;
    uint8_t row;

    page_id[ALARM_DISPLAY_PAGE_INDEX] = page_id[host_page];
    if (page_id[ALARM_DISPLAY_PAGE_INDEX] == 0u) {
        return;
    }

    /* IPS200PRO 只支持 10 个物理页和 50 个标签。复用合法宿主页，并用最后创建的
     * 不透明表格覆盖内容区，避免越界 page 11 / label 51..64 被屏幕静默丢弃。 */
    ips200pro_page_switch(page_id[host_page], PAGE_ANIM_OFF);
    alarm_display_table_id = ips200pro_table_create(0,
                                                     0,
                                                     BUZZER_ALARM_DISPLAY_ROWS,
                                                     1u);
    if (alarm_display_table_id == 0u) {
        return;
    }
    ips200pro_table_set_col_width(alarm_display_table_id, 1u, width);
    ips200pro_set_color(alarm_display_table_id, COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(alarm_display_table_id, COLOR_BACKGROUND, COLOR_FOREGROUND);
    ips200pro_set_font(alarm_display_table_id, font);
    for (row = 0u; row < BUZZER_ALARM_DISPLAY_ROWS; row++) {
        ips200pro_table_cell_printf(alarm_display_table_id, row + 1u, 1u, "");
    }
    ips200pro_set_hidden(alarm_display_table_id, 1u);
    alarm_display_page_ready = 1u;
#endif
}

#if !IPS200PRO_ALARM_ONLY_ENABLED
static void alarm_display_set_visible(uint8_t visible)
{
    if (visible) {
        ips200pro_page_set_title_name(page_id[ALARM_DISPLAY_PAGE_INDEX], "报警详情");
        ips200pro_set_hidden(alarm_display_table_id, 0u);
    } else {
        ips200pro_set_hidden(alarm_display_table_id, 1u);
        ips200pro_page_set_title_name(page_id[ALARM_DISPLAY_PAGE_INDEX],
                                      pid_tuning_mode_is_enabled() ?
                                      "PID波形" : "显示信息");
    }
}
#endif

#if IPS200PRO_ALARM_ONLY_ENABLED
static uint8_t alarm_display_event_is_identification(
    const buzzer_alarm_display_event_t *event)
{
    buzzer_alarm_display_event_kind_t kind =
        (buzzer_alarm_display_event_kind_t)event->kind;
    return (kind == BUZZ_ALARM_DISPLAY_EVENT_OBJECT_ID ||
            kind == BUZZ_ALARM_DISPLAY_EVENT_DIGIT_ID) ? 1u : 0u;
}

static void alarm_display_write_event_row(uint8_t row,
                                          const char *line,
                                          uint16_t color)
{
    ips200pro_set_color(alarm_display_label_id[row], COLOR_FOREGROUND, color);
    ips200pro_label_printf(alarm_display_label_id[row], "%s", line);
}

static void alarm_display_render_prioritized(
    const buzzer_alarm_display_snapshot_t *snapshot)
{
    char line[BUZZER_ALARM_DISPLAY_LINE_SIZE];
    uint8_t alarm_count = 0u;
    uint8_t alarm_skip;
    uint8_t identification_count = 0u;
    uint8_t identification_skip;
    uint8_t identification_capacity;
    uint8_t token_count = 0u;
    uint8_t row = 0u;
    uint8_t index;

    for (index = 0u; index < snapshot->count; index++) {
        if (alarm_display_event_is_identification(&snapshot->events[index])) {
            identification_count++;
        } else {
            alarm_count++;
        }
    }

    alarm_skip = (alarm_count > ALARM_DISPLAY_EVENT_ROWS) ?
                 (alarm_count - ALARM_DISPLAY_EVENT_ROWS) : 0u;
    for (index = 0u; index < snapshot->count && row < ALARM_DISPLAY_EVENT_ROWS; index++) {
        if (alarm_display_event_is_identification(&snapshot->events[index])) {
            continue;
        }
        if (alarm_skip > 0u) {
            alarm_skip--;
            continue;
        }
        buzzer_alarm_display_format_line(&snapshot->events[index], line, sizeof(line));
        alarm_display_write_event_row(row++, line, RGB565_RED);
    }

    identification_capacity =
        (uint8_t)((ALARM_DISPLAY_EVENT_ROWS - row) * ALARM_DISPLAY_IDS_PER_ROW);
    identification_skip = (identification_count > identification_capacity) ?
                          (identification_count - identification_capacity) : 0u;
    line[0] = '\0';
    for (index = 0u; index < snapshot->count && row < ALARM_DISPLAY_EVENT_ROWS; index++) {
        const buzzer_alarm_display_event_t *event = &snapshot->events[index];
        const char *separator;
        const char *prefix;
        size_t used;

        if (!alarm_display_event_is_identification(event)) {
            continue;
        }
        if (identification_skip > 0u) {
            identification_skip--;
            continue;
        }

        separator = (token_count == 0u) ? "" :
                    ((token_count & 1u) ? " " : " | ");
        prefix = (event->kind == BUZZ_ALARM_DISPLAY_EVENT_OBJECT_ID) ? "物" : "数";
        used = strlen(line);
        rt_snprintf(line + used,
                    (uint32_t)(sizeof(line) - used),
                    "%s%u:%s%c",
                    separator,
                    (unsigned int)event->seq,
                    prefix,
                    (char)event->code);
        token_count++;

        if (token_count == ALARM_DISPLAY_IDS_PER_ROW) {
            alarm_display_write_event_row(row++, line, RGB565_CYAN);
            line[0] = '\0';
            token_count = 0u;
        }
    }
    if (token_count > 0u && row < ALARM_DISPLAY_EVENT_ROWS) {
        alarm_display_write_event_row(row++, line, RGB565_CYAN);
    }

    while (row < ALARM_DISPLAY_EVENT_ROWS) {
        alarm_display_write_event_row(row++, "", RGB565_WHITE);
    }
}
#endif

static void alarm_display_render(const buzzer_alarm_display_snapshot_t *snapshot)
{
#if !IPS200PRO_ALARM_ONLY_ENABLED
    char line[BUZZER_ALARM_DISPLAY_LINE_SIZE];
    uint8_t event_start;
    uint8_t event_index;
    uint8_t row;
#endif

    if (snapshot == RT_NULL || snapshot->generation == alarm_display_rendered_generation) {
        return;
    }

#if IPS200PRO_ALARM_ONLY_ENABLED
    alarm_display_render_prioritized(snapshot);
#else
    event_start = (snapshot->count > ALARM_DISPLAY_EVENT_ROWS) ?
                  (snapshot->count - ALARM_DISPLAY_EVENT_ROWS) : 0u;
    for (row = 0u; row < ALARM_DISPLAY_EVENT_ROWS; row++) {
        event_index = event_start + row;
        if (event_index < snapshot->count) {
            buzzer_alarm_display_format_line(&snapshot->events[event_index],
                                             line,
                                             sizeof(line));
            ips200pro_table_cell_printf(alarm_display_table_id, row + 1u, 1u, "%s", line);
        } else {
            ips200pro_table_cell_printf(alarm_display_table_id, row + 1u, 1u, "");
        }
    }
#endif
    alarm_display_rendered_generation = snapshot->generation;
}

#if IPS200PRO_ALARM_ONLY_ENABLED
static void alarm_display_status_service(void)
{
    if (!alarm_display_page_ready) {
        return;
    }

#if DRIVER_CURRENT_ADC_ENABLED
    i_loop_ctrl_sample_all();
#endif
    ips200pro_label_printf(alarm_display_label_id[ALARM_DISPLAY_POSITION_ROW],
                           "POS X:%.1f Y:%.1f Z:%.1f",
                           current_position.x,
                           current_position.y,
                           current_position.z);
#if DRIVER_CURRENT_ADC_ENABLED
    ips200pro_label_printf(alarm_display_label_id[ALARM_DISPLAY_ADC_FRONT_ROW],
                           "ADC LF:%u RF:%u",
                           (unsigned int)i_loop_ctrl_get_raw_adc(I_LOOP_WHEEL_LF),
                           (unsigned int)i_loop_ctrl_get_raw_adc(I_LOOP_WHEEL_RF));
    ips200pro_label_printf(alarm_display_label_id[ALARM_DISPLAY_ADC_REAR_ROW],
                           "ADC LB:%u RB:%u",
                           (unsigned int)i_loop_ctrl_get_raw_adc(I_LOOP_WHEEL_LB),
                           (unsigned int)i_loop_ctrl_get_raw_adc(I_LOOP_WHEEL_RB));
#endif
}
#endif

static uint8_t alarm_display_service(void)
{
    buzzer_alarm_display_snapshot_t snapshot;
    uint8_t has_entries = buzzer_alarm_display_has_entries();

    if (!alarm_display_page_ready) {
        return 0u;
    }

    if (has_entries) {
        if (!alarm_display_page_latched) {
#if !IPS200PRO_ALARM_ONLY_ENABLED
            if (current_page >= 0 && current_page < NORMAL_PAGE_COUNT) {
                alarm_display_return_page = current_page;
            }
#endif
            alarm_display_page_latched = 1u;
#if !IPS200PRO_ALARM_ONLY_ENABLED
            alarm_display_set_visible(1u);
#endif
#if !IPS200PRO_ALARM_ONLY_ENABLED
        } else if (current_page != ALARM_DISPLAY_PAGE_INDEX &&
                   current_page >= 0 && current_page < NORMAL_PAGE_COUNT) {
            /* menu 等旧调用方仍可直接写 current_page；只记为清除后的返回页。 */
            alarm_display_return_page = current_page;
#endif
        }

        current_page = ALARM_DISPLAY_PAGE_INDEX;
        buzzer_alarm_display_snapshot_read(&snapshot);
        alarm_display_render(&snapshot);
        return 1u;
    }

    if (alarm_display_page_latched) {
        alarm_display_page_latched = 0u;
#if IPS200PRO_ALARM_ONLY_ENABLED
        buzzer_alarm_display_snapshot_read(&snapshot);
        alarm_display_render(&snapshot);
        current_page = ALARM_DISPLAY_PAGE_INDEX;
#else
        alarm_display_set_visible(0u);
        current_page = alarm_display_return_page;
        alarm_display_rendered_generation = 0xFFFFFFFFu;
#endif
    }
    return 0u;
}
#endif

void init_page0_system_info(void)
{
    page_id[0] = ips200pro_page_create("系统信息");

    system_label_id[0] = ips200pro_label_create(0, 0, 220, 20);
    ips200pro_label_printf(system_label_id[0], "Angle: %.2f deg", current_angle);

    system_label_id[1] = ips200pro_label_create(0, 25, 220, 20);
    ips200pro_label_printf(system_label_id[1], "PosX: %.1f", current_position.x);

    system_label_id[2] = ips200pro_label_create(0, 50, 220, 20);
    ips200pro_label_printf(system_label_id[2], "PosY: %.1f", current_position.y);

    system_label_id[3] = ips200pro_label_create(0, 75, 220, 20);
    ips200pro_label_printf(system_label_id[3], "Wheel RPM:");

    system_label_id[4] = ips200pro_label_create(0, 100, 220, 20);
    ips200pro_label_printf(system_label_id[4], "LF:%.0f RF:%.0f", mecanum_wheel_speed_rpm[0], mecanum_wheel_speed_rpm[1]);

    system_label_id[5] = ips200pro_label_create(0, 125, 220, 20);
    ips200pro_label_printf(system_label_id[5], "LB:%.0f RB:%.0f", mecanum_wheel_speed_rpm[2], mecanum_wheel_speed_rpm[3]);

    // PAW3395 motion sensor labels
    system_label_id[6] = ips200pro_label_create(0, 150, 220, 20);
    ips200pro_label_printf(system_label_id[6], "PAW dX:%d  dY:%d", 0, 0);
    ips200pro_set_color(system_label_id[6], COLOR_FOREGROUND, RGB565_CYAN);

    system_label_id[7] = ips200pro_label_create(0, 175, 220, 20);
    ips200pro_label_printf(system_label_id[7], "PAW X:%.1fmm Y:%.1fmm", 0.0f, 0.0f);
    ips200pro_set_color(system_label_id[7], COLOR_FOREGROUND, RGB565_CYAN);

    for(uint8 i = 0; i < 8; i++)
    {
        ips200pro_set_color(system_label_id[i], COLOR_FOREGROUND, RGB565_WHITE);
        ips200pro_set_color(system_label_id[i], COLOR_BACKGROUND, COLOR_FOREGROUND);
    }
}

void init_page1_labels(void)
{
    uint16 text_width = pid_tuning_mode_is_enabled() ? PID_TUNING_PARAM_TEXT_WIDTH : 220;

    page_id[PID_TUNING_PAGE_INDEX] = ips200pro_page_create("PID调参");

    pid_tuning_param_label_id[0] = ips200pro_label_create(0, 0, text_width, 24);
    ips200pro_label_printf(pid_tuning_param_label_id[0], "PID Tuning");
    ips200pro_set_color(pid_tuning_param_label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(pid_tuning_param_label_id[0], COLOR_BACKGROUND, RGB565_BLUE);

    pid_tuning_param_label_id[1] = ips200pro_label_create(0, 30, text_width, 20);
    pid_tuning_param_label_id[2] = ips200pro_label_create(0, 54, text_width, 20);
    pid_tuning_param_label_id[3] = ips200pro_label_create(0, 78, text_width, 20);
    pid_tuning_param_label_id[4] = ips200pro_label_create(0, 102, text_width, 20);
    pid_tuning_param_label_id[5] = ips200pro_label_create(0, 126, text_width, 20);
    pid_tuning_param_label_id[6] = ips200pro_label_create(0, 150, text_width, 20);
    pid_tuning_param_label_id[7] = ips200pro_label_create(0, 174, text_width, 20);
    pid_tuning_param_label_id[8] = ips200pro_label_create(0, 198, text_width, 20);

    for (uint8 i = 1; i <= 8; i++) {
        ips200pro_set_color(pid_tuning_param_label_id[i], COLOR_FOREGROUND, (i == 8) ? RGB565_CYAN : RGB565_WHITE);
        ips200pro_set_color(pid_tuning_param_label_id[i], COLOR_BACKGROUND, COLOR_FOREGROUND);
        ips200pro_set_font(pid_tuning_param_label_id[i], FONT_SIZE_16);
    }
}

static void init_page2_pid_labels(void)
{
    page_id[PID_TUNING_PAGE2_INDEX] = ips200pro_page_create("PID波形");

    pid_tuning_page2_label_id[0] = ips200pro_label_create(0, 0, PID_TUNING_PARAM_TEXT_WIDTH, 24);
    ips200pro_label_printf(pid_tuning_page2_label_id[0], "Feedback Wave");
    ips200pro_set_color(pid_tuning_page2_label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(pid_tuning_page2_label_id[0], COLOR_BACKGROUND, RGB565_BLUE);

    pid_tuning_page2_image_id = ips200pro_image_create(PID_TUNING_IMAGE_X,
                                                       PID_TUNING_IMAGE_Y,
                                                       PID_TUNING_IMAGE_WIDTH,
                                                       PID_TUNING_IMAGE_HEIGHT);
    if (pid_tuning_page2_image_id != 0) {
        ips200pro_set_color(pid_tuning_page2_image_id, COLOR_BORDER, RGB565_WHITE);
    }

    pid_tuning_page2_reset_state();
}

void init_page2_tables(void)
{
    page_id[2] = ips200pro_page_create("表格");
    
    table_id[0] = ips200pro_table_create(10, 0, 4, 4);
    
    ips200pro_table_cell_printf(table_id[0], 1, 1, "项目");
    ips200pro_table_cell_printf(table_id[0], 1, 2, "当前");
    ips200pro_table_cell_printf(table_id[0], 1, 3, "目标");
    ips200pro_table_cell_printf(table_id[0], 1, 4, "误差");
    
    ips200pro_table_cell_printf(table_id[0], 2, 1, "角度");
    ips200pro_table_cell_printf(table_id[0], 3, 1, "X位置");
    ips200pro_table_cell_printf(table_id[0], 4, 1, "Y位置");
    
    ips200pro_set_color(table_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(table_id[0], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(0x43, 0x4A, 0x61));
}

void init_page3_meters(void)
{
    page_id[3] = ips200pro_page_create("仪表");
    
    meter_id[0] = ips200pro_meter_create(20, 0, 100, METER_ANGLE);
    ips200pro_set_color(meter_id[0], COLOR_FOREGROUND, RGB565_BLACK);
    ips200pro_set_color(meter_id[0], COLOR_BACKGROUND, RGB565_WHITE);
    ips200pro_set_color(meter_id[0], COLOR_MRTER_INDICATOR, RGB565_RED);
    ips200pro_meter_set_value(meter_id[0], 0);
    
    meter_id[1] = ips200pro_meter_create(20, 110, 100, METER_SPEED);
    ips200pro_set_color(meter_id[1], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(meter_id[1], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(0x43, 0x4A, 0x61));
    ips200pro_set_color(meter_id[1], COLOR_MRTER_INDICATOR, RGB565_GREEN);
    ips200pro_meter_set_value(meter_id[1], 50);
}

void init_page4_clock_progress(void)
{
    page_id[4] = ips200pro_page_create("时钟+进度");
    
    ips200pro_set_time(12, 30, 0);
    
    clock_id = ips200pro_clock_create(20, 0, 100, CLOCK_ANALOG);
    ips200pro_set_color(clock_id, COLOR_FOREGROUND, RGB565_BLACK);
    ips200pro_set_color(clock_id, COLOR_BACKGROUND, RGB565_WHITE);
    ips200pro_set_color(clock_id, COLOR_CLOCK_HOUR, RGB565_BLUE);
    ips200pro_set_color(clock_id, COLOR_CLOCK_MINUTE, RGB565_GREEN);
    ips200pro_set_color(clock_id, COLOR_CLOCK_SECOND, RGB565_RED);
    
    progress_bar_id[0] = ips200pro_progress_bar_create(10, 115, 220, 20);
    ips200pro_set_color(progress_bar_id[0], COLOR_FOREGROUND, IPS200PRO_RGB888_TO_RGB565(100, 200, 100));
    ips200pro_set_color(progress_bar_id[0], COLOR_BACKGROUND, RGB565_WHITE);
    
    progress_bar_id[1] = ips200pro_progress_bar_create(10, 145, 220, 20);
    ips200pro_set_color(progress_bar_id[1], COLOR_FOREGROUND, IPS200PRO_RGB888_TO_RGB565(255, 150, 50));
    ips200pro_set_color(progress_bar_id[1], COLOR_BACKGROUND, RGB565_WHITE);
}

void init_page5_calendar_container(void)
{
    page_id[5] = ips200pro_page_create("日历+容器");
    
    calendar_id = ips200pro_calendar_create(20, 0, 200, 120);
    ips200pro_set_color(calendar_id, COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(calendar_id, COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(0x43, 0x4A, 0x61));
    
    ips200pro_calendar_display(2025, 3, IPS200PRO_CALENDAR_CHINESE);
    
    container_id[0] = ips200pro_container_create(10, 130, 100, 40);
    ips200pro_container_radius(container_id[0], 2, 10);
    ips200pro_set_color(container_id[0], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(100, 150, 200));
    ips200pro_set_color(container_id[0], COLOR_BORDER, RGB565_WHITE);
    
    container_id[1] = ips200pro_container_create(120, 130, 100, 40);
    ips200pro_container_radius(container_id[1], 2, 0);
    ips200pro_set_color(container_id[1], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(200, 100, 150));
    ips200pro_set_color(container_id[1], COLOR_BORDER, RGB565_WHITE);
}

void init_page6_waveform(void)
{
    page_id[6] = ips200pro_page_create("波形图");
    
    waveform_id = ips200pro_waveform_create(20, 0, 200, 200);
    ips200pro_set_color(waveform_id, COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(230, 230, 230));
    
    label_id[0] = ips200pro_label_create(0, 210, 220, 20);
    ips200pro_label_printf(label_id[0], "Speed Waveform");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_BLACK);
}

void init_page7_image(void)
{
    page_id[7] = ips200pro_page_create("图像控件");
    
    image_id = ips200pro_image_create(80, 10, 80, 60);
    ips200pro_set_color(image_id, COLOR_BORDER, RGB565_WHITE);
    
    label_id[0] = ips200pro_label_create(0, 80, 220, 20);
    ips200pro_label_printf(label_id[0], "Camera Image Area");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
}

void init_page8_drawing(void)
{
    page_id[8] = ips200pro_page_create("图像绘制");
    
    image_id = ips200pro_image_create(40, 0, 160, 120);
    ips200pro_set_color(image_id, COLOR_BORDER, RGB565_WHITE);
    
    label_id[0] = ips200pro_label_create(0, 130, 220, 20);
    ips200pro_label_printf(label_id[0], "Drawing Demo");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
}

void init_page9_info(void)
{
    page_id[9] = ips200pro_page_create("显示信息");
    
    label_id[0] = ips200pro_label_create(0, 0, 220, 30);
    ips200pro_label_printf(label_id[0], "Robot Status Display");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_CYAN);
    
    label_id[1] = ips200pro_label_create(0, 40, 220, 60);
    ips200pro_label_printf(label_id[1], "IPS200Pro\nRT-Thread Demo\nRT1064 Platform");
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_YELLOW);
}

void init_page10_system(void)
{
    page_id[10] = ips200pro_page_create("系统配置");
    
    label_id[0] = ips200pro_label_create(0, 0, 220, 20);
    ips200pro_label_printf(label_id[0], "IPS200PRO_CRC: %d", IPS200PRO_CRC_ENABLE);
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[1] = ips200pro_label_create(0, 25, 220, 20);
    ips200pro_label_printf(label_id[1], "SPI Speed: %d MHz", IPS200PRO_SPI_SPEED / 1000000);
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[2] = ips200pro_label_create(0, 50, 220, 20);
    ips200pro_label_printf(label_id[2], "WAIT_TIME: %d ms", IPS200PRO_WAIT_TIME);
    ips200pro_set_color(label_id[2], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[3] = ips200pro_label_create(0, 75, 220, 20);
    ips200pro_label_printf(label_id[3], "SPI Index: SPI_%d", IPS200PRO_SPI_INDEX + 1);
    ips200pro_set_color(label_id[3], COLOR_FOREGROUND, RGB565_WHITE);
}

void init_page11_settings(void)
{
    page_id[11] = ips200pro_page_create("配置参数");
    
    label_id[0] = ips200pro_label_create(0, 0, 220, 40);
    ips200pro_label_printf(label_id[0], "System Settings\nBacklight: 255");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[1] = ips200pro_label_create(0, 50, 220, 60);
    ips200pro_label_printf(label_id[1], "Config:\n- SPI: 10MHz\n- CRC: Off\n- Optimize: On");
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_CYAN);
}

void init_page12_summary(void)
{
    page_id[12] = ips200pro_page_create("综合信息");

    label_id[0] = ips200pro_label_create(0, 0, 220, 220);
    ips200pro_label_printf(label_id[0],
        "Robot Control Demo\n\n"
        "Features:\n"
        "- 13 Pages Demo\n"
        "- LABEL, TABLE, METER\n"
        "- CLOCK, PROGRESS\n"
        "- CALENDAR, WAVEFORM\n"
        "- IMAGE, CONTAINER\n\n"
        "RT-Thread OS\n"
        "RT1064 MCU");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(label_id[0], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(50, 50, 80));
}

// ============================================================================
// Page 13: 编码器监控 (2026-06-27 增, 配合 ENCODER_MODE_QUAD=1 切换硬件验证).
//   显示 4 路主动轮 encoder 2ms 周期采样值 (单位 pulse/2ms, 符号 = 方向),
//   以及每路编码器累计脉冲积分 encoder_data1~4_position (单位 pulse).
//   方向字符: '>' 正 (前/正), '<' 负 (反), '.' 静止 (0)
//   header 实时反映 ENCODER_MODE_QUAD 当前编译值 (QUAD 4x / DIR)
//   只读 4 个 volatile 全局 + 4 个 int32 累计积分, 不改任何控制路径; 50ms 刷新 = 显示线程 tick.
// ============================================================================
static inline char encoder_dir_char_(float v)
{
    return (v > 0) ? '>' : ((v < 0) ? '<' : '.');
}

/* Page13 四轮反馈单位随速度环闭环域切换 (真源 SPEED_LOOP_DOMAIN)。 */
#if SPEED_LOOP_DOMAIN == SPEED_LOOP_DOMAIN_RAD_S
#define PAGE13_SPEED_UNIT "rad/s"
#else
#define PAGE13_SPEED_UNIT "p/2ms"
#endif

void init_page13_encoder_monitor(void)
{
    page_id[13] = ips200pro_page_create("编码器监控");

    // Header: mode + unit (单位随 SPEED_LOOP_DOMAIN, 真源 PAGE13_SPEED_UNIT)
    encoder_label_id[0] = ips200pro_label_create(0, 0, 240, 22);
#if ENCODER_MODE_QUAD
    ips200pro_label_printf(encoder_label_id[0], "Mode: QUAD 4x  unit:%s", PAGE13_SPEED_UNIT);
#else
    ips200pro_label_printf(encoder_label_id[0], "Mode: DIR      unit:%s", PAGE13_SPEED_UNIT);
#endif
    ips200pro_set_color(encoder_label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(encoder_label_id[0], COLOR_BACKGROUND, RGB565_BLUE);

    // Rows 1-4: 4 main wheels LF/RF/LB/RB
    // 宽 240 = 竖屏满宽; LABEL_CLIP 关掉默认 LABEL_AUTO 的水平滚动, 防止超宽文本抖动。
    for (uint8 i = 1; i <= 4; i++) {
        encoder_label_id[i] = ips200pro_label_create(0, i * 26 + 5, 240, 24);
        ips200pro_label_mode(encoder_label_id[i], LABEL_CLIP);
        ips200pro_set_color(encoder_label_id[i], COLOR_FOREGROUND, RGB565_YELLOW);
        ips200pro_set_color(encoder_label_id[i], COLOR_BACKGROUND, COLOR_FOREGROUND);
    }

    // Row 5: legend hint
    encoder_label_id[5] = ips200pro_label_create(0, 5 * 26 + 12, 220, 22);
    ips200pro_label_printf(encoder_label_id[5], "P:累计  >fwd <rev .stop");
    ips200pro_set_color(encoder_label_id[5], COLOR_FOREGROUND, RGB565_GRAY);
    ips200pro_set_color(encoder_label_id[5], COLOR_BACKGROUND, COLOR_FOREGROUND);

    // 里程计速度 + 二维位置 (2026-08-11 增, 配合 QUAD_4096 换件后实时验证):
    //   速度 = observer_pose 解算车身速度 (cm/s, 四主动轮里程), 即速度环/位置环所见实时速度
    //   位置 = observer_pose 二维坐标 (cm, 与 current_position.x/y 同步)
    encoder_label_id[6] = ips200pro_label_create(0, 166, 220, 22);
    ips200pro_label_printf(encoder_label_id[6], "里程计速度 (cm/s)");
    ips200pro_set_color(encoder_label_id[6], COLOR_FOREGROUND, RGB565_MAGENTA);
    ips200pro_set_color(encoder_label_id[6], COLOR_BACKGROUND, COLOR_FOREGROUND);

    encoder_label_id[7] = ips200pro_label_create(0, 186, 220, 22);
    encoder_label_id[8] = ips200pro_label_create(0, 206, 220, 22);
    ips200pro_set_color(encoder_label_id[7], COLOR_FOREGROUND, RGB565_CYAN);
    ips200pro_set_color(encoder_label_id[7], COLOR_BACKGROUND, COLOR_FOREGROUND);
    ips200pro_set_color(encoder_label_id[8], COLOR_FOREGROUND, RGB565_CYAN);
    ips200pro_set_color(encoder_label_id[8], COLOR_BACKGROUND, COLOR_FOREGROUND);

    encoder_label_id[9] = ips200pro_label_create(0, 226, 220, 22);
    ips200pro_label_printf(encoder_label_id[9], "里程计位置 (cm)");
    ips200pro_set_color(encoder_label_id[9], COLOR_FOREGROUND, RGB565_MAGENTA);
    ips200pro_set_color(encoder_label_id[9], COLOR_BACKGROUND, COLOR_FOREGROUND);

    encoder_label_id[10] = ips200pro_label_create(0, 246, 220, 22);
    encoder_label_id[11] = ips200pro_label_create(0, 266, 220, 22);
    ips200pro_set_color(encoder_label_id[10], COLOR_FOREGROUND, RGB565_GREEN);
    ips200pro_set_color(encoder_label_id[10], COLOR_BACKGROUND, COLOR_FOREGROUND);
    ips200pro_set_color(encoder_label_id[11], COLOR_FOREGROUND, RGB565_GREEN);
    ips200pro_set_color(encoder_label_id[11], COLOR_BACKGROUND, COLOR_FOREGROUND);
}

void update_page13_encoder_monitor(void)
{
    // 一次快照 (volatile read, 显示用 — race tear-off 最坏一帧错位, 50ms 后自愈)
    // P 列为每路编码器累计脉冲积分 (int32, 2ms 循环累加, 二次发车时清零).
    float lf = encoder_Left_F_speed;
    float rf = encoder_Right_F_speed;
    float lb = encoder_Left_B_speed;
    float rb = encoder_Right_B_speed;

    ips200pro_label_printf(encoder_label_id[1], "LF %c%+5.1f %s P%+9d", encoder_dir_char_(lf), lf, PAGE13_SPEED_UNIT, (int)encoder_data1_position);
    ips200pro_label_printf(encoder_label_id[2], "RF %c%+5.1f %s P%+9d", encoder_dir_char_(rf), rf, PAGE13_SPEED_UNIT, (int)encoder_data2_position);
    ips200pro_label_printf(encoder_label_id[3], "LB %c%+5.1f %s P%+9d", encoder_dir_char_(lb), lb, PAGE13_SPEED_UNIT, (int)encoder_data3_position);
    ips200pro_label_printf(encoder_label_id[4], "RB %c%+5.1f %s P%+9d", encoder_dir_char_(rb), rb, PAGE13_SPEED_UNIT, (int)encoder_data4_position);

    // 里程计解算的实时速度 (cm/s) + 二维位置 (cm) (2026-08-11 增)
    ips200pro_label_printf(encoder_label_id[7],  "Vx %+7.2f", observer_pose.vx_body_cmps);
    ips200pro_label_printf(encoder_label_id[8],  "Vy %+7.2f", observer_pose.vy_body_cmps);
    ips200pro_label_printf(encoder_label_id[10], "X  %+8.1f", observer_pose.x_cm);
    ips200pro_label_printf(encoder_label_id[11], "Y  %+8.1f", observer_pose.y_cm);
}

#if OPENART_FINDMAP_FPS_ENABLED
// ============================================================================
// Page 14: 地图端找图帧率监控 (2026-08-18 增, OPENART_FINDMAP_FPS_ENABLED).
//   数据源: UART8 "MFPS:<fps>" (OpenART 找图阶段完整识别管线的吞吐帧率,
//   角点来源不限与正式使用一致, serial_uart.c::openmv_findmap_fps_get)。
//   物理页已满 (MAX_ID_PAGE=10), 本页与编码器监控页共用宿主物理页,
//   页切换时靠 set_hidden 互斥显隐; page_create 预期失败返回 0 (与 page9-13
//   相同), 实际切页走宿主页 ID。
// ============================================================================
void init_page14_fps_monitor(void)
{
    uint8 i;

    // 物理页创建预期失败 (页满), 仅为与 init_pageN 结构一致而记录返回值。
    page_id[FPS_MONITOR_PAGE_INDEX] = ips200pro_page_create("找图帧率");

    fps_monitor_label_id[0] = ips200pro_label_create(0, 0, 240, 22);
    ips200pro_label_printf(fps_monitor_label_id[0], "MAP Find FPS");
    ips200pro_set_color(fps_monitor_label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(fps_monitor_label_id[0], COLOR_BACKGROUND, RGB565_BLUE);

    fps_monitor_label_id[1] = ips200pro_label_create(0, 40, 240, 28);
    ips200pro_label_printf(fps_monitor_label_id[1], "MFPS: --.-");
    ips200pro_set_color(fps_monitor_label_id[1], COLOR_FOREGROUND, RGB565_YELLOW);
    ips200pro_set_color(fps_monitor_label_id[1], COLOR_BACKGROUND, COLOR_FOREGROUND);

    fps_monitor_label_id[2] = ips200pro_label_create(0, 78, 240, 22);
    ips200pro_label_printf(fps_monitor_label_id[2], "age: --- ms");
    ips200pro_set_color(fps_monitor_label_id[2], COLOR_FOREGROUND, RGB565_GRAY);
    ips200pro_set_color(fps_monitor_label_id[2], COLOR_BACKGROUND, COLOR_FOREGROUND);

    fps_monitor_label_id[3] = ips200pro_label_create(0, 106, 240, 22);
    ips200pro_label_printf(fps_monitor_label_id[3], "rpt: 0");
    ips200pro_set_color(fps_monitor_label_id[3], COLOR_FOREGROUND, RGB565_CYAN);
    ips200pro_set_color(fps_monitor_label_id[3], COLOR_BACKGROUND, COLOR_FOREGROUND);

    fps_monitor_label_id[4] = ips200pro_label_create(0, 140, 240, 44);
    ips200pro_label_printf(fps_monitor_label_id[4],
                           "no data = OpenART\nENABLE_FINDMAP_FPS off");
    ips200pro_set_color(fps_monitor_label_id[4], COLOR_FOREGROUND, RGB565_GRAY);
    ips200pro_set_color(fps_monitor_label_id[4], COLOR_BACKGROUND, COLOR_FOREGROUND);

    // 初始隐藏: 开机默认页是编码器监控页 (13), 帧率页 label 让位。
    for (i = 0; i < FPS_MONITOR_LABEL_COUNT; i++) {
        ips200pro_set_hidden(fps_monitor_label_id[i], 1u);
    }
}

void update_page14_fps_monitor(void)
{
    float fps = 0.0f;
    uint32_t age_ms = 0u;
    uint32_t report_count = 0u;

    if (openmv_findmap_fps_get(&fps, &age_ms, &report_count)) {
        ips200pro_label_printf(fps_monitor_label_id[1], "MFPS: %5.1f", fps);
        ips200pro_label_printf(fps_monitor_label_id[2], "age: %lu ms",
                               (unsigned long)age_ms);
        ips200pro_label_printf(fps_monitor_label_id[3], "rpt: %lu",
                               (unsigned long)report_count);
    } else {
        ips200pro_label_printf(fps_monitor_label_id[1], "MFPS: --.-");
        ips200pro_label_printf(fps_monitor_label_id[2], "no data yet");
        ips200pro_label_printf(fps_monitor_label_id[3], "rpt: 0");
    }
}

/* 帧率页与编码器页共用宿主物理页: 互斥显隐 + 宿主页切换/标题。
 * 进入帧率页: 隐藏编码器 12 个 label, 显示帧率 label, 并把屏幕切到宿主物理页
 *   (page_id[FPS_MONITOR_PAGE_INDEX]=0 无法直接切换)。
 * 离开帧率页: 恢复编码器 label 显示, 隐藏帧率 label, 恢复宿主页原始标题。 */
static void fps_monitor_page_visibility(int from_page, int to_page)
{
    uint8_t fps_active = (to_page == FPS_MONITOR_PAGE_INDEX) ? 1u : 0u;
    uint8 i;

    for (i = 0; i < 12u; i++) {
        ips200pro_set_hidden(encoder_label_id[i], fps_active);
    }
    for (i = 0; i < FPS_MONITOR_LABEL_COUNT; i++) {
        ips200pro_set_hidden(fps_monitor_label_id[i], (uint8_t)!fps_active);
    }
    if (fps_active) {
        ips200pro_page_switch(page_id[FPS_MONITOR_HOST_PAGE_INDEX], PAGE_ANIM_OFF);
        ips200pro_page_set_title_name(page_id[FPS_MONITOR_HOST_PAGE_INDEX], "找图帧率");
    } else if (from_page == FPS_MONITOR_PAGE_INDEX) {
        ips200pro_page_set_title_name(page_id[FPS_MONITOR_HOST_PAGE_INDEX], "图像绘制");
    }
}
#endif

void ips200pro_demo_init(void)
{
#if BUZZER_IPS200PRO_DETAIL_ENABLED && IPS200PRO_ALARM_ONLY_ENABLED
    page_id[ALARM_DISPLAY_PAGE_INDEX] =
        ips200pro_init("报警详情", IPS200PRO_TITLE_BOTTOM, 25);
    ips200pro_set_default_font(FONT_SIZE_16);
    ips200pro_set_direction(IPS200PRO_PORTRAIT);
    ips200pro_set_format(IPS200PRO_FORMAT_UTF8);
    ips200pro_set_optimize(1);
    init_alarm_display_page();
    ips200pro_set_backlight(255);
    current_page = ALARM_DISPLAY_PAGE_INDEX;
    if (alarm_display_page_ready) {
        ips200pro_page_switch(page_id[current_page], PAGE_ANIM_OFF);
    }
#else
    ips200pro_init("IPS200Pro", IPS200PRO_TITLE_BOTTOM, pid_tuning_mode_is_enabled() ? 20 : 25);
    ips200pro_set_default_font(FONT_SIZE_16);
    ips200pro_set_direction(pid_tuning_mode_is_enabled() ? IPS200PRO_CROSSWISE : IPS200PRO_PORTRAIT);
    ips200pro_set_format(IPS200PRO_FORMAT_UTF8);
    ips200pro_set_optimize(pid_tuning_mode_is_enabled() ? 0 : 1);
    
    init_page0_system_info();
    init_page1_labels();
    if (pid_tuning_mode_is_enabled()) {
        init_page2_pid_labels();
    } else {
        init_page2_tables();
        init_page3_meters();
        init_page4_clock_progress();
        init_page5_calendar_container();
        init_page6_waveform();
        init_page7_image();
        init_page8_drawing();
        init_page9_info();
        init_page10_system();
        init_page11_settings();
        init_page12_summary();
        init_page13_encoder_monitor();
#if OPENART_FINDMAP_FPS_ENABLED
        init_page14_fps_monitor();
#endif
    }
#if BUZZER_IPS200PRO_DETAIL_ENABLED
    init_alarm_display_page();
#endif
    ips200pro_set_backlight(255);
    if (pid_tuning_mode_is_enabled()) {
        current_page = PID_TUNING_PAGE_INDEX;
        pid_tuning_drain_key3_sem();
        pid_tuning_page2_reset_state();
    } else {
        // 2026-06-27: 开机默认页强制 = 编码器监控页, 配合 ENCODER_MODE_QUAD=1 硬件
        // 切换刚完成, 此页是 4 路主动轮 encoder 方向+计数的实时验证主屏。
        // 取消原"out-of-range 兜底回 page 0"逻辑, 改为
        // 无条件钉到 encoder 页.
        //   (注: menu.c::menu_init / save_current_page 已废弃无调用方, 那套
        //   flash 持久化 last_page 的恢复路径不跑, 不构成覆盖问题.)
        // 若想恢复"out-of-range 兜底回 page 0"行为, 把此 else 改回
        //   } else if (current_page < 0 || current_page >= TOTAL_PAGES) {
        //       current_page = 0;
        //   }
        current_page = ENCODER_MONITOR_PAGE_INDEX;
    }
    ips200pro_page_switch(page_id[current_page], PAGE_ANIM_OFF);
#endif
}

void update_meter_values(void)
{
    static int16 meter_value[2] = {0, 50};
    static int8 meter_dir[2] = {1, -1};
    
    int16 target_angle = (int16)((AngleSetpoint - current_angle) * 10);
    if(target_angle > 180) target_angle -= 360;
    if(target_angle < -180) target_angle += 360;
    
    meter_value[0] += meter_dir[0] * 3;
    if(meter_value[0] >= 360) meter_dir[0] = -1;
    if(meter_value[0] <= 0) meter_dir[0] = 1;
    
    float total_speed = 0;
    for(uint8 i = 0; i < 4; i++) total_speed += fabs(mecanum_wheel_speed_rpm[i]);
    meter_value[1] += meter_dir[1] * 2;
    if(meter_value[1] >= 100) meter_dir[1] = -1;
    if(meter_value[1] <= 0) meter_dir[1] = 1;
    
    ips200pro_meter_set_value(meter_id[0], target_angle);
    ips200pro_meter_set_value(meter_id[1], (int16)(total_speed / 4));
}

void update_progress_bar(void)
{
    progress_value += progress_dir;
    if(progress_value >= 100) progress_dir = -1;
    else if(progress_value <= 0) progress_dir = 1;
    
    ips200pro_progress_bar_set_value(progress_bar_id[0], 0, progress_value);
    ips200pro_progress_bar_set_value(progress_bar_id[1], progress_value - 20, progress_value + 20);
}

void update_waveform(void)
{
    wave_value += wave_direction * 3;
    if(wave_value > 140) wave_direction = -1;
    else if(wave_value < 10) wave_direction = 1;
    
    uint16 value_temp = (uint16)(wave_value);
    ips200pro_waveform_add_value(waveform_id, 1, &value_temp, 1, RGB565_BLUE);
}

void update_page0_labels(void)
{
    ips200pro_label_printf(system_label_id[0], "Angle: %.2f deg", current_angle);
    ips200pro_label_printf(system_label_id[1], "PosX: %.1f", current_position.x);
	ips200pro_label_printf(system_label_id[2], "PosY: %.1f", current_position.y);
    ips200pro_label_printf(system_label_id[4], "LF:%.1f RF:%.1f", mecanum_wheel_speed_rpm[0], mecanum_wheel_speed_rpm[1]);
    ips200pro_label_printf(system_label_id[5], "LB:%.1f RB:%.1f", mecanum_wheel_speed_rpm[2], mecanum_wheel_speed_rpm[3]);
    ips200pro_label_printf(system_label_id[6], "PAW dX:%d  dY:%d", paw_dx, paw_dy);
    ips200pro_label_printf(system_label_id[7], "PAW X:%.1fmm Y:%.1fmm", paw_x_mm, paw_y_mm);
}

static void pid_tuning_update_param_labels(const PidTuningSnapshot *snapshot)
{
    if (snapshot == RT_NULL) {
        return;
    }

    ips200pro_label_printf(pid_tuning_param_label_id[1], "Mode: %s", pid_tuning_mode_name());
    ips200pro_label_printf(pid_tuning_param_label_id[2], "Wheel: %s", pid_tuning_wheel_name());
    ips200pro_label_printf(pid_tuning_param_label_id[3], "Target: %.1f", snapshot->target);
    ips200pro_label_printf(pid_tuning_param_label_id[4], "Feedback: %.1f", snapshot->feedback);
    ips200pro_label_printf(pid_tuning_param_label_id[5], "Error: %.1f", snapshot->error);
    ips200pro_label_printf(pid_tuning_param_label_id[6], "Output: %.1f", snapshot->controller_output);
    ips200pro_label_printf(pid_tuning_param_label_id[7],
                           "Kp %.3f  Ki %.3f  Kd %.3f",
                           snapshot->kp,
                           snapshot->ki,
                           snapshot->kd);
    ips200pro_label_printf(pid_tuning_param_label_id[8],
                           "Max %.1f  Step %s %.0f",
                           snapshot->max_out,
                           pid_tuning_last_step_name(),
                           snapshot->step_amplitude);
}

static void pid_tuning_update_page2_labels(const PidTuningSnapshot *snapshot)
{
    if (snapshot == RT_NULL || pid_tuning_page2_image_id == 0) {
        return;
    }

    if (!pid_tuning_page2_initialized) {
        pid_tuning_image_seen_reset_token = snapshot->waveform_reset_token;
        pid_tuning_image_display_range = pid_tuning_image_range_abs(snapshot);
        pid_tuning_image_sample_count = 0u;
        pid_tuning_image_refresh_tick = 0u;
        pid_tuning_page2_initialized = 1u;
        pid_tuning_image_dirty = 1u;
        pid_tuning_page2_draw_wave();
        return;
    }

    if (pid_tuning_image_seen_reset_token != snapshot->waveform_reset_token) {
        // Mark the first sample after a new step so the response starting point is visible.
        pid_tuning_image_seen_reset_token = snapshot->waveform_reset_token;
        pid_tuning_image_step_marker_pending = 1u;
    }

    pid_tuning_image_update_display_range(snapshot);
    if (pid_tuning_image_dirty && (pid_tuning_image_refresh_tick == 0u)) {
        pid_tuning_page2_draw_wave();
    }

    if (++pid_tuning_image_refresh_tick < PID_TUNING_IMAGE_REFRESH_TICKS) {
        return;
    }
    pid_tuning_image_refresh_tick = 0u;

    pid_tuning_image_append_feedback(snapshot->feedback);
    if (pid_tuning_image_dirty) {
        pid_tuning_page2_draw_wave();
    }
}

static void pid_tuning_drain_key3_sem(void)
{
    while (rt_sem_trytake(key3_sem) == RT_EOK) {
    }
}

static void update_pid_tuning_pages(void)
{
    PidTuningSnapshot snapshot = {0};

    pid_tuning_get_snapshot(&snapshot);
    if (current_page == PID_TUNING_PAGE2_INDEX) {
        pid_tuning_update_page2_labels(&snapshot);
    } else {
        pid_tuning_update_param_labels(&snapshot);
    }
}

static void pid_tuning_handle_page_switch_key(void)
{
    if (!pid_tuning_mode_is_enabled()) {
        return;
    }

    if (rt_sem_trytake(key3_sem) == RT_EOK) {
        current_page = (current_page == PID_TUNING_PAGE_INDEX) ?
                       PID_TUNING_PAGE2_INDEX : PID_TUNING_PAGE_INDEX;
        pid_tuning_drain_key3_sem();
        buzzer_try_send(1);
    }
}

void update_page2_tables(void)
{
    static uint8 update_count = 0;
    update_count++;
    
    ips200pro_table_cell_printf(table_id[0], 2, 2, "%.1f", current_angle);
    ips200pro_table_cell_printf(table_id[0], 2, 3, "%.1f", AngleSetpoint);
    ips200pro_table_cell_printf(table_id[0], 2, 4, "%.1f", AngleSetpoint - current_angle);
    
    ips200pro_table_cell_printf(table_id[0], 3, 2, "%.1f", current_position.x);
    ips200pro_table_cell_printf(table_id[0], 3, 3, "%.1f", 0.0f);
    ips200pro_table_cell_printf(table_id[0], 3, 4, "%.1f", -current_position.x);
    
    ips200pro_table_cell_printf(table_id[0], 4, 2, "%.1f", current_position.y);
    ips200pro_table_cell_printf(table_id[0], 4, 3, "%.1f", 0.0f);
    ips200pro_table_cell_printf(table_id[0], 4, 4, "%.1f", -current_position.y);
}

void display_thread_entry(void *arg)
{
#if BUZZER_IPS200PRO_DETAIL_ENABLED && IPS200PRO_ALARM_ONLY_ENABLED
    ips200pro_demo_init();
    while (1) {
        alarm_display_status_service();
        alarm_display_service();
        rt_thread_mdelay(50);
    }
#else
    int last_displayed_page = -1;
#if BUZZER_IPS200PRO_DETAIL_ENABLED
    uint8_t alarm_active;
#endif

    ips200pro_demo_init();
    last_displayed_page = current_page;
    while (1) {
#if BUZZER_IPS200PRO_DETAIL_ENABLED
        alarm_active = alarm_display_service();
        if (!alarm_active) {
#endif
        if (pid_tuning_mode_is_enabled()) {
            if (!pid_tuning_is_valid_page(current_page)) {
                current_page = PID_TUNING_PAGE_INDEX;
            }
            pid_tuning_handle_page_switch_key();
        }
#if BUZZER_IPS200PRO_DETAIL_ENABLED
        }
#endif

        if (current_page < 0) {
            current_page = 0;
        } else if (current_page >= TOTAL_PAGES) {
            current_page = TOTAL_PAGES - 1;
        }

        if (last_displayed_page != current_page) {
            if (pid_tuning_mode_is_enabled() && current_page == PID_TUNING_PAGE2_INDEX) {
                pid_tuning_page2_prepare_for_entry();
            }
#if OPENART_FINDMAP_FPS_ENABLED
            fps_monitor_page_visibility(last_displayed_page, current_page);
#endif
            ips200pro_page_switch(page_id[current_page],
#if BUZZER_IPS200PRO_DETAIL_ENABLED
                                  (current_page == ALARM_DISPLAY_PAGE_INDEX) ? PAGE_ANIM_OFF :
#endif
                                  PAGE_ANIM_ON);
            last_displayed_page = current_page;
        }

#if BUZZER_IPS200PRO_DETAIL_ENABLED
        if (!alarm_active) {
#endif
        if (pid_tuning_mode_is_enabled() && pid_tuning_is_valid_page(current_page)) {
            update_pid_tuning_pages();
        } else if (current_page == 0) {
		    update_page0_labels();
        } else if (current_page == 2) {
            update_page2_tables();
        } else if (current_page == 3) {
            update_meter_values();
        } else if (current_page == 4) {
            update_progress_bar();
        } else if (current_page == 6) {
            update_waveform();
        } else if (current_page == 13) {
            update_page13_encoder_monitor();
#if OPENART_FINDMAP_FPS_ENABLED
        } else if (current_page == FPS_MONITOR_PAGE_INDEX) {
            update_page14_fps_monitor();
#endif
        }
#if BUZZER_IPS200PRO_DETAIL_ENABLED
        }
#endif
        rt_thread_mdelay(50);
    }
#endif
}

void display_demo(void) 
{
    rt_thread_t display_thread = RT_NULL;

    if (rt_thread_find("display") != RT_NULL) {
        return;
    }
    display_thread = rt_thread_create("display", display_thread_entry, RT_NULL, 4096, 19, 20);
    if (display_thread != RT_NULL) {
        rt_thread_startup(display_thread);
    } else {
        LOG_I("create display thread failed!\n");
    }
}

void display_page_switch(int page)
{
#if BUZZER_IPS200PRO_DETAIL_ENABLED && IPS200PRO_ALARM_ONLY_ENABLED
    (void)page;
#else
    if(page >= 0 && page < NORMAL_PAGE_COUNT)
    {
#if BUZZER_IPS200PRO_DETAIL_ENABLED
        if (buzzer_alarm_display_has_entries() || alarm_display_page_latched) {
            alarm_display_return_page = page;
            return;
        }
#endif
        current_page = page;
        ips200pro_page_switch(page_id[page], PAGE_ANIM_ON);
    }
#endif
}

MSH_CMD_EXPORT(display_demo, display demo);
#if OPENART_FINDMAP_FPS_ENABLED
MSH_CMD_EXPORT(display_page_switch, display_page_switch [0-14]);
#else
MSH_CMD_EXPORT(display_page_switch, display_page_switch [0-13]);
#endif
/*
====================================================================================================
                          IPS200PRO 显示模板 - 添加新变量的方法
====================================================================================================

【步骤1】在文件顶部声明标签ID数组（根据需要扩展数量）
    uint16 label_id[10];  // 声明足够数量的标签ID

【步骤2】在初始化函数中创建标签
    void my_init(void)
    {
        // 创建页面
        page_id[0] = ips200pro_page_create("页面标题");
        
        // 创建标签 (x坐标, y坐标, 宽度, 高度)
        label_id[0] = ips200pro_label_create(0, 0, 220, 20);
        ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
        
        label_id[1] = ips200pro_label_create(0, 25, 220, 20);
        ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_GREEN);
        
        // ... 继续创建更多标签
    }

【步骤3】创建更新函数，定期刷新显示
    void my_update(void)
    {
        // printf能用的格式这里都能用！
        ips200pro_label_printf(label_id[0], "整数: %d", my_int);           // int
        ips200pro_label_printf(label_id[1], "浮点: %.2f", my_float);       // float
        ips200pro_label_printf(label_id[2], "多值: %.1f, %.1f", x, y);     // 多变量
        ips200pro_label_printf(label_id[3], "百分比: %d%%", percent);      // 显示%
        ips200pro_label_printf(label_id[4], "十六进制: 0x%02X", byte);    // 十六进制
        ips200pro_label_printf(label_id[5], "带符号: %+d", signed_val);    // 显示+号
    }

【步骤4】在显示线程中定期调用更新函数
    void display_thread_entry(void *arg)
    {
        my_init();
        ips200pro_page_switch(page_id[0], PAGE_ANIM_OFF);
        
        while (1) {
            my_update();
            rt_thread_mdelay(50);  // 50ms更新一次 = 20Hz刷新率
        }
    }

====================================================================================================
                                    常用颜色常量
====================================================================================================
    RGB565_RED      RGB565_GREEN    RGB565_BLUE     RGB565_WHITE
    RGB565_BLACK    RGB565_YELLOW   RGB565_CYAN     RGB565_MAGENTA
    
    自定义颜色: IPS200PRO_RGB888_TO_RGB565(r, g, b)
    例: IPS200PRO_RGB888_TO_RGB565(255, 128, 64)

====================================================================================================
                                    printf格式说明
====================================================================================================
    %d   - 整数           %u   - 无符号整数
    %f   - 浮点数         %.2f - 浮点(2位小数)
    %s   - 字符串         %%   - 显示百分号%
    %02X - 十六进制(补0)  %+d  - 带符号显示
    \n   - 换行

====================================================================================================
*/
