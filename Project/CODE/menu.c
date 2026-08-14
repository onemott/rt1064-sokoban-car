// ============================================================================
// DEPRECATED 2026-06-27: 本文件 (menu.c / menu.h) 已废弃, 仅保留未清理.
//   - menu_init / save_current_page / refresh_runtime_params 等无任何调用方
//     (验证: grep -r 'menu_init\|save_current_page' Project/CODE → 仅本文件内自指)
//   - 原 flash 持久化 last_page 的恢复路径 (menu.c:845-850) 不跑, 因此
//     display_demo.c::ips200pro_demo_init 的开机默认页钉到
//     ENCODER_MONITOR_PAGE_INDEX 不与本文件交互.
//   - 真删除需同步动 Keil 工程文件 (.uvprojx, CRLF/BOM/XML 元素顺序敏感), 暂留.
//   后续读源码者: 不要在本文件加新依赖; 不要假设这里的函数会被调用.
// ============================================================================
#include "My_all_headfile.h"
#ifndef rt_min
#define rt_min(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef rt_max
#define rt_max(a, b) ((a) > (b) ? (a) : (b))
#endif
#define FLASH_SECTION_INDEX (127)
#define PAGE_SECTION_INDEX (127)
#define FLASH_PAGE_INDEX (FLASH_PAGE_7)
#define PAGE_PAGE_INDEX (FLASH_PAGE_6)
#define BACKGROUND_COLOR 0x0000
#define PARAMS_PER_PAGE 15
#define ENCODER_THRESHOLD 50
#define ENCODER_SCALE 1.0f
#define DEBOUNCE_MS 2
#define page_num 10
#define CHAR_WIDTH 8
#define Y_COORD_HISTORY_SIZE 200
#define Y_COORD_RECORD_LIMIT 30

static int last_saved_page = 0;
static int param_page = 0;
static menu_state_t menu_state = MAIN_MENU;
static int8_t selected_param = -1;
static int8_t last_key = 0;
static bool config_changed = false;
static uint32_t last_key_time = 0;
static int8_t last_key_repeated = 0;
static int repeat_count = 0;
static int32_t last_encoder_count = 0;
static uint32_t last_encoder_time = 0;
static bool is_initialized = false;
int16 encouter_param_ajust_flag = 0; 
static int32_t new_encoder_position = 0;
static float y_coord_history[Y_COORD_HISTORY_SIZE] = {0.0f};
static uint32_t y_coord_index = 0;
static uint32_t y_coord_count = 0;
static bool record_y_coord_enabled = false;
void record_y_coord(float y_coord) {
    if (record_y_coord_enabled && y_coord_count < Y_COORD_RECORD_LIMIT) {
        y_coord_history[y_coord_index] = y_coord;
        y_coord_index = (y_coord_index + 1) % Y_COORD_HISTORY_SIZE;
        y_coord_count = rt_min(y_coord_count + 1, Y_COORD_RECORD_LIMIT);
        if (y_coord_count >= Y_COORD_RECORD_LIMIT) {
            record_y_coord_enabled = false;
            rt_mb_send(buzzer_mailbox, 3);
            RTK LOG_I("y_coord recording stopped, count: %d\n", y_coord_count);
        }
    }
}
void handle_y_coord_history(int8_t key) {
    int max_y_coord_page = (y_coord_count + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE - 1;
    switch (key) {
        case Left_:
            param_page = (param_page - 1) < 0 ? max_y_coord_page : param_page - 1;
            rt_mb_send(buzzer_mailbox, 1);
            break;
        case Right_:
            param_page = (param_page + 1) % (max_y_coord_page + 1);
            rt_mb_send(buzzer_mailbox, 1);
            break;
        case Down_:
            menu_state = PAGE_NAVIGATION;
            param_page = 0;
            rt_mb_send(buzzer_mailbox, 1);
            break;
    }
    rt_thread_mdelay(150);
}
void page_display_y_coord_history(void) {
    ips200_clear();
    ips200_show_string(0, 0, "===== Y Coord History =====");
    int start_index = param_page * PARAMS_PER_PAGE;
    int end_index = rt_min(start_index + PARAMS_PER_PAGE, y_coord_count);
    for (int i = start_index; i < end_index; i++) {
        int buffer_index = (y_coord_index - y_coord_count + i + Y_COORD_HISTORY_SIZE) % Y_COORD_HISTORY_SIZE;
        char line[32];
        rt_snprintf(line, sizeof(line), "Y[%d]:", i);
        ips200_fill_rect(0, (i - start_index + 1) * 16, 240, 16, BACKGROUND_COLOR);
        ips200_show_string(0, (i - start_index + 1) * 16, line);
        int name_len = strlen(line);
        int x_offset = name_len * CHAR_WIDTH;
        if (x_offset + 56 > 240) x_offset = 240 - 56;
        ips200_show_float(x_offset, (i - start_index + 1) * 16, y_coord_history[buffer_index], 3, 2);
    }
    char status_line[32];
    rt_snprintf(status_line, sizeof(status_line), "Page:%d/%d Total:%d", 
                param_page + 1, (y_coord_count + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE, y_coord_count);
    ips200_fill_rect(0, (PARAMS_PER_PAGE + 1) * 16, 240, 16, BACKGROUND_COLOR);
    ips200_show_string(0, (PARAMS_PER_PAGE + 1) * 16, status_line);
}
static app_config_t config = {
    .magic = 0x55AADEAD,
    .page_index = 1,
    .params = {
        {"Car_go", 0.0f, 0.0f, 1.0f, 1.0f, true},
        {"set_speed", -130.0f, -300.0f, 300.0f, 1.0f, false},
        {"lf_spd_kp", 14.87f, -50.0f, 50.0f, 0.1f, false},
        {"lf_spd_ki", 3.990f, -10.0f, 10.0f, 0.1f, false},
        {"lf_spd_kd", 0.0f, -10.0f, 10.0f, 0.1f, false},
        {"lf_spd_max", 10000.0f, 0.0f, 10000.0f, 200.0f, false},
        {"rf_spd_kp", 14.87f, -50.0f, 50.0f, 0.1f, false},
        {"rf_spd_ki", 3.990f, -10.0f, 10.0f, 0.1f, false},
        {"rf_spd_kd", 0.0f, -10.0f, 10.0f, 0.1f, false},
        {"rf_spd_max", 10000.0f, 0.0f, 10000.0f, 200.0f, false},
        {"lb_spd_kp", 14.87f, -50.0f, 50.0f, 0.1f, false},
        {"lb_spd_ki", 3.990f, -10.0f, 10.0f, 0.1f, false},
        {"lb_spd_kd", 0.0f, -10.0f, 10.0f, 0.1f, false},
        {"lb_spd_max", 10000.0f, 0.0f, 10000.0f, 200.0f, false},
        {"rb_spd_kp", 14.87f, -50.0f, 50.0f, 0.1f, false},
        {"rb_spd_ki", 3.990f, -10.0f, 10.0f, 0.1f, false},
        {"rb_spd_kd", 0.0f, -10.0f, 10.0f, 0.1f, false},
        {"rb_spd_max", 10000.0f, 0.0f, 10000.0f, 200.0f, false},
        {"SysAnglePID_kp", 1.22f, -5.5f, 5.5f, 0.01f, false},
        {"SysAnglePID_ki", 0.4f, -5.5f, 5.5f, 0.01f, false},
        {"SysAnglePID_kd", 0.01f, -5.0f, 5.0f, 0.01f, false},
        {"SysAPID_MaxI", 5.0f, 0.0f, 80.0f, 1.0f, false},
        {"SysAPID_MaxO", 20.0f, 0.0f, 80.0f, 1.0f, false},
        {"SysAPID_IDeadZ", 1.2f, 0.0f, 10.0f, 0.1f, false}
    },
    .checksum = 0
};
static display_state_t display_state = {
    .last_state = -1,
    .last_selected_param = -1,
    .last_page_index = 0,
    .last_param_page = 0,
    .last_values = {
        -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f,
        -1.0f, -1.0f
    },
    .last_status = {0},
    .last_confirm_name = {0},
    .last_confirm_value = -1.0f,
    .last_page_info = {0},
    .last_nav_page_index = 0,
    .nav_screen_shown = false,
    .confirm_screen_shown = false,
    .last_edit_value = -1.0f
};
void display_runtime_params(void) {
    static const runtime_param_t runtime_params[NUM_PARAMS] = {
        {"Car_go", PARAM_TYPE_INT, .value.int_value = (int*)&go_flag}
    };
    refresh_runtime_params();
    uint16_t line_height = 16;
    if ((PARAMS_PER_PAGE + 2) * line_height > 320) {
        LOG_I("Error: Display will exceed screen height (%d pixels)\n", (PARAMS_PER_PAGE + 2) * line_height);
        return;
    }
    ips200_show_string(0, 0, "===== Runtime Parameters =====");
    int start_param = param_page * PARAMS_PER_PAGE;
    int end_param = rt_min(start_param + PARAMS_PER_PAGE, NUM_PARAMS);
    for (int i = start_param; i < end_param; i++) {
        char line[32];
        if (runtime_params[i].name == NULL ||
            runtime_params[i].name[0] == '\0' ||
            strlen(runtime_params[i].name) >= 16) {
            rt_snprintf(line, sizeof(line), "Param_%d:", i);
        } else {
            rt_snprintf(line, sizeof(line), "%s:", runtime_params[i].name);
        }
        ips200_show_string(0, (i - start_param + 1) * line_height, line);
        int name_len = strlen(line);
        int x_offset = name_len * CHAR_WIDTH;
        if (x_offset + 56 > 240) x_offset = 240 - 56;
        if (runtime_params[i].type == PARAM_TYPE_INT) {
            if (runtime_params[i].value.int_value != NULL) {
                ips200_show_int(x_offset, (i - start_param + 1) * line_height, *runtime_params[i].value.int_value, 5);
            } else {
                ips200_show_string(x_offset, (i - start_param + 1) * line_height, "N/A");
            }
        } else {
            if (runtime_params[i].value.float_value != NULL) {
                ips200_show_float(x_offset, (i - start_param + 1) * line_height, *runtime_params[i].value.float_value, 5, 4);
            } else {
                ips200_show_float(x_offset, (i - start_param + 1) * line_height, config.params[i].value, 5, 4);
            }
        }
    }
    char status_line[32];
    rt_snprintf(status_line, sizeof(status_line), "Page:%d/%d",
                param_page + 1, (NUM_PARAMS + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE);
    ips200_show_string(0, (PARAMS_PER_PAGE + 1) * line_height, status_line);
}
void refresh_runtime_params(void) {
    for (int i = 0; i < NUM_PARAMS; i++) {
        if (strcmp(config.params[i].name, "Car_go") == 0) {
            go_flag = (int8_t)config.params[i].value;
        } else if (strcmp(config.params[i].name, "lf_spd_kp") == 0) {
            /* [speed-pid-seg] 菜单链路无段选择: 广播到全部距离段 (FWD 行 legacy 路径) */
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_LF, SPEED_PID_FIELD_KP, config.params[i].value);
        } else if (strcmp(config.params[i].name, "lf_spd_ki") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_LF, SPEED_PID_FIELD_KI, config.params[i].value);
        } else if (strcmp(config.params[i].name, "lf_spd_kd") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_LF, SPEED_PID_FIELD_KD, config.params[i].value);
        } else if (strcmp(config.params[i].name, "lf_spd_max") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_LF, SPEED_PID_FIELD_MAX_OUT, config.params[i].value);
        } else if (strcmp(config.params[i].name, "rf_spd_kp") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_RF, SPEED_PID_FIELD_KP, config.params[i].value);
        } else if (strcmp(config.params[i].name, "rf_spd_ki") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_RF, SPEED_PID_FIELD_KI, config.params[i].value);
        } else if (strcmp(config.params[i].name, "rf_spd_kd") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_RF, SPEED_PID_FIELD_KD, config.params[i].value);
        } else if (strcmp(config.params[i].name, "rf_spd_max") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_RF, SPEED_PID_FIELD_MAX_OUT, config.params[i].value);
        } else if (strcmp(config.params[i].name, "lb_spd_kp") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_LB, SPEED_PID_FIELD_KP, config.params[i].value);
        } else if (strcmp(config.params[i].name, "lb_spd_ki") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_LB, SPEED_PID_FIELD_KI, config.params[i].value);
        } else if (strcmp(config.params[i].name, "lb_spd_kd") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_LB, SPEED_PID_FIELD_KD, config.params[i].value);
        } else if (strcmp(config.params[i].name, "lb_spd_max") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_LB, SPEED_PID_FIELD_MAX_OUT, config.params[i].value);
        } else if (strcmp(config.params[i].name, "rb_spd_kp") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_RB, SPEED_PID_FIELD_KP, config.params[i].value);
        } else if (strcmp(config.params[i].name, "rb_spd_ki") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_RB, SPEED_PID_FIELD_KI, config.params[i].value);
        } else if (strcmp(config.params[i].name, "rb_spd_kd") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_RB, SPEED_PID_FIELD_KD, config.params[i].value);
        } else if (strcmp(config.params[i].name, "rb_spd_max") == 0) {
            speed_pid_params_broadcast(SPEED_PID_DIR_FORWARD, PID_TUNING_WHEEL_RB, SPEED_PID_FIELD_MAX_OUT, config.params[i].value);
        } else if (strcmp(config.params[i].name, "SysAnglePID_kp") == 0) {
            SysAngleHoldPID_kp = config.params[i].value;
            SysAngleTurnPID_kp = config.params[i].value;
        } else if (strcmp(config.params[i].name, "SysAnglePID_ki") == 0) {
            SysAngleHoldPID_ki = config.params[i].value;
            SysAngleTurnPID_ki = config.params[i].value;
        } else if (strcmp(config.params[i].name, "SysAnglePID_kd") == 0) {
            SysAngleHoldPID_kd = config.params[i].value;
            SysAngleTurnPID_kd = config.params[i].value;
        } else if (strcmp(config.params[i].name, "set_speed") == 0) {
            set_speed = (int)config.params[i].value;
        } else if (strcmp(config.params[i].name, "SysAPID_MaxI") == 0) {
            SysAngleHoldPID_MaxI = config.params[i].value;
            SysAngleTurnPID_MaxI = config.params[i].value;
        } else if (strcmp(config.params[i].name, "SysAPID_MaxO") == 0) {
            SysAngleHoldPID_MaxO = config.params[i].value;
            SysAngleTurnPID_MaxO = config.params[i].value;
        } else if (strcmp(config.params[i].name, "SysAPID_IDeadZ") == 0) {
            SysAngleHoldPID_InputDeadZoneThr = config.params[i].value;
            SysAngleTurnPID_InputDeadZoneThr = config.params[i].value;
        }
    }
    /* [speed-pid-seg] 读当前生效距离段 (写入是广播, 各段一致) */
    {
        const int fwd_seg = speed_pid_segment_current();
        speed_P = g_speed_pid_params_dir[SPEED_PID_DIR_FORWARD][fwd_seg][PID_TUNING_WHEEL_LF].kp;
        speed_I = g_speed_pid_params_dir[SPEED_PID_DIR_FORWARD][fwd_seg][PID_TUNING_WHEEL_LF].ki;
        speed_D = g_speed_pid_params_dir[SPEED_PID_DIR_FORWARD][fwd_seg][PID_TUNING_WHEEL_LF].kd;
        speed_max_out = g_speed_pid_params_dir[SPEED_PID_DIR_FORWARD][fwd_seg][PID_TUNING_WHEEL_LF].max_out;
    }
    is_initialized = true;
    Pid_param_set();
}
uint8_t calculate_checksum(const app_config_t* cfg) {
    uint8_t sum = 0;
    const uint8_t* data = (const uint8_t*)cfg;
    size_t len = offsetof(app_config_t, checksum);
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return ~sum;
}
void config_init(void) {
    static const param_t default_params[NUM_PARAMS] = {
        {"Car_go", 0.0f, 0.0f, 1.0f, 1.0f, true},
        {"set_speed", -115.0f, -300.0f, 300.0f, 1.0f, false},
        {"lf_spd_kp", 14.87f, -50.0f, 50.0f, 0.1f, false},
        {"lf_spd_ki", 3.940f, -10.0f, 10.0f, 0.1f, false},
        {"lf_spd_kd", 0.0f, -10.0f, 10.0f, 0.1f, false},
        {"lf_spd_max", 9000.0f, 0.0f, 10000.0f, 200.0f, false},
        {"rf_spd_kp", 14.87f, -50.0f, 50.0f, 0.1f, false},
        {"rf_spd_ki", 3.940f, -10.0f, 10.0f, 0.1f, false},
        {"rf_spd_kd", 0.0f, -10.0f, 10.0f, 0.1f, false},
        {"rf_spd_max", 9000.0f, 0.0f, 10000.0f, 200.0f, false},
        {"lb_spd_kp", 14.87f, -50.0f, 50.0f, 0.1f, false},
        {"lb_spd_ki", 3.940f, -10.0f, 10.0f, 0.1f, false},
        {"lb_spd_kd", 0.0f, -10.0f, 10.0f, 0.1f, false},
        {"lb_spd_max", 9000.0f, 0.0f, 10000.0f, 200.0f, false},
        {"rb_spd_kp", 14.87f, -50.0f, 50.0f, 0.1f, false},
        {"rb_spd_ki", 3.940f, -10.0f, 10.0f, 0.1f, false},
        {"rb_spd_kd", 0.0f, -10.0f, 10.0f, 0.1f, false},
        {"rb_spd_max", 9000.0f, 0.0f, 10000.0f, 200.0f, false},
        {"SysAnglePID_kp", 1.46f, -5.5f, 5.5f, 0.01f, false},
        {"SysAnglePID_ki", 0.4f, -5.5f, 5.5f, 0.01f, false},
        {"SysAnglePID_kd", 0.05f, -5.0f, 5.0f, 5.01f, false},
        {"SysAPID_MaxI", 5.0f, 0.0f, 80.0f, 5.0f, false},
        {"SysAPID_MaxO", 20.0f, 0.0f, 80.0f, 5.0f, false},
        {"SysAPID_IDeadZ", 3.0f, 0.0f, 10.0f, 0.1f, false}
    };

    if (!flash_init()) {
        if (flash_check(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX)) {
            SCB_InvalidateDCache(); // ��ջ���
            flash_read_page_to_buffer(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX);
            app_config_t temp_config;
            temp_config.magic = flash_union_buffer[0].uint32_type;
            temp_config.page_index = flash_union_buffer[1].int32_type;
            for (int i = 0; i < NUM_PARAMS; i++) {
                uint32_t* name_data = (uint32_t*)temp_config.params[i].name;
                for (int j = 0; j < 4; j++) {
                    name_data[j] = flash_union_buffer[2 + i*8 + j].uint32_type;
                }
                temp_config.params[i].value = flash_union_buffer[2 + i*8 + 4].float_type;
                temp_config.params[i].min_val = flash_union_buffer[2 + i*8 + 5].float_type;
                temp_config.params[i].max_val = flash_union_buffer[2 + i*8 + 6].float_type;
                temp_config.params[i].step = flash_union_buffer[2 + i*8 + 7].float_type;
                temp_config.params[i].is_flag = default_params[i].is_flag;
            }
            temp_config.checksum = flash_union_buffer[2 + NUM_PARAMS*8].uint8_type;
            RTK LOG_I("Read magic: 0x%X, checksum: 0x%X\n", temp_config.magic, temp_config.checksum);
            for (int i = 0; i < NUM_PARAMS; i++) {
                int value_scaled = (int)(fabsf(temp_config.params[i].value) * 100.0f + 0.5f);
                RTK LOG_I("Read param %s: %s%d.%02d\n",
                               temp_config.params[i].name,
                               (temp_config.params[i].value < 0.0f) ? "-" : "",
                               value_scaled / 100,
                               value_scaled % 100);
            }
            if (temp_config.magic == config.magic && temp_config.checksum == calculate_checksum(&temp_config)) {
                RTK LOG_I("Loading saved config...\n");
                config = temp_config;
                for (int i = 0; i < NUM_PARAMS; i++) {
                    strcpy(config.params[i].name, default_params[i].name);
                    config.params[i].min_val = default_params[i].min_val;
                    config.params[i].max_val = default_params[i].max_val;
                    config.params[i].step = default_params[i].step;
                    config.params[i].is_flag = default_params[i].is_flag;
                }
                config.checksum = calculate_checksum(&config);
            } else {
                RTK LOG_I("Invalid config, using default config\n");
                config.checksum = calculate_checksum(&config);
            }
        } else {
            RTK LOG_I("Flash page invalid, using default config\n");
            config.checksum = calculate_checksum(&config);
        }
    } else {
        RTK LOG_I("Flash init failed, using default config\n");
        config.checksum = calculate_checksum(&config);
    }
    flash_buffer_clear();
}
//===============================================>>save_config>>=================================
void save_config(void) {
    config.checksum = calculate_checksum(&config);
    if (flash_check(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX)) {
        if (flash_erase_page(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX) != 0) {
            RTK LOG_I("Flash erase failed!\n");
            ips200_fill_rect(0, 112, 240, 16, BACKGROUND_COLOR);
            ips200_show_string(0, 112, "Erase Failed!");
            rt_thread_mdelay(1000);
            return;
        }
    }
    flash_buffer_clear();
    flash_union_buffer[0].uint32_type = config.magic;
    flash_union_buffer[1].int32_type = config.page_index;
    for (int i = 0; i < NUM_PARAMS; i++) {
        uint32_t* name_data = (uint32_t*)config.params[i].name;
        for (int j = 0; j < 4; j++) {
            flash_union_buffer[2 + i*8 + j].uint32_type = name_data[j];
        }
        flash_union_buffer[2 + i*8 + 4].float_type = config.params[i].value;
        flash_union_buffer[2 + i*8 + 5].float_type = config.params[i].min_val;
        flash_union_buffer[2 + i*8 + 6].float_type = config.params[i].max_val;
        flash_union_buffer[2 + i*8 + 7].float_type = config.params[i].step;
    }
    flash_union_buffer[2 + NUM_PARAMS*8].uint8_type = config.checksum;
    if (flash_write_page_from_buffer(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX) == 0) {
        RTK LOG_I("save_config success!\n");
        config_changed = false;
        refresh_runtime_params();
        ips200_fill_rect(0, 112, 240, 16, BACKGROUND_COLOR);
        ips200_show_string(0, 112, "Save Success!");
        rt_thread_mdelay(1000);
    } else {
        RTK LOG_I("save_config fail!\n");
        ips200_fill_rect(0, 112, 240, 16, BACKGROUND_COLOR);
        ips200_show_string(0, 112, "Save Failed!");
        rt_thread_mdelay(1000);
    }
    flash_buffer_clear();
}

//===============================================>>display_page_navigation>>=================================

void display_page_navigation(void) {
    bool state_changed = display_state.last_state != menu_state;
    bool page_changed = display_state.last_nav_page_index != current_page;
    if (state_changed) {
        ips200_clear();
        display_state.last_state = menu_state;
        display_state.nav_screen_shown = true;
        display_state.last_nav_page_index = 0;
    }
    if (menu_state == RUNTIME_PARAMS) {
        display_runtime_params();
        return;
    }
    if (state_changed || page_changed) {
        display_state.last_nav_page_index = current_page;
    }

    switch (current_page) {
        case 1:

            break;
        case 2:
            page_display_track_translate_approach_box();
            break;
        case 3:
            page_display_basic_param();
            break;
        case 4:
            page_display_velocity();
            break;
        case 5:
            page_display_left_island_parameter();
            break;
        case 6:
            page_display_right_island_parameter();
            break;
        case 7:
            page_display_crossroad_parameter();
            break;
        case 8:
            page_display_sensors();
            break;
        case 9:
            page_display_image();
            break;
        case 10:
            if (!record_y_coord_enabled) { 
                page_display_y_coord_history();
            } else {
                ips200_clear();
                ips200_show_string(0, 0, "Recording in progress!");
            }
            break;
    }
}

//===============================================>>handle_page_navigation>>=================================
void handle_page_navigation(int8_t key) {
    int max_param_page = (NUM_PARAMS + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE - 1;
    int max_y_coord_page = (y_coord_count + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE - 1;

    if (menu_state == RUNTIME_PARAMS) {
        switch (key) {
            case Left_:
                param_page = (param_page - 1) < 0 ? max_param_page : param_page - 1;
			    ips200_clear();
//                rt_mb_send(buzzer_mailbox, 1);
                break;
            case Right_:
                param_page = (param_page + 1) % (max_param_page + 1);
				ips200_clear();
//                rt_mb_send(buzzer_mailbox, 1);
                break;
            case Down_:
                menu_state = PAGE_NAVIGATION;
                param_page = 0;
//                rt_mb_send(buzzer_mailbox, 1);
                break;
        }
        rt_thread_mdelay(150);
        return;
    }

    switch (key) {
        case Left_:
            current_page = (current_page - 1);
            if (current_page < 1) current_page = page_num;
            param_page = 0;
            ips200_clear();
//            rt_mb_send(buzzer_mailbox, 1);
            break;
        case Right_:
            current_page = (current_page % page_num) + 1;
            param_page = 0;
            ips200_clear();
//            rt_mb_send(buzzer_mailbox, 1);
            break;
        case Up_:
            menu_state = MAIN_MENU;
//            rt_mb_send(buzzer_mailbox, 1);
            break;
        case Down_:
            if (current_page == 10) {
                menu_state = Y_COORD_HISTORY; 
                param_page = 0;
            } else {
                menu_state = RUNTIME_PARAMS; 
                param_page = 0;
            }
//            rt_mb_send(buzzer_mailbox, 1);
            break;
    }
    rt_thread_mdelay(150);
}



//===============================================>>display_param_edit>>=================================
void display_param_edit(void) {
    bool state_changed = display_state.last_state != menu_state;
    bool value_changed = fabs(display_state.last_values[selected_param] - config.params[selected_param].value) > 0.0001f;

    if(state_changed) {
        ips200_clear();
        char title[32]; 
        rt_snprintf(title, sizeof(title), "Edit:%s", config.params[selected_param].name);
        ips200_show_string(0, 0, title);
        display_state.last_state = menu_state;
    }

    if(state_changed || value_changed) {
        param_t *param = &config.params[selected_param];
        char value_line[32];
        rt_snprintf(value_line, sizeof(value_line), "Current value:");
        ips200_fill_rect(0, 16, 240, 16, BACKGROUND_COLOR);
        ips200_show_string(0, 16, value_line);
        int name_len = strlen(value_line);
        int x_offset = name_len * CHAR_WIDTH;
        if(x_offset + 56 > 240) x_offset = 240 - 56;
        if(param->is_flag) {
            ips200_show_int(x_offset, 16, (int)param->value, 1);
        } else {
            ips200_show_float(x_offset, 16, param->value, 6, 2);
        }
        display_state.last_values[selected_param] = param->value;
        display_state.last_edit_value = param->value;
    }

    if(state_changed) {
        if(config.params[selected_param].is_flag) {
            ips200_show_string(0, 32, "Up/Down:Toggle");
        } else {
            ips200_show_string(0, 32, "Up/Down/Encoder:Adjust");
        }
        ips200_show_string(0, 48, "Left:Cancel Right:Save");
    }

    if(config.params[selected_param].is_flag) {
        ips200_show_int(16*8, 4*16, (int)config.params[selected_param].value, 1);
    } else {
        ips200_show_float(16*8, 4*16, config.params[selected_param].value, 5, 5);
    }
}

//===============================================>>handle_param_edit>>=================================
int16 parma_edit_flag =0;
void handle_param_edit(int8_t key) {
    if(selected_param < 0 || selected_param >= NUM_PARAMS) return;

	parma_edit_flag = 1;
    param_t *param = &config.params[selected_param];
    float step = param->step;

    uint32_t current_time = rt_tick_get();
    if(key == last_key_repeated && (current_time - last_key_time) < 1000) {
        repeat_count++;
        if(repeat_count > 20) step *= rt_min(100.0f, 20.0f); 
        else if(repeat_count > 10) step *= 5.0f;
    } else {
        repeat_count = 0;
        last_key_repeated = key;
    }
    last_key_time = current_time;

    encoder_data_t encoder = get_encoder_count();
    int32_t delta = encoder.count1 - last_encoder_count;

    if(!param->is_flag && menu_state == PARAM_EDIT && abs(delta) >= ENCODER_THRESHOLD && (current_time - last_encoder_time) > DEBOUNCE_MS) {
        float delta_steps = (float)delta / ENCODER_THRESHOLD;
        float value_change = 0.0001 * step * delta_steps;
        param->value += value_change;
        param->value = rt_max(param->min_val, rt_min(param->max_val, param->value));
        if(value_change != 0) {
            config_changed = true;
            display_param_edit();
        }
        last_encoder_count = encoder.count1;
        last_encoder_time = current_time;
    }

    switch(key) {
        case Up_:
            if(param->is_flag) {
                param->value = (param->value == 0.0f) ? 1.0f : 0.0f; // Toggle flag
                config_changed = true;
                display_param_edit();
            } else if(param->value < param->max_val) {
                param->value += step;
                param->value = rt_min(param->max_val, param->value);
                config_changed = true;
                display_param_edit();
            }
            break;
        case Down_:
            if(param->is_flag) {
                param->value = (param->value == 0.0f) ? 1.0f : 0.0f; // Toggle flag
                config_changed = true;
                display_param_edit();
            } else if(param->value > param->min_val) {
                param->value -= step;
                param->value = rt_max(param->min_val, param->value);
                config_changed = true;
                display_param_edit();
            }
            break;
        case Left_:
            menu_state = MAIN_MENU;
            selected_param = -1;
            repeat_count = 0;
            last_encoder_count = encoder.count1;
			parma_edit_flag = 0;
            break;
        case Right_:
            menu_state = CONFIRM_SAVE;
            repeat_count = 0;
			parma_edit_flag = 0;
            last_encoder_count = encoder.count1;
            break;
    }
//    ips200_show_int(0,8*16,Right_S.Actual_Position,8);
//	ips200_show_int(0,9*16,Right_S.Set_Position,8);

	
//    if(key == Up_ || key == Down_) {
//        rt_mb_send(buzzer_mailbox, 1);
//        rt_thread_mdelay(10);
//    }
}

//===============================================>>handle_main_menu>>=================================
//===============================================>>handle_main_menu>>=================================
void handle_main_menu(int8_t key) {
    int max_param_page = (NUM_PARAMS + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE - 1;

    switch (key) {
        case Up_:
            selected_param--;
            if (selected_param < param_page * PARAMS_PER_PAGE) {
                if (param_page > 0) {
                    param_page--;
                    selected_param = (param_page + 1) * PARAMS_PER_PAGE - 1;
                    if (selected_param >= NUM_PARAMS) {
                        selected_param = NUM_PARAMS - 1;
                    }
                } else {
                    param_page = max_param_page;
                    selected_param = NUM_PARAMS - 1;
                }
            }
//            rt_mb_send(buzzer_mailbox, 1);
            break;
        case Down_:
            selected_param++;
            if (selected_param >= (param_page + 1) * PARAMS_PER_PAGE || selected_param >= NUM_PARAMS) {
                if (param_page < max_param_page) {
                    param_page++;
                    selected_param = param_page * PARAMS_PER_PAGE;
                } else {
                    param_page = 0;
                    selected_param = 0;
                }
            }
//            rt_mb_send(buzzer_mailbox, 1);
            break;
        case Middle_:
            if (selected_param >= 0) {
                if (strcmp(config.params[selected_param].name, "Car_go") == 0) {
                    go_flag = (go_flag == 0) ? 1 : 0;
                    rt_mb_send(buzzer_mailbox, 1);
                    if (go_flag == 1) {
                        menu_state = PAGE_NAVIGATION;
                        current_page = 1;//ģ�ͽ������ 1
                        display_page_navigation();
                        serial_uart_init();
                        // pid_timer_thread_example(); // REMOVED call
                        y_coord_count = 0; // ���ü�¼
                        y_coord_index = 0;
                        record_y_coord_enabled = true;
                        RTK LOG_I("y_coord recording started\n");
                    } else {
                        display_main_menu();
                        if (record_y_coord_enabled) {
                            record_y_coord_enabled = false;
                            RTK LOG_I("y_coord recording stopped, count: %d\n", y_coord_count);
                        }
                    }
                } else {
                    menu_state = PARAM_EDIT;
//                    rt_mb_send(buzzer_mailbox, 1);
                }
            }
            break;
        case Left_:
            menu_state = PAGE_NAVIGATION;
//            rt_mb_send(buzzer_mailbox, 1);
            break;
        case Right_:
            param_page = (param_page + 1) % (max_param_page + 1); 
            selected_param = param_page * PARAMS_PER_PAGE; 
            if (selected_param >= NUM_PARAMS) {
                selected_param = NUM_PARAMS - 1; 
            }
			ips200_clear();
//            rt_mb_send(buzzer_mailbox, 1);
            break;
    }
    rt_thread_mdelay(50);
}

//===============================================>>display_main_menu>>=================================
void display_main_menu(void) {
    bool state_changed = display_state.last_state != menu_state;
    bool param_selected_changed = display_state.last_selected_param != selected_param;
    bool page_changed = display_state.last_page_index != config.page_index || display_state.last_param_page != param_page;

    if(state_changed) {
        ips200_clear();
        ips200_show_string(0, 0, "===== Configuration Menu =====");
        display_state.last_state = menu_state;
    }

    int start_param = param_page * PARAMS_PER_PAGE;
    int end_param = rt_min(start_param + PARAMS_PER_PAGE, NUM_PARAMS);
    for(int i = start_param; i < end_param; i++) {
        bool need_update = state_changed || param_selected_changed || param_value_changed(i);
        if(need_update) {
            char line[32];
            ips200_fill_rect(0, (i - start_param + 1)*16, 240, 16, BACKGROUND_COLOR);
            rt_snprintf(line, sizeof(line), "%s%s:", 
                        (i == selected_param) ? "> " : "  ", 
                        config.params[i].name);
            ips200_show_string(0, (i - start_param + 1)*16, line);
            int name_len = strlen(line);
            int x_offset = name_len * CHAR_WIDTH;
            if(x_offset + 56 > 240) x_offset = 240 - 56;
            if(config.params[i].is_flag && strcmp(config.params[i].name, "Car_go") == 0 && go_flag == 1) {
                ips200_show_string(x_offset, (i - start_param + 1)*16, "Lets go");
            } else if(config.params[i].is_flag) {
                ips200_show_int(x_offset, (i - start_param + 1)*16, (int)config.params[i].value, 1);
            } else {
                ips200_show_float(x_offset, (i - start_param + 1)*16, config.params[i].value, 5, 4);
            }
        }
    }

    char status_line[32];
    const char *status = config_changed ? "Modified" : "Saved";
    rt_snprintf(status_line, sizeof(status_line), "P:%d/%d PP:%d/%d S:%s", 
                config.page_index, page_num, param_page + 1, 
                (NUM_PARAMS + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE, status);

    bool status_changed = strcmp(display_state.last_status, status_line) != 0;

    if(state_changed || page_changed || status_changed) {
        strncpy(display_state.last_status, status_line, sizeof(display_state.last_status));
        ips200_fill_rect(0, (PARAMS_PER_PAGE + 1)*16, 240, 32, BACKGROUND_COLOR);
        ips200_show_string(0, (PARAMS_PER_PAGE + 1)*16, status_line);
        if(state_changed) {
            ips200_show_string(0, (PARAMS_PER_PAGE + 2)*16, "Up/Down:Select");
            ips200_show_string(0, (PARAMS_PER_PAGE + 3)*16, "L:Navigation R:Edit");
        }
    }

    display_state.last_selected_param = selected_param;
    display_state.last_page_index = config.page_index;
    display_state.last_param_page = param_page;
}
//=================================================>>display_save_confirmation>>=================================
void display_save_confirmation(void) {
    bool state_changed = display_state.last_state != menu_state;
    bool name_changed = strcmp(display_state.last_confirm_name, config.params[selected_param].name) != 0;
    bool value_changed = fabs(display_state.last_confirm_value - config.params[selected_param].value) > 0.0001f;

    if(state_changed) {
        ips200_clear();
        ips200_show_string(0, 0, "Confirm saving the parameters?");
        display_state.last_state = menu_state;
        display_state.confirm_screen_shown = true;
        strcpy(display_state.last_confirm_name, "");
        display_state.last_confirm_value = -1.0f;
    }

    if(state_changed || name_changed) {
        char param_line[32];
        rt_snprintf(param_line, sizeof(param_line), "Parameter:%s", config.params[selected_param].name);
        ips200_fill_rect(0, 16, 240, 16, BACKGROUND_COLOR);
        ips200_show_string(0, 16, param_line);
        strcpy(display_state.last_confirm_name, config.params[selected_param].name);
    }

    if(state_changed || value_changed) {
        char value_line[32];
        rt_snprintf(value_line, sizeof(value_line), "Value:");
        ips200_fill_rect(0, 32, 240, 16, BACKGROUND_COLOR);
        ips200_show_string(0, 32, value_line);
        int name_len = strlen(value_line);
        int x_offset = name_len * CHAR_WIDTH;
        if(x_offset + 56 > 240) x_offset = 240 - 56;
        if(config.params[selected_param].is_flag) {
            ips200_show_int(x_offset, 32, (int)config.params[selected_param].value, 1); // Display flag in confirmation
        } else {
            ips200_show_float(x_offset, 32, config.params[selected_param].value, 6, 2);
        }
    }
    if(state_changed) {
        ips200_show_string(0, 48, "L:Cancel R:Confirm");
    }
}

//===============================================>>handle_save_confirmation>>=================================
void handle_save_confirmation(int8_t key) {
    switch(key) {
        case Left_:
            menu_state = MAIN_MENU;
            selected_param = -1;
            break;
        case Right_:
            save_config();
            menu_state = MAIN_MENU;
            selected_param = -1;
            break;
    }
//    rt_mb_send(buzzer_mailbox, 1);
    rt_thread_mdelay(150);
}

//=================================================>>save_current_page>>=================================
void save_current_page(void) {
    if(current_page != last_saved_page) {
        if(flash_check(PAGE_SECTION_INDEX, PAGE_PAGE_INDEX)) {
            flash_erase_page(PAGE_SECTION_INDEX, PAGE_PAGE_INDEX);
        }
        flash_buffer_clear();
        flash_union_buffer[0].uint8_type = (uint8_t)current_page;
        if(flash_write_page_from_buffer(PAGE_SECTION_INDEX, PAGE_PAGE_INDEX) == 0) {
            RTK LOG_I("save_current_page success!\n");
            last_saved_page = current_page;
        } else {
            RTK LOG_I("save_current_page fail!\n");
        }
        flash_buffer_clear();
    }
}

//=================================================>>menu_init>>=================================
void menu_init(void) {
    if (!flash_init()) {
        if (flash_check(PAGE_SECTION_INDEX, PAGE_PAGE_INDEX)) {
            SCB_InvalidateDCache();
            flash_read_page_to_buffer(PAGE_SECTION_INDEX, PAGE_PAGE_INDEX);
            current_page = flash_union_buffer[0].uint8_type;
        }
        config_init();
        refresh_runtime_params();
        last_encoder_count = get_encoder_count().count1;
        init_display_state();
        display_main_menu();
    } else {
        ips200_clear();
        ips200_show_string(0, 0, "Flash init failed!");
    }
}
//=================================================>>param_value_changed>>=================================
bool param_value_changed(int idx) {
    float current_value = config.params[idx].value;
    float last_value = display_state.last_values[idx];
    if(fabs(current_value - last_value) > 0.0001f) {
        return true;
    }
    return false;
}

encoder_data_t get_encoder_count(void) {
    encoder_data_t data;
    data.count1 = encoder_get_count(ENCODER_1);
    data.count2 = encoder_get_count(ENCODER_2);
    data.count3 = encoder_get_count(ENCODER_3);
    return data;
}

void init_display_state(void) {
    display_state.last_state = -1;
    display_state.last_selected_param = -1;
    display_state.last_page_index = 0;
    display_state.last_param_page = 0;
    for(int i=0; i<NUM_PARAMS; i++) {
        display_state.last_values[i] = -1.0f;
    }
    display_state.last_status[0] = '\0';
    display_state.last_confirm_name[0] = '\0';
    display_state.last_confirm_value = -1.0f;
    display_state.confirm_screen_shown = false;
    display_state.last_page_info[0] = '\0';
    display_state.last_nav_page_index = 0;
    display_state.nav_screen_shown = false;
    display_state.last_edit_value = -1.0f;
}
