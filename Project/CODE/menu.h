// ============================================================================
// DEPRECATED 2026-06-27: 本头文件 (menu.h / menu.c) 已废弃, 仅保留未清理.
//   声明的 menu_init / save_current_page / refresh_runtime_params /
//   get_encoder_count 等函数无调用方; 配套定义在 menu.c 同样未被任何
//   .c 文件 include 后调用 (verify: grep -r 'menu_init' Project/CODE).
//   真删除需同步动 Keil 工程文件 (.uvprojx, CRLF/BOM/XML 顺序敏感), 暂留.
//   后续读源码者: 不要在本文件加新声明; 不要假设这些函数会被使用.
// ============================================================================
#ifndef _menu_h_
#define _menu_h_
#include "common.h"
#define NUM_PARAMS 24
#define CONFIG_MAGIC_OFFSET 0
#define CONFIG_PAGE_INDEX_OFFSET 1
#define CONFIG_PARAMS_OFFSET 2
#define CONFIG_CHECKSUM_OFFSET (2 + NUM_PARAMS * 8)

typedef enum {
    MAIN_MENU,
    PARAM_EDIT,
    CONFIRM_SAVE,
    PAGE_NAVIGATION,
    RUNTIME_PARAMS,
    Y_COORD_HISTORY
} menu_state_t;

#pragma pack(push, 1)

typedef struct {
    char name[16];
    float value;
    float min_val;
    float max_val;
    float step;
	bool is_flag; // Added: Flag to indicate if parameter is a boolean (0/1)
} param_t;

typedef struct {
    uint32_t magic; // 4 bytes
    int page_index; // 4 bytes
    param_t params[NUM_PARAMS];
    uint8_t checksum; // 1 byte
} app_config_t;
#pragma pack(pop)
typedef struct {
    int last_state;
    int last_selected_param;
    int last_page_index;
    int last_param_page;
    float last_values[NUM_PARAMS];
    char last_status[32];
    char last_confirm_name[16];
    float last_confirm_value;
    bool confirm_screen_shown;
    char last_page_info[32];
    int last_nav_page_index;
    bool nav_screen_shown;
    float last_edit_value;
} display_state_t;

typedef enum {
    FEEDBACK_MODE_OFF,
    FEEDBACK_MODE_DETENT,
    FEEDBACK_MODE_DAMPING,
    FEEDBACK_MODE_SPRING
} feedback_mode_t;

typedef struct {
    int32_t count1;
    int32_t count2;
    int32_t count3;
} encoder_data_t;

typedef enum {
    PARAM_TYPE_FLOAT,
    PARAM_TYPE_INT
} param_type_t;

typedef struct {
    const char *name;
    param_type_t type;
    union {
        float *float_value;
        int *int_value;
    } value;
} runtime_param_t;

void menu_thread(void) ;
encoder_data_t get_encoder_count(void);

void init_display_state(void) ;
void menu_init(void);
void config_init(void);
uint8_t calculate_checksum(const app_config_t* cfg);
void save_config(void);

void handle_save_confirmation(int8_t key);
void handle_main_menu(int8_t key) ;
void handle_page_navigation(int8_t key);
void handle_param_edit(int8_t key);

void display_save_confirmation(void);
void display_main_menu(void);
void display_page_navigation(void) ;
void display_param_edit(void) ;

void display_runtime_params(void) ;
void refresh_runtime_params(void) ;
bool param_value_changed(int idx);

void Menu_Parameter_adjust_ratchet_mode(void);

extern int16 parma_edit_flag;
void record_y_coord(float y_coord) ;

#endif
