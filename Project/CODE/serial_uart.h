#ifndef _SERIAL_UART_h_
#define _SERIAL_UART_h_
#include "common.h"

// --- 发车区配置 ---
#define START_ZONE_DISTANCE_CM (45.0f) // 发车区移出距离(cm)：第1次45，第2次15（动态逻辑见 serial_uart.c）

typedef enum {
    START_ZONE_HANDOFF_MODE_OFF = 0,
    START_ZONE_HANDOFF_MODE_ON = 1,
    START_ZONE_HANDOFF_MODE_CONSERVATIVE = 2
} StartZoneHandoffMode;

typedef enum {
    RETURN_RECHECK_IDLE = 0,
    RETURN_RECHECK_WAIT_RESULT,
    RETURN_RECHECK_GOT_NOMAP,
    RETURN_RECHECK_GOT_VALID_MAP
} ReturnRecheckState;

// 发车交接模式默认保持当前行为，避免升级后无意改变现场语义。
#define START_ZONE_HANDOFF_MODE_DEFAULT START_ZONE_HANDOFF_MODE_OFF

// 保守模式第一版仅依赖 MCU 本地可观测运动量，不修改 OpenART 的 MAP 协议。
#define START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS  (8.0f)
#define START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS (8.0f)

#ifdef __cplusplus
extern "C" {
#endif

void serial_uart_init(void);

//================================================= OpenART 模型切换指令发送函数
// 协议格式：
//   SWITCH:OBJECT\r\n  → 切换到物体识别模型
//   SWITCH:DIGIT\r\n   → 切换到数字识别模型
//   QUERY:STATUS\r\n  → 查询当前模型状态

/**
 * @brief 发送切换到物体识别模型的指令
 */
void openmv_switch_to_object_model(void);

/**
 * @brief 发送切换到数字识别模型的指令
 */
void openmv_switch_to_digit_model(void);

/**
 * @brief 发送查询当前模型状态的指令
 */
void openmv_query_model_status(void);

/**
 * @brief 请求重新识别后的新鲜结果
 */
void openmv_request_identification(void);

/**
 * @brief 与 openmv_request_identification 等价的兼容别名
 */
void openmv_request_identification_fresh(void);

/**
 * @brief 取消当前识别请求与切换后的预约请求
 */
void openmv_cancel_identification_request(void);

/**
 * @brief 发送首点观察请求（FIRST:OBSERVE）。
 *        OpenART 用 LAB 颜色阈值判定 Classic 模式，回复 RES:ID:N 或 RES:ID:S。
 *        发送 FIRST:OBSERVE:BOX，OpenART 做双重确认（LAB + 模型验证）。
 */
void openmv_request_first_observation(uint8_t is_target);

/**
 * @brief 取消首点观察请求
 */
void openmv_cancel_first_observation(void);

/**
 * @brief 发送请求获取地图结果
 */
void openmv_request_map(void);
void openmv_send_remap(void);
void return_recheck_reset(void);
void return_recheck_begin_wait_result(void);
ReturnRecheckState return_recheck_get_state(void);
// 为下一轮发车交接布防：清理旧的发车偏移记录，并显式进入”等待稳定 NOMAP”状态。
void start_zone_handoff_prepare_for_restart(void);

// 出发前录制的 ABS 绝对坐标（G0 浮点），返航时作为视觉引导终点
extern volatile float  g_start_zone_recorded_abs_row_g0;
extern volatile float  g_start_zone_recorded_abs_col_g0;
extern volatile uint8_t g_start_zone_recorded_valid;

void openmv_send_id_ack(void);

// ================================================= 临时数据集拍摄辅助中转
// 作用：当 UART4 收到 "photo_ok\r\n" 时，透传同样的字符串到 WiFi 模块。
// 属于临时/调试辅助功能，不需要时将宏置 0，相关变量/函数/行匹配都不会编译进最终固件。
#ifndef PHOTO_RELAY_ENABLED
#define PHOTO_RELAY_ENABLED 1
#endif

#if PHOTO_RELAY_ENABLED
void photo_relay_set_enabled(bool enabled);
bool photo_relay_is_enabled(void);
#endif

bool is_electronic_peripheral(const char *data);
bool is_common_tool(const char *data);
extern char *data_part;
extern char *crc_part;
extern volatile bool data1_ready; 
extern int last_mapped_num,mapped_num;
extern float left_slope;
extern float right_slope;
extern uint8 motion_angle_location_for_push_back_flag;
extern int box_uart_refresh_freq;

extern volatile uint8 uart4_data_reflash;

extern volatile uint16_t uart8_rx_index;          
extern uint16_t uart4_rx_index ;          
extern uint8 confer_push_tip;
extern uint16 y_coord_counter;
extern uint8 y_coord_counter_once;

extern float openmv_vec_row;
extern float openmv_vec_col;
extern float openmv_abs_row;
extern float openmv_abs_col;
extern int openmv_abs_car_row;
extern int openmv_abs_car_col;
extern int openmv_abs_dt_ms;
extern float openmv_abs_conf;
extern volatile uint32_t openmv_abs_update_seq;
extern volatile uint32_t openmv_abs_update_tick_ms;

typedef struct
{
    uint32_t seq;
    uint32_t tick_ms;
    uint8_t valid;
    float abs_row;
    float abs_col;
    int car_row;
    int car_col;
    int dt_ms;
    float conf;
} OpenmvAbsCommittedSnapshot;

#define OPENMV_ABS_DEBUG_RAW_LEN 64

typedef struct
{
    uint32_t seq;
    uint32_t tick_ms;
    uint16_t parse_fail_count;
    uint8_t valid;
    uint8_t parse_ok;
    float abs_row;
    float abs_col;
    int car_row;
    int car_col;
    int dt_ms;
    float conf;
    char raw_line[OPENMV_ABS_DEBUG_RAW_LEN];
} OpenmvAbsDebugSnapshot;

int openmv_abs_committed_snapshot_read(OpenmvAbsCommittedSnapshot *snapshot);
int openmv_abs_debug_snapshot_read(OpenmvAbsDebugSnapshot *snapshot);

typedef struct
{
    uint32_t seq;
    uint32_t tick_ms;
    uint8_t valid;
    char id;
} OpenmvIdentificationSnapshot;

int openmv_identification_snapshot_read(OpenmvIdentificationSnapshot *snapshot);

// 位置校验协议相关变量
extern volatile bool position_check_response_ready;
extern int position_check_response_type;
extern int position_check_real_row;
extern int position_check_real_col;

// UART2 STM32 PAW3395 位移数据（累计值，由STM32端累加后发送）
extern volatile int32_t paw3395_rx_x;
extern volatile int32_t paw3395_rx_y;
extern volatile bool paw3395_data_updated;

#ifdef __cplusplus
}
#endif

#endif


