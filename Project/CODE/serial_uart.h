#ifndef _SERIAL_UART_h_
#define _SERIAL_UART_h_
#include "common.h"

// --- 发车区配置 ---
#define START_ZONE_DISTANCE_CM_FIRST  (45.0f)  // 第一次发车移出距离(cm)
#define START_ZONE_DISTANCE_CM_SECOND (40.0f)  // 第二次及以后发车移出距离(cm)

// 2026-06-12 [start-zone-key-control] 发车方向 (KEY1/3 物理 / WIFI BTN_UP/DOWN)
//   NONE = 未设, fallback 到 SWITCH3 (首次) / g_last_return_zone_is_right (二次+)
//   UP/DOWN/LEFT/RIGHT = 设过, 优先级最高, 覆盖 SWITCH3 / 自动反向逻辑
//   坐标系: UP = 全局 -Y (上), DOWN = +Y (下), LEFT = -X (左), RIGHT = +X (右)
//          跟 solver 的 U/D/L/R 字符一致 (motion_model.c:5088-5091 那套 dx/dy 方向)
//   设发车方向: KEY1 物理 = UP, KEY3 物理 = DOWN, WIFI BTN_UP = UP, WIFI BTN_DOWN = DOWN
//   (KEY2 物理 / BTN_RIGHT 跟发车无关, 跟 KEY1/3/5 一起由 ENABLE_LEGACY_KEY_LEGACY 屏蔽)
//   typedef + extern 都在下方 extern "C" 块内 (line 65+), 跟 .c 文件的定义 C 链接一致
//   (.cpp 看到时也是 C 链接, 不报 different language linkage)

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

// ==========================================================
// 二次发车错误码 (Second Departure Error Codes)
// 用于在屏幕上快速显示"二次发车卡住"的具体原因。
// 0 = 正常（无错误），非 0 = 故障点。
// ==========================================================
#define SD_ERR_NONE                  0  // 正常，无错误
#define SD_ERR_ARMED_NOMAP_TIMEOUT   1  // ARMED_WAIT_NOMAP 状态超时：OpenART 未发送 NOMAP
#define SD_ERR_MAP_REQ_TIMEOUT       2  // REQ:MAP 发出后 OpenART 无任何回复
#define SD_ERR_MAP_VALID_TIMEOUT     3  // 收到过 NOMAP/NONE 但始终未收到有效地图
#define SD_ERR_THREAD_CREATE_FAIL    4  // leave_start 线程创建失败
#define SD_ERR_DEPARTURE_MOVE_FAIL   5  // 发车横移运动失败
#define SD_ERR_OPENART_NO_REMAP_ACK  6  // OpenART 未确认 $REMAP$ 指令
#define SD_ERR_MAX_RUN_REACHED       7  // 已达最大发车次数限制

// 超时阈值(毫秒)：ARMED_WAIT_NOMAP 状态下等待 NOMAP 的最大时间
#define SD_ARMED_NOMAP_TIMEOUT_MS    60000  // 60秒

// 发车交接模式默认保持当前行为，避免升级后无意改变现场语义。
#define START_ZONE_HANDOFF_MODE_DEFAULT START_ZONE_HANDOFF_MODE_OFF

// 保守模式第一版仅依赖 MCU 本地可观测运动量，不修改 OpenART 的 MAP 协议。
#define START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS  (8.0f)
#define START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS (8.0f)

#ifdef __cplusplus
extern "C" {
#endif

// 2026-06-12 [start-zone-key-control] 发车方向 enum + 全局变量
//   放在 extern "C" 块内, .cpp/.c 看到时都是 C 链接, 跟 serial_uart.c:1733 的定义一致
typedef enum {
    DEPART_DIR_NONE = 0,
    DEPART_DIR_UP = 1,    // 全局 -Y
    DEPART_DIR_DOWN = 2,  // 全局 +Y
    DEPART_DIR_LEFT = 3,  // 全局 -X
    DEPART_DIR_RIGHT = 4, // 全局 +X
} DepartDirection;
extern volatile DepartDirection g_depart_direction;  // 初始 = NONE (POWER-ON reset)

void serial_uart_init(void);

//================================================= OpenART 双摄识别指令发送函数
// 架构：双摄像头独立串口通信
//   UART5 (TX=C28, RX=C29) → 物体识别模型（卡通角色 A-J）
//   UART4 (TX=C16, RX=C17) → 数字识别模型（数字 0-9）
// 协议格式：REQ:ID[:REQ_SEQ] / RES:ID:X:REQ_SEQ:0:CRC / ACK:ID[:REQ_SEQ:0]
// CRC8(0x07) 校验，格式为 CMD:CRC\r\n

/**
 * @brief 请求物体识别结果（通过 UART5 → OpenART 物体模型）
 */
void openmv_request_object_identification(void);

/**
 * @brief 请求数字识别结果（通过 UART4 → OpenART 数字模型）
 */
void openmv_request_digit_identification(void);

/**
 * @brief 取消物体识别请求
 */
void openmv_cancel_object_identification_request(void);

/**
 * @brief 取消数字识别请求
 */
void openmv_cancel_digit_identification_request(void);

/**
 * @brief 发送请求获取地图结果
 */
void openmv_request_map(void);
void openmv_send_remap(void);
void return_recheck_reset(void);
void return_recheck_begin_wait_result(void);
ReturnRecheckState return_recheck_get_state(void);
// 为下一轮发车交接布防：清理旧的发车偏移记录，并显式进入"等待稳定 NOMAP"状态。
void start_zone_handoff_prepare_for_restart(void);
// 调试求解器 dry_run 期间暂停发车区超时诊断，避免后台状态机日志污染 sdbg 链路。
void start_zone_handoff_debug_pause(uint8_t pause);

// 二次发车错误码接口
int  second_departure_error_code_get(void);
const char* second_departure_error_label(int code);
void second_departure_error_clear(void);
void second_departure_set_error(int code, const char* reason);

// 出发前录制的 ABS 绝对坐标（G0 浮点），返航时作为视觉引导终点
extern volatile float  g_start_zone_recorded_abs_row_g0;
extern volatile float  g_start_zone_recorded_abs_col_g0;
extern volatile uint8_t g_start_zone_recorded_valid;

void openmv_send_object_id_ack(void);
void openmv_send_digit_id_ack(void);

// ================================================= 临时数据集拍摄辅助中转
// 作用：当 UART4/UART5 收到 "photo_ok\r\n" 时，透传同样的字符串到 WiFi 模块。
// 属于临时/调试辅助功能，不需要时将宏置 0，相关变量/函数/行匹配都不会编译进最终固件。
#ifndef PHOTO_RELAY_ENABLED
#define PHOTO_RELAY_ENABLED 0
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
extern volatile uint8 uart5_data_reflash;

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

int openmv_object_identification_snapshot_read(OpenmvIdentificationSnapshot *snapshot);
int openmv_digit_identification_snapshot_read(OpenmvIdentificationSnapshot *snapshot);

/**
 * @brief 读取数字识别 OpenART 上报的最新帧率（FPS）
 * @return 帧率值（浮点，单位 fps），无数据时返回 0.0
 */
float openmv_digit_fps_get(void);

/**
 * @brief 读取物体识别 OpenART 上报的最新帧率（FPS）
 * @return 帧率值（浮点，单位 fps），无数据时返回 0.0
 */
float openmv_object_fps_get(void);
float openmv_map_fps_get(void);
uint32_t openmv_abs_break_count_get(void);
int8_t openmv_abs_break_last_reason_get(void);
const char* openmv_abs_break_reason_label(int8_t code);

// 位置校验协议相关变量
extern volatile bool position_check_response_ready;
extern int position_check_response_type;
extern int position_check_real_row;
extern int position_check_real_col;

#ifdef __cplusplus
}
#endif

#endif
