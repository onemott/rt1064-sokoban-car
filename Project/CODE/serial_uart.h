#ifndef _SERIAL_UART_h_
#define _SERIAL_UART_h_
#include "project_compile_switches.h"
#include "common.h"

// --- 发车区配置 ---
#define START_ZONE_DISTANCE_CM_FIRST  (35.0f)  // 第一次发车移出距离(cm)
// 第一次左右横向发车附加的全局 Y 分量(cm): 正=+Y, 负=-Y, 0=保持原行为。
#define START_ZONE_LATERAL_Y_OFFSET_CM_FIRST (12.0f)
#define START_ZONE_KEY5_HOLD_PREMOVE_MS (500u)  // 正式KEY5发车前静止HOLD时间(ms)
#if PWA_ENABLED
extern float g_pwa_start_zone_distance_cm_first;
#endif
#define START_ZONE_DISTANCE_CM_SECOND (30.0f)  // 第二次及以后发车移出距离(cm)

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

typedef enum {
    START_ZONE_SOLVER_POSE_READY = 1,
    START_ZONE_SOLVER_POSE_NO_MAP_PLAYER = -1,
    START_ZONE_SOLVER_POSE_NO_FRESH_ABS = -2,
    START_ZONE_SOLVER_POSE_GRID_MISMATCH = -3,
    START_ZONE_SOLVER_POSE_SYNC_FAILED = -4
} StartZoneSolverPoseStatus;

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

void serial_uart_init(void);
int openmv_uart8_send(const char *data);
void openmv_report_visual_data_fail(int source);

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
/* [empty-map-guard] solve() 空图拦截后的自动重取图入口 (remap + 回等图状态)。 */
void start_zone_rearm_wait_map_after_empty_map(void);
/* [level-task-verify] Phase 2 结束后原地 remap 等新图, 不触发发车。 */
void start_zone_rearm_wait_map_in_place_for_level_verify(void);
#if OPENART_RECHECK_PIPELINE_ENABLED
/* 中途相对核验失败后原地 remap, 不表示本关已完成。 */
void start_zone_rearm_wait_map_in_place_for_mid_recover(void);
#endif
void return_recheck_reset(void);
void return_recheck_begin_wait_result(void);
ReturnRecheckState return_recheck_get_state(void);
// 为下一轮发车交接布防：清理旧的发车偏移记录，并显式进入"等待稳定 NOMAP"状态。
void start_zone_handoff_prepare_for_restart(void);
// 新一轮比赛/调试前显式复位关卡计数和首关取图状态，避免上一轮残留影响第一关模式。
void start_zone_handoff_reset_for_new_round(void);
// 调试求解器 dry_run 期间暂停发车区超时诊断，避免后台状态机日志污染 sdbg 链路。
void start_zone_handoff_debug_pause(uint8_t pause);
// 正式求解前唯一物理位姿入口：要求 MAP 后 fresh ABS，且 ABS 派生格与字符图 @ 一致。
StartZoneSolverPoseStatus start_zone_prepare_solver_pose_from_live_abs(const char* reason_tag);
#if START_ZONE_INTEGER_GRID_ALIGN_ENABLED
int start_zone_integer_grid_align_should_run(int dry_run);
void start_zone_integer_grid_align_record_pending(void);
void start_zone_integer_grid_align_clear_pending(void);
#endif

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

extern float openmv_abs_row;
extern float openmv_abs_col;
/* 正式 main.py 发送两位小数连续格心；float 快照保留该精度并兼容更新前的一位小数精简帧。
 * CAR 已退出 UART8 线协议；以下离散格由 MCU 从 ABS 并行派生，不回写连续坐标。 */
extern int openmv_abs_car_row;
extern int openmv_abs_car_col;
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
#if OPENART_FINDMAP_FPS_ENABLED
/**
 * @brief 读取地图端 FIND_MAP 识别帧率（"MFPS:" 链路, 双端宏控制）
 * @param fps 输出帧率 (无数据时不写入)
 * @param age_ms 输出距上次上报的毫秒数 (无数据时不写入)
 * @param report_count 输出累计收到的 MFPS 报文数 (无数据时不写入)
 * @return 1 = 已收到过有效数据, 0 = 尚无数据 (出参已全部清零)
 */
uint8_t openmv_findmap_fps_get(float *fps, uint32_t *age_ms, uint32_t *report_count);
#endif
#if OPENART_RECHECK_FPS_ENABLED
/**
 * @brief 读取地图端复检管线吞吐帧率（"RFPS:" 链路）
 * @return 1 = 已收到过有效数据, 0 = 尚无数据 (出参已全部清零)
 */
uint8_t openmv_recheck_fps_get(float *fps, uint32_t *age_ms, uint32_t *report_count);
#endif
#if OPENART_RECHECK_PIPELINE_ENABLED
#define OPENMV_RECHECK_MAX_BOX  6
#define OPENMV_RECHECK_MAX_TNT  2

typedef struct
{
    uint8_t valid;
    uint8_t car_valid;
    float car_row;
    float car_col;
    int car_grid_row;
    int car_grid_col;
    uint8_t box_count;
    float box_row[OPENMV_RECHECK_MAX_BOX];
    float box_col[OPENMV_RECHECK_MAX_BOX];
    int box_grid_row[OPENMV_RECHECK_MAX_BOX];
    int box_grid_col[OPENMV_RECHECK_MAX_BOX];
    uint8_t tnt_count;
    float tnt_row[OPENMV_RECHECK_MAX_TNT];
    float tnt_col[OPENMV_RECHECK_MAX_TNT];
    int tnt_grid_row[OPENMV_RECHECK_MAX_TNT];
    int tnt_grid_col[OPENMV_RECHECK_MAX_TNT];
    uint32_t seq;
    uint32_t tick_ms;
} OpenmvRecheckSnapshot;

uint8_t openmv_recheck_snapshot_read(OpenmvRecheckSnapshot *snapshot);
void openmv_recheck_analyze(const OpenmvRecheckSnapshot *snapshot);
#endif
uint32_t openmv_abs_break_count_get(void);
int8_t openmv_abs_break_last_reason_get(void);
const char* openmv_abs_break_reason_label(int8_t code);

#ifdef __cplusplus
}
#endif

#endif
