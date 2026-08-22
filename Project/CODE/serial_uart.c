#include "My_all_headfile.h"
#if START_ZONE_INTEGER_GRID_ALIGN_ENABLED
#include "start_zone_integer_grid_align_policy.h"
#endif
#if EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED
#include "experiment_spin_after_first_box_policy.h"
#endif
#if PWA_ENABLED
float g_pwa_start_zone_distance_cm_first = START_ZONE_DISTANCE_CM_FIRST;
#endif
#include "WIFI_SPI.h"
#include "crc8.h" // 使用外部定义的 crc8 算法
#include <ctype.h>
#include <stdio.h>

static rt_mutex_t s_uart4_tx_mutex = RT_NULL;
static rt_mutex_t s_uart5_tx_mutex = RT_NULL;
static rt_mutex_t s_uart8_tx_mutex = RT_NULL;
static volatile uint8_t s_serial_uart_init_state = 0u; /* 0=idle 1=initializing 2=ready */
static volatile uint8_t s_omvmap_thread_starting = 0u;
#if OMVMAP_WATCHDOG_ENABLED
static volatile uint8_t s_omvmap_watchdog_starting = 0u;
static volatile uint8_t s_omvmap_expected = 0u;
static volatile uint8_t s_omvmap_watchdog_stale = 0u;
static volatile uint8_t s_omvmap_stage = 0u;
static volatile uint32_t s_omvmap_start_tick = 0u;
static volatile uint32_t s_omvmap_heartbeat_tick = 0u;
static volatile uint32_t s_omvmap_heartbeat_seq = 0u;
#endif

typedef enum
{
   OMVMAP_STAGE_NOT_STARTED = 0,
   OMVMAP_STAGE_LOOP_ENTRY,
   OMVMAP_STAGE_UART8_DRAIN,
   OMVMAP_STAGE_UART5_DRAIN,
   OMVMAP_STAGE_UART4_DRAIN,
   OMVMAP_STAGE_BACKGROUND,
   OMVMAP_STAGE_SLEEP
} OmvmapStage;

#if OMVMAP_WATCHDOG_ENABLED
#define OMVMAP_WATCHDOG_TIMEOUT_MS   (2000u)
#define OMVMAP_WATCHDOG_PERIOD_MS    (200u)

static void omvmap_heartbeat_mark(OmvmapStage stage)
{
   uint32_t now_tick = (uint32_t)rt_tick_get();

   /* 单写者 + Cortex-M7 对齐标量原子写；watchdog 容忍跨字段瞬时不一致。
    * 不关中断，避免心跳诊断给 PIT 运动控制引入额外中断延迟。 */
   s_omvmap_stage = (uint8_t)stage;
   s_omvmap_heartbeat_tick = now_tick;
   s_omvmap_heartbeat_seq++;
}

static const char *omvmap_stage_name(uint8_t stage)
{
   switch ((OmvmapStage)stage) {
       case OMVMAP_STAGE_LOOP_ENTRY: return "loop";
       case OMVMAP_STAGE_UART8_DRAIN: return "uart8";
       case OMVMAP_STAGE_UART5_DRAIN: return "uart5";
       case OMVMAP_STAGE_UART4_DRAIN: return "uart4";
       case OMVMAP_STAGE_BACKGROUND: return "background";
       case OMVMAP_STAGE_SLEEP: return "sleep";
       case OMVMAP_STAGE_NOT_STARTED: return "not_started";
       default: return "invalid";
   }
}
#else
#define omvmap_heartbeat_mark(stage) ((void)0)
#endif

static uint32_t omvmap_tick_age_ms(uint32_t now_tick, uint32_t last_tick)
{
   rt_tick_t age_ticks = (rt_tick_t)(now_tick - last_tick);
   return (uint32_t)(((uint64_t)age_ticks * 1000u) / RT_TICK_PER_SECOND);
}

static void serial_uart_tx_mutexes_delete(void)
{
   if (s_uart4_tx_mutex != RT_NULL) {
       rt_mutex_delete(s_uart4_tx_mutex);
       s_uart4_tx_mutex = RT_NULL;
   }
   if (s_uart5_tx_mutex != RT_NULL) {
       rt_mutex_delete(s_uart5_tx_mutex);
       s_uart5_tx_mutex = RT_NULL;
   }
   if (s_uart8_tx_mutex != RT_NULL) {
       rt_mutex_delete(s_uart8_tx_mutex);
       s_uart8_tx_mutex = RT_NULL;
   }
}

static int uart_send_serialized(rt_mutex_t mutex, UARTN_enum uart, const char *data)
{
   rt_err_t result;

   if (data == RT_NULL || data[0] == '\0') {
       return -RT_EINVAL;
   }
   if (mutex == RT_NULL) {
       return -RT_ERROR;
   }

   result = rt_mutex_take(mutex, RT_WAITING_FOREVER);
   if (result != RT_EOK) {
       return result;
   }
   uart_putstr(uart, (const int8 *)data);
   rt_mutex_release(mutex);
   return RT_EOK;
}

int openmv_uart8_send(const char *data)
{
   if (s_serial_uart_init_state != 2u) {
       return -RT_ERROR;
   }
   return uart_send_serialized(s_uart8_tx_mutex, USART_8, data);
}

// 双摄架构：物体/数字模型独立推理，ACK 握手已无必要。
// seq 号过滤 + 超时重发已足够保证可靠传输。
#define OPENART_ACK_ENABLED 0

// REQ:ID 重发间隔（ms），物体/数字模型统一每 100 ms 请求一次
#define OBJECT_REQ_RETRY_MS  50
#define DIGIT_REQ_RETRY_MS   50
#include <stdlib.h>
#include <string.h>

extern void semantic_notify_identification(char id);
extern int g_auto_run_count;
extern int semantic_empty_map_should_reject(void);
extern int semantic_level_task_verify_is_pending(void);
extern void semantic_level_task_verify_clear(void);
#if POST_LEVEL_SPIN_RETURN_ENABLED
extern int semantic_post_level_spin_return_should_run(void);
extern void semantic_post_level_spin_return_begin(void);
#endif
extern int g_last_return_zone_is_right;
extern int semantic_auto_solve_is_enabled(void);
extern volatile int start_zone_offset_time_ms;

static int display_grid_g1_from_g0(int g0_value)
{
   return (g0_value >= 0) ? (g0_value + 1) : -1;
}

static int s_start_diag_last_map_g1_row = -1;
static int s_start_diag_last_map_g1_col = -1;

#define START_ZONE_WAIT_FRESH_ABS_POLL_MS         (20u)
#define START_ZONE_WAIT_FRESH_ABS_LOG_INTERVAL_MS (250u)

/* boot 哨兵期 MODE:STARTZONE 重发间隔 (ms): 摄像头 boot 慢于 MCU, 首条 MODE 常丢失,
 * 哨兵 armed 期间每此间隔重发一次让摄像头 boot 完成即收到。5s 窗口内最多 ~10 次。 */
#define BOOT_MODE_RESEND_INTERVAL_MS              (500u)

static void start_zone_wait_fresh_abs_and_solve_thread_entry(void* parameter);
static uint32_t start_zone_capture_abs_seq_floor(void);
extern void solve_now(void);

/* [empty-map-guard 2026-08-17] 判定格式化后的 12x16 地图载荷是否含箱子字符。
 * 与 solver parse_map 的箱子语义一致: 'A'-'J' (带 ID) 或 '$' (无 ID);
 * '*' 是炸弹不算箱。 */
static int map_payload_has_box_char(const char* map_payload)
{
   const char* p = map_payload;

   if (!p) return 0;
   while (*p != '\0') {
       if ((*p >= 'A' && *p <= 'J') || *p == '$') return 1;
       ++p;
   }
   return 0;
}

static int start_extract_map_player_g1(const char *map_payload, int *row_g1, int *col_g1)
{
   int row = 1;
   int col = 1;
   const char *p = map_payload;

   if (!map_payload || !row_g1 || !col_g1) {
       return 0;
   }

   while (*p) {
       if (*p == '@') {
           *row_g1 = row;
           *col_g1 = col;
           return 1;
       }
       if (*p == '\n') {
           row++;
           col = 1;
       } else if (*p != '\r') {
           col++;
       }
       p++;
   }
   return 0;
}

static void start_diag_dump_context(const char *tag,
                                   const char *mode_tag,
                                   const char *map_payload,
                                   int handoff_state,
                                   int start_zone_active)
{
   OpenmvAbsCommittedSnapshot snapshot = {0};
   const ObserverPose *pose = motion_pose_get();
   uint32_t now_tick_ms = rt_tick_get();
   uint32_t age_ms = 0u;
   int abs_ok = 0;
   int pose_g0_row = -1;
   int pose_g0_col = -1;
   int pose_g1_row = -1;
   int pose_g1_col = -1;
   int map_g1_row = -1;
   int map_g1_col = -1;
   int map_ok = 0;

   abs_ok = openmv_abs_committed_snapshot_read(&snapshot) && snapshot.valid;
   if (abs_ok && now_tick_ms >= snapshot.tick_ms) {
       age_ms = now_tick_ms - snapshot.tick_ms;
   }
   if (motion_pose_project_grid(&pose_g0_row, &pose_g0_col)) {
       pose_g1_row = display_grid_g1_from_g0(pose_g0_row);
       pose_g1_col = display_grid_g1_from_g0(pose_g0_col);
   }
   map_ok = start_extract_map_player_g1(map_payload, &map_g1_row, &map_g1_col);
   if (map_ok) {
       s_start_diag_last_map_g1_row = map_g1_row;
       s_start_diag_last_map_g1_col = map_g1_col;
   } else {
       map_g1_row = s_start_diag_last_map_g1_row;
       map_g1_col = s_start_diag_last_map_g1_col;
   }

   LOG_I("[START-DIAG] tag=%s mode=%s map@_g1=(%d,%d) cur_cm=(%.1f,%.1f) "
              "pose_valid=%d pose_cm=(%.1f,%.1f,%.1f) pose_g1=(%d,%d) "
              "abs_ok=%d abs=(%.2f,%.2f) derived_grid_g1=(%d,%d) age=%u seq=%u "
              "rec_valid=%d rec_abs_g0=(%.2f,%.2f) handoff=%d start_zone=%d\n",
              (tag != RT_NULL) ? tag : "-",
              (mode_tag != RT_NULL) ? mode_tag : "-",
              map_g1_row,
              map_g1_col,
              current_position.x, current_position.y,
              (pose && pose->valid) ? 1 : 0,
              pose ? pose->x_cm : 0.0f,
              pose ? pose->y_cm : 0.0f,
              pose ? pose->theta_deg : 0.0f,
              pose_g1_row, pose_g1_col,
              abs_ok ? 1 : 0,
              abs_ok ? snapshot.abs_row : 0.0f,
              abs_ok ? snapshot.abs_col : 0.0f,
              abs_ok ? display_grid_g1_from_g0(snapshot.car_row) : -1,
              abs_ok ? display_grid_g1_from_g0(snapshot.car_col) : -1,
              (unsigned int)age_ms,
              abs_ok ? (unsigned int)snapshot.seq : 0u,
              g_start_zone_recorded_valid ? 1 : 0,
              g_start_zone_recorded_abs_row_g0,
              g_start_zone_recorded_abs_col_g0,
              handoff_state,
              start_zone_active);
}

#define OPENMV_CAR_STATUS_FOUND      (1u << 0)
#define OPENMV_CAR_STATUS_NO_GREEN   (1u << 1)
#define OPENMV_CAR_STATUS_NO_BLUE    (1u << 2)
#define OPENMV_CAR_STATUS_NO_PAIR    (1u << 3)
#define OPENMV_CAR_STATUS_OUT_OF_ROI (1u << 4)

#define OPENMV_ABS_DIAG_NONE         (0u)
#define OPENMV_ABS_DIAG_MAP_MISSING  (1u)
#define OPENMV_ABS_DIAG_DIM_INVALID  (2u)
#define OPENMV_ABS_DIAG_CENTERS_FAIL (3u)
#define OPENMV_ABS_DIAG_UV_FAIL      (4u)
#define OPENMV_ABS_DIAG_CONF_LOW     (5u)

static const char* openmv_car_status_label(uint8_t flags)
{
   if ((flags & OPENMV_CAR_STATUS_FOUND) != 0u) {
       return "FOUND  ";
   }
   if ((flags & OPENMV_CAR_STATUS_OUT_OF_ROI) != 0u) {
       return "OUTROI ";
   }
   if ((flags & OPENMV_CAR_STATUS_NO_PAIR) != 0u) {
       return "NO_PAIR";
   }
   if ((flags & OPENMV_CAR_STATUS_NO_GREEN) != 0u &&
       (flags & OPENMV_CAR_STATUS_NO_BLUE) != 0u) {
       return "NO_GB  ";
   }
   if ((flags & OPENMV_CAR_STATUS_NO_GREEN) != 0u) {
       return "NO_G   ";
   }
   if ((flags & OPENMV_CAR_STATUS_NO_BLUE) != 0u) {
       return "NO_B   ";
   }
   return "IDLE   ";
}

static uint16_t openmv_car_status_color(uint8_t flags)
{
   if ((flags & OPENMV_CAR_STATUS_FOUND) != 0u) {
       return GREEN;
   }
   if ((flags & OPENMV_CAR_STATUS_OUT_OF_ROI) != 0u) {
       return YELLOW;
   }
   if ((flags & OPENMV_CAR_STATUS_NO_PAIR) != 0u) {
       return CYAN;
   }
   if ((flags & OPENMV_CAR_STATUS_NO_GREEN) != 0u ||
       (flags & OPENMV_CAR_STATUS_NO_BLUE) != 0u) {
       return RED;
   }
   return WHITE;
}

static uint16_t openmv_car_status_failure_total = 0u;
static uint16_t openmv_car_status_streak = 0u;
static uint16_t openmv_car_status_reason_count = 0u;
static uint16_t openmv_abs_diag_failure_total = 0u;
static uint16_t openmv_abs_diag_streak = 0u;
static uint16_t openmv_abs_diag_reason_count = 0u;
static uint8_t openmv_abs_diag_reason = OPENMV_ABS_DIAG_NONE;
static volatile uint32_t openmv_abs_break_count = 0u;
static volatile uint8_t openmv_abs_gone_stale = 0u;
static volatile int8_t openmv_abs_break_last_reason = -1;

// ABS 断流错误码标签（与 OpenART ABSBREAK_* 对齐）
// 0=无车 1=无图 2=尺寸 3=格心 4=UV 5=超界 6=异常
const char* openmv_abs_break_reason_label(int8_t code)
{
   switch (code) {
   case 0: return "无车";
   case 1: return "无图";
   case 2: return "尺寸";
   case 3: return "格心";
   case 4: return "UV";
   case 5: return "超界";
   case 6: return "异常";
   default: return "-";
   }
}
// 物体识别快照（UART5 通道，ID: A-J, N）
static volatile uint32_t openmv_object_ident_update_seq = 0u;
static volatile uint32_t openmv_object_ident_update_tick_ms = 0u;
static volatile uint8_t openmv_object_ident_valid = 0u;
static volatile char openmv_object_ident_id = '\0';

// 物体识别 FPS（UART5 通道，由 OpenART 周期性上报，约每秒 1 次）
static volatile float openmv_object_fps = 0.0f;

// 数字识别快照（UART4 通道，ID: 0-9, N）
static volatile uint32_t openmv_digit_ident_update_seq = 0u;
static volatile uint32_t openmv_digit_ident_update_tick_ms = 0u;
static volatile uint8_t openmv_digit_ident_valid = 0u;
static volatile char openmv_digit_ident_id = '\0';

// 数字识别 FPS（UART4 通道，由 OpenART 周期性上报，约每秒 1 次）
static volatile float openmv_digit_fps = 0.0f;

#define OPENMV_IDENT_IPS_HISTORY_COUNT 5
#define OPENMV_IDENT_IPS_HEADER_LINE   IPS_LINE9

static const uint16_t openmv_ident_ips_history_lines[OPENMV_IDENT_IPS_HISTORY_COUNT] = {
   IPS_LINE10, IPS_LINE11, IPS_LINE12, IPS_LINE13, IPS_LINE15
};
static char openmv_ident_ips_history_text[OPENMV_IDENT_IPS_HISTORY_COUNT][24];
static uint16_t openmv_ident_ips_history_color[OPENMV_IDENT_IPS_HISTORY_COUNT];
static uint8_t openmv_ident_ips_history_size = 0u;
static uint32_t openmv_ident_ips_history_total = 0u;

static char openmv_ident_pair_id(char id)
{
   if (id >= 'A' && id <= 'J') {
       return (char)('0' + (id - 'A'));
   }
   if (id >= '0' && id <= '9') {
       return (char)('A' + (id - '0'));
   }
   return '\0';
}

static uint16_t openmv_ident_flow_color(const char *id_str)
{
   char id = '\0';

   if (id_str == RT_NULL || id_str[0] == '\0' || id_str[1] != '\0') {
       return WHITE;
   }

   id = id_str[0];
   if (id >= 'A' && id <= 'J') {
       return ORANGE;
   }
   if (id >= '0' && id <= '9') {
       return CYAN;
   }
   if (id == 'N') {
       return GREEN;
   }
   return WHITE;
}

static void openmv_identification_flow_render(void)
{
   uint32_t i = 0u;

   ipsPhone_show(IPS_X_LEFT, OPENMV_IDENT_IPS_HEADER_LINE, WHITE,
                 "ID Flow:%u", (unsigned int)openmv_ident_ips_history_total);
   for (i = 0u; i < OPENMV_IDENT_IPS_HISTORY_COUNT; ++i) {
       if (i < openmv_ident_ips_history_size) {
           ipsPhone_show(IPS_X_LEFT, openmv_ident_ips_history_lines[i],
                         openmv_ident_ips_history_color[i],
                         "%s", openmv_ident_ips_history_text[i]);
       } else {
           ipsPhone_show(IPS_X_LEFT, openmv_ident_ips_history_lines[i], BLACK, " ");
       }
   }
}

void openmv_identification_flow_reset(void)
{
   uint32_t i = 0u;

   openmv_ident_ips_history_size = 0u;
   openmv_ident_ips_history_total = 0u;
   for (i = 0u; i < OPENMV_IDENT_IPS_HISTORY_COUNT; ++i) {
       openmv_ident_ips_history_text[i][0] = '\0';
       openmv_ident_ips_history_color[i] = WHITE;
   }
   openmv_identification_flow_render();
}

static void openmv_identification_flow_append(const char *id_str)
{
   uint32_t i = 0u;
   uint32_t slot = 0u;

   if (id_str == RT_NULL || id_str[0] == '\0') {
       return;
   }

   openmv_ident_ips_history_total++;
   if (openmv_ident_ips_history_size < OPENMV_IDENT_IPS_HISTORY_COUNT) {
       slot = openmv_ident_ips_history_size++;
   } else {
       for (i = 1u; i < OPENMV_IDENT_IPS_HISTORY_COUNT; ++i) {
           rt_snprintf(openmv_ident_ips_history_text[i - 1u],
                       sizeof(openmv_ident_ips_history_text[i - 1u]),
                       "%s", openmv_ident_ips_history_text[i]);
           openmv_ident_ips_history_color[i - 1u] = openmv_ident_ips_history_color[i];
       }
       slot = OPENMV_IDENT_IPS_HISTORY_COUNT - 1u;
   }

   rt_snprintf(openmv_ident_ips_history_text[slot],
               sizeof(openmv_ident_ips_history_text[slot]),
               "%02u:%c",
               (unsigned int)(openmv_ident_ips_history_total % 100u),
               id_str[0]);
   {
       char pair_id = openmv_ident_pair_id(id_str[0]);
       if (pair_id != '\0') {
           rt_snprintf(openmv_ident_ips_history_text[slot],
                       sizeof(openmv_ident_ips_history_text[slot]),
                       "%02u:%c(%c)",
                       (unsigned int)(openmv_ident_ips_history_total % 100u),
                       id_str[0],
                       pair_id);
       }
   }
   openmv_ident_ips_history_color[slot] = openmv_ident_flow_color(id_str);
   openmv_identification_flow_render();
}

static void openmv_car_status_show_diag(uint8_t flags)
{
   uint16_t color = openmv_car_status_color(flags);

   if ((flags & OPENMV_CAR_STATUS_FOUND) != 0u) {
       ipsPhone_try_show(IPS_X_LEFT, IPS_LINE22, color,
                         "NF:%u OK", openmv_car_status_failure_total);
       return;
   }

   ipsPhone_try_show(IPS_X_LEFT, IPS_LINE22, color,
                     "NF:%u SE:%u ST:%u",
                     openmv_car_status_failure_total,
                     openmv_car_status_reason_count,
                     openmv_car_status_streak);
}

static const char* openmv_abs_diag_label(uint8_t reason)
{
   switch (reason) {
   case OPENMV_ABS_DIAG_MAP_MISSING:
       return "MAPMISS";
   case OPENMV_ABS_DIAG_DIM_INVALID:
       return "DIMBAD ";
   case OPENMV_ABS_DIAG_CENTERS_FAIL:
       return "CENTER ";
   case OPENMV_ABS_DIAG_UV_FAIL:
       return "UVFAIL ";
   case OPENMV_ABS_DIAG_CONF_LOW:
       return "CONFLOW";
   default:
       return "OK     ";
   }
}

static uint16_t openmv_abs_diag_color(uint8_t reason)
{
   if (reason == OPENMV_ABS_DIAG_NONE) {
       return GREEN;
   }
   if (reason == OPENMV_ABS_DIAG_CONF_LOW) {
       return YELLOW;
   }
   return RED;
}

static void openmv_abs_diag_show(uint8_t reason)
{
   uint16_t color = openmv_abs_diag_color(reason);
   ipsPhone_try_show(IPS_X_LEFT, IPS_LINE21, color,
                     "ADIAG:%s", openmv_abs_diag_label(reason));
   if (reason == OPENMV_ABS_DIAG_NONE) {
       ipsPhone_try_show(IPS_X_LEFT, IPS_LINE20, color,
                         "ANF:%u OK", openmv_abs_diag_failure_total);
       return;
   }
   ipsPhone_try_show(IPS_X_LEFT, IPS_LINE20, color,
                     "ANF:%u SE:%u ST:%u",
                     openmv_abs_diag_failure_total,
                     openmv_abs_diag_reason_count,
                     openmv_abs_diag_streak);
}

//================================================= OpenART 双摄识别指令发送函数
// 架构：
//   UART5 (TX=C28, RX=C29) → 物体识别 OpenART（卡通角色 A-J）
//   UART4 (TX=C16, RX=C17) → 数字识别 OpenART（数字 0-9）
// 协议格式：REQ:ID[:REQ_SEQ]、RES:ID:X:REQ_SEQ:0:CRC、ACK:ID[:REQ_SEQ:0]
// CRC8(0x07)，发送格式 CMD:CRC\r\n

static void object_identification_snapshot_invalidate(void);
static void object_identification_snapshot_commit(char id);
static void digit_identification_snapshot_invalidate(void);
static void digit_identification_snapshot_commit(char id);
static void uart4_send_cmd(const char *cmd);
static void uart5_send_cmd(const char *cmd);
static void openmv_format_req_cmd(char *buf, size_t buf_size, uint32_t req_seq);
static void openmv_format_ack_cmd(char *buf, size_t buf_size, uint32_t req_seq);
static int uart4_extract_crc_body(const char *line, char *body, size_t body_size);
static int uart5_extract_crc_body(const char *line, char *body, size_t body_size);

// ---- 物体识别通道（UART5）状态 ----
static volatile uint8_t object_req_id_target = 0;
static volatile uint32_t object_last_req_send_time = 0;
static volatile uint32_t object_req_id_pending_seq = 0;
static volatile uint32_t object_req_id_seq_counter = 0;

// ---- 数字识别通道（UART4）状态 ----
static volatile uint8_t digit_req_id_target = 0;
static volatile uint32_t digit_last_req_send_time = 0;
static volatile uint32_t digit_req_id_pending_seq = 0;
static volatile uint32_t digit_req_id_seq_counter = 0;

static void openmv_format_req_cmd(char *buf, size_t buf_size, uint32_t req_seq)
{
   rt_snprintf(buf, buf_size, "REQ:ID:%lu:0", (unsigned long)req_seq);
}

static void openmv_format_ack_cmd(char *buf, size_t buf_size, uint32_t req_seq)
{
   rt_snprintf(buf, buf_size, "ACK:ID:%lu:0", (unsigned long)req_seq);
}

/*
* 发送带 CRC8 校验的命令行到 UART4（数字识别 OpenART）。
*/
static void uart4_send_cmd(const char *cmd)
{
   char frame[64];
   uint8_t crc = crc8((const uint8_t *)cmd, (uint16_t)strlen(cmd));
   char hex[3];
   hex[0] = "0123456789ABCDEF"[crc >> 4];
   hex[1] = "0123456789ABCDEF"[crc & 0x0F];
   hex[2] = '\0';
   rt_snprintf(frame, sizeof(frame), "%s:%s\r\n", cmd, hex);
   (void)uart_send_serialized(s_uart4_tx_mutex, USART_4, frame);
   LOG_I("[UART4] -> %s:%s\r\n", cmd, hex);
}

/*
* 发送带 CRC8 校验的命令行到 UART5（物体识别 OpenART）。
*/
static void uart5_send_cmd(const char *cmd)
{
   char frame[64];
   uint8_t crc = crc8((const uint8_t *)cmd, (uint16_t)strlen(cmd));
   char hex[3];
   hex[0] = "0123456789ABCDEF"[crc >> 4];
   hex[1] = "0123456789ABCDEF"[crc & 0x0F];
   hex[2] = '\0';
   rt_snprintf(frame, sizeof(frame), "%s:%s\r\n", cmd, hex);
   (void)uart_send_serialized(s_uart5_tx_mutex, USART_5, frame);
   LOG_I("[UART5] -> %s:%s\r\n", cmd, hex);
}

/**
* @brief 请求物体识别结果（通过 UART5）
*/
void openmv_request_object_identification(void) {
   char cmd[48];

   object_req_id_target = 1;
   object_req_id_seq_counter++;
   if (object_req_id_seq_counter == 0u) {
       object_req_id_seq_counter = 1u;
   }
   object_req_id_pending_seq = object_req_id_seq_counter;
   openmv_format_req_cmd(cmd, sizeof(cmd), object_req_id_pending_seq);
   uart5_send_cmd(cmd);
#if MODEL_REQ_BEEP_ENABLED
   buzzer_try_send(1);   /* 调试: 本次观测发起物体模型首次请求, 响一声 */
#endif
   object_last_req_send_time = rt_tick_get();
}

/**
* @brief 请求数字识别结果（通过 UART4）
*/
void openmv_request_digit_identification(void) {
   char cmd[48];

   digit_req_id_target = 1;
   digit_req_id_seq_counter++;
   if (digit_req_id_seq_counter == 0u) {
       digit_req_id_seq_counter = 1u;
   }
   digit_req_id_pending_seq = digit_req_id_seq_counter;
   openmv_format_req_cmd(cmd, sizeof(cmd), digit_req_id_pending_seq);
   uart4_send_cmd(cmd);
#if MODEL_REQ_BEEP_ENABLED
   buzzer_try_send(1);   /* 调试: 本次观测发起数字模型首次请求, 响一声 */
#endif
   digit_last_req_send_time = rt_tick_get();
}

void openmv_cancel_object_identification_request(void) {
   object_req_id_target = 0;
   object_req_id_pending_seq = 0;
   object_last_req_send_time = 0;
}

void openmv_cancel_digit_identification_request(void) {
   digit_req_id_target = 0;
   digit_req_id_pending_seq = 0;
   digit_last_req_send_time = 0;
}

void openmv_send_object_id_ack(void) {
   char cmd[48];

   if (object_req_id_pending_seq != 0u) {
       openmv_format_ack_cmd(cmd, sizeof(cmd), object_req_id_pending_seq);
   } else {
       rt_snprintf(cmd, sizeof(cmd), "ACK:ID");
   }
   for (int i = 0; i < 2; i++) {
       uart5_send_cmd(cmd);
       rt_thread_mdelay(10);
   }
   LOG_I("[UART5] -> %s (Sent 2 times)\r\n", cmd);
}

void openmv_send_digit_id_ack(void) {
   char cmd[48];

   if (digit_req_id_pending_seq != 0u) {
       openmv_format_ack_cmd(cmd, sizeof(cmd), digit_req_id_pending_seq);
   } else {
       rt_snprintf(cmd, sizeof(cmd), "ACK:ID");
   }
   for (int i = 0; i < 2; i++) {
       uart4_send_cmd(cmd);
       rt_thread_mdelay(10);
   }
   LOG_I("[UART4] -> %s (Sent 2 times)\r\n", cmd);
}

extern void semantic_preview_map_openmv(const char* map_16x12);
extern void semantic_solve_openmv_path(const char* map_16x12);
extern void semantic_preview_map_openmv_wifi(const char* map_16x12);
extern void semantic_update_map_cache(const char* map_data);
extern void semantic_init_solver_position_from_map(const char* map_data);
extern int semantic_reanchor_map_player_from_abs_grid(int row_g0, int col_g0);
extern int semantic_auto_solve_is_enabled(void);
extern int semantic_manual_is_enabled(void);
extern void semantic_manual_on_wait_map(void);
extern void semantic_manual_on_map_ready(void);

//================================================= UART4 接收相关
uint8 openart4_rx_buffer;                         // 串口接收单字节缓冲
lpuart_transfer_t openart4_receivexfer;
lpuart_handle_t openart4_g_lpuartHandle;
#define UART4_RX_BUF_SIZE 96          // 单行最大长度，需覆盖带 seq 的新协议回包
#define UART4_RX_MSG_QUEUE_SIZE 8     // UART4 逐行消息队列深度
static char uart4_rx_line_buf[UART4_RX_BUF_SIZE];
static volatile uint16_t uart4_rx_line_len = 0;
static volatile uint8_t uart4_rx_line_overflow = 0;
static volatile uint32_t uart4_hw_overrun_count = 0u;
static char uart4_msg_queue[UART4_RX_MSG_QUEUE_SIZE][UART4_RX_BUF_SIZE];
static volatile uint8_t uart4_msg_queue_write_index = 0;
static volatile uint8_t uart4_msg_queue_read_index = 0;
static volatile uint8_t uart4_msg_queue_count = 0;
static volatile uint32_t uart4_msg_queue_drop_count = 0;
volatile uint8 uart4_data_reflash = 0;
uint8 rx4_byte;


static bool uart4_pop_line(char *out, size_t out_size)
{
   bool has_line = false;
   rt_base_t level;

   if (out == RT_NULL || out_size == 0u) {
       return false;
   }

   level = rt_hw_interrupt_disable();
   if (uart4_msg_queue_count > 0u) {
       strncpy(out, uart4_msg_queue[uart4_msg_queue_read_index], out_size - 1u);
       out[out_size - 1u] = '\0';
       uart4_msg_queue_read_index++;
       if (uart4_msg_queue_read_index >= UART4_RX_MSG_QUEUE_SIZE) {
           uart4_msg_queue_read_index = 0;
       }
       uart4_msg_queue_count--;
       has_line = true;
   }
   rt_hw_interrupt_enable(level);
   return has_line;
}

static int uart4_extract_crc_body(const char *line, char *body, size_t body_size)
{
   const char *last_colon;
   size_t body_len;
   uint8_t local_crc = 0u;
   int rx_crc = 0;

   if (line == RT_NULL || body == RT_NULL || body_size == 0u) {
       return 0;
   }

   body[0] = '\0';
   last_colon = strrchr(line, ':');
   if (last_colon != RT_NULL &&
       strlen(last_colon + 1) == 2u &&
       isxdigit((unsigned char)last_colon[1]) &&
       isxdigit((unsigned char)last_colon[2])) {
       body_len = (size_t)(last_colon - line);
       if (body_len >= body_size) {
           body_len = body_size - 1u;
       }
       memcpy(body, line, body_len);
       body[body_len] = '\0';
       local_crc = crc8((const uint8_t *)body, (uint16_t)strlen(body));
       sscanf(last_colon + 1, "%02X", &rx_crc);
       if (local_crc != (uint8_t)rx_crc) {
           LOG_I("[UART4] CRC Error: rx=%02X, local=%02X body=%s\r\n",
                      rx_crc, local_crc, body);
           return 0;
       }
       return 1;
   }

   strncpy(body, line, body_size - 1u);
   body[body_size - 1u] = '\0';
   return 1;
}

//========== UART4 数字识别通道：解析 RES:ID（仅接受 0-9, N）==========
static void openmv_handle_uart4_line(const char *uart4_line)
{
   char body[UART4_RX_BUF_SIZE];

   if (uart4_line == RT_NULL || uart4_line[0] == '\0') {
       return;
   }

#if PHOTO_RELAY_ENABLED
   if (strncmp(uart4_line, "photo_ok", 8) == 0) {
       const char *photo_ok = "photo_ok\r\n";
       wifi_spi_queue_datagram((const uint8 *)photo_ok, (uint16)strlen(photo_ok));
       return;
   }
#endif

   if (!uart4_extract_crc_body(uart4_line, body, sizeof(body))) {
       return;
   }

   if (strncmp(body, "RES:ID:", 7) == 0) {
       const char *payload = body + 7;
       char id = '\0';
       unsigned long req_seq = 0ul;
       unsigned long model_seq = 0ul;

       if (strcmp(payload, "NONE") == 0) {
           return;
       }

       if (sscanf(payload, "%c:%lu:%lu", &id, &req_seq, &model_seq) < 1) {
           LOG_I("[UART4] RES parse failed: %s\r\n", body);
           return;
       }

       if (digit_req_id_target == 0u) {
           LOG_I("[UART4] RES ignored without pending digit request: %s\r\n", body);
           return;
       }
       if (req_seq != 0ul && req_seq != digit_req_id_pending_seq) {
           LOG_I("[UART4] RES ignored stale req seq=%lu expect=%lu\r\n",
                      req_seq, (unsigned long)digit_req_id_pending_seq);
           return;
       }

       if (id >= '0' && id <= '9') {
           LOG_I("[UART4] RES:ID -> '%c' (数字) req=%lu\r\n", id, req_seq);
           openmv_identification_flow_append((char[]){id, '\0'});
           buzzer_alarm_display_record_identification(BUZZ_ALARM_DISPLAY_EVENT_DIGIT_ID, id);
           semantic_notify_identification(id);
           digit_identification_snapshot_commit(id);
#if OPENART_ACK_ENABLED
           openmv_send_digit_id_ack();
#endif

           digit_req_id_target = 0;
           digit_last_req_send_time = 0;
           digit_req_id_pending_seq = 0;
       } else if (id == 'N') {
           LOG_I("[UART4] RES:ID -> 'N' (数字侧负样本) req=%lu\r\n", req_seq);
           digit_identification_snapshot_commit(id);
#if OPENART_ACK_ENABLED
           openmv_send_digit_id_ack();
#endif

           digit_req_id_target = 0;
           digit_last_req_send_time = 0;
           digit_req_id_pending_seq = 0;
       } else {
           LOG_I("[UART4] RES:ID ignored unsupported id '%c' (digit channel)\r\n",
                      (id >= 32 && id < 127) ? id : '?');
       }
   } else if (strncmp(body, "FPS:", 4) == 0) {
       float fps = 0.0f;
       if (sscanf(body + 4, "%f", &fps) == 1) {
           openmv_digit_fps = fps;
       }
   }
}

//================================================= UART5 接收相关（物体识别通道）
uint8 openart5_rx_buffer;
lpuart_transfer_t openart5_receivexfer;
lpuart_handle_t openart5_g_lpuartHandle;
#define UART5_RX_BUF_SIZE 96
#define UART5_RX_MSG_QUEUE_SIZE 8
static char uart5_rx_line_buf[UART5_RX_BUF_SIZE];
static volatile uint16_t uart5_rx_line_len = 0;
static volatile uint8_t uart5_rx_line_overflow = 0;
static volatile uint32_t uart5_hw_overrun_count = 0u;
static char uart5_msg_queue[UART5_RX_MSG_QUEUE_SIZE][UART5_RX_BUF_SIZE];
static volatile uint8_t uart5_msg_queue_write_index = 0;
static volatile uint8_t uart5_msg_queue_read_index = 0;
static volatile uint8_t uart5_msg_queue_count = 0;
static volatile uint32_t uart5_msg_queue_drop_count = 0;
volatile uint8 uart5_data_reflash = 0;
uint8 rx5_byte;

static bool uart5_pop_line(char *out, size_t out_size)
{
   bool has_line = false;
   rt_base_t level;

   if (out == RT_NULL || out_size == 0u) {
       return false;
   }

   level = rt_hw_interrupt_disable();
   if (uart5_msg_queue_count > 0u) {
       strncpy(out, uart5_msg_queue[uart5_msg_queue_read_index], out_size - 1u);
       out[out_size - 1u] = '\0';
       uart5_msg_queue_read_index++;
       if (uart5_msg_queue_read_index >= UART5_RX_MSG_QUEUE_SIZE) {
           uart5_msg_queue_read_index = 0;
       }
       uart5_msg_queue_count--;
       has_line = true;
   }
   rt_hw_interrupt_enable(level);
   return has_line;
}

static int uart5_extract_crc_body(const char *line, char *body, size_t body_size)
{
   const char *last_colon;
   size_t body_len;
   uint8_t local_crc = 0u;
   int rx_crc = 0;

   if (line == RT_NULL || body == RT_NULL || body_size == 0u) {
       return 0;
   }

   body[0] = '\0';
   last_colon = strrchr(line, ':');
   if (last_colon != RT_NULL &&
       strlen(last_colon + 1) == 2u &&
       isxdigit((unsigned char)last_colon[1]) &&
       isxdigit((unsigned char)last_colon[2])) {
       body_len = (size_t)(last_colon - line);
       if (body_len >= body_size) {
           body_len = body_size - 1u;
       }
       memcpy(body, line, body_len);
       body[body_len] = '\0';
       local_crc = crc8((const uint8_t *)body, (uint16_t)strlen(body));
       sscanf(last_colon + 1, "%02X", &rx_crc);
       if (local_crc != (uint8_t)rx_crc) {
           LOG_I("[UART5] CRC Error: rx=%02X, local=%02X body=%s\r\n",
                      rx_crc, local_crc, body);
           return 0;
       }
       return 1;
   }

   strncpy(body, line, body_size - 1u);
   body[body_size - 1u] = '\0';
   return 1;
}

//========== UART5 物体识别通道：解析 RES:ID（仅接受 A-J, N）==========
static void openmv_handle_uart5_line(const char *uart5_line)
{
   char body[UART5_RX_BUF_SIZE];

   if (uart5_line == RT_NULL || uart5_line[0] == '\0') {
       return;
   }

   if (!uart5_extract_crc_body(uart5_line, body, sizeof(body))) {
       return;
   }

   if (strncmp(body, "RES:ID:", 7) == 0) {
       const char *payload = body + 7;
       char id = '\0';
       unsigned long req_seq = 0ul;
       unsigned long model_seq = 0ul;

       if (strcmp(payload, "NONE") == 0) {
           return;
       }

       if (sscanf(payload, "%c:%lu:%lu", &id, &req_seq, &model_seq) < 1) {
           LOG_I("[UART5] RES parse failed: %s\r\n", body);
           return;
       }

       if (object_req_id_target == 0u) {
           LOG_I("[UART5] RES ignored without pending object request: %s\r\n", body);
           return;
       }
       if (req_seq != 0ul && req_seq != object_req_id_pending_seq) {
           LOG_I("[UART5] RES ignored stale req seq=%lu expect=%lu\r\n",
                      req_seq, (unsigned long)object_req_id_pending_seq);
           return;
       }

       if (id >= 'A' && id <= 'J') {
           LOG_I("[UART5] RES:ID -> '%c' (物体) req=%lu\r\n", id, req_seq);
           openmv_identification_flow_append((char[]){id, '\0'});
           buzzer_alarm_display_record_identification(BUZZ_ALARM_DISPLAY_EVENT_OBJECT_ID, id);
           semantic_notify_identification(id);
           object_identification_snapshot_commit(id);
#if OPENART_ACK_ENABLED
           openmv_send_object_id_ack();
#endif

           object_req_id_target = 0;
           object_last_req_send_time = 0;
           object_req_id_pending_seq = 0;
       } else if (id == 'N') {
           LOG_I("[UART5] RES:ID -> 'N' (物体侧负样本) req=%lu\r\n", req_seq);
           semantic_notify_identification(id);
           object_identification_snapshot_commit(id);
#if OPENART_ACK_ENABLED
           openmv_send_object_id_ack();
#endif

           object_req_id_target = 0;
           object_last_req_send_time = 0;
           object_req_id_pending_seq = 0;
       } else {
           LOG_I("[UART5] RES:ID ignored unsupported id '%c' (object channel)\r\n",
                      (id >= 32 && id < 127) ? id : '?');
       }
   } else if (strncmp(body, "FPS:", 4) == 0) {
       float fps = 0.0f;
       if (sscanf(body + 4, "%f", &fps) == 1) {
           openmv_object_fps = fps;
       }
   }
}

//================================================= UART1 接收相关（备用通道）
//uint8 openart1_rx_buffer;                          // 单字节缓冲
//lpuart_transfer_t openart1_receivexfer;
//lpuart_handle_t openart1_g_lpuartHandle;
//#define UART1_RX_BUF_SIZE 64  // 接收缓冲区大小
//uint8 uart1_rx_buf[UART1_RX_BUF_SIZE];  // 接收缓冲区
//uint16_t uart1_rx_index = 0;          // 写入位置索引
//volatile bool data1_ready = false;     // 接收完成标志
//uint8 rx1_byte;
//================================================ UART8 接收相关（地图数据通道）
uint8 openart8_rx_buffer;                         // 单字节缓冲
lpuart_transfer_t openart8_receivexfer;
lpuart_handle_t openart8_g_lpuartHandle;
#define UART8_RX_BUF_SIZE 512  // 接收缓冲区大小（模型数据较长）
uint8 uart8_rx_buf[UART8_RX_BUF_SIZE];  // 接收缓冲区
volatile uint16_t uart8_rx_index = 0;          // 写入位置索引（Write Index）
volatile uint16_t uart8_rx_read_index = 0;     // 读取位置索引（Read Index）
volatile uint8_t  g_uart8_ring_overflow_flag = 0u;  /* 码 8: ISR 检测到环形溢出时置位, omvmap 消费 */
static volatile uint8_t s_uart8_hw_overrun_flag = 0u;
static volatile uint32_t s_uart8_hw_overrun_count = 0u;
static volatile uint32_t s_uart8_ring_overflow_count = 0u;
static volatile uint32_t s_uart8_rx_byte_count = 0u;
static volatile uint32_t s_uart8_last_rx_tick = 0u;
static volatile uint8_t s_uart8_drop_until_newline = 0u;
volatile bool data8_ready = false;     // 接收完成标志
uint8 rx8_byte;

// OpenMV 接收相关变量
volatile bool openmv_map_ready = false;
static volatile bool openmv_map_busy = false;
char openmv_map_buf[256];
char openmv_last_map[256];
volatile bool openmv_last_valid = false;

volatile uint8_t req_map_target = 0;          // 是否处于请求地图结果状态
volatile uint32_t last_req_map_send_time = 0;   // 上次发送 REQ:MAP 的时间
volatile uint8_t g_first_map_request = 1;       // 启动后第一关发车=1: 跳过 REMAP 直接拿摄像头已识别缓存; 之后=0

/**
* @brief 发送请求获取地图结果
* @note  启动请求后，由后台线程持续重发，直到收到稳定真实地图并完成 OK:MAP 握手
*/
void openmv_request_map(void) {
   req_map_target = 1;
   last_req_map_send_time = 0; // 立即触发第一次发送
   openmv_last_valid = false;  // 重置校验状态
}

/**
* @brief 发送重新寻图指令
* @note  发送 $REMAP$\n 给视觉端，使其强制回到 STATE_FIND_MAP 重新扫图
*/
void openmv_send_remap(void) {
   if (g_first_map_request) {
       return;   // 第一关: 不发 $REMAP$, 保摄像头 committed_map 缓存 (g_first 在 OK:MAP 后清)
   }
   int i;
   for (i = 0; i < 3; i++) {
       (void)openmv_uart8_send("$REMAP$\n");
       rt_thread_mdelay(10);
   }
   LOG_I("[UART8] -> $REMAP$ (x3)\n");
}

static void openmv_send_find_map_mode_command(const char* mode_name)
{
   char command[48];

   if (mode_name == RT_NULL || mode_name[0] == '\0') {
       return;
   }
   rt_snprintf(command, sizeof(command), "MODE:%s\n", mode_name);
   (void)openmv_uart8_send(command);
   LOG_I("[UART8] -> MODE:%s\n", mode_name);
}

static void openmv_set_find_map_mode_startzone(void)
{
   openmv_send_find_map_mode_command("STARTZONE");
}

static void openmv_set_find_map_mode_normal(void)
{
   openmv_send_find_map_mode_command("NORMAL_FINDMAP");
}

float openmv_abs_row = 0.0f;
float openmv_abs_col = 0.0f;
int openmv_abs_car_row = -1;
int openmv_abs_car_col = -1;
volatile uint32_t openmv_abs_update_seq = 0;
volatile uint32_t openmv_abs_update_tick_ms = 0;
volatile uint8_t openmv_car_status_flags = 0;
volatile uint32_t openmv_car_status_update_tick_ms = 0;
static volatile uint32_t openmv_abs_debug_seq = 0;
static volatile uint32_t openmv_abs_debug_tick_ms = 0;
static volatile uint16_t openmv_abs_debug_parse_fail_count = 0;
static volatile uint8_t openmv_abs_debug_valid = 0;
static volatile uint8_t openmv_abs_debug_parse_ok = 0;
static float openmv_abs_debug_row = 0.0f;
static float openmv_abs_debug_col = 0.0f;
static int openmv_abs_debug_car_row = -1;
static int openmv_abs_debug_car_col = -1;
static char openmv_abs_debug_raw_line[OPENMV_ABS_DEBUG_RAW_LEN];

// 地图端 FPS（UART8 通道，由 OpenART 周期性上报）
static volatile float openmv_map_fps = 0.0f;
#if OPENART_FINDMAP_FPS_ENABLED
// 地图端 FIND_MAP 识别帧率（UART8 通道, "MFPS:<fps>" 报文; OpenART 找图阶段
// 完整识别管线的吞吐帧率, 角点来源不限与正式使用一致。双端宏: 本宏 +
// OpenART 端 ENABLE_FINDMAP_FPS_UART）
static volatile float openmv_findmap_fps = 0.0f;
static volatile uint32_t openmv_findmap_fps_tick_ms = 0u;
static volatile uint8_t openmv_findmap_fps_valid = 0u;
static volatile uint32_t openmv_findmap_fps_report_count = 0u;
#endif
#if OPENART_RECHECK_FPS_ENABLED
static volatile float openmv_recheck_fps = 0.0f;
static volatile uint32_t openmv_recheck_fps_tick_ms = 0u;
static volatile uint8_t openmv_recheck_fps_valid = 0u;
static volatile uint32_t openmv_recheck_fps_report_count = 0u;
#endif
#if OPENART_RECHECK_PIPELINE_ENABLED
static OpenmvRecheckSnapshot openmv_recheck_latest;
#endif
static volatile uint32_t openmv_abs_diag_update_tick_ms = 0u;
static volatile uint32_t openmv_abs_break_last_tick_ms = 0u;

typedef struct
{
   buzzer_visual_fail_source_t source;
   uint32_t trigger_tick_ms;
   uint32_t abs_seq;
   uint32_t abs_age_ms;
   uint32_t uart8_rx_bytes;
   uint32_t uart8_byte_age_ms;
   uint32_t uart8_hw_overrun_count;
   uint32_t uart8_ring_overflow_count;
   uint32_t abs_break_count;
   uint32_t abs_break_age_ms;
   uint32_t cstat_age_ms;
   uint32_t adiag_age_ms;
   uint16_t parse_fail_count;
   uint16_t cstat_streak;
   uint16_t adiag_streak;
   uint8_t cstat_flags;
   uint8_t adiag_reason;
   int8_t abs_break_reason;
} OpenmvVisualFaultContext;

static volatile OpenmvVisualFaultContext s_visual_fault_context = {0};

#define OPENMV_MAP_ROWS                  (12)
#define OPENMV_MAP_COLS                  (16)

typedef struct
{
   /* OpenART main.py emits two decimal places. Keep these as continuous
    * 1-based grid-center coordinates; derived car_row/car_col must not
    * quantize or overwrite them. The float parser also accepts the previous
    * compact 1dp main.py payload. */
   float abs_row;
   float abs_col;
} OpenmvAbsParsedPacket;

static int openmv_parse_crc8_hex_byte(const char *text, uint8_t *out_crc)
{
   unsigned int value = 0u;

   if (text == RT_NULL || out_crc == RT_NULL || text[0] == '\0' || text[1] == '\0') {
       return 0;
   }
   if (!isxdigit((unsigned char)text[0]) ||
       !isxdigit((unsigned char)text[1]) ||
       text[2] != '\0') {
       return 0;
   }

   if (sscanf(text, "%2x", &value) != 1) {
       return 0;
   }

   *out_crc = (uint8_t)value;
   return 1;
}

static int openmv_abs_coordinate_to_grid(float coordinate, int grid_count)
{
   int index = (int)(coordinate - 0.5f);

   if (index < 0) {
       return 0;
   }
   if (index >= grid_count) {
       return grid_count - 1;
   }
   return index;
}

static int openmv_parse_abs_packet(const char *line,
                                  OpenmvAbsParsedPacket *packet,
                                  const char **fail_reason)
{
   char body_buf[48];
   const char *crc_tag = RT_NULL;
   size_t body_len = 0u;
   uint8_t expect_crc = 0u;
   uint8_t calc_crc = 0u;
   char trailing = '\0';

   if (fail_reason != RT_NULL) {
       *fail_reason = "invalid_arg";
   }
   if (line == RT_NULL || packet == RT_NULL) {
       return 0;
   }

   memset(packet, 0, sizeof(*packet));

   crc_tag = strstr(line, ";CRC:");
   if (crc_tag == RT_NULL) {
       if (fail_reason != RT_NULL) {
           *fail_reason = "missing_crc";
       }
       return 0;
   }
   if (!openmv_parse_crc8_hex_byte(crc_tag + 5, &expect_crc)) {
       if (fail_reason != RT_NULL) {
           *fail_reason = "bad_crc";
       }
       return 0;
   }

   body_len = (size_t)(crc_tag - line);
   calc_crc = crc8((const uint8_t *)line, (uint16_t)body_len);
   if (calc_crc != expect_crc) {
       if (fail_reason != RT_NULL) {
           *fail_reason = "crc_mismatch";
       }
       return 0;
   }

   if (body_len == 0u || body_len >= sizeof(body_buf)) {
       if (fail_reason != RT_NULL) {
           *fail_reason = "body_too_long";
       }
       return 0;
   }

   memcpy(body_buf, line, body_len);
   body_buf[body_len] = '\0';

   /* Formal payload: ABS:<row>,<col>. %f intentionally accepts both the
    * current 2dp producer and the previous compact 1dp main.py payload. */
   if (strncmp(body_buf, "ABS:", 4) != 0 ||
       sscanf(body_buf + 4, "%f,%f%c", &packet->abs_row, &packet->abs_col, &trailing) != 2) {
       if (fail_reason != RT_NULL) {
           *fail_reason = "bad_abs";
       }
       return 0;
   }

   if (isnan(packet->abs_row) || isinf(packet->abs_row) ||
       isnan(packet->abs_col) || isinf(packet->abs_col) ||
       packet->abs_row < 0.5f || packet->abs_row > (float)OPENMV_MAP_ROWS + 0.5f ||
       packet->abs_col < 0.5f || packet->abs_col > (float)OPENMV_MAP_COLS + 0.5f) {
       if (fail_reason != RT_NULL) {
           *fail_reason = "invalid_abs";
       }
       return 0;
   }

   if (fail_reason != RT_NULL) {
       *fail_reason = "ok";
   }
   return 1;
}


// 接收行缓冲区
static char rx8_line_buf[512];
static uint16_t rx8_line_pos = 0;
static uint8_t rx8_line_discard = 0u;

typedef enum {
   UART8_POP_EMPTY = 0,
   UART8_POP_BYTE,
   UART8_POP_OVERFLOW_RECOVERED
} Uart8PopResult;

static Uart8PopResult uart8_pop_byte_or_recover(uint8 *byte_out)
{
   rt_base_t level;

   if (byte_out == RT_NULL) {
       return UART8_POP_EMPTY;
   }

   level = rt_hw_interrupt_disable();
   if (g_uart8_ring_overflow_flag != 0u || s_uart8_hw_overrun_flag != 0u) {
       uint8_t had_hw_overrun = s_uart8_hw_overrun_flag;

       g_uart8_ring_overflow_flag = 0u;
       s_uart8_hw_overrun_flag = 0u;
       uart8_rx_read_index = uart8_rx_index;
       rt_hw_interrupt_enable(level);

       rx8_line_pos = 0u;
       rx8_line_discard = 0u;
       openmv_abs_gone_stale = 1u;
       buzzer_set_system_fault(BUZZ_SYSTEM_FAULT_UART8_OVERRUN);
       LOG_I("[UART8] %s overrun recovered: backlog flushed, boundary_resync=%u, code 8\r\n",
                  had_hw_overrun ? "hardware" : "ring",
                  (unsigned int)s_uart8_drop_until_newline);
       return UART8_POP_OVERFLOW_RECOVERED;
   }

   if (uart8_rx_read_index == uart8_rx_index) {
       rt_hw_interrupt_enable(level);
       return UART8_POP_EMPTY;
   }

   *byte_out = uart8_rx_buf[uart8_rx_read_index];
   uart8_rx_read_index++;
   if (uart8_rx_read_index >= UART8_RX_BUF_SIZE) {
       uart8_rx_read_index = 0u;
   }
   rt_hw_interrupt_enable(level);
   return UART8_POP_BYTE;
}

static void openmv_abs_debug_store_line(const char *line,
                                       uint8_t parse_ok,
                                       float abs_row,
                                       float abs_col,
                                       int car_r,
                                       int car_c)
{
   size_t i = 0;

   openmv_abs_debug_seq++;
   openmv_abs_debug_tick_ms = rt_tick_get();
   openmv_abs_debug_valid = 1u;
   openmv_abs_debug_parse_ok = parse_ok;
   if (!parse_ok && openmv_abs_debug_parse_fail_count < 0xFFFFu) {
       openmv_abs_debug_parse_fail_count++;
   }

   for (i = 0; i < (OPENMV_ABS_DEBUG_RAW_LEN - 1u) && line[i] != '\0'; ++i) {
       openmv_abs_debug_raw_line[i] = line[i];
   }
   openmv_abs_debug_raw_line[i] = '\0';

   if (parse_ok) {
       openmv_abs_debug_row = abs_row;
       openmv_abs_debug_col = abs_col;
       openmv_abs_debug_car_row = car_r;
       openmv_abs_debug_car_col = car_c;
   }

   openmv_abs_debug_seq++;
}

int openmv_abs_committed_snapshot_read(OpenmvAbsCommittedSnapshot *snapshot)
{
   uint32_t seq_begin = 0u;
   uint32_t seq_end = 0u;

   if (snapshot == RT_NULL) {
       return 0;
   }

   if (openmv_abs_gone_stale != 0u) {
       return 0;
   }

   seq_begin = openmv_abs_update_seq;
   if (seq_begin == 0u || (seq_begin & 0x1u) != 0u) {
       return 0;
   }

   snapshot->seq = seq_begin;
   snapshot->tick_ms = openmv_abs_update_tick_ms;
   snapshot->valid = 1u;
   snapshot->abs_row = openmv_abs_row;
   snapshot->abs_col = openmv_abs_col;
   snapshot->car_row = openmv_abs_car_row;
   snapshot->car_col = openmv_abs_car_col;

   seq_end = openmv_abs_update_seq;
   if (seq_begin != seq_end || (seq_end & 0x1u) != 0u) {
       return 0;
   }

   snapshot->seq = seq_end;
   return 1;
}

int openmv_abs_debug_snapshot_read(OpenmvAbsDebugSnapshot *snapshot)
{
   uint32_t seq_begin = 0u;
   uint32_t seq_end = 0u;

   if (snapshot == RT_NULL) {
       return 0;
   }

   if (openmv_abs_gone_stale != 0u) {
       return 0;
   }

   seq_begin = openmv_abs_debug_seq;
   if (seq_begin == 0u || (seq_begin & 0x1u) != 0u) {
       return 0;
   }

   snapshot->seq = seq_begin;
   snapshot->tick_ms = openmv_abs_debug_tick_ms;
   snapshot->parse_fail_count = openmv_abs_debug_parse_fail_count;
   snapshot->valid = openmv_abs_debug_valid;
   snapshot->parse_ok = openmv_abs_debug_parse_ok;
   snapshot->abs_row = openmv_abs_debug_row;
   snapshot->abs_col = openmv_abs_debug_col;
   snapshot->car_row = openmv_abs_debug_car_row;
   snapshot->car_col = openmv_abs_debug_car_col;
   strncpy(snapshot->raw_line, openmv_abs_debug_raw_line, OPENMV_ABS_DEBUG_RAW_LEN - 1);
   snapshot->raw_line[OPENMV_ABS_DEBUG_RAW_LEN - 1] = '\0';

   seq_end = openmv_abs_debug_seq;
   if (seq_begin != seq_end || (seq_end & 0x1u) != 0u) {
       return 0;
   }

   snapshot->seq = seq_end;
   return 1;
}

static void object_identification_snapshot_commit(char id)
{
   openmv_object_ident_update_seq++;
   openmv_object_ident_update_tick_ms = rt_tick_get();
   openmv_object_ident_valid = 1u;
   openmv_object_ident_id = id;
   openmv_object_ident_update_seq++;
}

static void object_identification_snapshot_invalidate(void)
{
   openmv_object_ident_update_seq++;
   openmv_object_ident_update_tick_ms = rt_tick_get();
   openmv_object_ident_valid = 0u;
   openmv_object_ident_id = '\0';
   openmv_object_ident_update_seq++;
}

int openmv_object_identification_snapshot_read(OpenmvIdentificationSnapshot *snapshot)
{
   uint32_t seq_begin = 0u;
   uint32_t seq_end = 0u;

   if (snapshot == RT_NULL) {
       return 0;
   }

   seq_begin = openmv_object_ident_update_seq;
   if (seq_begin == 0u || (seq_begin & 0x1u) != 0u) {
       return 0;
   }

   snapshot->seq = seq_begin;
   snapshot->tick_ms = openmv_object_ident_update_tick_ms;
   snapshot->valid = openmv_object_ident_valid;
   snapshot->id = openmv_object_ident_id;

   seq_end = openmv_object_ident_update_seq;
   if (seq_begin != seq_end || (seq_end & 0x1u) != 0u) {
       return 0;
   }

   snapshot->seq = seq_end;
   return snapshot->valid ? 1 : 0;
}

static void digit_identification_snapshot_commit(char id)
{
   openmv_digit_ident_update_seq++;
   openmv_digit_ident_update_tick_ms = rt_tick_get();
   openmv_digit_ident_valid = 1u;
   openmv_digit_ident_id = id;
   openmv_digit_ident_update_seq++;
}

static void digit_identification_snapshot_invalidate(void)
{
   openmv_digit_ident_update_seq++;
   openmv_digit_ident_update_tick_ms = rt_tick_get();
   openmv_digit_ident_valid = 0u;
   openmv_digit_ident_id = '\0';
   openmv_digit_ident_update_seq++;
}

int openmv_digit_identification_snapshot_read(OpenmvIdentificationSnapshot *snapshot)
{
   uint32_t seq_begin = 0u;
   uint32_t seq_end = 0u;

   if (snapshot == RT_NULL) {
       return 0;
   }

   seq_begin = openmv_digit_ident_update_seq;
   if (seq_begin == 0u || (seq_begin & 0x1u) != 0u) {
       return 0;
   }

   snapshot->seq = seq_begin;
   snapshot->tick_ms = openmv_digit_ident_update_tick_ms;
   snapshot->valid = openmv_digit_ident_valid;
   snapshot->id = openmv_digit_ident_id;

   seq_end = openmv_digit_ident_update_seq;
   if (seq_begin != seq_end || (seq_end & 0x1u) != 0u) {
       return 0;
   }

   snapshot->seq = seq_end;
   return snapshot->valid ? 1 : 0;
}

float openmv_digit_fps_get(void)
{
   float fps;
   rt_base_t level;

   level = rt_hw_interrupt_disable();
   fps = openmv_digit_fps;
   rt_hw_interrupt_enable(level);
   return fps;
}

float openmv_object_fps_get(void)
{
   float fps;
   rt_base_t level;

   level = rt_hw_interrupt_disable();
   fps = openmv_object_fps;
   rt_hw_interrupt_enable(level);
   return fps;
}

float openmv_map_fps_get(void)
{
   float fps;
   rt_base_t level;

   level = rt_hw_interrupt_disable();
   fps = openmv_map_fps;
   rt_hw_interrupt_enable(level);
   return fps;
}

#if OPENART_FINDMAP_FPS_ENABLED
uint8_t openmv_findmap_fps_get(float *fps, uint32_t *age_ms, uint32_t *report_count)
{
   rt_base_t level;
   uint8_t valid;

   if (fps != RT_NULL) {
       *fps = 0.0f;
   }
   if (age_ms != RT_NULL) {
       *age_ms = 0u;
   }
   if (report_count != RT_NULL) {
       *report_count = 0u;
   }

   level = rt_hw_interrupt_disable();
   valid = openmv_findmap_fps_valid;
   if (valid) {
       if (fps != RT_NULL) {
           *fps = openmv_findmap_fps;
       }
       if (age_ms != RT_NULL) {
           *age_ms = rt_tick_get() - openmv_findmap_fps_tick_ms;
       }
       if (report_count != RT_NULL) {
           *report_count = openmv_findmap_fps_report_count;
       }
   }
   rt_hw_interrupt_enable(level);
   return valid;
}
#endif

#if OPENART_RECHECK_FPS_ENABLED
uint8_t openmv_recheck_fps_get(float *fps, uint32_t *age_ms, uint32_t *report_count)
{
   rt_base_t level;
   uint8_t valid;

   if (fps != RT_NULL) {
       *fps = 0.0f;
   }
   if (age_ms != RT_NULL) {
       *age_ms = 0u;
   }
   if (report_count != RT_NULL) {
       *report_count = 0u;
   }

   level = rt_hw_interrupt_disable();
   valid = openmv_recheck_fps_valid;
   if (valid) {
       if (fps != RT_NULL) {
           *fps = openmv_recheck_fps;
       }
       if (age_ms != RT_NULL) {
           *age_ms = rt_tick_get() - openmv_recheck_fps_tick_ms;
       }
       if (report_count != RT_NULL) {
           *report_count = openmv_recheck_fps_report_count;
       }
   }
   rt_hw_interrupt_enable(level);
   return valid;
}
#endif

#if OPENART_RECHECK_PIPELINE_ENABLED
static int openmv_recheck_coord_in_range(float row, float col)
{
   return (!isnan(row) && !isinf(row) && !isnan(col) && !isinf(col) &&
           row >= 0.5f && row <= (float)OPENMV_MAP_ROWS + 0.5f &&
           col >= 0.5f && col <= (float)OPENMV_MAP_COLS + 0.5f);
}

static int openmv_parse_recheck_packet(const char *line, OpenmvRecheckSnapshot *out)
{
   const char *crc_tag;
   size_t body_len;
   uint8_t expect_crc;
   uint8_t calc_crc;
   char body_buf[160];
   char *cursor;
   char *token;
   OpenmvRecheckSnapshot parsed;

   if (line == RT_NULL || out == RT_NULL) {
       return 0;
   }

   crc_tag = strstr(line, ";CRC:");
   if (crc_tag == RT_NULL) {
       return 0;
   }
   if (!openmv_parse_crc8_hex_byte(crc_tag + 5, &expect_crc)) {
       return 0;
   }

   body_len = (size_t)(crc_tag - line);
   calc_crc = crc8((const uint8_t *)line, (uint16_t)body_len);
   if (calc_crc != expect_crc) {
       return 0;
   }
   if (body_len < 5u || body_len >= sizeof(body_buf)) {
       return 0;
   }
   if (strncmp(line, "RCHK:", 5) != 0) {
       return 0;
   }

   memcpy(body_buf, line, body_len);
   body_buf[body_len] = '\0';
   memset(&parsed, 0, sizeof(parsed));

   cursor = body_buf + 5;
   while (cursor != RT_NULL && *cursor != '\0') {
       float row = 0.0f;
       float col = 0.0f;
       char kind;

       token = cursor;
       cursor = strchr(cursor, ';');
       if (cursor != RT_NULL) {
           *cursor = '\0';
           cursor++;
       }
       if (token[0] == '\0') {
           continue;
       }
       kind = token[0];
       if (token[1] != ':' ||
           sscanf(token + 2, "%f,%f", &row, &col) != 2 ||
           !openmv_recheck_coord_in_range(row, col)) {
           return 0;
       }
       if (kind == 'C') {
           if (parsed.car_valid) {
               return 0;
           }
           parsed.car_valid = 1u;
           parsed.car_row = row;
           parsed.car_col = col;
           parsed.car_grid_row = openmv_abs_coordinate_to_grid(row, OPENMV_MAP_ROWS);
           parsed.car_grid_col = openmv_abs_coordinate_to_grid(col, OPENMV_MAP_COLS);
       } else if (kind == 'B') {
           if (parsed.box_count >= OPENMV_RECHECK_MAX_BOX) {
               continue;
           }
           parsed.box_row[parsed.box_count] = row;
           parsed.box_col[parsed.box_count] = col;
           parsed.box_grid_row[parsed.box_count] = openmv_abs_coordinate_to_grid(row, OPENMV_MAP_ROWS);
           parsed.box_grid_col[parsed.box_count] = openmv_abs_coordinate_to_grid(col, OPENMV_MAP_COLS);
           parsed.box_count++;
       } else if (kind == 'T') {
           if (parsed.tnt_count >= OPENMV_RECHECK_MAX_TNT) {
               continue;
           }
           parsed.tnt_row[parsed.tnt_count] = row;
           parsed.tnt_col[parsed.tnt_count] = col;
           parsed.tnt_grid_row[parsed.tnt_count] = openmv_abs_coordinate_to_grid(row, OPENMV_MAP_ROWS);
           parsed.tnt_grid_col[parsed.tnt_count] = openmv_abs_coordinate_to_grid(col, OPENMV_MAP_COLS);
           parsed.tnt_count++;
       } else {
           return 0;
       }
   }

   parsed.valid = 1u;
   *out = parsed;
   return 1;
}

uint8_t openmv_recheck_snapshot_read(OpenmvRecheckSnapshot *snapshot)
{
   rt_base_t level;

   if (snapshot == RT_NULL) {
       return 0u;
   }
   memset(snapshot, 0, sizeof(*snapshot));
   level = rt_hw_interrupt_disable();
   *snapshot = openmv_recheck_latest;
   rt_hw_interrupt_enable(level);
   return snapshot->valid;
}

void openmv_recheck_analyze(const OpenmvRecheckSnapshot *snapshot)
{
   /* 判断条件与矫正/复推机制待定; 当前只消费快照, 不改变求解/运动。 */
   (void)snapshot;
}
#endif

uint32_t openmv_abs_break_count_get(void)
{
   uint32_t count;
   rt_base_t level;

   level = rt_hw_interrupt_disable();
   count = openmv_abs_break_count;
   rt_hw_interrupt_enable(level);
   return count;
}

int8_t openmv_abs_break_last_reason_get(void)
{
   int8_t reason;
   rt_base_t level;

   level = rt_hw_interrupt_disable();
   reason = openmv_abs_break_last_reason;
   rt_hw_interrupt_enable(level);
   return reason;
}

static uint32_t openmv_event_age_ms(uint32_t now_tick, uint32_t event_tick)
{
   return (event_tick != 0u) ? omvmap_tick_age_ms(now_tick, event_tick) : 0xFFFFFFFFu;
}

void openmv_report_visual_data_fail(int source)
{
   buzzer_visual_fail_source_t typed_source = (buzzer_visual_fail_source_t)source;
   OpenmvVisualFaultContext snapshot = {0};
   uint32_t now_tick = (uint32_t)rt_tick_get();
   uint32_t abs_tick;
   uint32_t uart8_tick;
   uint32_t break_tick;
   uint32_t cstat_tick;
   uint32_t adiag_tick;
   rt_base_t level;

   if (typed_source <= BUZZ_VISUAL_FAIL_NONE ||
       typed_source >= BUZZ_VISUAL_FAIL_SOURCE_COUNT) {
       return;
   }

   level = rt_hw_interrupt_disable();
   snapshot.source = typed_source;
   snapshot.trigger_tick_ms = now_tick;
   snapshot.abs_seq = openmv_abs_update_seq;
   snapshot.uart8_rx_bytes = s_uart8_rx_byte_count;
   snapshot.uart8_hw_overrun_count = s_uart8_hw_overrun_count;
   snapshot.uart8_ring_overflow_count = s_uart8_ring_overflow_count;
   snapshot.abs_break_count = openmv_abs_break_count;
   snapshot.parse_fail_count = openmv_abs_debug_parse_fail_count;
   snapshot.cstat_streak = openmv_car_status_streak;
   snapshot.adiag_streak = openmv_abs_diag_streak;
   snapshot.cstat_flags = openmv_car_status_flags;
   snapshot.adiag_reason = openmv_abs_diag_reason;
   snapshot.abs_break_reason = openmv_abs_break_last_reason;
   abs_tick = openmv_abs_update_tick_ms;
   uart8_tick = s_uart8_last_rx_tick;
   break_tick = openmv_abs_break_last_tick_ms;
   cstat_tick = openmv_car_status_update_tick_ms;
   adiag_tick = openmv_abs_diag_update_tick_ms;
   rt_hw_interrupt_enable(level);

   snapshot.abs_age_ms = openmv_event_age_ms(now_tick, abs_tick);
   snapshot.uart8_byte_age_ms = openmv_event_age_ms(now_tick, uart8_tick);
   snapshot.abs_break_age_ms = openmv_event_age_ms(now_tick, break_tick);
   snapshot.cstat_age_ms = openmv_event_age_ms(now_tick, cstat_tick);
   snapshot.adiag_age_ms = openmv_event_age_ms(now_tick, adiag_tick);

   level = rt_hw_interrupt_disable();
   s_visual_fault_context = snapshot;
   rt_hw_interrupt_enable(level);

   /* 快照和报警先落地，日志只作为附加证据，不能成为报警前置条件。 */
   buzzer_set_visual_data_fail(typed_source);
   LOG_I("[VISFAULT] source=%u(%s) abs_seq=%lu abs_age=%lu uart8_bytes=%lu "
              "byte_age=%lu parse_fail=%u overrun=%lu/%lu break=%lu/%d(%s) break_age=%lu\r\n",
              (unsigned int)snapshot.source,
              buzzer_visual_fail_source_name(snapshot.source),
              (unsigned long)snapshot.abs_seq,
              (unsigned long)snapshot.abs_age_ms,
              (unsigned long)snapshot.uart8_rx_bytes,
              (unsigned long)snapshot.uart8_byte_age_ms,
              (unsigned int)snapshot.parse_fail_count,
              (unsigned long)snapshot.uart8_hw_overrun_count,
              (unsigned long)snapshot.uart8_ring_overflow_count,
              (unsigned long)snapshot.abs_break_count,
              (int)snapshot.abs_break_reason,
              openmv_abs_break_reason_label(snapshot.abs_break_reason),
              (unsigned long)snapshot.abs_break_age_ms);
   LOG_I("[VISFAULT] cstat=0x%02X age=%lu streak=%u adiag=%u age=%lu streak=%u\r\n",
              (unsigned int)snapshot.cstat_flags,
              (unsigned long)snapshot.cstat_age_ms,
              (unsigned int)snapshot.cstat_streak,
              (unsigned int)snapshot.adiag_reason,
              (unsigned long)snapshot.adiag_age_ms,
              (unsigned int)snapshot.adiag_streak);
}

static void openmv_feed_byte(uint8 b) {
   if (rx8_line_discard) {
       if (b == '\n' || b == '\r') {
           rx8_line_discard = 0u;
           rx8_line_pos = 0u;
       }
       return;
   }

   if (rx8_line_pos >= sizeof(rx8_line_buf) - 1) {
       // 当前行已经不完整，必须丢到换行，不能把截断后缀误当成新报文。
       rx8_line_pos = 0u;
       rx8_line_discard = 1u;
       return;
   }

   if (b == '\n' || b == '\r') {
       if (rx8_line_pos > 0) {
           rx8_line_buf[rx8_line_pos] = '\0';
           
           // 1. 处理地图数据 MAP:
           if (strncmp(rx8_line_buf, "MAP:", 4) == 0) {
               if (strncmp(rx8_line_buf, "MAP:NONE", 8) == 0) {
                   // 地图尚未稳定
               } else if (strncmp(rx8_line_buf, "MAP:NOMAP", 9) == 0) {
                   if (!openmv_map_busy) {
                       strcpy(openmv_map_buf, "NOMAP");
                       openmv_map_ready = true;
                       openmv_map_busy = true;
                       data8_ready = true;
                   }
               } else if (!openmv_map_busy) {
                   char *payload = rx8_line_buf + 4;
                   int len = strlen(payload);
                   int map_buf_idx = 0;
                   
                   // 将 12x16 的单行数据格式化为带换行符的格式
                   for (int i = 0; i < len && i < 192; i++) {
                        if (map_buf_idx < sizeof(openmv_map_buf) - 1)
                           openmv_map_buf[map_buf_idx++] = payload[i];
                        
                        // 每 16 个字符（一列）后添加换行符
                        if ((i + 1) % 16 == 0) {
                            if (map_buf_idx < sizeof(openmv_map_buf) - 1)
                               openmv_map_buf[map_buf_idx++] = '\n';
                        }
                   }
                   openmv_map_buf[map_buf_idx] = '\0';
                   
                   openmv_map_ready = true;
                   openmv_map_busy = true;
                   data8_ready = true;
               }
           } 
           // 2. 处理小车识别状态 CSTAT:
           else if (strncmp(rx8_line_buf, "CSTAT:", 6) == 0) {
               int flags = 0;
               int failure_total = -1;
               int status_streak = -1;
               int reason_count = -1;
               int parsed = sscanf(rx8_line_buf + 6,
                                   "%d;NF:%d;ST:%d;SE:%d",
                                   &flags,
                                   &failure_total,
                                   &status_streak,
                                   &reason_count);
               if (parsed >= 1) {
                   uint8_t safe_flags = (uint8_t)(flags & 0x1Fu);
                   openmv_car_status_flags = safe_flags;
                   openmv_car_status_update_tick_ms = rt_tick_get();
                   if (failure_total >= 0) {
                       openmv_car_status_failure_total = (uint16_t)failure_total;
                   }
                   if (status_streak >= 0) {
                       openmv_car_status_streak = (uint16_t)status_streak;
                   }
                   if (reason_count >= 0) {
                       openmv_car_status_reason_count = (uint16_t)reason_count;
                   }
                   ipsPhone_try_show(IPS_X_LEFT, IPS_LINE19,
                                     openmv_car_status_color(safe_flags),
                                     "CSTAT:%s", openmv_car_status_label(safe_flags));
                   openmv_car_status_show_diag(safe_flags);
               }
           }
           else if (strncmp(rx8_line_buf, "ADIAG:", 6) == 0) {
               int reason = 0;
               int failure_total = -1;
               int status_streak = -1;
               int reason_count = -1;
               int parsed = sscanf(rx8_line_buf + 6,
                                   "%d;NF:%d;ST:%d;SE:%d",
                                   &reason,
                                   &failure_total,
                                   &status_streak,
                                   &reason_count);
               if (parsed >= 1) {
                   openmv_abs_diag_reason = (uint8_t)reason;
                   openmv_abs_diag_update_tick_ms = rt_tick_get();
                   if (failure_total >= 0) {
                       openmv_abs_diag_failure_total = (uint16_t)failure_total;
                   }
                   if (status_streak >= 0) {
                       openmv_abs_diag_streak = (uint16_t)status_streak;
                   }
                   if (reason_count >= 0) {
                       openmv_abs_diag_reason_count = (uint16_t)reason_count;
                   }
                   openmv_abs_diag_show(openmv_abs_diag_reason);
               }
           }
           // 3. 处理全局绝对观测 ABS:
           else if (strncmp(rx8_line_buf, "ABS:", 4) == 0) {
               OpenmvAbsParsedPacket packet;
               const char *fail_reason = "unknown";
               if (openmv_parse_abs_packet(rx8_line_buf, &packet, &fail_reason)) {
                   /* OpenART always sends ADIAG before the corresponding ABS when confidence
                    * crosses the threshold. Keep the last trusted snapshot while ADIAG=CONF_LOW;
                    * ADIAG=NONE reopens this single commit path on recovery. */
                   if (openmv_abs_diag_reason != OPENMV_ABS_DIAG_CONF_LOW) {
                       int derived_car_row = openmv_abs_coordinate_to_grid(packet.abs_row, OPENMV_MAP_ROWS);
                       int derived_car_col = openmv_abs_coordinate_to_grid(packet.abs_col, OPENMV_MAP_COLS);

                       openmv_abs_update_seq++;
                       openmv_abs_row = packet.abs_row;
                       openmv_abs_col = packet.abs_col;
                       openmv_abs_car_row = derived_car_row;
                       openmv_abs_car_col = derived_car_col;
                       openmv_abs_update_tick_ms = rt_tick_get();
                       openmv_abs_update_seq++;

                       openmv_abs_debug_store_line(rx8_line_buf, 1u,
                                                   packet.abs_row, packet.abs_col,
                                                   derived_car_row, derived_car_col);
                       {
                           rt_base_t level = rt_hw_interrupt_disable();
                           if (g_uart8_ring_overflow_flag == 0u &&
                               s_uart8_hw_overrun_flag == 0u) {
                               openmv_abs_gone_stale = 0u;
                           }
                           rt_hw_interrupt_enable(level);
                       }
                   }
               } else {
                   openmv_abs_debug_store_line(rx8_line_buf, 0u, 0.0f, 0.0f, -1, -1);
                   LOG_I("[UART8] ABS parse failed(%s): %s\r\n", fail_reason, rx8_line_buf);
               }
           }
           // 4. ABS 断流信号（重复发送仅标记 stale，不重复计数）
           //    格式：$ABSBREAK$ 或 $ABSBREAK$:N（N=0..5 错误码）
           else if (strncmp(rx8_line_buf, "$ABSBREAK$", 10) == 0) {
               int break_code = -1;
               if (rx8_line_buf[10] == ':' && rx8_line_buf[11] >= '0' && rx8_line_buf[11] <= '9') {
                   break_code = (int)(rx8_line_buf[11] - '0');
               }
               if (openmv_abs_gone_stale == 0u) {
                   openmv_abs_break_count++;
                   openmv_abs_break_last_reason = (uint8_t)break_code;
                   openmv_abs_break_last_tick_ms = rt_tick_get();
                   LOG_I("[UART8] ABS break signal received, count=%lu code=%d\r\n",
                              (unsigned long)openmv_abs_break_count, break_code);
               }
               openmv_abs_gone_stale = 1u;
           }
           // 5. 地图端帧率上报
           else if (strncmp(rx8_line_buf, "FPS:", 4) == 0) {
               float fps = 0.0f;
               if (sscanf(rx8_line_buf + 4, "%f", &fps) == 1) {
                   openmv_map_fps = fps;
               }
           }
#if OPENART_FINDMAP_FPS_ENABLED
           // 5b. 地图端 FIND_MAP 识别帧率上报 (MFPS:<fps>, 找图阶段识别管线吞吐帧率)
           else if (strncmp(rx8_line_buf, "MFPS:", 5) == 0) {
               float fps = 0.0f;
               if (sscanf(rx8_line_buf + 5, "%f", &fps) == 1) {
                   openmv_findmap_fps = fps;
                   openmv_findmap_fps_tick_ms = rt_tick_get();
                   openmv_findmap_fps_valid = 1u;
                   openmv_findmap_fps_report_count++;
               }
           }
#endif
#if OPENART_RECHECK_FPS_ENABLED
           else if (strncmp(rx8_line_buf, "RFPS:", 5) == 0) {
               float fps = 0.0f;
               if (sscanf(rx8_line_buf + 5, "%f", &fps) == 1) {
                   openmv_recheck_fps = fps;
                   openmv_recheck_fps_tick_ms = rt_tick_get();
                   openmv_recheck_fps_valid = 1u;
                   openmv_recheck_fps_report_count++;
               }
           }
#endif
#if OPENART_RECHECK_PIPELINE_ENABLED
           else if (strncmp(rx8_line_buf, "RCHK:", 5) == 0) {
               OpenmvRecheckSnapshot parsed;
               if (openmv_parse_recheck_packet(rx8_line_buf, &parsed)) {
                   rt_base_t level = rt_hw_interrupt_disable();
                   parsed.seq = openmv_recheck_latest.seq + 1u;
                   parsed.tick_ms = rt_tick_get();
                   openmv_recheck_latest = parsed;
                   rt_hw_interrupt_enable(level);
                   openmv_recheck_analyze(&parsed);
               }
           }
#endif
           else if (strncmp(rx8_line_buf, "$REMAP_ACK$", 11) == 0) {
               LOG_I("[UART8] <- $REMAP_ACK$ (OpenART confirmed REMAP)\n");
           }
           else if (strncmp(rx8_line_buf, "MODE_ACK:", 9) == 0) {
               LOG_I("[UART8] <- %s (OpenART confirmed MODE)\n", rx8_line_buf);
           }

           rx8_line_pos = 0;
       }
   } else {
       rx8_line_buf[rx8_line_pos++] = (char)b;
   }
}

//================================================ 模型解析与状态
int last_mapped_num = 0;   // 上一帧映射值
int mapped_num = 0;
char data_part_backup[16]; // 
int frame_counter_box = 0;
int box_uart_refresh_freq = 0;
uint8 motion_angle_location_for_push_back_flag=0;

// 发车区偏移补偿记录
volatile int start_zone_offset_direction = 0; // 0=未记录, 1=向左, 2=向右, 3=向上, 4=向下 (2026-06-12 加 UP/DOWN)
// 2026-06-12 [start-zone-key-control-simple] 发车方向 (main.c KEY1/3 预编译设置)
//   0 = 未设, fallback SWITCH3 (首次) / g_last_return_zone_is_right (二次+)
//   1 = UP (全局 -Y), 2 = DOWN (+Y), 3 = LEFT (-X), 4 = RIGHT (+X)
//   裸 int, 不跨 C/C++, 跟 ENABLE_DEPART_DIR_KEYS (motion_model.h) 配合
volatile int g_depart_direction = 0;
// 2026-06-12 [fix-return-zone-original-up-down] 发车区左右标志
//   跟 start_zone_offset_direction (移出方向) 解耦: SWITCH3/KEY1/KEY3 都只决定"开出去
//   朝场地哪边", 不决定"从 LEFT 还是 RIGHT 出发". 返航选区只认这个变量.
//   0 = LEFT 发车区, 1 = RIGHT 发车区 (跟 g_last_return_zone_is_right 同义)
//   生命周期: 跟 start_zone_offset_direction 同步 (start_zone_handoff_prepare_for_restart
//   同步清零, 返航在 prepare_for_restart 之前能读到上一次发车时记录的值)
volatile int g_depart_start_zone_is_right = 0;
// 兼容旧逻辑/调试显示使用：非零表示本轮离开发车区动作已经实际启动。
// 新的发车交接流程控制不再依赖它，而统一依赖显式的 handoff 状态机。
volatile int start_zone_offset_time_ms = 0;

// 出发前录制的 ABS 绝对坐标起点（G0 浮点），返航时直接作为视觉引导终点
volatile float  g_start_zone_recorded_abs_row_g0 = 0.0f;
volatile float  g_start_zone_recorded_abs_col_g0 = 0.0f;
volatile uint8_t g_start_zone_recorded_valid  = 0;
// 出发前录制的物理 IMU 航向（度），返航回发车区后恢复到这一轮真实出发角。
volatile float  g_start_zone_recorded_heading_deg = 0.0f;
volatile uint8_t g_start_zone_recorded_heading_valid = 0;
typedef enum {
   START_ZONE_HANDOFF_IDLE = 0,
   START_ZONE_HANDOFF_ARMED_WAIT_NOMAP,
   START_ZONE_HANDOFF_TRIGGERING_DEPARTURE,
   START_ZONE_HANDOFF_DEPARTING_WAIT_MAP,
   START_ZONE_HANDOFF_DEPARTING_LEGACY,
   START_ZONE_HANDOFF_WAIT_MAP_AFTER_STOP,
   START_ZONE_HANDOFF_MAP_READY
} StartZoneHandoffState;

static volatile uint8_t g_start_zone_handoff_state = START_ZONE_HANDOFF_ARMED_WAIT_NOMAP;
static volatile uint8_t g_start_zone_map_ready_pending = 0u;
static volatile uint8_t g_return_recheck_state = RETURN_RECHECK_IDLE;
static volatile uint8_t g_start_zone_solver_wait_active = 0u;
static volatile uint32_t g_start_zone_solver_wait_generation = 0u;
static volatile uint32_t g_start_zone_solver_wait_seq_floor = 0u;
static volatile uint8_t g_start_zone_handoff_debug_paused = 0u;
#if POST_LEVEL_SPIN_RETURN_ENABLED
static volatile uint8_t g_match_halted = 0u;
#endif
static volatile int g_start_zone_map_player_row_g0 = -1;
static volatile int g_start_zone_map_player_col_g0 = -1;
static volatile uint8_t g_start_zone_map_player_valid = 0u;
static volatile uint32_t g_start_zone_map_abs_seq_floor = 0u;
#if START_ZONE_INTEGER_GRID_ALIGN_ENABLED
static StartZoneIntegerGridAlignPolicy g_start_zone_integer_grid_align_policy = {0};
#endif
#if EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED
static ExperimentSpinAfterFirstBoxPolicy g_experiment_spin_after_first_box_policy = {0u};
#endif

static void start_zone_clear_accepted_map_pose_contract(void)
{
   g_start_zone_map_player_valid = 0u;
   g_start_zone_map_player_row_g0 = -1;
   g_start_zone_map_player_col_g0 = -1;
   g_start_zone_map_abs_seq_floor = 0u;
#if START_ZONE_INTEGER_GRID_ALIGN_ENABLED
   start_zone_integer_grid_align_clear_pending();
#endif
#if EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED
   experiment_spin_after_first_box_clear_pending();
#endif
}

#if START_ZONE_INTEGER_GRID_ALIGN_ENABLED
int start_zone_integer_grid_align_should_run(int dry_run)
{
   return start_zone_integer_grid_align_policy_should_run(
       &g_start_zone_integer_grid_align_policy,
       START_ZONE_INTEGER_GRID_ALIGN_ENABLED,
       dry_run);
}

void start_zone_integer_grid_align_record_pending(void)
{
   start_zone_integer_grid_align_policy_record_pending(
       &g_start_zone_integer_grid_align_policy);
}

void start_zone_integer_grid_align_clear_pending(void)
{
   start_zone_integer_grid_align_policy_clear_pending(
       &g_start_zone_integer_grid_align_policy);
}
#endif

#if EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED
int experiment_spin_after_first_box_should_run(int dry_run)
{
   return experiment_spin_after_first_box_policy_should_run(
       &g_experiment_spin_after_first_box_policy,
       EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED,
       dry_run);
}

void experiment_spin_after_first_box_record_pending(void)
{
   experiment_spin_after_first_box_policy_record_pending(
       &g_experiment_spin_after_first_box_policy);
}

void experiment_spin_after_first_box_clear_pending(void)
{
   experiment_spin_after_first_box_policy_clear_pending(
       &g_experiment_spin_after_first_box_policy);
}
#endif

// ---- 二次发车错误码 ----
static volatile int  g_second_departure_error_code = SD_ERR_NONE;
static volatile uint32_t g_second_departure_error_tick = 0;

void second_departure_set_error(int code, const char* reason)
{
    if (g_second_departure_error_code != code) {
        g_second_departure_error_code = code;
        g_second_departure_error_tick = rt_tick_get();
        if (code != SD_ERR_NONE) {
            LOG_I("[SD-ERR] code=%d reason=%s\n", code, reason ? reason : "");
        }
    }
}

int second_departure_error_code_get(void)
{
    return g_second_departure_error_code;
}

const char* second_departure_error_label(int code)
{
    switch (code) {
    case SD_ERR_NONE:                return "OK";
    case SD_ERR_ARMED_NOMAP_TIMEOUT: return "NOMAP超时";
    case SD_ERR_MAP_REQ_TIMEOUT:     return "REQ无回复";
    case SD_ERR_MAP_VALID_TIMEOUT:   return "无有效图";
    case SD_ERR_THREAD_CREATE_FAIL:  return "线程失败";
    case SD_ERR_DEPARTURE_MOVE_FAIL: return "发车运动失败";
    case SD_ERR_OPENART_NO_REMAP_ACK:return "REMAP未确认";
    case SD_ERR_MAX_RUN_REACHED:     return "达最大次数";
    default:                         return "未知";
    }
}

void second_departure_error_clear(void)
{
    g_second_departure_error_code = SD_ERR_NONE;
    g_second_departure_error_tick = 0;
}

static const char* return_recheck_state_name(ReturnRecheckState state)
{
   switch (state) {
   case RETURN_RECHECK_IDLE:
       return "IDLE";
   case RETURN_RECHECK_WAIT_RESULT:
       return "WAIT_RESULT";
   case RETURN_RECHECK_GOT_NOMAP:
       return "GOT_NOMAP";
   case RETURN_RECHECK_GOT_VALID_MAP:
       return "GOT_VALID_MAP";
   default:
       return "UNKNOWN";
   }
}

void return_recheck_reset(void)
{
   ReturnRecheckState old_state = (ReturnRecheckState)g_return_recheck_state;
   g_return_recheck_state = RETURN_RECHECK_IDLE;
   if (old_state != RETURN_RECHECK_IDLE) {
       LOG_I("[RETURN-RECHECK] %s -> %s\n",
                  return_recheck_state_name(old_state),
                  return_recheck_state_name(RETURN_RECHECK_IDLE));
   }
}

void return_recheck_begin_wait_result(void)
{
   ReturnRecheckState old_state = (ReturnRecheckState)g_return_recheck_state;
   g_return_recheck_state = RETURN_RECHECK_WAIT_RESULT;
   LOG_I("[RETURN-RECHECK] %s -> %s\n",
              return_recheck_state_name(old_state),
              return_recheck_state_name(RETURN_RECHECK_WAIT_RESULT));
}

ReturnRecheckState return_recheck_get_state(void)
{
   return (ReturnRecheckState)g_return_recheck_state;
}

static void return_recheck_set_state(ReturnRecheckState state, const char* reason)
{
   ReturnRecheckState old_state = return_recheck_get_state();
   g_return_recheck_state = (uint8_t)state;
   if (reason != RT_NULL && reason[0] != '\0') {
       LOG_I("[RETURN-RECHECK] %s -> %s : %s\n",
                  return_recheck_state_name(old_state),
                  return_recheck_state_name(state),
                  reason);
   } else if (old_state != state) {
       LOG_I("[RETURN-RECHECK] %s -> %s\n",
                  return_recheck_state_name(old_state),
                  return_recheck_state_name(state));
   }
}

static StartZoneHandoffMode start_zone_handoff_get_mode(void)
{
   return (StartZoneHandoffMode)START_ZONE_HANDOFF_MODE_DEFAULT;
}

static const char* start_zone_handoff_mode_name(StartZoneHandoffMode mode)
{
   switch (mode) {
   case START_ZONE_HANDOFF_MODE_OFF:
       return "OFF";
   case START_ZONE_HANDOFF_MODE_ON:
       return "ON";
   case START_ZONE_HANDOFF_MODE_CONSERVATIVE:
       return "CONSERVATIVE";
   default:
       return "UNKNOWN";
   }
}

static const char* start_zone_handoff_mode_screen_name(StartZoneHandoffMode mode)
{
   switch (mode) {
   case START_ZONE_HANDOFF_MODE_OFF:
       return "关闭";
   case START_ZONE_HANDOFF_MODE_ON:
       return "开启";
   case START_ZONE_HANDOFF_MODE_CONSERVATIVE:
       return "保守";
   default:
       return "未知";
   }
}

static void start_zone_handoff_refresh_mode_display(void)
{
   ipsPhone_show(IPS_X_LEFT, IPS_LINE16, WHITE, "交接:%s",
                 start_zone_handoff_mode_screen_name(start_zone_handoff_get_mode()));
}

static StartZoneHandoffState start_zone_handoff_get_state(void)
{
   return (StartZoneHandoffState)g_start_zone_handoff_state;
}

static const char* start_zone_handoff_state_name(StartZoneHandoffState state)
{
   switch (state) {
   case START_ZONE_HANDOFF_IDLE:
       return "IDLE";
   case START_ZONE_HANDOFF_ARMED_WAIT_NOMAP:
       return "ARMED_WAIT_NOMAP";
   case START_ZONE_HANDOFF_TRIGGERING_DEPARTURE:
       return "TRIGGERING_DEPARTURE";
   case START_ZONE_HANDOFF_DEPARTING_WAIT_MAP:
       return "DEPARTING_WAIT_MAP";
   case START_ZONE_HANDOFF_DEPARTING_LEGACY:
       return "DEPARTING_LEGACY";
   case START_ZONE_HANDOFF_WAIT_MAP_AFTER_STOP:
       return "WAIT_MAP_AFTER_STOP";
   case START_ZONE_HANDOFF_MAP_READY:
       return "MAP_READY";
   default:
       return "UNKNOWN";
   }
}

static int start_zone_handoff_can_trigger_departure(StartZoneHandoffState state)
{
   return state == START_ZONE_HANDOFF_ARMED_WAIT_NOMAP;
}

static int start_zone_handoff_is_waiting_valid_map(StartZoneHandoffState state)
{
   switch (state) {
   case START_ZONE_HANDOFF_DEPARTING_WAIT_MAP:
   case START_ZONE_HANDOFF_DEPARTING_LEGACY:
   case START_ZONE_HANDOFF_WAIT_MAP_AFTER_STOP:
   case START_ZONE_HANDOFF_MAP_READY:
       return 1;
   default:
       return 0;
   }
}

static void start_zone_handoff_set_state(StartZoneHandoffState state,
                                        const char* reason,
                                        uint16_t color,
                                        const char* screen_text)
{
   StartZoneHandoffState old_state = start_zone_handoff_get_state();
   StartZoneHandoffMode mode = start_zone_handoff_get_mode();
   g_start_zone_handoff_state = (uint8_t)state;
   if (reason != RT_NULL && reason[0] != '\0') {
       LOG_I("[START-HANDOFF][%s] %s -> %s : %s\n",
                  start_zone_handoff_mode_name(mode),
                  start_zone_handoff_state_name(old_state),
                  start_zone_handoff_state_name(state),
                  reason);
   } else if (old_state != state) {
       LOG_I("[START-HANDOFF][%s] %s -> %s\n",
                  start_zone_handoff_mode_name(mode),
                  start_zone_handoff_state_name(old_state),
                  start_zone_handoff_state_name(state));
   }

   start_zone_handoff_refresh_mode_display();
   if (screen_text != RT_NULL && screen_text[0] != '\0') {
       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, color, "%s", screen_text);
   }
}

void start_zone_handoff_prepare_for_restart(void)
{
   start_zone_offset_time_ms = 0;
   start_zone_offset_direction = 0;
   g_depart_start_zone_is_right = 0; // 2026-06-12 [fix-return-zone-original-up-down] 跟 start_zone_offset_direction 同步清零
   g_start_zone_recorded_valid = 0;
   g_start_zone_recorded_heading_valid = 0;
   g_start_zone_map_ready_pending = 0u;
   g_start_zone_solver_wait_active = 0u;
   g_start_zone_solver_wait_generation++;
   start_zone_clear_accepted_map_pose_contract();
   motion_cancel_clear();
   reset_odometry_for_second_departure();  // 2026-06-01: 二次发车对齐里程计 (四主动轮 encoder/observer)
   openmv_set_find_map_mode_startzone();
   start_zone_handoff_set_state(START_ZONE_HANDOFF_ARMED_WAIT_NOMAP,
                                "restart armed, wait stable NOMAP",
                                PINK,
                                "准备重扫");
}

void start_zone_handoff_reset_for_new_round(void)
{
   int old_count = g_auto_run_count;
   g_auto_run_count = 0;
   motion_profile_apply_game_level(1u);
   g_first_map_request = 1;
   req_map_target = 0;
   openmv_last_valid = false;
   start_zone_offset_time_ms = 0;
   start_zone_offset_direction = 0;
   g_depart_start_zone_is_right = 0;
   g_start_zone_recorded_valid = 0;
   g_start_zone_recorded_heading_valid = 0;
   g_start_zone_map_ready_pending = 0u;
   g_start_zone_solver_wait_active = 0u;
   g_start_zone_solver_wait_generation++;
   start_zone_clear_accepted_map_pose_contract();
   second_departure_error_clear();
   return_recheck_reset();
   semantic_level_task_verify_clear();
#if POST_LEVEL_SPIN_RETURN_ENABLED
   g_match_halted = 0u;
#endif
   motion_cancel_clear();
   reset_odometry_for_second_departure();
   openmv_set_find_map_mode_startzone();
   LOG_I("[START-HANDOFF] new round reset: auto_run_count %d -> 0, first_map_request=1\n",
         old_count);
   start_zone_handoff_set_state(START_ZONE_HANDOFF_ARMED_WAIT_NOMAP,
                                "new round reset, wait stable NOMAP",
                                PINK,
                                "新一轮待发车");
}
MSH_CMD_EXPORT(start_zone_handoff_reset_for_new_round, Reset auto-run level state for a new match round);

#if POST_LEVEL_SPIN_RETURN_ENABLED
int start_zone_match_is_halted(void)
{
   return (g_match_halted != 0u) ? 1 : 0;
}

void start_zone_match_halt(void)
{
   g_match_halted = 1u;
   req_map_target = 0;
   g_start_zone_map_ready_pending = 0u;
   g_start_zone_solver_wait_active = 0u;
   g_start_zone_solver_wait_generation++;
   start_zone_handoff_set_state(START_ZONE_HANDOFF_IDLE,
                                "match complete after post-level spin return",
                                GREEN,
                                "比赛结束");
}
#endif

void start_zone_handoff_debug_pause(uint8_t pause)
{
   g_start_zone_handoff_debug_paused = pause ? 1u : 0u;
}

static void start_zone_handoff_accept_valid_map_payload(const char* map_payload)
{
   int map_player_row_g1 = -1;
   int map_player_col_g1 = -1;

#if VALID_MAP_BEEP_ENABLED
   buzzer_try_send(1);   /* 调试: 收到并接受真实有效地图, 响一声 */
#endif

   (void)openmv_uart8_send("OK:MAP\n");
   g_first_map_request = 0;   // 第一关成功拿到地图, 后续关发车走 REMAP 重新识别
   req_map_target = 0;
   wifi_spi_queue_map(map_payload, 1u);
   semantic_update_map_cache(map_payload);
   semantic_init_solver_position_from_map(map_payload);

   start_zone_clear_accepted_map_pose_contract();
   if (start_extract_map_player_g1(map_payload,
                                   &map_player_row_g1,
                                   &map_player_col_g1)) {
       g_start_zone_map_player_row_g0 = map_player_row_g1 - 1;
       g_start_zone_map_player_col_g0 = map_player_col_g1 - 1;
       g_start_zone_map_abs_seq_floor = start_zone_capture_abs_seq_floor();
       g_start_zone_map_player_valid = 1u;
#if START_ZONE_INTEGER_GRID_ALIGN_ENABLED
#if START_ZONE_INTEGER_GRID_ALIGN_SKIP_FIRST_LEVEL_ENABLED
       if (g_auto_run_count != 0) {
           start_zone_integer_grid_align_record_pending();
       }
#else
       start_zone_integer_grid_align_record_pending();
#endif
#endif
#if EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED
       experiment_spin_after_first_box_record_pending();
#endif
       LOG_I("[START-HANDOFF] accepted map player_g0=(%d,%d) abs_seq_floor=%u\n",
                  g_start_zone_map_player_row_g0,
                  g_start_zone_map_player_col_g0,
                  (unsigned int)g_start_zone_map_abs_seq_floor);
   } else {
       LOG_I("[START-HANDOFF] accepted map has no player marker; solver pose gate will fail closed.\n");
   }
   start_diag_dump_context("accept_valid_map",
                           semantic_auto_solve_is_enabled() ? "auto" : "manual",
                           map_payload,
                           (int)start_zone_handoff_get_state(),
                           (int)start_zone_offset_time_ms);
}

static int start_zone_handoff_conservative_gate_allow(float *body_speed_cmps_out,
                                                     float *pose_speed_cmps_out)
{
   const ObserverPose *pose = motion_pose_get();
   float body_speed_cmps = sqrtf(last_body_vx * last_body_vx +
                                 last_body_vy * last_body_vy) * 100.0f;
   float pose_speed_cmps = body_speed_cmps;

   if (pose && pose->valid) {
       pose_speed_cmps = sqrtf(pose->vx_body_cmps * pose->vx_body_cmps +
                               pose->vy_body_cmps * pose->vy_body_cmps);
   }

   if (body_speed_cmps_out) {
       *body_speed_cmps_out = body_speed_cmps;
   }
   if (pose_speed_cmps_out) {
       *pose_speed_cmps_out = pose_speed_cmps;
   }

   return (body_speed_cmps <= START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS &&
           pose_speed_cmps <= START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS) ? 1 : 0;
}

static void start_zone_handoff_enter_wait_map_after_stop(const char* reason,
                                                        const char* screen_text,
                                                        uint8_t restart_map_after_stop)
{
   g_start_zone_map_ready_pending = 0u;
   start_zone_clear_accepted_map_pose_contract();
   start_zone_handoff_set_state(START_ZONE_HANDOFF_WAIT_MAP_AFTER_STOP,
                                reason,
                                YELLOW,
                                screen_text);
   if (restart_map_after_stop != 0u) {
       req_map_target = 0;
       openmv_send_remap();
       // 2026-07-18: 原 mdelay(200) 移除。相机端 score 积累(2-3帧 commit)是真门控,
       // 200ms 冗余; REQ:MAP 100ms->50ms 轮询兜底, 相机未就绪时最坏多等 1 周期即获响应。
       openmv_request_map();
   }
}

/* [empty-map-guard 2026-08-17] solve() 入口空图拦截后的自动重取图入口:
 * 状态回 "停稳后等有效图" + $REMAP$ 让 OpenART 退回 FIND_MAP 重扫(清 committed
 * 空图; 此时 OK:MAP 已把相机切到 TRACKING, 不 REMAP 它不会再发图) +
 * 重启 REQ:MAP 50ms 轮询。之后全走既有 accept → 等ABS → solve_now 链路,
 * 无新状态机路径。重试上限由调用方 (solver 侧) 计数控制。 */
void start_zone_rearm_wait_map_after_empty_map(void)
{
   start_zone_handoff_enter_wait_map_after_stop(
       "empty map rejected by solver, remap and reacquire after stop",
       "空图重取 等有效图",
       1u);
}

#if LEVEL_TASK_VERIFY_ENABLED
/* 关卡结束后墙体消失, 摄像头常 commit NOMAP 而不是无箱 12x16 真图。
 * 核验态把稳定 NOMAP 合成无箱图 (@ 放在当前 ABS 派生格, 否则用上一张图的 @),
 * 再走既有 accept → 等 ABS → solve_now。 */
static int start_zone_build_level_verify_empty_map(char *out, size_t out_size)
{
   const int fallback_row_g0 = 6;
   const int fallback_col_g0 = 8;
   int row_g0 = fallback_row_g0;
   int col_g0 = fallback_col_g0;
   OpenmvAbsCommittedSnapshot snapshot = {0};
   int idx = 0;

   if (out == RT_NULL || out_size < ((size_t)12 * 17u + 1u)) {
       return 0;
   }
   if (openmv_abs_committed_snapshot_read(&snapshot) && snapshot.valid &&
       snapshot.car_row >= 0 && snapshot.car_row < 12 &&
       snapshot.car_col >= 0 && snapshot.car_col < 16) {
       row_g0 = snapshot.car_row;
       col_g0 = snapshot.car_col;
   } else if (g_start_zone_map_player_valid != 0u &&
              g_start_zone_map_player_row_g0 >= 0 &&
              g_start_zone_map_player_row_g0 < 12 &&
              g_start_zone_map_player_col_g0 >= 0 &&
              g_start_zone_map_player_col_g0 < 16) {
       row_g0 = g_start_zone_map_player_row_g0;
       col_g0 = g_start_zone_map_player_col_g0;
   }
   for (int r = 0; r < 12; r++) {
       for (int c = 0; c < 16; c++) {
           out[idx++] = (r == row_g0 && c == col_g0) ? '@' : '-';
       }
       out[idx++] = '\n';
   }
   out[idx] = '\0';
   return 1;
}

/* [level-task-verify] Phase 2 结束后原地重取图:
 * 回 WAIT_MAP_AFTER_STOP (不会触发发车), 强制 $REMAP$ (不受首关
 * g_first_map_request 跳过), 再开 REQ:MAP 轮询。之后走既有
 * accept → 等 fresh ABS → solve_now。关卡计数不在这里改。 */
void start_zone_rearm_wait_map_in_place_for_level_verify(void)
{
   const uint8_t saved_first_map_request = g_first_map_request;
   g_first_map_request = 0u;
   start_zone_handoff_enter_wait_map_after_stop(
       "level task verify after Phase 2, remap in place without departure",
       "关卡核验 原地取图",
       1u);
   g_first_map_request = saved_first_map_request;
}
#else
void start_zone_rearm_wait_map_in_place_for_level_verify(void)
{
}
#endif

static void start_zone_handoff_fail_and_reset(const char* reason, const char* screen_text)
{
   req_map_target = 0;
   start_zone_offset_time_ms = 0;
   g_start_zone_recorded_heading_valid = 0;
   g_start_zone_map_ready_pending = 0u;
   g_start_zone_solver_wait_active = 0u;
   g_start_zone_solver_wait_generation++;
   start_zone_clear_accepted_map_pose_contract();
   motion_cancel_clear();
   openmv_set_find_map_mode_startzone();
   start_zone_handoff_set_state(START_ZONE_HANDOFF_IDLE, reason, RED, screen_text);
}

static int start_zone_is_fresh_abs_snapshot(const OpenmvAbsCommittedSnapshot *snapshot,
                                           uint32_t seq_floor,
                                           uint32_t now_tick_ms,
                                           uint32_t *age_ms_out)
{
   uint32_t age_ms = 0u;

   if (age_ms_out) {
       *age_ms_out = 0u;
   }
   if (snapshot == RT_NULL || !snapshot->valid) {
       return 0;
   }
   if (snapshot->seq == 0u || snapshot->seq <= seq_floor) {
       return 0;
   }
   if (snapshot->abs_row <= 0.0f || snapshot->abs_col <= 0.0f) {
       return 0;
   }
   if (now_tick_ms >= snapshot->tick_ms) {
       age_ms = now_tick_ms - snapshot->tick_ms;
   }
   if (age_ms > VISUAL_GLOBAL_LIVE_MAX_AGE_MS) {
       return 0;
   }
   if (age_ms_out) {
       *age_ms_out = age_ms;
   }
   return 1;
}

static int start_zone_seed_pose_from_abs_snapshot(const OpenmvAbsCommittedSnapshot *snapshot,
                                                 const char* reason_tag)
{
   uint32_t now_tick_ms = rt_tick_get();
   uint32_t age_ms = 0u;

   if (!start_zone_is_fresh_abs_snapshot(snapshot, 0u, now_tick_ms, &age_ms)) {
       return 0;
   }

   set_current_position_from_abs_grid(snapshot->abs_row, snapshot->abs_col);
   LOG_I("[START-HANDOFF] pose synced from fresh ABS tag=%s abs=(%.2f,%.2f) car_g0=(%d,%d) seq=%u age=%u\n",
              (reason_tag != RT_NULL) ? reason_tag : "-",
              snapshot->abs_row, snapshot->abs_col,
              snapshot->car_row, snapshot->car_col,
              (unsigned int)snapshot->seq,
              (unsigned int)age_ms);
   return 1;
}

static int start_zone_record_departure_pose_from_abs_snapshot(
   const OpenmvAbsCommittedSnapshot *snapshot,
   const char* reason_tag)
{
   if (!start_zone_seed_pose_from_abs_snapshot(snapshot, reason_tag)) {
       return 0;
   }

   g_start_zone_recorded_abs_row_g0 = snapshot->abs_row;
   g_start_zone_recorded_abs_col_g0 = snapshot->abs_col;
   g_start_zone_recorded_valid = 1;
   LOG_I("[START-HANDOFF] start position recorded tag=%s g0=(%.2f,%.2f)\n",
              (reason_tag != RT_NULL) ? reason_tag : "-",
              g_start_zone_recorded_abs_row_g0, g_start_zone_recorded_abs_col_g0);
   return 1;
}

static uint32_t start_zone_capture_abs_seq_floor(void)
{
   OpenmvAbsCommittedSnapshot snapshot = {0};
   uint32_t seq_floor = 0u;

   if (openmv_abs_committed_snapshot_read(&snapshot) && snapshot.valid) {
       return snapshot.seq;
   }

   seq_floor = openmv_abs_update_seq;
   if ((seq_floor & 0x1u) != 0u) {
       seq_floor--;
   }
   return seq_floor;
}

static StartZoneSolverPoseStatus start_zone_prepare_solver_pose_from_snapshot(
   const OpenmvAbsCommittedSnapshot *snapshot,
   uint32_t seq_floor,
   const char *reason_tag,
   uint32_t *age_ms_out)
{
   uint32_t age_ms = 0u;

   if (g_start_zone_map_player_valid == 0u) {
       return START_ZONE_SOLVER_POSE_NO_MAP_PLAYER;
   }
   if (!start_zone_is_fresh_abs_snapshot(snapshot,
                                         seq_floor,
                                         rt_tick_get(),
                                         &age_ms)) {
       return START_ZONE_SOLVER_POSE_NO_FRESH_ABS;
   }
   if (snapshot->car_row != g_start_zone_map_player_row_g0 ||
       snapshot->car_col != g_start_zone_map_player_col_g0) {
       if (age_ms_out != RT_NULL) {
           *age_ms_out = age_ms;
       }
       if (!semantic_reanchor_map_player_from_abs_grid(snapshot->car_row,
                                                       snapshot->car_col)) {
           LOG_I("[START-HANDOFF] MAP@/ABS mismatch cannot reanchor map_g0=(%d,%d) abs_g0=(%d,%d)\n",
                      g_start_zone_map_player_row_g0,
                      g_start_zone_map_player_col_g0,
                      snapshot->car_row,
                      snapshot->car_col);
           return START_ZONE_SOLVER_POSE_SYNC_FAILED;
       }
       g_start_zone_map_player_row_g0 = snapshot->car_row;
       g_start_zone_map_player_col_g0 = snapshot->car_col;
       s_start_diag_last_map_g1_row = snapshot->car_row + 1;
       s_start_diag_last_map_g1_col = snapshot->car_col + 1;
       LOG_I("[START-HANDOFF] MAP@/ABS mismatch recovered map_g0=(%d,%d) -> abs_g0=(%d,%d), keep map and start\n",
                  g_start_zone_map_player_row_g0,
                  g_start_zone_map_player_col_g0,
                  snapshot->car_row,
                  snapshot->car_col);
   }
   if (!start_zone_seed_pose_from_abs_snapshot(snapshot, reason_tag)) {
       return START_ZONE_SOLVER_POSE_SYNC_FAILED;
   }
   if (age_ms_out != RT_NULL) {
       *age_ms_out = age_ms;
   }
   return START_ZONE_SOLVER_POSE_READY;
}

StartZoneSolverPoseStatus start_zone_prepare_solver_pose_from_live_abs(const char* reason_tag)
{
   OpenmvAbsCommittedSnapshot snapshot = {0};

   if (!openmv_abs_committed_snapshot_read(&snapshot) || !snapshot.valid) {
       return START_ZONE_SOLVER_POSE_NO_FRESH_ABS;
   }
   return start_zone_prepare_solver_pose_from_snapshot(&snapshot,
                                                       g_start_zone_map_abs_seq_floor,
                                                       reason_tag,
                                                       RT_NULL);
}

static void start_zone_handoff_complete_with_valid_map(void)
{
#if POST_LEVEL_SPIN_RETURN_ENABLED
   if (start_zone_match_is_halted() ||
       semantic_post_level_spin_return_should_run()) {
       req_map_target = 0;
       g_start_zone_map_ready_pending = 0u;
       LOG_I("[POST-LEVEL] ignore valid-map handoff\n");
       return;
   }
#endif
   start_zone_handoff_set_state(START_ZONE_HANDOFF_MAP_READY,
                                "valid map accepted, handoff to normal entry",
                                GREEN,
                                "已拿图 切首点");
   g_start_zone_map_ready_pending = 0u;
   motion_cancel_clear();
   start_zone_offset_time_ms = 0;
   start_diag_dump_context("handoff_complete_before_branch",
                           semantic_auto_solve_is_enabled() ? "auto" : "manual",
                           RT_NULL,
                           (int)start_zone_handoff_get_state(),
                           (int)start_zone_offset_time_ms);

   if (!semantic_auto_solve_is_enabled()) {
       LOG_I("[MANUAL] Valid map ready. Waiting KEY4 for Phase0 start.\n");
       semantic_manual_on_map_ready();
   } else {
       rt_thread_t tid = RT_NULL;

       g_start_zone_solver_wait_seq_floor = start_zone_capture_abs_seq_floor();
       g_start_zone_solver_wait_generation++;
       g_start_zone_solver_wait_active = 1u;
       LOG_I("[NOMAP] Valid map ready. Waiting fresh ABS after handoff before solver. seq_floor=%u\n",
                  (unsigned int)g_start_zone_solver_wait_seq_floor);
       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, GREEN, "已拿图 等新ABS");
       start_diag_dump_context("handoff_wait_fresh_abs_armed",
                               "auto",
                               RT_NULL,
                               (int)start_zone_handoff_get_state(),
                               (int)start_zone_offset_time_ms);
       tid = rt_thread_create("handoff_abs",
                              start_zone_wait_fresh_abs_and_solve_thread_entry,
                              (void*)(uintptr_t)g_start_zone_solver_wait_generation,
                              2048,
                              16,
                              10);
       if (tid != RT_NULL) {
           rt_thread_startup(tid);
       } else {
           g_start_zone_solver_wait_active = 0u;
           g_start_zone_solver_wait_generation++;
           /* 码 8: handoff_abs 线程创建失败 → handoff 流程死, leave_start 无法启动 */
           buzzer_set_system_fault(BUZZ_SYSTEM_FAULT_HANDOFF_ABS_THREAD);
           LOG_I("[START-HANDOFF] Failed to create fresh-ABS wait thread. Reset handoff for safe retry.\n");
           start_diag_dump_context("handoff_wait_fresh_abs_thread_fail",
                                   "auto",
                                   RT_NULL,
                                   (int)start_zone_handoff_get_state(),
                                   (int)start_zone_offset_time_ms);
           start_zone_handoff_fail_and_reset("fresh ABS wait thread create failed", "拿图后 等ABS线程失败");
       }
   }
}

static int start_zone_record_departure_pose_from_live_abs(const char* reason_tag)
{
   OpenmvAbsCommittedSnapshot snapshot = {0};
   if (!openmv_abs_committed_snapshot_read(&snapshot) || !snapshot.valid) {
       return 0;
   }
   return start_zone_record_departure_pose_from_abs_snapshot(&snapshot, reason_tag);
}

static void start_zone_wait_fresh_abs_and_solve_thread_entry(void* parameter)
{
   const uint32_t wait_generation = (uint32_t)(uintptr_t)parameter;
   uint32_t candidate_seq_floor = g_start_zone_solver_wait_seq_floor;
   uint32_t last_log_tick_ms = 0u;
   StartZoneSolverPoseStatus last_pose_status = START_ZONE_SOLVER_POSE_NO_FRESH_ABS;
   int last_abs_row_g0 = -1;
   int last_abs_col_g0 = -1;
   /* 码 6 第二处: handoff 阶段 fresh-ABS 永等盲区 (原版无超时, ABS 不来该线程永远轮询)。
    * 30s 是 SD_ARMED_NOMAP_TIMEOUT_MS (60s) 的一半, 比 NOMAP 超时早响避免双报警同时叠加。 */
   const uint32_t wait_start_tick_ms = rt_tick_get();
   const uint32_t WAIT_FRESH_ABS_TIMEOUT_MS = 30000u;

   while (1) {
       OpenmvAbsCommittedSnapshot snapshot = {0};
       uint32_t now_tick_ms = rt_tick_get();
       uint32_t age_ms = 0u;

       if (g_start_zone_solver_wait_generation != wait_generation) {
           LOG_I("[START-HANDOFF] fresh-ABS wait cancelled by newer handoff generation.\n");
           break;
       }
       if (!semantic_auto_solve_is_enabled()) {
           LOG_I("[START-HANDOFF] fresh-ABS wait aborted because auto mode is off.\n");
           break;
       }
       if (start_zone_handoff_get_state() != START_ZONE_HANDOFF_MAP_READY) {
           LOG_I("[START-HANDOFF] fresh-ABS wait aborted because handoff state=%s.\n",
                      start_zone_handoff_state_name(start_zone_handoff_get_state()));
           break;
       }
       if (g_start_zone_map_player_valid == 0u) {
           LOG_I("[START-HANDOFF] solver pose gate has no map player; reacquire map.\n");
           start_zone_handoff_enter_wait_map_after_stop(
               "accepted map missing player marker, reacquire after stop",
               "地图无车位 重取图",
               1u);
           break;
       }
       /* 30s 兜底: ABS 不来或始终与 MAP @ 不一致时 fail closed，停住重新取图。 */
       if ((now_tick_ms - wait_start_tick_ms) > WAIT_FRESH_ABS_TIMEOUT_MS) {
           openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_HANDOFF_FRESH_ABS_TIMEOUT);
           LOG_I("[START-HANDOFF] solver pose gate 30s timeout status=%d map_g0=(%d,%d) last_abs_g0=(%d,%d), code 6\n",
                      (int)last_pose_status,
                      g_start_zone_map_player_row_g0,
                      g_start_zone_map_player_col_g0,
                      last_abs_row_g0,
                      last_abs_col_g0);
           start_zone_handoff_enter_wait_map_after_stop(
               "fresh ABS missing or inconsistent with map, reacquire after stop",
               "ABS与地图不一致",
               1u);
           break;
       }

       if (openmv_abs_committed_snapshot_read(&snapshot)) {
           StartZoneSolverPoseStatus pose_status = start_zone_prepare_solver_pose_from_snapshot(
               &snapshot,
               candidate_seq_floor,
               "valid_map_before_solver",
               &age_ms);
           if (pose_status != START_ZONE_SOLVER_POSE_NO_FRESH_ABS) {
               last_pose_status = pose_status;
           }
           if (pose_status == START_ZONE_SOLVER_POSE_GRID_MISMATCH) {
               candidate_seq_floor = snapshot.seq;
               last_abs_row_g0 = snapshot.car_row;
               last_abs_col_g0 = snapshot.car_col;
           } else if (pose_status == START_ZONE_SOLVER_POSE_SYNC_FAILED) {
               LOG_I("[START-HANDOFF] solver pose ABS sync failed; reacquire map.\n");
               start_zone_handoff_enter_wait_map_after_stop(
                   "fresh ABS sync failed, reacquire after stop",
                   "ABS同步失败 重取图",
                   1u);
               break;
           }
       }

       if (last_pose_status == START_ZONE_SOLVER_POSE_READY) {
           LOG_I("[START-HANDOFF] fresh ABS accepted before solver seq=%u floor=%u age=%u derived_grid_g0=(%d,%d)\n",
                      (unsigned int)snapshot.seq,
                      (unsigned int)candidate_seq_floor,
                      (unsigned int)age_ms,
                      snapshot.car_row,
                      snapshot.car_col);
           /* 热路径：积分和 HOLD 已在跑（发车后/核验等待中）。
            * 不再关 current_angle_start_flag / SysAnglePID_flag 做 10ms 脉冲，
            * 只刷新默认航向并重新锁 HOLD。冷启动脉冲仍只在 KEY5。 */
           motion_heading_prepare_for_solver();
           start_diag_dump_context("handoff_complete_before_solve_now",
                                   "auto",
                                   RT_NULL,
                                   (int)start_zone_handoff_get_state(),
                                   (int)start_zone_offset_time_ms);
           solve_now();
           break;
       }

       if (last_log_tick_ms == 0u ||
           (now_tick_ms >= last_log_tick_ms &&
            (now_tick_ms - last_log_tick_ms) >= START_ZONE_WAIT_FRESH_ABS_LOG_INTERVAL_MS)) {
           uint32_t rx_seq = openmv_abs_update_seq;
           if ((rx_seq & 0x1u) != 0u) {
               rx_seq--;
           }
           LOG_I("[START-HANDOFF] waiting solver pose status=%d seq_floor=%u rx_seq=%u map_g0=(%d,%d) last_abs_g0=(%d,%d) state=%s\n",
                      (int)last_pose_status,
                      (unsigned int)candidate_seq_floor,
                      (unsigned int)rx_seq,
                      g_start_zone_map_player_row_g0,
                      g_start_zone_map_player_col_g0,
                      last_abs_row_g0,
                      last_abs_col_g0,
                      start_zone_handoff_state_name(start_zone_handoff_get_state()));
           last_log_tick_ms = now_tick_ms;
       }

       rt_thread_mdelay(START_ZONE_WAIT_FRESH_ABS_POLL_MS);
   }

   if (g_start_zone_solver_wait_generation == wait_generation) {
       g_start_zone_solver_wait_active = 0u;
   }
}

static int return_recheck_is_active(void)
{
   return return_recheck_get_state() == RETURN_RECHECK_WAIT_RESULT;
}

// 自动离开发车区（无地图状态）的独立线程
static void leave_start_zone_thread_entry(void* parameter) {
   StartZoneHandoffMode handoff_mode = start_zone_handoff_get_mode();
#if POST_LEVEL_SPIN_RETURN_ENABLED
   if (semantic_post_level_spin_return_should_run()) {
       handoff_mode = START_ZONE_HANDOFF_MODE_OFF;
       req_map_target = 0;
   }
#endif
   LOG_I("[NOMAP] Starting automatic departure from start zone (handoff_mode=%s)...\r\n",
              start_zone_handoff_mode_name(handoff_mode));
   
   // 延时等待小车放置稳定
//   rt_thread_mdelay(1000);
   if (!start_zone_record_departure_pose_from_live_abs("leave_start_before_depart")) {
       LOG_I("[NOMAP] No fresh ABS before departure, fallback to existing current_position.\r\n");
   }
   g_start_zone_recorded_heading_deg = current_angle;
   g_start_zone_recorded_heading_valid = 1;
   LOG_I("[START-ZONE] Recorded physical heading before departure: %d deg\r\n",
              (int)g_start_zone_recorded_heading_deg);
   
   // 第一次发车用 45cm，第二次发车用 30cm（更短距离快速移出）
   // 常量定义见 serial_uart.h::START_ZONE_DISTANCE_CM_FIRST / _SECOND
   float distance_cm = (g_auto_run_count == 0) ?
#if PWA_ENABLED
       g_pwa_start_zone_distance_cm_first
#else
       START_ZONE_DISTANCE_CM_FIRST
#endif
       : START_ZONE_DISTANCE_CM_SECOND;
   float distance_abs = fabsf(distance_cm);
   const float lateral_y_offset_cm = (g_auto_run_count == 0) ?
       START_ZONE_LATERAL_Y_OFFSET_CM_FIRST : 0.0f;

   // 【修改】：基于"全局坐标系"进行横移。
   // 在本车的坐标系定义中：全局 Y 轴为前进方向，X 轴为横向。
   // 因此向左发车（相对于场地的左侧）就是改变全局 X 轴坐标。
   // 假设：向左对应 X 坐标负方向，向右对应 X 坐标正方向（具体正负取决于你的场地定义，这里依常理左负右正处理）。

    float d_X_global = 0.0f;
    float d_Y_global = 0.0f;

    // 2026-06-12 [start-zone-key-control-simple] 发车方向决策
    //   优先级: g_depart_direction (main.c KEY1/3 预编译设过) > SWITCH3 (首次) / g_last_return_zone_is_right (二次+)
    //   g_depart_direction 编码:
    //     1 = BACK  → ( 0, -d)   纯全局 -Y 移动, 日志仍显示 UP
    //     2 = FWD   → ( 0, +d)   纯全局 +Y 移动, 日志仍显示 DOWN
    //     3 = LEFT  → (-d, y1)   全局 -X 移动 + 首次发车手动 Y 分量
    //     4 = RIGHT → (+d, y1)   全局 +X 移动 + 首次发车手动 Y 分量
    //     0 = (未设) → fallback SWITCH3 / g_last_return_zone_is_right:
    //         SWITCH3=HIGH: 左侧发车区, 小车向自身 LEFT, 全局 RIGHT(+X)
    //         SWITCH3=LOW : 右侧发车区, 小车向自身 RIGHT, 全局 LEFT(-X)
    //   不用 enum 不动 button.c, g_depart_direction 裸 int, 没跨 C/C++ 链接问题
    //   修 BUG: 之前 KEY1/3 走 d_Y_global 但 move_left 留 0 → 下面 if/else 把 d_X_global 强制 +d,
    //           导致 KEY1 实际走 "右 + 上" 斜线. 现在决策块**直接**算 (d_X, d_Y) 不留 move_left 二阶段.
    int move_left_for_log = 0;  // 1=全局 LEFT(-X), 0=全局 RIGHT(+X)
    // 2026-06-12 [fix-return-zone-original-up-down] 发车区标志中间变量
    //   KEY1/3 路径不发车区, 必须从 SWITCH3 (首次) / g_last_return_zone_is_right (二次+) 取
    //   zone_is_right 只记录发车区: 1=从 RIGHT 出发, 0=从 LEFT 出发
    int zone_is_right = 0;
    if (g_depart_direction == 1) {
        d_X_global = 0.0f;
        d_Y_global = -distance_abs;
        start_zone_offset_direction = 3; // UP (新增: 跟 LEFT=1/RIGHT=2 平级)
        // BACK/UP: 不动 d_X, 发车区跟 SWITCH3 / g_last (跟 0-fallback 路径用同一源)
        if (g_auto_run_count == 0) {
            zone_is_right = (gpio_get(SWITCH3) == 1) ? 0 : 1; // HIGH→LEFT, LOW→RIGHT
        } else {
            zone_is_right = g_last_return_zone_is_right;
        }
    } else if (g_depart_direction == 2) {
        d_X_global = 0.0f;
        d_Y_global = +distance_abs;
        start_zone_offset_direction = 4; // DOWN (新增)
        if (g_auto_run_count == 0) {
            zone_is_right = (gpio_get(SWITCH3) == 1) ? 0 : 1;
        } else {
            zone_is_right = g_last_return_zone_is_right;
        }
    } else if (g_depart_direction == 3) {
        d_X_global = -distance_abs;
        d_Y_global = lateral_y_offset_cm;
        start_zone_offset_direction = 1; // LEFT (跟原 move_left=1 一致)
        move_left_for_log = 1;
        // LEFT: 手动全局 LEFT, 发车区仍按 SWITCH3 / g_last 记录
        if (g_auto_run_count == 0) {
            zone_is_right = (gpio_get(SWITCH3) == 1) ? 0 : 1;
        } else {
            zone_is_right = g_last_return_zone_is_right;
        }
    } else if (g_depart_direction == 4) {
        d_X_global = +distance_abs;
        d_Y_global = lateral_y_offset_cm;
        start_zone_offset_direction = 2; // RIGHT (跟原 move_left=0 一致)
        move_left_for_log = 0;
        if (g_auto_run_count == 0) {
            zone_is_right = (gpio_get(SWITCH3) == 1) ? 0 : 1;
        } else {
            zone_is_right = g_last_return_zone_is_right;
        }
    } else {
        // g_depart_direction == 0 (未设): fallback SWITCH3 (首次) / g_last_return_zone_is_right (二次+)
        if (g_auto_run_count == 0) {
            int switch3_high = (gpio_get(SWITCH3) == 1);  // 只读 1 次 SWITCH3
            zone_is_right = switch3_high ? 0 : 1;         // HIGH→LEFT区, LOW→RIGHT区
            move_left_for_log = zone_is_right ? 1 : 0;    // RIGHT区向左移出, LEFT区向右移出
        } else {
            // g_last_return_zone_is_right: 1=右侧发车区→向左移出, 0=左侧发车区→向右移出
            move_left_for_log = g_last_return_zone_is_right;
            zone_is_right = g_last_return_zone_is_right;
        }
        if (move_left_for_log) {
            d_X_global = -distance_abs; // 全局向左横移 (X负方向)
            d_Y_global = lateral_y_offset_cm;
            start_zone_offset_direction = 1; // 记录向左移出
        } else {
            d_X_global = distance_abs; // 全局向右横移 (X正方向)
            d_Y_global = lateral_y_offset_cm;
            start_zone_offset_direction = 2; // 记录向右移出
        }
    }
    // 2026-06-12 [fix-return-zone-original-up-down] 写回发车区标志
    //   5 路决策块都设了 zone_is_right, 这里统一写一次 (不破 §4 流程对称)
    g_depart_start_zone_is_right = zone_is_right;
    
    // 2026-06-12 [start-zone-key-control-simple] 串口日志 + IPS 显示
    //   流程一致性: 5 路 (g_depart_direction 1/2/3/4 + 0-fallback) 走**同一种结构**打印日志/IPS
    //   - 串口: "[NOMAP] %s, moving %s globally..."  +  (区/手动) + (UP/DOWN/LEFT/RIGHT)
    //   - IPS: "%s:%s平移"  +  (区/手动) + (向上/向下/向左/向右)
    //   fallback: SWITCH3=HIGH→LEFT区→全局 RIGHT; SWITCH3=LOW→RIGHT区→全局 LEFT
    //   修"不按 KEY1/3 + 直接 KEY5"时, 残留上次的 g_depart_direction 强制走 UP/DOWN
    //   而非 SWITCH3 老逻辑. 决策块读完值立刻清 0, 下次发车重读 g_depart_direction:
    //     - 0 = 未设, 走 SWITCH3
    //     - 1/2/3/4 = KEY1/3 这次设过的新值
    //   行为保证: 不按 KEY1/3 + 直接 KEY5 → 走 SWITCH3 fallback; 二次发车沿用 g_last_return_zone_is_right
    {
        const char* zone_lbl;  // 区名/手动: "发车区1(右侧)" / "发车区2(左侧)" / "二次发车(右区)" / "二次发车(左区)" / "手动发车"
        const char* dir_lbl;   // 方向: "UP" / "DOWN" / "LEFT" / "RIGHT"
        const char* dir_zh;    // IPS 中文: "向上" / "向下" / "向左" / "向右"
        if (g_depart_direction == 1) {
            zone_lbl = "手动发车";
            dir_lbl = "UP";
            dir_zh  = "向上";
        } else if (g_depart_direction == 2) {
            zone_lbl = "手动发车";
            dir_lbl = "DOWN";
            dir_zh  = "向下";
        } else if (g_depart_direction == 3) {
            zone_lbl = "手动发车";
            dir_lbl = "LEFT";
            dir_zh  = "向左";
        } else if (g_depart_direction == 4) {
            zone_lbl = "手动发车";
            dir_lbl = "RIGHT";
            dir_zh  = "向右";
        } else {
            // 0 = fallback: SWITCH3=HIGH→LEFT区→RIGHT, SWITCH3=LOW→RIGHT区→LEFT
            if (g_auto_run_count == 0) {
                if (move_left_for_log) {
                    zone_lbl = "SWITCH3 LOW (Right zone)";
                    dir_lbl = "LEFT";
                    dir_zh  = "向左";
                } else {
                    zone_lbl = "SWITCH3 HIGH (Left zone)";
                    dir_lbl = "RIGHT";
                    dir_zh  = "向右";
                }
            } else {
                if (move_left_for_log) {
                    zone_lbl = "car in RIGHT zone, move LEFT";
                    dir_lbl = "LEFT";
                    dir_zh  = "向左";
                } else {
                    zone_lbl = "car in LEFT zone, move RIGHT";
                    dir_lbl = "RIGHT";
                    dir_zh  = "向右";
                }
            }
        }
        LOG_I("[NOMAP] %s, moving %s globally...\r\n", zone_lbl, dir_lbl);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW, "%s:%s平移", zone_lbl, dir_zh);
    }
    g_depart_direction = 0;
    
    // 直接在全局坐标系上叠加增量，不考虑车身当前朝向，确保在场地中的绝对位移是正确的
    float target_x = current_position.x + d_X_global;
   float target_y = current_position.y + d_Y_global;
   MoveResult move_result = MOVE_RESULT_ABORTED;

   start_zone_offset_time_ms = 1;
   g_start_zone_map_ready_pending = 0u;
   motion_cancel_clear();
   if (semantic_manual_is_enabled()) {
       semantic_manual_on_wait_map();
   }
   if (handoff_mode == START_ZONE_HANDOFF_MODE_OFF) {
       start_zone_handoff_set_state(START_ZONE_HANDOFF_DEPARTING_LEGACY,
                                    "handoff mode off, finish departure before requesting map",
                                    YELLOW,
                                    "发车中 旧逻辑");
   } else {
       const char* depart_reason =
           (handoff_mode == START_ZONE_HANDOFF_MODE_CONSERVATIVE) ?
           "conservative mode: request map during departure with motion gate" :
           "handoff mode on: departure moving and map request run in parallel";
       start_zone_handoff_set_state(START_ZONE_HANDOFF_DEPARTING_WAIT_MAP,
                                    depart_reason,
                                    YELLOW,
                                    "发车中 等有效图");
       openmv_set_find_map_mode_normal();
       openmv_send_remap();
       rt_thread_mdelay(200);
       openmv_request_map();
    }
    // 2026-06-12 [start-zone-key-control-simple + direction 修复] 发车段 profile 设置
    //   修 BUG: 发车 45/40cm 走 move_to_position_continuous (绕过 solver 的 API), 内部按
    //   g_speed_pid_direction 派生 profile direction (step3 后 2 向派生自 4 向), 但发车段
    //   之前完全没设过 direction, 默认 FORWARD, 横向移动用了纵向档 v_max/a_acc. 现在按
    //   (d_X_global, d_Y_global) 算出 grid (dx, dy), 喂 motion_speed_pid_dir_from_global_dxdy()
    //   (4 向判定, yaw=0 虚拟车头朝 -Y 假设 + 物理/虚拟 180° 偏移补偿, 跟 move_to_position_internal
    //   内部数学一致). 4 向写入后 2 向 profile direction 自动派生, 不再独立设.
    // 2026-06-13 [bucket-judgment-euclid] 桶判定改成跟 solver 一致 (dx²+dy² ≤ 2 进 SHORT).
    //   旧规则: 强制 NORMAL (注释: "45cm = 2.25 grid < 3 grid, 起步摩擦稳 / 末端不冲").
    //   新规则: 1 格 (含斜 1 格, 当前 solver 不输出但公式覆盖) → SHORT; ≥2 格 → NORMAL.
    //   行为变化: 无. 发车段实际距离 45/40cm → 四舍五入到 grid 整数 2 → euclid_sq = 4 > 2 → NORMAL.
    //     (45cm / 20cm = 2.25, +0.5 后 round = 2; 40cm / 20cm = 2.0, +0.5 后 round = 2).
    //     跟旧强制 NORMAL 完全一致. 改成公式判定是为未来"如果发车距离调整成 1 格"时
    //     自动走 SHORT (e.g. 调试用短距发车), 跟 solver 路径同步.
    {
        int dx_grid = (int)(d_Y_global / GRID_Y_UNIT + (d_Y_global >= 0 ? 0.5f : -0.5f));  // 物理 Y → grid row
        int dy_grid = (int)(d_X_global / GRID_X_UNIT + (d_X_global >= 0 ? 0.5f : -0.5f));  // 物理 X → grid col
        motion_set_segment_profile(dx_grid, dy_grid, VIS_GUIDE_SOLVER_ACTION_CLASS_MOVE);
    }
    move_result = move_to_position_continuous(target_x, target_y);
    move_stop(); // 确保停止

#if IMU_GYRO_OFFSET_RECALIB_ENABLED
    // [gyro-recalib 2026-08-16] 第二/三次发车 (g_auto_run_count != 0) 驶出发车区停稳后，
    //   在后续"等有效图 + 求解"静止窗口内并行复标定陀螺零漂。非阻塞触发，不影响本线程节奏。
    //   放在 move_stop() 之后、所有结果分支之前: 图就绪快速路径 / 等图路径 / 失败路径同一入口，
    //   采样中若检测到车在旋转会自动放弃并保留旧零偏 (实现见 zf_device_imu963ra.c)。
    if (g_auto_run_count != 0) {
        imu_gyro_offset_recalib_request();
    }
#endif

   if (g_start_zone_map_ready_pending != 0u) {
#if POST_LEVEL_SPIN_RETURN_ENABLED
       if (semantic_post_level_spin_return_should_run()) {
           req_map_target = 0;
           g_start_zone_map_ready_pending = 0u;
       } else
#endif
       {
       LOG_I("[NOMAP] Valid map became ready during departure. Finish handoff now.\r\n");
       start_zone_handoff_complete_with_valid_map();
       return;
       }
   }

   if (move_result != MOVE_RESULT_REACHED) {
       int target_x_scaled = (int)(fabsf(target_x) * 100.0f + 0.5f);
       int target_y_scaled = (int)(fabsf(target_y) * 100.0f + 0.5f);
       LOG_I("[NOMAP] Departure failed: %s target=(%s%d.%02d, %s%d.%02d)\r\n",
                  move_result_name(move_result),
                  (target_x < 0.0f) ? "-" : "",
                  target_x_scaled / 100,
                  target_x_scaled % 100,
                  (target_y < 0.0f) ? "-" : "",
                  target_y_scaled / 100,
                  target_y_scaled % 100);
       second_departure_set_error(SD_ERR_DEPARTURE_MOVE_FAIL, move_result_name(move_result));
       start_zone_handoff_fail_and_reset("departure move failed", "发车失败 等待重试");
       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, RED, "发车失败:%s", move_result_name(move_result));
       if (semantic_manual_is_enabled()) {
           LOG_I("[MANUAL] Leave-start-zone failed. Keep current state for operator retry.\r\n");
       }
       return;
   }

#if POST_LEVEL_SPIN_RETURN_ENABLED
   if (semantic_post_level_spin_return_should_run()) {
       LOG_I("[POST-LEVEL] departure complete, skip map/solve, start spin-return\r\n");
       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "终场 原地旋转");
       req_map_target = 0;
       g_start_zone_map_ready_pending = 0u;
       start_zone_handoff_set_state(START_ZONE_HANDOFF_IDLE,
                                    "post-level spin return, no map request",
                                    YELLOW,
                                    "终场 旋转返航");
       semantic_post_level_spin_return_begin();
       return;
   }
#endif

   if (handoff_mode == START_ZONE_HANDOFF_MODE_OFF) {
       LOG_I("[NOMAP] Handoff mode OFF: departure complete, request map after stop.\r\n");
       openmv_set_find_map_mode_normal();
       start_zone_handoff_enter_wait_map_after_stop("handoff mode off, request map after full departure stop",
                                                    "停稳后 等有效图",
                                                    1u);
       return;
   }

   if (start_zone_handoff_get_state() == START_ZONE_HANDOFF_DEPARTING_LEGACY) {
       LOG_I("[NOMAP] Conservative gate rejected departure map. Reacquire map after stop.\r\n");
       start_zone_handoff_enter_wait_map_after_stop("conservative fallback to legacy flow, reacquire map after stop",
                                                    "保守回退 停稳拿图",
                                                    1u);
       return;
   }

   LOG_I("[NOMAP] Departure reached max distance. Waiting valid map without blind moving.\r\n");
   start_zone_handoff_enter_wait_map_after_stop("max departure distance reached, keep waiting valid map",
                                                "到上限 等有效图",
                                                0u);
}

void trigger_leave_start_zone(void) {
#if POST_LEVEL_SPIN_RETURN_ENABLED
   if (start_zone_match_is_halted()) {
       LOG_I("[POST-LEVEL] match halted, ignore leave-start trigger\n");
       return;
   }
#endif
   rt_thread_t existing_tid = rt_thread_find("leave_st");
   if (existing_tid != RT_NULL) {
       int wait_pass;

       LOG_I("Warning: leave_start is already running; requesting cooperative stop.\n");
       motion_cancel_request();
       for (wait_pass = 0; wait_pass < 4; wait_pass++) {
           rt_thread_mdelay(5);
           existing_tid = rt_thread_find("leave_st");
           if (existing_tid == RT_NULL) {
               break;
           }
       }
       if (existing_tid != RT_NULL) {
           LOG_I("Warning: leave_start did not exit within 20ms; duplicate start rejected.\n");
           return;
       }
   }

   second_departure_error_clear();
   start_zone_handoff_set_state(START_ZONE_HANDOFF_TRIGGERING_DEPARTURE,
                                "stable NOMAP confirmed, launching leave-start thread",
                                PINK,
                                "无地图 准备发车");
   openmv_set_find_map_mode_startzone();

   rt_thread_t tid = rt_thread_create("leave_st", leave_start_zone_thread_entry, RT_NULL, 2048, 17, 10);
   if (tid != RT_NULL) {
       rt_thread_startup(tid);
   } else {
       LOG_I("Error: Failed to create leave_start thread!\n");
       second_departure_set_error(SD_ERR_THREAD_CREATE_FAIL, "leave_start thread create failed");
       start_zone_handoff_set_state(START_ZONE_HANDOFF_ARMED_WAIT_NOMAP,
                                    "leave-start thread create failed, re-arm NOMAP trigger",
                                    RED,
                                    "发车线程失败");
   }
}

static void openmv_map_thread_entry(void* parameter) {
   char local_buf[256];
   char uart4_line[UART4_RX_BUF_SIZE];
   char uart5_line[UART5_RX_BUF_SIZE];
   uint32_t last_uart4_drop_report = 0;
   uint32_t last_uart5_drop_report = 0;
   /* 码 1 (UART8_SILENT_BOOT / 地图串口): 启动后 5s 内 UART8 0 字节, 摄像头未上电/接线断/波特率错。
    * 只触发一次, uart8_rx_index>0 即拆除哨兵; 5s 后无论是否触发都拆除, 避免比赛运行期
    * 视觉短暂静默误鸣。性能轻量: 5s 窗口内每 20ms 仅 1 tick 比较, 拆除后该分支永不再走;
    * 比原版每 20ms 跑 (now-boot)*1000/TPS 的 64-bit 乘除省一个数量级。
    *
    * boot 重发机制 (2026-06-30 修码 1 误触): 摄像头(OpenART) boot 明显慢于 MCU, serial_uart_init
    * 末尾发的首条 MODE:STARTZONE 常在摄像头 UART(12) 构造前到达而丢失; 且摄像头完全被动
    * (HEARTBEAT_EVERY=0, ENABLE_FPS_UART=False), 收不到命令就零字节输出。故哨兵仍 armed 期间
    * 每 BOOT_MODE_RESEND_INTERVAL_MS 重发一次 MODE:STARTZONE, 让摄像头 boot 完成首帧即可读到
    * 命令回 MODE_ACK 拆除哨兵。摄像头真挂时重发也收不到回包, 5s 后照常鸣码 1 (真报保留)。
    * 拆除后 armed=false, 重发分支永不再走, 运行期零开销。 */
   const rt_tick_t boot_silence_deadline = rt_tick_get() +
       (rt_tick_t)((5000u * RT_TICK_PER_SECOND) / 1000u);
   bool boot_silence_check_armed = true;
   const rt_tick_t boot_mode_resend_interval_ticks =
       (rt_tick_t)((BOOT_MODE_RESEND_INTERVAL_MS * RT_TICK_PER_SECOND) / 1000u);
   rt_tick_t last_boot_mode_send_tick = rt_tick_get();  /* serial_uart_init 末尾刚发过一次, 这里作为基准 */
   /* 码 6 第三处 (VISUAL_DATA_FAIL): 运行期 ABS 断流监测。曾收过 ABS 后, 距上次 > 3s 即触发。
    * 不依赖 omvpath_busy (跨模块 static 不暴露), 以"曾收过 ABS"作为车在工作的隐含前提;
    * 静止段未识别地图也算 ABS 链路问题, 码 6 合理。abs_stale_reported 保证一次连续
    * 断流只累计一个来源事件；收到新 ABS 恢复后才重新布防。 */
   const rt_tick_t abs_stale_threshold_ticks = (rt_tick_t)((3000u * RT_TICK_PER_SECOND) / 1000u);
   bool abs_stale_reported = false;
   omvmap_heartbeat_mark(OMVMAP_STAGE_LOOP_ENTRY);
   while (1) {
       omvmap_heartbeat_mark(OMVMAP_STAGE_LOOP_ENTRY);
       /* 启动哨兵: 见到字节 -> 拆除; 5s 到期仍 0 字节 -> 码 1。
        * deadline 减法的最高位 = 0 表示 now >= deadline (无符号回绕安全, 32-bit tick) */
       if (boot_silence_check_armed) {
           if (uart8_rx_index != 0) {
               boot_silence_check_armed = false;
           } else if (((rt_tick_t)(rt_tick_get() - boot_silence_deadline)) <
                      (rt_tick_t)0x80000000u) {
               buzzer_set_persistent_error(BUZZ_DIGIT_UART8_SILENT_BOOT);
               LOG_I("[UART8] boot silence: no byte in 5s, camera link suspect\r\n");
               boot_silence_check_armed = false;
           }
       }
       /* boot 重发 MODE:STARTZONE: 仅哨兵 armed 期间, 每间隔重发一次。
        * 摄像头 boot 慢于 MCU 时兜住首帧丢失; 收到任意字节后 armed 已 false, 此分支不再走。 */
       if (boot_silence_check_armed &&
           (rt_tick_t)(rt_tick_get() - last_boot_mode_send_tick) >= boot_mode_resend_interval_ticks) {
           openmv_set_find_map_mode_startzone();
           last_boot_mode_send_tick = rt_tick_get();
       }

       /* 码 6 (VISUAL_DATA_FAIL) 运行期 ABS 断流监测: 曾收过 ABS 但距上次 > 3s。
        * 每次连续断流只记录一次来源；新关启动时 omvpath_thread_entry 会 clear 声音，
        * 来源累计保留用于赛后定位。 */
       {
           uint32_t abs_last = openmv_abs_update_tick_ms;
           if (abs_last != 0u &&
               (rt_tick_t)(rt_tick_get() - abs_last) > abs_stale_threshold_ticks) {
               if (!abs_stale_reported) {
                   abs_stale_reported = true;
                   openmv_report_visual_data_fail(BUZZ_VISUAL_FAIL_RUNTIME_ABS_STALE);
               } else {
                   /* 保持旧语义：连续断流不重复计数，但若其他莫斯码覆盖码 6，
                    * 下一轮仍重新置回视觉故障，直到 ABS 恢复后解除布防。 */
                   buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_DATA_FAIL);
               }
           } else {
               abs_stale_reported = false;
           }
       }

       // 每次取字节前原子检查溢出；恢复发生时立即终止本轮，禁止解析不可信积压。
       {
           uint8 uart8_drain_aborted = 0u;
           omvmap_heartbeat_mark(OMVMAP_STAGE_UART8_DRAIN);
           while (1) {
               uint8 b = 0u;
               Uart8PopResult pop_result = uart8_pop_byte_or_recover(&b);

               if (pop_result == UART8_POP_EMPTY) {
                   break;
               }
               if (pop_result == UART8_POP_OVERFLOW_RECOVERED) {
                   uart8_drain_aborted = 1u;
                   break;
               }
               openmv_feed_byte(b);
           }
           if (uart8_drain_aborted) {
               rt_thread_mdelay(20);
               continue;
           }
       }

       // UART5 物体识别通道
       omvmap_heartbeat_mark(OMVMAP_STAGE_UART5_DRAIN);
       while (uart5_pop_line(uart5_line, sizeof(uart5_line))) {
           openmv_handle_uart5_line(uart5_line);
       }

       if (uart5_msg_queue_drop_count != last_uart5_drop_report) {
           LOG_I("[UART5] line queue drop_count=%u\r\n",
                      (unsigned int)uart5_msg_queue_drop_count);
           last_uart5_drop_report = uart5_msg_queue_drop_count;
       }

       // UART4 数字识别通道
       omvmap_heartbeat_mark(OMVMAP_STAGE_UART4_DRAIN);
       while (uart4_pop_line(uart4_line, sizeof(uart4_line))) {
           openmv_handle_uart4_line(uart4_line);
       }

       if (uart4_msg_queue_drop_count != last_uart4_drop_report) {
           LOG_I("[UART4] line queue drop_count=%u\r\n",
                      (unsigned int)uart4_msg_queue_drop_count);
           last_uart4_drop_report = uart4_msg_queue_drop_count;
       }

       omvmap_heartbeat_mark(OMVMAP_STAGE_BACKGROUND);

       // --- 周期性请求物体识别结果直到获取成功（UART5） ---
       if (object_req_id_target != 0) {
           char req_cmd[48];
           uint32_t current_time = rt_tick_get();
           if (current_time - object_last_req_send_time >= OBJECT_REQ_RETRY_MS) {
               openmv_format_req_cmd(req_cmd, sizeof(req_cmd),
                                     object_req_id_pending_seq);
               uart5_send_cmd(req_cmd);
               object_last_req_send_time = current_time;
           }
       }

       // --- 周期性请求数字识别结果直到获取成功（UART4） ---
       if (digit_req_id_target != 0) {
           char req_cmd[48];
           uint32_t current_time = rt_tick_get();
           if (current_time - digit_last_req_send_time >= DIGIT_REQ_RETRY_MS) {
               openmv_format_req_cmd(req_cmd, sizeof(req_cmd),
                                     digit_req_id_pending_seq);
               uart4_send_cmd(req_cmd);
               digit_last_req_send_time = current_time;
           }
       }

       // --- 周期性请求地图结果直到获取成功 ---
       if (req_map_target != 0) {
           uint32_t current_time = rt_tick_get();
           // 每隔 50ms 尝试请求一次，直到 OpenART 发回稳定真实地图并完成 OK:MAP 握手
           if (current_time - last_req_map_send_time > 50) {
               (void)openmv_uart8_send("REQ:MAP\n");
               // LOG_I("[UART8] (Retry) -> REQ:MAP\n");
               last_req_map_send_time = current_time;
           }
       }
       // ------------------------------------

       if (openmv_map_ready) {
           rt_enter_critical();
           strncpy(local_buf, openmv_map_buf, sizeof(local_buf) - 1);
           local_buf[sizeof(local_buf) - 1] = '\0';
           openmv_map_ready = false;
           openmv_map_busy = false;
           rt_exit_critical();
           
           // 打印接收到的信息及关键标志位，方便调试"准备重扫"后不发车的问题
           extern volatile int start_zone_offset_time_ms;
           
           // 使用 LOG_I 打印到 RT-Thread 终端
           LOG_I("[UART8 MAP] received: %s, req_map=%d, start_zone=%d, last_valid=%d, handoff=%s\n", 
                      local_buf[0]=='N' ? local_buf : "MAP_DATA", 
                      req_map_target, start_zone_offset_time_ms, openmv_last_valid,
                      start_zone_handoff_state_name(start_zone_handoff_get_state()));
                      
           // 同时在屏幕的空闲行显示这些关键标志位
           ipsPhone_show(IPS_X_LEFT, IPS_LINE17, WHITE, "R:%d S:%d V:%d H:%d",
                         req_map_target, start_zone_offset_time_ms, openmv_last_valid,
                         (int)start_zone_handoff_get_state());

#if POST_LEVEL_SPIN_RETURN_ENABLED
           if (start_zone_match_is_halted() ||
               semantic_post_level_spin_return_should_run()) {
               req_map_target = 0;
               openmv_last_valid = false;
               continue;
           }
#endif

           if (openmv_last_valid && strcmp(local_buf, openmv_last_map) == 0) {
               if (return_recheck_is_active()) {
                   if (strcmp(local_buf, "NOMAP") == 0) {
                       (void)openmv_uart8_send("ACK:NOMAP\n");
                       req_map_target = 0;
                       return_recheck_set_state(RETURN_RECHECK_GOT_NOMAP,
                                                "stable NOMAP confirmed during return recheck");
                   } else if (strcmp(local_buf, "NONE") == 0) {
                       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "返航复检 等稳定结果");
                   } else {
                       req_map_target = 0;
                       return_recheck_set_state(RETURN_RECHECK_GOT_VALID_MAP,
                                                "stable valid map confirmed during return recheck");
                   }
                   openmv_last_valid = false;
               } else if (strcmp(local_buf, "NOMAP") == 0) {
                   StartZoneHandoffState handoff_state = start_zone_handoff_get_state();
                   (void)openmv_uart8_send("ACK:NOMAP\n");

#if LEVEL_TASK_VERIFY_ENABLED
                   /* 核验态: 关卡墙体已消失时摄像头发 NOMAP, 视为无箱完成图。 */
                   if (semantic_level_task_verify_is_pending() &&
                       start_zone_handoff_is_waiting_valid_map(handoff_state)) {
                       char empty_map[256] = {0};
                       if (start_zone_build_level_verify_empty_map(empty_map,
                                                                   sizeof(empty_map))) {
                           req_map_target = 0;
                           start_zone_handoff_accept_valid_map_payload(empty_map);
                           start_zone_handoff_complete_with_valid_map();
                           openmv_last_valid = false;
                           continue;
                       }
                       LOG_I("[LEVEL-VERIFY] stable NOMAP but cannot build empty map, keep waiting\n");
                   }
#endif

                   if (start_zone_handoff_can_trigger_departure(handoff_state)) {
                       req_map_target = 0;
                       // 仅在确认仍处于发车区时下发安全空地图，避免在发车途中反复重置缓存/初始位姿。
                       {
                           const int fallback_row_g0 = 6;
                           const int fallback_col_g0 = 8;
                           char empty_map[256] = {0};
                           int idx = 0;
                           for (int r = 0; r < 12; r++) {
                               for (int c = 0; c < 16; c++) {
                                   if (r == fallback_row_g0 && c == fallback_col_g0) empty_map[idx++] = '@';
                                   else empty_map[idx++] = '-';
                               }
                               empty_map[idx++] = '\n';
                           }
                           empty_map[idx] = '\0';
                           wifi_spi_queue_map(empty_map, 0u);
                           semantic_update_map_cache(empty_map);
                           semantic_init_solver_position_from_map(empty_map);
                           start_zone_clear_accepted_map_pose_contract();
                           if (!start_zone_record_departure_pose_from_live_abs("stable_nomap_before_depart")) {
                               set_current_position_from_grid(fallback_row_g0, fallback_col_g0);
                               LOG_I("[NOMAP] No fresh ABS at stable NOMAP; explicit fallback grid_g0=(%d,%d).\n",
                                          fallback_row_g0, fallback_col_g0);
                           }
                       }

                       extern void trigger_leave_start_zone(void);
                       trigger_leave_start_zone();
                   } else if (handoff_state == START_ZONE_HANDOFF_TRIGGERING_DEPARTURE) {
                       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "无地图 准备发车");
                   } else if (handoff_state == START_ZONE_HANDOFF_DEPARTING_WAIT_MAP) {
                       start_zone_handoff_set_state(START_ZONE_HANDOFF_DEPARTING_WAIT_MAP,
                                                    "still NOMAP while departing, keep requesting map",
                                                    YELLOW,
                                                    "发车中 等有效图");
                   } else if (handoff_state == START_ZONE_HANDOFF_DEPARTING_LEGACY) {
                       start_zone_handoff_set_state(START_ZONE_HANDOFF_DEPARTING_LEGACY,
                                                    "still NOMAP while finishing legacy departure",
                                                    YELLOW,
                                                    "发车中 旧逻辑");
                   } else {
                       start_zone_handoff_set_state(START_ZONE_HANDOFF_WAIT_MAP_AFTER_STOP,
                                                    "still NOMAP after stop, hold and wait",
                                                    YELLOW,
                                                    "停稳后 等有效图");
                   }

                   // 对于 NOMAP，我们不重置防抖状态，这样可以持续稳定地处理 NOMAP 或等待真地图。
               } else if (strcmp(local_buf, "NONE") == 0) {
                   StartZoneHandoffState handoff_state = start_zone_handoff_get_state();
                   if (handoff_state == START_ZONE_HANDOFF_DEPARTING_WAIT_MAP) {
                       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "发车中 等稳定真图");
                   } else if (handoff_state == START_ZONE_HANDOFF_DEPARTING_LEGACY) {
                       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "发车中 旧逻辑");
                   } else if (handoff_state == START_ZONE_HANDOFF_WAIT_MAP_AFTER_STOP ||
                              handoff_state == START_ZONE_HANDOFF_MAP_READY) {
                       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "停稳后 等稳定真图");
                   } else if (handoff_state == START_ZONE_HANDOFF_TRIGGERING_DEPARTURE) {
                       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "无地图 准备发车");
                   } else {
                       ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "等待有效地图...");
                   }
                   // NONE 不重置防抖状态，让其自然过渡
               } else {
                   // 收到了真实的有效地图
                   StartZoneHandoffState handoff_state = start_zone_handoff_get_state();

                   /* [empty-map-guard 2026-08-17] 正常关卡期空图前置拒绝:
                    * 无箱载荷不当"有效地图": 不 accept、不发 OK:MAP (相机因此留在
                    * FIND_MAP 持续重识别, committed 空图会被识别恢复后的真图自动
                    * 覆盖)、不触发发车/handoff; req_map_target 保持, 小车原地
                    * 干等真图。查漏期 (count >= GAME_LEVEL_COUNT) 空图合法放行,
                    * 走下方原逻辑。
                    * [level-task-verify] 核验态空图同样放行 (本关完成确认)。
                    * 防抖重置由本分支尾部统一执行。 */
                    if (!map_payload_has_box_char(local_buf) &&
                        semantic_empty_map_should_reject()) {
                        static uint32_t s_empty_map_reject_count = 0u;
                        ++s_empty_map_reject_count;
                        if (s_empty_map_reject_count % 20u == 1u) {
                            LOG_I("[START-HANDOFF] empty map rejected %u times (no box char, auto_run=%d), keep waiting valid map\r\n",
                                      (unsigned int)s_empty_map_reject_count,
                                      g_auto_run_count);
                        }
                        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "空图忽略 等有效图");
                    } else if (handoff_state == START_ZONE_HANDOFF_ARMED_WAIT_NOMAP) {
                        // 2026-06-02 fix: 二次发车重扫 (state=ARMED_WAIT_NOMAP) 时,
                        //   OpenART 一直送 valid map (车在 dock 中心, 摄像头能看见 AprilTag),
                        //   永远不会送 NOMAP, 触发不了发车线程, 永远卡死
                        //   把 valid map 当 "发车" 信号, 跟 NOMAP 一样走 trigger_leave_start_zone
                        req_map_target = 0;
                        start_zone_record_departure_pose_from_live_abs("stable_validmap_before_depart");
                        trigger_leave_start_zone();
                    } else if (start_zone_handoff_is_waiting_valid_map(handoff_state)) {
                        if (handoff_state == START_ZONE_HANDOFF_DEPARTING_WAIT_MAP) {
                            StartZoneHandoffMode handoff_mode = start_zone_handoff_get_mode();
                            if (handoff_mode == START_ZONE_HANDOFF_MODE_CONSERVATIVE) {
                                float body_speed_cmps = 0.0f;
                                float pose_speed_cmps = 0.0f;
                                int body_speed_scaled = 0;
                                int pose_speed_scaled = 0;
                                int cmd_thr_scaled = 0;
                                int pose_thr_scaled = 0;
                                int gate_allow = start_zone_handoff_conservative_gate_allow(&body_speed_cmps,
                                                                                            &pose_speed_cmps);
                                body_speed_scaled = (int)(fabsf(body_speed_cmps) * 100.0f + 0.5f);
                                pose_speed_scaled = (int)(fabsf(pose_speed_cmps) * 100.0f + 0.5f);
                                cmd_thr_scaled = (int)(fabsf(START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS) * 100.0f + 0.5f);
                                pose_thr_scaled = (int)(fabsf(START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS) * 100.0f + 0.5f);
                                LOG_I("[START-HANDOFF][CONSERVATIVE] gate=%s body_speed=%s%d.%02d pose_speed=%s%d.%02d thr=(%s%d.%02d,%s%d.%02d)\n",
                                           gate_allow ? "ALLOW" : "REJECT",
                                           (body_speed_cmps < 0.0f) ? "-" : "",
                                           body_speed_scaled / 100,
                                           body_speed_scaled % 100,
                                           (pose_speed_cmps < 0.0f) ? "-" : "",
                                           pose_speed_scaled / 100,
                                           pose_speed_scaled % 100,
                                           (START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS < 0.0f) ? "-" : "",
                                           cmd_thr_scaled / 100,
                                           cmd_thr_scaled % 100,
                                           (START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS < 0.0f) ? "-" : "",
                                           pose_thr_scaled / 100,
                                           pose_thr_scaled % 100);
                                if (!gate_allow) {
                                    req_map_target = 0;
                                    start_zone_handoff_set_state(START_ZONE_HANDOFF_DEPARTING_LEGACY,
                                                                 "conservative gate rejected seamless handoff, continue full departure",
                                                                 YELLOW,
                                                                 "保守回退 继续发车");
                                    openmv_last_valid = false;
                                    continue;
                                }
                            }

                            start_zone_handoff_accept_valid_map_payload(local_buf);
                            g_start_zone_map_ready_pending = 1u;
                            start_zone_handoff_set_state(START_ZONE_HANDOFF_MAP_READY,
                                                         "valid map stable during departure, request stop for handoff",
                                                         GREEN,
                                                         "已拿图 收口中");
                            motion_cancel_request();
                        } else if (handoff_state == START_ZONE_HANDOFF_DEPARTING_LEGACY) {
                            LOG_I("[START-HANDOFF][%s] Ignore departure map and keep legacy flow until stop.\n",
                                       start_zone_handoff_mode_name(start_zone_handoff_get_mode()));
                        } else {
                            start_zone_handoff_accept_valid_map_payload(local_buf);
                            start_zone_handoff_complete_with_valid_map();
                        }
                    } else {
                        start_zone_handoff_accept_valid_map_payload(local_buf);
                    }
                   
                   // 真实地图处理完毕，重置防抖状态，为下一次可能的新地图做准备
                   openmv_last_valid = false;
               }
           } else {
               strncpy(openmv_last_map, local_buf, sizeof(openmv_last_map) - 1);
               openmv_last_map[sizeof(openmv_last_map) - 1] = '\0';
               openmv_last_valid = true;
           }
       }
       // ---- 二次发车超时检测 ----
       {
           static uint32_t sd_armed_enter_tick = 0;
           static uint8_t  sd_last_handoff_state = 0xFF;
           StartZoneHandoffState hs = start_zone_handoff_get_state();

           if (hs != sd_last_handoff_state) {
               if (hs == START_ZONE_HANDOFF_ARMED_WAIT_NOMAP) {
                   sd_armed_enter_tick = rt_tick_get();
               }
               sd_last_handoff_state = (uint8_t)hs;
           }

           if (g_start_zone_handoff_debug_paused) {
               sd_armed_enter_tick = rt_tick_get();
           } else if (hs == START_ZONE_HANDOFF_ARMED_WAIT_NOMAP && sd_armed_enter_tick != 0) {
               uint32_t elapsed_ms = (uint32_t)((rt_tick_get() - sd_armed_enter_tick) * 1000u / RT_TICK_PER_SECOND);
               if (elapsed_ms > SD_ARMED_NOMAP_TIMEOUT_MS) {
                   second_departure_set_error(SD_ERR_ARMED_NOMAP_TIMEOUT, "NOMAP not received within timeout");
                   LOG_I("[SD-ERR] ARMED_WAIT_NOMAP timeout %dms > %dms, handoff stuck\n",
                              (int)elapsed_ms, (int)SD_ARMED_NOMAP_TIMEOUT_MS);
                   /* 码 2 (..▬▬▬): 60s 未收到 NOMAP, 摄像头无响应或电源/接线问题。
                    * buzzer 层 5s 同 digit 限频会避免被反复打印路径刷屏 (见 buzzer.c)。 */
                   buzzer_set_persistent_error(BUZZ_DIGIT_ARMED_NOMAP_TIMEOUT);
                   // 不自动重置状态机，仅报错。让用户通过屏幕看到问题。
                   sd_armed_enter_tick = rt_tick_get(); // 重置计时避免反复打印
               }
           }
       }

       omvmap_heartbeat_mark(OMVMAP_STAGE_SLEEP);
       rt_thread_mdelay(20);
   }
}

#if OMVMAP_WATCHDOG_ENABLED
static void omvmap_watchdog_thread_entry(void *parameter)
{
   const rt_tick_t timeout_ticks = rt_tick_from_millisecond(OMVMAP_WATCHDOG_TIMEOUT_MS);

   (void)parameter;
   while (1) {
       uint32_t now_tick = (uint32_t)rt_tick_get();
       uint32_t heartbeat_tick = s_omvmap_heartbeat_tick;
       uint32_t reference_tick = (s_omvmap_heartbeat_seq != 0u)
           ? heartbeat_tick
           : s_omvmap_start_tick;
       rt_tick_t age_ticks = (rt_tick_t)(now_tick - reference_tick);

       if (s_omvmap_expected != 0u && age_ticks > timeout_ticks) {
           if (s_omvmap_watchdog_stale == 0u) {
               rt_thread_t tid = rt_thread_find("omvmap");
               s_omvmap_watchdog_stale = 1u;
               buzzer_latch_continuous_alarm(BUZZ_CONTINUOUS_ALARM_OMVMAP_STALL);
               LOG_I("[OMVWD] omvmap heartbeat timeout age=%lums seq=%lu stage=%u(%s) thread=%p; continuous alarm latched\r\n",
                     (unsigned long)omvmap_tick_age_ms(now_tick, reference_tick),
                     (unsigned long)s_omvmap_heartbeat_seq,
                     (unsigned int)s_omvmap_stage,
                     omvmap_stage_name(s_omvmap_stage),
                     tid);
           }
           /* 若故障尚未恢复，shell 手动 clear 后下一监控周期会重新锁存。 */
           if (buzzer_get_continuous_alarm() == BUZZ_CONTINUOUS_ALARM_NONE) {
               buzzer_latch_continuous_alarm(BUZZ_CONTINUOUS_ALARM_OMVMAP_STALL);
           }
       } else if (s_omvmap_watchdog_stale != 0u) {
           s_omvmap_watchdog_stale = 0u;
           LOG_I("[OMVWD] omvmap heartbeat resumed seq=%lu stage=%u(%s); alarm remains latched until clear\r\n",
                 (unsigned long)s_omvmap_heartbeat_seq,
                 (unsigned int)s_omvmap_stage,
                 omvmap_stage_name(s_omvmap_stage));
       }

       rt_thread_mdelay(OMVMAP_WATCHDOG_PERIOD_MS);
   }
}

static void serial_uart_start_omvmap_watchdog_if_needed(void)
{
   rt_base_t level;
   rt_thread_t tid;

   level = rt_hw_interrupt_disable();
   if (s_omvmap_watchdog_starting != 0u) {
       rt_hw_interrupt_enable(level);
       return;
   }
   s_omvmap_watchdog_starting = 1u;
   rt_hw_interrupt_enable(level);

   if (rt_thread_find("omvwd") == RT_NULL) {
       /* 优先级 10 高于 omvmap(11)，确保 omvmap 忙循环时 watchdog 仍能抢占并拉高 GPIO。 */
       tid = rt_thread_create("omvwd", omvmap_watchdog_thread_entry,
                              RT_NULL, 2048, 10, 10);
       if (tid != RT_NULL) {
           rt_thread_startup(tid);
       } else {
           buzzer_set_system_fault(BUZZ_SYSTEM_FAULT_OMVWD_THREAD);
           LOG_I("[BOOT] omvmap watchdog create FAILED, code 8\r\n");
       }
   }

   level = rt_hw_interrupt_disable();
   s_omvmap_watchdog_starting = 0u;
   rt_hw_interrupt_enable(level);
}
#endif

static void serial_uart_start_omvmap_if_needed(void)
{
   rt_base_t level;
   rt_thread_t tid;

   level = rt_hw_interrupt_disable();
   if (s_omvmap_thread_starting != 0u) {
       rt_hw_interrupt_enable(level);
       return;
   }
   s_omvmap_thread_starting = 1u;
   rt_hw_interrupt_enable(level);

   if (rt_thread_find("omvmap") == RT_NULL) {
#if OMVMAP_WATCHDOG_ENABLED
       s_omvmap_start_tick = (uint32_t)rt_tick_get();
       s_omvmap_heartbeat_tick = 0u;
       s_omvmap_heartbeat_seq = 0u;
       s_omvmap_stage = (uint8_t)OMVMAP_STAGE_NOT_STARTED;
#endif
       tid = rt_thread_create("omvmap", openmv_map_thread_entry,
                              RT_NULL, 8192, 11, 10);
       if (tid != RT_NULL) {
#if OMVMAP_WATCHDOG_ENABLED
           s_omvmap_expected = 1u;
#endif
           rt_thread_startup(tid);
       } else {
           buzzer_set_system_fault(BUZZ_SYSTEM_FAULT_OMVMAP_THREAD);
           LOG_I("[BOOT] omvmap thread create FAILED, vision link dead, code 8\r\n");
       }
   } else {
#if OMVMAP_WATCHDOG_ENABLED
       s_omvmap_expected = 1u;
#endif
   }

#if OMVMAP_WATCHDOG_ENABLED
   serial_uart_start_omvmap_watchdog_if_needed();
#endif

   level = rt_hw_interrupt_disable();
   s_omvmap_thread_starting = 0u;
   rt_hw_interrupt_enable(level);
}
/**
* @brief UART4 接收中断回调
* @param base    LPUART 基地址
* @param handle  LPUART 句柄
* @param status  中断状态
* @param userData 用户数据（未使用）
* @details
*   - 接收字节并组装为单行消息；
*   - 遇到换行符 '\n' 时，将完整一行压入 UART4 环形消息队列；
*   - 工作线程逐行出队解析，避免连续多帧到达时互相覆盖。
*/
void openmv_uart4_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData) {
 if (kStatus_LPUART_RxHardwareOverrun == status ||
     kStatus_LPUART_RxRingBufferOverrun == status) {
   uart4_hw_overrun_count++;
   uart4_rx_line_len = 0u;
   uart4_rx_line_buf[0] = '\0';
   uart4_rx_line_overflow = 1u;
 } else if (kStatus_LPUART_RxIdle == status) {
   if (rx4_byte == '\r') {
     // 统一以 '\n' 作为行结束符，丢弃 CR。
   } else if (rx4_byte == '\n') {
     if (!uart4_rx_line_overflow && uart4_rx_line_len > 0u) {
       if (uart4_msg_queue_count < UART4_RX_MSG_QUEUE_SIZE) {
         strncpy(uart4_msg_queue[uart4_msg_queue_write_index],
                 uart4_rx_line_buf,
                 UART4_RX_BUF_SIZE - 1u);
         uart4_msg_queue[uart4_msg_queue_write_index][UART4_RX_BUF_SIZE - 1u] = '\0';
         uart4_msg_queue_write_index++;
         if (uart4_msg_queue_write_index >= UART4_RX_MSG_QUEUE_SIZE) {
           uart4_msg_queue_write_index = 0;
         }
         uart4_msg_queue_count++;
       } else {
         uart4_msg_queue_drop_count++;
       }
     } else if (uart4_rx_line_overflow) {
       uart4_msg_queue_drop_count++;
     }

     uart4_rx_line_len = 0u;
     uart4_rx_line_buf[0] = '\0';
     uart4_rx_line_overflow = 0u;
   } else if (!uart4_rx_line_overflow) {
     if (uart4_rx_line_len < (UART4_RX_BUF_SIZE - 1u)) {
       uart4_rx_line_buf[uart4_rx_line_len++] = (char)rx4_byte;
       uart4_rx_line_buf[uart4_rx_line_len] = '\0';
     } else {
       uart4_rx_line_overflow = 1u;
     }
   }
 }
 handle->rxDataSize = openart4_receivexfer.dataSize;
 handle->rxData = openart4_receivexfer.data;
}


//======= UART5 物体识别通道接收中断回调
void openmv_uart5_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData) {
 if (kStatus_LPUART_RxHardwareOverrun == status ||
     kStatus_LPUART_RxRingBufferOverrun == status) {
   uart5_hw_overrun_count++;
   uart5_rx_line_len = 0u;
   uart5_rx_line_buf[0] = '\0';
   uart5_rx_line_overflow = 1u;
 } else if (kStatus_LPUART_RxIdle == status) {
   if (rx5_byte == '\r') {
   } else if (rx5_byte == '\n') {
     if (!uart5_rx_line_overflow && uart5_rx_line_len > 0u) {
       if (uart5_msg_queue_count < UART5_RX_MSG_QUEUE_SIZE) {
         strncpy(uart5_msg_queue[uart5_msg_queue_write_index],
                 uart5_rx_line_buf,
                 UART5_RX_BUF_SIZE - 1u);
         uart5_msg_queue[uart5_msg_queue_write_index][UART5_RX_BUF_SIZE - 1u] = '\0';
         uart5_msg_queue_write_index++;
         if (uart5_msg_queue_write_index >= UART5_RX_MSG_QUEUE_SIZE) {
           uart5_msg_queue_write_index = 0;
         }
         uart5_msg_queue_count++;
       } else {
         uart5_msg_queue_drop_count++;
       }
     } else if (uart5_rx_line_overflow) {
       uart5_msg_queue_drop_count++;
     }

     uart5_rx_line_len = 0u;
     uart5_rx_line_buf[0] = '\0';
     uart5_rx_line_overflow = 0u;
   } else if (!uart5_rx_line_overflow) {
     if (uart5_rx_line_len < (UART5_RX_BUF_SIZE - 1u)) {
       uart5_rx_line_buf[uart5_rx_line_len++] = (char)rx5_byte;
       uart5_rx_line_buf[uart5_rx_line_len] = '\0';
     } else {
       uart5_rx_line_overflow = 1u;
     }
   }
 }
 handle->rxDataSize = openart5_receivexfer.dataSize;
 handle->rxData = openart5_receivexfer.data;
}


//======= UART8地图接收中断回调
void openart_uart8_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData) {
   // 收到一个字节
   if (kStatus_LPUART_RxHardwareOverrun == status ||
       kStatus_LPUART_RxRingBufferOverrun == status) {
       s_uart8_hw_overrun_count++;
       s_uart8_hw_overrun_flag = 1u;
       s_uart8_drop_until_newline = 1u;
       openmv_abs_gone_stale = 1u;
   } else if (kStatus_LPUART_RxIdle == status) {
       s_uart8_rx_byte_count++;
       s_uart8_last_rx_tick = (uint32_t)rt_tick_get();
       /* 码 8 (SYSTEM_FAULT) ring overflow 检测: 写指针即将追上读指针 (差 1 槽即满)。
        * ISR 上下文不能调 buzzer (用 mailbox 走 RTOS), 仅置 flag, omvmap 线程消费置 buzzer。
        * 一旦溢出, 视觉数据丢字节, 后续 ABS/MAP 帧解析会乱码。 */
       uint16_t next_write = uart8_rx_index + 1u;
       if (next_write >= UART8_RX_BUF_SIZE) next_write = 0u;

       if (s_uart8_drop_until_newline) {
           if (rx8_byte == '\n' || rx8_byte == '\r') {
               // 只有成功写入分隔符后才恢复，保证残缺前缀不会和下一行拼接。
               if (next_write != uart8_rx_read_index) {
                   uart8_rx_buf[uart8_rx_index] = rx8_byte;
                   uart8_rx_index = next_write;
                   s_uart8_drop_until_newline = 0u;
               }
           }
       } else if (next_write == uart8_rx_read_index) {
           s_uart8_ring_overflow_count++;
           g_uart8_ring_overflow_flag = 1u;
           s_uart8_drop_until_newline = 1u;
           openmv_abs_gone_stale = 1u;
       } else {
           uart8_rx_buf[uart8_rx_index] = rx8_byte;
           uart8_rx_index = next_write;
       }
   }
   // 重新提交接收请求
   handle->rxDataSize = openart8_receivexfer.dataSize;
   handle->rxData = openart8_receivexfer.data;
}

/**
* @brief 初始化地图和模型识别结果接收相关串口/显示/蜂鸣器提示
*/
void serial_uart_init(void) 
{
	 rt_base_t level;

	 level = rt_hw_interrupt_disable();
	 if (s_serial_uart_init_state != 0u) {
	    uint8_t current_state = s_serial_uart_init_state;

	    rt_hw_interrupt_enable(level);
	    LOG_I("[BOOT] serial UART init skipped, state=%u\r\n",
	               (unsigned int)current_state);
	    if (current_state == 2u) {
	       serial_uart_start_omvmap_if_needed();
	    }
	    return;
	 }
	 s_serial_uart_init_state = 1u;
	 rt_hw_interrupt_enable(level);

	 s_uart4_tx_mutex = rt_mutex_create("u4tx", RT_IPC_FLAG_PRIO);
	 s_uart5_tx_mutex = rt_mutex_create("u5tx", RT_IPC_FLAG_PRIO);
	 s_uart8_tx_mutex = rt_mutex_create("u8tx", RT_IPC_FLAG_PRIO);
	 if (s_uart4_tx_mutex == RT_NULL ||
	     s_uart5_tx_mutex == RT_NULL ||
	     s_uart8_tx_mutex == RT_NULL) {
	    serial_uart_tx_mutexes_delete();
	    level = rt_hw_interrupt_disable();
	    s_serial_uart_init_state = 0u;
	    rt_hw_interrupt_enable(level);
	    buzzer_set_system_fault(BUZZ_SYSTEM_FAULT_UART_TX_MUTEX);
	    LOG_I("[BOOT] serial UART TX mutex create FAILED, code 8\r\n");
	    return;
	 }

	uart_init(USART_8, 115200, UART8_TX_D16, UART8_RX_D17);
   openart8_receivexfer.data = &rx8_byte;
   openart8_receivexfer.dataSize = 1;
   uart_set_handle(USART_8, &openart8_g_lpuartHandle, openart_uart8_callback, NULL, 0, &rx8_byte, 1);
   NVIC_SetPriority(LPUART8_IRQn, 6);
   uart_rx_irq(USART_8, 1);
   
   // 初始化UART4用于数字识别（TX=C16, RX=C17, 115200）
   uart_init(USART_4, 115200, UART4_TX_C16, UART4_RX_C17);
   openart4_receivexfer.data = &rx4_byte;
   openart4_receivexfer.dataSize = 1;
   uart_set_handle(USART_4, &openart4_g_lpuartHandle, openmv_uart4_callback, NULL, 0, &rx4_byte, 1);
   NVIC_SetPriority(LPUART4_IRQn, 12);
   uart_rx_irq(USART_4, 1);

   // 初始化UART5用于物体识别（TX=C28, RX=C29, 115200）
   uart_init(USART_5, 115200, UART5_TX_C28, UART5_RX_C29);
   openart5_receivexfer.data = &rx5_byte;
   openart5_receivexfer.dataSize = 1;
   uart_set_handle(USART_5, &openart5_g_lpuartHandle, openmv_uart5_callback, NULL, 0, &rx5_byte, 1);
   NVIC_SetPriority(LPUART5_IRQn, 12);
   uart_rx_irq(USART_5, 1);

	 level = rt_hw_interrupt_disable();
	 s_serial_uart_init_state = 2u;
	 rt_hw_interrupt_enable(level);

	ipsPhone_show(IPS_X_LEFT, IPS_LINE0, PINK,"Waiting OpenMV...");
	openmv_set_find_map_mode_startzone();

	 /* Start the consumer only after all UART handles and IRQ priorities are ready. */
	 serial_uart_start_omvmap_if_needed();
   buzzer_try_send(3);
}
MSH_CMD_EXPORT(serial_uart_init, serial_uart_init);

static void uart_status(void)
{
   rt_base_t level;
   uint8_t init_state;
   uint32_t uart4_hw;
   uint32_t uart5_hw;
   uint32_t uart8_hw;
   uint32_t uart8_ring;
   uint32_t uart4_drop;
   uint32_t uart5_drop;
#if OMVMAP_WATCHDOG_ENABLED
   uint32_t omvmap_heartbeat_tick;
   uint32_t omvmap_heartbeat_seq;
   uint32_t omvmap_age_ms;
   uint8_t omvmap_stage;
   uint8_t omvmap_watchdog_stale;
#endif

   level = rt_hw_interrupt_disable();
   init_state = s_serial_uart_init_state;
   uart4_hw = uart4_hw_overrun_count;
   uart5_hw = uart5_hw_overrun_count;
   uart8_hw = s_uart8_hw_overrun_count;
   uart8_ring = s_uart8_ring_overflow_count;
   uart4_drop = uart4_msg_queue_drop_count;
   uart5_drop = uart5_msg_queue_drop_count;
#if OMVMAP_WATCHDOG_ENABLED
   omvmap_heartbeat_tick = s_omvmap_heartbeat_tick;
   omvmap_heartbeat_seq = s_omvmap_heartbeat_seq;
   omvmap_stage = s_omvmap_stage;
   omvmap_watchdog_stale = s_omvmap_watchdog_stale;
#endif
   rt_hw_interrupt_enable(level);

#if OMVMAP_WATCHDOG_ENABLED
   omvmap_age_ms = (omvmap_heartbeat_seq != 0u)
       ? omvmap_tick_age_ms((uint32_t)rt_tick_get(), omvmap_heartbeat_tick)
       : 0u;
#endif

   LOG_I("UART state=%u U4(hw=%lu,qdrop=%lu) U5(hw=%lu,qdrop=%lu) "
              "U8(hw=%lu,ring=%lu) WIFI(qdrop=%lu,ips_replace=%lu)\r\n",
              (unsigned int)init_state,
              (unsigned long)uart4_hw,
              (unsigned long)uart4_drop,
              (unsigned long)uart5_hw,
              (unsigned long)uart5_drop,
              (unsigned long)uart8_hw,
              (unsigned long)uart8_ring,
              (unsigned long)wifi_spi_get_queue_drop_count(),
              (unsigned long)wifi_spi_get_ips_replace_count());
#if OMVMAP_WATCHDOG_ENABLED
   LOG_I("OMVWD expected=%u stale=%u hb_seq=%lu age=%lums stage=%u(%s) alarm=%u\r\n",
         (unsigned int)s_omvmap_expected,
         (unsigned int)omvmap_watchdog_stale,
         (unsigned long)omvmap_heartbeat_seq,
         (unsigned long)omvmap_age_ms,
         (unsigned int)omvmap_stage,
         omvmap_stage_name(omvmap_stage),
         (unsigned int)buzzer_get_continuous_alarm());
#endif
}
MSH_CMD_EXPORT(uart_status, show UART and WiFi queue liveness counters);

static void visual_fault_status(void)
{
   OpenmvVisualFaultContext snapshot;
   rt_base_t level = rt_hw_interrupt_disable();
   snapshot = s_visual_fault_context;
   rt_hw_interrupt_enable(level);

   LOG_I("VISFAULT source=%u(%s) tick=%lu abs_seq=%lu abs_age=%lu "
              "uart8_bytes=%lu byte_age=%lu parse_fail=%u overrun=%lu/%lu\r\n",
              (unsigned int)snapshot.source,
              buzzer_visual_fail_source_name(snapshot.source),
              (unsigned long)snapshot.trigger_tick_ms,
              (unsigned long)snapshot.abs_seq,
              (unsigned long)snapshot.abs_age_ms,
              (unsigned long)snapshot.uart8_rx_bytes,
              (unsigned long)snapshot.uart8_byte_age_ms,
              (unsigned int)snapshot.parse_fail_count,
              (unsigned long)snapshot.uart8_hw_overrun_count,
              (unsigned long)snapshot.uart8_ring_overflow_count);
   LOG_I("VISFAULT break=%lu/%d(%s) age=%lu cstat=0x%02X age=%lu streak=%u "
              "adiag=%u age=%lu streak=%u\r\n",
              (unsigned long)snapshot.abs_break_count,
              (int)snapshot.abs_break_reason,
              openmv_abs_break_reason_label(snapshot.abs_break_reason),
              (unsigned long)snapshot.abs_break_age_ms,
              (unsigned int)snapshot.cstat_flags,
              (unsigned long)snapshot.cstat_age_ms,
              (unsigned int)snapshot.cstat_streak,
              (unsigned int)snapshot.adiag_reason,
              (unsigned long)snapshot.adiag_age_ms,
              (unsigned int)snapshot.adiag_streak);
}
MSH_CMD_EXPORT(visual_fault_status, show last code6 visual link snapshot);
