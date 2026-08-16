#ifndef _buzzer_h
#define _buzzer_h

#include "project_compile_switches.h"
#include "headfile.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BUZZER_PIN B11
extern rt_mailbox_t buzzer_mailbox;

/* ===================== 蜂鸣器物理输出双开关 =====================
 * 蜂鸣器物理输出由两个独立开关共同决定，按音频类别区分语义:
 *
 *   BUZZER_MORSE_ENABLE    = 莫斯码/报警侧: 码 0-9 一次性与持续循环播报、
 *                            omvmap watchdog 持续长鸣、HardFault GPIO bitbang。
 *   BUZZER_FEEDBACK_ENABLE = 普通反馈侧: buzzer_try_send 短鸣 (按键/调试动作/
 *                            普通成功/警告反馈, 50ms*N)。
 *
 * 只有当两个开关都设为 0 时，才是真正的物理输出总开关关闭: 所有蜂鸣器物理输出
 * 完全静音，并且不创建 buzzer 播放线程 (任一开关为 1 都创建播放线程)。
 * 故障计数、状态快照、日志、IPS200PRO 报警详情和 clear/get 查询仍保留。
 *
 * 两个开关只控制声音，不控制 omvmap watchdog 是否运行；若还要编译删除 watchdog
 * 线程和心跳开销，使用 project_compile_switches.h 的 OMVMAP_WATCHDOG_ENABLED。
 */
#define BUZZER_MORSE_ENABLE              1
#define BUZZER_FEEDBACK_ENABLE           1

#if (BUZZER_MORSE_ENABLE != 0) && (BUZZER_MORSE_ENABLE != 1)
#error "BUZZER_MORSE_ENABLE 只支持 0 或 1。"
#endif
#if (BUZZER_FEEDBACK_ENABLE != 0) && (BUZZER_FEEDBACK_ENABLE != 1)
#error "BUZZER_FEEDBACK_ENABLE 只支持 0 或 1。"
#endif

void buzzer_init(void);
void buzzer_try_send(int beep_count);

/* 莫斯码 0-9 数字播放 (一次性, 5s 同 digit 限频)。
 *   buzzer_play_morse_digit(d): 播放单个数字 d ∈ [0,9]
 *   buzzer_play_morse_code(c):  保留接口, 当前 debug 系统不用
 * 时间基: 单位 = 150ms (DOT=1u, DASH=3u, intra=1u, letter=3u, word=7u)
 * 完整一个数字最长约 5*(3+1)+6 = 26u ≈ 3.9s
 * 非阻塞: 入邮箱即返回, 实际播放在 buzzer 线程
 */
void buzzer_play_morse_digit(int digit);
void buzzer_play_morse_code(int code);

/* 持续错误循环播报机制 (v3, 2026-06-29):
 * 调用 buzzer_set_persistent_error(d) 后, buzzer 线程进入"循环播报模式":
 * 每 ~5.5s 重播一次该数字 (3.9s pattern + 1.5s 间隔)。
 * 新错误覆盖旧错误 (last-set wins, 最后停下时的最近故障 = 通常的 root cause)。
 * 一次性 buzzer_play_morse_digit(N) 可临时打断循环 1 轮 (播完继续循环)。
 *
 * 调用 buzzer_clear_persistent_error() 退出循环模式。当前业务链没有主动调用 clear，
 * 因此持续错误会一直循环到被新错误覆盖或设备重启。
 *
 * 用途: 任务执行中途车停下时, 用户期望持续听到错误码以分辨故障类型;
 *      停下时车不动, 循环播报不影响运行。
 */
void buzzer_set_persistent_error(int digit);
void buzzer_clear_persistent_error(void);
int  buzzer_get_persistent_error(void);  /* 查询当前 active error, -1 表示无 */

/* 码 6 来源细分。声音仍统一播放莫斯码 6，来源通过 IPS200PRO、日志和
 * buzzer_status 定位。 */
typedef enum
{
    BUZZ_VISUAL_FAIL_NONE = 0,
    BUZZ_VISUAL_FAIL_RUNTIME_ABS_STALE,
    BUZZ_VISUAL_FAIL_HANDOFF_FRESH_ABS_TIMEOUT,
    BUZZ_VISUAL_FAIL_GUIDE_TOTAL_TIMEOUT,
    BUZZ_VISUAL_FAIL_GUIDE_INVALID_SNAPSHOT,
    BUZZ_VISUAL_FAIL_GUIDE_STALE_RETRY,
    BUZZ_VISUAL_FAIL_SOURCE_COUNT
} buzzer_visual_fail_source_t;

typedef struct
{
    buzzer_visual_fail_source_t last_source;
    uint32_t last_tick_ms;
    uint32_t total_count;
    uint32_t source_count[BUZZ_VISUAL_FAIL_SOURCE_COUNT];
} buzzer_visual_fail_snapshot_t;

void buzzer_set_visual_data_fail(buzzer_visual_fail_source_t source);
const char *buzzer_visual_fail_source_name(buzzer_visual_fail_source_t source);
void buzzer_get_visual_fail_snapshot(buzzer_visual_fail_snapshot_t *snapshot);

/* IPS200PRO 报警/识别事件。关闭总开关后整组类型、状态和函数均不进入目标文件。 */
#if BUZZER_IPS200PRO_DETAIL_ENABLED
#define BUZZER_ALARM_DISPLAY_ROWS 14u
/* 报警单页有 11 个事件行，每行最多压缩显示 4 个识别 ID。历史容量与
 * 物理标签数解耦，避免扩大历史时创建超出屏幕范围的标签。 */
#define BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY 44u
#define BUZZER_ALARM_DISPLAY_LINE_SIZE 48u

#if (BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY > 255u)
#error "BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY must fit in uint8_t count"
#endif

typedef enum
{
    BUZZ_SYSTEM_FAULT_NONE = 0,
    BUZZ_SYSTEM_FAULT_UART8_OVERRUN,
    BUZZ_SYSTEM_FAULT_HANDOFF_ABS_THREAD,
    BUZZ_SYSTEM_FAULT_OMVWD_THREAD,
    BUZZ_SYSTEM_FAULT_OMVMAP_THREAD,
    BUZZ_SYSTEM_FAULT_UART_TX_MUTEX,
    BUZZ_SYSTEM_FAULT_WIFI_INIT_THREAD,
    BUZZ_SYSTEM_FAULT_IMU1_INIT,
    BUZZ_SYSTEM_FAULT_IMU2_INIT,
    BUZZ_SYSTEM_FAULT_SOURCE_COUNT
} buzzer_system_fault_source_t;

typedef enum
{
    BUZZ_ALARM_DISPLAY_EVENT_DIGIT = 0,
    BUZZ_ALARM_DISPLAY_EVENT_CODE,
    BUZZ_ALARM_DISPLAY_EVENT_VISUAL_SOURCE,
    BUZZ_ALARM_DISPLAY_EVENT_SYSTEM_SOURCE,
    BUZZ_ALARM_DISPLAY_EVENT_CONTINUOUS,
    BUZZ_ALARM_DISPLAY_EVENT_OBJECT_ID,
    BUZZ_ALARM_DISPLAY_EVENT_DIGIT_ID
} buzzer_alarm_display_event_kind_t;

typedef struct
{
    uint32_t tick_ms;
    uint16_t code;
    uint8_t kind;
    uint8_t source;
    uint8_t seq;    /* 观察轮内识别序号 (仅 OBJECT_ID/DIGIT_ID 有效, 其余事件为 0) */
} buzzer_alarm_display_event_t;

typedef struct
{
    uint32_t generation;
    uint8_t count;
    buzzer_alarm_display_event_t events[BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY];
} buzzer_alarm_display_snapshot_t;

void buzzer_set_system_fault(buzzer_system_fault_source_t source);
#if IPS200PRO_ALARM_ONLY_ENABLED
void buzzer_alarm_display_record_identification(buzzer_alarm_display_event_kind_t kind,
                                                char id);
#else
#define buzzer_alarm_display_record_identification(kind, id) ((void)(id))
#endif
uint8_t buzzer_alarm_display_has_entries(void);
void buzzer_alarm_display_snapshot_read(buzzer_alarm_display_snapshot_t *snapshot);
void buzzer_alarm_display_format_line(const buzzer_alarm_display_event_t *event,
                                      char *buffer,
                                      uint32_t buffer_size);
void alarm_display_clear(void);
void buzzer_alarm_display_clear_identifications(void);
#else
/* source 参数在替换结果中消失，来源枚举和包装函数也不会生成。 */
#define buzzer_set_system_fault(source) \
    buzzer_set_persistent_error(BUZZ_DIGIT_SYSTEM_FAULT)
#define buzzer_alarm_display_record_identification(kind, id) ((void)(id))
#define buzzer_alarm_display_clear_identifications() ((void)0)
#endif

/* 开启声音时，长鸣锁存优先级高于所有短鸣/莫斯码。
 * omvmap watchdog 触发后立即拉高 GPIO；只能显式 clear 或重启解除。
 * BUZZER_MORSE_ENABLE=0 (莫斯码/报警侧关闭) 时接口保留但不锁存、不拉高 GPIO。 */
typedef enum
{
    BUZZ_CONTINUOUS_ALARM_NONE = 0,
    BUZZ_CONTINUOUS_ALARM_OMVMAP_STALL = 1
} buzzer_continuous_alarm_t;

void buzzer_latch_continuous_alarm(buzzer_continuous_alarm_t alarm);
void buzzer_clear_continuous_alarm(void);
buzzer_continuous_alarm_t buzzer_get_continuous_alarm(void);

/* HardFault 直 GPIO 兜底 (绕过 RTOS, 因为 buzzer 线程可能已死):
 * 声音开启时长鸣 1s + 短停 0.2s + 重复并不返回；完全静音时确保 GPIO 为低后返回，
 * 由 fault_monitor 的原有 default handler / halt 循环继续停机。
 */
void buzzer_hardfault_bitbang(void);

/* 错误码命名表 (v3, 数字 0-9, 码 5 预留未用)
 * 远处听首 1-2 个 element (0.15-0.45s) 即可分辨 dot 系 (1-4) 还是 dash 系 (0/6-9):
 *   - 0 全划悠扬 = 成功
 *   - 1-4 dot 多 = 软件层故障 (越大越接近运动末端)
 *   - 5 预留 (原运动卡死报警已下线, 20s 软超时改为静默 ABORT)
 *   - 6-9 dash 多 = 系统/链路层故障 (越大越偏向终极不可恢复)
 *
 * 串口 rt_kprintf 仍打文本, 复盘看 log 不丢精度。
 */
#define BUZZ_DIGIT_OK                   0  /* ▬▬▬▬▬ 关卡完成 */
#define BUZZ_DIGIT_UART8_SILENT_BOOT    1  /* .▬▬▬▬ 启动 5s 内地图串口(UART8) 0 字节, 摄像头链路 */
#define BUZZ_DIGIT_ARMED_NOMAP_TIMEOUT  2  /* ..▬▬▬ handoff 60s 未收到 NOMAP */
#define BUZZ_DIGIT_OMV_ENTRY_FAIL       3  /* ...▬▬ 求解器入口/内部失败 */
#define BUZZ_DIGIT_EXEC_FAIL            4  /* ....▬ execute_plan_step_by_step 中途 abort */
/* 码 5 预留: 原 BUZZ_DIGIT_MOVE_STUCK (运动卡死) 报警已下线, move_to_position_internal
 * 20s 软超时仍保留静默 MOVE_RESULT_TIMEOUT 兜底, 不再鸣码。 */
#define BUZZ_DIGIT_VISUAL_DATA_FAIL     6  /* ▬.... 视觉数据流故障; 具体来源看 IPS200PRO 或 buzzer_status */
#define BUZZ_DIGIT_VISUAL_RETRY_LOOP    7  /* ▬▬... 视觉段限重试套娃 (consume_visual_segment_limits >8 次) */
#define BUZZ_DIGIT_SYSTEM_FAULT         8  /* ▬▬▬.. 系统/传感器故障 (IMU 自检 / 线程创建 NULL / 地图串口(UART8) ring overflow) */
#define BUZZ_DIGIT_SOLVE_DEADEND        9  /* ▬▬▬▬. 求解死路 (auto_run_count 用完 / unsolvable / REMAP 超限) */

/* 一次性 morse_digit 5s 同 digit 限频间隔 (ms). 持续循环不受此限制 */
#define BUZZ_DIGIT_MIN_INTERVAL_MS      5000u

/* 持续循环每轮间隔 (ms). pattern 自身 ~3.9s, 加间隔 = 一轮 ~5.5s */
#define BUZZ_PERSISTENT_LOOP_GAP_MS     1500u

#ifdef __cplusplus
}
#endif

#endif
