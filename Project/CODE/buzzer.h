#ifndef _buzzer_h
#define _buzzer_h

#include "headfile.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BUZZER_PIN B11
extern rt_mailbox_t buzzer_mailbox;

/* ===================== 摩斯码哨兵总开关 =====================
 * BUZZER_MORSE_ENABLE = 1 (默认, 开): 摩斯码哨兵系统全开, 行为与设计完全一致
 *   - buzzer_set_persistent_error (码 1-9 持续循环) 正常工作
 *   - buzzer_play_morse_digit (一次性莫斯, 含码 0 关卡完成) 正常工作
 * BUZZER_MORSE_ENABLE = 0 (关): 上述两条摩斯输出静音, 用于临时调试运动参数时
 *   免受蜂鸣器噪音干扰。不影响:
 *   - buzzer_try_send (按键反馈 50ms*N 短促 beep, 非莫斯)
 *   - buzzer_hardfault_bitbang (HardFault 直 GPIO 告警, CPU 崩溃仍响)
 *   - buzzer_clear/get_persistent_error (状态查询/清理, 静音时 get 恒返回 -1)
 * 门控在 buzzer.c 两函数入口, 开启时常量 false 分支被编译器消除, 行为字节级一致。
 */
#define BUZZER_MORSE_ENABLE              1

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
 * 调用 buzzer_clear_persistent_error() 退出循环模式 (omvpath 新关入口/成功路径会自动 clear)。
 *
 * 用途: 任务执行中途车停下时, 用户期望持续听到错误码以分辨故障类型;
 *      停下时车不动, 循环播报不影响运行。
 */
void buzzer_set_persistent_error(int digit);
void buzzer_clear_persistent_error(void);
int  buzzer_get_persistent_error(void);  /* 查询当前 active error, -1 表示无 */

/* 码 6 来源细分。声音仍统一播放莫斯码 6，来源通过日志和 buzzer_status 定位。 */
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

/* 长鸣锁存独立于莫斯码总开关，且优先级高于所有短鸣/莫斯码。
 * omvmap watchdog 触发后立即拉高 GPIO；只能显式 clear 或重启解除。 */
typedef enum
{
    BUZZ_CONTINUOUS_ALARM_NONE = 0,
    BUZZ_CONTINUOUS_ALARM_OMVMAP_STALL = 1
} buzzer_continuous_alarm_t;

void buzzer_latch_continuous_alarm(buzzer_continuous_alarm_t alarm);
void buzzer_clear_continuous_alarm(void);
buzzer_continuous_alarm_t buzzer_get_continuous_alarm(void);

/* HardFault 直 GPIO 兜底 (绕过 RTOS, 因为 buzzer 线程可能已死):
 * fault_monitor_exception_hook 内调用, 长鸣 1s + 短停 0.2s + 重复, 跟所有错误码区分。
 * 进入 while(1) 不返回, 配合 fault_monitor_halt() 使用。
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
#define BUZZ_DIGIT_VISUAL_DATA_FAIL     6  /* ▬.... 视觉数据流故障; 具体来源用 buzzer_status 查询 */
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
