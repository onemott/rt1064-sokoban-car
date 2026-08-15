#include "buzzer.h"
#include "project_compile_switches.h"
#include "rtthread.h"
#include "rthw.h"

/* mailbox 命令编码 (rt_ubase_t = 32-bit on this platform)
 *   高 16 bit: 命令 (0=legacy beep, 1=morse digit, 2=morse code, 3=wakeup)
 *   低 16 bit: payload
 * cmd=0 时整字即 beep count, 完整保留老调用方语义 (buzzer_try_send(1/2/3))
 */
#define BUZZER_CMD_SHIFT       16
#define BUZZER_CMD_MASK        0xFFFFu
#define BUZZER_CMD_BEEP        0u
#define BUZZER_CMD_MORSE_DIGIT 1u
#define BUZZER_CMD_MORSE_CODE  2u
#define BUZZER_CMD_WAKEUP      3u  /* 唤醒持续循环线程, 让它重新检查 g_active_error_digit */

/* 莫斯码时间单位 (ms). 150ms 与既有 50ms beep 明显区分, 人耳易辨 */
#define MORSE_UNIT_MS          150

/* 数字 0-9 莫斯码位模式表, 每数字 5 element, MSB-first
 * bit=1 表示 DASH, bit=0 表示 DOT
 *   0: -----  1: .----  2: ..---  3: ...--  4: ....-
 *   5: .....  6: -....  7: --...  8: ---..  9: ----.
 */
static const rt_uint8_t morse_digit_table[10] = {
    0x1F, 0x0F, 0x07, 0x03, 0x01,
    0x00, 0x10, 0x18, 0x1C, 0x1E,
};

rt_mailbox_t buzzer_mailbox = RT_NULL;

/* 持续错误状态 (v3): -1 = 无 active error, 0-9 = 循环播放该数字。
 * volatile: 设置者来自任意线程 (包括 ISR-out 的回调路径), 读者是 buzzer 线程。
 * last-set-wins: 多源并发时, 最后一次 set 胜出 (最近故障 = 通常的 root cause)。
 */
static volatile int g_active_error_digit = -1;
static volatile buzzer_continuous_alarm_t g_continuous_alarm = BUZZ_CONTINUOUS_ALARM_NONE;
static volatile buzzer_visual_fail_snapshot_t g_visual_fail_snapshot = {0};

#if BUZZER_IPS200PRO_DETAIL_ENABLED
static volatile buzzer_alarm_display_snapshot_t g_alarm_display_snapshot = {0};
static volatile int g_alarm_display_last_persistent_digit = -1;
static volatile uint8_t g_alarm_display_continuous_latched = 0u;
static volatile uint8_t g_ident_round_seq = 0u;   /* 观察轮内识别结果序号 (仅识别事件自增) */

static uint8_t buzzer_alarm_display_is_identification_kind(
    buzzer_alarm_display_event_kind_t kind)
{
    return (kind == BUZZ_ALARM_DISPLAY_EVENT_OBJECT_ID ||
            kind == BUZZ_ALARM_DISPLAY_EVENT_DIGIT_ID) ? 1u : 0u;
}

static void buzzer_alarm_display_record(buzzer_alarm_display_event_kind_t kind,
                                        uint16_t code,
                                        uint8_t source,
                                        uint8_t seq)
{
    buzzer_alarm_display_event_t event;
    rt_base_t level;
    uint8_t index;

    event.tick_ms = (uint32_t)rt_tick_get();
    event.code = code;
    event.kind = (uint8_t)kind;
    event.source = source;
    event.seq = seq;

    level = rt_hw_interrupt_disable();
    if (g_alarm_display_snapshot.count < BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY) {
        index = g_alarm_display_snapshot.count;
        g_alarm_display_snapshot.count++;
    } else {
        uint8_t remove_index = BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY;
        uint8_t incoming_is_identification =
            buzzer_alarm_display_is_identification_kind(kind);

        for (index = 0u; index < BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY; index++) {
            if (buzzer_alarm_display_is_identification_kind(
                    (buzzer_alarm_display_event_kind_t)
                        g_alarm_display_snapshot.events[index].kind)) {
                remove_index = index;
                break;
            }
        }

        if (incoming_is_identification &&
            remove_index == BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY) {
            rt_hw_interrupt_enable(level);
            return;
        }
        if (remove_index == BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY) {
            remove_index = 0u;
        }

        for (index = remove_index + 1u;
             index < BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY;
             index++) {
            g_alarm_display_snapshot.events[index - 1u] =
                g_alarm_display_snapshot.events[index];
        }
        index = BUZZER_ALARM_DISPLAY_HISTORY_CAPACITY - 1u;
    }
    g_alarm_display_snapshot.events[index] = event;
    g_alarm_display_snapshot.generation++;
    rt_hw_interrupt_enable(level);
}

#if IPS200PRO_ALARM_ONLY_ENABLED
void buzzer_alarm_display_record_identification(buzzer_alarm_display_event_kind_t kind,
                                                char id)
{
    if (kind == BUZZ_ALARM_DISPLAY_EVENT_OBJECT_ID) {
        if (id < 'A' || id > 'J') {
            return;
        }
    } else if (kind == BUZZ_ALARM_DISPLAY_EVENT_DIGIT_ID) {
        if (id < '0' || id > '9') {
            return;
        }
    } else {
        return;
    }

    buzzer_alarm_display_record(kind, (uint16_t)(uint8_t)id, 0u, ++g_ident_round_seq);
}
#endif

static void buzzer_alarm_display_record_persistent_digit(int digit)
{
    rt_base_t level;
    int should_record = 0;

    level = rt_hw_interrupt_disable();
    if (g_alarm_display_last_persistent_digit != digit) {
        g_alarm_display_last_persistent_digit = digit;
        should_record = (digit != BUZZ_DIGIT_VISUAL_DATA_FAIL &&
                         digit != BUZZ_DIGIT_SYSTEM_FAULT);
    }
    rt_hw_interrupt_enable(level);

    if (should_record) {
        buzzer_alarm_display_record(BUZZ_ALARM_DISPLAY_EVENT_DIGIT,
                                    (uint16_t)digit,
                                    0u,
                                    0u);
    }
}

uint8_t buzzer_alarm_display_has_entries(void)
{
    return g_alarm_display_snapshot.count != 0u;
}

void buzzer_alarm_display_snapshot_read(buzzer_alarm_display_snapshot_t *snapshot)
{
    rt_base_t level;
    uint8_t index;

    if (snapshot == RT_NULL) {
        return;
    }

    level = rt_hw_interrupt_disable();
    snapshot->generation = g_alarm_display_snapshot.generation;
    snapshot->count = g_alarm_display_snapshot.count;
    for (index = 0u; index < g_alarm_display_snapshot.count; index++) {
        snapshot->events[index] = g_alarm_display_snapshot.events[index];
    }
    rt_hw_interrupt_enable(level);
}

static const char *buzzer_alarm_digit_text(uint16_t digit)
{
    switch (digit) {
        case BUZZ_DIGIT_OK: return "关卡完成";
        case BUZZ_DIGIT_UART8_SILENT_BOOT: return "UART8启动静默";
        case BUZZ_DIGIT_ARMED_NOMAP_TIMEOUT: return "等NOMAP超时";
        case BUZZ_DIGIT_OMV_ENTRY_FAIL: return "求解器失败";
        case BUZZ_DIGIT_EXEC_FAIL: return "执行失败";
        case 5u: return "预留报警";
        case BUZZ_DIGIT_VISUAL_DATA_FAIL: return "视觉数据故障";
        case BUZZ_DIGIT_VISUAL_RETRY_LOOP: return "视觉重试过多";
        case BUZZ_DIGIT_SYSTEM_FAULT: return "系统故障";
        case BUZZ_DIGIT_SOLVE_DEADEND: return "求解死路";
        default: return "未知报码";
    }
}

static const char *buzzer_alarm_visual_text(uint8_t source)
{
    switch ((buzzer_visual_fail_source_t)source) {
        case BUZZ_VISUAL_FAIL_RUNTIME_ABS_STALE: return "6:S1 ABS断流";
        case BUZZ_VISUAL_FAIL_HANDOFF_FRESH_ABS_TIMEOUT: return "6:S2 等新ABS超时";
        case BUZZ_VISUAL_FAIL_GUIDE_TOTAL_TIMEOUT: return "6:S3 引导总超时";
        case BUZZ_VISUAL_FAIL_GUIDE_INVALID_SNAPSHOT: return "6:S4 ABS快照无效";
        case BUZZ_VISUAL_FAIL_GUIDE_STALE_RETRY: return "6:S5 ABS陈旧重试";
        default: return "6:S? 未知视觉故障";
    }
}

static const char *buzzer_alarm_system_text(uint8_t source)
{
    switch ((buzzer_system_fault_source_t)source) {
        case BUZZ_SYSTEM_FAULT_UART8_OVERRUN: return "8:S1 UART8溢出";
        case BUZZ_SYSTEM_FAULT_HANDOFF_ABS_THREAD: return "8:S2 等ABS线程失败";
        case BUZZ_SYSTEM_FAULT_OMVWD_THREAD: return "8:S3 OMVWD线程失败";
        case BUZZ_SYSTEM_FAULT_OMVMAP_THREAD: return "8:S4 OMVMAP线程失败";
        case BUZZ_SYSTEM_FAULT_UART_TX_MUTEX: return "8:S5 UART互斥量失败";
        case BUZZ_SYSTEM_FAULT_WIFI_INIT_THREAD: return "8:S6 WiFi线程失败";
        case BUZZ_SYSTEM_FAULT_IMU1_INIT: return "8:S7 IMU1自检失败";
        case BUZZ_SYSTEM_FAULT_IMU2_INIT: return "8:S8 IMU2自检失败";
        default: return "8:S? 未知系统故障";
    }
}

void buzzer_alarm_display_format_line(const buzzer_alarm_display_event_t *event,
                                      char *buffer,
                                      uint32_t buffer_size)
{
    if (event == RT_NULL || buffer == RT_NULL || buffer_size == 0u) {
        return;
    }

    switch ((buzzer_alarm_display_event_kind_t)event->kind) {
        case BUZZ_ALARM_DISPLAY_EVENT_DIGIT:
            rt_snprintf(buffer, buffer_size, "%u %s",
                        (unsigned int)event->code,
                        buzzer_alarm_digit_text(event->code));
            break;
        case BUZZ_ALARM_DISPLAY_EVENT_CODE:
            rt_snprintf(buffer, buffer_size, "MORSE:%u",
                        (unsigned int)event->code);
            break;
        case BUZZ_ALARM_DISPLAY_EVENT_VISUAL_SOURCE:
            rt_snprintf(buffer, buffer_size, "%s",
                        buzzer_alarm_visual_text(event->source));
            break;
        case BUZZ_ALARM_DISPLAY_EVENT_SYSTEM_SOURCE:
            rt_snprintf(buffer, buffer_size, "%s",
                        buzzer_alarm_system_text(event->source));
            break;
        case BUZZ_ALARM_DISPLAY_EVENT_CONTINUOUS:
            rt_snprintf(buffer, buffer_size, "LONG OMVMAP卡死");
            break;
        case BUZZ_ALARM_DISPLAY_EVENT_OBJECT_ID:
            rt_snprintf(buffer, buffer_size, "%u:物%c",
                        (unsigned int)event->seq, (char)event->code);
            break;
        case BUZZ_ALARM_DISPLAY_EVENT_DIGIT_ID:
            rt_snprintf(buffer, buffer_size, "%u:数%c",
                        (unsigned int)event->seq, (char)event->code);
            break;
        default:
            rt_snprintf(buffer, buffer_size, "未知报警");
            break;
    }
}

void alarm_display_clear(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    g_alarm_display_snapshot.count = 0u;
    g_alarm_display_snapshot.generation++;
    g_alarm_display_last_persistent_digit = -1;
    rt_hw_interrupt_enable(level);
    LOG_I("IPS200PRO alarm display cleared\r\n");
}

/* 只清空识别结果事件 (物体/数字 ID), 保留报警事件; 序号归零。
 * 观察阶段结束且闭包收敛时调用, 把识别区显示空间留给下一轮观察。 */
void buzzer_alarm_display_clear_identifications(void)
{
    rt_base_t level;
    uint8_t in;
    uint8_t out = 0u;

    level = rt_hw_interrupt_disable();
    for (in = 0u; in < g_alarm_display_snapshot.count; in++) {
        if (buzzer_alarm_display_is_identification_kind(
                (buzzer_alarm_display_event_kind_t)
                    g_alarm_display_snapshot.events[in].kind)) {
            continue;
        }
        if (out != in) {
            g_alarm_display_snapshot.events[out] =
                g_alarm_display_snapshot.events[in];
        }
        out++;
    }
    g_alarm_display_snapshot.count = out;
    g_ident_round_seq = 0u;
    g_alarm_display_snapshot.generation++;
    rt_hw_interrupt_enable(level);
}

void buzzer_set_system_fault(buzzer_system_fault_source_t source)
{
    if (source <= BUZZ_SYSTEM_FAULT_NONE || source >= BUZZ_SYSTEM_FAULT_SOURCE_COUNT) {
        return;
    }

    buzzer_alarm_display_record(BUZZ_ALARM_DISPLAY_EVENT_SYSTEM_SOURCE,
                                BUZZ_DIGIT_SYSTEM_FAULT,
                                (uint8_t)source,
                                0u);
    buzzer_set_persistent_error(BUZZ_DIGIT_SYSTEM_FAULT);
    LOG_I("[BUZZ8] source=%u\r\n", (unsigned int)source);
}
#endif

static void buzzer_wakeup(void)
{
    if (buzzer_mailbox != RT_NULL) {
        rt_ubase_t msg = (rt_ubase_t)BUZZER_CMD_WAKEUP << BUZZER_CMD_SHIFT;
        rt_mb_send(buzzer_mailbox, msg);
    }
}

void buzzer_try_send(int beep_count) {
#if BUZZER_FEEDBACK_ENABLE
    if (buzzer_mailbox != RT_NULL) {
        rt_mb_send(buzzer_mailbox, beep_count);
    }
#else
    (void)beep_count;
#endif
}

void buzzer_play_morse_digit(int digit) {
#if !BUZZER_IPS200PRO_DETAIL_ENABLED
    if (!BUZZER_MORSE_ENABLE) return;
    if (buzzer_mailbox == RT_NULL) return;
#endif
    if (digit < 0 || digit > 9) return;

    /* 同一 digit 5s 全局限频 (一次性播放路径)。持续循环不走这里, 不受限。 */
    static rt_tick_t s_last_play_tick[10] = {0};
    static const rt_tick_t s_interval_ticks = (BUZZ_DIGIT_MIN_INTERVAL_MS * RT_TICK_PER_SECOND) / 1000u;
    rt_tick_t now = rt_tick_get();
    rt_tick_t last = s_last_play_tick[digit];
    if (last != 0 && (rt_tick_t)(now - last) < s_interval_ticks) {
        return;
    }
    s_last_play_tick[digit] = (now == 0) ? 1 : now;

#if BUZZER_IPS200PRO_DETAIL_ENABLED
    buzzer_alarm_display_record(BUZZ_ALARM_DISPLAY_EVENT_DIGIT,
                                (uint16_t)digit,
                                0u,
                                0u);
    if (!BUZZER_MORSE_ENABLE) return;  /* 物理静音不关闭独立报警详情。 */
    if (buzzer_mailbox == RT_NULL) return;
#endif

    rt_ubase_t msg = ((rt_ubase_t)BUZZER_CMD_MORSE_DIGIT << BUZZER_CMD_SHIFT) |
                     (rt_ubase_t)digit;
    rt_mb_send(buzzer_mailbox, msg);
}

void buzzer_play_morse_code(int code) {
    /* 保留接口给未来 2 位+ 扩展用。当前 debug 系统不调用此函数。 */
#if !BUZZER_IPS200PRO_DETAIL_ENABLED
    if (!BUZZER_MORSE_ENABLE) return;
    if (buzzer_mailbox == RT_NULL) return;
#endif
    if (code < 0 || code > 9999) return;
#if BUZZER_IPS200PRO_DETAIL_ENABLED
    buzzer_alarm_display_record(BUZZ_ALARM_DISPLAY_EVENT_CODE,
                                (uint16_t)code,
                                0u,
                                0u);
    if (!BUZZER_MORSE_ENABLE) return;
    if (buzzer_mailbox == RT_NULL) return;
#endif
    rt_ubase_t msg = ((rt_ubase_t)BUZZER_CMD_MORSE_CODE << BUZZER_CMD_SHIFT) |
                     ((rt_ubase_t)code & BUZZER_CMD_MASK);
    rt_mb_send(buzzer_mailbox, msg);
}

void buzzer_set_persistent_error(int digit) {
#if !BUZZER_IPS200PRO_DETAIL_ENABLED
    if (!BUZZER_MORSE_ENABLE) return;
#endif
    if (digit < 0 || digit > 9) return;
#if BUZZER_IPS200PRO_DETAIL_ENABLED
    buzzer_alarm_display_record_persistent_digit(digit);
    if (!BUZZER_MORSE_ENABLE) return;  /* 物理静音不关闭独立报警详情。 */
#endif
    if (g_active_error_digit == digit) return;  /* 同 digit 无需重设, 避免唤醒打断当前循环节奏 */
    g_active_error_digit = digit;
    /* 唤醒 buzzer 线程, 让它从 mb_recv 阻塞中醒来开始循环。
     * 用 WAKEUP cmd (cmd=3), buzzer_entry 处理时不实际发声, 仅作为唤醒信号。 */
    buzzer_wakeup();
}

void buzzer_clear_persistent_error(void) {
    g_active_error_digit = -1;
#if BUZZER_IPS200PRO_DETAIL_ENABLED
    g_alarm_display_last_persistent_digit = -1;
#endif
    /* 不唤醒线程 — 下一轮 mb_recv 超时或新消息到来时自然不会再播 */
}

int buzzer_get_persistent_error(void) {
    return g_active_error_digit;
}

const char *buzzer_visual_fail_source_name(buzzer_visual_fail_source_t source)
{
    switch (source) {
        case BUZZ_VISUAL_FAIL_RUNTIME_ABS_STALE: return "runtime_abs_stale";
        case BUZZ_VISUAL_FAIL_HANDOFF_FRESH_ABS_TIMEOUT: return "handoff_fresh_abs_timeout";
        case BUZZ_VISUAL_FAIL_GUIDE_TOTAL_TIMEOUT: return "guide_total_timeout";
        case BUZZ_VISUAL_FAIL_GUIDE_INVALID_SNAPSHOT: return "guide_invalid_snapshot";
        case BUZZ_VISUAL_FAIL_GUIDE_STALE_RETRY: return "guide_stale_retry";
        case BUZZ_VISUAL_FAIL_NONE: return "none";
        default: return "invalid";
    }
}

void buzzer_set_visual_data_fail(buzzer_visual_fail_source_t source)
{
    rt_base_t level;
    uint32_t source_count;
    uint32_t total_count;
    uint32_t now_tick_ms;

    if (source <= BUZZ_VISUAL_FAIL_NONE || source >= BUZZ_VISUAL_FAIL_SOURCE_COUNT) {
        return;
    }

    now_tick_ms = (uint32_t)rt_tick_get();
    level = rt_hw_interrupt_disable();
    g_visual_fail_snapshot.last_source = source;
    g_visual_fail_snapshot.last_tick_ms = now_tick_ms;
    g_visual_fail_snapshot.total_count++;
    g_visual_fail_snapshot.source_count[source]++;
    source_count = g_visual_fail_snapshot.source_count[source];
    total_count = g_visual_fail_snapshot.total_count;
    rt_hw_interrupt_enable(level);

#if BUZZER_IPS200PRO_DETAIL_ENABLED
    buzzer_alarm_display_record(BUZZ_ALARM_DISPLAY_EVENT_VISUAL_SOURCE,
                                BUZZ_DIGIT_VISUAL_DATA_FAIL,
                                (uint8_t)source,
                                0u);
#endif
    /* 先置声音状态再打印；即使 console 堵塞，码 6 也已经唤醒。 */
    buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_DATA_FAIL);
    LOG_I("[BUZZ6] source=%u(%s) source_count=%lu total=%lu tick=%lu\r\n",
               (unsigned int)source,
               buzzer_visual_fail_source_name(source),
               (unsigned long)source_count,
               (unsigned long)total_count,
               (unsigned long)now_tick_ms);
}

void buzzer_get_visual_fail_snapshot(buzzer_visual_fail_snapshot_t *snapshot)
{
    rt_base_t level;
    int source;

    if (snapshot == RT_NULL) {
        return;
    }
    level = rt_hw_interrupt_disable();
    snapshot->last_source = g_visual_fail_snapshot.last_source;
    snapshot->last_tick_ms = g_visual_fail_snapshot.last_tick_ms;
    snapshot->total_count = g_visual_fail_snapshot.total_count;
    for (source = 0; source < BUZZ_VISUAL_FAIL_SOURCE_COUNT; source++) {
        snapshot->source_count[source] = g_visual_fail_snapshot.source_count[source];
    }
    rt_hw_interrupt_enable(level);
}

void buzzer_latch_continuous_alarm(buzzer_continuous_alarm_t alarm)
{
#if !BUZZER_IPS200PRO_DETAIL_ENABLED
    if (!BUZZER_MORSE_ENABLE) {
        (void)alarm;
        return;
    }
#endif
    if (alarm <= BUZZ_CONTINUOUS_ALARM_NONE || alarm > BUZZ_CONTINUOUS_ALARM_OMVMAP_STALL) {
        return;
    }
#if BUZZER_IPS200PRO_DETAIL_ENABLED
    if (!g_alarm_display_continuous_latched) {
        g_alarm_display_continuous_latched = 1u;
        buzzer_alarm_display_record(BUZZ_ALARM_DISPLAY_EVENT_CONTINUOUS,
                                    0u,
                                    (uint8_t)alarm,
                                    0u);
    }
#endif
#if BUZZER_IPS200PRO_DETAIL_ENABLED
    if (!BUZZER_MORSE_ENABLE) {
        (void)alarm;
        return;
    }
#endif
    if (g_continuous_alarm != BUZZ_CONTINUOUS_ALARM_NONE) {
        return;
    }

    g_continuous_alarm = alarm;
    /* watchdog 优先级高于 omvmap，直接拉高可避免 omvmap 忙循环饿死 buzzer 线程。 */
    gpio_set(BUZZER_PIN, 1);
    buzzer_wakeup();
}

void buzzer_clear_continuous_alarm(void)
{
    g_continuous_alarm = BUZZ_CONTINUOUS_ALARM_NONE;
#if BUZZER_IPS200PRO_DETAIL_ENABLED
    g_alarm_display_continuous_latched = 0u;
#endif
    gpio_set(BUZZER_PIN, 0);
    buzzer_wakeup();
}

buzzer_continuous_alarm_t buzzer_get_continuous_alarm(void)
{
    return g_continuous_alarm;
}

/* 内部辅助: 播一个莫斯码 element */
static int buzzer_play_element(int is_dash) {
    int on_units = is_dash ? 3 : 1;
    if (g_continuous_alarm != BUZZ_CONTINUOUS_ALARM_NONE) return 0;
    gpio_set(BUZZER_PIN, 1);
    rt_thread_mdelay(on_units * MORSE_UNIT_MS);
    if (g_continuous_alarm != BUZZ_CONTINUOUS_ALARM_NONE) return 0;
    gpio_set(BUZZER_PIN, 0);
    rt_thread_mdelay(MORSE_UNIT_MS);
    return g_continuous_alarm == BUZZ_CONTINUOUS_ALARM_NONE;
}

/* 内部辅助: 播一个数字的 5 个 element, 末尾仅含 1u intra-gap */
static int buzzer_play_digit_pattern(int digit) {
    rt_uint8_t pattern = morse_digit_table[digit];
    for (int bit = 4; bit >= 0; bit--) {
        if (!buzzer_play_element((pattern >> bit) & 0x1)) return 0;
    }
    return 1;
}

/* HardFault 直 GPIO bitbang (绕过 RTOS)。
 * 调用前提: 已在异常上下文, buzzer 线程可能已死。
 * 节奏: 长鸣 1s + 静音 0.2s + 重复, 跟所有莫斯码 (3.9s 长划) 风格区别 — 明显的紧促警报感。
 * 声音开启时不返回；完全静音模式下确保 GPIO 为低后返回给 fault halt/default handler。 */
void buzzer_hardfault_bitbang(void) {
#if BUZZER_MORSE_ENABLE
    while (1) {
        gpio_set(BUZZER_PIN, 1);
        /* 不能用 rt_thread_mdelay (RTOS 可能已坏), 用 CPU 空转。
         * 600MHz CPU, 一秒约 6e8 cycle; 这里粗略 1e7 = 167ms 安全估计为"~1s"级别,
         * 仅作 HardFault 后异常告警, 节拍不需精确。 */
        for (volatile uint32_t i = 0; i < 60000000u; i++) { __asm volatile("nop"); }
        gpio_set(BUZZER_PIN, 0);
        for (volatile uint32_t i = 0; i < 12000000u; i++) { __asm volatile("nop"); }
    }
#else
    gpio_set(BUZZER_PIN, 0);
#endif
}

void buzzer_entry(void *parameter) {
    rt_ubase_t mb_data;
    /* 主循环规则:
     * - g_active_error_digit < 0: 阻塞等 mailbox (省 CPU)
     * - g_active_error_digit >= 0: 进入循环播报模式, 每轮播一次 + 间隔, 间隔期短超时
     *   recv 检测新消息打断
     */
    while (1) {
        if (g_continuous_alarm != BUZZ_CONTINUOUS_ALARM_NONE) {
            gpio_set(BUZZER_PIN, 1);
            rt_mb_recv(buzzer_mailbox, &mb_data,
                       rt_tick_from_millisecond(100u));
            continue;
        }

        int active = g_active_error_digit;
        if (active < 0) {
            /* 无 active error: 阻塞等消息 */
            rt_mb_recv(buzzer_mailbox, &mb_data, RT_WAITING_FOREVER);
        } else {
            /* 有 active error: 先非阻塞看一眼有没有新消息要先处理 */
            rt_err_t err = rt_mb_recv(buzzer_mailbox, &mb_data, RT_WAITING_NO);
            if (err != RT_EOK) {
                /* 无新消息, 播一轮循环错误码 */
                if (!buzzer_play_digit_pattern(active)) continue;
                rt_thread_mdelay(6 * MORSE_UNIT_MS);  /* word gap = 6u */
                rt_thread_mdelay(BUZZ_PERSISTENT_LOOP_GAP_MS);  /* 循环间隔 1.5s */
                continue;  /* 回循环头重新检查 g_active_error_digit (可能被 clear 或换值) */
            }
            /* 有新消息, 落到下面 dispatch (这条新消息会先播放, 播完回循环头继续 active) */
        }

        rt_uint32_t cmd     = (rt_uint32_t)(mb_data >> BUZZER_CMD_SHIFT);
        rt_uint32_t payload = (rt_uint32_t)(mb_data & BUZZER_CMD_MASK);

        if (cmd == BUZZER_CMD_BEEP) {
            /* 老路径: mb_data 整字即 beep count, 50ms on/off */
            int beep_count = (int)mb_data;
            if (beep_count <= 0) continue;
            if (beep_count > 10) beep_count = 10;
            while (beep_count > 0) {
                if (g_continuous_alarm != BUZZ_CONTINUOUS_ALARM_NONE) break;
                beep_count--;
                gpio_set(BUZZER_PIN, 1);
                rt_thread_mdelay(50);
                if (g_continuous_alarm != BUZZ_CONTINUOUS_ALARM_NONE) break;
                gpio_set(BUZZER_PIN, 0);
                rt_thread_mdelay(50);
            }
        } else if (cmd == BUZZER_CMD_MORSE_DIGIT) {
            if (payload > 9) continue;
            if (!buzzer_play_digit_pattern((int)payload)) continue;
            rt_thread_mdelay(6 * MORSE_UNIT_MS);  /* word gap */
        } else if (cmd == BUZZER_CMD_MORSE_CODE) {
            rt_uint32_t v = payload;
            int digits[4];
            int n = 0;
            if (v == 0) {
                digits[n++] = 0;
            } else {
                while (v > 0 && n < 4) {
                    digits[n++] = (int)(v % 10);
                    v /= 10;
                }
            }
            for (int i = n - 1; i >= 0; i--) {
                if (!buzzer_play_digit_pattern(digits[i])) break;
                if (i > 0) {
                    rt_thread_mdelay(2 * MORSE_UNIT_MS);  /* letter gap */
                } else {
                    rt_thread_mdelay(6 * MORSE_UNIT_MS);  /* word gap */
                }
            }
        } else if (cmd == BUZZER_CMD_WAKEUP) {
            /* 唤醒信号, 不实际发声, 仅让 buzzer 线程重新检查 g_active_error_digit */
            continue;
        }
    }
}

void buzzer_init(void) {
/* 物理输出总开关 = 莫斯码/报警侧 或 普通反馈侧 任一开启 (见 buzzer.h)。
 * 两个开关都关时, 不创建播放线程并保持 GPIO 为低 = 完全静音。 */
#if (BUZZER_MORSE_ENABLE != 0) || (BUZZER_FEEDBACK_ENABLE != 0)
    rt_thread_t tid = RT_NULL;
#endif

#if (BUZZER_MORSE_ENABLE != 0) || (BUZZER_FEEDBACK_ENABLE != 0)
    if (rt_thread_find("buzzer") != RT_NULL) {
        return;
    }
#endif

    /* 邮箱容量 20: 持续循环模式下消息低频, 20 够用 */
    if (buzzer_mailbox == RT_NULL) {
        buzzer_mailbox = rt_mb_create("buzzer", 20, RT_IPC_FLAG_FIFO);
    }
    if (buzzer_mailbox == RT_NULL) {
        LOG_I("create buzzer mailbox failed!\n");
        return;
    }

#if (BUZZER_MORSE_ENABLE != 0) || (BUZZER_FEEDBACK_ENABLE != 0)
    /* stack 2048 -> 3072: 持续循环 + 多分支播放需更多栈余量 */
    tid = rt_thread_create("buzzer", buzzer_entry, RT_NULL, 3072, 12, 2);

    if (RT_NULL != tid) {
        rt_thread_startup(tid);
    }
#else
    /* 两个开关都关闭 (物理输出总开关关闭): 保留 mailbox 兼容历史直接
     * rt_mb_send 调用，但不创建播放线程, 并确保 GPIO 为低。 */
    gpio_set(BUZZER_PIN, 0);
#endif
}

static void buzzer_status(void)
{
    buzzer_visual_fail_snapshot_t snapshot;

    buzzer_get_visual_fail_snapshot(&snapshot);
    LOG_I("BUZZ active=%d continuous=%u code6_last=%u(%s) tick=%lu total=%lu\r\n",
               buzzer_get_persistent_error(),
               (unsigned int)buzzer_get_continuous_alarm(),
               (unsigned int)snapshot.last_source,
               buzzer_visual_fail_source_name(snapshot.last_source),
               (unsigned long)snapshot.last_tick_ms,
               (unsigned long)snapshot.total_count);
    LOG_I("BUZZ6 runtime_stale=%lu handoff_timeout=%lu guide_total=%lu "
               "guide_invalid=%lu guide_stale=%lu\r\n",
               (unsigned long)snapshot.source_count[BUZZ_VISUAL_FAIL_RUNTIME_ABS_STALE],
               (unsigned long)snapshot.source_count[BUZZ_VISUAL_FAIL_HANDOFF_FRESH_ABS_TIMEOUT],
               (unsigned long)snapshot.source_count[BUZZ_VISUAL_FAIL_GUIDE_TOTAL_TIMEOUT],
               (unsigned long)snapshot.source_count[BUZZ_VISUAL_FAIL_GUIDE_INVALID_SNAPSHOT],
               (unsigned long)snapshot.source_count[BUZZ_VISUAL_FAIL_GUIDE_STALE_RETRY]);
}
MSH_CMD_EXPORT(buzzer_status, show buzzer alarm and code6 source counters);

static void buzzer_alarm_clear(void)
{
    buzzer_clear_continuous_alarm();
    LOG_I("BUZZ continuous alarm cleared\r\n");
}
MSH_CMD_EXPORT(buzzer_alarm_clear, clear latched continuous buzzer alarm);
#if BUZZER_IPS200PRO_DETAIL_ENABLED
MSH_CMD_EXPORT(alarm_display_clear, clear latched IPS200PRO alarm page);
#endif
MSH_CMD_EXPORT(buzzer_init, buzzer_init);
