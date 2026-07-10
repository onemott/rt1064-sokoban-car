#include "My_all_headfile.h" 
#include "semantic_manual_bridge.h"
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

uint8 wifi_spi_get_data_buffer[512]; // Increased and ensured null termination space
uint16 data_length;
static uint32_t s_wifi_key4_last_tick_ms = 0u;

#define WIFI_KEY4_DEDUP_MS 300u
#define WIFI_INIT_MAX_RETRY 3u
#define WIFI_INIT_THREAD_PRIORITY 20u

JoystickData joystick_data;
static volatile uint8 s_wifi_init_state = 0u; /* 0=idle 1=running 2=ready 3=failed */

#if !PWA_ENABLED
#define WIFI_PENDING_MAP_MAX_LEN       256u
#define WIFI_TELEMETRY_FRAME_MAX_LEN  320u
#define WIFI_TELEMETRY_QUEUE_DEPTH       4u
#define WIFI_IPS_SLOT_COUNT              32u
#define WIFI_TX_BUDGET_PER_PASS           4u

typedef struct {
    uint16 length;
    char data[WIFI_TELEMETRY_FRAME_MAX_LEN];
} WifiTelemetryFrame;

typedef struct {
    uint16 x;
    uint16 y;
    uint16 length;
    uint32 generation;
    uint8 dirty;
    char data[WIFI_TELEMETRY_FRAME_MAX_LEN];
} WifiIpsSlot;

static char s_wifi_pending_map[WIFI_PENDING_MAP_MAX_LEN];
static volatile uint8 s_wifi_pending_map_valid = 0u;
static volatile uint8 s_wifi_pending_map_notify = 0u;
static WifiTelemetryFrame s_wifi_telemetry_queue[WIFI_TELEMETRY_QUEUE_DEPTH];
static WifiIpsSlot s_wifi_ips_slots[WIFI_IPS_SLOT_COUNT];
static volatile uint8 s_wifi_telemetry_read = 0u;
static volatile uint8 s_wifi_telemetry_write = 0u;
static volatile uint8 s_wifi_telemetry_count = 0u;
static volatile uint8 s_wifi_ips_scan_start = 0u;
static volatile uint8 s_wifi_ips_replace_next = 0u;
static volatile uint8 s_wifi_transport_ready = 0u;
static volatile uint8 s_wifi_worker_ready = 0u;
static volatile uint32 s_wifi_telemetry_drop_count = 0u;
static volatile uint32 s_wifi_ips_replace_count = 0u;

static uint8 wifi_phone_try_queue_data(const uint8 *data, uint16 length)
{
    rt_base_t level;
    WifiTelemetryFrame *slot;

    if (!wifi_enabled || data == RT_NULL) {
        return 1u;
    }
    if (length == 0u || length >= WIFI_TELEMETRY_FRAME_MAX_LEN) {
        return 1u;
    }

    level = rt_hw_interrupt_disable();
    if (s_wifi_telemetry_count >= WIFI_TELEMETRY_QUEUE_DEPTH) {
        s_wifi_telemetry_drop_count++;
        s_wifi_telemetry_read++;
        if (s_wifi_telemetry_read >= WIFI_TELEMETRY_QUEUE_DEPTH) {
            s_wifi_telemetry_read = 0u;
        }
        s_wifi_telemetry_count--;
    }

    slot = &s_wifi_telemetry_queue[s_wifi_telemetry_write];
    memcpy(slot->data, data, length);
    slot->data[length] = '\0';
    slot->length = length;
    s_wifi_telemetry_write++;
    if (s_wifi_telemetry_write >= WIFI_TELEMETRY_QUEUE_DEPTH) {
        s_wifi_telemetry_write = 0u;
    }
    s_wifi_telemetry_count++;
    rt_hw_interrupt_enable(level);
    return 0u;
}

static uint8 wifi_phone_try_queue_frame(const char *frame)
{
    size_t length;

    if (frame == RT_NULL) {
        return 1u;
    }
    length = strlen(frame);
    if (length > 0xFFFFu) {
        return 1u;
    }
    return wifi_phone_try_queue_data((const uint8 *)frame, (uint16)length);
}

static uint8 wifi_phone_queue_ips_slot(uint16 x, uint16 y, const char *frame)
{
    size_t length;
    int selected = -1;
    int free_slot = -1;
    rt_base_t level;

    if (!wifi_enabled || frame == RT_NULL) {
        return 1u;
    }
    length = strlen(frame);
    if (length == 0u || length >= WIFI_TELEMETRY_FRAME_MAX_LEN) {
        return 1u;
    }

    level = rt_hw_interrupt_disable();
    for (uint8 i = 0u; i < WIFI_IPS_SLOT_COUNT; i++) {
        if (s_wifi_ips_slots[i].dirty &&
            s_wifi_ips_slots[i].x == x && s_wifi_ips_slots[i].y == y) {
            selected = (int)i;
            break;
        }
        if (!s_wifi_ips_slots[i].dirty && free_slot < 0) {
            free_slot = (int)i;
        }
    }
    if (selected < 0) {
        selected = (free_slot >= 0) ? free_slot : (int)s_wifi_ips_replace_next;
        if (free_slot < 0) {
            s_wifi_ips_replace_count++;
            s_wifi_ips_replace_next++;
            if (s_wifi_ips_replace_next >= WIFI_IPS_SLOT_COUNT) {
                s_wifi_ips_replace_next = 0u;
            }
        }
    }

    s_wifi_ips_slots[selected].x = x;
    s_wifi_ips_slots[selected].y = y;
    memcpy(s_wifi_ips_slots[selected].data, frame, length + 1u);
    s_wifi_ips_slots[selected].length = (uint16)length;
    s_wifi_ips_slots[selected].generation++;
    s_wifi_ips_slots[selected].dirty = 1u;
    rt_hw_interrupt_enable(level);
    return 0u;
}

static uint8 wifi_phone_peek_ips_slot(WifiTelemetryFrame *frame,
                                      uint8 *slot_index,
                                      uint32 *generation)
{
    rt_base_t level;

    if (frame == RT_NULL || slot_index == RT_NULL || generation == RT_NULL) {
        return 0u;
    }
    level = rt_hw_interrupt_disable();
    for (uint8 offset = 0u; offset < WIFI_IPS_SLOT_COUNT; offset++) {
        uint8 index = (uint8)(s_wifi_ips_scan_start + offset);
        if (index >= WIFI_IPS_SLOT_COUNT) {
            index = (uint8)(index - WIFI_IPS_SLOT_COUNT);
        }
        if (s_wifi_ips_slots[index].dirty) {
            frame->length = s_wifi_ips_slots[index].length;
            memcpy(frame->data, s_wifi_ips_slots[index].data,
                   (size_t)frame->length + 1u);
            *slot_index = index;
            *generation = s_wifi_ips_slots[index].generation;
            s_wifi_ips_scan_start = (uint8)(index + 1u);
            if (s_wifi_ips_scan_start >= WIFI_IPS_SLOT_COUNT) {
                s_wifi_ips_scan_start = 0u;
            }
            rt_hw_interrupt_enable(level);
            return 1u;
        }
    }
    rt_hw_interrupt_enable(level);
    return 0u;
}

static void wifi_phone_complete_ips_slot(uint8 slot_index, uint32 generation)
{
    rt_base_t level = rt_hw_interrupt_disable();

    if (slot_index < WIFI_IPS_SLOT_COUNT &&
        s_wifi_ips_slots[slot_index].generation == generation) {
        s_wifi_ips_slots[slot_index].dirty = 0u;
    }
    rt_hw_interrupt_enable(level);
}

static uint8 wifi_phone_try_pop_frame(WifiTelemetryFrame *frame)
{
    rt_base_t level;

    if (frame == RT_NULL) {
        return 0u;
    }

    level = rt_hw_interrupt_disable();
    if (s_wifi_telemetry_count == 0u) {
        rt_hw_interrupt_enable(level);
        return 0u;
    }

    memcpy(frame, &s_wifi_telemetry_queue[s_wifi_telemetry_read], sizeof(*frame));
    s_wifi_telemetry_read++;
    if (s_wifi_telemetry_read >= WIFI_TELEMETRY_QUEUE_DEPTH) {
        s_wifi_telemetry_read = 0u;
    }
    s_wifi_telemetry_count--;
    rt_hw_interrupt_enable(level);
    return 1u;
}

static uint8 wifi_phone_try_take_map(char *map_data, uint8 *notify_received)
{
    rt_base_t level;

    if (map_data == RT_NULL || notify_received == RT_NULL) {
        return 0u;
    }

    level = rt_hw_interrupt_disable();
    if (!s_wifi_pending_map_valid) {
        rt_hw_interrupt_enable(level);
        return 0u;
    }

    memcpy(map_data, s_wifi_pending_map, sizeof(s_wifi_pending_map));
    *notify_received = s_wifi_pending_map_notify;
    s_wifi_pending_map_valid = 0u;
    s_wifi_pending_map_notify = 0u;
    rt_hw_interrupt_enable(level);
    return 1u;
}

static void wifi_phone_restore_map_if_empty(const char *map_data, uint8 notify_received)
{
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    if (!s_wifi_pending_map_valid) {
        memcpy(s_wifi_pending_map, map_data, sizeof(s_wifi_pending_map));
        s_wifi_pending_map_notify = notify_received;
        s_wifi_pending_map_valid = 1u;
    }
    rt_hw_interrupt_enable(level);
}
#endif

uint32 wifi_spi_get_queue_drop_count(void)
{
#if !PWA_ENABLED
    return s_wifi_telemetry_drop_count;
#else
    return 0u;
#endif
}

uint32 wifi_spi_get_ips_replace_count(void)
{
#if !PWA_ENABLED
    return s_wifi_ips_replace_count;
#else
    return 0u;
#endif
}

static void mini_append_repeat(char **str, char *end, char ch, int count)
{
    while (count-- > 0 && *str < end) {
        *(*str)++ = ch;
    }
}

static void mini_append_unsigned(char **str, char *end, unsigned int value,
                                 unsigned int base, int uppercase,
                                 int width, char pad_char)
{
    char temp[16];
    int i = 0;

    if (base < 2u) {
        return;
    }

    if (value == 0u) {
        temp[i++] = '0';
    }

    while (value != 0u && i < (int)sizeof(temp)) {
        unsigned int digit = value % base;
        if (digit < 10u) {
            temp[i++] = (char)('0' + digit);
        } else {
            temp[i++] = (char)((uppercase ? 'A' : 'a') + (digit - 10u));
        }
        value /= base;
    }

    mini_append_repeat(str, end, pad_char, width - i);
    while (i > 0 && *str < end) {
        *(*str)++ = temp[--i];
    }
}

static int mini_unsigned_length(unsigned int value, unsigned int base)
{
    int len = 1;

    if (base < 2u) {
        return 0;
    }

    while (value >= base) {
        value /= base;
        len++;
    }

    return len;
}

// Minimal vsnprintf implementation with float support
// Supports %d/%i/%u/%x/%X/%s/%c/%f and simple width or zero-padding.
static int mini_vsnprintf(char *buffer, size_t size, const char *fmt, va_list args) {
    char *str = buffer;
    char *end;
    const char *p;

    if (buffer == RT_NULL || size == 0u) {
        return 0;
    }

    end = buffer + size - 1;

    for (p = fmt; *p && str < end; p++) {
        if (*p != '%') {
            *str++ = *p;
            continue;
        }

        p++; // Skip '%'

        // Parse flags and width (e.g., %04u / %+d)
        int precision = -1;
        int width = 0;
        int zero_pad = 0;
        int force_sign = 0;

        if (*p == '+') {
            force_sign = 1;
            p++;
        }

        if (*p == '0') {
            zero_pad = 1;
        }

        while (*p >= '0' && *p <= '9') {
            width = width * 10 + (*p - '0');
            p++;
        }

        // Parse precision (e.g., %.2f)
        if (*p == '.') {
            p++;
            precision = 0;
            while (*p >= '0' && *p <= '9') {
                precision = precision * 10 + (*p - '0');
                p++;
            }
        }

        // Parse types
        switch (*p) {
            case 'd':
            case 'i': {
                int val = va_arg(args, int);
                unsigned int magnitude;
                int is_neg = (val < 0);
                char sign_char = '\0';
                int digits;
                int pad_count;

                if (is_neg) {
                    sign_char = '-';
                    magnitude = (unsigned int)(-(val + 1)) + 1u;
                } else {
                    sign_char = force_sign ? '+' : '\0';
                    magnitude = (unsigned int)val;
                }

                digits = mini_unsigned_length(magnitude, 10u);
                pad_count = width - digits - (sign_char != '\0' ? 1 : 0);

                if (pad_count < 0) {
                    pad_count = 0;
                }

                if (!zero_pad) {
                    mini_append_repeat(&str, end, ' ', pad_count);
                }
                if (sign_char != '\0' && str < end) {
                    *str++ = sign_char;
                }
                if (zero_pad) {
                    mini_append_repeat(&str, end, '0', pad_count);
                }
                mini_append_unsigned(&str, end, magnitude, 10u, 0, 0, ' ');
                break;
            }
            case 'u': {
                unsigned int val = va_arg(args, unsigned int);
                mini_append_unsigned(&str, end, val, 10u, 0, width, zero_pad ? '0' : ' ');
                break;
            }
            case 'x':
            case 'X': {
                unsigned int val = va_arg(args, unsigned int);
                mini_append_unsigned(&str, end, val, 16u, *p == 'X', width, zero_pad ? '0' : ' ');
                break;
            }
            case 's': {
                const char *s = va_arg(args, char *);
                if (s == RT_NULL) {
                    s = "(null)";
                }
                while (*s && str < end) *str++ = *s++;
                break;
            }
            case 'c': {
                if (str < end) *str++ = (char)va_arg(args, int);
                break;
            }
            case 'f': {
                double val = va_arg(args, double); // float is promoted to double
                if (precision < 0) precision = 6; // Default precision
                
                if (val < 0) {
                    if (str < end) *str++ = '-';
                    val = -val;
                }

                // Rounding
                double rounding = 0.5;
                for (int k = 0; k < precision; k++) rounding /= 10.0;
                val += rounding;
                
                int int_part = (int)val;
                double frac_part = val - int_part;
                
                // Print int part
                char temp[16];
                int i = 0;
                if (int_part == 0) temp[i++] = '0';
                while (int_part != 0 && i < 15) {
                    temp[i++] = (int_part % 10) + '0';
                    int_part /= 10;
                }
                while (i > 0 && str < end) *str++ = temp[--i];
                
                // Print dot and frac part
                if (precision > 0 && str < end) {
                    *str++ = '.';
                    while (precision-- > 0 && str < end) {
                        frac_part *= 10;
                        int digit = (int)frac_part;
                        *str++ = digit + '0';
                        frac_part -= digit;
                    }
                }
                break;
            }
            case '%': {
                if (str < end) {
                    *str++ = '%';
                }
                break;
            }
            default: // Unknown or %, print literal
                if (str < end) *str++ = '%';
                if (str < end) *str++ = *p;
                break;
        }
    }
    *str = '\0';
    return str - buffer;
}

static int mini_snprintf(char *buffer, size_t size, const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    int ret = mini_vsnprintf(buffer, size, fmt, args);
    va_end(args);
    return ret;
}

static void ips_text_sanitize_inplace(char *text)
{
    while (text && *text) {
        if (*text == '\r' || *text == '\n' || *text == '\t') {
            *text = ' ';
        }
        text++;
    }
}

#if !PWA_ENABLED
static void ips_phone_vshow(uint16 x, uint16 y, uint16 color,
                            uint8 try_only, const char *fmt, va_list args)
{
    char buffer[512];
    char text_buffer[256];

    if (!wifi_enabled) return;

    mini_vsnprintf(text_buffer, sizeof(text_buffer), fmt, args);
    ips_text_sanitize_inplace(text_buffer);
    rt_snprintf(buffer, sizeof(buffer), "#IPS#%d,%d,%d,%s", x, y, color, text_buffer);

    (void)try_only;
    (void)wifi_phone_queue_ips_slot(x, y, buffer);
}
#endif

void ipsPhone_show(uint16 x, uint16 y, uint16 color, const char *fmt, ...) {
#if PWA_ENABLED
    (void)x;
    (void)y;
    (void)color;
    (void)fmt;
    return;
#else
    va_list args;

    va_start(args, fmt);
    ips_phone_vshow(x, y, color, 0u, fmt, args);
    va_end(args);
#endif
}

void ipsPhone_try_show(uint16 x, uint16 y, uint16 color, const char *fmt, ...) {
#if PWA_ENABLED
    (void)x;
    (void)y;
    (void)color;
    (void)fmt;
    return;
#else
    va_list args;

    va_start(args, fmt);
    ips_phone_vshow(x, y, color, 1u, fmt, args);
    va_end(args);
#endif
}

static uint8 wifi_spi_send_map_now(const char* map_data) {
#if PWA_ENABLED
    (void)map_data;
    return 0u;
#else
    char buffer[320];

    if (!wifi_enabled || !s_wifi_transport_ready || !map_data) return 1u;
    rt_snprintf(buffer, sizeof(buffer), "#MAP#%s", map_data);
    return wifi_spi_try_send_datagram((const uint8 *)buffer, strlen(buffer));
#endif
}

void wifi_spi_send_map(const char* map_data) {
#if PWA_ENABLED
    (void)map_data;
    return;
#else
    wifi_spi_queue_map(map_data, 0u);
#endif
}

void wifi_spi_queue_map(const char* map_data, uint8 notify_received) {
#if PWA_ENABLED
    (void)map_data;
    (void)notify_received;
    return;
#else
    size_t length;
    rt_base_t level;

    if (!wifi_enabled || map_data == RT_NULL) return;
    length = strlen(map_data);
    if (length == 0u || length >= WIFI_PENDING_MAP_MAX_LEN) return;

    level = rt_hw_interrupt_disable();
    memcpy(s_wifi_pending_map, map_data, length + 1u);
    if (length + 1u < sizeof(s_wifi_pending_map)) {
        memset(s_wifi_pending_map + length + 1u, 0,
               sizeof(s_wifi_pending_map) - length - 1u);
    }
    s_wifi_pending_map_notify = notify_received ? 1u : 0u;
    s_wifi_pending_map_valid = 1u;
    rt_hw_interrupt_enable(level);
#endif
}

uint8 wifi_spi_queue_datagram(const uint8 *data, uint16 length)
{
#if PWA_ENABLED
    (void)data;
    (void)length;
    return 0u;
#else
    return wifi_phone_try_queue_data(data, length);
#endif
}

void wifi_spi_send_car(int r, int c, float dr, float dc) {
#if PWA_ENABLED
    (void)r;
    (void)c;
    (void)dr;
    (void)dc;
    return;
#else
    if (!wifi_enabled || !s_wifi_worker_ready) return;
    char buffer[64];
    mini_snprintf(buffer, sizeof(buffer), "#CAR#%d,%d;%.2f,%.2f", r, c, dr, dc);
    wifi_phone_try_queue_frame(buffer);
#endif
}

void wifi_spi_send_pos(float x, float y) {
#if PWA_ENABLED
    (void)x;
    (void)y;
    return;
#else
    if (!wifi_enabled || !s_wifi_worker_ready) return;
    char buffer[64];
    mini_snprintf(buffer, sizeof(buffer), "#POS#%.2f,%.2f", x, y);
    wifi_phone_try_queue_frame(buffer);
#endif
}

#if !PWA_ENABLED
static void wifi_phone_service_pending_tx(void)
{
    char map_data[WIFI_PENDING_MAP_MAX_LEN];
    uint8 notify_received = 0u;
    WifiTelemetryFrame frame;
    uint8 sent_count = 0u;

    if (wifi_phone_try_take_map(map_data, &notify_received)) {
        if (wifi_spi_send_map_now(map_data) != 0u) {
            wifi_phone_restore_map_if_empty(map_data, notify_received);
            return;
        }
        if (notify_received) {
            ipsPhone_show(IPS_X_LEFT, IPS_LINE0, PINK, "已收到地图");
        }
    }

    while (sent_count < WIFI_TX_BUDGET_PER_PASS) {
        uint8 slot_index = 0u;
        uint32 generation = 0u;

        if (!wifi_phone_peek_ips_slot(&frame, &slot_index, &generation)) {
            break;
        }
        if (wifi_spi_try_send_datagram((const uint8 *)frame.data, frame.length) != 0u) {
            return;
        }
        wifi_phone_complete_ips_slot(slot_index, generation);
        sent_count++;
    }

    while (sent_count < WIFI_TX_BUDGET_PER_PASS && wifi_phone_try_pop_frame(&frame)) {
        (void)wifi_spi_try_send_datagram((const uint8 *)frame.data, frame.length);
        sent_count++;
    }
}
#endif

void wifi_spi_assistant_thread_entry(void *parameter) {
    (void)parameter;
    uint32_t last_wifi_zero_log_tick = 0;
    while (1) {
        data_length = wifi_spi_read_buffer(wifi_spi_get_data_buffer, sizeof(wifi_spi_get_data_buffer) - 1);
        if (data_length > 0) {
            wifi_spi_get_data_buffer[data_length] = '\0'; // Crucial: ensure null termination for strstr/sscanf
            // Check for PING command
            if (strstr((const char *)wifi_spi_get_data_buffer, "PING")) {
                // Reply with PONG multiple times to ensure reception
                for (int i = 0; i < 3; i++) {
                    (void)wifi_spi_try_send_datagram((const uint8 *)"PONG", 4u);
                    // Small delay to prevent packet merging
                    rt_thread_mdelay(10);
                }
            } else if (strstr((const char *)wifi_spi_get_data_buffer, "BTN_UP")) {
                extern rt_sem_t key1_sem;
                rt_sem_release(key1_sem);
                buzzer_try_send(1);
            } else if (strstr((const char *)wifi_spi_get_data_buffer, "BTN_DOWN")) {
                extern rt_sem_t key3_sem;
                rt_sem_release(key3_sem);
                buzzer_try_send(1);
            } else if (strstr((const char *)wifi_spi_get_data_buffer, "BTN_LEFT")) {
                uint32_t now_tick = rt_tick_get();
                uint32_t delta_ms = (now_tick >= s_wifi_key4_last_tick_ms) ? (now_tick - s_wifi_key4_last_tick_ms) : 0u;
                if (s_wifi_key4_last_tick_ms != 0u && delta_ms < WIFI_KEY4_DEDUP_MS) {
                    LOG_I("[KEY4 SAFE] src=wifi reject=dedup tick=%u delta=%u raw=%s\n",
                               (unsigned int)now_tick,
                               (unsigned int)delta_ms,
                               wifi_spi_get_data_buffer);
                } else {
                    int key4_ret = semantic_manual_request_phase0_start_from_source("wifi", now_tick);
                    if (key4_ret == 0) {
                        s_wifi_key4_last_tick_ms = now_tick;
                        buzzer_try_send(1);
                    } else {
                        LOG_I("[KEY4 SAFE] src=wifi phase0_rejected ret=%d state=%s raw=%s\n",
                                   key4_ret,
                                   semantic_manual_get_state_name(),
                                   wifi_spi_get_data_buffer);
                    }
                }
            } else if (strstr((const char *)wifi_spi_get_data_buffer, "BTN_RIGHT")) {
                extern rt_sem_t key2_sem;
                rt_sem_release(key2_sem);
                buzzer_try_send(1);
            } else if (strstr((const char *)wifi_spi_get_data_buffer, "BTN_MID")) {
                extern rt_sem_t key5_sem;
                rt_sem_release(key5_sem);
                buzzer_try_send(1);
            } else if (strstr((const char *)wifi_spi_get_data_buffer, "DEMO_ON")) {
                semantic_set_demo_enabled(1);
            } else if (strstr((const char *)wifi_spi_get_data_buffer, "DEMO_OFF")) {
                semantic_set_demo_enabled(0);
            }
            // Handle ID Buttons (BTN_0..9, BTN_A..J)
            else if (strstr((char *)wifi_spi_get_data_buffer, "BTN_")) {
                char *p = strstr((char *)wifi_spi_get_data_buffer, "BTN_");
                char id = p[4];
                if ((id >= '0' && id <= '9') || (id >= 'A' && id <= 'Z')) {
                    extern void semantic_notify_identification(char id);
                    semantic_notify_identification(id);
                    buzzer_try_send(1);
                }
            } else if (strstr((const char *)wifi_spi_get_data_buffer, "#PID#")) {
                float p = 0, i = 0, d = 0;
                char *ptr = strstr((const char *)wifi_spi_get_data_buffer, "#PID#");
                if (ptr) {
                    ptr += 5; // Skip #PID#
                    if (sscanf(ptr, "%f,%f,%f", &p, &i, &d) == 3) {
                        SysAngleHoldPID_kp = p;
                        SysAngleHoldPID_ki = i;
                        SysAngleHoldPID_kd = d;
                        SysAngleTurnPID_kp = p;
                        SysAngleTurnPID_ki = i;
                        SysAngleTurnPID_kd = d;
                        buzzer_try_send(1);
                    }
                }
            }

            if (parse_joystick_command((const char *)wifi_spi_get_data_buffer, &joystick_data) == 0) {
                int lx = joystick_data.lx;
                int ly = joystick_data.ly;
                int rx = 1 * joystick_data.rx;//平移量
                int ry = 1 * joystick_data.ry;
                if (lx > 100) lx = 100; if (lx < -100) lx = -100;
                if (ly > 100) ly = 100; if (ly < -100) ly = -100;
                if (rx > 100) rx = 100; if (rx < -100) rx = -100;
                if (ry > 100) ry = 100; if (ry < -100) ry = -100;
                float omega = 0.0f;
                float angle_deg = 0.0f;
                float speed = 0.0f;
                int mag2 = rx * rx + ry * ry;
                int lmag2 = lx * lx + ly * ly;
                const float rot_gain = 0.035f;
                const float trans_gain = 0.008f;
                if (lmag2 > 25) {
                    float langle = atan2f((float)ly, (float)lx) * 57.29578f;
                    float lmag = sqrtf((float)lmag2);
                    float d_pos_x = langle; if (d_pos_x < 0) d_pos_x = -d_pos_x;
                    float d_neg_x1 = langle - 180.0f; if (d_neg_x1 < 0) d_neg_x1 = -d_neg_x1;
                    float d_neg_x2 = langle + 180.0f; if (d_neg_x2 < 0) d_neg_x2 = -d_neg_x2;
                    float d_neg_x = (d_neg_x1 < d_neg_x2) ? d_neg_x1 : d_neg_x2;
                    float d_pos_y = langle - 90.0f; if (d_pos_y < 0) d_pos_y = -d_pos_y;
                    float d_neg_y = langle + 90.0f; if (d_neg_y < 0) d_neg_y = -d_neg_y;
                    if (d_pos_x <= 45.0f || d_neg_x <= 45.0f) {
                        if (lx > 0) omega = -rot_gain * lmag; else omega = +rot_gain * lmag;
                    } else if (d_pos_y <= 45.0f) {
                        if (mag2 <= 25) { angle_deg = 0.0f; speed = +trans_gain * lmag; }
                    } else if (d_neg_y <= 45.0f) {
                        if (mag2 <= 25) { angle_deg = 0.0f; speed = -trans_gain * lmag; }
                    }
                }
                if (mag2 > 25) {
                    angle_deg = atan2f((float)(-rx), (float)ry) * 57.29578f;
                    speed = sqrtf((float)mag2) * trans_gain;
                }
                
                // 只有当真正收到有效的摇杆指令，并且摇杆有动作时，才去覆盖控制速度。
                // 否则如果有自动任务在运行，WIFI线程不断发出(0,0,0)会导致小车原地卡死
                extern volatile bool g_is_calibrating;
                if (!g_is_calibrating) {
                    if (mag2 > 25 || lmag2 > 25) {
                        move_omnidirectional(angle_deg, speed, omega, 0);
                    } else {
                        // 当摇杆回中时，清除 joystick_vel
                        uint32_t now_tick = rt_tick_get();
                        if (last_wifi_zero_log_tick == 0 || (now_tick - last_wifi_zero_log_tick) >= 200) {
                            last_wifi_zero_log_tick = now_tick;
                            LOG_I("[WIFI ZERO] clearing joystick_vel due to centered sticks. raw=%s\n",
                                       wifi_spi_get_data_buffer);
                        }
                        move_omnidirectional(0, 0, 0, 0);
                    }
                }
            }

            memset(wifi_spi_get_data_buffer, 0, data_length);
        }

        // Periodically send global position (e.g., every 100ms)
        static int pos_send_cnt = 0;
        if (++pos_send_cnt >= 5) {
            pos_send_cnt = 0;
            wifi_spi_send_pos(current_position.x, current_position.y);
        }
#if !PWA_ENABLED
        wifi_phone_service_pending_tx();
#endif
        rt_thread_mdelay(20);
    }
}

static void wifi_spi_mark_init_failed(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

#if !PWA_ENABLED
    s_wifi_transport_ready = 0u;
    s_wifi_worker_ready = 0u;
#endif
    s_wifi_init_state = 3u;
    wifi_enabled = false;
    rt_hw_interrupt_enable(level);
}

static void wifi_spi_init_thread_entry(void *parameter)
{
  uint8 wifi_retry_count = 0u;
  uint8 socket_retry_count = 0u;
  rt_thread_t tid = RT_NULL;

  (void)parameter;

  while (wifi_spi_init(WIFI_SSID, WIFI_PASSWORD)) {
    wifi_retry_count++;
    if (wifi_retry_count >= WIFI_INIT_MAX_RETRY) {
      LOG_I("\n WiFi init failed after %d attempts, continue without WiFi\n", WIFI_INIT_MAX_RETRY);
      wifi_spi_mark_init_failed();
      return;
    }
    LOG_I("\n connect wifi failed. retry %d/%d\n", wifi_retry_count, WIFI_INIT_MAX_RETRY);
    rt_thread_mdelay(1000);
  }
  LOG_I(" module version:%s\n", wifi_spi_version);
  LOG_I(" module mac    :%s\n", wifi_spi_mac_addr);
  LOG_I(" module ip     :%s\n", wifi_spi_ip_addr_port);
  buzzer_try_send(2);

#if PWA_ENABLED
  /* PWA: TCP 连接 (与 seekfree_assistant 上位机一致, 参考 E6_08 例程) */
  while (wifi_spi_socket_connect("TCP", WIFI_SPI_TARGET_IP, WIFI_SPI_TARGET_PORT, WIFI_SPI_LOCAL_PORT)) {
    socket_retry_count++;
    if (socket_retry_count >= WIFI_INIT_MAX_RETRY) {
      wifi_spi_mark_init_failed();
      return;
    }
    LOG_I("PWA TCP connect failed, retry\n");
    rt_thread_mdelay(100);
  }
  tid = rt_thread_create("pwa", pwa_thread_entry, RT_NULL, 4096, 15, 10);
#else
  /* joystick: UDP 连接 (AUTO=0 改手动, 行为同原 AUTO=2) */
  while (wifi_spi_socket_connect("UDP", WIFI_SPI_TARGET_IP, WIFI_SPI_TARGET_PORT, WIFI_SPI_LOCAL_PORT)) {
    socket_retry_count++;
    if (socket_retry_count >= WIFI_INIT_MAX_RETRY) {
      wifi_spi_mark_init_failed();
      return;
    }
    rt_thread_mdelay(100);
  }
  s_wifi_transport_ready = 1u;
  tid = rt_thread_create("wifi_spi", wifi_spi_assistant_thread_entry,
                         RT_NULL, 4096, 15, 10);
#endif
  if (tid != RT_NULL) {
#if !PWA_ENABLED
    s_wifi_worker_ready = 1u;
#endif
    s_wifi_init_state = 2u;
    rt_thread_startup(tid);
  } else {
    wifi_spi_mark_init_failed();
  }
}

void wifi_spi_demo(void)
{
  rt_base_t level;
  rt_thread_t tid;

  level = rt_hw_interrupt_disable();
  if (s_wifi_init_state == 1u || s_wifi_init_state == 2u) {
    rt_hw_interrupt_enable(level);
    return;
  }
  s_wifi_init_state = 1u;
  wifi_enabled = true;
#if !PWA_ENABLED
  s_wifi_transport_ready = 0u;
  s_wifi_worker_ready = 0u;
#endif
  rt_hw_interrupt_enable(level);

  tid = rt_thread_create("wifiinit", wifi_spi_init_thread_entry,
                         RT_NULL, 4096, WIFI_INIT_THREAD_PRIORITY, 10);
  if (tid != RT_NULL) {
    rt_thread_startup(tid);
  } else {
    wifi_spi_mark_init_failed();
    buzzer_set_persistent_error(BUZZ_DIGIT_SYSTEM_FAULT);
  }
}

int parse_joystick_command(const char *command, JoystickData *data) {
    if (command == NULL || data == NULL) {
        return -1; 
    }

    // Init with 0
    data->lx = 0;
    data->ly = 0;
    data->rx = 0;
    data->ry = 0;

    const char *ptr;

    // Parse LX
    ptr = strstr(command, "LX");
    if (ptr) data->lx = atoi(ptr + 2);
    else return -1;

    // Parse LY
    ptr = strstr(command, "LY");
    if (ptr) data->ly = atoi(ptr + 2);
    else return -1;

    // Parse RX
    ptr = strstr(command, "RX");
    if (ptr) data->rx = atoi(ptr + 2);
    else return -1;

    // Parse RY
    ptr = strstr(command, "RY");
    if (ptr) data->ry = atoi(ptr + 2);
    else return -1;

    return 0;
}

MSH_CMD_EXPORT(wifi_spi_demo, wifi spi demo);
