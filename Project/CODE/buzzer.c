#include "buzzer.h"
#include "rtthread.h"

/* mailbox 命令编码 (rt_ubase_t = 32-bit on this platform)
 *   高 16 bit: 命令 (0=legacy beep, 1=morse digit, 2=morse code)
 *   低 16 bit: payload
 * cmd=0 时整字即 beep count, 完整保留老调用方语义 (buzzer_try_send(1/2/3))
 */
#define BUZZER_CMD_SHIFT       16
#define BUZZER_CMD_MASK        0xFFFFu
#define BUZZER_CMD_BEEP        0u
#define BUZZER_CMD_MORSE_DIGIT 1u
#define BUZZER_CMD_MORSE_CODE  2u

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


rt_mailbox_t buzzer_mailbox =RT_NULL;

 void buzzer_try_send(int beep_count) {
     if (buzzer_mailbox != RT_NULL) {
         rt_mb_send(buzzer_mailbox, beep_count);
     }
 }

void buzzer_play_morse_digit(int digit) {
    if (buzzer_mailbox == RT_NULL) return;
    if (digit < 0 || digit > 9) return;
    rt_ubase_t msg = ((rt_ubase_t)BUZZER_CMD_MORSE_DIGIT << BUZZER_CMD_SHIFT) |
                     (rt_ubase_t)digit;
    rt_mb_send(buzzer_mailbox, msg);
}

void buzzer_play_morse_code(int code) {
    if (buzzer_mailbox == RT_NULL) return;
    if (code < 0 || code > 9999) return;
    rt_ubase_t msg = ((rt_ubase_t)BUZZER_CMD_MORSE_CODE << BUZZER_CMD_SHIFT) |
                     ((rt_ubase_t)code & BUZZER_CMD_MASK);
    rt_mb_send(buzzer_mailbox, msg);
}

/* 内部辅助: 播一个莫斯码 element
 *   is_dash=1 -> 蜂鸣 3u + 静音 1u (intra-character gap)
 *   is_dash=0 -> 蜂鸣 1u + 静音 1u
 */
static void buzzer_play_element(int is_dash) {
    int on_units = is_dash ? 3 : 1;
    gpio_set(BUZZER_PIN, 1);
    rt_thread_mdelay(on_units * MORSE_UNIT_MS);
    gpio_set(BUZZER_PIN, 0);
    rt_thread_mdelay(MORSE_UNIT_MS);
}

/* 内部辅助: 播一个数字的 5 个 element, 末尾仅含 1u intra-gap
 * 调用方负责补齐后续 letter gap (再加 2u) 或 word gap (再加 6u)
 */
static void buzzer_play_digit_pattern(int digit) {
    rt_uint8_t pattern = morse_digit_table[digit];
    for (int bit = 4; bit >= 0; bit--) {
        buzzer_play_element((pattern >> bit) & 0x1);
    }
}

 void buzzer_entry(void *parameter) {
  rt_ubase_t mb_data;
  while (1) {
    // 接收邮箱数据，如果没有数据则持续等待并释放CPU控制权
    rt_mb_recv(buzzer_mailbox, &mb_data, RT_WAITING_FOREVER);

    rt_uint32_t cmd     = (rt_uint32_t)(mb_data >> BUZZER_CMD_SHIFT);
    rt_uint32_t payload = (rt_uint32_t)(mb_data & BUZZER_CMD_MASK);

    if (cmd == BUZZER_CMD_BEEP) {
      /* 老路径: mb_data 整字即 beep count, 保留原 50ms on/off 节奏 */
      int beep_count = (int)mb_data;

      // 防止内存损坏或异常值导致蜂鸣器死循环鸣叫，限制单次最大鸣叫次数
      if (beep_count <= 0) continue;
      if (beep_count > 10) beep_count = 10;

      while (beep_count > 0) {
        beep_count--;
        gpio_set(BUZZER_PIN, 1); // 打开蜂鸣器
        rt_thread_mdelay(50);    // 延时
        gpio_set(BUZZER_PIN, 0); // 关闭蜂鸣器
        rt_thread_mdelay(50);    // 延时
      }
    } else if (cmd == BUZZER_CMD_MORSE_DIGIT) {
      if (payload > 9) continue;
      buzzer_play_digit_pattern((int)payload);
      /* 末尾补到 word gap (7u). element 后已含 1u, 再补 6u */
      rt_thread_mdelay(6 * MORSE_UNIT_MS);
    } else if (cmd == BUZZER_CMD_MORSE_CODE) {
      rt_uint32_t v = payload;
      int digits[4];
      int n = 0;

      /* 十进制拆位, 高位先发 */
      if (v == 0) {
        digits[n++] = 0;
      } else {
        while (v > 0 && n < 4) {
          digits[n++] = (int)(v % 10);
          v /= 10;
        }
      }

      for (int i = n - 1; i >= 0; i--) {
        buzzer_play_digit_pattern(digits[i]);
        if (i > 0) {
          /* 数字间补到 letter gap (3u). 已 1u, 再补 2u */
          rt_thread_mdelay(2 * MORSE_UNIT_MS);
        } else {
          /* 末尾补到 word gap (7u). 已 1u, 再补 6u */
          rt_thread_mdelay(6 * MORSE_UNIT_MS);
        }
      }
    }
    /* 其他 cmd: 静默丢弃, 不阻塞线程 */
  }
}

void buzzer_init(void) {
  rt_thread_t tid = RT_NULL;

  // 创建邮箱
  buzzer_mailbox = rt_mb_create("buzzer", 20, RT_IPC_FLAG_FIFO);

  // 创建蜂鸣器的线程
  tid = rt_thread_create("buzzer", buzzer_entry, RT_NULL, 2048, 12, 2);

  // 启动线程
  if (RT_NULL != tid) {
    rt_thread_startup(tid);
  }
}
MSH_CMD_EXPORT(buzzer_init, buzzer_init);