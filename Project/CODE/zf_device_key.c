#include "zf_device_key.h"
#include "rtthread.h"
#include "zf_gpio.h"
#include "zf_iomuxc.h"
#include "zf_systick.h"
#include "buzzer.h"   // BUZZER_FEEDBACK_ENABLE 按键长鸣门控

static uint32 scanner_period = 0;
static uint32 key_press_time[KEY_NUMBER];
static key_state_enum key_state[KEY_NUMBER];

static const PIN_enum key_index[KEY_NUMBER] = KEY_LIST;

void key_scanner(void) {
  uint8 i = 0;
  for (i = 0; KEY_NUMBER > i; i++) {
    if (KEY_RELEASE_LEVEL != gpio_get(key_index[i]))
    {
      key_press_time[i]++;
      if (KEY_LONG_PRESS_PERIOD / scanner_period <= key_press_time[i]) {
        key_state[i] = KEY_LONG_PRESS;
      }
    } else
    {
      if ((KEY_LONG_PRESS != key_state[i]) &&
          (KEY_MAX_SHOCK_PERIOD / scanner_period <= key_press_time[i])) {
        key_state[i] = KEY_SHORT_PRESS;
      } else {
        key_state[i] = KEY_RELEASE;
      }
      key_press_time[i] = 0;
    }
  }
}

key_state_enum key_get_state(key_index_enum key_n) { return key_state[key_n]; }

void key_clear_state(key_index_enum key_n) { key_state[key_n] = KEY_RELEASE; }

void key_clear_all_state(void) {
  key_state[0] = KEY_RELEASE;
  key_state[1] = KEY_RELEASE;
  key_state[2] = KEY_RELEASE;
  key_state[3] = KEY_RELEASE;
}

void key_init(uint32 period) {
  assert(0 < period);
  uint8 loop_temp = 0;
  for (loop_temp = 0; KEY_NUMBER > loop_temp; loop_temp++) {
    gpio_init(key_index[loop_temp], GPI, 1, GPIO_PIN_CONFIG);
    key_state[loop_temp] = KEY_RELEASE;
  }
  gpio_init(SWITCH1, GPI, 1, GPIO_PIN_CONFIG);
  gpio_init(SWITCH2, GPI, 1, GPIO_PIN_CONFIG);
  scanner_period = period;
}

void key_thread_entry(void *parameter) {
  uint8 count_beep = 0;
  uint8 count_led = 0;
  while (1) {
    if (!gpio_get(SWITCH1) || !gpio_get(SWITCH2))
    {
      if (25 > count_led) {
        gpio_set(B9, 0);
      } else {
        gpio_set(B9, 1);
      }
    } else {
      gpio_set(B9, 1);
    }

    count_led = ((count_led != 100) ? (count_led + 1) : (1));

    key_scanner();

    if (KEY_SHORT_PRESS == key_get_state(KEY_1) ||
        KEY_SHORT_PRESS == key_get_state(KEY_2) ||
        KEY_SHORT_PRESS == key_get_state(KEY_3) ||
        KEY_SHORT_PRESS == key_get_state(KEY_4))
    {
      count_beep = 40;
      key_clear_state(KEY_1);
      key_clear_state(KEY_2);
      key_clear_state(KEY_3);
      key_clear_state(KEY_4);
    } else if (KEY_LONG_PRESS == key_get_state(KEY_1) ||
               KEY_LONG_PRESS == key_get_state(KEY_2) ||
               KEY_LONG_PRESS == key_get_state(KEY_3) ||
               KEY_LONG_PRESS == key_get_state(KEY_4))
    {
      count_beep = 40;
      key_clear_all_state();
    }

    if (count_beep) {
#if BUZZER_FEEDBACK_ENABLE
      gpio_set(B11, 1);
#endif
      count_beep--;
    } else {
#if BUZZER_FEEDBACK_ENABLE
      gpio_set(B11, 0);
#endif
    }
    rt_thread_mdelay(scanner_period);
  }
}

void key_scan_timer_init(void) {
  rt_thread_t thread_key = RT_NULL;

  if (rt_thread_find("key_scan") != RT_NULL) {
    return;
  }
  key_init(10);
  thread_key =
      rt_thread_create("key_scan", key_thread_entry, RT_NULL, 1024, 15, 10);
  if (thread_key != RT_NULL)
    rt_thread_startup(thread_key);
}

MSH_CMD_EXPORT(key_scan_timer_init, key_scan_timer_init)