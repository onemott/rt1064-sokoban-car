#ifndef parameter_wifi_adjustment_h_
#define parameter_wifi_adjustment_h_
#include "common.h"

/* ============================================================================
 * PWA - Parameter WiFi Adjustment (seekfree_assistant V1 官方协议, WIFI_SPI)
 *   Master switch: PWA_ENABLED (0 = fully disabled, zero code / zero overhead)
 *
 *   与 E6_08_wifi_spi_oscilloscope_demo 例程完全一致 (seekfree_assistant V1):
 *     - 示波器: seekfree_assistant_oscilloscope_data (全局) + oscilloscope_send
 *     - 参数:   seekfree_assistant_data_analysis + seekfree_assistant_parameter[]/update_flag[]
 *
 *   独占 wifi_spi: PWA_ENABLED=1 时, wifi_spi_demo 不创建 joystick 线程,
 *     改创建 pwa 线程 (本文件 pwa_thread_entry). 单 WiFi-SPI 模块二选一.
 *   独占 IPS200PRO: PWA=1 且 display_enabled 时, main 不调 display_demo,
 *     PWA 线程独占 IPS200PRO 显示调参页.
 *
 *   依赖 (其他模块提供, PWA_ENABLED-guarded):
 *     - g_pwa_move_total_dist_cm / g_pwa_move_remain_dist_cm  (motion_model.c)
 *     - g_pwa_start_zone_distance_cm_first                    (serial_uart.c)
 * ========================================================================== */

#ifndef PWA_ENABLED
#define PWA_ENABLED  (0)
#endif

#if PWA_ENABLED

#include "seekfree_assistant.h"

/* ---- Oscilloscope channel layout (V1 最大 8 通道) ---- */
#define PWA_OSC_CHANNEL_NUM     (7)
/*   ch0: |理论目标速度| (4 轮一致, 取绝对值发 1 个, 脉冲/5ms)
 *   ch1: |LF actual speed| (encoder pulses/5ms)
 *   ch2: |RF actual speed|
 *   ch3: |LB actual speed|
 *   ch4: |RB actual speed|
 *   ch5: traveled distance (total - remain) cm
 *   ch6: total set distance cm
 */

/* ---- Param combos (ch8 on upper-computer sends 0..9 to select) ---- */
#define PWA_COMBO_COUNT         (10)
#define PWA_PARAM_CHANNELS      (7)   /* ch1..ch7 tune, ch8 selects combo */

extern int g_pwa_combo;                 /* current combo 0..9, set by ch8 */

/* PWA 线程入口. 由 wifi_spi_demo 在 PWA_ENABLED=1 时创建 (替代 joystick 线程).
 *   独占 wifi_spi, 使用 seekfree_assistant V1 官方协议 (与 E6_08 例程一致):
 *     - seekfree_assistant_oscilloscope_send 发送示波器波形 (填全局 oscilloscope_data)
 *     - seekfree_assistant_data_analysis     解析上位机下发的参数 (到全局 parameter[])
 *   循环节拍 20ms. */
void pwa_thread_entry(void *parameter);

#endif /* PWA_ENABLED */

#endif /* parameter_wifi_adjustment_h_ */
