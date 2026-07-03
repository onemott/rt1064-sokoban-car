#ifndef parameter_wifi_adjustment_h_
#define parameter_wifi_adjustment_h_
#include "common.h"

/* ============================================================================
 * PWA - Parameter WiFi Adjustment (seekfree_assistant V2 官方协议, WIFI_SPI)
 *   Master switch: PWA_ENABLED (0 = fully disabled, zero code / zero overhead)
 *
 *   设计原则: 完全使用 seekfree_assistant V2 官方协议, 不自创协议.
 *     - 参数接收: seekfree_assistant_debug_param_analysis (官方解析)
 *     - 示波器发送: seekfree_assistant_oscilloscope_send (官方)
 *
 *   独占 wifi_spi: PWA_ENABLED=1 时, wifi_spi_demo 不创建 joystick 线程,
 *     改创建 pwa 线程 (本文件 pwa_thread_entry). 单 WiFi-SPI 模块二选一,
 *     调参时不使用 joystick 遥控.
 *
 *   依赖 (其他模块提供, PWA_ENABLED-guarded):
 *     - g_pwa_move_total_dist_cm / g_pwa_move_remain_dist_cm  (motion_model.c)
 *     - g_pwa_start_zone_distance_cm_first                    (serial_uart.c)
 * ========================================================================== */

#ifndef PWA_ENABLED
#define PWA_ENABLED  (1)
#endif

#if PWA_ENABLED

#include "seekfree_assistant.h"

/* ---- Oscilloscope channel layout (V2 supports up to 16) ---- */
#define PWA_OSC_CHANNEL_NUM     (7)
/*   ch0: |theoretical target speed| (4 wheels share same |target|, send 1)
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

extern seekfree_assistant_debug_param_struct g_pwa_debug_para;
extern int g_pwa_combo;                 /* current combo 0..9, set by ch8 */

/* PWA 线程入口. 由 wifi_spi_demo 在 PWA_ENABLED=1 时创建 (替代 joystick 线程).
 *   独占 wifi_spi, 使用官方 seekfree_assistant V2 协议:
 *     - seekfree_assistant_debug_param_analysis 解析上位机下发的参数帧 (0x55 头)
 *     - seekfree_assistant_oscilloscope_send    发送示波器波形
 *   循环节拍 20ms. */
void pwa_thread_entry(void *parameter);

#endif /* PWA_ENABLED */

#endif /* parameter_wifi_adjustment_h_ */
