#ifndef parameter_wifi_adjustment_h_
#define parameter_wifi_adjustment_h_
#include "project_compile_switches.h"
#include "common.h"

/* ============================================================================
 * PWA - Parameter WiFi Adjustment (seekfree_assistant V1 官方协议, WIFI_SPI)
 *   Master switch: PWA_ENABLED in project_compile_switches.h
 *     0 = fully disabled, zero code / zero overhead
 *
 *   使用 seekfree_assistant V1 协议 (匹配 V1 逐飞助手上位机):
 *     - 示波器: oscilloscope_send
 *       帧: 0xAA | (0x10 | channel_num) | check_sum | length | float...
 *     - 参数:   debug_param_analysis (内部已切 V1 解析)
 *       帧: 0x55 | 0x20(cmd) | channel | check_sum | float
 *
 *   独占 wifi_spi: PWA_ENABLED=1 时, wifi_spi_demo 不创建 joystick 线程,
 *     改创建 pwa 线程 (本文件 pwa_thread_entry). 单 WiFi-SPI 模块二选一.
 *   独占 IPS200PRO: PWA=1 且 display_enabled 时, main 不调 display_demo,
 *     改由 pwa_disp 线程独占 IPS200PRO 显示调参页.
 *
 *   依赖 (其他模块提供, PWA_ENABLED-guarded):
 *     - g_pwa_move_total_dist_cm / g_pwa_move_remain_dist_cm  (motion_model.c)
 *     - g_pwa_start_zone_distance_cm_first                    (serial_uart.c)
 * ========================================================================== */

#if PWA_ENABLED

#include "seekfree_assistant.h"

/* ---- Oscilloscope channel layout (V1 最大 8 通道) ---- */
#define PWA_OSC_CHANNEL_NUM     (7)
/*   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_DEFAULT:
 *   ch0: |理论目标速度| (4 轮一致, 取绝对值发 1 个, 脉冲/5ms)
 *   ch1: |LF actual speed| (encoder pulses/5ms)
 *   ch2: |RF actual speed|
 *   ch3: |LB actual speed|
 *   ch4: |RB actual speed|
 *   ch5: traveled distance (total - remain) cm
 *   ch6: total set distance cm
 *
 *   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_ANGLE_PID:
 *   ch0: current_angle (deg)
 *   ch1: AngleSetpoint (deg)
 *   ch2: wrapped angle error (deg)
 *   ch3: gyro_z_dps (deg/s, 跟随 IMU_GYRO_SOURCE 当前选择)
 *   ch4: SysAnglePID_out
 *   ch5: g_motion_angle_pid_mode (0=HOLD, 1=TURN)
 *   ch6: flags bit0=current_angle_start_flag, bit1=SysAnglePID_flag
 *
 *   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_SPEED_STEP_SUMMARY:
 *   ch0: |common speed target| (pulse/5ms)
 *   ch1..ch4: |LF/RF/LB/RB feedback|, 取绝对值便于四轮宏观对比
 *   ch5: step running (0/1)
 *   ch6: remaining_ms
 *
 *   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_SPEED_STEP_SINGLE:
 *   ch0: selected wheel actual signed target
 *   ch1: selected wheel actual signed feedback
 *   ch2: selected wheel error
 *   ch3: selected wheel PID out
 *   ch4: wheel id (0=LF,1=RF,2=LB,3=RB)
 *   ch5: step running (0/1)
 *   ch6: remaining_ms
 */

/* ---- Oscilloscope ring buffer (5ms PIT_CH0 中断采样, PWA 线程降频发送) ----
 *   采样在 5ms 速度环中断里完成 (Target/encoder 同拍配对, 无假相位差);
 *   PWA 线程默认 20ms 从 ring 取一帧发送, 降低 V1 TCP/WiFi-SPI 长跑压力.
 *   满则丢最旧帧并保留最新采样, 避免发送端长期看到旧数据像卡住.
 *   所有通道发出前做 NaN/Inf/极端值钳位, 避免上位机被坏 float 卡住. */
#define PWA_OSC_RING_SIZE       (8)     /* 环形深度 (8×5ms=40ms 吸收线程抖动) */

/* 5ms 中断采样入口. 由 PIT_CH0 handler 在 PID_thread_entry_1 之后调用. */
void pwa_osc_sample(void);

/* ---- Param combos (ch8 on upper-computer sends 0..26 to select) ----
 *   combo 0-3: 4 方向 4 轮同步 PID+bias (快速调参, ch1-3=kp/ki/kd 4轮同步, ch4-7=bias)
 *   combo 4:   max_out 4 向 + start_zone (ch1-4=max_out, ch5=start_zone, ch6-7 保留)
 *   combo 5-7: profile 按距离档分组 (5=NORMAL/6=LONG/7=SHORT, ch1-3=FWD_BACK, ch4-6=LATERAL)
 *   combo 8-19: 单轮 PID 微调 (4 方向 × 3 参数 kp/ki/kd, ch1-4=LF/RF/LB/RB, ch5-7 保留)
 *   combo 20:   涵道风扇档位占空比 (NORMAL/LONG/SHORT × 左/右 = 6 路, ch1-6, ch7 保留)
 *   combo 21:   位置环 PD + 三档死区 (ch1-6)
 *   combo 22:   位置环 KP taper 距离/倍率 (ch1-6)
 *   combo 23:   位置环 KD taper 倍率 (ch1-3, ch4-7 保留)
 *   combo 24:   HOLD 航向保持角度环 PID/限幅/死区 (ch1-6)
 *   combo 25:   TURN 转向角度环 PID/限幅/死区 (ch1-6)
 *   combo 26:   TURN 小误差段角度环 PID/限幅 (ch1-5, ch6-7 保留) */
#define PWA_COMBO_COUNT         (27)
#define PWA_PARAM_CHANNELS      (7)   /* ch1..ch7 tune, ch8 selects combo */

extern int g_pwa_combo;                 /* current combo 0..26, set by ch8 */

/* PWA 线程入口. 由 wifi_spi_demo 在 PWA_ENABLED=1 时创建 (替代 joystick 线程).
 *   独占 wifi_spi, 使用 seekfree_assistant V1 官方协议:
 *     - seekfree_assistant_oscilloscope_send 发送示波器波形 (V1 帧 0xAA)
 *     - seekfree_assistant_debug_param_analysis 解析上位机下发的参数 (V1 帧 0x55)
 *   线程节拍 5ms; 示波器默认 20ms 一帧, 参数轮询 20ms 一次. */
void pwa_thread_entry(void *parameter);

#endif /* PWA_ENABLED */

#endif /* parameter_wifi_adjustment_h_ */
