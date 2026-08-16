#ifndef parameter_wifi_adjustment_h_
#define parameter_wifi_adjustment_h_
#include "project_compile_switches.h"
#include "common.h"

/* ============================================================================
 * PWA - 参数 WiFi 调参 (seekfree_assistant V1 官方协议, WIFI_SPI)
 *   总开关: project_compile_switches.h 里的 PWA_ENABLED
 *     0 = 完全关闭, 零代码 / 零运行开销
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
 *     - g_pwa_move_delta_x_cm / g_pwa_move_delta_y_cm / target_dist (motion_model.c)
 *     - g_pwa_start_zone_distance_cm_first                    (serial_uart.c)
 * ========================================================================== */

#if PWA_ENABLED

#include "seekfree_assistant.h"

/* ---- 示波器通道布局 (V1 最大 8 通道) ---- */
#define PWA_OSC_CHANNEL_NUM     (8)
/*   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_DEFAULT:
 *   ch0: |planner 等效 LF target| (按当前段方向经单轮反解/四向补偿, 脉冲/2ms)
 *   ch1: |LF 实际速度| (encoder pulses/2ms)
 *   ch2: |RF 实际速度|
 *   ch3: |LB 实际速度|
 *   ch4: |RB 实际速度|
 *   ch5: |本段全局 X 位移| cm
 *   ch6: |本段全局 Y 位移| cm
 *   ch7: 本段目标设定位移 cm (sqrt(dx^2 + dy^2))
 *
 *   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_ANGLE_PID:
 *   ch0: current_angle (deg)
 *   ch1: AngleSetpoint (deg)
 *   ch2: wrap 后角度误差 (deg)
 *   ch3: gyro_z_dps (deg/s, 跟随 IMU_GYRO_SOURCE 当前选择)
 *   ch4: SysAnglePID_out
 *   ch5: g_motion_angle_pid_mode (0=HOLD, 1=TURN)
 *   ch6: 标志位 bit0=current_angle_start_flag, bit1=SysAnglePID_flag,
 *        bit2=静止 HOLD 静摩擦前馈门已关闭
 *   ch7: 保留, 固定 0
 *
 *   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_SPEED_STEP_SUMMARY:
 *   ch0: |公共速度目标| (pulse/2ms)
 *   ch1..ch4: |LF/RF/LB/RB 反馈|, 取绝对值便于四轮宏观对比
 *   ch5: 阶跃运行中 (0/1)
 *   ch6: remaining_ms
 *   ch7: 实际下发 PWM (PID + 动态前馈 + 静摩擦前馈)
 *
 *   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_SPEED_STEP_SINGLE:
 *   ch0: 当前选中车轮实际带符号目标
 *   ch1: 当前选中车轮实际带符号反馈
 *   ch2: 当前选中车轮误差
 *   ch3: 当前选中车轮 PID 输出
 *   ch4: 车轮编号 (0=LF,1=RF,2=LB,3=RB)
 *   ch5: 阶跃运行中 (0/1)
 *   ch6: remaining_ms
 *   ch7: 保留, 固定 0
 *
 *   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_IMU_RAW:
 *   ch0: gyro_z_dps
 *   ch1: acc_x_g (已扣启动静止 X offset, 1ms 一阶低通滤波后)
 *   ch2: acc_y_g (已扣启动静止 Y offset, 1ms 一阶低通滤波后)
 *   ch3: current_angle
 *   ch4: current_position.x (cm, 轮子里程/位姿链路)
 *   ch5: current_position.y (cm, 轮子里程/位姿链路)
 *   ch6: ACCEL_ODOM_ENABLED=1 时为 accel_odom.dist_x_cm, 关闭时固定 0
 *   ch7: ACCEL_ODOM_ENABLED=1 时为 accel_odom.dist_y_cm, 关闭时固定 0
 *
 *   PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_ADC_SPEED_MONITOR:
 *   ch0..ch3: LF/RF/LB/RB PWM同步raw ADC或状态码
 *             0..4095=有效, -1=PWM关闭, -2=窗口过短, -3=超时
 *   ch4..ch7: LF/RF/LB/RB 带符号编码器速度
 *   每个2ms控制拍只采一路ADC，四路轮询后每路8ms更新；速度每2ms刷新。
 *   PWA_MONITOR_ONLY_ENABLED=1 时，参数帧只消费不应用，实体按键保持控制权。
 */

/* ---- 示波器环形缓冲区 (2ms PIT_CH0 中断采样, PWA 线程降频发送) ----
 *   采样在 2ms 速度环中断里完成 (Target/encoder 同拍配对, 无假相位差);
 *   PWA 线程默认 20ms 从 ring 取一帧发送, 降低 V1 TCP/WiFi-SPI 长跑压力.
 *   满则丢最旧帧并保留最新采样, 避免发送端长期看到旧数据像卡住.
 *   所有通道发出前做 NaN/Inf/极端值钳位, 避免上位机被坏 float 卡住. */
#define PWA_OSC_RING_SIZE       (20)    /* 20 x 2ms = 40ms jitter buffer */

/* 2ms interrupt sample entry, called after PID_thread_entry_1 in PIT_CH0. */
void pwa_osc_sample(void);

/* ---- 参数组合页 (上位机 ch8 发送 0..29 选择页面) ----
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
 *   combo 26:   TURN 小误差段角度环 PID/限幅 (ch1-5, ch6-7 保留)
 *   combo 27-29: profile jerk (27=NORMAL/28=LONG/29=SHORT,
 *                ch1-2=FWD_BACK j_acc/j_dec, ch3-4=LATERAL j_acc/j_dec) */
#define PWA_COMBO_COUNT         (30)
#define PWA_PARAM_CHANNELS      (7)   /* ch1..ch7 调参, ch8 选择组合页 */

extern int g_pwa_combo;                 /* 当前组合页 0..29，由 ch8 设置 */

/* PWA 线程入口. 由 wifi_spi_demo 在 PWA_ENABLED=1 时创建 (替代 joystick 线程).
 *   独占 wifi_spi, 使用 seekfree_assistant V1 官方协议:
 *     - seekfree_assistant_oscilloscope_send 发送示波器波形 (V1 帧 0xAA)
 *     - seekfree_assistant_debug_param_analysis 解析上位机下发的参数 (V1 帧 0x55)
 *   线程节拍 2ms; 示波器默认 20ms 一帧, 参数轮询 20ms 一次. */
void pwa_thread_entry(void *parameter);

#endif /* PWA_ENABLED */

#endif /* parameter_wifi_adjustment_h_ */
