#ifndef _MY_ALL_HEADFILE_H
#define _MY_ALL_HEADFILE_H

#include "project_compile_switches.h"

// IMU_GYRO_SOURCE / IMU1_ENABLED / IMU2_ENABLED 的唯一真源在 project_compile_switches.h.
// My_all_headfile.h 必须先 include 它, 再 include motion_model.h / imu963ra*.h 等引用这些宏的头文件.

#include "common.h"
#include "zf_gpio.h"

#include "function.h"
#include "math.h"
#include "motion_model.h"
#include "rtthread.h"
#include "speed_control.h"
#include "wheel_speed_mt.h"
#include "zf_device_ips200.h"
#include "display_demo.h"
#include "button.h"
#include "seekfree_assistant.h"
#include "zf_device_imu963ra.h"
#include "serial_uart.h"
#include "headfile.h"
#include "motor_control.h"
#include "buzzer.h"
#include "serial_uart.h"
#include "zf_uart.h"
#include "motor_control.h"
#include "PID.h"
#include "WIFI_SPI.h"
#include "seekfree_assistant_interface.h"
#include "zf_device_wifi_spi.h"
#include <zf_pit.h>
#include <zf_qtimer.h>
#include <rthw.h>
#include <zf_pit.h>

#include "motion_model.h"
#include "function.h"
// #include "math.h"
#include "speed_control.h"
#include "zf_device_imu963ra.h"
//==============================================================四位拨码开关
#define SWITCH1             (B31)
#define SWITCH2             (B30)
#define SWITCH3             (C27) 
#define SWITCH4             (C26) 
#include <rthw.h>
#include <rtthread.h>
#include "fsl_common.h"
#include "fsl_debug_console.h"
#include "pin_mux.h"
#include "zf_uart.h"
#include "board.h"


#include "zf_spi.h"
#include <zf_pit.h>

#include "zf_driver_soft_iic.h"

#include "common.h"
#include "zf_gpio.h"

#include <stdio.h>
#define RTK if(gpio_get(SWITCH1)&&gpio_get(SWITCH2))
#define RTKN if(!(gpio_get(SWITCH1)&&gpio_get(SWITCH2)))
/*============================================================
 * 日志配置矩阵 (完整说明见 maps.h SDBG_VERBOSE / SDBG_PERF_ALWAYS)
 *
 *  RTT_LOG_ENABLED = 0  → 比赛静音: LOG_I→((void)0), 业务+sdbg算法日志全关
 *  RTT_LOG_ENABLED = 1  → 正常输出: 搭配 maps.h 的 SDBG_VERBOSE 选择精简/全量
 * ============================================================ */
// 日志总开关: 1=调试全开(默认), 0=比赛静默(LOG_I 编译期消失, 零开销)
// 用 LOG_I(...) 替代 rt_kprintf(...) 后由本开关统一门控
#ifndef RTT_LOG_ENABLED
#define RTT_LOG_ENABLED 0
#endif
#if RTT_LOG_ENABLED
#define LOG_I(...) rt_kprintf(__VA_ARGS__)
#else
#define LOG_I(...) ((void)0)
#endif
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

#include "display_demo.h"

#include "button.h"
#include "buzzer.h"
#include "rtthread.h"
#include "speed_control.h"

#include "parameter_wifi_adjustment.h"

#include "duct_fan_control.h"          // 涵道风扇下压力控制 (C9/C10 PWM, 档位联动 + PWA combo 20)

#include "menu.h"
#include "fsl_cache.h"
#include "zf_rom_api.h"
#include "zf_flash.h"
#include "zf_common_interrupt.h"
#include "stdint.h"
#include "rtthread.h"
#include "zf_device_config.h"
#include "zf_device_ips200.h"
#include "zf_driver_soft_iic.h"
#include "zf_gpio.h"
#include "isr.h"
#include "headfile.h"
#include "speed_control.h"
#include "motion_model.h"
#include "direction.h"
#include "motion_model.h"

#include "zf_driver_soft_spi.h"
#include "zf_device_ips200pro.h"
#include "paw3395.h"
#include "zf_device_imu963ra_b.h"  // IMU2 (第二套 IMU963RA, 2026-06-21 增), 是否参与由 IMU_GYRO_SOURCE 派生

#include "matrix_math.h"

#include "i_loop_ctrl.h"


extern bool wifi_enabled;
extern bool display_enabled;

#endif
