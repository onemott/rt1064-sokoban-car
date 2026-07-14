#ifndef _DUCT_FAN_CONTROL_H_
#define _DUCT_FAN_CONTROL_H_
#include "common.h"

/* ============================================================================
 * 涵道风扇下压力控制 (Duct Fan Downforce Control)
 *   两个涵道风扇 (电调 PWM 控制) 安装在小车底部, 产生下压力增大抓地力.
 *
 *   电调 PWM 协议 (标准舵机/ESC 信号):
 *     频率 50Hz (周期 20ms), 脉宽 900-2100us (中位 1500us, ±500us 行程).
 *     900us=最小油门, 2100us=最大油门, 1500us=中位.
 *
 *   引脚 (宏 DUCT_FAN_PIN_GROUP 切换, 默认 0=C9/C10):
 *     组 0 (默认): C10=左涵道 (QTIMER4 ch1), C9=右涵道 (QTIMER4 ch0)
 *                  实测 C10 控制左涵道, 所以 C10=LEFT.
 *     组 1 (备用): B18=左涵道 (QTIMER3 ch2), B19=右涵道 (QTIMER3 ch3)
 *                  B18/B19 无 FLEXPWM 复用, 但有 QTIMER3 复用 (ALT1).
 *     两组都用 QTIMER 硬件 PWM, 独立于 FLEXPWM2 不跟电机冲突.
 *     speed_control 只管理四主动轮，不初始化或清零 QTIMER3/4 的上述 channel，
 *     避免编码器计数操作干扰涵道 PWM。
 *
 *   QTIMER PWM 配置:
 *     IPG 150MHz / 64 分频 = 2.34375MHz, 50Hz period = 46875 count, 精度 0.427us.
 *     QTMR_SetupPwm 只支持 1% 整数占空比 (200us 步进, 太粗), 所以初始化用
 *     1% (200us<900us 电调视为无效停转, 安全) 配置寄存器模式, 调脉宽时直接
 *     写 CMPLD1/CMPLD2 寄存器 (绕过 1% 限制, 精度 0.427us).
 *
 *   武装机制 (上电安全):
 *     上电默认未武装 (s_duct_fan_armed=0, timer 不启动, 电调停转).
 *     KEY2 调 duct_fan_toggle() 切换: 按一次武装(输出档位脉宽), 再按一次解除(停转).
 *     发车流程: 上电 → KEY2 武装风扇 → KEY5 发车 (起步瞬间涵道已在作用).
 *     同一状态转换还会原子切换 NORMAL/DUCT 完整动力学参数银行；切换前保存当前
 *     live RAM 参数，因此同次上电内两组 PWA/菜单/WiFi 调参结果互不覆盖。
 *
 *   档位联动:
 *     3 档 (NORMAL/LONG/SHORT) × 左右 2 路 = 6 个脉宽值, 存 g_duct_fan_pulse_us.
 *     duct_fan_update() 在 5ms ISR 轮询 g_motion_profile_bucket, 变化则 set_bucket
 *     (仅武装时联动). 思路: LONG 高速大脉宽; SHORT 精修小脉宽.
 *
 *   关闭接口:
 *     duct_fan_off() 会同时停转并切回 NORMAL 参数银行。当前正式任务链没有自动调用者，
 *     实际生命周期仍由 KEY2 或重启决定；后续若接任务结束自动关闭必须复用本接口。
 *
 *   PWA 调参:
 *     combo 20: ch1-6 = 6 路脉宽 (us, 900-2100, NfL/NfR/LfL/LfR/SfL/SfR).
 *     写入调 duct_fan_refresh() (仅武装时输出 PWM, 调参前需先按 KEY2 武装).
 * ========================================================================== */

#ifndef DUCT_FAN_ENABLED
#define DUCT_FAN_ENABLED  (1)
#endif

#if DUCT_FAN_ENABLED

#include "fsl_qtmr.h"

/* ---- 引脚组切换 (默认 0=C9/C10, 1=B18/B19 备用) ---- */
#ifndef DUCT_FAN_PIN_GROUP
#define DUCT_FAN_PIN_GROUP  (0)
#endif

#if (DUCT_FAN_PIN_GROUP == 0)
  /* 组 0: C9/C10 (QTIMER4). C10=左(ch1) 实测控制左涵道, C9=右(ch0) */
  #define DUCT_FAN_QTMR_BASE       TMR4
  #define DUCT_FAN_QTMR_LEFT_CH    kQTMR_Channel_1   /* C10 = 左涵道 */
  #define DUCT_FAN_QTMR_RIGHT_CH   kQTMR_Channel_0   /* C9  = 右涵道 */
  #define DUCT_FAN_LEFT_PIN        C10
  #define DUCT_FAN_RIGHT_PIN       C9
#elif (DUCT_FAN_PIN_GROUP == 1)
  /* 组 1: B18/B19 (QTIMER3, 备用). B18=左(ch2), B19=右(ch3) */
  #define DUCT_FAN_QTMR_BASE       TMR3
  #define DUCT_FAN_QTMR_LEFT_CH    kQTMR_Channel_2   /* B18 = 左涵道 */
  #define DUCT_FAN_QTMR_RIGHT_CH   kQTMR_Channel_3   /* B19 = 右涵道 */
  #define DUCT_FAN_LEFT_PIN        B18
  #define DUCT_FAN_RIGHT_PIN       B19
#else
  #error "DUCT_FAN_PIN_GROUP 无效, 仅支持 0 (C9/C10) 或 1 (B18/B19)"
#endif

/* ---- PWM 参数 (电调协议 50Hz / 900-2100us) ---- */
#define DUCT_FAN_PWM_FREQ        (50u)       /* 50Hz, 周期 20ms */
#define DUCT_FAN_PULSE_MIN_US    (900u)      /* 电调协议下限 (0% 油门/最小) */
#define DUCT_FAN_PULSE_MAX_US    (2100u)     /* 电调协议上限 (100% 油门/最大) */
#define DUCT_FAN_PULSE_MID_US    (1500u)     /* 中位脉宽 (50% 油门) */

/* ---- 最大油门限幅 (暂定 90%, 保护风扇/电调防止满载) ----
 *   边界限制: 电调协议 900-2100us (PULSE_MIN/MAX_US)
 *   最大限幅: 实际输出上限 = MIN + (MAX-MIN)×LIMIT/100 = 900+1200×0.9 = 1980us
 *     PWA 调参 + 档位表 + duct_fan_pulse_to_count 都受此限幅.
 *     改 DUCT_FAN_THROTTLE_LIMIT_PCT 调整 (范围 0-100, 100=不限幅). */
#define DUCT_FAN_THROTTLE_LIMIT_PCT   (90)
#define DUCT_FAN_PULSE_LIMIT_US       (DUCT_FAN_PULSE_MIN_US + \
    ((DUCT_FAN_PULSE_MAX_US - DUCT_FAN_PULSE_MIN_US) * DUCT_FAN_THROTTLE_LIMIT_PCT / 100))

/* QTIMER 时钟: IPG 150MHz / 64 = 2.34375MHz; period 46875 count; 精度 0.427us */
#define DUCT_FAN_QTMR_DIVIDER    kQTMR_ClockDivide_64

/* ---- 调试: 单通道测试 (排除法, 通用于两组引脚) ----
 *   DUCT_FAN_DEBUG_LEFT_ONLY=1  : 只开左涵道, 右停转
 *   DUCT_FAN_DEBUG_RIGHT_ONLY=1 : 只开右涵道, 左停转
 *   两者都 0 = 两个涵道都开 (正常). 不能同时为 1. 测完都改回 0. */
#ifndef DUCT_FAN_DEBUG_LEFT_ONLY
#define DUCT_FAN_DEBUG_LEFT_ONLY  (0)
#endif
#ifndef DUCT_FAN_DEBUG_RIGHT_ONLY
#define DUCT_FAN_DEBUG_RIGHT_ONLY (0)
#endif
#if DUCT_FAN_DEBUG_LEFT_ONLY && DUCT_FAN_DEBUG_RIGHT_ONLY
#error "DUCT_FAN_DEBUG_LEFT_ONLY 和 DUCT_FAN_DEBUG_RIGHT_ONLY 不能同时为 1"
#endif

/* ---- 档位脉宽表 [bucket][side], side: 0=LEFT, 1=RIGHT ----
 *   bucket: 0=NORMAL, 1=LONG, 2=SHORT (跟 MOTION_BUCKET_* 对齐, motion_model.h)
 *   单位: us (900-2100), PWA 在线调参后断电丢失需手动写回源码固化. */
extern float g_duct_fan_pulse_us[3][2];

/* ---- API ----
 *   duct_fan_init: QTIMER 初始化 + PWM 模式配置, armed=0 (电调停转).
 *                  main.c motor_control_init 后、pit_init 前调用.
 *   duct_fan_set_armed: 原子切换涵道硬件与 NORMAL/DUCT 完整动力学参数银行.
 *   duct_fan_toggle: 切换武装状态. 返回 1=已武装(转), 0=已解除(停).
 *   duct_fan_is_armed: 查询武装状态 (1=转, 0=停).
 *   duct_fan_set_bucket: 按档位查表设左右脉宽 (armed 时才输出).
 *   duct_fan_update: 5ms ISR 轮询 g_motion_profile_bucket, 变化则 set_bucket.
 *   duct_fan_refresh: 按当前档位重刷脉宽 (PWA 改表后调用).
 *   duct_fan_get_current_bucket: 返回当前生效档位 (PWA 显示用).
 *   duct_fan_off: 强制解除武装 + 停转 (急停用). */
#ifdef __cplusplus
extern "C" {
#endif

void duct_fan_init(void);
int  duct_fan_set_armed(int armed);
int  duct_fan_toggle(void);
int  duct_fan_is_armed(void);
void duct_fan_set_bucket(int bucket);
void duct_fan_update(void);
void duct_fan_refresh(void);
int  duct_fan_get_current_bucket(void);
void duct_fan_off(void);

#ifdef __cplusplus
}
#endif

#else

/* 编译期关闭涵道时保留 KEY2 查询接口的零功能语义；不产生硬件引用或运行状态。 */
static inline int duct_fan_set_armed(int armed) { (void)armed; return 0; }
static inline int duct_fan_toggle(void) { return 0; }
static inline int duct_fan_is_armed(void) { return 0; }
static inline void duct_fan_off(void) { }

#endif /* DUCT_FAN_ENABLED */
#endif /* _DUCT_FAN_CONTROL_H_ */
