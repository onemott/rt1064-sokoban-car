#include "My_all_headfile.h"
#include "fsl_qtmr.h"

/* ============================================================================
 * 涵道风扇下压力控制实现. 见 duct_fan_control.h 设计说明.
 *   用 QTIMER 硬件 PWM (组0: C9/C10=QTIMER4, 组1: B18/B19=QTIMER3).
 *   电调协议: 50Hz, 脉宽 900-2100us. 直接写 CMPLD1/CMPLD2 寄存器调脉宽 (0.427us 精度).
 *   武装/解除: StartTimer/StopTimer + SCTRL FORCE 控制输出 (可靠开/关).
 *   依赖: motion_model.h, fsl_qtmr.h, zf_iomuxc.h, My_all_headfile.h 聚合包含.
 * ========================================================================== */

#if DUCT_FAN_ENABLED

/* QTIMER 计数器时钟: IPG 150MHz / 64 = 2.34375MHz
 *   period = 2.34375M / 50 = 46875 count (< 65535, 16-bit OK)
 *   精度 1 count = 0.427us (远超电调 1us 需求) */
#define DUCT_FAN_QTMR_SRC_CLK   (CLOCK_GetFreq(kCLOCK_IpgClk) / 64)
#define DUCT_FAN_QTMR_PERIOD    ((uint16_t)(DUCT_FAN_QTMR_SRC_CLK / DUCT_FAN_PWM_FREQ))
#define DUCT_FAN_PIN_CONF       (SPEED_100MHZ | KEEPER_EN | DSE_R0_6)

/* 档位脉宽表 [bucket][side], side: 0=LEFT, 1=RIGHT. 单位 us (900-2100). */
float g_duct_fan_pulse_us[3][2] = {
    { 1700.0f, 1700.0f },   /* NORMAL*/
    { 1700.0f, 1700.0f },   /* LONG */
    { 1700.0f, 1700.0f },   /* SHORT */
};

static int s_duct_fan_current_bucket = MOTION_BUCKET_NORMAL;
static volatile int s_duct_fan_armed = 0;

/* 脉宽 us → QTIMER 计数. 三层边界保护:
 *   1. <=0: 停转 (返回 0)
 *   2. <MIN(900us): clamp 到 MIN (电调协议下限)
 *   3. >LIMIT(1980us): clamp 到 LIMIT (90% 油门限幅) */
static inline uint16 duct_fan_pulse_to_count(float pulse_us)
{
    if (pulse_us <= 0.0f) return 0;  /* 停转 */
    if (pulse_us < (float)DUCT_FAN_PULSE_MIN_US)   pulse_us = (float)DUCT_FAN_PULSE_MIN_US;
    if (pulse_us > (float)DUCT_FAN_PULSE_LIMIT_US) pulse_us = (float)DUCT_FAN_PULSE_LIMIT_US;
    return (uint16)(pulse_us * (float)DUCT_FAN_QTMR_SRC_CLK / 1000000.0f + 0.5f);
}

/* 设 channel 脉宽 (直接写 CMPLD1/CMPLD2, 绕过 QTMR_SetupPwm 的 1% 限制). */
static void duct_fan_qtmr_set_pulse(qtmr_channel_selection_t ch, float pulse_us)
{
    uint16_t highCount = duct_fan_pulse_to_count(pulse_us);
    uint16_t lowCount  = (uint16_t)(DUCT_FAN_QTMR_PERIOD - highCount);
    DUCT_FAN_QTMR_BASE->CHANNEL[ch].CMPLD1 = (uint16_t)(lowCount - 1U);
    DUCT_FAN_QTMR_BASE->CHANNEL[ch].CMPLD2 = (highCount == 0U) ? 1U : (uint16_t)(highCount - 1U);
}

/* 武装: 设脉宽 + 启动计数器 (CM=kQTMR_PriSrcRiseEdge 开始计数, OUTMODE 接管 OFLAG 输出 PWM).
 *   调试宏控制单通道测试 (LEFT_ONLY / RIGHT_ONLY), 都 0 时两个都开. */
static void duct_fan_arm_channels(void)
{
    int b = s_duct_fan_current_bucket;
#if DUCT_FAN_DEBUG_LEFT_ONLY
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_LEFT_CH, g_duct_fan_pulse_us[b][0]);
    QTMR_StartTimer(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_LEFT_CH, kQTMR_PriSrcRiseEdge);
#elif DUCT_FAN_DEBUG_RIGHT_ONLY
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_RIGHT_CH, g_duct_fan_pulse_us[b][1]);
    QTMR_StartTimer(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_RIGHT_CH, kQTMR_PriSrcRiseEdge);
#else
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_LEFT_CH,  g_duct_fan_pulse_us[b][0]);
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_RIGHT_CH, g_duct_fan_pulse_us[b][1]);
    QTMR_StartTimer(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_LEFT_CH,  kQTMR_PriSrcRiseEdge);
    QTMR_StartTimer(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_RIGHT_CH, kQTMR_PriSrcRiseEdge);
#endif
}

/* 解除: 停止计数器 + SCTRL FORCE 强制 OFLAG=VAL=0 (低电平).
 *   停止 PWM 输出, 电调完全无信号 → 可靠停转. */
static void duct_fan_disarm_channels(void)
{
#if DUCT_FAN_DEBUG_LEFT_ONLY
    QTMR_StopTimer(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_LEFT_CH);
    DUCT_FAN_QTMR_BASE->CHANNEL[DUCT_FAN_QTMR_LEFT_CH].SCTRL |= TMR_SCTRL_FORCE_MASK;
#elif DUCT_FAN_DEBUG_RIGHT_ONLY
    QTMR_StopTimer(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_RIGHT_CH);
    DUCT_FAN_QTMR_BASE->CHANNEL[DUCT_FAN_QTMR_RIGHT_CH].SCTRL |= TMR_SCTRL_FORCE_MASK;
#else
    QTMR_StopTimer(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_LEFT_CH);
    QTMR_StopTimer(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_RIGHT_CH);
    DUCT_FAN_QTMR_BASE->CHANNEL[DUCT_FAN_QTMR_LEFT_CH].SCTRL  |= TMR_SCTRL_FORCE_MASK;
    DUCT_FAN_QTMR_BASE->CHANNEL[DUCT_FAN_QTMR_RIGHT_CH].SCTRL |= TMR_SCTRL_FORCE_MASK;
#endif
}

void duct_fan_init(void)
{
    /* 引脚由 DUCT_FAN_PIN_GROUP 宏决定 (组0: C10/C9, 组1: B18/B19) */
    iomuxc_pinconf(DUCT_FAN_LEFT_PIN,  ALT1, DUCT_FAN_PIN_CONF);
    iomuxc_pinconf(DUCT_FAN_RIGHT_PIN, ALT1, DUCT_FAN_PIN_CONF);

    /* QTMR_Init: primarySource = IPG/64 = 2.34375MHz */
    qtmr_config_t config;
    QTMR_GetDefaultConfig(&config);
    config.primarySource = DUCT_FAN_QTMR_DIVIDER;
    QTMR_Init(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_LEFT_CH,  &config);
    QTMR_Init(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_RIGHT_CH, &config);

    /* QTMR_SetupPwm 1% 配置 PWM 寄存器模式 (OUTMODE/CSCTRL/CTRL + SCTRL FORCE 低).
     *   不 StartTimer (CM=0 不计数), OFLAG 保持 FORCE 低, 电调无信号停转. */
    QTMR_SetupPwm(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_LEFT_CH,
                  DUCT_FAN_PWM_FREQ, 1, false, DUCT_FAN_QTMR_SRC_CLK);
    QTMR_SetupPwm(DUCT_FAN_QTMR_BASE, DUCT_FAN_QTMR_RIGHT_CH,
                  DUCT_FAN_PWM_FREQ, 1, false, DUCT_FAN_QTMR_SRC_CLK);

    s_duct_fan_current_bucket = MOTION_BUCKET_NORMAL;
    s_duct_fan_armed = 0;  /* 上电默认不武装, timer 不启动, 电调停转 */
}

int duct_fan_set_armed(int armed)
{
    const int target_armed = armed ? 1 : 0;
    rt_base_t level;

    // 参数 live 区、速度 PID 参数和 QTIMER 命令必须作为一个状态转换发布，
    // 避免 5ms PIT 在复制中途观察到 NORMAL/DUCT 混合参数。
    // 同状态也重发硬件命令，确保 duct_fan_off() 始终保留强制 StopTimer+FORCE 语义。
    level = rt_hw_interrupt_disable();
    motion_parameter_bank_switch_locked(target_armed);
    speed_parameter_bank_switch_locked(target_armed);
    if (target_armed) {
        duct_fan_arm_channels();      /* 武装: StartTimer + 设脉宽 */
    } else {
        duct_fan_disarm_channels();   /* 解除: StopTimer + FORCE 低 */
    }
    s_duct_fan_armed = target_armed;
    rt_hw_interrupt_enable(level);
    return target_armed;
}

int duct_fan_toggle(void)
{
    return duct_fan_set_armed(!s_duct_fan_armed);
}

int duct_fan_is_armed(void)
{
    return s_duct_fan_armed;
}

void duct_fan_set_bucket(int bucket)
{
    if (bucket < 0 || bucket > MOTION_BUCKET_SHORT) bucket = MOTION_BUCKET_NORMAL;
    s_duct_fan_current_bucket = bucket;
    if (!s_duct_fan_armed) return;  /* 未武装只更新档位缓存, 不输出 */
#if DUCT_FAN_DEBUG_LEFT_ONLY
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_LEFT_CH, g_duct_fan_pulse_us[bucket][0]);
#elif DUCT_FAN_DEBUG_RIGHT_ONLY
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_RIGHT_CH, g_duct_fan_pulse_us[bucket][1]);
#else
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_LEFT_CH,  g_duct_fan_pulse_us[bucket][0]);
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_RIGHT_CH, g_duct_fan_pulse_us[bucket][1]);
#endif
}

void duct_fan_update(void)
{
    /* 5ms ISR 轮询: 未武装直接 return; 武装后 bucket 变化才 set_bucket. */
    if (!s_duct_fan_armed) return;
    int bucket = g_motion_profile_bucket;
    if (bucket < 0 || bucket > MOTION_BUCKET_SHORT) bucket = MOTION_BUCKET_NORMAL;
    if (bucket != s_duct_fan_current_bucket)
    {
        duct_fan_set_bucket(bucket);
    }
}

void duct_fan_refresh(void)
{
    /* 按当前档位重刷脉宽. PWA 改表后调用. 未武装不输出. */
    if (!s_duct_fan_armed) return;
    int b = s_duct_fan_current_bucket;
#if DUCT_FAN_DEBUG_LEFT_ONLY
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_LEFT_CH, g_duct_fan_pulse_us[b][0]);
#elif DUCT_FAN_DEBUG_RIGHT_ONLY
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_RIGHT_CH, g_duct_fan_pulse_us[b][1]);
#else
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_LEFT_CH,  g_duct_fan_pulse_us[b][0]);
    duct_fan_qtmr_set_pulse(DUCT_FAN_QTMR_RIGHT_CH, g_duct_fan_pulse_us[b][1]);
#endif
}

int duct_fan_get_current_bucket(void)
{
    return s_duct_fan_current_bucket;
}

void duct_fan_off(void)
{
    /* 强制解除武装 + 切回 NORMAL 参数银行 (急停/任务结束用). */
    (void)duct_fan_set_armed(0);
}

#endif /* DUCT_FAN_ENABLED */
