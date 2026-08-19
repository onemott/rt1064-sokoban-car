/**
 * @file isr.c
 * @brief 工程级中断服务例程 (ISR)。
 *
 * 中断总览 (本工程实际使用):
 *   - CSI_IRQHandler   : CSI 摄像头接口中断, 转发给 CSI_DriverIRQHandler()。
 *                        摄像头为 MT9V03X (见 zf_device_mt9v03x.c 的 csi_init)。
 *   - PIT_IRQHandler   : PIT 周期定时器, 控制中枢, 3 个通道 (均共用本向量, 同优先级):
 *       * PIT_CH1 : IMU1 陀螺仪采样/积分 (imu963ra_pit_handler),  周期 IMU_GYRO_SAMPLE_US
 *       * PIT_CH3 : IMU2 陀螺仪采样/积分 (imu963ra_b_pit_handler), 周期 IMU_GYRO_SAMPLE_US
 *       * PIT_CH0 : 2ms 速度环 + 角度环 + 里程计 (周期 CONTROL_LOOP_PERIOD_MS)
 *       (PIT_CH2 未使用)
 *       [isr-realtime 2026-08-16] 服务顺序: IMU 采样 (CH1/CH3) 先于 2ms 控制块 (CH0),
 *       CH1/CH3 先后由 IMU_GYRO_FUSION_SAME_TICK_ACTIVE 决定 (开: 先 CH3 再 CH1 同拍融合;
 *       关: 先 CH1 再 CH3); 保证陀螺数据到达即采样/积分、角度环用最新航向;
 *       每通道 W1C 先清标志再跑 handler, 到期落在 handler 执行期内的周期保留 TIF
 *       由下一次 IRQ 立即补服务, 不再被句尾清除静默吞掉 (丢样=丢角度积分,
 *       丢 CH0 拍=电机保持旧 PWM 多 2ms)。
 *       实时性观测: ISR_TIMING_DIAG_ENABLED=1 时 FinSH 命令 isr_timing_status。
 *   - GPIO2_Combined_16_31_IRQHandler : 占位空处理 (当前未使用)。
 *   - GPIO2_Combined_0_15_IRQHandler  : 残留占位 (C7 实为 GPO 输出口, 全工程无 GPIO2 中断配置)。
 *
 * PIT 通道初始化位置:
 *   - PIT_CH0 : speed_control.c  :: pid_timer_thread_example() -> pit_interrupt_ms(PIT_CH0, CONTROL_LOOP_PERIOD_MS)
 *   - PIT_CH1 : zf_device_imu963ra.c :: imu963ra_thread()       -> pit_interrupt_us(PIT_CH1, IMU_GYRO_SAMPLE_US)
 *   - PIT_CH3 : zf_device_imu963ra_b.c :: imu963ra_b_thread()   -> pit_interrupt_us(PIT_CH3, IMU_GYRO_SAMPLE_US)
 *
 * 位置环说明: move_to_position_internal() 是求解线程里的 10ms 阻塞式循环 (MOVE_OUTER_LOOP_DT_MS),
 *   不在本文件; 它读 PIT_CH0 每 2ms 更新的里程计, 写 joystick_vel 目标供速度/角度环消费。
 */
#include "My_all_headfile.h"

/* 历史遗留全局变量, 当前未被任何业务代码引用 (保留以防外部符号缺失)。 */
uint16 pit_ms_count         = 0;
uint8  pit_ms_flag          = 0;

void CSI_IRQHandler(void)
{
    rt_interrupt_enter();

    CSI_DriverIRQHandler();
    __DSB();
    rt_interrupt_leave();
}

/* ============================================================================
 * [isr-realtime 2026-08-16] PIT 中断实时性诊断 (ISR_TIMING_DIAG_ENABLED 真源在
 * project_compile_switches.h; 关闭时本段与下方钩子全部编译剔除, 零开销)。
 * 只观测不干预: DWT CYCCNT 懒使能; 每通道统计服务次数 / handler 耗时 max+IIR avg /
 * 两次服务间隔 max / 丢拍次数 (间隔 > 1.5x 理论周期, 说明有到期被合并或整段延迟)。
 * 全整数运算; 计数器只在本 ISR (单一向量, 不重入) 写、FinSH 命令 (线程态) 读。
 * ========================================================================== */
#if ISR_TIMING_DIAG_ENABLED

typedef struct {
    volatile uint32_t service_count;   /* 本通道 handler 实际执行次数 */
    volatile uint32_t exec_max_cycles; /* handler 单次耗时最大值 (cycle) */
    volatile uint32_t exec_avg_cycles; /* handler 耗时 IIR(1/16) 平滑, 真值=avg>>4 */
    volatile uint32_t gap_max_cycles;  /* 两次服务间隔最大值 (cycle) */
    volatile uint32_t overrun_count;   /* 间隔 > 1.5x 周期 → 判一次丢拍/严重延迟 */
    uint32_t last_arrival_cycles;      /* 上次开始服务时的 CYCCNT */
    uint32_t period_cycles;            /* 理论周期 (cycle), 仅用于丢拍判定 */
    uint8_t  seen;                     /* 跳过首个间隔 (无基准) */
} isr_timing_ch_t;

static isr_timing_ch_t s_isr_timing_imu1;   /* PIT_CH1 */
static isr_timing_ch_t s_isr_timing_imu2;   /* PIT_CH3 */
static isr_timing_ch_t s_isr_timing_ctrl;   /* PIT_CH0 */
static volatile uint32_t s_isr_total_max_cycles;
static volatile uint32_t s_isr_total_avg_cycles;
static uint32_t s_isr_total_start_cycles;

/* 每微秒 cycle 数与通道理论周期在运行时由 SystemCoreClock 派生 (注释不写死数值)。 */
#define ISR_TIMING_PERIOD_IMU1_CYC  ((uint32_t)(SystemCoreClock / 1000000u) * (uint32_t)IMU_GYRO_SAMPLE_US)
#define ISR_TIMING_PERIOD_IMU2_CYC  ((uint32_t)(SystemCoreClock / 1000000u) * (uint32_t)IMU_GYRO_SAMPLE_US)
#define ISR_TIMING_PERIOD_CTRL_CYC  ((uint32_t)(SystemCoreClock / 1000u) * (uint32_t)CONTROL_LOOP_PERIOD_MS)

static void isr_timing_dwt_ensure(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

static void isr_timing_mark_begin(isr_timing_ch_t *ch, uint32_t period_cycles)
{
    uint32_t now = DWT->CYCCNT;
    if (ch->period_cycles == 0u) {
        ch->period_cycles = period_cycles;
    }
    if (ch->seen != 0u) {
        uint32_t gap = now - ch->last_arrival_cycles;
        if (gap > ch->gap_max_cycles) {
            ch->gap_max_cycles = gap;
        }
        if (ch->period_cycles != 0u &&
            gap > ch->period_cycles + (ch->period_cycles >> 1)) {
            ch->overrun_count++;
        }
    } else {
        ch->seen = 1u;
    }
    ch->last_arrival_cycles = now;
}

static void isr_timing_mark_end(isr_timing_ch_t *ch)
{
    uint32_t exec = DWT->CYCCNT - ch->last_arrival_cycles;
    ch->service_count++;
    if (exec > ch->exec_max_cycles) {
        ch->exec_max_cycles = exec;
    }
    ch->exec_avg_cycles += exec - (ch->exec_avg_cycles >> 4);
}

static void isr_timing_total_begin(void)
{
    isr_timing_dwt_ensure();
    s_isr_total_start_cycles = DWT->CYCCNT;
}

static void isr_timing_total_end(void)
{
    uint32_t total = DWT->CYCCNT - s_isr_total_start_cycles;
    if (total > s_isr_total_max_cycles) {
        s_isr_total_max_cycles = total;
    }
    s_isr_total_avg_cycles += total - (s_isr_total_avg_cycles >> 4);
}

/* FinSH 命令回显属于 rt_kprintf 设计例外 (见 project_compile_switches.h 日志总开关注释)。 */
static void isr_timing_status(void)
{
    const uint32_t cyc_per_us = SystemCoreClock / 1000000u;
    const struct { const char *name; const isr_timing_ch_t *ch; } rows[3] = {
        {"CH1 IMU1", &s_isr_timing_imu1},
        {"CH3 IMU2", &s_isr_timing_imu2},
        {"CH0 CTRL", &s_isr_timing_ctrl},
    };
    if (cyc_per_us == 0u) {
        rt_kprintf("[ISR-TIMING] SystemCoreClock not ready\n");
        return;
    }
    for (int i = 0; i < 3; ++i) {
        const isr_timing_ch_t *ch = rows[i].ch;
        if (ch->seen == 0u) {
            rt_kprintf("[ISR-TIMING] %s: idle (channel not running)\n", rows[i].name);
            continue;
        }
        rt_kprintf("[ISR-TIMING] %s: n=%lu exec max/avg=%lu.%lu/%lu.%luus gap max=%lu.%luus overrun=%lu (period=%luus)\n",
                   rows[i].name,
                   (unsigned long)ch->service_count,
                   (unsigned long)((uint64_t)ch->exec_max_cycles * 10u / cyc_per_us / 10u),
                   (unsigned long)((uint64_t)ch->exec_max_cycles * 10u / cyc_per_us % 10u),
                   (unsigned long)((uint64_t)(ch->exec_avg_cycles >> 4) * 10u / cyc_per_us / 10u),
                   (unsigned long)((uint64_t)(ch->exec_avg_cycles >> 4) * 10u / cyc_per_us % 10u),
                   (unsigned long)((uint64_t)ch->gap_max_cycles * 10u / cyc_per_us / 10u),
                   (unsigned long)((uint64_t)ch->gap_max_cycles * 10u / cyc_per_us % 10u),
                   (unsigned long)ch->overrun_count,
                   (unsigned long)(ch->period_cycles / cyc_per_us));
    }
    rt_kprintf("[ISR-TIMING] TOTAL: exec max/avg=%lu.%lu/%lu.%luus (budget: PIT IRQ must stay well below 1ms)\n",
               (unsigned long)((uint64_t)s_isr_total_max_cycles * 10u / cyc_per_us / 10u),
               (unsigned long)((uint64_t)s_isr_total_max_cycles * 10u / cyc_per_us % 10u),
               (unsigned long)((uint64_t)(s_isr_total_avg_cycles >> 4) * 10u / cyc_per_us / 10u),
               (unsigned long)((uint64_t)(s_isr_total_avg_cycles >> 4) * 10u / cyc_per_us % 10u));
}
MSH_CMD_EXPORT(isr_timing_status, PIT ISR timing and overrun diagnostics);

#define ISR_TIMING_BEGIN(ch_ptr, period_cycles)  isr_timing_mark_begin((ch_ptr), (period_cycles))
#define ISR_TIMING_END(ch_ptr)                   isr_timing_mark_end((ch_ptr))
#define ISR_TIMING_TOTAL_BEGIN()                 isr_timing_total_begin()
#define ISR_TIMING_TOTAL_END()                   isr_timing_total_end()

#else  /* !ISR_TIMING_DIAG_ENABLED */

#define ISR_TIMING_BEGIN(ch_ptr, period_cycles)  ((void)0)
#define ISR_TIMING_END(ch_ptr)                   ((void)0)
#define ISR_TIMING_TOTAL_BEGIN()                 ((void)0)
#define ISR_TIMING_TOTAL_END()                   ((void)0)

#endif /* ISR_TIMING_DIAG_ENABLED */

void PIT_IRQHandler(void)
{
    rt_interrupt_enter();

    ISR_TIMING_TOTAL_BEGIN();

    /* ---- IMU PIT: 采样/积分 (周期见 IMU_GYRO_SAMPLE_US) ----
     * [isr-realtime 2026-08-16] W1C 先清再跑 handler: handler 执行期内到期的周期保留 TIF,
     * 下一次 IRQ 立即补服务, 不被句尾清除静默吞掉 (丢样 = 丢角度积分)。
     * IMU_GYRO_FUSION_SAME_TICK_ACTIVE=1：先 CH3 再 CH1，本拍融合用本拍 IMU2。
     * =0：只编译历史 CH1→CH3，关宏后无双份通道代码、无运行期选序。 */ 
#if IMU_GYRO_FUSION_SAME_TICK_ACTIVE
    if (PIT_FLAG_GET(PIT_CH3))
    {
        PIT_FLAG_CLEAR(PIT_CH3);
#if IMU2_ENABLED
        ISR_TIMING_BEGIN(&s_isr_timing_imu2, ISR_TIMING_PERIOD_IMU2_CYC);
        imu963ra_b_pit_handler(NULL);
        ISR_TIMING_END(&s_isr_timing_imu2);
#endif
    }
    if (PIT_FLAG_GET(PIT_CH1))
    {
        PIT_FLAG_CLEAR(PIT_CH1);
#if IMU1_ENABLED
        ISR_TIMING_BEGIN(&s_isr_timing_imu1, ISR_TIMING_PERIOD_IMU1_CYC);
        imu963ra_pit_handler(NULL);
        ISR_TIMING_END(&s_isr_timing_imu1);
#endif
    }
#else
    if (PIT_FLAG_GET(PIT_CH1))
    {
        PIT_FLAG_CLEAR(PIT_CH1);
#if IMU1_ENABLED
        ISR_TIMING_BEGIN(&s_isr_timing_imu1, ISR_TIMING_PERIOD_IMU1_CYC);
        imu963ra_pit_handler(NULL);
        ISR_TIMING_END(&s_isr_timing_imu1);
#endif
    }
    if (PIT_FLAG_GET(PIT_CH3))
    {
        PIT_FLAG_CLEAR(PIT_CH3);
#if IMU2_ENABLED
        ISR_TIMING_BEGIN(&s_isr_timing_imu2, ISR_TIMING_PERIOD_IMU2_CYC);
        imu963ra_b_pit_handler(NULL);
        ISR_TIMING_END(&s_isr_timing_imu2);
#endif
    }
#endif

    /* ---- PIT_CH0: 2ms 速度环 + 角度环 + 里程计 (周期 CONTROL_LOOP_PERIOD_MS) ----
     * [isr-realtime 2026-08-16] 排在 IMU 采样之后: 到达即积分的航向先落地,
     * 本拍角度环/里程计消费最新 current_angle; 控制块执行期到期的拍由下一次 IRQ 补跑,
     * 不再静默跳拍 (跳拍 = 四轮保持旧 PWM 多 2ms)。 */
    if (PIT_FLAG_GET(PIT_CH0))
    {
        PIT_FLAG_CLEAR(PIT_CH0);
        ISR_TIMING_BEGIN(&s_isr_timing_ctrl, ISR_TIMING_PERIOD_CTRL_CYC);
        /* 角度环: 先更新本拍姿态修正输出, 使本拍轮速目标使用本拍姿态修正 */
        if (SysAnglePID_flag)
        {
            SysAnglePID_Control(AngleSetpoint, current_angle, ANGLE_PID_LOOP_DT);
        }
        else
        {
            SysAnglePID_out = 0;
        }
        /* 速度环: 四轮速度 PID (增量式 + FF/CC + ramp), 消费 joystick_vel 目标 */
        PID_thread_entry_1(NULL);
        /* 里程计: 消费本拍 2ms 编码器帧更新位姿 (位置环 10ms 主循环读它)。
         *   RAD_S 域下 encoder_*_speed 已是轮 rad/s (PID_thread_entry_1 内已 pulse_to_regular),
         *   直接 ×WHEEL_RADIUS 得线性 m/s；PULSE 域下仍是原始脉冲, 需先 pulse_to_regular。 */
        {
#if SPEED_LOOP_DOMAIN == SPEED_LOOP_DOMAIN_RAD_S
            float spd_fl = -encoder_Left_F_speed  * WHEEL_RADIUS;
            float spd_fr =  encoder_Right_F_speed * WHEEL_RADIUS;
            float spd_rl = -encoder_Left_B_speed  * WHEEL_RADIUS;
            float spd_rr =  encoder_Right_B_speed * WHEEL_RADIUS;
#else
            float spd_fl = pulse_to_regular(-encoder_Left_F_speed) * WHEEL_RADIUS;
            float spd_fr = pulse_to_regular( encoder_Right_F_speed) * WHEEL_RADIUS;
            float spd_rl = pulse_to_regular(-encoder_Left_B_speed) * WHEEL_RADIUS;
            float spd_rr = pulse_to_regular( encoder_Right_B_speed) * WHEEL_RADIUS;
#endif

            update_position(spd_fl, spd_fr, spd_rl, spd_rr, CONTROL_LOOP_DT);
        }
#if PWA_ENABLED
        pwa_osc_sample();          /* 2ms PWA 示波器采样, 与速度环对齐 */
#endif
#if DUCT_FAN_ENABLED
        duct_fan_update();         /* 2ms 涵道风扇档位轮询 */
#endif
        ISR_TIMING_END(&s_isr_timing_ctrl);
    }

    ISR_TIMING_TOTAL_END();

    __DSB();
    rt_interrupt_leave();
}

void GPIO2_Combined_16_31_IRQHandler(void)
{
    rt_interrupt_enter();
    /* 占位: 当前未使用, 保留以防中断向量悬空。 */
    rt_interrupt_leave();
}

void GPIO2_Combined_0_15_IRQHandler(void)
{
    rt_interrupt_enter();
    /* 残留: C7 实为 GPO 输出口 (motor_control.c), 无 GPIO2 中断业务, 保留占位。 */
    if (GET_GPIO_FLAG(C7))
    {
        CLEAR_GPIO_FLAG(C7);
    }
    rt_interrupt_leave();
}
