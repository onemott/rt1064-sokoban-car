/**
 * @file isr.c
 * @brief 工程级中断服务例程 (ISR)。
 *
 * 中断总览 (本工程实际使用):
 *   - CSI_IRQHandler   : CSI 摄像头接口中断, 转发给 CSI_DriverIRQHandler()。
 *                        摄像头为 MT9V03X (见 zf_device_mt9v03x.c 的 csi_init)。
 *   - PIT_IRQHandler   : PIT 周期定时器, 控制中枢, 3 个通道:
 *       * PIT_CH1 : IMU1 陀螺仪采样/积分 (imu963ra_pit_handler),  周期 IMU_GYRO_SAMPLE_US
 *       * PIT_CH0 : 2ms 速度环 + 角度环 + 里程计 (周期 CONTROL_LOOP_PERIOD_MS)
 *       * PIT_CH3 : IMU2 陀螺仪采样    (imu963ra_b_pit_handler),  周期 IMU_GYRO_SAMPLE_US
 *       (PIT_CH2 未使用)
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

void PIT_IRQHandler(void)
{
    rt_interrupt_enter();

    /* ---- PIT_CH1: IMU1 陀螺仪采样/积分 (周期见 zf_device_imu963ra.h 的 IMU_GYRO_SAMPLE_US) ---- */
    if (PIT_FLAG_GET(PIT_CH1))
    {
#if IMU1_ENABLED
        imu963ra_pit_handler(NULL);
#endif
        PIT_FLAG_CLEAR(PIT_CH1);
    }

    /* ---- PIT_CH0: 2ms 速度环 + 角度环 + 里程计 (周期 CONTROL_LOOP_PERIOD_MS) ---- */
    if (PIT_FLAG_GET(PIT_CH0))
    {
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
        PIT_FLAG_CLEAR(PIT_CH0);
    }

    /* ---- PIT_CH3: IMU2 陀螺仪采样 (周期见 zf_device_imu963ra_b.h 的 IMU_GYRO_SAMPLE_US) ---- */
    if (PIT_FLAG_GET(PIT_CH3))
    {
#if IMU2_ENABLED
        imu963ra_b_pit_handler(NULL);
#endif
        PIT_FLAG_CLEAR(PIT_CH3);
    }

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
