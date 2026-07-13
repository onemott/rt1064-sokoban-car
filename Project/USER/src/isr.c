#include "My_all_headfile.h"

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
	
    if(PIT_FLAG_GET(PIT_CH1))  // IMU1 陀螺仪采样/积分，周期见 IMU_GYRO_SAMPLE_US
    {
#if IMU1_ENABLED
		imu963ra_pit_handler(NULL);
#endif
        PIT_FLAG_CLEAR(PIT_CH1);
    }
    if(PIT_FLAG_GET(PIT_CH0))     //5ms
    {
        if(SysAnglePID_flag)
        {
            SysAnglePID_Control(AngleSetpoint, current_angle, ANGLE_PID_LOOP_DT);
        }else
        {
            SysAnglePID_out = 0;
        }
		// 先更新角度输出，使本拍轮速目标使用本拍姿态修正。
		PID_thread_entry_1(NULL);
		// 同拍消费刚读取的 5ms 编码器帧，避免用最后一帧速度外推整个 20ms。
		{
			float spd_fl = pulse_to_regular(-encoder_Left_F_speed) * WHEEL_RADIUS;
			float spd_fr = pulse_to_regular(encoder_Right_F_speed) * WHEEL_RADIUS;
			float spd_rl = pulse_to_regular(-encoder_Left_B_speed) * WHEEL_RADIUS;
			float spd_rr = pulse_to_regular(encoder_Right_B_speed) * WHEEL_RADIUS;

			update_position(spd_fl, spd_fr, spd_rl, spd_rr, CONTROL_LOOP_DT);
		}
#if PWA_ENABLED
        pwa_osc_sample();          /* 5ms 中断采样 (速度环同拍, 无假相位差) */
#endif
#if DUCT_FAN_ENABLED
        duct_fan_update();         /* 5ms 档位联动: g_motion_profile_bucket 变化则 pwm_duty */
#endif
        PIT_FLAG_CLEAR(PIT_CH0);
    }
    if(PIT_FLAG_GET(PIT_CH3)) // IMU2 陀螺仪采样，周期见 IMU_GYRO_SAMPLE_US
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

    rt_interrupt_leave();
}

void GPIO2_Combined_0_15_IRQHandler(void)
{
    rt_interrupt_enter();

	    if(GET_GPIO_FLAG(C7))
    {
		
		
        CLEAR_GPIO_FLAG(C7);
    }
    rt_interrupt_leave();
}
