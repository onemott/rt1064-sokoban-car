#include "function.h"
#include "rtthread.h"
#include "zf_gpio.h"
#include "zf_pwm.h"
rt_thread_t motor_control_thread = RT_NULL;

void motor_control_init(void) {
  
	gpio_init(D4, GPO, 1, GPO_PUSH_PULL);
	gpio_init(D3, GPO, 1, GPO_PUSH_PULL);
	gpio_init(C8, GPO, 1, GPO_PUSH_PULL);
	gpio_init(C7, GPO, 1, GPO_PUSH_PULL);

	pwm_init(PWM1_MODULE3_CHA_B10, 17000, 0);
	pwm_init(PWM2_MODULE3_CHA_D2, 17000, 0);
	pwm_init(PWM2_MODULE2_CHB_C11, 17000, 0);
	pwm_init(PWM2_MODULE0_CHA_C6, 17000, 0);
}
// PWM>0：电机正转（逆时针），占空比与目标速度相关
// PWM<0：电机反转（顺时针）
void motor_0_pwm(int16 pwm) {
  pwm = func_limit(pwm, 8000);
	 if (pwm > 0) {
    gpio_set(D3, 1); //左前轮逆时针转动
    pwm_duty(PWM2_MODULE3_CHA_D2, pwm);
  } else {
    gpio_set(D3, 0);
    pwm_duty(PWM2_MODULE3_CHA_D2, -pwm);
  }
}

void motor_1_pwm(int16 pwm) {
  pwm = func_limit(pwm, 8000);//避免过分超过电机额定电压
	  if (pwm > 0) {
    gpio_set(D4, 0);//右前轮逆时针转动
    pwm_duty(PWM1_MODULE3_CHA_B10, pwm);
  } else {
    gpio_set(D4, 1);
    pwm_duty(PWM1_MODULE3_CHA_B10, -pwm);
  }
}

void motor_2_pwm(int16 pwm) {
  pwm = func_limit(pwm, 8000);
	  if (pwm > 0) {
    gpio_set(C7, 1);//左后轮逆时针转动
    pwm_duty(PWM2_MODULE0_CHA_C6, pwm);
  } else {
    gpio_set(C7, 0);
    pwm_duty(PWM2_MODULE0_CHA_C6, -pwm);
  }
}

void motor_3_pwm(int16 pwm) {
  pwm = func_limit(pwm, 8000);
	  if (pwm > 0) {
    gpio_set(C8, 1);//右后轮逆时针转动
    pwm_duty(PWM2_MODULE2_CHB_C11, pwm);
  } else {
    gpio_set(C8, 0);
    pwm_duty(PWM2_MODULE2_CHB_C11, -pwm);
  }
}
// 演示线程：三路电机先正转，再反转，再低速，最后停止
void motor_control_thread_entry(void *parameter) {
	motor_0_pwm(2000); //左前轮逆时针转动
	motor_1_pwm(2000); //右前轮逆时针转动
	motor_2_pwm(2000); //左后轮逆时针转动
	motor_3_pwm(2000); //右后轮逆时针转动
	rt_thread_mdelay(5000);
	motor_0_pwm(-2000);
	motor_1_pwm(-2000);
	motor_2_pwm(-2000);
	motor_3_pwm(-2000);
	rt_thread_mdelay(5000);	
	motor_0_pwm(2000);
	motor_1_pwm(2000);
	motor_2_pwm(2000);
	motor_3_pwm(2000);
	rt_thread_mdelay(5000);
	motor_0_pwm(0);
	motor_1_pwm(0);
	motor_2_pwm(0);
	motor_3_pwm(0);
}
int motor_demo_control(void) 
{
  if (rt_thread_find("motor_control") != RT_NULL) {
    return -RT_EBUSY;
  }
  motor_control_thread = rt_thread_create(
      "motor_control", motor_control_thread_entry, RT_NULL, 1024, 18, 10);
  if (motor_control_thread != RT_NULL) {
    rt_thread_startup(motor_control_thread);
  }
  return 0;
}

MSH_CMD_EXPORT(motor_demo_control, motor control demo);
