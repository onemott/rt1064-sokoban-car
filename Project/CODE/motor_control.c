#include "function.h"
#include "motor_control.h"
#include "rtthread.h"
#include "rthw.h"
#include "zf_gpio.h"
#include "zf_pwm.h"
#include "current_sample_window.h"

typedef struct
{
  PWM_Type *base;
  uint8 submodule;
  pwm_channels_t channel;
} motor_current_pwm_source_t;

rt_thread_t motor_control_thread = RT_NULL;

static uint8 motor_control_get_current_pwm_source(
    motor_current_wheel_t wheel,
    motor_current_pwm_source_t *source)
{
  if (source == RT_NULL) {
    return 0u;
  }

  switch (wheel)
  {
  case MOTOR_CURRENT_WHEEL_LF:
    source->base = PWM2;
    source->submodule = 3u;
    source->channel = kPWM_PwmA;
    break;
  case MOTOR_CURRENT_WHEEL_RF:
    source->base = PWM1;
    source->submodule = 3u;
    source->channel = kPWM_PwmA;
    break;
  case MOTOR_CURRENT_WHEEL_LB:
    source->base = PWM2;
    source->submodule = 2u;
    source->channel = kPWM_PwmB;
    break;
  case MOTOR_CURRENT_WHEEL_RB:
    source->base = PWM2;
    source->submodule = 0u;
    source->channel = kPWM_PwmA;
    break;
  default:
    return 0u;
  }
  return 1u;
}

static uint16 motor_control_get_pulse_end(
    const motor_current_pwm_source_t *source)
{
  if (source->channel == kPWM_PwmA) {
    return source->base->SM[source->submodule].VAL3;
  }
  return source->base->SM[source->submodule].VAL5;
}

static uint8 motor_control_get_sample_window(
    motor_current_wheel_t wheel,
    motor_current_pwm_source_t *source,
    uint16 *sample_count,
    uint16 *pulse_end_count)
{
  uint16 period_count;

  if (sample_count == RT_NULL || pulse_end_count == RT_NULL ||
      !motor_control_get_current_pwm_source(wheel, source)) {
    return 0u;
  }

  period_count = source->base->SM[source->submodule].VAL1;
  *pulse_end_count = motor_control_get_pulse_end(source);
  return current_sample_window_select(period_count,
                                      *pulse_end_count,
                                      MOTOR_DRIVE_PWM_FREQUENCY_HZ,
                                      sample_count);
}

static uint8 motor_control_capture_if_window_active(
    const motor_current_pwm_source_t *source,
    const motor_current_sample_window_t *window,
    motor_current_sample_start_t start_capture,
    motor_current_sample_finish_t finish_capture,
    void *context,
    uint16 *captured_value,
    uint16 *capture_margin_count)
{
  uint8 capture_started = 0u;
  uint8 capture_accepted = 0u;
  uint16 conversion_value = 0u;
  rt_base_t level = rt_hw_interrupt_disable();
  uint16 current_count = source->base->SM[source->submodule].CNT;
  uint16 capture_request_count = current_count;

  if (current_sample_capture_window_contains(window->sample_count,
                                             window->acquisition_count,
                                             window->pulse_end_count,
                                             current_count)) {
    start_capture(context);
    capture_started = 1u;
    current_count = source->base->SM[source->submodule].CNT;
    if (current_count >= capture_request_count &&
        current_sample_capture_window_contains(window->sample_count,
                                               window->acquisition_count,
                                               window->pulse_end_count,
                                               current_count)) {
      *capture_margin_count = (uint16)(window->pulse_end_count - current_count);
      capture_accepted = 1u;
    }
    conversion_value = finish_capture(context);
    if (capture_accepted) {
      *captured_value = conversion_value;
    }
  }
  rt_hw_interrupt_enable(level);
  return (capture_started && capture_accepted) ? 1u : 0u;
}

motor_current_sample_status_t motor_control_capture_current_sample(
    motor_current_wheel_t wheel,
    motor_current_sample_start_t start_capture,
    motor_current_sample_finish_t finish_capture,
    void *context,
    uint16 *captured_value,
    uint16 *capture_margin_count)
{
  motor_current_pwm_source_t source;
  motor_current_sample_window_t window;
  uint16 period_count;
  uint16 previous_count;
  uint8 wrapped = 0u;
  uint32 poll_limit;

  if (start_capture == RT_NULL || finish_capture == RT_NULL ||
      captured_value == RT_NULL || capture_margin_count == RT_NULL ||
      !motor_control_get_current_pwm_source(wheel, &source)) {
    return MOTOR_CURRENT_SAMPLE_TIMEOUT;
  }

  *capture_margin_count = 0u;
  window.wheel = wheel;
  window.sample_count = 0u;
  window.acquisition_count = 0u;
  window.pulse_end_count = motor_control_get_pulse_end(&source);
  if (window.pulse_end_count == 0u) {
    return MOTOR_CURRENT_SAMPLE_PWM_OFF;
  }
  if (!motor_control_get_sample_window(wheel, &source,
                                       &window.sample_count,
                                       &window.pulse_end_count)) {
    return MOTOR_CURRENT_SAMPLE_WINDOW_TOO_SHORT;
  }

  period_count = source.base->SM[source.submodule].VAL1;
  window.acquisition_count = current_sample_time_to_count(
      period_count,
      MOTOR_DRIVE_PWM_FREQUENCY_HZ,
      CURRENT_SAMPLE_ADC_ACQUISITION_NS);
  if (window.acquisition_count == 0u) {
    return MOTOR_CURRENT_SAMPLE_TIMEOUT;
  }
  previous_count = source.base->SM[source.submodule].CNT;
  poll_limit = ((uint32)period_count + 1u) * 2u;

  for (uint32 poll = 0u; poll < poll_limit; ++poll) {
    uint16 current_count = source.base->SM[source.submodule].CNT;
    if (current_count < previous_count) {
      wrapped = 1u;
    }
    if (wrapped &&
        current_sample_capture_window_contains(window.sample_count,
                                               window.acquisition_count,
                                               window.pulse_end_count,
                                               current_count) &&
        motor_control_capture_if_window_active(&source,
                                               &window,
                                               start_capture,
                                               finish_capture,
                                               context,
                                               captured_value,
                                               capture_margin_count)) {
      return MOTOR_CURRENT_SAMPLE_READY;
    }
    previous_count = current_count;
  }

  return MOTOR_CURRENT_SAMPLE_TIMEOUT;
}

void motor_control_init(void) {
  
	gpio_init(D4, GPO, 1, GPO_PUSH_PULL);
	gpio_init(D3, GPO, 1, GPO_PUSH_PULL);
	gpio_init(C8, GPO, 1, GPO_PUSH_PULL);
	gpio_init(C7, GPO, 1, GPO_PUSH_PULL);

	pwm_init(PWM1_MODULE3_CHA_B10, MOTOR_DRIVE_PWM_FREQUENCY_HZ, 0);
	pwm_init(PWM2_MODULE3_CHA_D2, MOTOR_DRIVE_PWM_FREQUENCY_HZ, 0);
	pwm_init(PWM2_MODULE2_CHB_C11, MOTOR_DRIVE_PWM_FREQUENCY_HZ, 0);
	pwm_init(PWM2_MODULE0_CHA_C6, MOTOR_DRIVE_PWM_FREQUENCY_HZ, 0);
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
    gpio_set(C8, 0);//左后轮逆时针转动
    pwm_duty(PWM2_MODULE2_CHB_C11, pwm);
  } else {
    gpio_set(C8, 1);
    pwm_duty(PWM2_MODULE2_CHB_C11, -pwm);
  }
}

void motor_3_pwm(int16 pwm) {
  pwm = func_limit(pwm, 8000);

  if (pwm > 0) {
    gpio_set(C7, 0);//右后轮逆时针转动
    pwm_duty(PWM2_MODULE0_CHA_C6, pwm);
  } else {
    gpio_set(C7, 1);
    pwm_duty(PWM2_MODULE0_CHA_C6, -pwm);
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
