#ifndef _MOTOR_CONTROL_H_
#define _MOTOR_CONTROL_H_
#include "common.h"

#define MOTOR_DRIVE_PWM_FREQUENCY_HZ (17000u)

typedef enum
{
  MOTOR_CURRENT_SAMPLE_PWM_OFF = 0,
  MOTOR_CURRENT_SAMPLE_READY,
  MOTOR_CURRENT_SAMPLE_WINDOW_TOO_SHORT,
  MOTOR_CURRENT_SAMPLE_TIMEOUT,
} motor_current_sample_status_t;

typedef enum
{
  MOTOR_CURRENT_WHEEL_LF = 0,
  MOTOR_CURRENT_WHEEL_RF,
  MOTOR_CURRENT_WHEEL_LB,
  MOTOR_CURRENT_WHEEL_RB,
} motor_current_wheel_t;

typedef struct
{
  motor_current_wheel_t wheel;
  uint16 sample_count;
  uint16 acquisition_count;
  uint16 pulse_end_count;
} motor_current_sample_window_t;

typedef void (*motor_current_sample_start_t)(void *context);
typedef uint16 (*motor_current_sample_finish_t)(void *context);

void motor_control_init(void);
motor_current_sample_status_t motor_control_capture_current_sample(
    motor_current_wheel_t wheel,
    motor_current_sample_start_t start_capture,
    motor_current_sample_finish_t finish_capture,
    void *context,
    uint16 *captured_value,
    uint16 *capture_margin_count);
void motor_0_pwm(int16 pwm);
void motor_1_pwm(int16 pwm);
void motor_2_pwm(int16 pwm);
void motor_3_pwm(int16 pwm);
int motor_demo_control(void) ;

#endif

