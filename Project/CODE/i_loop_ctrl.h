#ifndef I_LOOP_CTRL_H
#define I_LOOP_CTRL_H

#include "common.h"
#include "PID.h"
#include "zf_adc.h"

#define I_LOOP_CHANNEL_COUNT             (4u)
#define I_LOOP_ADC_RESOLUTION            (ADC_12BIT)
#define I_LOOP_DEFAULT_FILTER_COUNT      (8u)
#define I_LOOP_DEFAULT_CALIB_SAMPLES     (32u)
#define I_LOOP_DEFAULT_KP                (0.0f)
#define I_LOOP_DEFAULT_KI                (0.0f)
#define I_LOOP_DEFAULT_KD                (0.0f)
#define I_LOOP_DEFAULT_MAX_INTEGRAL      (3000.0f)
#define I_LOOP_DEFAULT_MAX_OUT           (8000.0f)
#define I_LOOP_DEFAULT_FEEDBACK_SCALE    (1.0f)
#define I_LOOP_DEFAULT_FEEDBACK_BIAS     (0.0f)

typedef enum
{
    I_LOOP_WHEEL_LF = 0,
    I_LOOP_WHEEL_RF,
    I_LOOP_WHEEL_LB,
    I_LOOP_WHEEL_RB,
} i_loop_wheel_t;

typedef enum
{
    I_LOOP_SAMPLE_PWM_OFF = 0,
    I_LOOP_SAMPLE_VALID,
    I_LOOP_SAMPLE_WINDOW_TOO_SHORT,
    I_LOOP_SAMPLE_TIMEOUT,
} i_loop_sample_status_t;

typedef struct
{
    ADCN_enum adc_module;
    ADCCH_enum adc_channel;
    uint8 filter_count;
    uint16 raw_adc;
    float zero_raw;
    float feedback_scale;
    float feedback_bias;
    float target;
    float feedback;
    float output;
    uint8 last_sample_status;
    PID_Positional_t pid;
} i_loop_channel_t;

extern i_loop_channel_t g_i_loop_channels[I_LOOP_CHANNEL_COUNT];

void i_loop_ctrl_init(void);
void i_loop_ctrl_reset_all(void);
void i_loop_ctrl_reset_channel(i_loop_wheel_t wheel);

void i_loop_ctrl_set_pid(i_loop_wheel_t wheel,
                         float kp,
                         float ki,
                         float kd,
                         float max_integral,
                         float max_out);
void i_loop_ctrl_set_target(i_loop_wheel_t wheel, float target);
void i_loop_ctrl_set_targets(float lf, float rf, float lb, float rb);
void i_loop_ctrl_set_filter_count(i_loop_wheel_t wheel, uint8 filter_count);
void i_loop_ctrl_set_feedback_scale(i_loop_wheel_t wheel, float scale, float bias);
void i_loop_ctrl_set_zero_raw(i_loop_wheel_t wheel, float zero_raw);

void i_loop_ctrl_sample_all(void);
uint16 i_loop_ctrl_sample_single(i_loop_wheel_t wheel);
i_loop_sample_status_t i_loop_ctrl_sample_pwm_synchronized(i_loop_wheel_t wheel);
void i_loop_ctrl_calibrate_zero(uint16 sample_count);
float i_loop_ctrl_update_single(i_loop_wheel_t wheel);
void i_loop_ctrl_update_all(void);

uint16 i_loop_ctrl_get_raw_adc(i_loop_wheel_t wheel);
uint8 i_loop_ctrl_get_last_sample_status(i_loop_wheel_t wheel);
float i_loop_ctrl_get_feedback(i_loop_wheel_t wheel);
float i_loop_ctrl_get_output(i_loop_wheel_t wheel);
const char *i_loop_ctrl_get_name(i_loop_wheel_t wheel);

#endif
