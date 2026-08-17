#include "My_all_headfile.h"

static const ADCN_enum s_i_loop_adc_modules[I_LOOP_CHANNEL_COUNT] = {
    ADC_1,
    ADC_1,
    ADC_1,
    ADC_1,
};

static const ADCCH_enum s_i_loop_adc_channels[I_LOOP_CHANNEL_COUNT] = {
    ADC1_CH10_B21,
    ADC1_CH9_B20,
    ADC1_CH11_B22,
    ADC1_CH12_B23,
};

static const char * const s_i_loop_names[I_LOOP_CHANNEL_COUNT] = {
    "LF",
    "RF",
    "LB",
    "RB",
};

i_loop_channel_t g_i_loop_channels[I_LOOP_CHANNEL_COUNT] = {0};

static void i_loop_ctrl_start_adc_capture(void *context)
{
    i_loop_channel_t *channel = (i_loop_channel_t *)context;
    adc_start_convert(channel->adc_module, channel->adc_channel);
}

static uint16 i_loop_ctrl_finish_adc_capture(void *context)
{
    i_loop_channel_t *channel = (i_loop_channel_t *)context;
    return adc_finish_convert(channel->adc_module);
}

typedef char i_loop_motor_sample_status_contract[
    ((int)I_LOOP_SAMPLE_PWM_OFF == (int)MOTOR_CURRENT_SAMPLE_PWM_OFF &&
     (int)I_LOOP_SAMPLE_VALID == (int)MOTOR_CURRENT_SAMPLE_READY &&
     (int)I_LOOP_SAMPLE_WINDOW_TOO_SHORT ==
         (int)MOTOR_CURRENT_SAMPLE_WINDOW_TOO_SHORT &&
     (int)I_LOOP_SAMPLE_TIMEOUT == (int)MOTOR_CURRENT_SAMPLE_TIMEOUT) ? 1 : -1];

static uint8 i_loop_ctrl_is_valid(i_loop_wheel_t wheel)
{
    return ((uint8)wheel < I_LOOP_CHANNEL_COUNT) ? 1u : 0u;
}

static i_loop_channel_t *i_loop_ctrl_get_channel(i_loop_wheel_t wheel)
{
    if (!i_loop_ctrl_is_valid(wheel))
    {
        return &g_i_loop_channels[I_LOOP_WHEEL_LF];
    }

    return &g_i_loop_channels[(uint8)wheel];
}

static void i_loop_ctrl_init_channel(i_loop_wheel_t wheel)
{
    i_loop_channel_t *channel = &g_i_loop_channels[(uint8)wheel];

    channel->adc_module = s_i_loop_adc_modules[(uint8)wheel];
    channel->adc_channel = s_i_loop_adc_channels[(uint8)wheel];
    channel->filter_count = I_LOOP_DEFAULT_FILTER_COUNT;
    channel->raw_adc = 0u;
    channel->zero_raw = 0.0f;
    channel->feedback_scale = I_LOOP_DEFAULT_FEEDBACK_SCALE;
    channel->feedback_bias = I_LOOP_DEFAULT_FEEDBACK_BIAS;
    channel->target = 0.0f;
    channel->feedback = 0.0f;
    channel->output = 0.0f;
    channel->last_sample_status = (uint8)I_LOOP_SAMPLE_PWM_OFF;

    PID_Positional_Init(&channel->pid,
                        I_LOOP_DEFAULT_KP,
                        I_LOOP_DEFAULT_KI,
                        I_LOOP_DEFAULT_KD,
                        I_LOOP_DEFAULT_MAX_INTEGRAL,
                        I_LOOP_DEFAULT_MAX_OUT);
    channel->pid.DeadZone = 0.0f;

    adc_init(channel->adc_module, channel->adc_channel, I_LOOP_ADC_RESOLUTION);
}

void i_loop_ctrl_init(void)
{
    uint8 i;

    for (i = 0u; i < I_LOOP_CHANNEL_COUNT; ++i)
    {
        i_loop_ctrl_init_channel((i_loop_wheel_t)i);
    }
}

void i_loop_ctrl_reset_all(void)
{
    uint8 i;

    for (i = 0u; i < I_LOOP_CHANNEL_COUNT; ++i)
    {
        i_loop_ctrl_reset_channel((i_loop_wheel_t)i);
    }
}

void i_loop_ctrl_reset_channel(i_loop_wheel_t wheel)
{
    i_loop_channel_t *channel = i_loop_ctrl_get_channel(wheel);
    float kp = channel->pid.Kp;
    float ki = channel->pid.Ki;
    float kd = channel->pid.Kd;
    float max_integral = channel->pid.MaxIntegral;
    float max_out = channel->pid.MaxOut;

    PID_Positional_Init(&channel->pid, kp, ki, kd, max_integral, max_out);
    channel->pid.DeadZone = 0.0f;
    channel->target = 0.0f;
    channel->feedback = 0.0f;
    channel->output = 0.0f;
    channel->last_sample_status = (uint8)I_LOOP_SAMPLE_PWM_OFF;
}

void i_loop_ctrl_set_pid(i_loop_wheel_t wheel,
                         float kp,
                         float ki,
                         float kd,
                         float max_integral,
                         float max_out)
{
    i_loop_channel_t *channel = i_loop_ctrl_get_channel(wheel);
    float target = channel->target;
    float feedback = channel->feedback;

    PID_Positional_Init(&channel->pid, kp, ki, kd, max_integral, max_out);
    channel->pid.DeadZone = 0.0f;
    channel->target = target;
    channel->feedback = feedback;
    channel->output = 0.0f;
}

void i_loop_ctrl_set_target(i_loop_wheel_t wheel, float target)
{
    i_loop_ctrl_get_channel(wheel)->target = target;
}

void i_loop_ctrl_set_targets(float lf, float rf, float lb, float rb)
{
    g_i_loop_channels[I_LOOP_WHEEL_LF].target = lf;
    g_i_loop_channels[I_LOOP_WHEEL_RF].target = rf;
    g_i_loop_channels[I_LOOP_WHEEL_LB].target = lb;
    g_i_loop_channels[I_LOOP_WHEEL_RB].target = rb;
}

void i_loop_ctrl_set_filter_count(i_loop_wheel_t wheel, uint8 filter_count)
{
    i_loop_channel_t *channel = i_loop_ctrl_get_channel(wheel);

    if (0u == filter_count)
    {
        filter_count = 1u;
    }

    channel->filter_count = filter_count;
}

void i_loop_ctrl_set_feedback_scale(i_loop_wheel_t wheel, float scale, float bias)
{
    i_loop_channel_t *channel = i_loop_ctrl_get_channel(wheel);

    channel->feedback_scale = scale;
    channel->feedback_bias = bias;
}

void i_loop_ctrl_set_zero_raw(i_loop_wheel_t wheel, float zero_raw)
{
    i_loop_ctrl_get_channel(wheel)->zero_raw = zero_raw;
}

uint16 i_loop_ctrl_sample_single(i_loop_wheel_t wheel)
{
    i_loop_channel_t *channel = i_loop_ctrl_get_channel(wheel);

    if (channel->filter_count > 1u)
    {
        channel->raw_adc = adc_mean_filter(channel->adc_module,
                                           channel->adc_channel,
                                           channel->filter_count);
    }
    else
    {
        channel->raw_adc = adc_convert(channel->adc_module, channel->adc_channel);
    }

    channel->feedback = ((float)channel->raw_adc - channel->zero_raw) *
                        channel->feedback_scale +
                        channel->feedback_bias;

    return channel->raw_adc;
}

void i_loop_ctrl_sample_all(void)
{
    uint8 i;

    for (i = 0u; i < I_LOOP_CHANNEL_COUNT; ++i)
    {
        i_loop_ctrl_sample_single((i_loop_wheel_t)i);
    }
}

i_loop_sample_status_t i_loop_ctrl_sample_pwm_synchronized(i_loop_wheel_t wheel)
{
    i_loop_channel_t *channel = i_loop_ctrl_get_channel(wheel);
    uint16 captured_raw = 0u;
    uint16 capture_margin_count = 0u;
    motor_current_sample_status_t status = motor_control_capture_current_sample(
        (motor_current_wheel_t)wheel,
        i_loop_ctrl_start_adc_capture,
        i_loop_ctrl_finish_adc_capture,
        channel,
        &captured_raw,
        &capture_margin_count);

    (void)capture_margin_count;
    channel->last_sample_status = (uint8)status;
    if (status != MOTOR_CURRENT_SAMPLE_READY) {
        return (status == MOTOR_CURRENT_SAMPLE_PWM_OFF)
                   ? I_LOOP_SAMPLE_PWM_OFF
                   : (status == MOTOR_CURRENT_SAMPLE_WINDOW_TOO_SHORT)
                         ? I_LOOP_SAMPLE_WINDOW_TOO_SHORT
                         : I_LOOP_SAMPLE_TIMEOUT;
    }

    channel->raw_adc = captured_raw;
    channel->feedback = ((float)channel->raw_adc - channel->zero_raw) *
                        channel->feedback_scale + channel->feedback_bias;
    return I_LOOP_SAMPLE_VALID;
}

void i_loop_ctrl_calibrate_zero(uint16 sample_count)
{
    uint8 i;
    uint16 j;

    if (0u == sample_count)
    {
        sample_count = I_LOOP_DEFAULT_CALIB_SAMPLES;
    }

    for (i = 0u; i < I_LOOP_CHANNEL_COUNT; ++i)
    {
        uint32 adc_sum = 0u;
        i_loop_channel_t *channel = &g_i_loop_channels[i];

        for (j = 0u; j < sample_count; ++j)
        {
            if (channel->filter_count > 1u)
            {
                adc_sum += adc_mean_filter(channel->adc_module,
                                           channel->adc_channel,
                                           channel->filter_count);
            }
            else
            {
                adc_sum += adc_convert(channel->adc_module, channel->adc_channel);
            }
        }

        channel->zero_raw = (float)adc_sum / (float)sample_count;
        channel->raw_adc = (uint16)channel->zero_raw;
        channel->feedback = channel->feedback_bias;
    }
}

float i_loop_ctrl_update_single(i_loop_wheel_t wheel)
{
    i_loop_channel_t *channel = i_loop_ctrl_get_channel(wheel);

    i_loop_ctrl_sample_single(wheel);
    channel->output = PID_Calculate_Positional(&channel->pid,
                                               channel->target,
                                               channel->feedback);
    return channel->output;
}

void i_loop_ctrl_update_all(void)
{
    uint8 i;

    i_loop_ctrl_sample_all();

    for (i = 0u; i < I_LOOP_CHANNEL_COUNT; ++i)
    {
        i_loop_channel_t *channel = &g_i_loop_channels[i];
        channel->output = PID_Calculate_Positional(&channel->pid,
                                                   channel->target,
                                                   channel->feedback);
    }
}

uint16 i_loop_ctrl_get_raw_adc(i_loop_wheel_t wheel)
{
    return i_loop_ctrl_get_channel(wheel)->raw_adc;
}

uint8 i_loop_ctrl_get_last_sample_status(i_loop_wheel_t wheel)
{
    return i_loop_ctrl_get_channel(wheel)->last_sample_status;
}

float i_loop_ctrl_get_feedback(i_loop_wheel_t wheel)
{
    return i_loop_ctrl_get_channel(wheel)->feedback;
}

float i_loop_ctrl_get_output(i_loop_wheel_t wheel)
{
    return i_loop_ctrl_get_channel(wheel)->output;
}

const char *i_loop_ctrl_get_name(i_loop_wheel_t wheel)
{
    if (!i_loop_ctrl_is_valid(wheel))
    {
        return s_i_loop_names[I_LOOP_WHEEL_LF];
    }

    return s_i_loop_names[(uint8)wheel];
}
