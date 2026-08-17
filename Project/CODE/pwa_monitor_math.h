#ifndef _PWA_MONITOR_MATH_H_
#define _PWA_MONITOR_MATH_H_

#define PWA_MONITOR_ADC_WHEEL_COUNT (4u)
#define PWA_MONITOR_ADC_MAX         (4095u)

typedef enum
{
    PWA_MONITOR_SAMPLE_PWM_OFF = 0,
    PWA_MONITOR_SAMPLE_VALID,
    PWA_MONITOR_SAMPLE_WINDOW_TOO_SHORT,
    PWA_MONITOR_SAMPLE_TIMEOUT,
} pwa_monitor_sample_status_t;

static inline unsigned int pwa_monitor_adc_wheel_for_sample(
    unsigned int sample_sequence)
{
    return sample_sequence % PWA_MONITOR_ADC_WHEEL_COUNT;
}

/* Negative values are diagnostic states and cannot collide with 12-bit ADC. */
static inline int pwa_monitor_adc_trace_value(
    unsigned int raw_adc,
    pwa_monitor_sample_status_t sample_status)
{
    switch (sample_status)
    {
    case PWA_MONITOR_SAMPLE_VALID:
        return (raw_adc <= PWA_MONITOR_ADC_MAX)
                   ? (int)raw_adc
                   : (int)PWA_MONITOR_ADC_MAX;
    case PWA_MONITOR_SAMPLE_PWM_OFF:
        return -1;
    case PWA_MONITOR_SAMPLE_WINDOW_TOO_SHORT:
        return -2;
    case PWA_MONITOR_SAMPLE_TIMEOUT:
    default:
        return -3;
    }
}

#endif
