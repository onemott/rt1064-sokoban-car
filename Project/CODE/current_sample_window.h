#ifndef CURRENT_SAMPLE_WINDOW_H
#define CURRENT_SAMPLE_WINDOW_H

#include <stdint.h>

/* DRV8701 tBLANK=2us plus current-amplifier 1% settling time=1.5us. */
#define DRV8701_CURRENT_VALID_DELAY_NS  (3500u)
#define CURRENT_SAMPLE_ADC_ACQUISITION_NS (1000u)
#define CURRENT_SAMPLE_POLL_WINDOW_NS   (1000u)
#define CURRENT_SAMPLE_NS_PER_SECOND    (1000000000ull)

typedef enum
{
    CURRENT_SAMPLE_RELOAD_WAIT_PENDING = 0,
    CURRENT_SAMPLE_RELOAD_WAIT_READY,
    CURRENT_SAMPLE_RELOAD_WAIT_WINDOW_TOO_SHORT,
} current_sample_reload_wait_result_t;

static inline uint16_t current_sample_time_to_count(uint16_t period_count,
                                                    uint32_t pwm_frequency_hz,
                                                    uint32_t duration_ns)
{
    uint64_t numerator;
    uint64_t count;

    if (period_count == 0u || pwm_frequency_hz == 0u || duration_ns == 0u)
    {
        return 0u;
    }

    numerator = (uint64_t)period_count * (uint64_t)pwm_frequency_hz *
                (uint64_t)duration_ns;
    count = (numerator + CURRENT_SAMPLE_NS_PER_SECOND - 1u) /
            CURRENT_SAMPLE_NS_PER_SECOND;
    return (count > UINT16_MAX) ? UINT16_MAX : (uint16_t)count;
}

static inline uint16_t current_sample_valid_start_count(uint16_t period_count,
                                                        uint32_t pwm_frequency_hz)
{
    return current_sample_time_to_count(period_count,
                                         pwm_frequency_hz,
                                         DRV8701_CURRENT_VALID_DELAY_NS);
}

static inline uint16_t current_sample_min_pwm_command(uint16_t period_count,
                                                       uint16_t pwm_full_scale,
                                                       uint32_t pwm_frequency_hz)
{
    uint16_t valid_start;
    uint16_t acquisition_count;
    uint16_t poll_window_count;
    uint32_t required_pulse_end;
    uint64_t numerator;
    uint64_t command;

    if (period_count == 0u || pwm_full_scale == 0u || pwm_frequency_hz == 0u)
    {
        return 0u;
    }

    valid_start = current_sample_valid_start_count(period_count, pwm_frequency_hz);
    acquisition_count = current_sample_time_to_count(
        period_count, pwm_frequency_hz, CURRENT_SAMPLE_ADC_ACQUISITION_NS);
    poll_window_count = current_sample_time_to_count(
        period_count, pwm_frequency_hz, CURRENT_SAMPLE_POLL_WINDOW_NS);
    required_pulse_end = (uint32_t)valid_start + (uint32_t)acquisition_count +
                         (uint32_t)poll_window_count + 1u;
    if (required_pulse_end > period_count)
    {
        return 0u;
    }

    numerator = (uint64_t)required_pulse_end * (uint64_t)pwm_full_scale;
    command = (numerator + period_count - 1u) / period_count;
    return (command > pwm_full_scale) ? 0u : (uint16_t)command;
}

static inline uint8_t current_sample_window_select(uint16_t period_count,
                                                   uint16_t pulse_end_count,
                                                   uint32_t pwm_frequency_hz,
                                                   uint16_t *sample_count)
{
    uint16_t valid_start;
    uint16_t acquisition_count;
    uint16_t poll_window_count;

    if (sample_count == 0 || period_count == 0u || pwm_frequency_hz == 0u ||
        pulse_end_count == 0u || pulse_end_count > period_count)
    {
        return 0u;
    }

    valid_start = current_sample_valid_start_count(period_count, pwm_frequency_hz);
    acquisition_count = current_sample_time_to_count(
        period_count, pwm_frequency_hz, CURRENT_SAMPLE_ADC_ACQUISITION_NS);
    poll_window_count = current_sample_time_to_count(
        period_count, pwm_frequency_hz, CURRENT_SAMPLE_POLL_WINDOW_NS);
    if (pulse_end_count <= valid_start ||
        (uint32_t)(pulse_end_count - valid_start) <=
            (uint32_t)acquisition_count + (uint32_t)poll_window_count)
    {
        return 0u;
    }

    *sample_count = valid_start;
    return 1u;
}

static inline uint8_t current_sample_capture_window_contains(
    uint16_t sample_count,
    uint16_t acquisition_count,
    uint16_t pulse_end_count,
    uint16_t current_count)
{
    return (current_count >= sample_count && current_count < pulse_end_count &&
            (uint16_t)(pulse_end_count - current_count) > acquisition_count)
               ? 1u
               : 0u;
}

static inline current_sample_reload_wait_result_t
current_sample_reload_window_evaluate(uint8_t reload_observed,
                                      uint16_t sample_count,
                                      uint16_t acquisition_count,
                                      uint16_t pulse_end_count,
                                      uint16_t current_count)
{
    if (!reload_observed)
    {
        return CURRENT_SAMPLE_RELOAD_WAIT_PENDING;
    }
    if (pulse_end_count <= sample_count ||
        (uint16_t)(pulse_end_count - sample_count) <= acquisition_count)
    {
        return CURRENT_SAMPLE_RELOAD_WAIT_WINDOW_TOO_SHORT;
    }
    return current_sample_capture_window_contains(sample_count,
                                                  acquisition_count,
                                                  pulse_end_count,
                                                  current_count)
               ? CURRENT_SAMPLE_RELOAD_WAIT_READY
               : CURRENT_SAMPLE_RELOAD_WAIT_PENDING;
}

static inline uint32_t current_sample_reload_wait_timeout_ticks(
    uint32_t timer_frequency_hz, uint32_t pwm_frequency_hz)
{
    uint64_t ticks_per_period;
    uint64_t timeout_ticks;

    if (timer_frequency_hz == 0u || pwm_frequency_hz == 0u)
    {
        return 0u;
    }
    ticks_per_period = ((uint64_t)timer_frequency_hz + pwm_frequency_hz - 1u) /
                       pwm_frequency_hz;
    timeout_ticks = ticks_per_period * 2u;
    return (timeout_ticks > UINT32_MAX) ? UINT32_MAX : (uint32_t)timeout_ticks;
}

static inline uint32_t current_sample_elapsed_ticks(uint32_t start_ticks,
                                                    uint32_t current_ticks)
{
    return current_ticks - start_ticks;
}

#endif
