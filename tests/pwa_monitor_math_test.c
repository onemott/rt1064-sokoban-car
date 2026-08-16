#include <stdio.h>
#include <stdlib.h>

#include "pwa_monitor_math.h"

static int s_failures = 0;

static void check_equal(unsigned int actual,
                        unsigned int expected,
                        const char *name)
{
    if (actual != expected) {
        ++s_failures;
        printf("FAIL: %s (actual=%u expected=%u)\n", name, actual, expected);
    }
}

static void check_signed_equal(int actual,
                               int expected,
                               const char *name)
{
    if (actual != expected) {
        ++s_failures;
        printf("FAIL: %s (actual=%d expected=%d)\n", name, actual, expected);
    }
}

int main(void)
{
    check_equal(pwa_monitor_adc_wheel_for_sample(0u), 0u,
                "first sample observes LF");
    check_equal(pwa_monitor_adc_wheel_for_sample(1u), 1u,
                "second sample observes RF");
    check_equal(pwa_monitor_adc_wheel_for_sample(2u), 2u,
                "third sample observes LB");
    check_equal(pwa_monitor_adc_wheel_for_sample(3u), 3u,
                "fourth sample observes RB");
    check_equal(pwa_monitor_adc_wheel_for_sample(4u), 0u,
                "fifth sample wraps to LF");
    check_equal(pwa_monitor_adc_wheel_for_sample(0xffffffffu), 3u,
                "sequence wrap keeps a valid wheel index");

    check_signed_equal(
        pwa_monitor_adc_trace_value(1234u, PWA_MONITOR_SAMPLE_VALID),
        1234,
        "valid sample exposes the current raw ADC value");
    check_signed_equal(
        pwa_monitor_adc_trace_value(1234u, PWA_MONITOR_SAMPLE_PWM_OFF),
        -1,
        "PWM-off sample does not expose a retained raw value");
    check_signed_equal(
        pwa_monitor_adc_trace_value(1234u,
                                    PWA_MONITOR_SAMPLE_WINDOW_TOO_SHORT),
        -2,
        "short PWM window does not expose a retained raw value");
    check_signed_equal(
        pwa_monitor_adc_trace_value(1234u, PWA_MONITOR_SAMPLE_TIMEOUT),
        -3,
        "timed-out sample does not expose a retained raw value");
    check_signed_equal(
        pwa_monitor_adc_trace_value(5000u, PWA_MONITOR_SAMPLE_VALID),
        4095,
        "valid ADC trace value is bounded to 12 bits");

    if (s_failures != 0) {
        printf("pwa_monitor_math_test: %d failure(s)\n", s_failures);
        return EXIT_FAILURE;
    }
    printf("pwa_monitor_math_test: PASS\n");
    return EXIT_SUCCESS;
}
