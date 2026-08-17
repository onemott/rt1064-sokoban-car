#include <stdio.h>
#include <stdlib.h>

#include "current_sample_window.h"

static int s_failures = 0;

static void check_true(int condition, const char *name)
{
    if (!condition) {
        ++s_failures;
        printf("FAIL: %s\n", name);
    }
}

int main(void)
{
    uint16_t sample_count = 0u;
    uint16_t acquisition_count;

    check_true(current_sample_min_pwm_command(10000u, 10000u, 17000u) == 936u,
               "minimum PWM includes a one-us polling window");
    check_true(!current_sample_window_select(10000u, 935u, 17000u, &sample_count),
               "PWM without the full polling window is rejected");
    check_true(current_sample_window_select(10000u, 936u, 17000u, &sample_count),
               "PWM with settle, acquisition and polling windows is accepted");
    check_true(sample_count == 595u, "sample starts after 3.5 us");

    check_true(current_sample_min_pwm_command(8823u, 10000u, 17000u) == 937u,
               "actual FlexPWM period minimum includes polling time");
    check_true(!current_sample_window_select(8823u, 825u, 17000u, &sample_count),
               "quantized PWM 936 pulse is rejected");
    check_true(current_sample_window_select(8823u, 826u, 17000u, &sample_count),
               "quantized PWM 937 pulse is accepted");

    acquisition_count = current_sample_time_to_count(
        8823u, 17000u, CURRENT_SAMPLE_ADC_ACQUISITION_NS);
    check_true(current_sample_reload_window_evaluate(
                   0u, sample_count, acquisition_count, 825u, sample_count) ==
                   CURRENT_SAMPLE_RELOAD_WAIT_PENDING,
               "stale pulse is ignored before PWM reload");
    check_true(current_sample_reload_window_evaluate(
                   1u, sample_count, acquisition_count, 826u, sample_count) ==
                   CURRENT_SAMPLE_RELOAD_WAIT_READY,
               "sampleable pulse is accepted after PWM reload");
    check_true(current_sample_capture_window_contains(
                   sample_count, acquisition_count, 826u, 675u),
               "capture starts while a full acquisition interval remains");
    check_true(!current_sample_capture_window_contains(
                   sample_count, acquisition_count, 826u, 676u),
               "capture is rejected at the falling-edge boundary");
    check_true(current_sample_reload_wait_timeout_ticks(75000000u, 17000u) ==
                   8824u,
               "reload wait covers two PWM periods");
    check_true(current_sample_elapsed_ticks(0xfffffff0u, 0x00000010u) == 32u,
               "reload timeout remains valid across timer wrap");

    if (s_failures != 0) {
        printf("current_sample_window_test: %d failure(s)\n", s_failures);
        return EXIT_FAILURE;
    }
    printf("current_sample_window_test: PASS\n");
    return EXIT_SUCCESS;
}
