#include "motion_s_curve.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static int nearly_equal(float lhs, float rhs, float tolerance)
{
    return fabsf(lhs - rhs) <= tolerance;
}

static float accel_distance_at_time(float jerk, float phase_time, float time_s)
{
    if (time_s <= phase_time) {
        return jerk * time_s * time_s * time_s / 6.0f;
    }

    {
        float tail_time = time_s - phase_time;
        float speed_at_mid = 0.5f * jerk * phase_time * phase_time;
        float distance_at_mid = jerk * phase_time * phase_time * phase_time / 6.0f;
        return distance_at_mid + speed_at_mid * tail_time +
               0.5f * jerk * phase_time * tail_time * tail_time -
               jerk * tail_time * tail_time * tail_time / 6.0f;
    }
}

static void test_short_segment_builds_triangular_s_curve(void)
{
    MotionSCurvePlan plan;
    const float total_m = 0.06f;

    assert(motion_s_curve_plan_init(&plan, 2.3f, 2.4f, 1.9f, 2.4f, 1.9f,
                                    0.0f, total_m));
    assert(plan.valid);
    assert(plan.v_peak > 0.0f);
    assert(plan.v_peak < plan.v_max);
    assert(nearly_equal(plan.accel_distance_m + plan.decel_distance_m,
                        total_m, 0.0001f));
    assert(nearly_equal(motion_s_curve_speed_limit(&plan, 0.0f, total_m),
                        0.0f, 0.0001f));
    assert(nearly_equal(motion_s_curve_speed_limit(&plan, total_m, 0.0f),
                        0.0f, 0.0001f));
}

static void test_acceleration_and_deceleration_are_s_shaped(void)
{
    MotionSCurvePlan plan;
    float accel_speed[9];
    float decel_speed[9];
    float accel_delta[8];
    float decel_delta[8];
    int index;

    assert(motion_s_curve_plan_init(&plan, 1.0f, 2.0f, 1.5f, 4.0f, 2.25f,
                                    0.0f, 2.0f));
    assert(plan.accel_distance_m > 0.0f);
    assert(plan.decel_distance_m > 0.0f);

    for (index = 0; index <= 8; ++index) {
        float fraction = (float)index / 8.0f;
        float accel_phase_time = sqrtf(plan.v_peak / plan.j_acc);
        float decel_phase_time = sqrtf(plan.v_peak / plan.j_dec);
        float accel_time = 2.0f * accel_phase_time * fraction;
        float decel_reverse_time = 2.0f * decel_phase_time * (1.0f - fraction);
        float accel_traveled = accel_distance_at_time(
            plan.j_acc, accel_phase_time, accel_time);
        float decel_remain = accel_distance_at_time(
            plan.j_dec, decel_phase_time, decel_reverse_time);

        accel_speed[index] = motion_s_curve_speed_limit(
            &plan, accel_traveled, 2.0f - accel_traveled);
        decel_speed[index] = motion_s_curve_speed_limit(
            &plan, 2.0f - decel_remain, decel_remain);
    }

    for (index = 0; index < 8; ++index) {
        accel_delta[index] = accel_speed[index + 1] - accel_speed[index];
        decel_delta[index] = decel_speed[index] - decel_speed[index + 1];
        assert(accel_delta[index] >= 0.0f);
        assert(decel_delta[index] >= 0.0f);
    }

    assert(accel_delta[0] < accel_delta[3]);
    assert(accel_delta[7] < accel_delta[4]);
    assert(decel_delta[0] < decel_delta[3]);
    assert(decel_delta[7] < decel_delta[4]);
    assert(nearly_equal(accel_speed[8], plan.v_peak, 0.0001f));
    assert(nearly_equal(decel_speed[0], plan.v_peak, 0.0001f));
}

static void test_limits_are_finite_and_bounded_for_general_inputs(void)
{
    static const float max_speeds[] = {0.4f, 1.0f, 2.3f};
    static const float accelerations[] = {0.6f, 1.9f, 3.0f};
    static const float distances[] = {0.01f, 0.06f, 0.40f, 8.0f};
    unsigned int speed_index;
    unsigned int accel_index;
    unsigned int decel_index;
    unsigned int distance_index;

    for (speed_index = 0; speed_index < sizeof(max_speeds) / sizeof(max_speeds[0]);
         ++speed_index) {
        for (accel_index = 0;
             accel_index < sizeof(accelerations) / sizeof(accelerations[0]);
             ++accel_index) {
            for (decel_index = 0;
                 decel_index < sizeof(accelerations) / sizeof(accelerations[0]);
                 ++decel_index) {
                for (distance_index = 0;
                     distance_index < sizeof(distances) / sizeof(distances[0]);
                     ++distance_index) {
                    MotionSCurvePlan plan;
                    int sample;

                    assert(motion_s_curve_plan_init(
                        &plan,
                        max_speeds[speed_index],
                        accelerations[accel_index],
                        accelerations[decel_index],
                        accelerations[accel_index] * accelerations[accel_index] /
                            max_speeds[speed_index],
                        accelerations[decel_index] * accelerations[decel_index] /
                            max_speeds[speed_index],
                        0.0f,
                        distances[distance_index]));

                    for (sample = 0; sample <= 100; ++sample) {
                        float traveled = distances[distance_index] *
                                         (float)sample / 100.0f;
                        float remain = distances[distance_index] - traveled;
                        float limit = motion_s_curve_speed_limit(
                            &plan, traveled, remain);

                        assert(isfinite(limit));
                        assert(limit >= 0.0f);
                        assert(limit <= max_speeds[speed_index] + 0.0001f);
                    }
                }
            }
        }
    }
}

static void test_minimum_profile_distance_preserves_acceleration_bypass(void)
{
    MotionSCurvePlan plan;

    assert(motion_s_curve_plan_init(&plan, 1.0f, 2.0f, 1.5f, 4.0f, 2.25f,
                                    10.0f, 0.06f));
    assert(plan.accel_distance_m == 0.0f);
    assert(motion_s_curve_speed_limit(&plan, 0.0f, 0.06f) > 0.0f);
    assert(motion_s_curve_speed_limit(&plan, 0.0f, 0.06f) <= plan.v_peak);
}

static void test_virtual_start_distance_preserves_initial_speed(void)
{
    MotionSCurvePlan plan;
    float initial_speed = 2.4f * 0.020f;
    float virtual_distance;
    float limit;

    assert(motion_s_curve_plan_init(&plan, 2.3f, 2.4f, 1.9f, 2.4f, 1.9f,
                                    0.0f, 0.40f));
    virtual_distance = motion_s_curve_accel_distance_for_speed(
        &plan, initial_speed);
    limit = motion_s_curve_speed_limit(
        &plan, virtual_distance, 0.40f);

    assert(virtual_distance > 0.0f);
    assert(nearly_equal(limit, initial_speed, 0.0001f));
}

static void test_jerk_is_independently_adjustable(void)
{
    MotionSCurvePlan soft_plan;
    MotionSCurvePlan sharp_plan;
    float soft_limit;
    float sharp_limit;

    assert(motion_s_curve_plan_init(&soft_plan, 1.0f, 2.0f, 1.5f,
                                    1.0f, 0.75f, 0.0f, 2.0f));
    assert(motion_s_curve_plan_init(&sharp_plan, 1.0f, 2.0f, 1.5f,
                                    4.0f, 3.0f, 0.0f, 2.0f));
    assert(nearly_equal(soft_plan.j_acc, 1.0f, 0.0001f));
    assert(nearly_equal(sharp_plan.j_acc, 4.0f, 0.0001f));

    soft_limit = motion_s_curve_speed_limit(&soft_plan, 0.10f, 1.90f);
    sharp_limit = motion_s_curve_speed_limit(&sharp_plan, 0.10f, 1.90f);
    assert(sharp_limit > soft_limit);
}

static void test_high_jerk_keeps_acceleration_limit(void)
{
    MotionSCurvePlan plan;

    assert(motion_s_curve_plan_init(&plan, 2.0f, 1.0f, 1.0f,
                                    100.0f, 100.0f, 0.0f, 10.0f));
    assert(nearly_equal(plan.v_peak, 2.0f, 0.0001f));
    assert(nearly_equal(plan.accel_distance_m, 2.01f, 0.0002f));
    assert(nearly_equal(plan.decel_distance_m, 2.01f, 0.0002f));
}

static void test_invalid_inputs_fail_closed(void)
{
    MotionSCurvePlan plan;

    assert(!motion_s_curve_plan_init(NULL, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
                                     0.0f, 1.0f));
    assert(!motion_s_curve_plan_init(&plan, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f,
                                     0.0f, 1.0f));
    assert(!motion_s_curve_plan_init(&plan, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
                                     0.0f, 0.0f));
    assert(motion_s_curve_speed_limit(NULL, 1.0f, 1.0f) == 0.0f);
}

/* jerk<=0 不再 abort: 启用侧退化为"无 jerk 约束"(近似恒加速度梯形),
 * plan 必须成功且 v_peak 限速仍有限、有界、非负. */
static void test_non_positive_jerk_degrades_to_constant_acceleration(void)
{
    MotionSCurvePlan plan;
    const float a_acc = 2.0f;
    const float a_dec = 1.5f;
    int sample;

    assert(motion_s_curve_plan_init(&plan, 2.0f, a_acc, a_dec, 0.0f, 0.0f,
                                    0.0f, 2.0f));
    assert(plan.valid);
    assert(plan.j_acc > 0.0f);          /* 已被 sanitize 替换为无约束近似 */
    assert(plan.j_dec > 0.0f);
    assert(plan.accel_enabled && plan.decel_enabled);
    assert(nearly_equal(plan.accel_distance_m,
                        plan.v_peak * plan.v_peak / (2.0f * a_acc), 0.01f));
    assert(nearly_equal(plan.decel_distance_m,
                        plan.v_peak * plan.v_peak / (2.0f * a_dec), 0.01f));

    for (sample = 0; sample <= 50; ++sample) {
        float traveled = 2.0f * (float)sample / 50.0f;
        float remain = 2.0f - traveled;
        float limit = motion_s_curve_speed_limit(&plan, traveled, remain);

        assert(isfinite(limit));
        assert(limit >= 0.0f);
        assert(limit <= plan.v_max + 0.0001f);
    }
}

int main(void)
{
    test_short_segment_builds_triangular_s_curve();
    test_acceleration_and_deceleration_are_s_shaped();
    test_limits_are_finite_and_bounded_for_general_inputs();
    test_minimum_profile_distance_preserves_acceleration_bypass();
    test_virtual_start_distance_preserves_initial_speed();
    test_jerk_is_independently_adjustable();
    test_high_jerk_keeps_acceleration_limit();
    test_invalid_inputs_fail_closed();
    test_non_positive_jerk_degrades_to_constant_acceleration();
    puts("motion_s_curve_profile_test: PASS");
    return 0;
}
