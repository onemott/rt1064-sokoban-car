#include "motion_s_curve.h"

#include <math.h>
#include <stddef.h>

#define MOTION_S_CURVE_PEAK_SEARCH_STEPS     (24u)
#define MOTION_S_CURVE_PHASE_SEARCH_STEPS    (18u)
/* jerk 无约束近似因子: 用远短于 5ms 控制周期的 jerk 阶段模拟"瞬间达到峰值加速度",
 * 使 j_acc/j_dec <= 0 或非有限时退化回恒加速度梯形, 而不是整段 MOVE ABORT. */
#define MOTION_S_CURVE_JERK_UNLIMITED_FACTOR (1e6f)

/* Each acceleration side uses equal positive/negative jerk phases around an
 * optional constant-acceleration phase. Independent jerk changes how quickly
 * the existing acceleration limit is reached, without exceeding that limit. */
static int motion_s_curve_is_finite(float value)
{
    return !isnan(value) && !isinf(value);
}

/* 把非法 jerk 兜底成"无约束": 非有限或 <= 0 时用 accel*1e6 构造一个可忽略的
 * jerk 阶段 (jerk_time = 1/1e6 s, 远小于控制周期), 数学上等价恒加速度梯形.
 * 只有启用侧 (accel_enabled/decel_enabled) 才可能走到这里, 故 accel > 0 恒成立. */
static float motion_s_curve_sanitize_jerk(float jerk, float accel)
{
    if (!motion_s_curve_is_finite(jerk) || jerk <= 0.0f) {
        return accel * MOTION_S_CURVE_JERK_UNLIMITED_FACTOR;
    }
    return jerk;
}

static void motion_s_curve_phase_times(float speed,
                                       float acceleration,
                                       float jerk,
                                       float *jerk_time,
                                       float *constant_accel_time)
{
    float jerk_only_speed = acceleration * acceleration / jerk;

    if (speed <= jerk_only_speed) {
        *jerk_time = sqrtf(speed / jerk);
        *constant_accel_time = 0.0f;
    } else {
        *jerk_time = acceleration / jerk;
        *constant_accel_time = speed / acceleration - *jerk_time;
    }
}

static float motion_s_curve_distance_at_time(float jerk,
                                             float jerk_time,
                                             float constant_accel_time,
                                             float time_s)
{
    float acceleration = jerk * jerk_time;

    if (time_s <= jerk_time) {
        return jerk * time_s * time_s * time_s / 6.0f;
    }

    {
        float speed_after_jerk = 0.5f * jerk * jerk_time * jerk_time;
        float distance_after_jerk = jerk * jerk_time * jerk_time * jerk_time / 6.0f;

        if (time_s <= jerk_time + constant_accel_time) {
            float constant_time = time_s - jerk_time;
            return distance_after_jerk + speed_after_jerk * constant_time +
                   0.5f * acceleration * constant_time * constant_time;
        }

        {
            float tail_time = time_s - jerk_time - constant_accel_time;
            float speed_before_tail = speed_after_jerk +
                                      acceleration * constant_accel_time;
            float distance_before_tail = distance_after_jerk +
                                         speed_after_jerk * constant_accel_time +
                                         0.5f * acceleration * constant_accel_time *
                                             constant_accel_time;
            return distance_before_tail + speed_before_tail * tail_time +
               0.5f * acceleration * tail_time * tail_time -
               jerk * tail_time * tail_time * tail_time / 6.0f;
        }
    }
}

static float motion_s_curve_speed_at_time(float jerk,
                                          float jerk_time,
                                          float constant_accel_time,
                                          float time_s)
{
    float acceleration = jerk * jerk_time;

    if (time_s <= jerk_time) {
        return 0.5f * jerk * time_s * time_s;
    }

    {
        float speed_after_jerk = 0.5f * jerk * jerk_time * jerk_time;
        if (time_s <= jerk_time + constant_accel_time) {
            return speed_after_jerk +
                   acceleration * (time_s - jerk_time);
        }

        {
            float tail_time = time_s - jerk_time - constant_accel_time;
            float speed_before_tail = speed_after_jerk +
                                      acceleration * constant_accel_time;
            return speed_before_tail + acceleration * tail_time -
                   0.5f * jerk * tail_time * tail_time;
        }
    }
}

static float motion_s_curve_speed_at_distance(float distance_m,
                                               float acceleration,
                                               float jerk,
                                               float peak_speed)
{
    float jerk_time;
    float constant_accel_time;
    float total_time;
    float total_distance;
    float low_time;
    float high_time;
    unsigned int step;

    if (peak_speed <= 0.0f) {
        return 0.0f;
    }
    if (jerk <= 0.0f) {
        return peak_speed;
    }
    if (distance_m <= 0.0f) {
        return 0.0f;
    }

    motion_s_curve_phase_times(peak_speed, acceleration, jerk,
                               &jerk_time, &constant_accel_time);
    total_time = 2.0f * jerk_time + constant_accel_time;
    total_distance = 0.5f * peak_speed * total_time;
    if (distance_m >= total_distance) {
        return peak_speed;
    }

    /* Distance is monotonic within an acceleration side, so a bounded binary
     * search provides a deterministic distance-to-speed inverse on the MCU. */
    low_time = 0.0f;
    high_time = total_time;
    for (step = 0; step < MOTION_S_CURVE_PHASE_SEARCH_STEPS; ++step) {
        float mid_time = 0.5f * (low_time + high_time);
        if (motion_s_curve_distance_at_time(
                jerk, jerk_time, constant_accel_time, mid_time) < distance_m) {
            low_time = mid_time;
        } else {
            high_time = mid_time;
        }
    }

    return motion_s_curve_speed_at_time(
        jerk, jerk_time, constant_accel_time,
        0.5f * (low_time + high_time));
}

static float motion_s_curve_accel_distance(float speed,
                                           float acceleration,
                                           float jerk)
{
    float jerk_time;
    float constant_accel_time;

    if (speed <= 0.0f || acceleration <= 0.0f || jerk <= 0.0f) {
        return 0.0f;
    }
    motion_s_curve_phase_times(speed, acceleration, jerk,
                               &jerk_time, &constant_accel_time);
    return 0.5f * speed * (2.0f * jerk_time + constant_accel_time);
}

static float motion_s_curve_required_distance(float peak_speed,
                                              float acceleration_acc,
                                              float jerk_acc,
                                              float acceleration_dec,
                                              float jerk_dec)
{
    return motion_s_curve_accel_distance(
               peak_speed, acceleration_acc, jerk_acc) +
           motion_s_curve_accel_distance(
               peak_speed, acceleration_dec, jerk_dec);
}

int motion_s_curve_plan_init(MotionSCurvePlan *plan,
                             float v_max,
                             float a_acc,
                             float a_dec,
                             float j_acc,
                             float j_dec,
                             float min_profile_distance_cm,
                             float total_distance_m)
{
    float low_speed;
    float high_speed;
    unsigned int step;

    if (plan == NULL) {
        return 0;
    }

    plan->v_max = 0.0f;
    plan->a_acc = 0.0f;
    plan->a_dec = 0.0f;
    plan->j_acc = 0.0f;
    plan->j_dec = 0.0f;
    plan->v_peak = 0.0f;
    plan->accel_distance_m = 0.0f;
    plan->decel_distance_m = 0.0f;
    plan->accel_enabled = 0u;
    plan->decel_enabled = 0u;
    plan->valid = 0u;

    /* j_acc/j_dec 不在此硬性拦截: 非有限或 <= 0 在启用侧由 sanitize_jerk 兜底
     * 退化为恒加速度, 避免 PWA 误写 0/NaN 导致整段运动 ABORT. */
    if (!motion_s_curve_is_finite(v_max) || v_max <= 0.0f ||
        !motion_s_curve_is_finite(a_acc) ||
        !motion_s_curve_is_finite(a_dec) ||
        !motion_s_curve_is_finite(min_profile_distance_cm) ||
        !motion_s_curve_is_finite(total_distance_m) || total_distance_m <= 0.0f) {
        return 0;
    }

    plan->v_max = v_max;
    plan->a_acc = a_acc;
    plan->a_dec = a_dec;
    plan->accel_enabled = (a_acc > 0.0f &&
                           total_distance_m * 100.0f >= min_profile_distance_cm)
                              ? 1u
                              : 0u;
    plan->decel_enabled = (a_dec > 0.0f) ? 1u : 0u;
    if (plan->accel_enabled) {
        plan->j_acc = motion_s_curve_sanitize_jerk(j_acc, a_acc);
    }
    if (plan->decel_enabled) {
        plan->j_dec = motion_s_curve_sanitize_jerk(j_dec, a_dec);
    }

    if (motion_s_curve_required_distance(
            v_max, plan->a_acc, plan->j_acc, plan->a_dec, plan->j_dec) <=
        total_distance_m) {
        plan->v_peak = v_max;
    } else {
        low_speed = 0.0f;
        high_speed = v_max;
        for (step = 0; step < MOTION_S_CURVE_PEAK_SEARCH_STEPS; ++step) {
            float mid_speed = 0.5f * (low_speed + high_speed);
            if (motion_s_curve_required_distance(
                    mid_speed, plan->a_acc, plan->j_acc,
                    plan->a_dec, plan->j_dec) < total_distance_m) {
                low_speed = mid_speed;
            } else {
                high_speed = mid_speed;
            }
        }
        plan->v_peak = 0.5f * (low_speed + high_speed);
    }

    plan->accel_distance_m = motion_s_curve_accel_distance(
        plan->v_peak, plan->a_acc, plan->j_acc);
    plan->decel_distance_m = motion_s_curve_accel_distance(
        plan->v_peak, plan->a_dec, plan->j_dec);
    plan->valid = 1u;
    return 1;
}

float motion_s_curve_accel_distance_for_speed(const MotionSCurvePlan *plan,
                                              float speed)
{
    float jerk_time;
    float constant_accel_time;
    float acceleration;
    float speed_after_jerk;
    float speed_before_tail;
    float time_s;

    if (plan == NULL || !plan->valid || !plan->accel_enabled ||
        speed <= 0.0f || !motion_s_curve_is_finite(speed)) {
        return 0.0f;
    }
    if (speed >= plan->v_peak) {
        return plan->accel_distance_m;
    }

    motion_s_curve_phase_times(plan->v_peak, plan->a_acc, plan->j_acc,
                               &jerk_time, &constant_accel_time);
    acceleration = plan->j_acc * jerk_time;
    speed_after_jerk = 0.5f * plan->j_acc * jerk_time * jerk_time;
    speed_before_tail = speed_after_jerk +
                        acceleration * constant_accel_time;

    if (speed <= speed_after_jerk) {
        time_s = sqrtf(2.0f * speed / plan->j_acc);
        return plan->j_acc * time_s * time_s * time_s / 6.0f;
    }
    if (speed <= speed_before_tail) {
        time_s = (speed - speed_after_jerk) / acceleration;
        return motion_s_curve_distance_at_time(
            plan->j_acc, jerk_time, constant_accel_time,
            jerk_time + time_s);
    }

    time_s = sqrtf(2.0f * (plan->v_peak - speed) / plan->j_acc);
    return plan->accel_distance_m -
           (plan->v_peak * time_s -
            plan->j_acc * time_s * time_s * time_s / 6.0f);
}

float motion_s_curve_speed_limit(const MotionSCurvePlan *plan,
                                 float traveled_m,
                                 float remain_m)
{
    float limit;

    if (plan == NULL || !plan->valid || remain_m <= 0.0f ||
        !motion_s_curve_is_finite(traveled_m) ||
        !motion_s_curve_is_finite(remain_m)) {
        return 0.0f;
    }

    limit = plan->v_peak;
    if (plan->accel_enabled) {
        float accel_limit = motion_s_curve_speed_at_distance(
            traveled_m, plan->a_acc, plan->j_acc, plan->v_peak);
        if (accel_limit < limit) {
            limit = accel_limit;
        }
    }
    if (plan->decel_enabled) {
        float decel_limit = motion_s_curve_speed_at_distance(
            remain_m, plan->a_dec, plan->j_dec, plan->v_peak);
        if (decel_limit < limit) {
            limit = decel_limit;
        }
    }

    if (limit < 0.0f) {
        return 0.0f;
    }
    if (limit > plan->v_max) {
        return plan->v_max;
    }
    return limit;
}
