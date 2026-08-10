#ifndef MOTION_S_CURVE_H
#define MOTION_S_CURVE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float v_max;
    float a_acc;
    float a_dec;
    float j_acc;
    float j_dec;
    float v_peak;
    float accel_distance_m;
    float decel_distance_m;
    uint8_t accel_enabled;
    uint8_t decel_enabled;
    uint8_t valid;
} MotionSCurvePlan;

/* Build one distance-indexed plan. Distances passed to this module are metres;
 * min_profile_distance_cm retains the existing MotionProfileConfig unit. */
int motion_s_curve_plan_init(MotionSCurvePlan *plan,
                             float v_max,
                             float a_acc,
                             float a_dec,
                             float j_acc,
                             float j_dec,
                             float min_profile_distance_cm,
                             float total_distance_m);

float motion_s_curve_accel_distance_for_speed(const MotionSCurvePlan *plan,
                                              float speed);

float motion_s_curve_speed_limit(const MotionSCurvePlan *plan,
                                 float traveled_m,
                                 float remain_m);

#ifdef __cplusplus
}
#endif

#endif
