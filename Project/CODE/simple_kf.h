#ifndef SIMPLE_KF_H
#define SIMPLE_KF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float theta;

    float P[3][3];

    float Q_diag[3];
    float R_follower_diag[2];

    uint8_t initialized;
    uint32_t last_predict_tick_ms;
} SimpleKF_t;

void simple_kf_init(SimpleKF_t *kf, float x0_cm, float y0_cm, float theta0_deg);
void simple_kf_reset(SimpleKF_t *kf, float x_cm, float y_cm, float theta_deg);

void simple_kf_predict(SimpleKF_t *kf,
                       float vx_body_cmps, float vy_body_cmps, float omega_degps,
                       float dt_s);

void simple_kf_update_follower(SimpleKF_t *kf,
                               float meas_fwd_cm, float meas_left_cm);

float simple_kf_get_x(const SimpleKF_t *kf);
float simple_kf_get_y(const SimpleKF_t *kf);
float simple_kf_get_theta_deg(const SimpleKF_t *kf);

uint8_t simple_kf_is_initialized(const SimpleKF_t *kf);

#ifdef __cplusplus
}
#endif

#endif
