#ifndef SIMPLE_KF_H
#define SIMPLE_KF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;    // cm
    float y;    // cm

    float P[2][2];

    float Q_diag[2];          // 连续时间过程噪声强度（cm²/s）
    float R_follower_diag[2]; // 从动轮编码器量测噪声方差（cm²）

    uint8_t initialized;
} SimpleKF_t;

void simple_kf_init(SimpleKF_t *kf, float x0_cm, float y0_cm);
void simple_kf_reset(SimpleKF_t *kf, float x_cm, float y_cm);

void simple_kf_predict(SimpleKF_t *kf,
                       float vx_body_cmps, float vy_body_cmps,
                       float theta_deg, float dt_s);

void simple_kf_update_displacement(SimpleKF_t *kf,
                                    float meas_dx_cm, float meas_dy_cm,
                                    float pred_dx_cm, float pred_dy_cm);

float simple_kf_get_x(const SimpleKF_t *kf);
float simple_kf_get_y(const SimpleKF_t *kf);

uint8_t simple_kf_is_initialized(const SimpleKF_t *kf);

#ifdef __cplusplus
}
#endif

#endif
