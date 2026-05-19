#include "simple_kf.h"
#include <math.h>
#include <string.h>

#define DEG2RAD (3.14159265f / 180.0f)
#define RAD2DEG (180.0f / 3.14159265f)
#define KF_MAX_STATE (1e6f)
#define KF_MIN_P (1e-6f)
#define KF_MAX_P (1e6f)

static int simple_kf_check_valid(const SimpleKF_t *kf)
{
    if (!kf || !kf->initialized) {
        return 0;
    }
    if (isnan(kf->x) || isnan(kf->y) || isnan(kf->theta)) {
        return 0;
    }
    if (isinf(kf->x) || isinf(kf->y) || isinf(kf->theta)) {
        return 0;
    }
    if (fabsf(kf->x) > KF_MAX_STATE || fabsf(kf->y) > KF_MAX_STATE || fabsf(kf->theta) > KF_MAX_STATE * RAD2DEG) {
        return 0;
    }
    for (int i = 0; i < 3; i++) {
        if (isnan(kf->P[i][i]) || isinf(kf->P[i][i])) {
            return 0;
        }
    }
    return 1;
}

static void simple_kf_normalize_angle(float *theta_deg)
{
    while (*theta_deg > 180.0f) *theta_deg -= 360.0f;
    while (*theta_deg <= -180.0f) *theta_deg += 360.0f;
}

void simple_kf_init(SimpleKF_t *kf, float x0_cm, float y0_cm, float theta0_deg)
{
    if (!kf) return;

    memset(kf, 0, sizeof(SimpleKF_t));

    kf->x = x0_cm;
    kf->y = y0_cm;
    kf->theta = theta0_deg;
    simple_kf_normalize_angle(&kf->theta);

    kf->P[0][0] = 1.0f;
    kf->P[1][1] = 1.0f;
    kf->P[2][2] = 5.0f;

    // 连续时间过程噪声强度，predict 中 Q_k = Q_diag * dt
    // 量纲：Q_diag[0:1] = cm²/s, Q_diag[2] = deg²/s
    kf->Q_diag[0] = 0.5f;
    kf->Q_diag[1] = 0.5f;
    kf->Q_diag[2] = 2.0f;

    // 从动轮编码器量测噪声方差（每步，cm²）
    kf->R_follower_diag[0] = 0.25f;
    kf->R_follower_diag[1] = 0.25f;

    kf->initialized = 1;
    kf->last_predict_tick_ms = 0;
}

void simple_kf_reset(SimpleKF_t *kf, float x_cm, float y_cm, float theta_deg)
{
    if (!kf) return;
    simple_kf_init(kf, x_cm, y_cm, theta_deg);
}

void simple_kf_predict(SimpleKF_t *kf,
                       float vx_body_cmps, float vy_body_cmps, float omega_degps,
                       float dt_s)
{
    if (!simple_kf_check_valid(kf)) return;
    if (dt_s <= 0.0f || dt_s > 1.0f) return;

    float theta_rad = kf->theta * DEG2RAD;
    float cos_t = cosf(theta_rad);
    float sin_t = sinf(theta_rad);

    // 速度变换对齐项目约定：V_X = v_fwd*cosθ - v_left*sinθ, V_Y = -v_fwd*sinθ - v_left*cosθ
    float vx_global = vx_body_cmps * cos_t - vy_body_cmps * sin_t;
    float vy_global = -vx_body_cmps * sin_t - vy_body_cmps * cos_t;

    kf->x += vx_global * dt_s;
    kf->y += vy_global * dt_s;
    kf->theta += omega_degps * dt_s;
    simple_kf_normalize_angle(&kf->theta);

    float F[3][3] = {
        {1.0f, 0.0f, (-vx_body_cmps * sin_t - vy_body_cmps * cos_t) * dt_s * DEG2RAD},
        {0.0f, 1.0f, (-vx_body_cmps * cos_t + vy_body_cmps * sin_t) * dt_s * DEG2RAD},
        {0.0f, 0.0f, 1.0f}
    };

    float P_new[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            P_new[i][j] = 0.0f;
            for (int k = 0; k < 3; k++) {
                P_new[i][j] += F[i][k] * kf->P[k][j];
            }
        }
    }

    float P_fp[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            P_fp[i][j] = 0.0f;
            for (int k = 0; k < 3; k++) {
                P_fp[i][j] += P_new[i][k] * F[j][k];
            }
        }
    }

    // Q_k = Q_c * dt，连续时间噪声强度离散化
    for (int i = 0; i < 3; i++) {
        P_fp[i][i] += kf->Q_diag[i] * dt_s;
    }

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            kf->P[i][j] = P_fp[i][j];
        }
    }

    for (int i = 0; i < 3; i++) {
        if (kf->P[i][i] < KF_MIN_P) kf->P[i][i] = KF_MIN_P;
        if (kf->P[i][i] > KF_MAX_P) kf->P[i][i] = KF_MAX_P;
    }
}

void simple_kf_update_follower(SimpleKF_t *kf,
                               float meas_fwd_cm, float meas_left_cm)
{
    if (!simple_kf_check_valid(kf)) return;

    float theta_rad = kf->theta * DEG2RAD;
    float cos_t = cosf(theta_rad);
    float sin_t = sinf(theta_rad);

    // 测量预测对齐项目约定
    float pred_fwd = kf->x * cos_t - kf->y * sin_t;
    float pred_left = -kf->x * sin_t - kf->y * cos_t;

    float y_resid[2] = {meas_fwd_cm - pred_fwd, meas_left_cm - pred_left};

    float H[2][3] = {
        {cos_t, -sin_t, (-kf->x * sin_t - kf->y * cos_t) * DEG2RAD},
        {-sin_t, -cos_t, (-kf->x * cos_t + kf->y * sin_t) * DEG2RAD}
    };

    // S = H * P * H^T + R
    float S[2][2] = {{0}};
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            for (int k = 0; k < 3; k++) {
                for (int l = 0; l < 3; l++) {
                    S[i][j] += H[i][k] * kf->P[k][l] * H[j][l];
                }
            }
        }
    }
    S[0][0] += kf->R_follower_diag[0];
    S[1][1] += kf->R_follower_diag[1];

    float det_S = S[0][0] * S[1][1] - S[0][1] * S[1][0];
    if (fabsf(det_S) < 1e-8f) return;

    float S_inv[2][2];
    S_inv[0][0] =  S[1][1] / det_S;
    S_inv[0][1] = -S[0][1] / det_S;
    S_inv[1][0] = -S[1][0] / det_S;
    S_inv[1][1] =  S[0][0] / det_S;

    float d2 = y_resid[0] * (S_inv[0][0] * y_resid[0] + S_inv[0][1] * y_resid[1]) +
               y_resid[1] * (S_inv[1][0] * y_resid[0] + S_inv[1][1] * y_resid[1]);
    if (d2 > 5.99f) {
        return;
    }

    // PHt = P * H^T
    float PHt[3][2] = {{0}};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 2; j++) {
            for (int k = 0; k < 3; k++) {
                PHt[i][j] += kf->P[i][k] * H[j][k];
            }
        }
    }

    float K[3][2];
    for (int i = 0; i < 3; i++) {
        K[i][0] = PHt[i][0] * S_inv[0][0] + PHt[i][1] * S_inv[1][0];
        K[i][1] = PHt[i][0] * S_inv[0][1] + PHt[i][1] * S_inv[1][1];
    }

    kf->x += K[0][0] * y_resid[0] + K[0][1] * y_resid[1];
    kf->y += K[1][0] * y_resid[0] + K[1][1] * y_resid[1];
    kf->theta += K[2][0] * y_resid[0] + K[2][1] * y_resid[1];
    simple_kf_normalize_angle(&kf->theta);

    // I_KH = I - K * H
    float I_KH[3][3] = {{0}};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            I_KH[i][j] = -(K[i][0] * H[0][j] + K[i][1] * H[1][j]);
        }
        I_KH[i][i] += 1.0f;
    }

    float P_new[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            P_new[i][j] = 0.0f;
            for (int k = 0; k < 3; k++) {
                P_new[i][j] += I_KH[i][k] * kf->P[k][j];
            }
        }
    }

    for (int i = 0; i < 3; i++) {
        for (int j = i; j < 3; j++) {
            float val = (P_new[i][j] + P_new[j][i]) * 0.5f;
            kf->P[i][j] = val;
            kf->P[j][i] = val;
        }
        if (kf->P[i][i] < KF_MIN_P) kf->P[i][i] = KF_MIN_P;
        if (kf->P[i][i] > KF_MAX_P) kf->P[i][i] = KF_MAX_P;
    }
}

float simple_kf_get_x(const SimpleKF_t *kf)
{
    return kf ? kf->x : 0.0f;
}

float simple_kf_get_y(const SimpleKF_t *kf)
{
    return kf ? kf->y : 0.0f;
}

float simple_kf_get_theta_deg(const SimpleKF_t *kf)
{
    return kf ? kf->theta : 0.0f;
}

uint8_t simple_kf_is_initialized(const SimpleKF_t *kf)
{
    return kf ? kf->initialized : 0;
}
