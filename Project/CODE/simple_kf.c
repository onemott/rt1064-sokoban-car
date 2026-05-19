#include "simple_kf.h"
#include <math.h>
#include <string.h>

#define DEG2RAD (3.14159265f / 180.0f)
#define KF_MAX_STATE (1e6f)
#define KF_MIN_P (1e-6f)
#define KF_MAX_P (1e6f)

static int simple_kf_check_valid(const SimpleKF_t *kf)
{
    if (!kf || !kf->initialized) {
        return 0;
    }
    if (isnan(kf->x) || isnan(kf->y)) {
        return 0;
    }
    if (isinf(kf->x) || isinf(kf->y)) {
        return 0;
    }
    if (fabsf(kf->x) > KF_MAX_STATE || fabsf(kf->y) > KF_MAX_STATE) {
        return 0;
    }
    for (int i = 0; i < 2; i++) {
        if (isnan(kf->P[i][i]) || isinf(kf->P[i][i])) {
            return 0;
        }
    }
    return 1;
}

void simple_kf_init(SimpleKF_t *kf, float x0_cm, float y0_cm)
{
    if (!kf) return;

    memset(kf, 0, sizeof(SimpleKF_t));

    kf->x = x0_cm;
    kf->y = y0_cm;

    kf->P[0][0] = 1.0f;
    kf->P[1][1] = 1.0f;

    // 连续时间过程噪声强度，predict 中 Q_k = Q_diag * dt（cm²/s）
    kf->Q_diag[0] = 0.5f;
    kf->Q_diag[1] = 0.5f;

    // 从动轮编码器量测噪声方差（cm²）
    kf->R_follower_diag[0] = 0.25f;
    kf->R_follower_diag[1] = 0.25f;

    kf->initialized = 1;
}

void simple_kf_reset(SimpleKF_t *kf, float x_cm, float y_cm)
{
    if (!kf) return;
    simple_kf_init(kf, x_cm, y_cm);
}

void simple_kf_predict(SimpleKF_t *kf,
                       float vx_body_cmps, float vy_body_cmps,
                       float theta_deg, float dt_s)
{
    if (!simple_kf_check_valid(kf)) return;
    if (dt_s <= 0.0f || dt_s > 1.0f) return;

    float theta_rad = theta_deg * DEG2RAD;
    float cos_t = cosf(theta_rad);
    float sin_t = sinf(theta_rad);

    // 速度变换对齐项目约定：V_X = v_fwd*cosθ - v_left*sinθ, V_Y = -v_fwd*sinθ - v_left*cosθ
    kf->x += (vx_body_cmps * cos_t - vy_body_cmps * sin_t) * dt_s;
    kf->y += (-vx_body_cmps * sin_t - vy_body_cmps * cos_t) * dt_s;

    // F = I（θ 不是状态量，速度变换的 θ 由陀螺仪外部给定）
    // P = F * P * F^T + Q*dt = P + Q*dt
    kf->P[0][0] += kf->Q_diag[0] * dt_s;
    kf->P[1][1] += kf->Q_diag[1] * dt_s;

    if (kf->P[0][0] < KF_MIN_P) kf->P[0][0] = KF_MIN_P;
    if (kf->P[1][1] < KF_MIN_P) kf->P[1][1] = KF_MIN_P;
    if (kf->P[0][0] > KF_MAX_P) kf->P[0][0] = KF_MAX_P;
    if (kf->P[1][1] > KF_MAX_P) kf->P[1][1] = KF_MAX_P;
}

void simple_kf_update_follower(SimpleKF_t *kf,
                               float meas_fwd_cm, float meas_left_cm,
                               float theta_deg)
{
    if (!simple_kf_check_valid(kf)) return;

    float theta_rad = theta_deg * DEG2RAD;
    float cos_t = cosf(theta_rad);
    float sin_t = sinf(theta_rad);

    // 测量预测：从全局坐标 (x, y) 投影到车体前向/左向
    float pred_fwd = kf->x * cos_t - kf->y * sin_t;
    float pred_left = -kf->x * sin_t - kf->y * cos_t;

    float y_resid[2] = {meas_fwd_cm - pred_fwd, meas_left_cm - pred_left};

    // H = ∂(pred_fwd, pred_left) / ∂(x, y)，θ 不是状态量
    float H[2][2] = {
        {cos_t, -sin_t},
        {-sin_t, -cos_t}
    };

    // S = H * P * H^T + R
    float S[2][2] = {{0}};
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            for (int k = 0; k < 2; k++) {
                for (int l = 0; l < 2; l++) {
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

    // 马氏距离异常检测：χ²(2) 95% 门限 = 5.99
    float d2 = y_resid[0] * (S_inv[0][0] * y_resid[0] + S_inv[0][1] * y_resid[1]) +
               y_resid[1] * (S_inv[1][0] * y_resid[0] + S_inv[1][1] * y_resid[1]);
    if (d2 > 5.99f) {
        return;
    }

    // PHt = P * H^T
    float PHt[2][2] = {{0}};
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            for (int k = 0; k < 2; k++) {
                PHt[i][j] += kf->P[i][k] * H[j][k];
            }
        }
    }

    // K = PHt * S_inv
    float K[2][2];
    for (int i = 0; i < 2; i++) {
        K[i][0] = PHt[i][0] * S_inv[0][0] + PHt[i][1] * S_inv[1][0];
        K[i][1] = PHt[i][0] * S_inv[0][1] + PHt[i][1] * S_inv[1][1];
    }

    // 状态更新（仅 x, y）
    kf->x += K[0][0] * y_resid[0] + K[0][1] * y_resid[1];
    kf->y += K[1][0] * y_resid[0] + K[1][1] * y_resid[1];

    // I_KH = I - K * H
    float I_KH[2][2] = {{0}};
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            I_KH[i][j] = -(K[i][0] * H[0][j] + K[i][1] * H[1][j]);
        }
        I_KH[i][i] += 1.0f;
    }

    // P = (I - K*H) * P，然后对称化
    float P_new[2][2];
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            P_new[i][j] = 0.0f;
            for (int k = 0; k < 2; k++) {
                P_new[i][j] += I_KH[i][k] * kf->P[k][j];
            }
        }
    }

    for (int i = 0; i < 2; i++) {
        for (int j = i; j < 2; j++) {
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

uint8_t simple_kf_is_initialized(const SimpleKF_t *kf)
{
    return kf ? kf->initialized : 0;
}
