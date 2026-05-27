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

    // 过程噪声强度（cm²/s）。主动轮运动模型存在系统性偏置（实测侧向~4%、前进~2%），
    // 提高 Q 使稳态卡尔曼增益偏向从动轮量测，让 KF 更信任精度更高的从动轮编码器。
    // 稳态分析（dt=0.02s, R=0.25）：
    //   Q=10  → K_x≈0.58 (原)    Q=40  → K_x≈0.80 (现)  信任度 +22pp
    //   Q=5   → K_y≈0.46 (原)    Q=30  → K_y≈0.76 (现)  信任度 +30pp
    // 目标：编码器权重从 ~50% 提升到 ~80%，消除长途 MOVE 的滑移累积偏差。
    kf->Q_diag[0] = 40.0f;  // X 轴（侧向运动，偏置较大）
    kf->Q_diag[1] = 30.0f;  // Y 轴（前进运动，偏置较小）

    // 从动轮编码器量测噪声方差（cm²）。从动轮直接接触地面、1024脉冲/圈，精度高。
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

    // 坐标系：X=侧向(left), Y=前进(fwd)，与 observer_integrate_xy 对齐
    kf->x += (vx_body_cmps * sin_t + vy_body_cmps * cos_t) * dt_s;
    kf->y += (vx_body_cmps * cos_t - vy_body_cmps * sin_t) * dt_s;

    // F = I（θ 不是状态量，速度变换的 θ 由陀螺仪外部给定）
    // P = F * P * F^T + Q*dt = P + Q*dt
    kf->P[0][0] += kf->Q_diag[0] * dt_s;
    kf->P[1][1] += kf->Q_diag[1] * dt_s;

    if (kf->P[0][0] < KF_MIN_P) kf->P[0][0] = KF_MIN_P;
    if (kf->P[1][1] < KF_MIN_P) kf->P[1][1] = KF_MIN_P;
    if (kf->P[0][0] > KF_MAX_P) kf->P[0][0] = KF_MAX_P;
    if (kf->P[1][1] > KF_MAX_P) kf->P[1][1] = KF_MAX_P;
}

void simple_kf_update_displacement(SimpleKF_t *kf,
                                    float meas_dx_cm, float meas_dy_cm,
                                    float pred_dx_cm, float pred_dy_cm)
{
    if (!simple_kf_check_valid(kf)) return;

    // 残差 = 编码器位移 - 轮速位移（均为全局坐标，同一时间段内的增量）
    float y_resid[2] = {meas_dx_cm - pred_dx_cm, meas_dy_cm - pred_dy_cm};

    // H = I（位移量测直接对应状态增量）
    // S = P + R
    float S[2][2] = {
        {kf->P[0][0] + kf->R_follower_diag[0], kf->P[0][1]},
        {kf->P[1][0], kf->P[1][1] + kf->R_follower_diag[1]}
    };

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

    // K = P * S_inv（H=I 时 K = P * S^-1 * I^T = P * S^-1）
    float K[2][2];
    for (int i = 0; i < 2; i++) {
        K[i][0] = kf->P[i][0] * S_inv[0][0] + kf->P[i][1] * S_inv[1][0];
        K[i][1] = kf->P[i][0] * S_inv[0][1] + kf->P[i][1] * S_inv[1][1];
    }

    // 状态更新
    kf->x += K[0][0] * y_resid[0] + K[0][1] * y_resid[1];
    kf->y += K[1][0] * y_resid[0] + K[1][1] * y_resid[1];

    // P = (I - K) * P（H=I）
    float P_new[2][2] = {{0}};
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            float KH_ij = (i == 0) ? K[0][j] : K[1][j];
            P_new[i][j] = kf->P[i][j];
            for (int k = 0; k < 2; k++) {
                P_new[i][j] -= K[i][k] * kf->P[k][j];
            }
        }
    }

    // 对称化 + 裁剪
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
