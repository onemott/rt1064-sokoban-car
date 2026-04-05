
#include "My_all_headfile.h"
#include <math.h>
#include <string.h>

#define PI 3.1415926535f
#define EKF_MAX_STATE_VALUE  1e6f

// EKF 线程相关定义
#define EKF_THREAD_STACK_SIZE 8192
#define EKF_THREAD_PRIORITY   8
#define EKF_MQ_MAX_MSGS       32

typedef enum {
    EKF_MSG_INIT,
    EKF_MSG_PREDICT,
    EKF_MSG_ENCODER,
    EKF_MSG_IMU,
    EKF_MSG_OPTICAL_FLOW,
    EKF_MSG_VISION
} EKF_MsgType_t;

typedef struct {
    EKF_MsgType_t type;
    float v1, v2, v3, R;
    EKF_t *ekf;
} EKF_Msg_t;

static rt_mq_t ekf_mq = RT_NULL;
static rt_thread_t ekf_thread = RT_NULL;

static uint32_t last_predict_tick = 0;

static bool ekf_check_state_valid(EKF_t *ekf) {
    const char* state_names[] = {"X", "Y", "THETA", "VX", "VY", "OMEGA"};
    for (uint8_t i = 0; i < 6; i++) {
        float val = ekf->x.data[i][0];
        if (isnan(val) || isinf(val) || fabsf(val) > EKF_MAX_STATE_VALUE) {
            rt_kprintf("[EKF] Invalid state at index %d (%s): %d\n", i, state_names[i], (int)val);
            return false;
        }
        // 检查协方差矩阵对角线
        if (isnan(ekf->P.data[i][i]) || isinf(ekf->P.data[i][i])) {
            rt_kprintf("[EKF] Invalid covariance P at %d\n", i);
            return false;
        }
    }
    return true;
}

void ekf_safe_reset(EKF_t *ekf) {
    static uint32_t ekf_reset_count = 0;
    ekf_reset_count++;
    rt_kprintf("[EKF] Warning: State invalid, resetting EKF (count: %u)\n", ekf_reset_count);
    // 使用当前角度的安全值重置，而不是 0
    ekf_init(ekf, 0, 0, current_angle * DEGREE_TO_RAD);
}

void ekf_init_async(EKF_t *ekf, float x0, float y0, float theta0) {
    if (ekf_mq == RT_NULL) {
        ekf_init(ekf, x0, y0, theta0);
        return;
    }
    EKF_Msg_t msg = {EKF_MSG_INIT, x0, y0, theta0, 0, ekf};
    rt_mq_send(ekf_mq, &msg, sizeof(EKF_Msg_t));
}

void ekf_start_angle_integration(float initial_angle_rad) {
    ekf_init(&global_ekf, 0, 0, initial_angle_rad);
    rt_kprintf("[EKF] Started angle integration with initial angle: %d deg\n", 
                (int)(initial_angle_rad * RAD_TO_DEGREE));
}

void ekf_init(EKF_t *ekf, float x0, float y0, float theta0) {
    matrix_init(&ekf->x, 6, 1);
    ekf->x.data[EKF_X][0]     = x0;
    ekf->x.data[EKF_Y][0]     = y0;
    ekf->x.data[EKF_THETA][0] = theta0;
    ekf->x.data[EKF_VX][0]    = 0;
    ekf->x.data[EKF_VY][0]    = 0;
    ekf->x.data[EKF_OMEGA][0] = 0;

    matrix_init(&ekf->P, 6, 6);
    matrix_identity(&ekf->P);

    matrix_init(&ekf->Q, 6, 6);
    matrix_identity(&ekf->Q);
    ekf->Q.data[0][0] = 0.01f;
    ekf->Q.data[1][1] = 0.01f;
    ekf->Q.data[2][2] = 0.01f;
    ekf->Q.data[3][3] = 0.1f;
    ekf->Q.data[4][4] = 0.1f;
    ekf->Q.data[5][5] = 0.1f;

    last_predict_tick = rt_tick_get();
}

// 内部计算函数
static void _ekf_predict_internal(EKF_t *ekf, float dt) {
    if (dt <= 0 || dt > 1.0f) return; // 忽略异常的 dt
    
    if (!ekf_check_state_valid(ekf)) {
        ekf_safe_reset(ekf);
        return;
    }
    
    float theta = ekf->x.data[EKF_THETA][0];
    float v_fwd = ekf->x.data[EKF_VX][0];
    float v_left = ekf->x.data[EKF_VY][0];
    float omega = ekf->x.data[EKF_OMEGA][0];

    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);

    ekf->x.data[EKF_X][0] += (v_fwd * sin_theta + v_left * cos_theta) * dt;
    ekf->x.data[EKF_Y][0] += (v_fwd * cos_theta - v_left * sin_theta) * dt;
    ekf->x.data[EKF_THETA][0] += omega * dt;
    
    while (ekf->x.data[EKF_THETA][0] > PI) ekf->x.data[EKF_THETA][0] -= 2.0f * PI;
    while (ekf->x.data[EKF_THETA][0] < -PI) ekf->x.data[EKF_THETA][0] += 2.0f * PI;

    Matrix F;
    matrix_init(&F, 6, 6);
    matrix_identity(&F);
    F.data[0][EKF_THETA] = (v_fwd * cos_theta - v_left * sin_theta) * dt;
    F.data[0][EKF_VX] = sin_theta * dt;
    F.data[0][EKF_VY] = cos_theta * dt;
    F.data[1][EKF_THETA] = (-v_fwd * sin_theta - v_left * cos_theta) * dt;
    F.data[1][EKF_VX] = cos_theta * dt;
    F.data[1][EKF_VY] = -sin_theta * dt;
    F.data[2][EKF_OMEGA] = dt;

    Matrix FT, P_F, P_new, Q_dt;
    matrix_transpose(&F, &FT);
    matrix_mul(&F, &ekf->P, &P_F);
    matrix_mul(&P_F, &FT, &P_new);
    
    // 过程噪声 Q 应当与 dt 成正比，防止协方差在高速循环中爆炸
    matrix_init(&Q_dt, 6, 6);
    memcpy(&Q_dt, &ekf->Q, sizeof(Matrix));
    matrix_mul_scalar(&Q_dt, dt);
    
    matrix_add(&P_new, &Q_dt, &ekf->P);
}

static void _ekf_update_internal(EKF_t *ekf, const Matrix *z, const Matrix *H, const Matrix *R, float gating_threshold) {
    if (!ekf_check_state_valid(ekf)) {
        ekf_safe_reset(ekf);
        return;
    }
    
    Matrix H_x, y;
    matrix_mul(H, &ekf->x, &H_x);
    matrix_sub(z, &H_x, &y);

    Matrix HT, P_HT, S, S_inv;
    matrix_transpose(H, &HT);
    matrix_mul(H, &ekf->P, &P_HT);
    matrix_mul(&P_HT, &HT, &S);
    matrix_add(&S, R, &S);
    
    if (!matrix_inverse(&S, &S_inv)) {
        rt_kprintf("[EKF] Matrix inverse failed in update\n");
        return;
    }

    // 残差检查 (Gating)
    // d2 = y^T * S_inv * y
    Matrix yT, yT_Sinv;
    matrix_transpose(&y, &yT);
    matrix_mul(&yT, &S_inv, &yT_Sinv);
    
    float d2 = 0;
    for (uint8_t i = 0; i < y.rows; i++) {
        d2 += yT_Sinv.data[0][i] * y.data[i][0];
    }

    if (gating_threshold > 0 && (isnan(d2) || d2 > gating_threshold)) {
        // rt_kprintf("[EKF] Gating rejected measurement (d2: %d, threshold: %d)\n", (int)d2, (int)gating_threshold);
        return;
    }

    Matrix K;
    matrix_mul(&P_HT, &S_inv, &K);

    Matrix K_y;
    matrix_mul(&K, &y, &K_y);
    matrix_add(&ekf->x, &K_y, &ekf->x);

    Matrix I, KH, I_KH, P_new;
    matrix_init(&I, 6, 6);
    matrix_identity(&I);
    matrix_mul(&K, H, &KH);
    matrix_sub(&I, &KH, &I_KH);
    matrix_mul(&I_KH, &ekf->P, &P_new);
    
    // 强制保持 P 矩阵对称并限制对角线元素（防止数值发散）
    for (uint8_t i = 0; i < 6; i++) {
        for (uint8_t j = i; j < 6; j++) {
            float val = (P_new.data[i][j] + P_new.data[j][i]) * 0.5f;
            ekf->P.data[i][j] = val;
            ekf->P.data[j][i] = val;
        }
        if (ekf->P.data[i][i] < 1e-6f) ekf->P.data[i][i] = 1e-6f;
    }
    
    if (!ekf_check_state_valid(ekf)) {
        ekf_safe_reset(ekf);
    }
}

static void ekf_thread_entry(void *parameter) {
    EKF_Msg_t msg;
    while (1) {
        if (rt_mq_recv(ekf_mq, &msg, sizeof(EKF_Msg_t), RT_WAITING_FOREVER) == RT_EOK) {
            if (msg.ekf == RT_NULL) continue;

            // 传感器输入合法性校验
            if (msg.type != EKF_MSG_PREDICT && msg.type != EKF_MSG_INIT) {
                if (isnan(msg.v1) || isinf(msg.v1) || isnan(msg.v2) || isinf(msg.v2) || isnan(msg.v3) || isinf(msg.v3)) {
                    rt_kprintf("[EKF] Warning: Sensor input contains NaN/Inf (Type: %d)\n", msg.type);
                    continue;
                }
            }

            switch (msg.type) {
                case EKF_MSG_INIT:
                    ekf_init(msg.ekf, msg.v1, msg.v2, msg.v3);
                    break;
                case EKF_MSG_PREDICT:
                    _ekf_predict_internal(msg.ekf, msg.v1);
                    break;
                case EKF_MSG_ENCODER: {
                    Matrix z, H, R;
                    matrix_init(&z, 3, 1);
                    z.data[0][0] = msg.v1; z.data[1][0] = msg.v2; z.data[2][0] = msg.v3;
                    matrix_init(&H, 3, 6);
                    H.data[0][EKF_VX] = 1.0f; H.data[1][EKF_VY] = 1.0f; H.data[2][EKF_OMEGA] = 1.0f;
                    matrix_init(&R, 3, 3);
                    matrix_identity(&R); matrix_mul_scalar(&R, msg.R);
                    _ekf_update_internal(msg.ekf, &z, &H, &R, 12.0f);
                    break;
                }
                case EKF_MSG_IMU: {
                    Matrix z, H, R;
                    matrix_init(&z, 1, 1); z.data[0][0] = msg.v1;
                    matrix_init(&H, 1, 6); H.data[0][EKF_OMEGA] = 1.0f;
                    matrix_init(&R, 1, 1); R.data[0][0] = msg.R;
                    _ekf_update_internal(msg.ekf, &z, &H, &R, 6.0f);
                    break;
                }
                case EKF_MSG_OPTICAL_FLOW: {
                    Matrix z, H, R;
                    matrix_init(&z, 2, 1); z.data[0][0] = msg.v1; z.data[1][0] = msg.v2;
                    matrix_init(&H, 2, 6); H.data[0][EKF_VX] = 1.0f; H.data[1][EKF_VY] = 1.0f;
                    matrix_init(&R, 2, 2);
                    matrix_identity(&R); matrix_mul_scalar(&R, msg.R);
                    _ekf_update_internal(msg.ekf, &z, &H, &R, 9.0f);
                    break;
                }
                case EKF_MSG_VISION: {
                    Matrix z, H, R;
                    matrix_init(&z, 2, 1); z.data[0][0] = msg.v1; z.data[1][0] = msg.v2;
                    matrix_init(&H, 2, 6); H.data[0][EKF_X] = 1.0f; H.data[1][EKF_Y] = 1.0f;
                    matrix_init(&R, 2, 2);
                    matrix_identity(&R); matrix_mul_scalar(&R, msg.R);
                    _ekf_update_internal(msg.ekf, &z, &H, &R, 9.0f);
                    break;
                }
            }
        }
    }
}

void ekf_thread_start(void) {
    // EKF 线程已禁用，以确保系统稳定性
    rt_kprintf("[EKF] EKF thread disabled for stability. Using simple odometry.\n");
    return;
}

void ekf_predict(EKF_t *ekf, float dt) {
    if (ekf_mq == RT_NULL) return;
    EKF_Msg_t msg = {EKF_MSG_PREDICT, dt, 0, 0, 0, ekf};
    rt_mq_send(ekf_mq, &msg, sizeof(EKF_Msg_t));
}

void ekf_step_predict(EKF_t *ekf) {
    uint32_t current_tick = rt_tick_get();
    float dt = (float)(current_tick - last_predict_tick) * 0.001f;
    if (dt > 0.0001f) {
        ekf_predict(ekf, dt);
        last_predict_tick = current_tick;
    }
}

void ekf_update_encoder(EKF_t *ekf, float vx, float vy, float omega, float R_val) {
    if (ekf_mq == RT_NULL) return;
    EKF_Msg_t msg = {EKF_MSG_ENCODER, vx, vy, omega, R_val, ekf};
    rt_mq_send(ekf_mq, &msg, sizeof(EKF_Msg_t));
}

void ekf_update_imu(EKF_t *ekf, float omega, float R_val) {
    if (ekf_mq == RT_NULL) return;
    EKF_Msg_t msg = {EKF_MSG_IMU, omega, 0, 0, R_val, ekf};
    rt_mq_send(ekf_mq, &msg, sizeof(EKF_Msg_t));
}

void ekf_update_optical_flow(EKF_t *ekf, float vx, float vy, float R_val) {
    if (ekf_mq == RT_NULL) return;
    EKF_Msg_t msg = {EKF_MSG_OPTICAL_FLOW, vx, vy, 0, R_val, ekf};
    rt_mq_send(ekf_mq, &msg, sizeof(EKF_Msg_t));
}

void ekf_update_vision(EKF_t *ekf, float x, float y, float R_val) {
    if (ekf_mq == RT_NULL) return;
    EKF_Msg_t msg = {EKF_MSG_VISION, x, y, 0, R_val, ekf};
    rt_mq_send(ekf_mq, &msg, sizeof(EKF_Msg_t));
}

void ekf_adapt_process_noise(EKF_t *ekf, float speed_factor) {
    float base_q = 0.01f;
    float vel_q = 0.1f * speed_factor;
    ekf->Q.data[0][0] = base_q * speed_factor;
    ekf->Q.data[1][1] = base_q * speed_factor;
    ekf->Q.data[2][2] = base_q * 0.5f;
    ekf->Q.data[3][3] = vel_q;
    ekf->Q.data[4][4] = vel_q;
    ekf->Q.data[5][5] = vel_q * 0.5f;
}

float ekf_get_x(EKF_t *ekf) { return ekf->x.data[EKF_X][0]; }
float ekf_get_y(EKF_t *ekf) { return ekf->x.data[EKF_Y][0]; }
float ekf_get_theta(EKF_t *ekf) { return ekf->x.data[EKF_THETA][0]; }
