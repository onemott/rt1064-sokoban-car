#ifndef EKF_POSITIONING_H
#define EKF_POSITIONING_H

#include "matrix_math.h"

#ifdef __cplusplus
extern "C" {
#endif

// EKF State Vector indices
#define EKF_X       0
#define EKF_Y       1
#define EKF_THETA   2
#define EKF_VX      3
#define EKF_VY      4
#define EKF_OMEGA   5

typedef struct {
    Matrix x; // State vector [x, y, theta, vx, vy, omega]
    Matrix P; // State covariance matrix
    Matrix Q; // Process noise covariance
} EKF_t;

void ekf_init(EKF_t *ekf, float x0, float y0, float theta0);
void ekf_init_async(EKF_t *ekf, float x0, float y0, float theta0); // 线程安全初始化
void ekf_predict(EKF_t *ekf, float dt);
void ekf_step_predict(EKF_t *ekf); // Predict using auto-calculated dt

// Measurement updates
void ekf_update_encoder(EKF_t *ekf, float vx, float vy, float omega, float R_val);
void ekf_update_imu(EKF_t *ekf, float omega, float R_val);
void ekf_update_optical_flow(EKF_t *ekf, float vx, float vy, float R_val);
void ekf_update_vision(EKF_t *ekf, float x, float y, float R_val);
void ekf_adapt_process_noise(EKF_t *ekf, float speed_factor);

// Get current state
float ekf_get_x(EKF_t *ekf);
float ekf_get_y(EKF_t *ekf);
float ekf_get_theta(EKF_t *ekf);

// Safety functions
void ekf_safe_reset(EKF_t *ekf);
void ekf_start_angle_integration(float initial_angle_rad);
void ekf_thread_start(void); // 启动 EKF 处理线程

#ifdef __cplusplus
}
#endif

#endif // EKF_POSITIONING_H
