#ifndef _PID_H_
#define _PID_H_

#include "common.h"

// 增量式 PID 结构体（用于速度环）
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    
    float Target;   // 目标值
    float Measured; // 测量值
    
    float Error;    // 当前误差 (ek)
    float Error_1;  // 上一次误差 (ek-1)
    float Error_2;  // 上上次误差 (ek-2)
    
    float Out;      // 输出值
    float MaxOut;   // 输出限幅
} PID_Incremental_t;

// 位置式 PID 结构体（用于位置环、角度环等）
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    
    float Target;   // 目标值
    float Measured; // 测量值
    
    float Error;        // 当前误差
    float Last_Error;   // 上一次误差
    
    float Integral;     // 积分项
    float MaxIntegral;  // 积分限幅
    
    float Out;          // 输出值
    float MaxOut;       // 输出限幅
    float DeadZone;     // 死区（可选）
} PID_Positional_t;

// 函数声明
void PID_Incremental_Init(PID_Incremental_t *pid, float kp, float ki, float kd, float max_out);
void PID_Positional_Init(PID_Positional_t *pid, float kp, float ki, float kd, float max_integral, float max_out);

float PID_Calculate_Incremental(PID_Incremental_t *pid, float target, float measured);
/* 时间归一化增量式 PID (速度环物理域专用): 显式带 dt，使 Kp/Ki/Kd 为物理
 * 量纲并独立于控制周期。dt 必须 > 0 (调用方固定传控制周期)。 */
float PID_Calculate_Incremental_DT(PID_Incremental_t *pid, float target, float measured, float dt);
float PID_Calculate_Positional(PID_Positional_t *pid, float target, float measured);

#endif
