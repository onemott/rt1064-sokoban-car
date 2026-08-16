#include "PID.h"
#include "function.h" // 假设 func_limit_ab 等函数在这里

// 初始化增量式 PID
void PID_Incremental_Init(PID_Incremental_t *pid, float kp, float ki, float kd, float max_out) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->MaxOut = max_out;
    
    pid->Target = 0;
    pid->Measured = 0;
    pid->Error = 0;
    pid->Error_1 = 0;
    pid->Error_2 = 0;
    pid->Out = 0;
}

// 初始化位置式 PID
void PID_Positional_Init(PID_Positional_t *pid, float kp, float ki, float kd, float max_integral, float max_out) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->MaxIntegral = max_integral;
    pid->MaxOut = max_out;
    
    pid->Target = 0;
    pid->Measured = 0;
    pid->Error = 0;
    pid->Last_Error = 0;
    pid->Integral = 0;
    pid->Out = 0;
    pid->DeadZone = 0;
}

// 计算增量式 PID
float PID_Calculate_Incremental(PID_Incremental_t *pid, float target, float measured) {
    pid->Target = target;
    pid->Measured = measured;
    
    pid->Error = pid->Target - pid->Measured;
    
    float increment = pid->Kp * (pid->Error - pid->Error_1) +
                      pid->Ki * pid->Error +
                      pid->Kd * (pid->Error - 2 * pid->Error_1 + pid->Error_2);
    
    pid->Out += increment;
    
    // 输出限幅
    if (pid->MaxOut > 0) { // 只有设置了限幅才进行限幅
        if (pid->Out > pid->MaxOut) pid->Out = pid->MaxOut;
        else if (pid->Out < -pid->MaxOut) pid->Out = -pid->MaxOut;
    }
    
    // 更新历史误差
    pid->Error_2 = pid->Error_1;
    pid->Error_1 = pid->Error;
    
    return pid->Out;
}

// 计算时间归一化增量式 PID (速度环物理域专用)
//   增量 = Kp*(e - e1) + Ki*(e*dt) + Kd*(e - 2*e1 + e2)/dt
// 与 PID_Calculate_Incremental 的区别是显式乘/除 dt，使 Kp/Ki/Kd 变成物理
// 量纲、独立于控制周期。dt 必须 > 0 (调用方固定传控制周期 SPEED_LOOP_DT_SEC)。
float PID_Calculate_Incremental_DT(PID_Incremental_t *pid, float target, float measured, float dt) {
    pid->Target = target;
    pid->Measured = measured;

    pid->Error = pid->Target - pid->Measured;

    float increment = pid->Kp * (pid->Error - pid->Error_1) +
                      pid->Ki * (pid->Error * dt) +
                      pid->Kd * (pid->Error - 2.0f * pid->Error_1 + pid->Error_2) / dt;

    pid->Out += increment;

    // 输出限幅
    if (pid->MaxOut > 0) { // 只有设置了限幅才进行限幅
        if (pid->Out > pid->MaxOut) pid->Out = pid->MaxOut;
        else if (pid->Out < -pid->MaxOut) pid->Out = -pid->MaxOut;
    }

    // 更新历史误差
    pid->Error_2 = pid->Error_1;
    pid->Error_1 = pid->Error;

    return pid->Out;
}

// 计算位置式 PID
float PID_Calculate_Positional(PID_Positional_t *pid, float target, float measured) {
    pid->Target = target;
    pid->Measured = measured;
    
    pid->Error = pid->Target - pid->Measured;
    
    // 死区处理
    if (pid->DeadZone > 0 && (pid->Error < pid->DeadZone && pid->Error > -pid->DeadZone)) {
        pid->Error = 0;
    }
    
    // 积分项
    pid->Integral += pid->Error;
    
    // 积分限幅
    if (pid->MaxIntegral > 0) {
        if (pid->Integral > pid->MaxIntegral) pid->Integral = pid->MaxIntegral;
        else if (pid->Integral < -pid->MaxIntegral) pid->Integral = -pid->MaxIntegral;
    }
    
    float p_term = pid->Kp * pid->Error;
    float i_term = pid->Ki * pid->Integral;
    float d_term = pid->Kd * (pid->Error - pid->Last_Error);
    
    pid->Out = p_term + i_term + d_term;
    
    // 输出限幅
    if (pid->MaxOut > 0) {
        if (pid->Out > pid->MaxOut) pid->Out = pid->MaxOut;
        else if (pid->Out < -pid->MaxOut) pid->Out = -pid->MaxOut;
    }
    
    // 更新历史误差
    pid->Last_Error = pid->Error;
    
    return pid->Out;
}
