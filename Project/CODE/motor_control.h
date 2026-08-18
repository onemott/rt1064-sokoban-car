#ifndef _MOTOR_CONTROL_H_
#define _MOTOR_CONTROL_H_
#include "common.h"

void motor_control_init(void);
void motor_0_pwm(int16 pwm);
void motor_1_pwm(int16 pwm);
void motor_2_pwm(int16 pwm);
void motor_3_pwm(int16 pwm);
int motor_demo_control(void) ;

#endif

