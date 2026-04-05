#ifndef _SPEED_CONTROL_H_
#define _SPEED_CONTROL_H_
#include "common.h"
#include <PID.h>

#define ENCODER_1 (QTIMER2_ENCODER1)
#define ENCODER_1_LSB (QTIMER2_ENCODER1_CH1_C3)
#define ENCODER_1_DIR (QTIMER2_ENCODER1_CH2_C4)
#define ENCODER_2 (QTIMER2_ENCODER2)
#define ENCODER_2_LSB (QTIMER2_ENCODER2_CH1_C5)
#define ENCODER_2_DIR (QTIMER2_ENCODER2_CH2_C25)
#define ENCODER_3 (QTIMER1_ENCODER1)
#define ENCODER_3_LSB (QTIMER1_ENCODER1_CH1_C0)
#define ENCODER_3_DIR (QTIMER1_ENCODER1_CH2_C1)

#define ENCODER_4 (QTIMER1_ENCODER2)
#define ENCODER_4_LSB (QTIMER1_ENCODER2_CH1_C2)
#define ENCODER_4_DIR (QTIMER1_ENCODER2_CH2_C24)

extern float imu_gain;
extern int encoder_Left_F_speed ;
extern int encoder_Right_F_speed ;
extern int encoder_Left_B_speed  ;
extern int encoder_Right_B_speed ;

extern int32 encoder_data1_position ,encoder_data2_position ,encoder_data3_position ,encoder_data4_position;

// Updated PID Externs
extern PID_Incremental_t VLeft_F, VRight_F, VLeft_B, VRight_B;

extern int8 go_flag;
void Pid_Init(void);
void encoder_init(void);
extern float dt;
extern int change_set_speed2;

extern int set_speed;
extern int change_set_speed;
void speed_set(void) ;

extern float step_size;
extern int32_t last_encoder_position;

void Pid_param_set(void) ;

void PID_thread_entry_1(void *arg);

extern float speed_P,speed_I,speed_D;
extern float speed_max_out;

extern  int angle_finish_flag ;
void pid_timer_thread_example(void);

#endif
