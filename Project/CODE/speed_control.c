#include "My_all_headfile.h" 
ALIGN(RT_ALIGN_SIZE)

// Speed PID variables (Incremental)
PID_Incremental_t VLeft_F= {0},VLeft_B= {0},VRight_F= {0},VRight_B= {0};

float speed_P=30.39,speed_I=5.503,speed_D=0;
float speed_max_out=10000;

int encoder_Left_F_speed  = 0;
int encoder_Right_F_speed = 0;
int encoder_Left_B_speed  = 0;
int encoder_Right_B_speed = 0;

int stop_encoder_data_gain = 10;
int32 encoder_data1_position = 0;
int32 encoder_data2_position = 0;
int32 encoder_data3_position = 0;
int32 encoder_data4_position = 0;

int8 go_flag=0;
float dt;
int set_speed = -100;
float imu_gain=0.0;
int change_set_speed=0;
int change_set_speed2=0;

float step_size = 500.0f;
int32_t last_encoder_position = 0;

int angle_finish_flag = 0;

void Pid_param_set(void) 
{
    // Speed loop Incremental PID Init
    PID_Incremental_Init(&VLeft_F, speed_P, speed_I, speed_D, speed_max_out);
    PID_Incremental_Init(&VRight_F, speed_P, speed_I, speed_D, speed_max_out);
    PID_Incremental_Init(&VLeft_B, speed_P, speed_I, speed_D, speed_max_out);
    PID_Incremental_Init(&VRight_B, speed_P, speed_I, speed_D, speed_max_out);
}

void Pid_Init(void)
{
    Pid_param_set();
}

void encoder_init(void) {
  encoder_dir_init(ENCODER_1, ENCODER_1_LSB, ENCODER_1_DIR);
  encoder_dir_init(ENCODER_2, ENCODER_2_LSB, ENCODER_2_DIR);
  encoder_dir_init(ENCODER_3, ENCODER_3_LSB, ENCODER_3_DIR);
  encoder_dir_init(ENCODER_4, ENCODER_4_LSB, ENCODER_4_DIR);
}
extern volatile int temp_angle,temp_speed;
//regular_to_pulse
void speed_set(void) {
  VLeft_F.Target  =  regular_to_pulse((mecanum_wheel_speed_rpm[0]));
  VRight_F.Target =  -regular_to_pulse((mecanum_wheel_speed_rpm[1]));
  VLeft_B.Target  =  regular_to_pulse((mecanum_wheel_speed_rpm[2]));
  VRight_B.Target =  -regular_to_pulse((mecanum_wheel_speed_rpm[3]));
}

void PID_thread_entry_1(void *arg) {
    encoder_Left_F_speed  = -encoder_get_count(ENCODER_2);
    encoder_Right_F_speed = -encoder_get_count(ENCODER_1);
    encoder_Left_B_speed = -encoder_get_count(ENCODER_4);
    encoder_Right_B_speed = -encoder_get_count(ENCODER_3);

    encoder_clear_count(ENCODER_1);
    encoder_clear_count(ENCODER_2);
    encoder_clear_count(ENCODER_3);
    encoder_clear_count(ENCODER_4);
	
    // Update Ramped Velocity Setpoints (New Ramping Logic)
    update_motion_ramp();
    
    // Update target speeds based on current body velocity and angle PID
    mecanum_update_closed_loop();

    // Speed Loop (Incremental)
    PID_Calculate_Incremental(&VLeft_F, VLeft_F.Target, encoder_Left_F_speed);
    PID_Calculate_Incremental(&VRight_F, VRight_F.Target, encoder_Right_F_speed);
    PID_Calculate_Incremental(&VLeft_B, VLeft_B.Target, encoder_Left_B_speed);
    PID_Calculate_Incremental(&VRight_B, VRight_B.Target, encoder_Right_B_speed);

    motor_0_pwm((int16)VLeft_F.Out);
    motor_1_pwm((int16)VRight_F.Out);
    motor_2_pwm((int16)VLeft_B.Out);
    motor_3_pwm((int16)VRight_B.Out);
}

void pid_timer_thread_example(void)
{
  pit_interrupt_ms(PIT_CH0, 5);
  pit_interrupt_ms(PIT_CH2, 20);
  //pit_interrupt_ms(PIT_CH3, 50);
}

MSH_CMD_EXPORT(pid_timer_thread_example, pid_timer thread example);
