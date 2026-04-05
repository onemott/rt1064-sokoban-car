#include "My_all_headfile.h"

void sokoban_run_demo(void);
volatile int temp_angle = 0, temp_speed = 0;

bool wifi_enabled = true;
bool display_enabled = true;

// paw_dx, paw_dy, paw_x_mm, paw_y_mm 已在 paw3395.c 中定义并初始化

// 外部变量 for display
extern int initial_car_row;
extern int initial_car_col;
extern int openmv_car_row;
extern int openmv_car_col;
extern float openmv_car_dr;
extern float openmv_car_dc;
extern float initial_boot_angle;

extern int solver_next_target_row;
extern int solver_next_target_col;
extern char solver_next_dir;
extern int solver_current_row;
extern int solver_current_col;
extern void solve_now(void);

void main(void)
{
  rt_thread_mdelay(300);
  
  // 根据拨码开关状态决定是否启用 WiFi 和屏幕
  wifi_enabled = (gpio_get(SWITCH1) != 0);
  display_enabled = (gpio_get(SWITCH2) != 0);

  ekf_init(&global_ekf, 0, 0, 0);
  ekf_thread_start(); // 启动 EKF 任务线程
  gpio_init(BUZZER_PIN, GPO, 0, GPO_PUSH_PULL);
  buzzer_init();
  
  if (wifi_enabled) {
    wifi_spi_demo();
  }
  
  button_init();
  PAW3395_Init();
  paw3395_thread_start();
  motor_control_init();
  encoder_init();
  Pid_Init();
  pit_init();
  imu963ra_thread();
  pid_timer_thread_example();
  EnableGlobalIRQ(0);
	rt_thread_mdelay(300);

  #if 0
  sokoban_run_demo();
  #endif
  serial_uart_init();
  
  if (display_enabled) {
    display_demo();
  }

    while (1)
    {

        if(rt_sem_trytake(key1_sem) == RT_EOK)
        {
            current_angle_start_flag = 0;
            SysAnglePID_flag = 0;
            rt_thread_delay(100);
            AngleSetpoint = 0.0f;
            ekf_start_angle_integration(initial_boot_angle * DEGREE_TO_RAD);
            current_angle_start_flag = 1;
            SysAnglePID_flag = 1;
        }
        else if(rt_sem_trytake(key2_sem) == RT_EOK)
        {
            current_angle_start_flag = 0;
            SysAnglePID_flag = 0;
            rt_thread_delay(100);
            ekf_start_angle_integration(initial_boot_angle * DEGREE_TO_RAD);
            current_angle_start_flag = 1;
            SysAnglePID_flag = 1;
            solve_now();
        }
        else if(rt_sem_trytake(key3_sem) == RT_EOK)
        {
            // 开始录制
            uart_putchar(USART_4, 's');
            buzzer_try_send(1);
        }
        else if(rt_sem_trytake(key4_sem) == RT_EOK)
        {
            // 停止录制
            uart_putchar(USART_4, 'p');
            buzzer_try_send(1);
        }
        else if(rt_sem_trytake(key5_sem) == RT_EOK)
        {
            move_forward_backward(0.5f, 400);
            move_sideways(-0.5f, 400);
            move_stop();
        }

        ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW, "角度:%.2f", current_angle);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE2, YELLOW, "角速度:%.2f", gyro_z_dps);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE3, YELLOW, "LF:%.1f/%d/%.1f", VLeft_F.Target, encoder_Left_F_speed, VLeft_F.Out);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE4, YELLOW, "RF:%.1f/%d/%.1f", VRight_F.Target, encoder_Right_F_speed, VRight_F.Out);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE5, YELLOW, "LB:%.1f/%d/%.1f", VLeft_B.Target, encoder_Left_B_speed, VLeft_B.Out);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE6, YELLOW, "RB:%.1f/%d/%.1f", VRight_B.Target, encoder_Right_B_speed, VRight_B.Out);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE7, YELLOW, "Spd:%d", temp_speed);

        float target_current_x = (float)solver_next_target_col * GRID_X_UNIT;
        float target_current_y = (float)solver_next_target_row * GRID_Y_UNIT;
        ipsPhone_show(IPS_X_LEFT, IPS_LINE8, YELLOW, "Init:%d,%d TheoTarget:%.1f,%.1f", initial_car_row, initial_car_col, target_current_x, target_current_y);

        ipsPhone_show(IPS_X_LEFT, IPS_LINE10, YELLOW, "Real:%d,%d Dev:%.1f,%.1f", openmv_car_row, openmv_car_col, openmv_car_dr, openmv_car_dc);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE11, GREEN, "X:%.2f Y:%.2f", current_position.x, current_position.y);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE12, YELLOW, "CurGrid:%d,%d->%d,%d", solver_current_row, solver_current_col, solver_next_target_row, solver_next_target_col);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE13, YELLOW, "Next:%d,%d Dir:%c", solver_next_target_row, solver_next_target_col, solver_next_dir);

        ipsPhone_show(IPS_X_LEFT, IPS_LINE14, CYAN, "PAW:dX:%d dY:%d", paw_dx, paw_dy);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE15, CYAN, "PAW:X:%.1fmm Y:%.1fmm", paw_x_mm, paw_y_mm);

				rt_thread_delay(100);
		}
}
