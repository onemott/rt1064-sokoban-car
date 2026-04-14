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
  
  gpio_init(SWITCH1,GPI,1,GPI_PULL_UP);
  gpio_init(SWITCH2,GPI,1,GPI_PULL_UP);
  // gpio_init(SWITCH3,GPI,1,GPI_PULL_UP); // 预留给下一代主板
  // gpio_init(SWITCH4,GPI,1,GPI_PULL_UP); // 预留给下一代主板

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
            // 切换到物体识别模型
            openmv_switch_to_object_model();
            buzzer_try_send(1);
        }
        else if(rt_sem_trytake(key2_sem) == RT_EOK)
        {
            // 切换到数字识别模型
            openmv_switch_to_digit_model();
            buzzer_try_send(1);
        }
        else if(rt_sem_trytake(key3_sem) == RT_EOK)
        {
            // 请求获取当前的识别结果
            openmv_request_identification();
            buzzer_try_send(1);
        }
        else if(rt_sem_trytake(key4_sem) == RT_EOK)
        {
            // 可以作为确认接收后的复位（如果需要手动发送 ACK）
            // openmv_send_id_ack();
            
            // 现在改为：手动触发视觉端重新扫图
            openmv_send_remap();
            buzzer_try_send(2); // 响两声提示重置
        }
        else if(rt_sem_trytake(key5_sem) == RT_EOK)
        {
            // 按下按键 -> 触发自动平移出隔离区 -> 视觉发送 $REMAP$ 重新寻图
            // 剩下的步骤都是全自动进行
					  current_angle_start_flag = 0;
            SysAnglePID_flag = 0;
            rt_thread_delay(100);
            ekf_start_angle_integration(initial_boot_angle * DEGREE_TO_RAD);
            current_angle_start_flag = 1;
            SysAnglePID_flag = 1;
            extern void trigger_leave_start_zone(void);
            trigger_leave_start_zone();
            buzzer_try_send(1);
        }

        ipsPhone_show(IPS_X_LEFT, IPS_LINE3, YELLOW, "角度:%.2f", current_angle);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE4, YELLOW, "角速度:%.2f", gyro_z_dps);

        // --- 视觉校准微调相关显示 ---
        ipsPhone_show(IPS_X_LEFT, IPS_LINE6, GREEN, "=== CALIB INFO ===");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE7, YELLOW, "dr:%.2f dc:%.2f", openmv_car_dr, openmv_car_dc);
        
        float err_y = openmv_car_dr * GRID_Y_UNIT;
        float err_x = openmv_car_dc * GRID_X_UNIT;
        ipsPhone_show(IPS_X_LEFT, IPS_LINE8, YELLOW, "Err_X:%.1f Y:%.1f", err_x, err_y);

        float v_x_g = err_x * CALIB_POS_KP;
        float v_y_g = err_y * CALIB_POS_KP;
        ipsPhone_show(IPS_X_LEFT, IPS_LINE9, YELLOW, "VxG:%.2f VyG:%.2f", v_x_g, v_y_g);

        ipsPhone_show(IPS_X_LEFT, IPS_LINE10, YELLOW, "Real:%d,%d", openmv_car_row, openmv_car_col);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE11, GREEN, "Pos X:%.1f Y:%.1f", current_position.x, current_position.y);
        
        // --- 暂时注释掉的无关显示 ---
        // float target_current_x = (float)solver_next_target_col * GRID_X_UNIT;
        // float target_current_y = (float)solver_next_target_row * GRID_Y_UNIT;
        // ipsPhone_show(IPS_X_LEFT, IPS_LINE8, YELLOW, "Init:%d,%d\n TheoTarget:%.1f,%.1f", initial_car_row, initial_car_col, target_current_x, target_current_y);
        // ipsPhone_show(IPS_X_LEFT, IPS_LINE12, YELLOW, "CurGrid:%d,%d->%d,%d", solver_current_row, solver_current_col, solver_next_target_row, solver_next_target_col);
        // ipsPhone_show(IPS_X_LEFT, IPS_LINE13, YELLOW, "Next:%d,%d Dir:%c", solver_next_target_row, solver_next_target_col, solver_next_dir);
        // ipsPhone_show(IPS_X_LEFT, IPS_LINE14, CYAN, "PAW:dX:%d dY:%d", paw_dx, paw_dy);
        // ipsPhone_show(IPS_X_LEFT, IPS_LINE15, CYAN, "PAW:X:%.1fmm Y:%.1fmm", paw_x_mm, paw_y_mm);

				rt_thread_delay(100);
		}
}
