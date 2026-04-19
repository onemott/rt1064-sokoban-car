#include "My_all_headfile.h"

void sokoban_run_demo(void);
volatile int temp_angle = 0, temp_speed = 0;

bool wifi_enabled = true;
bool display_enabled = true;
bool paw3395_init_ok = false;

// paw_dx, paw_dy, paw_x_mm, paw_y_mm 已在 paw3395.c 中定义并初始化

// 外部变量 for display
extern int initial_car_row;
extern int initial_car_col;
extern int openmv_car_row;
extern int openmv_car_col;
extern float openmv_car_dr;
extern float openmv_car_dc;
extern int openmv_car_target_row;
extern int openmv_car_target_col;
extern int openmv_frame_dt_ms;
extern volatile uint32_t openmv_car_update_seq;
extern float initial_boot_angle;

extern int solver_next_target_row;
extern int solver_next_target_col;
extern char solver_next_dir;
extern int solver_current_row;
extern int solver_current_col;
extern void solve_now(void);
extern int semantic_manual_phase0_start(void);
extern int semantic_manual_continue(void);
extern void semantic_manual_on_wait_map(void);
extern const char* semantic_manual_get_state_name(void);
extern int visual_debug_get_target_row(void);
extern int visual_debug_get_target_col(void);
extern const char* visual_debug_get_protocol_name(void);
extern uint32_t visual_debug_get_last_applied_seq(void);
extern uint8_t visual_debug_is_hold_mode(void);
extern void set_visual_target_tracking_enabled(uint8_t enable);
extern uint8_t is_pose_observer_enabled(void);
extern uint8_t is_visual_target_tracking_enabled(void);
extern void visual_clear_target(void);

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
//  paw3395_init_ok = (PAW3395_Init() != 0);
//  paw3395_thread_start();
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
            // 单步调试：继续推进到下一个自然断点
            if (visual_debug_is_hold_mode()) {
                visual_clear_target();
                rt_kprintf("[MANUAL] KEY3 cleared held visual target before continue.\r\n");
            }
            int ret = semantic_manual_continue();
            if (ret == 0) {
                rt_kprintf("[MANUAL] KEY3 continue. state=%s solver=%d,%d->%d,%d vis=%s req=%d,%d cam=%d,%d\r\n",
                           semantic_manual_get_state_name(),
                           solver_current_row, solver_current_col,
                           solver_next_target_row, solver_next_target_col,
                           visual_debug_get_protocol_name(),
                           visual_debug_get_target_row(), visual_debug_get_target_col(),
                           openmv_car_target_row, openmv_car_target_col);
                rt_kprintf("[MANUAL] SWITCH obs=%d vis_track=%d\r\n",
                           is_pose_observer_enabled(), is_visual_target_tracking_enabled());
                buzzer_try_send(1);
            } else {
                rt_kprintf("[MANUAL] KEY3 ignored. ret=%d state=%s vis=%s req=%d,%d cam=%d,%d\r\n",
                           ret, semantic_manual_get_state_name(),
                           visual_debug_get_protocol_name(),
                           visual_debug_get_target_row(), visual_debug_get_target_col(),
                           openmv_car_target_row, openmv_car_target_col);
                rt_kprintf("[MANUAL] SWITCH obs=%d vis_track=%d\r\n",
                           is_pose_observer_enabled(), is_visual_target_tracking_enabled());
                buzzer_try_send(2);
            }
        }
        else if(rt_sem_trytake(key4_sem) == RT_EOK)
        {
            // 单步调试：基于已缓存地图，启动 Phase0 并跑到第一个观测点后停下
            int ret = semantic_manual_phase0_start();
            if (ret == 0) {
                rt_kprintf("[MANUAL] KEY4 phase0 start. state=%s solver=%d,%d->%d,%d vis=%s req=%d,%d cam=%d,%d\r\n",
                           semantic_manual_get_state_name(),
                           solver_current_row, solver_current_col,
                           solver_next_target_row, solver_next_target_col,
                           visual_debug_get_protocol_name(),
                           visual_debug_get_target_row(), visual_debug_get_target_col(),
                           openmv_car_target_row, openmv_car_target_col);
                rt_kprintf("[MANUAL] SWITCH obs=%d vis_track=%d\r\n",
                           is_pose_observer_enabled(), is_visual_target_tracking_enabled());
                buzzer_try_send(1);
            } else {
                rt_kprintf("[MANUAL] KEY4 ignored. ret=%d state=%s vis=%s req=%d,%d cam=%d,%d\r\n",
                           ret, semantic_manual_get_state_name(),
                           visual_debug_get_protocol_name(),
                           visual_debug_get_target_row(), visual_debug_get_target_col(),
                           openmv_car_target_row, openmv_car_target_col);
                rt_kprintf("[MANUAL] SWITCH obs=%d vis_track=%d\r\n",
                           is_pose_observer_enabled(), is_visual_target_tracking_enabled());
                buzzer_try_send(2);
            }
        }
        else if(rt_sem_trytake(key5_sem) == RT_EOK)
        {
            // 单步调试第 1 步：
            // 离开发车区 -> 请求视觉端重新寻图 -> 拿到稳定有效地图后停车等待按键4
					  current_angle_start_flag = 0;
            SysAnglePID_flag = 0;
            rt_thread_delay(100);
            ekf_start_angle_integration(initial_boot_angle * DEGREE_TO_RAD);
            current_angle_start_flag = 1;
            SysAnglePID_flag = 1;
					  set_pose_observer_enabled(1);//启动位姿观测器
            set_visual_target_tracking_enabled(1);
            extern void trigger_leave_start_zone(void);
            semantic_manual_on_wait_map();
            trigger_leave_start_zone();
            buzzer_try_send(1);
        }

        ipsPhone_show(IPS_X_LEFT, IPS_LINE5, YELLOW, "角度:%.2f", current_angle);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE4, YELLOW, "角速度:%.2f", gyro_z_dps);

        // --- 视觉校准微调相关显示 ---
        ipsPhone_show(IPS_X_LEFT, IPS_LINE6, GREEN, "=== CALIB INFO ===");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE7, YELLOW, "dr:%.2f dc:%.2f", openmv_car_dr, openmv_car_dc);
        
        float err_y = openmv_car_dr * GRID_Y_UNIT;
        float err_x = openmv_car_dc * GRID_X_UNIT;
        rt_base_t paw_diag_level = rt_hw_interrupt_disable();
        uint8_t paw_raw_motion_snapshot = paw_raw_motion;
        uint8_t paw_raw_observation_snapshot = paw_raw_observation;
        int16_t paw_raw_dx_snapshot = paw_raw_dx;
        int16_t paw_raw_dy_snapshot = paw_raw_dy;
        uint32_t paw_raw_tick_snapshot = paw_raw_tick_ms;
        uint32_t paw_raw_seq_snapshot = paw_raw_seq;
        int16_t paw_dx_snapshot = paw_dx;
        int16_t paw_dy_snapshot = paw_dy;
        uint32_t paw_publish_tick_snapshot = paw_publish_tick_ms;
        uint32_t paw_publish_seq_snapshot = paw_publish_seq;
        rt_hw_interrupt_enable(paw_diag_level);
        uint32_t now_tick = rt_tick_get();
        int paw_motion_valid = ((paw_raw_motion_snapshot & 0x80u) != 0u) ? 1 : 0;
        int paw_raw_age_ms = (int)(now_tick - paw_raw_tick_snapshot);
        int paw_publish_age_ms = (int)(now_tick - paw_publish_tick_snapshot);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE8, YELLOW, "Err_X:%.1f Y:%.1f", err_x, err_y);

        float v_x_g = err_x * CALIB_POS_KP;
        float v_y_g = err_y * CALIB_POS_KP;
        ipsPhone_show(IPS_X_LEFT, IPS_LINE9, YELLOW, "VxG:%.2f VyG:%.2f", v_x_g, v_y_g);

        ipsPhone_show(IPS_X_LEFT, IPS_LINE10, YELLOW, "Real:%d,%d", openmv_car_row, openmv_car_col);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE11, GREEN, "Pos X:%.1f Y:%.1f", current_position.x, current_position.y);
        
        ipsPhone_show(IPS_X_LEFT, IPS_LINE12, YELLOW, "MAN:%s\nO:%d V:%d H:%d",
                      semantic_manual_get_state_name(),
                      is_pose_observer_enabled(),
                      is_visual_target_tracking_enabled(),
                      visual_debug_is_hold_mode());
											//IPS_LINE12的显示中有\n说明也占用了IPS_LINE13的这一行
        ipsPhone_show(IPS_X_LEFT, IPS_LINE17, YELLOW, "MOVE:%s",
                      move_result_name(move_debug_get_last_result()));
//        ipsPhone_show(IPS_X_LEFT, IPS_LINE18,
//                      paw3395_init_ok ? GREEN : RED,
//                      "PAW:%s",
//                      paw3395_init_ok ? "OK" : "FAIL");
//				// Optical Flow minimal diagnostic:
//        // RAW = current burst snapshot. PUB = current non-zero publish policy output.
//        ipsPhone_show(IPS_X_LEFT, IPS_LINE19, CYAN, "RAW r:%d M:%d O:%d",
//                      (int)paw_raw_motion_snapshot, paw_motion_valid,
//                      (int)paw_raw_observation_snapshot);
//        ipsPhone_show(IPS_X_LEFT, IPS_LINE20, CYAN, "d:%d,%d ra:%d\nP:%d/%d \npd:%d,%d pa:%d",
//                      paw_raw_dx_snapshot, paw_raw_dy_snapshot, paw_raw_age_ms,
//                      (int)paw_publish_seq_snapshot, (int)paw_raw_seq_snapshot,
//                      paw_dx_snapshot, paw_dy_snapshot, paw_publish_age_ms);
											
											
        ipsPhone_show(IPS_X_LEFT, IPS_LINE14, YELLOW, "SOL:%d,%d>%d,%d %c",
                      solver_current_row, solver_current_col,
                      solver_next_target_row, solver_next_target_col, solver_next_dir);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE15, CYAN, "VIS:%s R:%d,%d C:%d,%d",
                      visual_debug_get_protocol_name(),
                      visual_debug_get_target_row(), visual_debug_get_target_col(),
                      openmv_car_target_row, openmv_car_target_col);
        // RX: 最近收到的视觉帧序号；AP: 最近被观测器实际应用的视觉帧序号；DT: 最近视觉帧自成像后的原始帧龄(ms)。
        // ipsPhone_show 使用的 mini_vsnprintf 不支持 %lu，这里统一转成 int 并用 %d 输出。
        ipsPhone_show(IPS_X_LEFT, IPS_LINE16, CYAN, "RX:%d AP:%d DT:%d",
                      (int)openmv_car_update_seq,
                      (int)visual_debug_get_last_applied_seq(),
                      openmv_frame_dt_ms);

				rt_thread_delay(100);
		}
}
