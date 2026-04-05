#include "My_all_headfile.h"
int speed_loop_parameter_adjustment_current_id  = 1;

int location_loop_parameter_adjustment_current_id = 1;
uint8 location_loop_parameter_adjustment_flag = 0;
uint8  location_loop_parameter_adjustment_tip = 0;

int angle_location_loop_parameter_adjustment_current_id = 1;
uint8 angle_location_loop_parameter_adjustment_tip = 0 ;
int num_adj,id_adj,angle_ajd,angle_location_loop_res_adj;

void location_loop_parameter_display(void)
{

	
	
}
void angle_location_loop_parameter_adjustment(void)
{
	if (rt_sem_trytake(key3_sem) == RT_EOK &&!gpio_get(SWITCH1)&&!gpio_get(SWITCH2)) {
		angle_location_loop_parameter_adjustment_current_id = (angle_location_loop_parameter_adjustment_current_id % 3) + 1;
		rt_mb_send(buzzer_mailbox, 1);
		angle_location_loop_parameter_adjustment_tip = 0;
	}
	if(angle_location_loop_parameter_adjustment_tip==0)
	{
		SysAnglePID_flag=1;
		current_angle_start_flag=1;
		current_angle = 0;
		// pushback_flag = 0;
		angle_location_loop_parameter_adjustment_tip = 1;
		num_adj = 1;
		switch (angle_location_loop_parameter_adjustment_current_id) 
		{
			case 1:
				id_adj =1;
				break;
			case 2:
				id_adj = 2;
				break;
			case 3:
				id_adj = 3;
				break;
		}
	}
	switch (angle_location_loop_parameter_adjustment_current_id) 
	{
		case 1:
			
			break;
		case 2:
			
			break;
		case 3:
		
			break;
	}

}
void angle_location_loop_parameter_display(void)
{
	ips200_show_string(0, 11*16, "ID:");
	
	
	ips200_show_string(0, 10*16, "Res:");
	ips200_show_int(6*8, 10*16, angle_location_loop_res_adj, 1);
	
}
void attitude_rough_tuning_near_box_parameter_adjustment(void)
{

	
}
void attitude_rough_tuning_near_box_parameter_display(void)
{

}
