#ifndef parameter_wifi_adjustment_h_
#define parameter_wifi_adjustment_h_
#include "common.h"

extern int num_adj,id_adj,angle_ajd,angle_location_loop_res_adj;
extern int speed_loop_parameter_adjustment_current_id;
extern uint8 location_loop_parameter_adjustment_flag;


void track_following_parameter_adjustment(void);
void track_following_parameter_display(void);

void location_loop_parameter_adjustment(void);
void location_loop_parameter_display(void);

void angle_location_loop_parameter_adjustment(void);
void angle_location_loop_parameter_display(void);

void attitude_rough_tuning_near_box_parameter_adjustment(void);
void attitude_rough_tuning_near_box_parameter_display(void);

void ajustment_fine_for_align_box_parameter_adjustment(void);
void ajustment_fine_for_align_box_parameter_display(void);

void push_box_back_parameter_adjustment(void);
void push_box_back_parameter_display(void);

void continue_ready_go_parameter_adjustment(void);
void continue_ready_go_parameter_display(void);
#endif

