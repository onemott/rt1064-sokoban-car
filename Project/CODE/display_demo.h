#ifndef _DISPLAY_DEMO_H_
#define _DISPLAY_DEMO_H_
#include "common.h"
void display_demo(void);
void display_page_switch(int page);
extern int8 display_image_flag,display_image_tip;
extern int current_page;
void page_display_model_results(void);
void page_display_basic_param(void);
void page_display_velocity(void);
void page_display_left_island_parameter(void);
void page_display_right_island_parameter(void);
void page_display_crossroad_parameter(void);
void page_display_sensors(void);
void page_display_image(void);
void page_display_track_translate_approach_box(void);

#endif
