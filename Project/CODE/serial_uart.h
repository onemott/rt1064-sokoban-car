#ifndef _SERIAL_UART_h_
#define _SERIAL_UART_h_
#include "common.h"

void serial_uart_init(void);

bool is_electronic_peripheral(const char *data);
bool is_common_tool(const char *data);
extern char *data_part;
extern char *crc_part;
extern volatile bool data1_ready; 
extern int last_mapped_num,mapped_num;
extern float left_slope;
extern float right_slope;
extern uint8 motion_angle_location_for_push_back_flag;
extern int box_uart_refresh_freq;

extern volatile uint8 uart4_data_reflash;

extern volatile uint16_t uart8_rx_index;          
extern uint16_t uart4_rx_index ;          
extern uint8 confer_push_tip;
extern uint16 y_coord_counter;
extern uint8 y_coord_counter_once;

extern float openmv_vec_row;
extern float openmv_vec_col;

// 位置校验协议相关变量
extern volatile bool position_check_response_ready;
extern int position_check_response_type;
extern int position_check_real_row;
extern int position_check_real_col;

// UART2 STM32 PAW3395 位移数据（累计值，由STM32端累加后发送）
extern volatile int32_t paw3395_rx_x;
extern volatile int32_t paw3395_rx_y;
extern volatile bool paw3395_data_updated;

#endif


