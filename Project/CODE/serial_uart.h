#ifndef _SERIAL_UART_h_
#define _SERIAL_UART_h_
#include "common.h"

// --- 发车区配置 ---
#define START_ZONE_DISTANCE_CM (45.0f) // 发车区自定义移出距离(cm)

#ifdef __cplusplus
extern "C" {
#endif

void serial_uart_init(void);

//================================================= OpenART 模型切换指令发送函数
// 协议格式：
//   SWITCH:OBJECT\r\n  → 切换到物体识别模型
//   SWITCH:DIGIT\r\n   → 切换到数字识别模型
//   QUERY:STATUS\r\n  → 查询当前模型状态

/**
 * @brief 发送切换到物体识别模型的指令
 */
void openmv_switch_to_object_model(void);

/**
 * @brief 发送切换到数字识别模型的指令
 */
void openmv_switch_to_digit_model(void);

/**
 * @brief 发送查询当前模型状态的指令
 */
void openmv_query_model_status(void);

/**
 * @brief 发送请求识别指令（旧协议，保留兼容）
 */
void openmv_request_identification(void);

/**
 * @brief 发送请求获取地图结果
 */
void openmv_request_map(void);
void openmv_send_remap(void);

void openmv_send_id_ack(void);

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
extern float openmv_abs_row;
extern float openmv_abs_col;
extern int openmv_abs_car_row;
extern int openmv_abs_car_col;
extern int openmv_abs_dt_ms;
extern float openmv_abs_conf;
extern volatile uint32_t openmv_abs_update_seq;
extern volatile uint32_t openmv_abs_update_tick_ms;

// 位置校验协议相关变量
extern volatile bool position_check_response_ready;
extern int position_check_response_type;
extern int position_check_real_row;
extern int position_check_real_col;

// UART2 STM32 PAW3395 位移数据（累计值，由STM32端累加后发送）
extern volatile int32_t paw3395_rx_x;
extern volatile int32_t paw3395_rx_y;
extern volatile bool paw3395_data_updated;

#ifdef __cplusplus
}
#endif

#endif


