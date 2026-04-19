#include "My_all_headfile.h" 
#include "WIFI_SPI.h"
#include "crc8.h" // 使用外部定义的 crc8 算法
#include <stdio.h>
#include <string.h>

extern void semantic_notify_identification(char id);

//================================================= OpenART 模型切换指令发送函数
// 协议格式：
//   SWITCH:OBJECT\r\n  → 切换到物体识别模型（卡通角色）
//   SWITCH:DIGIT\r\n   → 切换到数字识别模型（0~9）
//   QUERY:STATUS\r\n  → 查询当前模型状态
// 波特率：115200, 8N1
// 发送串口：USART_4 (TX=C16, RX=C17)

volatile uint8_t switch_model_target = 0; // 0: 空闲, 1: 切换物体, 2: 切换数字
volatile uint8_t switch_model_confirmed = 0; // 是否已收到 OpenART 的生效确认
uint32_t last_switch_send_time = 0; // 上次发送指令的时间

/**
 * @brief 发送切换到物体识别模型的指令
 * @note  发送 SWITCH:OBJECT\r\n，并设置标志位以便循环发送直到收到确认
 */
void openmv_switch_to_object_model(void) {
    switch_model_target = 1;
    switch_model_confirmed = 0;
    last_switch_send_time = 0; // 立即触发第一次发送
}

/**
 * @brief 发送切换到数字识别模型的指令
 * @note  发送 SWITCH:DIGIT\r\n，并设置标志位以便循环发送直到收到确认
 */
void openmv_switch_to_digit_model(void) {
    switch_model_target = 2;
    switch_model_confirmed = 0;
    last_switch_send_time = 0;
}

/**
 * @brief 发送查询当前模型状态的指令
 * @note  发送 QUERY:STATUS\r\n
 */
void openmv_query_model_status(void) {
    uart_putstr(USART_4, (const int8*)"QUERY:STATUS\r\n");
    rt_kprintf("[UART4] -> QUERY:STATUS\r\n");
}

volatile uint8_t req_id_target = 0;          // 是否处于请求识别结果状态
uint32_t last_req_send_time = 0;             // 上次发送 REQ:ID 的时间

/**
 * @brief 发送请求获取当前识别结果
 * @note  启动请求后，由后台线程持续重发直到收到有效结果或超时/主动取消
 */
void openmv_request_identification(void) {
    req_id_target = 1;
    last_req_send_time = 0; // 立即触发第一次发送
}

void openmv_send_id_ack(void) {
    // 同样，ACK 也是关键信号，重复3次发送确保 OpenART 恢复状态
    for (int i = 0; i < 3; i++) {
        uart_putstr(USART_4, (const int8*)"ACK:ID\r\n");
        rt_thread_mdelay(10);
    }
    rt_kprintf("[UART4] -> ACK:ID (Sent 3 times)\r\n");
}

extern void semantic_preview_map_openmv(const char* map_16x12);
extern void semantic_solve_openmv_path(const char* map_16x12);
extern void semantic_preview_map_openmv_wifi(const char* map_16x12);
extern void semantic_solve_openmv_path_wifi(const char* map_16x12);
extern void semantic_update_map_cache(const char* map_data);
extern void semantic_init_pos_from_map(const char* map_data);
extern int semantic_manual_is_enabled(void);
extern void semantic_manual_on_map_ready(void);
//================================================= UART4 接收相关
uint8 openart4_rx_buffer;                         // 串口接收单字节缓冲
lpuart_transfer_t openart4_receivexfer;
lpuart_handle_t openart4_g_lpuartHandle;
#define UART4_RX_BUF_SIZE 64  // 接收缓冲区大小，过小可能截断数据
uint8 uart4_rx_buf[UART4_RX_BUF_SIZE];  // 接收缓冲区
uint16_t uart4_rx_index = 0;          // 写入位置索引
volatile bool data4_ready = false;     // 一帧数据接收完成标志
volatile uint8 uart4_data_reflash = 0;
uint8 rx4_byte;
//================================================= UART1 接收相关（备用通道）
//uint8 openart1_rx_buffer;                          // 单字节缓冲
//lpuart_transfer_t openart1_receivexfer;
//lpuart_handle_t openart1_g_lpuartHandle;
//#define UART1_RX_BUF_SIZE 64  // 接收缓冲区大小
//uint8 uart1_rx_buf[UART1_RX_BUF_SIZE];  // 接收缓冲区
//uint16_t uart1_rx_index = 0;          // 写入位置索引
//volatile bool data1_ready = false;     // 接收完成标志
//uint8 rx1_byte;
//================================================ UART8 接收相关（地图数据通道）
uint8 openart8_rx_buffer;                         // 单字节缓冲
lpuart_transfer_t openart8_receivexfer;
lpuart_handle_t openart8_g_lpuartHandle;
#define UART8_RX_BUF_SIZE 512  // 接收缓冲区大小（模型数据较长）
uint8 uart8_rx_buf[UART8_RX_BUF_SIZE];  // 接收缓冲区
volatile uint16_t uart8_rx_index = 0;          // 写入位置索引（Write Index）
volatile uint16_t uart8_rx_read_index = 0;     // 读取位置索引（Read Index）
volatile bool data8_ready = false;     // 接收完成标志
uint8 rx8_byte;

//================================================= UART2 接收相关（STM32 PAW3395位移数据通道）
lpuart_transfer_t uart2_receivexfer;
lpuart_handle_t uart2_g_lpuartHandle;
#define UART2_RX_BUF_SIZE 128  // 接收缓冲区大小
uint8 uart2_rx_buf[UART2_RX_BUF_SIZE];  // 接收缓冲区
volatile uint16_t uart2_rx_index = 0;          // 写入位置索引
volatile uint16_t uart2_rx_read_index = 0;     // 读取位置索引
uint8 rx2_byte;

// PAW3395 接收到的位移数据
volatile int32_t paw3395_rx_x = 0;
volatile int32_t paw3395_rx_y = 0;
volatile bool paw3395_data_updated = false;

// UART2 行缓冲区
static char rx2_line_buf[128];
static uint16_t rx2_line_pos = 0;

// OpenMV 接收相关变量
volatile bool openmv_map_ready = false;
static volatile bool openmv_map_busy = false;
char openmv_map_buf[256];
char openmv_last_map[256];
volatile bool openmv_last_valid = false;
static volatile bool openmv_car_ready = false;
static char openmv_car_buf[64];

volatile uint8_t req_map_target = 0;          // 是否处于请求地图结果状态
uint32_t last_req_map_send_time = 0;             // 上次发送 REQ:MAP 的时间

/**
 * @brief 发送请求获取地图结果
 * @note  启动请求后，由后台线程持续重发，直到收到稳定真实地图并完成 OK:MAP 握手
 */
void openmv_request_map(void) {
    req_map_target = 1;
    last_req_map_send_time = 0; // 立即触发第一次发送
    openmv_last_valid = false;  // 重置校验状态
}

/**
 * @brief 发送重新寻图指令
 * @note  发送 $REMAP$\n 给视觉端，使其强制回到 STATE_FIND_MAP 重新扫图
 */
void openmv_send_remap(void) {
    uart_putstr(USART_8, (const int8*)"$REMAP$\n");
    rt_kprintf("[UART8] -> $REMAP$\n");
}

// 向量偏差
float openmv_vec_row = 0.0f;
float openmv_vec_col = 0.0f;
// OpenMV 反馈的小车坐标
int openmv_car_row = 0;
int openmv_car_col = 0;
float openmv_car_dr = 0.0f;
float openmv_car_dc = 0.0f;
int openmv_car_target_row = -1;
int openmv_car_target_col = -1;
int openmv_frame_dt_ms = 0; // 视觉端上报的原始逐帧帧龄(ms)，MCU 侧会再叠加 bias
volatile uint32_t openmv_car_update_tick_ms = 0;
volatile uint32_t openmv_car_update_seq = 0;
float openmv_abs_row = 0.0f;
float openmv_abs_col = 0.0f;
int openmv_abs_car_row = -1;
int openmv_abs_car_col = -1;
int openmv_abs_dt_ms = 0;
float openmv_abs_conf = 0.0f;
volatile uint32_t openmv_abs_update_seq = 0;
volatile uint32_t openmv_abs_update_tick_ms = 0;


// 位置校验协议相关变量
volatile bool position_check_response_ready = false;
int position_check_response_type = 0;  // 0=无, 1=MATCH, 2=MISMATCH
int position_check_real_row = 0;
int position_check_real_col = 0;

// 接收行缓冲区
static char rx8_line_buf[512];
static uint16_t rx8_line_pos = 0;

static void openmv_feed_byte(uint8 b) {
    // 简单的行缓冲处理
    if (rx8_line_pos >= sizeof(rx8_line_buf) - 1) {
        rx8_line_pos = 0; // 溢出重置
    }

    if (b == '\n' || b == '\r') {
        if (rx8_line_pos > 0) {
            rx8_line_buf[rx8_line_pos] = '\0';
            
            // 1. 处理地图数据 MAP:
            if (strncmp(rx8_line_buf, "MAP:", 4) == 0) {
                if (strncmp(rx8_line_buf, "MAP:NONE", 8) == 0) {
                    // 地图尚未稳定
                } else if (strncmp(rx8_line_buf, "MAP:NOMAP", 9) == 0) {
                    if (!openmv_map_busy) {
                        strcpy(openmv_map_buf, "NOMAP");
                        openmv_map_ready = true;
                        openmv_map_busy = true;
                        data8_ready = true;
                    }
                } else if (!openmv_map_busy) {
                    char *payload = rx8_line_buf + 4;
                    int len = strlen(payload);
                    int map_buf_idx = 0;
                    
                    // 将 12x16 的单行数据格式化为带换行符的格式
                    for (int i = 0; i < len && i < 192; i++) {
                         if (map_buf_idx < sizeof(openmv_map_buf) - 1)
                            openmv_map_buf[map_buf_idx++] = payload[i];
                         
                         // 每 16 个字符（一列）后添加换行符
                         if ((i + 1) % 16 == 0) {
                             if (map_buf_idx < sizeof(openmv_map_buf) - 1)
                                openmv_map_buf[map_buf_idx++] = '\n';
                         }
                    }
                    openmv_map_buf[map_buf_idx] = '\0';
                    
                    openmv_map_ready = true;
                    openmv_map_busy = true;
                    data8_ready = true;
                }
            } 
            // 2. 处理全局绝对观测 ABS:
            else if (strncmp(rx8_line_buf, "ABS:", 4) == 0) {
                float abs_row = 0.0f, abs_col = 0.0f, conf = 0.0f;
                int car_r = -1, car_c = -1, dt_ms = 0;
                int parsed = sscanf(rx8_line_buf,
                                    "ABS:%f,%f;CAR:%d,%d;DT:%d;CONF:%f",
                                    &abs_row, &abs_col, &car_r, &car_c, &dt_ms, &conf);
                if (parsed == 6) {
                    openmv_abs_update_seq++;
                    openmv_abs_row = abs_row;
                    openmv_abs_col = abs_col;
                    openmv_abs_car_row = car_r;
                    openmv_abs_car_col = car_c;
                    openmv_abs_dt_ms = (dt_ms >= 0) ? dt_ms : 0;
                    openmv_abs_conf = conf;
                    openmv_abs_update_tick_ms = rt_tick_get();
                    openmv_abs_update_seq++;
                } else {
                    rt_kprintf("[UART8] ABS parse failed: %s\r\n", rx8_line_buf);
                }
            }
            // 3. 处理偏差向量 VEC:
            else if (strncmp(rx8_line_buf, "VEC:", 4) == 0) {
                float r, c;
                if (sscanf(rx8_line_buf + 4, "%f,%f", &r, &c) == 2) {
                    openmv_vec_row = r;
                    openmv_vec_col = c;
                    // 使用 ipsPhone_show 显示接收到的偏差
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW, "VEC:%.2f,%.2f", r, c);
                }
            }
            // 4. 处理小车坐标与偏差 CAR: / VEC:
            else if (strncmp(rx8_line_buf, "CAR:", 4) == 0) {
                int r = 0, c = 0;
                int dt_ms = 0;
                int tgt_r = -1, tgt_c = -1;
                float dr = 0.0f, dc = 0.0f;
                int parsed = sscanf(rx8_line_buf,
                                    "CAR:%d,%d;VEC:%f,%f;TGT:%d,%d;DT:%d",
                                    &r, &c, &dr, &dc, &tgt_r, &tgt_c, &dt_ms);
                if (parsed < 6) {
                    // 兼容旧协议：没有显式 TGT，表示这帧 VEC 只相对当前格中心。
                    parsed = sscanf(rx8_line_buf, "CAR:%d,%d;VEC:%f,%f;DT:%d", &r, &c, &dr, &dc, &dt_ms);
                    tgt_r = -1;
                    tgt_c = -1;
                }

                if (parsed >= 4) {
                    // 协议已统一为 0 基网格坐标，直接按视觉端输出使用

                    // 更新全局变量
                    openmv_car_update_seq++;
                    openmv_car_row = r;
                    openmv_car_col = c;
                    openmv_car_dr = dr;
                    openmv_car_dc = dc;
                    openmv_car_target_row = tgt_r;
                    openmv_car_target_col = tgt_c;
                    if (dt_ms >= 0) {
                        openmv_frame_dt_ms = dt_ms;
                    } else {
                        // 兼容旧协议：当前帧未携带 DT 时，回退到默认总延迟。
                        openmv_frame_dt_ms = 0;
                    }
                    openmv_car_update_tick_ms = rt_tick_get();
                    openmv_car_update_seq++;
                    
                    // 实时转发给APP更新地图
                    wifi_spi_send_car(r, c, dr, dc);
                    // 显示小车位置和偏差
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW,
                                  "小车:%d,%d\n偏差:%.2f,%.2f\nTGT:%d,%d DT:%d",
                                  r, c, dr, dc, tgt_r, tgt_c, openmv_frame_dt_ms);
                }
            }
            // 5. 处理位置匹配响应 $MATCH$
            else if (strncmp(rx8_line_buf, "$MATCH$", 7) == 0) {
                if (VISUAL_CHECK_PROTOCOL_ENABLED) {
                    position_check_response_type = 1;
                    position_check_response_ready = true;
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, GREEN, "CHECK MATCH");
                }
            }
            // 6. 处理位置不匹配响应 $MISMATCH$r,c
            else if (strncmp(rx8_line_buf, "$MISMATCH$", 10) == 0) {
                if (VISUAL_CHECK_PROTOCOL_ENABLED) {
                    int r = 0, c = 0;
                    if (sscanf(rx8_line_buf + 10, "%d,%d", &r, &c) == 2) {
                        position_check_real_row = r;
                        position_check_real_col = c;
                        position_check_response_type = 2;
                        position_check_response_ready = true;
                        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, RED, "CHECK MIS:%d,%d", r, c);
                    }
                }
            }
            
            rx8_line_pos = 0;
        }
    } else {
        rx8_line_buf[rx8_line_pos++] = (char)b;
    }
}

//================================================ UART2 STM32 PAW3395 数据解析
/**
 * @brief 解析STM32发来的PAW3395位移数据
 * @details 数据格式: "X = %d, Y = %d\r\n"
 */
static void paw3395_uart2_feed_byte(uint8 b) {
    if (rx2_line_pos >= sizeof(rx2_line_buf) - 1) {
        rx2_line_pos = 0; // 溢出重置
    }

    if (b == '\n' || b == '\r') {
        if (rx2_line_pos > 0) {
            rx2_line_buf[rx2_line_pos] = '\0';

            // 解析格式: "X = %d, Y = %d"
            int x_val = 0, y_val = 0;
            if (sscanf(rx2_line_buf, "X = %d, Y = %d", &x_val, &y_val) == 2) {
                paw3395_rx_x = (int32_t)x_val;
                paw3395_rx_y = (int32_t)y_val;
                paw3395_data_updated = true;
            }

            rx2_line_pos = 0;
        }
    } else {
        rx2_line_buf[rx2_line_pos++] = (char)b;
    }
}

//================================================ 模型解析与状态
int last_mapped_num = 0;   // 上一帧映射值
int mapped_num = 0;
char data_part_backup[16]; // 
int frame_counter_box = 0;
int box_uart_refresh_freq = 0;
uint8 motion_angle_location_for_push_back_flag=0;

// 发车区偏移补偿记录
volatile int start_zone_offset_direction = 0; // 0=未记录, 1=向左, 2=向右
volatile int start_zone_offset_time_ms = 0;   // 记录状态标志(非零表示已发车)

// 自动离开发车区（无地图状态）的独立线程
static void leave_start_zone_thread_entry(void* parameter) {
    rt_kprintf("[NOMAP] Starting automatic departure from start zone...\r\n");
    
    // 延时等待小车放置稳定
    rt_thread_mdelay(1000);
    
    // 读取 SWITCH1 状态决定平移方向 
    // 注意：当前主板 SWITCH1 与 WiFi 开关复用。开机时 SWITCH1 决定 WiFi，运行中读取决定发车方向。
    // 假设 SWITCH1 为 1 (高电平) 时对应发车区1（向左移出），为 0 时对应发车区2（向右移出）
    
    // 使用宏的绝对值，防止用户配置为负数导致方向反转
    float distance_abs = fabsf((float)START_ZONE_DISTANCE_CM);
    
    // 【修改】：基于“全局坐标系”进行横移。
    // 在本车的坐标系定义中：全局 Y 轴为前进方向，X 轴为横向。
    // 因此向左发车（相对于场地的左侧）就是改变全局 X 轴坐标。
    // 假设：向左对应 X 坐标负方向，向右对应 X 坐标正方向（具体正负取决于你的场地定义，这里依常理左负右正处理）。
    
    float d_X_global = 0.0f;
    float d_Y_global = 0.0f;
    
    if (gpio_get(SWITCH1) == 1) {
        rt_kprintf("[NOMAP] SWITCH1 is HIGH (Zone 1 on Right), moving LEFT globally...\r\n");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW, "发车区1(右侧):向左平移");
        d_X_global = -distance_abs; // 全局向左横移 (X负方向)
        start_zone_offset_direction = 1; // 记录向左移出
    } else {
        rt_kprintf("[NOMAP] SWITCH1 is LOW (Zone 2 on Left), moving RIGHT globally...\r\n");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW, "发车区2(左侧):向右平移");
        d_X_global = distance_abs; // 全局向右横移 (X正方向)
        start_zone_offset_direction = 2; // 记录向右移出
    }
    
    // 直接在全局坐标系上叠加增量，不考虑车身当前朝向，确保在场地中的绝对位移是正确的
    float target_x = current_position.x + d_X_global;
    float target_y = current_position.y + d_Y_global;
    MoveResult move_result = MOVE_RESULT_ABORTED;
    
    move_result = move_to_position_continuous(target_x, target_y);
    move_stop(); // 确保停止

    if (move_result != MOVE_RESULT_REACHED) {
        rt_kprintf("[NOMAP] Departure failed: %s target=(%.1f, %.1f)\r\n",
                   move_result_name(move_result), target_x, target_y);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, RED, "发车失败:%s", move_result_name(move_result));
        if (semantic_manual_is_enabled()) {
            rt_kprintf("[MANUAL] Leave-start-zone failed. Keep current state for operator retry.\r\n");
        }
        return;
    }
    
    // 【关键修复】：记录状态标志(非零表示已发车)，兼容后续的返回判断和拉起求解器判断。
    // 这行代码必须保留，因为后面的 `if (start_zone_offset_time_ms != 0)` 全自动发车逻辑依赖它！
    start_zone_offset_time_ms = 1;
    
    rt_kprintf("[NOMAP] Departure complete. Requesting REMAP...\r\n");
    
    // 平移完成后等待车身稳定
    rt_thread_mdelay(500);
    
    // 强制视觉端重新寻找真实地图
    openmv_send_remap();
    
    // 稍作延时后发起新一轮地图请求
    rt_thread_mdelay(200);
    // 重置 openmv_last_valid，避免被上一轮的残余地图干扰
    openmv_last_valid = false;
    openmv_request_map();
}

void trigger_leave_start_zone(void) {
    rt_thread_t existing_tid = rt_thread_find("leave_start");
    if (existing_tid != RT_NULL) {
        rt_kprintf("Warning: Old leave_start thread found, deleting...\n");
        rt_thread_delete(existing_tid);
        rt_thread_mdelay(50);
    }
    
    rt_thread_t tid = rt_thread_create("leave_start", leave_start_zone_thread_entry, RT_NULL, 2048, 17, 10);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        rt_kprintf("Error: Failed to create leave_start thread!\n");
    }
}

static void openmv_map_thread_entry(void* parameter) {
    char local_buf[256];
    while (1) {
        // 从软件环形缓冲区读取数据并解析
        while (uart8_rx_read_index != uart8_rx_index) {
            uint8 b = uart8_rx_buf[uart8_rx_read_index];
            uart8_rx_read_index++;
            if (uart8_rx_read_index >= UART8_RX_BUF_SIZE) {
                uart8_rx_read_index = 0;
            }
            openmv_feed_byte(b);
        }
        
        if (data4_ready) {
            data4_ready = false;
            // 预期格式: RES:ID:X:CRC 或 RES:ID:NONE:CRC
            if (strncmp((char *)uart4_rx_buf, "RES:ID:", 7) == 0) {
                // 找到最后两个冒号的位置
                char *str = (char *)uart4_rx_buf;
                char *last_colon = strrchr(str, ':');
                if (last_colon != NULL && (last_colon - str) > 7) {
                    // 取出 CRC
                    int rx_crc = 0;
                    sscanf(last_colon + 1, "%02X", &rx_crc);
                    
                    // 计算本地 CRC，校验的字符串部分是最后一个冒号之前的所有字符
                    int str_len = last_colon - str;
                    uint8_t local_crc = crc8((const uint8_t *)str, str_len);
                    
                    if (local_crc == rx_crc) {
                        // CRC 校验通过
                        char id_str[10] = {0};
                        strncpy(id_str, str + 7, str_len - 7);
                        id_str[str_len - 7] = '\0';
                        
                        if (strcmp(id_str, "NONE") != 0) {
                            char id = id_str[0];
                            // 允许 A-Z (包含 N 表示负样本) 和 0-9
                            if ((id >= 'A' && id <= 'Z') || (id >= '0' && id <= '9')) {
                                semantic_notify_identification(id);
                                
                                // 获取对应的标签名称用于显示
                                const char *label_name = "未知";
                                if (id >= 'A' && id <= 'J') {
                                    const char *object_labels[] = {
                                        "米老鼠", "皮卡丘", "海绵宝宝", "喜羊羊", 
                                        "唐老鸭", "哪吒", "大头儿子", "猪猪侠", 
                                        "葫芦娃", "灰太狼"
                                    };
                                    label_name = object_labels[id - 'A'];
                                } else if (id >= '0' && id <= '9') {
                                    const char *digit_labels[] = {
                                        "数字0", "数字1", "数字2", "数字3", "数字4", 
                                        "数字5", "数字6", "数字7", "数字8", "数字9"
                                    };
                                    label_name = digit_labels[id - '0'];
                                } else if (id == 'N') {
                                    label_name = "背景/无";
                                }

                                ipsPhone_show(IPS_X_LEFT, IPS_LINE2, CYAN, "识别:%c(%s)", id, label_name);
                                
                                // 确认收到，发送 ACK 让 OpenART 恢复
                                openmv_send_id_ack();
                                
                                // 停止重发 REQ:ID
                                req_id_target = 0;
                            }
                        } else {
                            // 尚未准备好，可以什么都不做，主程序会继续轮询 REQ:ID
                        }
                    } else {
                        rt_kprintf("[UART4] CRC Error: rx=%02X, local=%02X\r\n", rx_crc, local_crc);
                    }
                }
            } else if (strncmp((char *)uart4_rx_buf, "SW_OK:OBJECT", 12) == 0) {
                if (switch_model_target == 1) {
                    switch_model_confirmed = 1;
                    switch_model_target = 0; // 收到确认，停止发送
                    rt_kprintf("[UART4] Switch Object Confirmed\r\n");
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, PINK, "Model: Object ");
                   
                }
            } else if (strncmp((char *)uart4_rx_buf, "SW_OK:DIGIT", 11) == 0) {
                if (switch_model_target == 2) {
                    switch_model_confirmed = 1;
                    switch_model_target = 0; // 收到确认，停止发送
                    rt_kprintf("[UART4] Switch Digit Confirmed\r\n");
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, PINK, "Model: Digit  ");
                }
            }
        }

        // --- 周期性发送模型切换指令直到确认 ---
        if (switch_model_target != 0 && !switch_model_confirmed) {
            uint32_t current_time = rt_tick_get();
            // 每隔 150ms 发送一次
            if (current_time - last_switch_send_time > 150) {
                if (switch_model_target == 1) {
                    uart_putstr(USART_4, (const int8*)"SWITCH:OBJECT\r\n");
                    rt_kprintf("[UART4] (Retry) -> SWITCH:OBJECT\r\n");
                } else if (switch_model_target == 2) {
                    uart_putstr(USART_4, (const int8*)"SWITCH:DIGIT\r\n");
                    rt_kprintf("[UART4] (Retry) -> SWITCH:DIGIT\r\n");
                }
                last_switch_send_time = current_time;
            }
        }
        
        // --- 周期性请求识别结果直到获取成功 ---
        if (req_id_target != 0) {
            uint32_t current_time = rt_tick_get();
            // 每隔 100ms 尝试请求一次，直到 OpenART 发回不是 NONE 的结果
            if (current_time - last_req_send_time > 100) {
                uart_putstr(USART_4, (const int8*)"REQ:ID\r\n");
                rt_kprintf("[UART4] (Retry) -> REQ:ID\r\n");
                last_req_send_time = current_time;
            }
        }

        // --- 周期性请求地图结果直到获取成功 ---
        if (req_map_target != 0) {
            uint32_t current_time = rt_tick_get();
            // 每隔 100ms 尝试请求一次，直到 OpenART 发回稳定真实地图并完成 OK:MAP 握手
            if (current_time - last_req_map_send_time > 100) {
                uart_putstr(USART_8, (const int8*)"REQ:MAP\n");
                // rt_kprintf("[UART8] (Retry) -> REQ:MAP\n");
                last_req_map_send_time = current_time;
            }
        }
        // ------------------------------------

        if (openmv_map_ready) {
            rt_enter_critical();
            strncpy(local_buf, openmv_map_buf, sizeof(local_buf) - 1);
            local_buf[sizeof(local_buf) - 1] = '\0';
            openmv_map_ready = false;
            openmv_map_busy = false;
            rt_exit_critical();
            
            // 打印接收到的信息及关键标志位，方便调试“准备重扫”后不发车的问题
            extern volatile int start_zone_offset_time_ms;
            
            // 使用 rt_kprintf 打印到 RT-Thread 终端
            rt_kprintf("[UART8 MAP] received: %s, req_map=%d, start_zone=%d, last_valid=%d\n", 
                       local_buf[0]=='N' ? local_buf : "MAP_DATA", 
                       req_map_target, start_zone_offset_time_ms, openmv_last_valid);
                       
            // 同时在屏幕的空闲行显示这些关键标志位
            ipsPhone_show(IPS_X_LEFT, IPS_LINE17, WHITE, "R:%d S:%d V:%d", 
                          req_map_target, start_zone_offset_time_ms, openmv_last_valid);

            if (openmv_last_valid && strcmp(local_buf, openmv_last_map) == 0) {
                if (strcmp(local_buf, "NOMAP") == 0) {
                    uart_putstr(USART_8, (const int8*)"ACK:NOMAP\n");
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, PINK, "无地图(发车区)");
                    
                    // 如果在发车区，确认收到NOMAP后停止请求并触发平移
                    if (start_zone_offset_time_ms == 0) {
                        req_map_target = 0;
                    }
                    // 如果已经平移出去了(start_zone_offset_time_ms != 0)，说明视觉端还在寻找地图
                    // 此时不应停止请求，必须继续请求直到收到真实地图！
                    
                    // 构造一张安全的空地图传给系统，以维持求解器正常工作
                    char empty_map[256] = {0};
                    int idx = 0;
                    for (int r = 0; r < 12; r++) {
                        for (int c = 0; c < 16; c++) {
                            if (r == 6 && c == 8) empty_map[idx++] = '@';
                            else empty_map[idx++] = '-';
                        }
                        empty_map[idx++] = '\n';
                    }
                    empty_map[idx] = '\0';
                    wifi_spi_send_map(empty_map);
                    semantic_update_map_cache(empty_map);
                    semantic_init_pos_from_map(empty_map);
                    
                    // 启动自动发车线程
                    extern volatile int start_zone_offset_time_ms;
                    if (start_zone_offset_time_ms == 0) { // 如果还没有出发（为0表示在待发区）
                        extern void trigger_leave_start_zone(void);
                        trigger_leave_start_zone();
                    }
                    
                    // 对于 NOMAP，我们不重置防抖状态，这样可以持续稳定地处理 NOMAP 或等待真地图
                    // openmv_last_valid 保持 true，openmv_last_map 保持 "NOMAP"
                    
                } else if (strcmp(local_buf, "NONE") == 0) {
                    // 如果收到的是 NONE，仅在屏幕上提示，不往下执行求解，也不保存为 last_map
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "等待有效地图...");
                    // NONE 不重置防抖状态，让其自然过渡
                } else {
                    // 收到了真实的有效地图
                    uart_putstr(USART_8, (const int8*)"OK:MAP\n");
                    req_map_target = 0; // 成功获取有效地图并确认，停止请求
                    
                    wifi_spi_send_map(local_buf);
                    semantic_update_map_cache(local_buf); // Cache for manual trigger
                    semantic_init_pos_from_map(local_buf); // Update initial position
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, PINK, "已收到地图");
                    
                    // 收到有效地图后：
                    // 1. 按键单步调试模式：只缓存地图并停住，等待按键4启动 Phase0。
                    // 2. 自动模式：沿用原有逻辑直接启动求解器。
                    extern volatile int start_zone_offset_time_ms;
                    if (start_zone_offset_time_ms != 0) {
                        // 每次拿到有效地图后，都先清掉“离开发车区”标志。
                        // 后续是手动推进还是自动求解，由下面的模式开关决定。
                        start_zone_offset_time_ms = 0;

                        if (semantic_manual_is_enabled()) {
                            rt_kprintf("[MANUAL] Valid map ready. Waiting KEY4 for Phase0 start.\n");
                            semantic_manual_on_map_ready();
                        } else {
                            rt_kprintf("Starting solver with cached map...\n");
                            extern void solve_now(void);
                            extern void ekf_start_angle_integration(float angle_rad);

                            // 二次发车继承当前角度，而不是回退到 initial_boot_angle。
                            current_angle_start_flag = 0;
                            SysAnglePID_flag = 0;
                            rt_thread_delay(100);
                            ekf_start_angle_integration(current_angle * 0.0174532925f); // DEGREE_TO_RAD
                            current_angle_start_flag = 1;
                            SysAnglePID_flag = 1;
                            solve_now();
                        }
                    }
                    
                    // 真实地图处理完毕，重置防抖状态，为下一次可能的新地图做准备
                    openmv_last_valid = false;
                }
            } else {
                strncpy(openmv_last_map, local_buf, sizeof(openmv_last_map) - 1);
                openmv_last_map[sizeof(openmv_last_map) - 1] = '\0';
                openmv_last_valid = true;
                uart_putstr(USART_8, (const int8*)"ACK\n");
            }
        }
        if (openmv_car_ready) {
            // Deprecated: Real-time sending moved to openmv_feed_byte
            openmv_car_ready = false;
        }
        rt_thread_mdelay(20);
    }
}
/**
 * @brief UART4 接收中断回调
 * @param base    LPUART 基地址
 * @param handle  LPUART 句柄
 * @param status  中断状态
 * @param userData 用户数据（未使用）
 * @details
 *   - 接收字节并写入环形缓冲；
 *   - 遇到换行符 '\n' 视为一帧完成，置位 data4_ready；
 *   - 可在 data4_ready 分支中进行解析/滤波/状态更新（示例保留）；
 */
void openmv_uart4_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData) {
  if (kStatus_LPUART_RxIdle == status) {
    if (uart4_rx_index < UART4_RX_BUF_SIZE - 1) {
      if (rx4_byte == '\n') {
        uart4_rx_buf[uart4_rx_index] = '\0';
        data4_ready = true;
        uart4_rx_index = 0;
      } else {
        uart4_rx_buf[uart4_rx_index++] = rx4_byte;
      }
    } else {
      uart4_rx_index = 0;
    }
  }
  handle->rxDataSize = openart4_receivexfer.dataSize;
  handle->rxData = openart4_receivexfer.data;
}


//======= UART2 STM32 PAW3395 接收中断回调
void paw3395_uart2_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData) {
    if (kStatus_LPUART_RxIdle == status) {
        // 存入软件环形缓冲区
        uart2_rx_buf[uart2_rx_index] = rx2_byte;
        uart2_rx_index++;
        if (uart2_rx_index >= UART2_RX_BUF_SIZE) {
            uart2_rx_index = 0;
        }
    }
    // 重新提交接收请求
    handle->rxDataSize = uart2_receivexfer.dataSize;
    handle->rxData = uart2_receivexfer.data;
}

//======= UART2 PAW3395 数据处理线程
static void paw3395_uart2_thread_entry(void* parameter) {
    while (1) {
        // 从环形缓冲区读取数据并解析
        while (uart2_rx_read_index != uart2_rx_index) {
            uint8 b = uart2_rx_buf[uart2_rx_read_index];
            uart2_rx_read_index++;
            if (uart2_rx_read_index >= UART2_RX_BUF_SIZE) {
                uart2_rx_read_index = 0;
            }
            paw3395_uart2_feed_byte(b);
        }

        // 有新数据时显示到WiFi屏幕
        if (paw3395_data_updated) {
            paw3395_data_updated = false;
					
					volatile float x = (float)paw3395_rx_x * 0.00254f;//cm
					volatile float y = (float)paw3395_rx_y * 0.00254f;//cm
            ipsPhone_show(IPS_X_LEFT, IPS_LINE8, GREEN, "PAW:X=%.1f Y=%.1f", 
                          x, y);
        }

        rt_thread_mdelay(50);
    }
}

//======= UART8地图接收中断回调
void openart_uart8_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData) {
    // 收到一个字节
    if (kStatus_LPUART_RxIdle == status) {
        // 存入软件环形缓冲区
        uart8_rx_buf[uart8_rx_index] = rx8_byte;
        uart8_rx_index++;
        if (uart8_rx_index >= UART8_RX_BUF_SIZE) {
            uart8_rx_index = 0;
        }
    }
    // 重新提交接收请求
    handle->rxDataSize = openart8_receivexfer.dataSize;
    handle->rxData = openart8_receivexfer.data;
}

/**
 * @brief 初始化地图和模型识别结果接收相关串口/显示/蜂鸣器提示
 */
void serial_uart_init(void) 
{
    uart_init(USART_8, 115200, UART8_TX_D16, UART8_RX_D17);
    if (rt_thread_find("omvmap") == RT_NULL) {
        rt_thread_t tid = rt_thread_create("omvmap", openmv_map_thread_entry, RT_NULL, 8192, 15, 10);
        if (tid != RT_NULL) {
            rt_thread_startup(tid);
        }
    }
    openart8_receivexfer.data = &rx8_byte;
    openart8_receivexfer.dataSize = 1;
    uart_set_handle(USART_8, &openart8_g_lpuartHandle, openart_uart8_callback, NULL, 0, &rx8_byte, 1);
    NVIC_SetPriority(LPUART8_IRQn, 15);
    uart_rx_irq(USART_8, 1);
    
    // 初始化UART4用于接收ID识别结果
    uart_init(USART_4, 115200, UART4_TX_C16, UART4_RX_C17);
    openart4_receivexfer.data = &rx4_byte;
    openart4_receivexfer.dataSize = 1;
    uart_set_handle(USART_4, &openart4_g_lpuartHandle, openmv_uart4_callback, NULL, 0, &rx4_byte, 1);
    NVIC_SetPriority(LPUART4_IRQn, 14); // 优先级略高于UART8
    uart_rx_irq(USART_4, 1);
    
    // 初始化UART2用于接收STM32 PAW3395位移数据 (TX=B18, RX=B19, 115200)
//    uart_init(USART_2, 115200, UART2_TX_B18, UART2_RX_B19);
//    if (rt_thread_find("paw_rx") == RT_NULL) {
//        rt_thread_t tid2 = rt_thread_create("paw_rx", paw3395_uart2_thread_entry, RT_NULL, 2048, 16, 10);
//        if (tid2 != RT_NULL) {
//            rt_thread_startup(tid2);
//        }
//    }
//    uart2_receivexfer.data = &rx2_byte;
//    uart2_receivexfer.dataSize = 1;
//    uart_set_handle(USART_2, &uart2_g_lpuartHandle, paw3395_uart2_callback, NULL, 0, &rx2_byte, 1);
//    NVIC_SetPriority(LPUART2_IRQn, 14);
//    uart_rx_irq(USART_2, 1);
    
	  ipsPhone_show(IPS_X_LEFT, IPS_LINE0, PINK,"Waiting OpenMV...");
//    ipsPhone_show(IPS_X_LEFT, IPS_LINE3, YELLOW, "PAW3395 UART2 Ready");
    buzzer_try_send(3);  
}
MSH_CMD_EXPORT(serial_uart_init, serial_uart_init);
