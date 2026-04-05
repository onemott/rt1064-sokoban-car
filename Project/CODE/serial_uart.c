#include "My_all_headfile.h" 
#include "WIFI_SPI.h"
#include <stdio.h>

extern void semantic_notify_identification(char id);

void openmv_request_identification(void) {
    uart_putstr(USART_4, (const int8*)"#REQ_ID#\n");
}

extern void semantic_preview_map_openmv(const char* map_16x12);
extern void semantic_solve_openmv_path(const char* map_16x12);
extern void semantic_preview_map_openmv_wifi(const char* map_16x12);
extern void semantic_solve_openmv_path_wifi(const char* map_16x12);
extern void semantic_update_map_cache(const char* map_data);
extern void semantic_init_pos_from_map(const char* map_data);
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
static volatile bool openmv_map_ready = false;
static volatile bool openmv_map_busy = false;
static char openmv_map_buf[256];
static char openmv_last_map[256];
static bool openmv_last_valid = false;
static volatile bool openmv_car_ready = false;
static char openmv_car_buf[64];

// 向量偏差
float openmv_vec_row = 0.0f;
float openmv_vec_col = 0.0f;
// OpenMV 反馈的小车坐标
int openmv_car_row = 0;
int openmv_car_col = 0;
float openmv_car_dr = 0.0f;
float openmv_car_dc = 0.0f;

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
                if (!openmv_map_busy) {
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
            // 2. 处理偏差向量 VEC:
            else if (strncmp(rx8_line_buf, "VEC:", 4) == 0) {
                float r, c;
                if (sscanf(rx8_line_buf + 4, "%f,%f", &r, &c) == 2) {
                    openmv_vec_row = r;
                    openmv_vec_col = c;
                    // 使用 ipsPhone_show 显示接收到的偏差
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW, "VEC:%.2f,%.2f", r, c);
                }
            }
            // 3. 处理小车坐标与偏差 CAR: / VEC:
            else if (strncmp(rx8_line_buf, "CAR:", 4) == 0) {
                int r = 0, c = 0;
                float dr = 0.0f, dc = 0.0f;
                if (sscanf(rx8_line_buf, "CAR:%d,%d;VEC:%f,%f", &r, &c, &dr, &dc) == 4) {
                    // 坐标归一化：OpenMV 发来的是 1 基坐标 (1~12, 1~16)，转换为 0 基坐标 (0~11, 0~15)
                    r -= 1;
                    c -= 1;

                    // 更新全局变量
                    openmv_car_row = r;
                    openmv_car_col = c;
                    openmv_car_dr = dr;
                    openmv_car_dc = dc;
                    
                    // 实时转发给APP更新地图
                    wifi_spi_send_car(r, c, dr, dc);
                    // 显示小车位置和偏差
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE1, YELLOW, "小车:%d,%d\n位置偏差:%.2f,%.2f", r, c, dr, dc);
                }
            }
            // 4. 处理位置匹配响应 $MATCH$
            else if (strncmp(rx8_line_buf, "$MATCH$", 7) == 0) {
                position_check_response_type = 1;
                position_check_response_ready = true;
                ipsPhone_show(IPS_X_LEFT, IPS_LINE0, GREEN, "CHECK MATCH");
            }
            // 5. 处理位置不匹配响应 $MISMATCH$r,c
            else if (strncmp(rx8_line_buf, "$MISMATCH$", 10) == 0) {
                int r = 0, c = 0;
                if (sscanf(rx8_line_buf + 10, "%d,%d", &r, &c) == 2) {
                    position_check_real_row = r;
                    position_check_real_col = c;
                    position_check_response_type = 2;
                    position_check_response_ready = true;
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, RED, "CHECK MIS:%d,%d", r, c);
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
            if (strncmp((char *)uart4_rx_buf, "ID:", 3) == 0) {
                char id = uart4_rx_buf[3];
                if ((id >= 'A' && id <= 'Z') || (id >= '0' && id <= '9')) {
                    semantic_notify_identification(id);
                    buzzer_try_send(1);
                    ipsPhone_show(IPS_X_LEFT, IPS_LINE2, CYAN, "识别结果: %c", id);
                }
            }
        }

        if (openmv_map_ready) {
            rt_enter_critical();
            strncpy(local_buf, openmv_map_buf, sizeof(local_buf) - 1);
            local_buf[sizeof(local_buf) - 1] = '\0';
            openmv_map_ready = false;
            openmv_map_busy = false;
            rt_exit_critical();
            if (openmv_last_valid && strcmp(local_buf, openmv_last_map) == 0) {
                uart_putstr(USART_8, (const int8*)"OK\n");
                //semantic_preview_map_openmv(local_buf);
                //semantic_solve_openmv_path(local_buf);//---------全自动
                //semantic_preview_map_openmv_wifi(local_buf);
                wifi_spi_send_map(local_buf);
                semantic_update_map_cache(local_buf); // Cache for manual trigger
                semantic_init_pos_from_map(local_buf); // Update initial position
                //semantic_solve_openmv_path_wifi(local_buf);
								ipsPhone_show(IPS_X_LEFT, IPS_LINE0, PINK, "已收到地图");
                openmv_last_valid = false;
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
 uint16 y_coord_counter = 0;
 uint8 confer_push_tip = 0;
 uint8 y_coord_counter_once = 0;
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
