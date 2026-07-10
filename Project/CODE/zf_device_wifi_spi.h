#ifndef _zf_device_wifi_spi_h
#define _zf_device_wifi_spi_h

#include "project_compile_switches.h"
#include "common.h"
#include "serial_uart.h"
#ifdef __cplusplus
extern "C" {
#endif

          
#define WIFI_SPI_INDEX              (SPI_1)
#define WIFI_SPI_SPEED              (50 * 1000 * 1000)
#define WIFI_SPI_SCK_PIN            (SPI1_SCK_D12)
#define WIFI_SPI_MOSI_PIN           (SPI1_MOSI_D14)
#define WIFI_SPI_MISO_PIN           (SPI1_MISO_D15)
#define WIFI_SPI_CS_PIN             (D13)
#define WIFI_SPI_INT_PIN            (B17)
#define WIFI_SPI_RST_PIN            (B16)


#define WIFI_SPI_RECVIVE_FIFO_SIZE  (1024)
#define WIFI_SPI_READ_TRANSFER      (1)
#define WIFI_SPI_AUTO_CONNECT       (0)

#if     (WIFI_SPI_AUTO_CONNECT > 2)    
#error "WIFI_SPI_AUTO_CONNECT 只能为 [0,1,2]" 
#else   
	
#if PHOTO_RELAY_ENABLED
	#define WIFI_SPI_TARGET_IP          "192.168.240.21"
#else
	#define WIFI_SPI_TARGET_IP          "192.168.137.1"
#endif

#define WIFI_SPI_TARGET_PORT        "8087"//非vivo流量则8087 192.168.137.44，不然6666 192.168.137.1
#define WIFI_SPI_LOCAL_PORT         "6666"
#endif


#define WIFI_SPI_RECVIVE_SIZE       (32)
#define WIFI_SPI_TRANSFER_SIZE      (4088)

typedef enum
{
    WIFI_SPI_INVALID1               = 0x00,
    WIFI_SPI_RESET                  = 0x01,
    WIFI_SPI_DATA                   = 0x02,
    WIFI_SPI_UDP_SEND               = 0x03,
    WIFI_SPI_CLOSE_SOCKET           = 0x04,
                
    WIFI_SPI_SET_WIFI_INFORMATION   = 0x10,
    WIFI_SPI_SET_SOCKET_INFORMATION = 0x11,
                    
    WIFI_SPI_GET_VERSION            = 0x20,
    WIFI_SPI_GET_MAC_ADDR           = 0x21,
    WIFI_SPI_GET_IP_ADDR            = 0x22,
                    
    WIFI_SPI_REPLY_OK               = 0x80,
    WIFI_SPI_REPLY_ERROR            = 0x81,
                    
    WIFI_SPI_REPLY_DATA_START       = 0x90,
    WIFI_SPI_REPLY_DATA_END         = 0x91,
                    
    WIFI_SPI_REPLY_VERSION          = 0xA0,
    WIFI_SPI_REPLY_MAC_ADDR         = 0xA1,
    WIFI_SPI_REPLY_IP_ADDR          = 0xA2,
    WIFI_SPI_INVALID2               = 0xFF
}wifi_spi_packets_command_enum;             
                
typedef enum                
{               
    WIFI_SPI_IDLE,
    WIFI_SPI_BUSY,
}wifi_spi_state_enum;               
                
                
typedef struct              
{               
    uint8   command;
    uint8   reserve;
    uint16  length;
}wifi_spi_head_struct;              
                
                
typedef struct              
{               
    wifi_spi_head_struct  head;
    uint8 buffer[WIFI_SPI_RECVIVE_SIZE];
}wifi_spi_packets_struct;               
                
                
extern char wifi_spi_version[12];
extern char wifi_spi_mac_addr[20];
extern char wifi_spi_ip_addr_port[25];

uint8   wifi_spi_wifi_connect       (char *wifi_ssid, char *pass_word);
uint8   wifi_spi_socket_connect     (char *transport_type, char *ip_addr, char *port, char *local_port);
uint8   wifi_spi_socket_disconnect  (void);
uint8   wifi_spi_udp_send_now       (void);
uint32  wifi_spi_send_buffer        (const uint8 *buff, uint32 length);
uint8   wifi_spi_send_datagram      (const uint8 *buff, uint32 length);
uint8   wifi_spi_try_send_datagram  (const uint8 *buff, uint32 length);
uint32  wifi_spi_try_send_buffer    (const uint8 *buff, uint32 length);
#if PWA_ENABLED
uint32  wifi_spi_pwa_send_buffer    (const uint8 *buff, uint32 length);
#endif
void    wifi_spi_send_string        (const char *string);
uint32  wifi_spi_read_buffer        (uint8 *buffer, uint32 length);
#if PWA_ENABLED
uint32  wifi_spi_pwa_read_buffer    (uint8 *buffer, uint32 length);
#endif

uint8   wifi_spi_get_mutex(void);       /* RX DIAG: 0=IDLE 1=BUSY */
uint32  wifi_spi_get_fifo_used(void);   /* RX DIAG: wifi_spi_fifo 已用字节数 */
uint8   wifi_spi_get_execution(void);   /* RX DIAG: fifo execution 0=IDLE 1=RESET 2=CLEAR 4=WRITE 8=READ */
uint32  wifi_spi_get_read_calls(void);  /* RX DIAG: read_buffer 调用次数 */
uint32  wifi_spi_get_read_bytes(void);  /* RX DIAG: read_buffer 交给上层的总字节数 */
uint32  wifi_spi_get_data_packets(void);/* RX DIAG: 模块返回 DATA 包次数 */
uint32  wifi_spi_get_wait_timeouts(void);/* RX DIAG: 等待 INT 超时次数 */
#if PWA_ENABLED
uint32  wifi_spi_get_pwa_send_calls(void);/* RX DIAG: PWA send 调用次数 */
uint32  wifi_spi_get_pwa_read_calls(void);/* RX DIAG: PWA read 调用次数 */
uint32  wifi_spi_get_pwa_send_timeouts(void);/* RX DIAG: PWA send 短超时次数 */
uint32  wifi_spi_get_pwa_read_timeouts(void);/* RX DIAG: PWA read 短超时次数 */
uint32  wifi_spi_get_pwa_send_busy_skips(void);/* RX DIAG: PWA send 因 SPI busy 跳过次数 */
uint32  wifi_spi_get_pwa_read_busy_skips(void);/* RX DIAG: PWA read 因 SPI busy 跳过次数 */
#endif
uint8   wifi_spi_get_last_reply_cmd(void);/* RX DIAG: 最后一次模块 reply command */
uint16  wifi_spi_get_last_reply_len(void);/* RX DIAG: 最后一次模块 reply length */
uint8   wifi_spi_get_last_read_byte(uint8 index);/* RX DIAG: 最后交给上层的原始字节 */

uint8  wifi_spi_init                (char *wifi_ssid, char *pass_word);

#ifdef __cplusplus
}
#endif

#endif
