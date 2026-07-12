#ifndef _zf_driver_uart_h_
#define _zf_driver_uart_h_

#include "common.h"
#include "fsl_lpuart.h"

typedef enum
{
    // UART 1 TX 
    UART1_TX_B12 = 16 * 1,

    // UART 2 TX 
    UART2_TX_B18 = 16 * 2,

    // UART 3 TX 
    UART3_TX_B22 = 16 * 3,  UART3_TX_C8,

    // UART 4 TX 
    UART4_TX_C16 = 16 * 4,  UART4_TX_D0,

    // UART 5 TX 
    UART5_TX_C28 = 16 * 5,

    // UART 6 TX 
    UART6_TX_B2  = 16 * 6,

    // UART 7 TX 
    
    // UART 8 TX 
    UART8_TX_B26 = 16 * 8,  UART8_TX_D16,
    
}uart_tx_pin_enum;

typedef enum
{
    // UART 1 RX 
    UART1_RX_B13 = 16 * 1, 
                
    // UART 2 RX  
    UART2_RX_B19 = 16 * 2,
                
    // UART 3 RX  
    UART3_RX_B23 = 16 * 3,  UART3_RX_C9,
                
    // UART 4 RX  
    UART4_RX_C17 = 16 * 4,  UART4_RX_D1,
                
    // UART 5 RX  
    UART5_RX_C29 = 16 * 5,
                
    // UART 6 RX  
    UART6_RX_B3  = 16 * 6,
                
    // UART 7 RX  
                
    // UART 8 RX  
    UART8_RX_B27 = 16 * 8,  UART8_RX_D17,
}uart_rx_pin_enum;

typedef enum
{
    UART_1 = 1,
    UART_2,
    UART_3,
    UART_4,
    UART_5,
    UART_6,
    UART_8 = 8,
}uart_index_enum;


void    uart_write_byte                     (uart_index_enum uartn, const uint8 dat);
void    uart_write_buffer                   (uart_index_enum uartn, const uint8 *buff, uint32 len);
void    uart_write_string                   (uart_index_enum uartn, const char *str);

uint8   uart_read_byte                      (uart_index_enum uartn);
uint8   uart_query_byte                     (uart_index_enum uartn, uint8 *dat);

void    uart_tx_interrupt                   (uart_index_enum uartn, uint32 status);
void    uart_rx_interrupt                   (uart_index_enum uartn, uint32 status);

void    uart_init                           (uart_index_enum uartn, uint32 baud, uart_tx_pin_enum tx_pin, uart_rx_pin_enum rx_pin);

void uart_set_handle(uart_index_enum uartn, lpuart_handle_t *handle, lpuart_transfer_callback_t callback, uint8 *tx_buff, uint32 tx_count, uint8 *rx_buff, uint32 rx_count);



#define COMPATIBLE_WITH_OLDER_VERSIONS  

#ifdef COMPATIBLE_WITH_OLDER_VERSIONS                                           
#define uart_putchar(uart_n, dat)           (uart_write_byte((uart_n), (dat)))
#define uart_putbuff(uart_n, buff, len)     (uart_write_buffer((uart_n), (buff), (len)))
#define uart_putstr(uart_n, str)            (uart_write_string((uart_n), (str)))

#define uart_getchar(uart_n, dat)           (*(dat) = uart_read_byte((uart_n)))
#define uart_query(uart_n, dat)             (uart_query_byte((uart_n), (dat)))

#define uart_tx_irq(uart_n, status)         (uart_tx_interrupt((uart_n), (status)))
#define uart_rx_irq(uart_n, status)         (uart_rx_interrupt((uart_n), (status)))


#endif

#endif