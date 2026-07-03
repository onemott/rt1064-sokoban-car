
#include "common.h"
#include "zf_common_fifo.h"
#include "zf_device_wifi_spi.h"
#include "seekfree_assistant.h"
#include "seekfree_assistant_interface.h"

extern seekfree_assistant_transfer_callback_function   seekfree_assistant_transfer_callback;    
extern seekfree_assistant_receive_callback_function    seekfree_assistant_receive_callback;     


 __attribute__((weak)) uint32 seekfree_assistant_transfer (const uint8 *buff, uint32 length)
{
    
    return length;
}

 __attribute__((weak)) uint32 seekfree_assistant_receive (uint8 *buff, uint32 length)
{
    return 0;
}

 __attribute__((weak)) void seekfree_assistant_interface_init (seekfree_assistant_transfer_device_enum transfer_device)
{
    switch(transfer_device)
    {
        
        case SEEKFREE_ASSISTANT_WIFI_SPI:
        {
            seekfree_assistant_transfer_callback = wifi_spi_send_buffer;
            seekfree_assistant_receive_callback = wifi_spi_read_buffer;
        }break;
        
        case SEEKFREE_ASSISTANT_CUSTOM:
        {         
            // 
            
        }break;
    }
}
