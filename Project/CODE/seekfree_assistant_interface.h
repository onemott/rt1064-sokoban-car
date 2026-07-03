#ifndef _seekfree_assistant_interface_h_
#define _seekfree_assistant_interface_h_



typedef enum
{
    SEEKFREE_ASSISTANT_WIFI_SPI,
    SEEKFREE_ASSISTANT_CUSTOM,
}seekfree_assistant_transfer_device_enum;


void    seekfree_assistant_interface_init   (seekfree_assistant_transfer_device_enum transfer_device);



#endif
