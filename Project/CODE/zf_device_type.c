#include "zf_device_type.h"


camera_type_enum    camera_type                     = NO_CAMERE;
callback_function   camera_uart_handler             = type_default_callback;

camera_type_enum    flexio_camera_type              = NO_CAMERE;
callback_function   flexio_camera_vsync_handler     = type_default_callback;
callback_function   flexio_camera_uart_handler      = type_default_callback;

wireless_type_enum  wireless_type                   = NO_WIRELESS;
callback_function   wireless_module_uart_handler    = type_default_callback;
callback_function   wireless_module_spi_handler     = type_default_callback;

tof_type_enum       tof_type                        = NO_TOF;
callback_function   tof_module_exti_handler         = type_default_callback;

void type_default_callback(void)
{
}

void  set_camera_type (camera_type_enum type_set, callback_function vsync_callback, callback_function dma_callback, callback_function uart_callback)
{
    camera_type = type_set;
    camera_uart_handler = ((uart_callback == NULL) ? (type_default_callback) : (uart_callback));
}

void set_flexio_camera_type (camera_type_enum type_set, callback_function vsync_callback, callback_function dma_callback, callback_function uart_callback)
{
    flexio_camera_type = type_set;
    flexio_camera_uart_handler = ((uart_callback == NULL) ? (type_default_callback) : (uart_callback));
    flexio_camera_vsync_handler = ((vsync_callback == NULL) ? (type_default_callback) : (vsync_callback));
}

void set_wireless_type (wireless_type_enum type_set, callback_function wireless_callback)
{
    wireless_type = type_set;
    if(WIFI_SPI == wireless_type)
    {
        wireless_module_spi_handler = ((wireless_callback == NULL) ? (type_default_callback) : (wireless_callback));
    }
    else
    {
        wireless_module_uart_handler = ((wireless_callback == NULL) ? (type_default_callback) : (wireless_callback));
    }
}

void set_tof_type (tof_type_enum type_set, callback_function exti_callback)
{
    tof_type = type_set;
    tof_module_exti_handler = ((exti_callback == NULL) ? (type_default_callback) : (exti_callback));
}
