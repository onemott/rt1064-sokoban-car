#ifndef _zf_device_camera_h_
#define _zf_device_camera_h_

#include "zf_common_fifo.h"
#include "zf_driver_uart.h"

#define CAMERA_RECEIVER_BUFFER_SIZE         8
extern fifo_struct camera_receiver_fifo;
extern uint8 camera_receiver_buffer[CAMERA_RECEIVER_BUFFER_SIZE];

extern  uint8 camera_send_image_frame_header[4];

void    camera_send_image                   (uart_index_enum uartn, const uint8 *image_addr, uint32 image_size);

void    camera_fifo_init                    (void);

#endif