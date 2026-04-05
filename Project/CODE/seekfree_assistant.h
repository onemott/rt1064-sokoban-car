
#ifndef _seekfree_assistant_h_
#define _seekfree_assistant_h_


#include "common.h"


#define SEEKFREE_ASSISTANT_SET_PARAMETR_ENABLE      ( 1 )



#define SEEKFREE_ASSISTANT_BUFFER_SIZE              ( 0x80 )
    
#define SEEKFREE_ASSISTANT_SET_OSCILLOSCOPE_COUNT   ( 0x08 )
    
#define SEEKFREE_ASSISTANT_SET_PARAMETR_COUNT       ( 0x08 )
    
#define SEEKFREE_ASSISTANT_CAMERA_MAX_BOUNDARY      ( 0x08 )
    
#define SEEKFREE_ASSISTANT_SEND_HEAD                ( 0xAA )
    
#define SEEKFREE_ASSISTANT_CAMERA_FUNCTION          ( 0x02 )
#define SEEKFREE_ASSISTANT_CAMERA_DOT_FUNCTION      ( 0x03 )
#define SEEKFREE_ASSISTANT_CAMERA_OSCILLOSCOPE      ( 0x10 )
    
#define SEEKFREE_ASSISTANT_RECEIVE_HEAD             ( 0x55 )
    
#define SEEKFREE_ASSISTANT_RECEIVE_SET_PARAMETER    ( 0x20 )


typedef enum
{

    SEEKFREE_ASSISTANT_OV7725_BIN = 1,
    SEEKFREE_ASSISTANT_MT9V03X,
    SEEKFREE_ASSISTANT_SCC8660,


    SEEKFREE_ASSISTANT_BINARY = 1,
    SEEKFREE_ASSISTANT_GRAY,
    SEEKFREE_ASSISTANT_RGB565,
}seekfree_assistant_image_type_enum;

typedef enum
{

    X_BOUNDARY,     
    Y_BOUNDARY,     
    XY_BOUNDARY,    
    NO_BOUNDARY,    
}seekfree_assistant_boundary_type_enum;

typedef struct
{
    uint8 head;                                                 
    uint8 channel_num;                                          
    uint8 check_sum;                                            
    uint8 length;                                               
    float data[SEEKFREE_ASSISTANT_SET_OSCILLOSCOPE_COUNT];      
}seekfree_assistant_oscilloscope_struct;


typedef struct
{
    uint8 head;                                                 
    uint8 function;                                             
    uint8 camera_type;                                          
    uint8 length;                                               
    uint16 image_width;                                         
    uint16 image_height;                                        
}seekfree_assistant_camera_struct;          
            
            
typedef struct          
{           
    uint8 head;                                                 
    uint8 function;                                             
    uint8 dot_type;                                             
    uint8 length;                                               
    uint16 dot_num;                                             
    uint8  valid_flag;                                          
    uint8  reserve;                                             
}seekfree_assistant_camera_dot_struct;          
            
typedef struct          
{           
    void *image_addr;                                           
    uint16 width;                                               
    uint16 height;                                              
    seekfree_assistant_image_type_enum camera_type;             
    void *boundary_x[SEEKFREE_ASSISTANT_CAMERA_MAX_BOUNDARY];   
    void *boundary_y[SEEKFREE_ASSISTANT_CAMERA_MAX_BOUNDARY];   
}seekfree_assistant_camera_buffer_struct;

typedef struct
{
    uint8 head;                                                 
    uint8 function;                                             
    uint8 channel;                                              
    uint8 check_sum;                                            
    float data;                                                 
}seekfree_assistant_parameter_struct;

typedef uint32 (*seekfree_assistant_transfer_callback_function) (const uint8 *buff, uint32 length);
typedef uint32 (*seekfree_assistant_receive_callback_function)  (uint8 *buff, uint32 length);

extern seekfree_assistant_oscilloscope_struct                   seekfree_assistant_oscilloscope_data;                                               
extern float                                                    seekfree_assistant_parameter[SEEKFREE_ASSISTANT_SET_PARAMETR_COUNT];                
extern vuint8                                                   seekfree_assistant_parameter_update_flag[SEEKFREE_ASSISTANT_SET_PARAMETR_COUNT];    
    
    
void    seekfree_assistant_oscilloscope_send                    (seekfree_assistant_oscilloscope_struct *seekfree_assistant_oscilloscope);
void    seekfree_assistant_camera_information_config            (seekfree_assistant_image_type_enum camera_type, void *image_addr, uint16 width, uint16 height);
void    seekfree_assistant_camera_boundary_config               (seekfree_assistant_boundary_type_enum boundary_type, uint16 dot_num, void *dot_x1, void *dot_x2, void *dot_x3, void *dot_y1, void *dot_y2, void *dot_y3);
void    seekfree_assistant_camera_send                          (void);
void    seekfree_assistant_data_analysis                        (void);



#endif
