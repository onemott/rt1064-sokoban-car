#ifndef _zf_device_mt9v03x_h_
#define _zf_device_mt9v03x_h_
#include "headfile.h"
//--------------------------------------------------------------------------------------------------
//--------------------------------------------------------------------------------------------------
#define MT9V03X_COF_UART        (UART_5     )
#define MT9V03X_COF_BAUR        (9600       )
#define MT9V03X_COF_UART_TX     (UART5_RX_C29)
#define MT9V03X_COF_UART_RX     (UART5_TX_C28)

#define MT9V03X_COF_IIC_DELAY   (800)
#define MT9V03X_COF_IIC_SCL     (C29)
#define MT9V03X_COF_IIC_SDA     (C28)

#define MT9V03X_PCLK_PIN        (CSI_PIXCLK_B20)
#define MT9V03X_VSYNC_PIN       (CSI_VSYNC_B22)

#define MT9V03X_INIT_TIMEOUT    (0x0080)

//--------------------------------------------------------------------------------------------------
//--------------------------------------------------------------------------------------------------
#define MT9V03X_W               (188)
#define MT9V03X_H               (120)
#define MT9V03X_IMAGE_SIZE      (MT9V03X_W * MT9V03X_H)

#define MT9V03X_AUTO_EXP_DEF    (0  )
#define MT9V03X_EXP_TIME_DEF    (512)
#define MT9V03X_FPS_DEF         (50 )
#define MT9V03X_LR_OFFSET_DEF   (0  )
#define MT9V03X_UD_OFFSET_DEF   (0  )
#define MT9V03X_GAIN_DEF        (32 )
#define MT9V03X_PCLK_MODE_DEF   (0  )

typedef enum
{
    MT9V03X_INIT = 0,
    MT9V03X_AUTO_EXP,
    MT9V03X_EXP_TIME,
    MT9V03X_FPS,
    MT9V03X_SET_COL,
    MT9V03X_SET_ROW,
    MT9V03X_LR_OFFSET,
    MT9V03X_UD_OFFSET,
    MT9V03X_GAIN,
    MT9V03X_PCLK_MODE,
    MT9V03X_CONFIG_FINISH,

    MT9V03X_COLOR_GET_WHO_AM_I = 0xEF,
    MT9V03X_SET_EXP_TIME = 0XF0,
    MT9V03X_GET_STATUS,
    MT9V03X_GET_VERSION,

    MT9V03X_SET_ADDR = 0XFE,
    MT9V03X_SET_DATA
}m9v03x_cmd_enum;

typedef enum
{
    MT9V03X_UART,
    MT9V03X_SCCB,
}m9v03x_type_enum;

extern vuint8   mt9v03x_finish_flag;
extern uint8    (*mt9v03x_image)[MT9V03X_W];

uint16      mt9v03x_get_version         (void);
uint8       mt9v03x_set_exposure_time   (uint16 light);
uint8       mt9v03x_set_reg             (uint8 addr, uint16 data);

uint8       mt9v03x_init                (void);

#endif
