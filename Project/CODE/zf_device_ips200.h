#ifndef _zf_device_ips200_h_
#define _zf_device_ips200_h_

#if defined(__cplusplus)
extern "C" {
#endif

#include "common.h"
#include "SEEKFREE_FONT.h"
#include "zf_gpio.h"

#define IPS200_SPI_SPEED                (60 * 1000 * 1000)
#define IPS200_SPI                      (SPI_3           )
#define IPS200_SCL_PIN_SPI              (SPI3_SCK_B0     )
#define IPS200_SDA_PIN_SPI              (SPI3_MOSI_B1    )

#define IPS200_RST_PIN_SPI              (B2 )
#define IPS200_DC_PIN_SPI               (C19)
#define IPS200_CS_PIN_SPI               (B3 )
#define IPS200_BLk_PIN_SPI              (C18)

#define IPS200_DEFAULT_DISPLAY_DIR      (IPS200_PORTAIT)
#define IPS200_DEFAULT_PENCOLOR         (RGB565_WHITE    )
#define IPS200_DEFAULT_BGCOLOR          ( RGB565_BLACK )
#define IPS200_DEFAULT_DISPLAY_FONT     (IPS200_8X16_FONT)

#define IPS200_DATA_ADD1                (PORTB_FAST_DR)
#define IPS200_DATA_ADD2                (PORTD_FAST_DR)

#define IPS200_RST(x)      	            fast_gpio_set(ips_rst_pin,x)
#define IPS200_CS(x)       	            fast_gpio_set(ips_cs_pin,x)
#define IPS200_BL(x)		            fast_gpio_set(ips_bl_pin,x)
#define IPS200_DC(x)                    fast_gpio_set(IPS200_DC_PIN_SPI,x)

typedef enum
{
    IPS200_TYPE_SPI,
}ips200_type_enum;

typedef enum
{
    IPS200_PORTAIT                      = 0,
    IPS200_PORTAIT_180                  = 1,
    IPS200_CROSSWISE                    = 2,
    IPS200_CROSSWISE_180                = 3,
}ips200_dir_enum;

typedef enum
{
    IPS200_6X8_FONT                     = 0,
    IPS200_8X16_FONT                    = 1,
    IPS200_16X16_FONT                   = 2,
}ips200_font_size_enum;

extern  PIN_enum                   ips_cs_pin;

void ips200_fill_rect(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint16_t color);

void    ips200_clear                    (void);
void    ips200_full                     (const uint16 color);
void    ips200_set_dir                  (ips200_dir_enum dir);
void    ips200_set_font                 (ips200_font_size_enum font);
void    ips200_set_color                (const uint16 pen, const uint16 bgcolor);
void    ips200_draw_point               (uint16 x, uint16 y, const uint16 color);
void    ips200_draw_line                (uint16 x_start, uint16 y_start, uint16 x_end, uint16 y_end, const uint16 color);

void    ips200_show_char                (uint16 x, uint16 y, const char dat);
void    ips200_show_string              (uint16 x, uint16 y, const char dat[]);
void    ips200_show_int                 (uint16 x, uint16 y, const int32 dat, uint8 num);
void    ips200_show_uint                (uint16 x, uint16 y, const uint32 dat, uint8 num);
void    ips200_show_float               (uint16 x, uint16 y, const double dat, uint8 num, uint8 pointnum);

void    ips200_show_binary_image        (uint16 x, uint16 y, const uint8 *image, uint16 width, uint16 height, uint16 dis_width, uint16 dis_height);
void    ips200_show_gray_image          (uint16 x, uint16 y, const uint8 *image, uint16 width, uint16 height, uint16 dis_width, uint16 dis_height, uint8 threshold);
void    ips200_show_rgb565_image        (uint16 x, uint16 y, const uint16 *image, uint16 width, uint16 height, uint16 dis_width, uint16 dis_height, uint8 color_mode);

void    ips200_show_wave                (uint16 x, uint16 y, const uint16 *wave, uint16 width, uint16 value_max, uint16 dis_width, uint16 dis_value_max);
void    ips200_show_chinese             (uint16 x, uint16 y, uint8 size, const uint8 *chinese_buffer, uint8 number, const uint16 color);

#define ips200_displayimage03x(p, width, height)        (ips200_show_gray_image(0, 0, (p), MT9V03X_W, MT9V03X_H, (width), (height), 0))

void    ips200_init                     (void);

#if defined(__cplusplus)
}
#endif

#endif
