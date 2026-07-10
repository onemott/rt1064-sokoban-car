#ifndef _WIFI_SPI_h_
#define _WIFI_SPI_h_
#include "common.h"
#include "serial_uart.h"

//#define WIFI_SSID         "KINDA0"      //KINDA LNX0495 ZVVZ
//#define WIFI_PASSWORD     "88888888"  //  liunaixuan mimashikinda


#if PHOTO_RELAY_ENABLED
	#define WIFI_SSID         "ZVVZ"      //注意打开2.4GHZ
	#define WIFI_PASSWORD     "mimashizvvz"  //  liunaixuan mimashikinda
#else
	#define WIFI_SSID         "KINDA"      //   KINDA KINDA0  ZVVZ
	#define WIFI_PASSWORD     "mimashikinda"  //    mimashikinda 88888888 mimashizvvz
#endif


// Color Definitions (RGB565)
#define RED         0xF800    // 红色
#define GREEN       0x07E0    // 绿色
#define BLUE        0x001F    // 蓝色
#define WHITE       0xFFFF    // 白色
#define BLACK       0x0000    // 黑色
#define YELLOW      0xFFE0    // 黄色
#define CYAN        0x07FF    // 青色
#define MAGENTA     0xF81F    // 品红/洋红
#define GRAY        0x8430    // 灰色
#define ORANGE      0xFD20    // 橙色
#define PURPLE      0x780F    // 紫色 (0x800080)
#define PINK        0xFB56    // 粉色 (Hot Pink: 0xFF69B4)
#define DEEP_PINK   0xF8B2    // 深粉色 (Deep Pink: 0xFF1493)

// Display Layout Constants (for Android Virtual Screen)
// Android side uses 14sp font, approx height 40-50px
#define IPS_LINE_H      50      // 行高
#define IPS_Y_OFFSET    20      // 起始Y偏移
//实测汉字宽45，数字、字符宽30
// Y Coordinates (Rows 0-15)
#define IPS_LINE0       (IPS_Y_OFFSET + 0 * IPS_LINE_H)
#define IPS_LINE1       (IPS_Y_OFFSET + 1 * IPS_LINE_H)
#define IPS_LINE2       (IPS_Y_OFFSET + 2 * IPS_LINE_H)
#define IPS_LINE3       (IPS_Y_OFFSET + 3 * IPS_LINE_H)
#define IPS_LINE4       (IPS_Y_OFFSET + 4 * IPS_LINE_H)
#define IPS_LINE5       (IPS_Y_OFFSET + 5 * IPS_LINE_H)
#define IPS_LINE6       (IPS_Y_OFFSET + 6 * IPS_LINE_H)
#define IPS_LINE7       (IPS_Y_OFFSET + 7 * IPS_LINE_H)
#define IPS_LINE8       (IPS_Y_OFFSET + 8 * IPS_LINE_H)
#define IPS_LINE9       (IPS_Y_OFFSET + 9 * IPS_LINE_H)
#define IPS_LINE10       (IPS_Y_OFFSET + 10 * IPS_LINE_H)
#define IPS_LINE11       (IPS_Y_OFFSET + 11 * IPS_LINE_H)
#define IPS_LINE12       (IPS_Y_OFFSET + 12 * IPS_LINE_H)
#define IPS_LINE13       (IPS_Y_OFFSET + 13 * IPS_LINE_H)
#define IPS_LINE14       (IPS_Y_OFFSET + 14 * IPS_LINE_H) // main.c Classic 错误诊断独占
#define IPS_LINE15       (IPS_Y_OFFSET + 15 * IPS_LINE_H)
#define IPS_LINE16       (IPS_Y_OFFSET + 16 * IPS_LINE_H)
#define IPS_LINE17       (IPS_Y_OFFSET + 17 * IPS_LINE_H)
#define IPS_LINE18       (IPS_Y_OFFSET + 18 * IPS_LINE_H)
#define IPS_LINE19       (IPS_Y_OFFSET + 19 * IPS_LINE_H)
#define IPS_LINE20       (IPS_Y_OFFSET + 20 * IPS_LINE_H)
#define IPS_LINE21       (IPS_Y_OFFSET + 21 * IPS_LINE_H)
#define IPS_LINE22       (IPS_Y_OFFSET + 22 * IPS_LINE_H)
#define IPS_LINE23       (IPS_Y_OFFSET + 23 * IPS_LINE_H)

// X Coordinates (Columns)
#define IPS_X_LEFT      100      // 左侧对齐
#define IPS_X_MID       300     // 中间位置 (假设屏幕宽约360px)
#define IPS_X_RIGHT     600     // 右侧 (用于短文本)

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int lx;
    int ly;
    int rx;
    int ry;
} JoystickData;

extern JoystickData joystick_data;

int parse_joystick_command(const char *command, JoystickData *data);

void ipsPhone_show(uint16 x, uint16 y, uint16 color, const char *fmt, ...);
void ipsPhone_try_show(uint16 x, uint16 y, uint16 color, const char *fmt, ...);
void wifi_spi_send_map(const char* map_data);
void wifi_spi_queue_map(const char* map_data, uint8 notify_received);
uint8 wifi_spi_queue_datagram(const uint8 *data, uint16 length);
uint32 wifi_spi_get_queue_drop_count(void);
uint32 wifi_spi_get_ips_replace_count(void);
void wifi_spi_send_car(int r, int c, float dr, float dc);
void wifi_spi_send_pos(float x, float y);

void wifi_spi_demo(void) ;

#ifdef __cplusplus
}
#endif

#endif
