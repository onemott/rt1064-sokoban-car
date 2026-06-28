// ============================================================================
// DEPRECATED 2026-06-27: 本头文件 (paw3395.h / paw3395.c) 已废弃, 仅保留未清理.
//   - 硬件层面: 小车上不再安装 PAW3395 光流模块.
//   - 软件层面: paw3395_thread_start 全项目无调用方
//     (验证: grep -r 'paw3395_thread_start\|paw3395_init' Project/CODE/ USER/
//      → 仅本文件内自指); 函数定义/线程 entry 全部不参与运行时.
//   - 引脚定义 (SPI3 SCK/MOSI/MISO B0/B1/B2, CS B3) 跟 IMU2 (zf_device_imu963ra_b.h)
//     完全一致! 当前 paw3395 不 init, 不抢 SPI3, 软件层无冲突. 但**严禁**再启用本模块,
//     除非先重映射到另一组引脚, 否则会和 IMU2 撞 SPI3 + CS B3 双重碰撞, 数据线碰撞.
//   - 真删除需同步动 Keil 工程文件 (.uvprojx, CRLF/BOM/XML 元素顺序敏感), 暂留.
//   后续读源码者: 不要在本文件加新声明; 不要调用 paw3395_thread_start;
//   想做光流先改 PAW3395_SPI / PAW3395_CS_PIN 到不冲突的引脚.
// ============================================================================
#ifndef _PAW3395_H_
#define _PAW3395_H_

#include "common.h"
#include "zf_gpio.h"
#include "zf_systick.h"
#include "zf_spi.h"

//==============================================================================
// 硬件接口配置 (SPI3)
//==============================================================================
#define PAW3395_SPI_SPEED       (10 * 1000 * 1000)   // 10MHz
#define PAW3395_SPI             SPI_3
#define PAW3395_SCK_PIN        SPI3_SCK_B0
#define PAW3395_MOSI_PIN       SPI3_MOSI_B1
#define PAW3395_MISO_PIN       SPI3_MISO_B2
#define PAW3395_CS_PIN          B3

//==============================================================================
// 控制引脚
//==============================================================================
#define PAW3395_NRESET_PIN      B9

// CS 控制
#define PAW3395_CS_LOW()        fast_gpio_set(PAW3395_CS_PIN, 0)
#define PAW3395_CS_HIGH()       fast_gpio_set(PAW3395_CS_PIN, 1)

// Reset 控制
#define PAW3395_RESET_LOW()     fast_gpio_set(PAW3395_NRESET_PIN, 0)
#define PAW3395_RESET_HIGH()    fast_gpio_set(PAW3395_NRESET_PIN, 1)

//==============================================================================
// 寄存器地址
//==============================================================================
#define PAW3395_REG_PRODUCT_ID       0x00
#define PAW3395_REG_MOTION           0x02
#define PAW3395_REG_MotionBurst      0x16
#define PAW3395_REG_POWERUPRESET     0x3A

// 寄存器值
#define PAW3395_POWERUPRESET_POWERON 0x5A
#define PAW3395_PRODUCT_ID_EXPECTED  0x51

// 寄存器位定义
#define PAW3395_OP_MODE0              0
#define PAW3395_OP_MODE1              1
#define PAW3395_PG_FIRST              6
#define PAW3395_PG_VALID              7

//==============================================================================
// 时序参数 (单位: 微秒)
//==============================================================================
#define PAW3395_TIMINGS_SRAD          5
#define PAW3395_TIMINGS_SRWSRR        5
#define PAW3395_TIMINGS_SWW           5
#define PAW3395_TIMINGS_SWR           5
#define PAW3395_TIMINGS_NCS_SCLK      1
#define PAW3395_TIMINGS_BEXIT         5

//==============================================================================
// DPI 配置
//==============================================================================
#define PAW3395_DPI_REG_VALUE         0x13  // 1000 DPI
#define PAW3395_CPI_DEFAULT          1000.0f

// 说明: 
// 57.41f 和 58.173f 为实际测量得到的 X/Y 轴校准系数（由实测物理距离与理论值的比值得出）。
// 理论公式为 25.4mm / CPI，加入校准系数后可消除透镜或安装高度误差导致的比例偏移。
#define PAW3395_MM_PER_COUNTY         (25.4f/57.41f/ PAW3395_CPI_DEFAULT)
#define PAW3395_MM_PER_COUNTX         (25.4f/58.173f/ PAW3395_CPI_DEFAULT)

//==============================================================================
// 数据结构
//==============================================================================
typedef struct {
    uint8_t  motion;
    uint8_t  observation;
    int16_t  delta_x;
    int16_t  delta_y;
} PAW3395_Data_t;

//==============================================================================
// 全局累积数据（供外部只读）
//==============================================================================
volatile extern int16_t paw_dx;
volatile extern int16_t paw_dy;
volatile extern float   paw_x_mm;
volatile extern float   paw_y_mm;
volatile extern uint8_t paw_raw_motion;
volatile extern uint8_t paw_raw_observation;
volatile extern int16_t paw_raw_dx;
volatile extern int16_t paw_raw_dy;
volatile extern uint32_t paw_raw_tick_ms;
volatile extern uint32_t paw_raw_seq;
volatile extern uint32_t paw_publish_tick_ms;
volatile extern uint32_t paw_publish_seq;

//==============================================================================
// API 函数
//==============================================================================
uint8_t PAW3395_Init(void);                          // 初始化 (含Product ID校验)
uint8_t PAW3395_ReadMotion(PAW3395_Data_t *data);   // 读取运动数据，返回1=有效运动
void    PAW3395_MotionBurst(PAW3395_Data_t *data);   // Burst读取
void    PAW3395_ReadPixelFrame(uint8_t *pFrame);      // 读取像素帧

void    paw3395_thread_start(void);                    // 启动轮询线程
void    paw3395_reset_position(void);                 // 重置累积位置

#endif // _PAW3395_H_
