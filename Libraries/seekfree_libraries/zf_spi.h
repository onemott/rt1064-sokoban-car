/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		spi
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.28
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30
 ********************************************************************************************************************/
 
#ifndef _zf_spi_h
#define _zf_spi_h
#include "common.h"
#include "fsl_lpspi.h"

#define SPI_SPEED_PRIORITY                                                      // SPI 通信速度优先

typedef enum                                                                    // 枚举串口引脚 此枚举定义不允许用户修改
{
    // SPI1 引脚 SCK
    SPI1_SCK_D12    = 1 * 16, 
    
    // SPI3 引脚 SCK
    SPI3_SCK_B0     = 3 * 16, SPI3_SCK_B31, 
    
    // SPI4 引脚 SCK
    SPI4_SCK_C3     = 4 * 16, SPI4_SCK_C23 ,
}spi_sck_pin_enum;

typedef enum                                                                    // 枚举串口引脚 此枚举定义不允许用户修改
{
    // SPI1 引脚 MOSI
    SPI1_MOSI_D14   = 1 * 16,
   
    // SPI3 引脚 MOSI
    SPI3_MOSI_B1    = 3 * 16, SPI3_MOSI_B30,
    
    // SPI4 引脚 MOSI
    SPI4_MOSI_C2    = 4 * 16, SPI4_MOSI_C22,
}spi_mosi_pin_enum;

typedef enum                                                                    // 枚举串口引脚 此枚举定义不允许用户修改
{
    SPI_MISO_NULL   = 0xFFFF,                                                   // 不使用硬件 MISO 引脚就填这个
    
    // SPI1 引脚 MISO
    SPI1_MISO_D15   = 1 * 16, 
    
    // SPI3 引脚 MISO
    SPI3_MISO_B2    = 3 * 16, SPI3_MISO_B29,
    
    // SPI4 引脚 MISO
    SPI4_MISO_C1    = 4 * 16, SPI4_MISO_C21,
}spi_miso_pin_enum;

typedef enum                                                                    // 枚举串口引脚 此枚举定义不允许用户修改
{
    SPI_CS_NULL     = 0xFFFF,                                                   // 不使用硬件 CS 引脚就填这个
    
    SPI1_CS0_D13    = 1 * 16 + 2 * 0,
    SPI1_CS2_D26    = 1 * 16 + 2 * 2,
    SPI1_CS3_D27    = 1 * 16 + 2 * 3,
        
    SPI3_CS0_B3     = 3 * 16 + 2 * 0, SPI3_CS0_B28,
        
    SPI4_CS0_C0     = 4 * 16 + 2 * 0, SPI4_CS0_C20 ,
    SPI4_CS1_C19    = 4 * 16 + 2 * 1,
    SPI4_CS2_C18    = 4 * 16 + 2 * 2,
    SPI4_CS3_C27    = 4 * 16 + 2 * 3,
}spi_cs_pin_enum;

typedef enum                                                                    // 枚举 SPI 模式 此枚举定义不允许用户修改
{
    SPI_MODE0,
    SPI_MODE1,
    SPI_MODE2,
    SPI_MODE3,
}spi_mode_enum;

typedef enum                                                                    // 枚举 SPI 位数 此枚举定义不允许用户修改
{
    SPI_8BIT,
    SPI_16BIT,
}spi_bit_enum;

typedef enum                                                                    // 枚举 SPI 编号 此枚举定义不允许用户修改
{
    SPI_1 = 1,
    SPI_3 = 3,
    SPI_4,
    SPI_MAX,
}spi_index_enum;

void        spi_write_8bit                  (spi_index_enum spi_n, const uint8 data);
void        spi_write_8bit_array            (spi_index_enum spi_n, const uint8 *data, uint32 len);

void        spi_write_16bit                 (spi_index_enum spi_n, const uint16 data);
void        spi_write_16bit_array           (spi_index_enum spi_n, const uint16 *data, uint32 len);

void        spi_write_8bit_register         (spi_index_enum spi_n, const uint8 register_name, const uint8 data);
void        spi_write_8bit_registers        (spi_index_enum spi_n, const uint8 register_name, const uint8 *data, uint32 len);

void        spi_write_16bit_register        (spi_index_enum spi_n, const uint16 register_name, const uint16 data);
void        spi_write_16bit_registers       (spi_index_enum spi_n, const uint16 register_name, const uint16 *data, uint32 len);

uint8       spi_read_8bit                   (spi_index_enum spi_n);
void        spi_read_8bit_array             (spi_index_enum spi_n, uint8 *data, uint32 len);

uint16      spi_read_16bit                  (spi_index_enum spi_n);
void        spi_read_16bit_array            (spi_index_enum spi_n, uint16 *data, uint32 len);

uint8       spi_read_8bit_register          (spi_index_enum spi_n, const uint8 register_name);
void        spi_read_8bit_registers         (spi_index_enum spi_n, const uint8 register_name, uint8 *data, uint32 len);

uint16      spi_read_16bit_register         (spi_index_enum spi_n, const uint16 register_name);
void        spi_read_16bit_registers        (spi_index_enum spi_n, const uint16 register_name, uint16 *data, uint32 len);

void        spi_transfer_8bit               (spi_index_enum spi_n, const uint8 *write_buffer, uint8 *read_buffer, uint32 len);
void        spi_transfer_16bit              (spi_index_enum spi_n, const uint16 *write_buffer, uint16 *read_buffer, uint32 len);

void        spi_init                        (spi_index_enum spi_n, spi_mode_enum mode, uint32 baud, spi_sck_pin_enum sck_pin, spi_mosi_pin_enum mosi_pin, spi_miso_pin_enum miso_pin, spi_cs_pin_enum cs_pin);

// 兼容旧版本开源库接口名称
//#define spi_mosi(spi_n, mosi, miso, len)    (spi_transfer_8bit((spi_n), (mosi), (miso), (len)))
void spi_mosi_(spi_index_enum spi_n, spi_cs_pin_enum cs_pin, uint8 *modata, uint8 *midata, uint32 len, uint8 continuous);
void spi_init_(spi_index_enum spi_n, spi_sck_pin_enum sck_pin, spi_mosi_pin_enum mosi_pin, spi_miso_pin_enum miso_pin, spi_cs_pin_enum cs_pin, uint8 mode, uint32 baud);


#endif