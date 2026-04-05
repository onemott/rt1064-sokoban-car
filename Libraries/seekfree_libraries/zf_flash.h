/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		flash(内置) 
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.28
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30 
 * 修改记录
* 日期              作者                备注
* 2025-07-1        zvz              同步逐飞最新库
 ********************************************************************************************************************/

#ifndef _zf_flash_h
#define _zf_flash_h

#include "common.h"

#define FLASH_BASE_ADDR             (0x70000000)
#define FLASH_PAGE_SIZE             (0x00001000)                                    // 4K (实际是芯片的扇区大小)
#define FLASH_PAGE_NUM              (8)                                             // 一个扇区8个页
#define FLASH_SECTOR_SIZE           (FLASH_PAGE_SIZE * FLASH_PAGE_NUM)              // 32K (实际是芯片块大小)
#define FLASH_OPERATION_TIME_OUT    (0x0FFF)

#define FLASH_PAGE_NUM_DRIVER       (16)
#define FLASH_DATA_BUFFER_SIZE      (FLASH_PAGE_SIZE / sizeof(flash_data_union))    // 自动计算每个页能够存下多少个数据
typedef union                                                                       // 固定的数据缓冲单元格式
{   
    float   float_type;                                                             // float  类型
    uint32  uint32_type;                                                            // uint32 类型
    int32   int32_type;                                                             // int32  类型
    uint16  uint16_type;                                                            // uint16 类型
    int16   int16_type;                                                             // int16  类型
    uint8   uint8_type;                                                             // uint8  类型
    int8    int8_type;                                                              // int8   类型
}flash_data_union;                                                                  // 所有类型数据共用同一个 32bit 地址

extern flash_data_union flash_union_buffer[FLASH_DATA_BUFFER_SIZE];
typedef enum                                                                        // 枚举 Flash 页索引 此枚举定义不允许用户修改
{
    FLASH_PAGE_0,
    FLASH_PAGE_1,
    FLASH_PAGE_2,
    FLASH_PAGE_3,
    FLASH_PAGE_4,
    FLASH_PAGE_5,
    FLASH_PAGE_6,
    FLASH_PAGE_7,
}flash_page_enum;




//-------------------------------------------------------------------------------------------------------------------
//  @brief      使用宏定义对flash进行数据读取
//  @param      sector_num 		需要写入的扇区编号
//  @param      offset	 		地址偏移 偏移1个点 为四个字节 范围0-1023
//  @param      type		 	读取的数据类型
//  @return     				返回给定地址的数据
//  @since      v1.0
//  Sample usage:               flash_read(20,0,uint32);//读取20号扇区偏移0数据类型为uint32
//  @note       需要特别注意的是 RT系列有cache，因此在每次读取flash之前建议SCB_InvalidateDCache();执行改语句清空cache
//              并不是说没读一个数据清空一下，
//-------------------------------------------------------------------------------------------------------------------
#define     flash_read(sector_num, page_num, offset, type)    (*(type *)((uint32)((FLASH_BASE_ADDR + sector_num*FLASH_SECTOR_SIZE + page_num*FLASH_PAGE_SIZE) + (offset*4))))

uint8       flash_check                     (uint32 sector_num, flash_page_enum page_num);
uint8       flash_erase_page                (uint32 sector_num, flash_page_enum page_num);
void        flash_read_page                 (uint32 sector_num, flash_page_enum page_num, uint32 *buf, uint16 len);
uint8       flash_write_page                (uint32 sector_num, flash_page_enum page_num, const uint32 *buf, uint16 len);

void        flash_read_page_to_buffer       (uint32 sector_num, flash_page_enum page_num);
uint8       flash_write_page_from_buffer    (uint32 sector_num, flash_page_enum page_num);
void        flash_buffer_clear              (void);

uint8       flash_init                      (void);

#endif