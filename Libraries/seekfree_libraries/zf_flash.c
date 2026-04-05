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
 * @since      zvz   			和最新库一致20250701
 ********************************************************************************************************************/

#include "My_all_headfile.h" 

flexspi_nor_config_t config;
uint32 flash_instance = 1;
flash_data_union flash_union_buffer[FLASH_DATA_BUFFER_SIZE];               // FLASH 操作的数据缓冲区


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     校验 FLASH 是否有数据
// 参数说明     sector_num      需要写入的扇区编号 参数范围 <0 - 127>
// 参数说明     page_num        当前扇区页的编号   参数范围 <FLASH_PAGE_0-FLASH_PAGE_7>
// 返回参数     uint8           1-有数据 0-没有数据 如果需要对有数据的区域写入新的数据则应该对所在扇区进行擦除操作
// 使用示例     flash_check(FLASH_SECTION_127, FLASH_PAGE_3);
//  @since      zvz   			和最新库一致20250701
//-------------------------------------------------------------------------------------------------------------------
uint8 flash_check (uint32 sector_num, flash_page_enum page_num)
{
    uint16 i;
    
    status_t state = kStatus_Success;
    DCACHE_CleanInvalidateByRange(FLASH_BASE_ADDR + sector_num * FLASH_SECTOR_SIZE + page_num * FLASH_PAGE_SIZE, FLASH_PAGE_SIZE);//读取flash前，最好先清空缓存
    
    for(i=0; i<FLASH_PAGE_SIZE/4; i++)
    {
        if(0xFFFFFFFF != flash_read(sector_num, page_num, i, uint32))
        {
            state =  kStatus_Fail;//flash需要擦除
            break;
        }
    }
    
    return state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     擦除扇区
// 参数说明     sector_num      需要擦除的扇区编号 参数范围 <0 - 127>
// 参数说明     page_num        当前扇区页的编号   参数范围 <FLASH_PAGE_0-FLASH_PAGE_7>
// 返回参数     uint8           1-表示失败 0-表示成功
// 使用示例     flash_erase_page(FLASH_SECTION_127, FLASH_PAGE_3);
// 备注信息     函数名称虽然是擦除页，实际上是擦除的一个删除，在这个驱动中是将扇区当做页来使用的
//-------------------------------------------------------------------------------------------------------------------
uint8 flash_erase_page (uint32 sector_num, flash_page_enum page_num)
{
    uint32 primask;
    status_t state = kStatus_Success;
    primask = interrupt_global_disable();
    state = rom_api_flexspi_nor_flash_erase(flash_instance, &config, sector_num * FLASH_SECTOR_SIZE + page_num * FLASH_PAGE_SIZE, FLASH_PAGE_SIZE);
    interrupt_global_enable(primask);
    if(state != kStatus_Success)
    {
        state = kStatus_Fail;
    }
    
    return state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取一页
// 参数说明     sector_num      需要读取的扇区编号 参数范围 <0 - 127>
// 参数说明     page_num        当前扇区页的编号   参数范围 <FLASH_PAGE_0-FLASH_PAGE_7>
// 参数说明     buf             需要读取的数据地址   传入的数组类型必须为uint32
// 参数说明     len             需要写入的数据长度   参数范围 1-1024
// 返回参数     void
// 使用示例     flash_read_page(FLASH_SECTION_127, FLASH_PAGE_3, data_buffer, 256);
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
void flash_read_page (uint32 sector_num, flash_page_enum page_num, uint32 *buf, uint16 len)
{
    DCACHE_CleanInvalidateByRange(FLASH_BASE_ADDR + sector_num * FLASH_SECTOR_SIZE, len * 4);//读取flash前，最好先清空缓存
    
    rom_api_flexspi_nor_flash_read(flash_instance, &config, buf, sector_num * FLASH_SECTOR_SIZE + page_num * FLASH_PAGE_SIZE, len * 4);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     编程一页
// 参数说明     sector_num      需要写入的扇区编号 参数范围 <0 - 127>
// 参数说明     page_num        当前扇区页的编号   参数范围 <FLASH_PAGE_0-FLASH_PAGE_7>
// 参数说明     buf             需要写入的数据地址   传入的数组类型必须为uint32
// 参数说明     len             需要写入的数据长度   参数范围 1-1024
// 返回参数     uint8           1-表示失败 0-表示成功
// 使用示例     flash_write_page(FLASH_SECTION_127, FLASH_PAGE_3, data_buffer, 256);
//  @since      zvz   			和最新库一致20250701
//-------------------------------------------------------------------------------------------------------------------
uint8 flash_write_page (uint32 sector_num, flash_page_enum page_num, const uint32 *buf, uint16 len)
{
#define PAGE_BUFFER_SIZE 64                                                     // 定义写入缓冲区的大小
    uint8 i = 0;
    uint32 primask;
    status_t state = kStatus_Success;
    flash_data_union block[PAGE_BUFFER_SIZE] = {0};                             // 每次写入需要写入64个uint32数据
    
    assert(len <= FLASH_DATA_BUFFER_SIZE);                                   // 判断是否大于一页的大小 1024个uint32数据         
    
    if(flash_check(sector_num, page_num))                                       // 判断是否有数据 这里是冗余的保护 防止有人没擦除就写入
    {
        flash_erase_page(sector_num, page_num);                                 // 擦除这一页
    }
    
    for(i=0; i < (len / PAGE_BUFFER_SIZE); i++)                                 // 写入用户数据
    {
        primask = interrupt_global_disable();
                                                                                // 循环写入用户数据
        state = rom_api_flexspi_nor_flash_page_program(flash_instance, &config, sector_num * FLASH_SECTOR_SIZE + page_num * FLASH_PAGE_SIZE + (i * (FLASH_PAGE_SIZE / FLASH_PAGE_NUM_DRIVER)),(uint32 *)(buf+i * PAGE_BUFFER_SIZE));
        interrupt_global_enable(primask);
        if(state != kStatus_Success)
        {
            state = kStatus_Fail;
            break;
        }
    }
    if(0 != len % PAGE_BUFFER_SIZE)                                             // 判断长度如果不是缓冲区大小的整数倍
    {
        memset(block, 0, sizeof(block));                                        // 清空缓冲区
                                                                                // 将用户数据超过缓冲区整数倍部分的最后数据传入缓冲区，并补0
        memcpy(block, (uint32 *)(buf + (i * PAGE_BUFFER_SIZE)), (len - (i * PAGE_BUFFER_SIZE)) * 4);
        primask = interrupt_global_disable();
                                                                                // 写入缓冲区数据
        state = rom_api_flexspi_nor_flash_page_program(flash_instance, &config, sector_num * FLASH_SECTOR_SIZE + page_num * FLASH_PAGE_SIZE + (i * (FLASH_PAGE_SIZE / FLASH_PAGE_NUM_DRIVER)),(uint32 *)block);
        interrupt_global_enable(primask);
        if(state != kStatus_Success)
        {
            state = kStatus_Fail;
        }
    }
    return state;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从指定 FLASH 的扇区的指定页码读取数据到缓冲区
// 参数说明     sector_num      需要读取的扇区编号 参数范围 <0 - 127>
// 参数说明     page_num        当前扇区页的编号   参数范围 <FLASH_PAGE_0-FLASH_PAGE_7>
// 返回参数     void
// 使用示例     flash_read_page_to_buffer(FLASH_SECTION_127, FLASH_PAGE_3);
// 备注信息     @since      zvz   和最新库一致20250701
//-------------------------------------------------------------------------------------------------------------------
void flash_read_page_to_buffer (uint32 sector_num, flash_page_enum page_num)
{
    DCACHE_CleanInvalidateByRange(FLASH_BASE_ADDR + sector_num * FLASH_SECTOR_SIZE, FLASH_PAGE_SIZE);//读取flash前，最好先清空缓存
    
    rom_api_flexspi_nor_flash_read(flash_instance, &config, (uint32 *)&flash_union_buffer[0], sector_num * FLASH_SECTOR_SIZE + page_num * FLASH_PAGE_SIZE, FLASH_PAGE_SIZE);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     向指定 FLASH 的扇区的指定页码写入缓冲区的数据
// 参数说明     sector_num      需要写入的扇区编号 参数范围 <0 - 127>
// 参数说明     page_num        当前扇区页的编号   参数范围 <FLASH_PAGE_0-FLASH_PAGE_7>
// 返回参数     uint8           1-表示失败 0-表示成功
// 使用示例     flash_write_page_from_buffer(FLASH_SECTION_127, FLASH_PAGE_3);
// 备注信息     @since      zvz   和最新库一致20250701
//-------------------------------------------------------------------------------------------------------------------
uint8 flash_write_page_from_buffer (uint32 sector_num, flash_page_enum page_num)
{
    uint32 primask;
    status_t state = kStatus_Success;
    primask = interrupt_global_disable();
    flash_write_page(sector_num, page_num, (const uint32 *)&flash_union_buffer[0], FLASH_DATA_BUFFER_SIZE);
    interrupt_global_enable(primask);
    return state;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清空数据缓冲区
// 参数说明     void
// 返回参数     void
// 使用示例     flash_buffer_clear();
// 备注信息     @since      zvz   和最新库一致20250701
//-------------------------------------------------------------------------------------------------------------------
void flash_buffer_clear (void)
{
	 memset(flash_union_buffer, 0xFF, FLASH_PAGE_SIZE);

}
//-------------------------------------------------------------------------------------------------------------------
//  @brief      flash初始化
//  @param      void 		
//  @return     				返回1有表示失败  返回0表示成功
//  @since      zvz   和最新库一致20250701
//  Sample usage:               
//-------------------------------------------------------------------------------------------------------------------
uint8 flash_init(void)
{
	serial_nor_config_option_t option;

    option.option0.U = 0xC0000008; // QuadSPI NOR, Frequency: 133MHz
    
    rom_api_init();
    if(rom_api_flexspi_nor_get_config(flash_instance, &config, &option) !=  kStatus_Success)
    {
        return kStatus_Fail;
    }
    return kStatus_Success;
}


