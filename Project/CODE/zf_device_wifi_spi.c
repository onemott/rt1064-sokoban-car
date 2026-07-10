#include "zf_device_wifi_spi.h"
#include "rthw.h"
#include "zf_spi.h"
#include "zf_gpio.h"
#include "zf_systick.h"
#include "function.h"
#include "zf_common_fifo.h"
#include "parameter_wifi_adjustment.h"
#define WIFI_CONNECT_TIME_OUT       10000       // 单位毫秒
#define SOCKET_CONNECT_TIME_OUT     50000       // 单位毫秒
#define OTHER_TIME_OUT              1000        // 单位毫秒
#define PWA_TIME_OUT                1           // 单位毫秒: PWA 回调短超时, 防止调参线程被 WiFi-SPI 长时间卡住
#define PWA_DRAIN_PACKET_MAX        2           // PWA 单次收发最多顺手清理的 DATA_START 包数量
#define WIFI_SPI_DRAIN_PACKET_MAX   8           // 普通收发单轮最多清理包数，防止持续 DATA_START 形成无界循环
#define WIFI_SPI_ASYNC_TIME_OUT     2           // 异步遥测单阶段短超时，失败交给上层重试/丢弃

char wifi_spi_version[12];                      // 保存模块固件版本信息
char wifi_spi_mac_addr[20];                     // 保存模块MAC地址信息
char wifi_spi_ip_addr_port[25];                 // 保存模块IP地址与端口信息

static fifo_struct  wifi_spi_fifo;
static uint8        wifi_spi_buffer[WIFI_SPI_RECVIVE_FIFO_SIZE];
static volatile     wifi_spi_state_enum wifi_spi_mutex;

/* RX DIAG: WiFi SPI receive diagnostics for seekfree_assistant debug params. */
static volatile uint32 wifi_spi_diag_read_calls;
static volatile uint32 wifi_spi_diag_read_bytes;
static volatile uint32 wifi_spi_diag_data_packets;
static volatile uint32 wifi_spi_diag_wait_timeouts;
#if PWA_ENABLED
static volatile uint32 wifi_spi_diag_pwa_send_calls;
static volatile uint32 wifi_spi_diag_pwa_read_calls;
static volatile uint32 wifi_spi_diag_pwa_send_timeouts;
static volatile uint32 wifi_spi_diag_pwa_read_timeouts;
static volatile uint32 wifi_spi_diag_pwa_send_busy_skips;
static volatile uint32 wifi_spi_diag_pwa_read_busy_skips;
#endif
static volatile uint8  wifi_spi_diag_last_reply_cmd;
static volatile uint16 wifi_spi_diag_last_reply_len;
static volatile uint8  wifi_spi_diag_last_bytes[8];

static uint8 wifi_spi_mutex_try_lock(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    uint8 locked = 0u;

    if(WIFI_SPI_IDLE == wifi_spi_mutex)
    {
        wifi_spi_mutex = WIFI_SPI_BUSY;
        locked = 1u;
    }
    rt_hw_interrupt_enable(level);
    return locked;
}

static void wifi_spi_mutex_unlock(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    wifi_spi_mutex = WIFI_SPI_IDLE;
    rt_hw_interrupt_enable(level);
}

static void wifi_spi_diag_record_read_bytes(const uint8 *data, uint32 length)
{
    uint32 copy_len = (length < sizeof(wifi_spi_diag_last_bytes)) ? length : sizeof(wifi_spi_diag_last_bytes);
    wifi_spi_diag_read_bytes += length;
    for(uint32 i = 0; i < copy_len; i++)
    {
        wifi_spi_diag_last_bytes[i] = data[i];
    }
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     等待WIFI SPI就绪
// 参数说明     wait_time       最大等待时间 单位毫秒
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     内部使用，用户无需关心
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
static uint8 wifi_spi_wait_idle (uint32 wait_time)
{
    uint32 time = 0;
    
    wait_time = wait_time*100;
    while(0 == gpio_get(WIFI_SPI_INT_PIN))
    {
        systick_delay_us(10);
        time++;
        if(wait_time <= time)
        {
            break;
        }
    }
    return (wait_time <= time);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     写入数据到WIFI SPI
// 参数说明     *buffer1        第一组需要发送的数据缓冲区地址
// 参数说明     length1         第一组数据长度
// 参数说明     *buffer2        第二组需要发送的数据缓冲区地址
// 参数说明     length2         第二组数据长度
// 返回参数     void           
// 使用示例     内部使用，用户无需关心
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
static void wifi_spi_write (const uint8 *buffer1, uint16 length1, const uint8 *buffer2, uint16 length2)
{
    gpio_set(WIFI_SPI_CS_PIN,0);
    if(NULL != buffer1)
    {
        spi_write_8bit_array(WIFI_SPI_INDEX, buffer1, length1);
    }
    if(NULL != buffer2)
    {
        spi_write_8bit_array(WIFI_SPI_INDEX, buffer2, length2);
    }
    gpio_set(WIFI_SPI_CS_PIN,1);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 发送与接收同时进行（命令收发）
// 参数说明     *packets        发送与接收的地址
// 参数说明     length          需要接收的长度
// 返回参数     void           
// 使用示例     内部使用，用户无需关心
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
static void wifi_spi_transfer_command (wifi_spi_packets_struct *packets, uint16 length)
{
    gpio_set(WIFI_SPI_CS_PIN,0);
    
    spi_transfer_8bit(WIFI_SPI_INDEX, (uint8 *)&(packets->head), (uint8 *)&(packets->head), sizeof(wifi_spi_head_struct));
    
    if(length)
    {
        spi_transfer_8bit(WIFI_SPI_INDEX, (const uint8 *)(packets->buffer), packets->buffer, length);
    }
    
    gpio_set(WIFI_SPI_CS_PIN,1);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 发送与接收同时进行(数据收发)
// 参数说明     *write_data     发送的数据缓冲区地址
// 参数说明     *read_data      接收到的数据的存储地址
// 参数说明     length          需要接收的长度
// 返回参数     void           
// 使用示例     内部使用，用户无需关心
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
static void wifi_spi_transfer_data (const uint8 *write_data, wifi_spi_packets_struct *read_data, uint16 length)
{
    gpio_set(WIFI_SPI_CS_PIN,0);
    
    read_data->head.command = WIFI_SPI_DATA;
    read_data->head.length  = length;
    
    spi_transfer_8bit(WIFI_SPI_INDEX, (uint8 *)&(read_data->head), (uint8 *)&(read_data->head), sizeof(wifi_spi_head_struct));
    
    if(WIFI_SPI_RECVIVE_SIZE < length)
    {
        spi_transfer_8bit(WIFI_SPI_INDEX, write_data, read_data->buffer, WIFI_SPI_RECVIVE_SIZE);
        spi_write_8bit_array(WIFI_SPI_INDEX, &write_data[WIFI_SPI_RECVIVE_SIZE], length - WIFI_SPI_RECVIVE_SIZE);
    }
    else
    {
        // 将需要发送的数据拷贝到读取缓冲区，避免出现write_data越界访问
        memcpy(read_data->buffer, write_data, length);
        spi_transfer_8bit(WIFI_SPI_INDEX, read_data->buffer, read_data->buffer, WIFI_SPI_RECVIVE_SIZE);
    }
    gpio_set(WIFI_SPI_CS_PIN,1);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 参数设置
// 参数说明     command         命令类型
// 参数说明     *buffer         参数地址
// 参数说明     length          参数长度
// 参数说明     wait_time       最大等待时间 单位100微妙
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     内部使用，用户无需关心
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
static uint8 wifi_spi_set_parameter (wifi_spi_packets_command_enum command, uint8 *buffer, uint16 length, uint32 wait_time)
{
    uint8 return_state;
    wifi_spi_head_struct head;
    return_state = 1;
    do
    {
        head.command = command;
        head.length  = length;
        
        // 等待从机准备就绪
        if(wifi_spi_wait_idle(wait_time))
        {
            break;
        }

        wifi_spi_write(&head.command, sizeof(wifi_spi_head_struct), buffer, length);
        if(wifi_spi_wait_idle(wait_time))
        {
            break;
        }
        // 接收应答信号

        head.command = WIFI_SPI_DATA;
        head.length = 0;
        wifi_spi_transfer_command((wifi_spi_packets_struct *)&head, head.length);
        systick_delay_us(20);
        if(WIFI_SPI_REPLY_OK == head.command)
        {
            return_state = 0;
        }
    }while(0);
    
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 模块信息获取
// 参数说明     command         命令类型
// 参数说明     *buffer         保存接收到的参数地址
// 参数说明     wait_time       最大等待时间 单位100微妙
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     内部使用，用户无需关心
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
static uint8 wifi_spi_get_parameter (wifi_spi_packets_command_enum command, wifi_spi_packets_struct *read_data, uint32 wait_time)
{
    uint8 return_state;

    return_state = 1;
    do
    {
        // 等待从机准备就绪
        if(wifi_spi_wait_idle(wait_time))
        {
            break;
        }
        read_data->head.command = command;
        wifi_spi_write(&(read_data->head.command), WIFI_SPI_RECVIVE_SIZE, NULL, 0);

        if(wifi_spi_wait_idle(wait_time))
        {
            break;
        }
        read_data->head.command = WIFI_SPI_DATA;
        read_data->head.length = 0;
        wifi_spi_transfer_command(read_data, WIFI_SPI_RECVIVE_SIZE);
        return_state = 0;
    }while(0);
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 固件版本获取
// 参数说明     void            端口号
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     
// 备注信息     调用函数之后，固件版本信息以字符串形式保存在wifi_spi_version数组中
//-------------------------------------------------------------------------------------------------------------------
static uint8 wifi_spi_get_version (void)
{
    uint8 return_state;
    wifi_spi_packets_struct temp_packets;

    return_state = wifi_spi_get_parameter(WIFI_SPI_GET_VERSION, &temp_packets, OTHER_TIME_OUT);
    if((0 == return_state) && (WIFI_SPI_REPLY_VERSION == temp_packets.head.command))
    {
        memcpy(wifi_spi_version, temp_packets.buffer, temp_packets.head.length);
    }
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI MAC地址获取
// 参数说明     void            端口号
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     
// 备注信息     调用函数之后，MAC地址信息以字符串形式保存在wifi_spi_mac_addr数组中
//-------------------------------------------------------------------------------------------------------------------
static uint8 wifi_spi_get_mac_addr (void)
{
    uint8 return_state;
    wifi_spi_packets_struct temp_packets;

    return_state = wifi_spi_get_parameter(WIFI_SPI_GET_MAC_ADDR, &temp_packets, OTHER_TIME_OUT);
    if((0 == return_state) && (WIFI_SPI_REPLY_MAC_ADDR == temp_packets.head.command))
    {
        memcpy(wifi_spi_mac_addr, temp_packets.buffer, temp_packets.head.length);
    }
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI IP地址与端口号获取
// 参数说明     void            端口号
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     
// 备注信息     调用函数之后，IP地址与端口号信息以字符串形式保存在wifi_spi_ip_addr_port数组中
//              需要在连接Socket之后调用此函数才能正常获取信息
//-------------------------------------------------------------------------------------------------------------------
static uint8 wifi_spi_get_ip_addr_port (void)
{
    uint8 return_state;
    wifi_spi_packets_struct temp_packets;

    return_state = wifi_spi_get_parameter(WIFI_SPI_GET_IP_ADDR, &temp_packets, OTHER_TIME_OUT);
    if((0 == return_state) && (WIFI_SPI_REPLY_IP_ADDR == temp_packets.head.command))
    {
        memcpy(wifi_spi_ip_addr_port, temp_packets.buffer, temp_packets.head.length);
    }
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 设置连接的WiFi信息并尝试连接WiFi
// 参数说明     *wifi_ssid      WIFI名称
// 参数说明     *pass_word      WIFI密码
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     wifi_spi_wifi_connect("SEEKFREE", "SEEKFREE123");
// 备注信息     wifi_spi_wifi_connect("SEEKFREE", NULL); // 连接没有密码的WIFI热点
//-------------------------------------------------------------------------------------------------------------------
uint8 wifi_spi_wifi_connect (char *wifi_ssid, char *pass_word)
{
    uint8 return_state;
    uint8 temp_buffer[64];
    uint16 length;
    
    if(NULL != pass_word)
    {
        // WIFI热点有密码发送热点名称与密码
		length = my_sprintf((int8 *)temp_buffer, (const int8 *)"%s\r\n%s\r\n", wifi_ssid, pass_word);
	}
		else
    {
        // WIFI热点没有密码只需要发送热点名称
		length = my_sprintf((int8 *)temp_buffer, (const int8 *)"%s\r\n", wifi_ssid);
	}
    return_state = wifi_spi_set_parameter(WIFI_SPI_SET_WIFI_INFORMATION, temp_buffer, length, WIFI_CONNECT_TIME_OUT);
    
    // 本机IP地址与端口号信息以字符串形式保存在wifi_spi_ip_addr_port数组中
    wifi_spi_get_ip_addr_port();
    
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 设置连接的Socket信息并尝试连接Socket
// 参数说明     *transport_type 传输类型
// 参数说明     *ip_addr        IP地址
// 参数说明     *port           目标端口号
// 参数说明     *local_port     本机端口号
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     wifi_spi_socket_connect("TCP", "192.168.2.5", "8086", "6060");
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
uint8 wifi_spi_socket_connect (char *transport_type, char *ip_addr, char *port, char *local_port)
{
    uint8 return_state;
    uint8 temp_buffer[41];
    uint16 length;
    
	length = my_sprintf((int8 *)temp_buffer, (const int8 *)"%s\r\n%s\r\n%s\r\n%s\r\n", transport_type, ip_addr, port, local_port);
    return_state = wifi_spi_set_parameter(WIFI_SPI_SET_SOCKET_INFORMATION, temp_buffer, length, SOCKET_CONNECT_TIME_OUT);
    
    // 本机IP地址与端口号信息以字符串形式保存在wifi_spi_ip_addr_port数组中
    wifi_spi_get_ip_addr_port();
    
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 断开Socket连接
// 参数说明     void            
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     wifi_spi_socket_disconnect();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8 wifi_spi_socket_disconnect (void)
{
    wifi_spi_packets_struct temp_packets;

    return wifi_spi_get_parameter(WIFI_SPI_CLOSE_SOCKET, &temp_packets, OTHER_TIME_OUT);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 软复位
// 参数说明     void            
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
uint8 wifi_spi_reset (void)
{
    uint8 return_state;
    wifi_spi_head_struct head;
    return_state = 1;
    do
    {
        head.command = WIFI_SPI_RESET;
        head.length  = 0xA5A5;
        return_state = wifi_spi_wait_idle(OTHER_TIME_OUT);
        if(return_state)
        {
            break;
        }
        wifi_spi_write(&head.command, sizeof(wifi_spi_head_struct), NULL, 0);
    }while(0);
    
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI UDP模式时立即发送函数
// 参数说明     void
// 返回参数     uint8           状态 0-成功 1-错误
// 使用示例     
// 备注信息     在UDP模式下模块收到数据后会等待2毫秒，2毫秒后未收到数据则将数据通过socket发送到网络，如果希望立即发送则在数据传输完毕后调用此函数
//-------------------------------------------------------------------------------------------------------------------
#if !PWA_ENABLED
static uint8 wifi_spi_udp_send_now_timeout_locked (uint32 wait_time)
{
    uint8 return_state = 1;
    wifi_spi_packets_struct temp_packets;

    do
    {
        if(wifi_spi_wait_idle(wait_time))
        {
            break;
        }

        // 立即开始socket发送
        temp_packets.head.command = WIFI_SPI_UDP_SEND;
        temp_packets.head.length = 0;
        wifi_spi_transfer_command(&temp_packets, WIFI_SPI_RECVIVE_SIZE);

        // 检查收到的包中是否有数据
        if((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command))
        {
            // 保存收到的数据
            if(temp_packets.head.length)
            {
                fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
            }
        }

        // 等待应答信号
        if(wifi_spi_wait_idle(wait_time))
        {
            break;
        }

        // 接收应答信号
        temp_packets.head.command = WIFI_SPI_DATA;
        temp_packets.head.length = 0;
        wifi_spi_transfer_command(&temp_packets, temp_packets.head.length);

        if(WIFI_SPI_REPLY_OK == temp_packets.head.command)
        {
            return_state = 0;
        }
    }while(0);

    return return_state;
}

static uint8 wifi_spi_udp_send_now_locked (void)
{
    return wifi_spi_udp_send_now_timeout_locked(OTHER_TIME_OUT);
}
#endif

uint8 wifi_spi_udp_send_now (void)
{
#if PWA_ENABLED
    return 0;
#else
    uint8 return_state = 1;

    if(wifi_spi_mutex_try_lock())
    {
        return_state = wifi_spi_udp_send_now_locked();
        wifi_spi_mutex_unlock();
    }

    return return_state;
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 数据块发送函数并同步接收数据
// 参数说明     *buff           需要发送的数据地址
// 参数说明     length          发送长度
// 返回参数     uint32          剩余未发送的长度
// 使用示例     wifi_spi_send_buffer(buffer, 100);
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
static uint32 wifi_spi_send_buffer_locked (const uint8 *buffer, uint32 length)
{
    uint16 send_length;
    uint8 drain_count = 0u;
    wifi_spi_packets_struct temp_packets;
    temp_packets.head.command = WIFI_SPI_REPLY_DATA_END;

    while(length)
    {
        send_length = length > WIFI_SPI_TRANSFER_SIZE ? WIFI_SPI_TRANSFER_SIZE : length;

        if(wifi_spi_wait_idle(OTHER_TIME_OUT))
        {
            break;
        }

        wifi_spi_transfer_data(buffer, &temp_packets, send_length);

        // 检查收到的包中是否有数据
        if((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command))
        {
            // 保存收到的数据
            if(temp_packets.head.length)
            {
                fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
            }
        }

        length -= send_length;
        buffer += send_length;
    }

    // 检查最后一次的接收是否将所有的数据都接收完毕
    while((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) &&
          (drain_count < WIFI_SPI_DRAIN_PACKET_MAX))
    {
        drain_count++;
        if(wifi_spi_wait_idle(OTHER_TIME_OUT))
        {
            break;
        }

        // 继续读取模块剩余数据
        temp_packets.head.command = WIFI_SPI_DATA;
        temp_packets.head.length  = 0;
        wifi_spi_transfer_command(&temp_packets, WIFI_SPI_RECVIVE_SIZE);
        // 检查收到的包中是否有数据
        if((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command))
        {
            // 保存收到的数据
            if(temp_packets.head.length)
            {
                fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
            }
        }
    }

    return length;
}

#if !PWA_ENABLED
static uint32 wifi_spi_send_buffer_timeout_locked (const uint8 *buffer, uint32 length,
                                                   uint32 wait_time)
{
    wifi_spi_packets_struct temp_packets;

    if(length > WIFI_SPI_TRANSFER_SIZE)
    {
        return length;
    }
    if(wifi_spi_wait_idle(wait_time))
    {
        return length;
    }

    temp_packets.head.command = WIFI_SPI_REPLY_DATA_END;
    wifi_spi_transfer_data(buffer, &temp_packets, (uint16)length);
    if(((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) ||
        (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command)) &&
       temp_packets.head.length)
    {
        fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
    }
    return 0u;
}
#endif

uint32 wifi_spi_send_buffer (const uint8 *buffer, uint32 length)
{
    if(wifi_spi_mutex_try_lock())
    {
        length = wifi_spi_send_buffer_locked(buffer, length);
        wifi_spi_mutex_unlock();
    }
    return length;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 单个 UDP 数据报发送函数
// 参数说明     *buffer         完整协议帧地址
// 参数说明     length          完整协议帧长度
// 返回参数     uint8           0-数据写入且 SEND_NOW 成功 1-忙或发送失败
// 备注信息     数据写入与 SEND_NOW 共用一次互斥占用，禁止其他线程在包边界中间插入数据
//-------------------------------------------------------------------------------------------------------------------
uint8 wifi_spi_send_datagram (const uint8 *buffer, uint32 length)
{
#if PWA_ENABLED
    (void)buffer;
    (void)length;
    return 0;
#else
    uint8 return_state = 1;

    if(NULL == buffer || 0 == length)
    {
        return return_state;
    }

    if(!wifi_spi_mutex_try_lock())
    {
        return return_state;
    }
    if(0 == wifi_spi_send_buffer_locked(buffer, length))
    {
        return_state = wifi_spi_udp_send_now_locked();
    }
    wifi_spi_mutex_unlock();
    return return_state;
#endif
}

uint8 wifi_spi_try_send_datagram (const uint8 *buffer, uint32 length)
{
#if PWA_ENABLED
    (void)buffer;
    (void)length;
    return 0u;
#else
    uint8 return_state = 1u;

    if(NULL == buffer || 0u == length || length > WIFI_SPI_TRANSFER_SIZE)
    {
        return return_state;
    }
    if(!wifi_spi_mutex_try_lock())
    {
        return return_state;
    }

    if(0u == wifi_spi_send_buffer_timeout_locked(buffer, length, WIFI_SPI_ASYNC_TIME_OUT))
    {
        return_state = wifi_spi_udp_send_now_timeout_locked(WIFI_SPI_ASYNC_TIME_OUT);
    }
    wifi_spi_mutex_unlock();
    return return_state;
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 高频遥测尽力发送函数
// 参数说明     *buffer         需要发送的数据地址
// 参数说明     length          发送长度
// 返回参数     uint32          0-已发送 非0-本帧未发送的长度
// 备注信息     不等待 mutex/INT，不发送分片；用于允许丢帧但不允许阻塞接收线程的遥测数据
//-------------------------------------------------------------------------------------------------------------------
uint32 wifi_spi_try_send_buffer (const uint8 *buffer, uint32 length)
{
    wifi_spi_packets_struct temp_packets;

    if(NULL == buffer || 0 == length)
    {
        return length;
    }
    if(length > WIFI_SPI_TRANSFER_SIZE || !wifi_spi_mutex_try_lock())
    {
        return length;
    }

    if(0 == gpio_get(WIFI_SPI_INT_PIN))
    {
        wifi_spi_mutex_unlock();
        return length;
    }

    temp_packets.head.command = WIFI_SPI_REPLY_DATA_END;
    wifi_spi_transfer_data(buffer, &temp_packets, (uint16)length);
    if(((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) ||
        (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command)) &&
       temp_packets.head.length)
    {
        fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
    }

    wifi_spi_mutex_unlock();
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PWA 专用 WIFI SPI 数据块发送函数
// 参数说明     *buff           需要发送的数据地址
// 参数说明     length          发送长度
// 返回参数     uint32          剩余未发送的长度
// 备注信息     短超时 + 有限清包: 允许丢示波器帧, 不允许 PWA 线程被长时间阻塞
//-------------------------------------------------------------------------------------------------------------------
#if PWA_ENABLED
uint32 wifi_spi_pwa_send_buffer (const uint8 *buffer, uint32 length)
{
    assert(NULL != buffer);
    uint16 send_length;
    uint8 drain_count = 0;
    wifi_spi_packets_struct temp_packets;
    temp_packets.head.command = WIFI_SPI_REPLY_DATA_END;
    wifi_spi_diag_pwa_send_calls++;

    if(!wifi_spi_mutex_try_lock())
    {
        wifi_spi_diag_pwa_send_busy_skips++;
        return length;
    }

    while(length)
    {
        send_length = length > WIFI_SPI_TRANSFER_SIZE ? WIFI_SPI_TRANSFER_SIZE : length;
        if(wifi_spi_wait_idle(PWA_TIME_OUT))
        {
            wifi_spi_diag_pwa_send_timeouts++;
            break;
        }

        wifi_spi_transfer_data(buffer, &temp_packets, send_length);
        wifi_spi_diag_last_reply_cmd = temp_packets.head.command;
        wifi_spi_diag_last_reply_len = temp_packets.head.length;
        if(((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command)) &&
           temp_packets.head.length)
        {
            fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
        }

        length -= send_length;
        buffer += send_length;
    }

    while((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) && (drain_count < PWA_DRAIN_PACKET_MAX))
    {
        drain_count++;
        if(wifi_spi_wait_idle(PWA_TIME_OUT))
        {
            wifi_spi_diag_pwa_send_timeouts++;
            break;
        }

        temp_packets.head.command = WIFI_SPI_DATA;
        temp_packets.head.length  = 0;
        wifi_spi_transfer_command(&temp_packets, WIFI_SPI_RECVIVE_SIZE);
        wifi_spi_diag_last_reply_cmd = temp_packets.head.command;
        wifi_spi_diag_last_reply_len = temp_packets.head.length;
        if(((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command)) &&
           temp_packets.head.length)
        {
            fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
        }
    }

    wifi_spi_mutex_unlock();
    return length;
}
#endif /* PWA_ENABLED */

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 字符串发送函数并同步接收数据
// 参数说明     *string           需要发送的字符串
// 返回参数     void          
// 使用示例     wifi_spi_send_string("123");
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
void wifi_spi_send_string(const char *string)
{
#if PWA_ENABLED
    (void)string;
#else
    wifi_spi_send_buffer((uint8*)string, strlen(string));
#endif
}
    
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WIFI SPI 读取缓冲区
// 参数说明     *buff           接收缓冲区
// 参数说明     length          读取数据长度
// 返回参数     uint32          实际读取数据长度
// 使用示例     wifi_spi_read_buffer(buffer, 100);
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
uint32 wifi_spi_read_buffer (uint8 *buffer, uint32 length)
{
    assert(NULL != buffer);
    uint32 fifo_read_length;
    uint32 write_length = 0;
    uint8 drain_count = 0u;
    wifi_spi_packets_struct temp_packets;
    wifi_spi_diag_read_calls++;

    if(fifo_used(&wifi_spi_fifo))
    {
        fifo_read_length = fifo_used(&wifi_spi_fifo);
        fifo_read_length = length < fifo_read_length ? length : fifo_read_length;
        fifo_read_buffer(&wifi_spi_fifo, buffer, &fifo_read_length, FIFO_READ_AND_CLEAN);
        wifi_spi_diag_record_read_bytes(buffer, fifo_read_length);

        buffer += fifo_read_length;
        length -= fifo_read_length;
        write_length += fifo_read_length;
    }

#if(1 == WIFI_SPI_READ_TRANSFER)

    // 检查WIFI SPI状态，如果在其他中断或者线程中已经发起了通讯，则本次不能发送数据
    if(wifi_spi_mutex_try_lock())
    {
        // 发起通讯查看模块内是否有数据未读取
        do
        {
            if(WIFI_SPI_RECVIVE_SIZE > wifi_spi_fifo.size)
            {
                break;
            }
            /* Normal phone worker is best-effort; a stuck INT must not occupy
             * priority 15 for one second. Poll again on the next 20ms pass. */
            if(wifi_spi_wait_idle(WIFI_SPI_ASYNC_TIME_OUT))
            {
                wifi_spi_diag_wait_timeouts++;
                break;
            }
            temp_packets.head.command = WIFI_SPI_DATA;
            temp_packets.head.length  = 0;
            wifi_spi_transfer_command(&temp_packets, WIFI_SPI_RECVIVE_SIZE);
            wifi_spi_diag_last_reply_cmd = temp_packets.head.command;
            wifi_spi_diag_last_reply_len = temp_packets.head.length;
            // 检查收到的包中是否有数据
            if( ((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command)) &&
                (temp_packets.head.length)
              )
            {
                wifi_spi_diag_data_packets++;
                if(length)
                {
                    fifo_read_length = length >= temp_packets.head.length ? temp_packets.head.length : length;
                    memcpy(buffer, temp_packets.buffer, fifo_read_length);
                    wifi_spi_diag_record_read_bytes(buffer, fifo_read_length);
                    buffer += fifo_read_length;
                    length -= fifo_read_length;
                    write_length += fifo_read_length;
                    if(fifo_read_length < temp_packets.head.length)
                    {
                        fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer + fifo_read_length, temp_packets.head.length - fifo_read_length);
                    }
                }
                else
                {
                    fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
                }
            }
            drain_count++;
        }while((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) &&
               (drain_count < WIFI_SPI_DRAIN_PACKET_MAX));
        wifi_spi_mutex_unlock();
    }
#endif

    return write_length;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PWA 专用 WIFI SPI 读取缓冲区
// 参数说明     *buff           接收缓冲区
// 参数说明     length          读取数据长度
// 返回参数     uint32          实际读取数据长度
// 备注信息     短超时 + 最多清有限 DATA_START 包, 防止调参线程阻塞导致示波器一起停
//-------------------------------------------------------------------------------------------------------------------
#if PWA_ENABLED
uint32 wifi_spi_pwa_read_buffer (uint8 *buffer, uint32 length)
{
    assert(NULL != buffer);
    uint32 fifo_read_length;
    uint32 write_length = 0;
    uint8 drain_count = 0;
    wifi_spi_packets_struct temp_packets;
    temp_packets.head.command = WIFI_SPI_REPLY_DATA_END;
    wifi_spi_diag_read_calls++;
    wifi_spi_diag_pwa_read_calls++;

    if(fifo_used(&wifi_spi_fifo))
    {
        fifo_read_length = fifo_used(&wifi_spi_fifo);
        fifo_read_length = length < fifo_read_length ? length : fifo_read_length;
        fifo_read_buffer(&wifi_spi_fifo, buffer, &fifo_read_length, FIFO_READ_AND_CLEAN);
        wifi_spi_diag_record_read_bytes(buffer, fifo_read_length);

        buffer += fifo_read_length;
        length -= fifo_read_length;
        write_length += fifo_read_length;
    }

#if(1 == WIFI_SPI_READ_TRANSFER)
    if((length != 0) && wifi_spi_mutex_try_lock())
    {
        do
        {
            if(WIFI_SPI_RECVIVE_SIZE > wifi_spi_fifo.size)
            {
                break;
            }
            if(wifi_spi_wait_idle(PWA_TIME_OUT))
            {
                wifi_spi_diag_wait_timeouts++;
                wifi_spi_diag_pwa_read_timeouts++;
                break;
            }
            temp_packets.head.command = WIFI_SPI_DATA;
            temp_packets.head.length  = 0;
            wifi_spi_transfer_command(&temp_packets, WIFI_SPI_RECVIVE_SIZE);
            wifi_spi_diag_last_reply_cmd = temp_packets.head.command;
            wifi_spi_diag_last_reply_len = temp_packets.head.length;
            if(((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command)) &&
               temp_packets.head.length)
            {
                wifi_spi_diag_data_packets++;
                if(length)
                {
                    fifo_read_length = length >= temp_packets.head.length ? temp_packets.head.length : length;
                    memcpy(buffer, temp_packets.buffer, fifo_read_length);
                    wifi_spi_diag_record_read_bytes(buffer, fifo_read_length);
                    buffer += fifo_read_length;
                    length -= fifo_read_length;
                    write_length += fifo_read_length;
                    if(fifo_read_length < temp_packets.head.length)
                    {
                        fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer + fifo_read_length, temp_packets.head.length - fifo_read_length);
                    }
                }
                else
                {
                    fifo_write_buffer(&wifi_spi_fifo, temp_packets.buffer, temp_packets.head.length);
                }
            }
            drain_count++;
        }while((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) && (drain_count < PWA_DRAIN_PACKET_MAX));
        wifi_spi_mutex_unlock();
    }
    else if((length != 0) && (WIFI_SPI_IDLE != wifi_spi_mutex))
    {
        wifi_spi_diag_pwa_read_busy_skips++;
    }
#endif

    return write_length;
}
#endif /* PWA_ENABLED */

//-------------------------------------------------------------------------------------------------------------------
// RX DIAG: 暴露 read_buffer / FIFO 状态, 供 WiFi-SPI 下行排查使用
//-------------------------------------------------------------------------------------------------------------------
uint8  wifi_spi_get_mutex(void)      { return (uint8)wifi_spi_mutex; }       /* 0=IDLE 1=BUSY */
uint32 wifi_spi_get_fifo_used(void)  { return fifo_used(&wifi_spi_fifo); }  /* fifo 已用字节数 */
uint8  wifi_spi_get_execution(void)  { return wifi_spi_fifo.execution; }     /* 0=IDLE 1=RESET 2=CLEAR 4=WRITE 8=READ */
uint32 wifi_spi_get_read_calls(void) { return wifi_spi_diag_read_calls; }
uint32 wifi_spi_get_read_bytes(void) { return wifi_spi_diag_read_bytes; }
uint32 wifi_spi_get_data_packets(void) { return wifi_spi_diag_data_packets; }
uint32 wifi_spi_get_wait_timeouts(void) { return wifi_spi_diag_wait_timeouts; }
#if PWA_ENABLED
uint32 wifi_spi_get_pwa_send_calls(void) { return wifi_spi_diag_pwa_send_calls; }
uint32 wifi_spi_get_pwa_read_calls(void) { return wifi_spi_diag_pwa_read_calls; }
uint32 wifi_spi_get_pwa_send_timeouts(void) { return wifi_spi_diag_pwa_send_timeouts; }
uint32 wifi_spi_get_pwa_read_timeouts(void) { return wifi_spi_diag_pwa_read_timeouts; }
uint32 wifi_spi_get_pwa_send_busy_skips(void) { return wifi_spi_diag_pwa_send_busy_skips; }
uint32 wifi_spi_get_pwa_read_busy_skips(void) { return wifi_spi_diag_pwa_read_busy_skips; }
#endif
uint8  wifi_spi_get_last_reply_cmd(void) { return wifi_spi_diag_last_reply_cmd; }
uint16 wifi_spi_get_last_reply_len(void) { return wifi_spi_diag_last_reply_len; }
uint8  wifi_spi_get_last_read_byte(uint8 index)
{
    return (index < sizeof(wifi_spi_diag_last_bytes)) ? wifi_spi_diag_last_bytes[index] : 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 模块初始化
// 参数说明     *wifi_ssid      目标连接的 WiFi 的名称 字符串形式
// 参数说明     *pass_word      目标连接的 WiFi 的密码 字符串形式
// 返回参数     uint8           模块初始化状态 0-成功 1-错误
// 使用示例     wifi_spi_init("SEEKFREE", "SEEKFREE123");
// 备注信息     wifi_spi_init("SEEKFREE", NULL); // 连接没有密码的WIFI热点
//-------------------------------------------------------------------------------------------------------------------
uint8 wifi_spi_init (char *wifi_ssid, char *pass_word)
{
    uint8 return_state = 0;
    
    fifo_init(&wifi_spi_fifo, FIFO_DATA_8BIT, wifi_spi_buffer, WIFI_SPI_RECVIVE_FIFO_SIZE);
    spi_init(WIFI_SPI_INDEX, SPI_MODE3, WIFI_SPI_SPEED, WIFI_SPI_SCK_PIN, WIFI_SPI_MOSI_PIN, WIFI_SPI_MISO_PIN, SPI_CS_NULL);//硬件SPI初始化
    gpio_init(WIFI_SPI_CS_PIN,  GPO, 1, GPO_PUSH_PULL);
    gpio_init(WIFI_SPI_RST_PIN, GPO, 1, GPO_PUSH_PULL);
    gpio_init(WIFI_SPI_INT_PIN, GPI, 0, GPI_PULL_DOWN);
    
    // 复位
    gpio_set(WIFI_SPI_RST_PIN, 0);
    systick_delay_ms(10);
    gpio_set(WIFI_SPI_RST_PIN, 1);
    
    // 等待模块初始化
    systick_delay_ms(100);
    wifi_spi_mutex = WIFI_SPI_IDLE;

    do
    {
        // 固件版本信息以字符串形式保存在wifi_spi_version数组中
        return_state = wifi_spi_get_version();
        if(return_state)
        {
            break;
        }
        
        // MAC地址信息以字符串形式保存在wifi_spi_mac_addr数组中
        wifi_spi_get_mac_addr();

        
        return_state = wifi_spi_wifi_connect(wifi_ssid, pass_word);
        if(return_state)
        {
            break;
        }
        
    #if(1 == WIFI_SPI_AUTO_CONNECT)
        return_state = wifi_spi_socket_connect("TCP", WIFI_SPI_TARGET_IP, WIFI_SPI_TARGET_PORT, WIFI_SPI_LOCAL_PORT);
        if(return_state)
        {
            break;
        }
    #endif
        
    #if(2 == WIFI_SPI_AUTO_CONNECT)
        return_state = wifi_spi_socket_connect("UDP", WIFI_SPI_TARGET_IP, WIFI_SPI_TARGET_PORT, WIFI_SPI_LOCAL_PORT);
        if(return_state)
        {
            break;
        }
    #endif
    }while(0);

    return return_state;
}

