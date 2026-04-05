
#include "zf_driver_soft_spi.h"
#include <rtthread.h>

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI ��ʱ
// ����˵��     void
// ���ز���     void
// ʹ��ʾ��     soft_spi_delay(1);
// ��ע��Ϣ     �ڲ�����
//-------------------------------------------------------------------------------------------------------------------
//static void soft_spi_delay (uint32 delay)
//{
//    volatile uint32 count = delay;
//    while(count --);
//}
#define soft_spi_delay(x)  for(vuint32 i = x; i --; )

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI 8bit ���ݶ�д
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     data            ����
// ���ز���     uint8           ��ȡ������
// ʹ��ʾ��     soft_spi_8bit_data_handler(soft_spi_obj, 1);
// ��ע��Ϣ     �ڲ�����
//-------------------------------------------------------------------------------------------------------------------
static uint8 soft_spi_8bit_data_handler (soft_spi_info_struct *soft_spi_obj, const uint8 data)
{
    uint8 temp = 0;
    uint8 write_data = data;
    uint8 read_data = 0;
    uint8 port_offset = (soft_spi_obj->config.use_fast ? 5 : 0);

    if(soft_spi_obj->config.use_cs)
    {
        GPIO_ClearPinsOutput(PORTPTR[(soft_spi_obj->cs_pin >> 5) + port_offset], 1 << (soft_spi_obj->cs_pin & 0x1f));
    }

    if(0 == soft_spi_obj->config.mode || 1 == soft_spi_obj->config.mode)        // CPOL = 0 SCK ���е͵�ƽ
    {
        GPIO_ClearPinsOutput(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
    }
    else                                                                        // CPOL = 1 SCK ���иߵ�ƽ
    {
        GPIO_SetPinsOutput(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
    }

    if(0 == soft_spi_obj->config.mode % 2)                                      // CPHA = 0 ��һ�����ز���
    {
        for(temp = 8; 0 < temp; temp --)
        {
            if(0x80 & write_data)   GPIO_SetPinsOutput(PORTPTR[(soft_spi_obj->mosi_pin >> 5) + port_offset], 1 << (soft_spi_obj->mosi_pin & 0x1f));
            else                    GPIO_ClearPinsOutput(PORTPTR[(soft_spi_obj->mosi_pin >> 5) + port_offset], 1 << (soft_spi_obj->mosi_pin & 0x1f));
            
            soft_spi_delay(soft_spi_obj->delay);
            GPIO_PortToggle(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
            write_data = write_data << 1;
            read_data = read_data << 1;
            if(soft_spi_obj->config.use_miso)
            {
                read_data |= GPIO_PinRead(PORTPTR[(soft_spi_obj->miso_pin >> 5) + port_offset], (soft_spi_obj->miso_pin & 0x1f));
            }
            soft_spi_delay(soft_spi_obj->delay);
            GPIO_PortToggle(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
        }
    }
    else                                                                        // CPHA = 1 �ڶ������ز���
    {
        for(temp = 8; 0 < temp; temp --)
        {
            GPIO_PortToggle(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
            if(0x80 & write_data)   GPIO_SetPinsOutput(PORTPTR[(soft_spi_obj->mosi_pin >> 5) + port_offset], 1 << (soft_spi_obj->mosi_pin & 0x1f));
            else                    GPIO_ClearPinsOutput(PORTPTR[(soft_spi_obj->mosi_pin >> 5) + port_offset], 1 << (soft_spi_obj->mosi_pin & 0x1f));
            
            soft_spi_delay(soft_spi_obj->delay);
            GPIO_PortToggle(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
            write_data = write_data << 1;
            read_data = read_data << 1;
            if(soft_spi_obj->config.use_miso)
            {
                read_data |= GPIO_PinRead(PORTPTR[(soft_spi_obj->miso_pin >> 5) + port_offset], (soft_spi_obj->miso_pin & 0x1f));
            }
            soft_spi_delay(soft_spi_obj->delay);
        }
    }

    if(soft_spi_obj->config.use_cs)
    {
        GPIO_SetPinsOutput(PORTPTR[(soft_spi_obj->cs_pin >> 5) + port_offset], 1 << (soft_spi_obj->cs_pin & 0x1f));
    }
    return read_data;
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI 16bit ���ݶ�д
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     data            ����
// ���ز���     uint16          ��ȡ������
// ʹ��ʾ��     soft_spi_16bit_data_handler(soft_spi_obj, 1);
// ��ע��Ϣ     �ڲ�����
//-------------------------------------------------------------------------------------------------------------------
static uint16 soft_spi_16bit_data_handler (soft_spi_info_struct *soft_spi_obj, const uint16 data)
{
    uint8 temp = 0;
    uint16 write_data = data;
    uint16 read_data = 0;
    uint8 port_offset = (soft_spi_obj->config.use_fast ? 5 : 0);

    if(soft_spi_obj->config.use_cs)
    {
        GPIO_ClearPinsOutput(PORTPTR[(soft_spi_obj->cs_pin >> 5) + port_offset], 1 << (soft_spi_obj->cs_pin & 0x1f));
    }

    if(0 == soft_spi_obj->config.mode || 1 == soft_spi_obj->config.mode)        // CPOL = 0 SCK ���е͵�ƽ
    {
        GPIO_ClearPinsOutput(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
    }
    else                                                                        // CPOL = 1 SCK ���иߵ�ƽ
    {
        GPIO_SetPinsOutput(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
    }

    if(0 == soft_spi_obj->config.mode % 2)                                      // CPHA = 0 ��һ�����ز���
    {
        for(temp = 16; 0 < temp; temp --)
        {
            if(0x8000 & write_data) GPIO_SetPinsOutput(PORTPTR[(soft_spi_obj->mosi_pin >> 5) + port_offset], 1 << (soft_spi_obj->mosi_pin & 0x1f));
            else                    GPIO_ClearPinsOutput(PORTPTR[(soft_spi_obj->mosi_pin >> 5) + port_offset], 1 << (soft_spi_obj->mosi_pin & 0x1f));
            
            soft_spi_delay(soft_spi_obj->delay);
            GPIO_PortToggle(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
            write_data = write_data << 1;
            read_data = read_data << 1;
            if(soft_spi_obj->config.use_miso)
            {
                read_data |= GPIO_PinRead(PORTPTR[(soft_spi_obj->miso_pin >> 5) + port_offset], (soft_spi_obj->miso_pin & 0x1f));
            }
            soft_spi_delay(soft_spi_obj->delay);
            GPIO_PortToggle(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
        }
    }
    else                                                                        // CPHA = 1 �ڶ������ز���
    {
        for(temp = 16; 0 < temp; temp --)
        {
            GPIO_PortToggle(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
            if(0x8000 & write_data) GPIO_SetPinsOutput(PORTPTR[(soft_spi_obj->mosi_pin >> 5) + port_offset], 1 << (soft_spi_obj->mosi_pin & 0x1f));
            else                    GPIO_ClearPinsOutput(PORTPTR[(soft_spi_obj->mosi_pin >> 5) + port_offset], 1 << (soft_spi_obj->mosi_pin & 0x1f));
            
            soft_spi_delay(soft_spi_obj->delay);
            GPIO_PortToggle(PORTPTR[(soft_spi_obj->sck_pin >> 5) + port_offset], 1 << (soft_spi_obj->sck_pin & 0x1f));
            write_data = write_data << 1;
            read_data = read_data << 1;
            if(soft_spi_obj->config.use_miso)
            {
                read_data |= GPIO_PinRead(PORTPTR[(soft_spi_obj->miso_pin >> 5) + port_offset], (soft_spi_obj->miso_pin & 0x1f));
            }
            soft_spi_delay(soft_spi_obj->delay);
        }
    }

    if(soft_spi_obj->config.use_cs)
    {
        GPIO_SetPinsOutput(PORTPTR[(soft_spi_obj->cs_pin >> 5) + port_offset], 1 << (soft_spi_obj->cs_pin & 0x1f));
    }
    return read_data;
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿ�д 8bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     data            ���͵�����
// ���ز���     void
// ʹ��ʾ��     soft_spi_write_8bit(&soft_spi_obj, 1);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_write_8bit (soft_spi_info_struct *soft_spi_obj, const uint8 data)
{
    RT_ASSERT(NULL != soft_spi_obj);
    soft_spi_8bit_data_handler(soft_spi_obj, data);
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿ�д 8bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     *data           ���ݴ�Ż�����
// ����˵��     len             ����������
// ���ز���     void
// ʹ��ʾ��     soft_spi_write_8bit_array(&soft_spi_obj, buf, 16);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_write_8bit_array (soft_spi_info_struct *soft_spi_obj, const uint8 *data, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != data);
    while(len --)
    {
        soft_spi_8bit_data_handler(soft_spi_obj, *data ++);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿ�д 16bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     data            ���͵�����
// ���ز���     void
// ʹ��ʾ��     soft_spi_write_16bit(&soft_spi_obj, 1);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_write_16bit (soft_spi_info_struct *soft_spi_obj, uint16 data)
{
    RT_ASSERT(NULL != soft_spi_obj);
    soft_spi_16bit_data_handler(soft_spi_obj, data);
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿ�д 16bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     *data           ���ݴ�Ż�����
// ����˵��     len             ����������
// ���ز���     void
// ʹ��ʾ��     soft_spi_write_16bit_array(&soft_spi_obj, buf, 16);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_write_16bit_array (soft_spi_info_struct *soft_spi_obj, const uint16 *data, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != data);
    while(len --)
    {
        soft_spi_16bit_data_handler(soft_spi_obj, *data ++);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿ��򴫸����ļĴ���д 8bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     register_name   �Ĵ�����ַ
// ����˵��     data            ���͵�����
// ���ز���     void
// ʹ��ʾ��     soft_spi_write_8bit_register(&soft_spi_obj, 1, 1);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_write_8bit_register (soft_spi_info_struct *soft_spi_obj, const uint8 register_name, const uint8 data)
{
    RT_ASSERT(NULL != soft_spi_obj);
    soft_spi_8bit_data_handler(soft_spi_obj, register_name);
    soft_spi_8bit_data_handler(soft_spi_obj, data);
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿ��򴫸����ļĴ���д 8bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     register_name   �Ĵ�����ַ
// ����˵��     *data           ���ݴ�Ż�����
// ����˵��     len             ����������
// ���ز���     void
// ʹ��ʾ��     soft_spi_write_8bit_registers(&soft_spi_obj, 1, buf, 16);
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_write_8bit_registers (soft_spi_info_struct *soft_spi_obj, const uint8 register_name, const uint8 *data, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != data);
    soft_spi_8bit_data_handler(soft_spi_obj, register_name);
    while(len --)
    {
        soft_spi_8bit_data_handler(soft_spi_obj, *data ++);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿ��򴫸����ļĴ���д 16bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     register_name   �Ĵ�����ַ
// ����˵��     data            ���͵�����
// ���ز���     void
// ʹ��ʾ��     soft_spi_write_16bit_register(&soft_spi_obj, 1, 1);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_write_16bit_register (soft_spi_info_struct *soft_spi_obj, const uint16 register_name, uint16 data)
{
    RT_ASSERT(NULL != soft_spi_obj);
    soft_spi_16bit_data_handler(soft_spi_obj, register_name);
    soft_spi_16bit_data_handler(soft_spi_obj, data);
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿ��򴫸����ļĴ���д 16bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     register_name   �Ĵ�����ַ
// ����˵��     *data           ���ݴ�Ż�����
// ����˵��     len             ����������
// ���ز���     void
// ʹ��ʾ��     soft_spi_write_16bit_registers(&soft_spi_obj, 1, buf, 16);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_write_16bit_registers (soft_spi_info_struct *soft_spi_obj, const uint16 register_name, const uint16 *data, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != data);
    soft_spi_16bit_data_handler(soft_spi_obj, register_name);
    while(len --)
    {
        soft_spi_16bit_data_handler(soft_spi_obj, *data ++);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڶ� 8bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     data            ���͵�����
// ���ز���     uint8           ���ض�ȡ�� 8bit ����
// ʹ��ʾ��     soft_spi_read_8bit(&soft_spi_obj);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
uint8 soft_spi_read_8bit (soft_spi_info_struct *soft_spi_obj)
{
    RT_ASSERT(NULL != soft_spi_obj);
    return soft_spi_8bit_data_handler(soft_spi_obj, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڶ� 8bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     *data           ���ݴ�Ż�����
// ����˵��     len             ����������
// ���ز���     void
// ʹ��ʾ��     soft_spi_read_8bit_array(&soft_spi_obj, buf, 16);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_read_8bit_array (soft_spi_info_struct *soft_spi_obj, uint8 *data, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != data);
    while(len --)
    {
        *data ++ = soft_spi_8bit_data_handler(soft_spi_obj, 0);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڶ� 16bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     data            ���͵�����
// ���ز���     uint16          ���ض�ȡ�� 16bit ����
// ʹ��ʾ��     soft_spi_read_16bit(&soft_spi_obj);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
uint16 soft_spi_read_16bit (soft_spi_info_struct *soft_spi_obj)
{
    RT_ASSERT(NULL != soft_spi_obj);
    return soft_spi_16bit_data_handler(soft_spi_obj, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڶ� 16bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     *data           ���ݴ�Ż�����
// ����˵��     len             ����������
// ���ز���     void
// ʹ��ʾ��     soft_spi_read_16bit_array(&soft_spi_obj, buf, 16);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_read_16bit_array (soft_spi_info_struct *soft_spi_obj, uint16 *data, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != data);
    while(len --)
    {
        *data ++ = soft_spi_16bit_data_handler(soft_spi_obj, 0);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڴӴ������ļĴ����� 8bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     register_name   �Ĵ�����ַ
// ����˵��     data            ���͵�����
// ���ز���     uint8           ���ض�ȡ�� 8bit ����
// ʹ��ʾ��     soft_spi_read_8bit_register(&soft_spi_obj, 0x01, 0x01);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
uint8 soft_spi_read_8bit_register (soft_spi_info_struct *soft_spi_obj, const uint8 register_name)
{
    RT_ASSERT(NULL != soft_spi_obj);
    soft_spi_8bit_data_handler(soft_spi_obj, register_name);
    return soft_spi_8bit_data_handler(soft_spi_obj, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڴӴ������ļĴ����� 8bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     register_name   �Ĵ�����ַ
// ����˵��     *data           ���ݴ�Ż�����
// ����˵��     len             ����������
// ���ز���     void
// ʹ��ʾ��     soft_spi_read_8bit_registers(&soft_spi_obj, 0x01, buf, 16);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_read_8bit_registers (soft_spi_info_struct *soft_spi_obj, const uint8 register_name, uint8 *data, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != data);
    soft_spi_8bit_data_handler(soft_spi_obj, register_name);
    while(len --)
    {
        *data ++ = soft_spi_8bit_data_handler(soft_spi_obj, 0);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڴӴ������ļĴ����� 16bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     register_name   �Ĵ�����ַ
// ����˵��     data            ���͵�����
// ���ز���     uint16          ���ض�ȡ�� 16bit ����
// ʹ��ʾ��     soft_spi_read_16bit_register(&soft_spi_obj, 0x0101);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
uint16 soft_spi_read_16bit_register (soft_spi_info_struct *soft_spi_obj, const uint16 register_name)
{
    RT_ASSERT(NULL != soft_spi_obj);
    soft_spi_16bit_data_handler(soft_spi_obj, register_name);
    return soft_spi_16bit_data_handler(soft_spi_obj, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڴӴ������ļĴ����� 16bit ����
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     register_name   �Ĵ�����ַ
// ����˵��     *data           ���ݴ�Ż�����
// ����˵��     len             ����������
// ���ز���     void
// ʹ��ʾ��     soft_spi_read_16bit_registers(&soft_spi_obj, 0x0101, buf, 16);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_read_16bit_registers (soft_spi_info_struct *soft_spi_obj, const uint16 register_name, uint16 *data, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != data);
    soft_spi_16bit_data_handler(soft_spi_obj, register_name);
    while(len --)
    {
        *data ++ = soft_spi_16bit_data_handler(soft_spi_obj, 0);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI 8bit ���ݴ��� ���������������ͬʱ���е�
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     write_buffer    ���͵����ݻ�������ַ
// ����˵��     read_buffer     ��������ʱ���յ������ݵĴ洢��ַ(����Ҫ������ NULL)
// ����˵��     len             ���͵��ֽ���
// ���ز���     void
// ʹ��ʾ��     soft_spi_transfer_8bit(&soft_spi_obj, buf, buf, 1);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_transfer_8bit (soft_spi_info_struct *soft_spi_obj, const uint8 *write_buffer, uint8 *read_buffer, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != write_buffer);
    while(len --)
    {
        if(NULL != read_buffer)
        {
            *read_buffer = soft_spi_8bit_data_handler(soft_spi_obj, *write_buffer);
            write_buffer ++;
            read_buffer ++;
        }
        else
        {
            soft_spi_8bit_data_handler(soft_spi_obj, *write_buffer);
            write_buffer ++;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI 16bit ���ݴ��� ���������������ͬʱ���е�
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     write_buffer    ���͵����ݻ�������ַ
// ����˵��     read_buffer     ��������ʱ���յ������ݵĴ洢��ַ(����Ҫ������ NULL)
// ����˵��     len             ���͵��ֽ���
// ���ز���     void
// ʹ��ʾ��     soft_spi_transfer_16bit(&soft_spi_obj, buf, buf, 1);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_transfer_16bit (soft_spi_info_struct *soft_spi_obj, const uint16 *write_buffer, uint16 *read_buffer, uint32 len)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(NULL != write_buffer);
    while(len --)
    {
        if(NULL != read_buffer)
        {
            *read_buffer = soft_spi_16bit_data_handler(soft_spi_obj, *write_buffer);
            write_buffer ++;
            read_buffer ++;
        }
        else
        {
            soft_spi_16bit_data_handler(soft_spi_obj, *write_buffer);
            write_buffer ++;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ���� SPI �ӿڳ�ʼ��
// ����˵��     *soft_spi_obj   ���� SPI ָ����Ϣ��Žṹ���ָ��
// ����˵��     mode            SPI ģʽ ���� zf_driver_spi.h �� spi_mode_enum ö���嶨��
// ����˵��     delay           ���� SPI ��ʱ ����ʱ�Ӹߵ�ƽʱ�� Խ�� SPI ����Խ��
// ����˵��     sck_pin         ѡ�� SCK ���� ���� zf_driver_gpio.h �� gpio_pin_enum ö���嶨��
// ����˵��     mosi_pin        ѡ�� MOSI ���� ���� zf_driver_gpio.h �� gpio_pin_enum ö���嶨��
// ����˵��     miso_pin        ѡ�� MISO ���� �������Ҫ������� ���� SOFT_SPI_PIN_NULL
// ����˵��     cs_pin          ѡ�� CS ���� �������Ҫ������� ���� SOFT_SPI_PIN_NULL
// ���ز���     void
// ʹ��ʾ��     spi_init(SPI_1, 0, 1*1000*1000, A5, A7, A6, A4);
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
void soft_spi_init (soft_spi_info_struct *soft_spi_obj, uint8 mode, uint8 use_fast, uint32 delay, PIN_enum sck_pin, PIN_enum mosi_pin, uint32 miso_pin, uint32 cs_pin)
{
    RT_ASSERT(NULL != soft_spi_obj);
    RT_ASSERT(sck_pin != mosi_pin);
    RT_ASSERT(sck_pin != miso_pin);
    RT_ASSERT(sck_pin != cs_pin);
    RT_ASSERT(mosi_pin != miso_pin);
    RT_ASSERT(mosi_pin != cs_pin);
    RT_ASSERT((miso_pin != cs_pin) || (cs_pin == SOFT_SPI_PIN_NULL));

    RT_ASSERT(4 > mode);

    soft_spi_obj->config.mode = mode;
    soft_spi_obj->config.use_fast = use_fast;
    soft_spi_obj->delay = delay;

    soft_spi_obj->sck_pin = sck_pin;
    soft_spi_obj->mosi_pin = mosi_pin;
    if(use_fast)
    {
        if(0 == mode || 1 == mode)  fast_gpio_init(sck_pin, GPO, GPIO_LOW, FAST_GPO_PUSH_PULL);
        else                        fast_gpio_init(sck_pin, GPO, GPIO_HIGH, FAST_GPO_PUSH_PULL);
        fast_gpio_init(mosi_pin, GPO, GPIO_HIGH, FAST_GPO_PUSH_PULL);
    }
    else
    {
        if(0 == mode || 1 == mode)  gpio_init(sck_pin, GPO, GPIO_LOW, GPO_PUSH_PULL);
        else                        gpio_init(sck_pin, GPO, GPIO_HIGH, GPO_PUSH_PULL);
        gpio_init(mosi_pin, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    }

    if(SOFT_SPI_PIN_NULL == miso_pin)
    {
        soft_spi_obj->config.use_miso = 0;
    }
    else
    {
        soft_spi_obj->config.use_miso = 1;
        soft_spi_obj->miso_pin = (PIN_enum)miso_pin;
        if(use_fast)    fast_gpio_init(soft_spi_obj->miso_pin, GPI, GPIO_HIGH, FAST_GPI_PULL_UP);
        else            gpio_init(soft_spi_obj->miso_pin, GPI, GPIO_HIGH, GPI_PULL_UP);
    }
    if(SOFT_SPI_PIN_NULL == cs_pin)
    {
        soft_spi_obj->config.use_cs = 0;
    }
    else
    {
        soft_spi_obj->config.use_cs = 1;
        soft_spi_obj->cs_pin = (PIN_enum)cs_pin;
        if(use_fast)    fast_gpio_init(soft_spi_obj->cs_pin, GPO, GPIO_HIGH, FAST_GPO_PUSH_PULL);
        else            gpio_init(soft_spi_obj->cs_pin, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    }
}
