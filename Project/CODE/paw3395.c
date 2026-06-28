// ============================================================================
// DEPRECATED 2026-06-27: 本文件 (paw3395.c / paw3395.h) 已废弃, 仅保留未清理.
//   - 小车上不再安装 PAW3395 光流模块 (硬件移除).
//   - paw3395_thread_start 全项目无调用方, 整个文件运行时零参与.
//   - SPI3 引脚 (B0/B1/B2/B3) 跟 IMU2 (zf_device_imu963ra_b.h) 完全冲突, 见 .h banner.
//   - 真删除需同步动 Keil 工程文件 (.uvprojx CRLF/BOM/XML 顺序敏感), 暂留.
//   后续读源码者: 不要假设这里的函数会跑; 想做光流先重映射引脚.
// ============================================================================
#include "paw3395.h"
#include "zf_gpio.h"
#include "zf_systick.h"
#include "WIFI_SPI.h"
#include <rtthread.h>
#include "motion_model.h"

//==============================================================================
// 全局累积数据（供 main.c / display_demo.c 只读访问）
//==============================================================================
volatile int16_t paw_dx = 0;
volatile int16_t paw_dy = 0;
volatile float   paw_x_mm = 0.0f;
volatile float   paw_y_mm = 0.0f;
volatile uint8_t paw_raw_motion = 0;
volatile uint8_t paw_raw_observation = 0;
volatile int16_t paw_raw_dx = 0;
volatile int16_t paw_raw_dy = 0;
volatile uint32_t paw_raw_tick_ms = 0;
volatile uint32_t paw_raw_seq = 0;
volatile uint32_t paw_publish_tick_ms = 0;
volatile uint32_t paw_publish_seq = 0;

static uint8_t paw_init_success = 0;

//==============================================================================
// 静态内联: 精确us延时
//==============================================================================
static inline void delay_us(uint32_t us) {
    systick_delay_us(us);
}

//==============================================================================
// CS / SPI 基础操作
//==============================================================================
static void CS_Low(void)  { PAW3395_CS_LOW(); }
static void CS_High(void) { PAW3395_CS_HIGH(); }

static uint8_t SPI_SendReceive(uint8_t data) {
    uint8_t rx_data;
    spi_transfer_8bit(PAW3395_SPI, &data, &rx_data, 1);
    return rx_data;
}

//==============================================================================
// 读寄存器
//==============================================================================
static uint8_t read_register(uint8_t addr) {
    uint8_t temp;
    CS_Low();
    SPI_SendReceive(addr & 0x7F);
    delay_us(PAW3395_TIMINGS_SRAD);
    temp = SPI_SendReceive(0xFF);
    CS_High();
    return temp;
}

//==============================================================================
// 写寄存器
//==============================================================================
static void write_register(uint8_t addr, uint8_t value) {
    CS_Low();
    SPI_SendReceive(addr | 0x80);
    SPI_SendReceive(value);
    CS_High();
    delay_us(PAW3395_TIMINGS_SWW);
}

//==============================================================================
// Product ID 自检
//==============================================================================
static uint8_t PAW3395_SelfTest(void) {
    uint8_t pid = read_register(PAW3395_REG_PRODUCT_ID);
    rt_kprintf("[PAW3395] Product ID: 0x%02X", pid);
    if (pid == PAW3395_PRODUCT_ID_EXPECTED) {
        rt_kprintf(" - PAW3395 Detected!\n");
        return 1;
    } else {
        rt_kprintf(" - ERROR: Expected 0x%02X\n", PAW3395_PRODUCT_ID_EXPECTED);
        return 0;
    }
}

//==============================================================================
// 寄存器配置序列
//==============================================================================
static uint8_t Power_Up_Initializaton_Register_Setting(void) {
    write_register(0x7F, 0x07);
    write_register(0x40, 0x41);
    write_register(0x7F, 0x00);
    write_register(0x40, 0x80);

    write_register(0x7F, 0x0E);
    write_register(0x55, 0x0D);
    write_register(0x56, 0x1B);
    write_register(0x57, 0xE8);
    write_register(0x58, 0xD5);

    write_register(0x7F, 0x14);
    write_register(0x42, 0xBC);
    write_register(0x43, 0x74);
    write_register(0x4B, 0x20);
    write_register(0x4D, 0x00);
    write_register(0x53, 0x0E);

    write_register(0x7F, 0x05);
    write_register(0x44, 0x04);
    write_register(0x4D, 0x06);
    write_register(0x51, 0x40);
    write_register(0x53, 0x40);
    write_register(0x55, 0xCA);
    write_register(0x5A, 0xE8);
    write_register(0x5B, 0xEA);
    write_register(0x61, 0x31);
    write_register(0x62, 0x64);
    write_register(0x6D, 0xB8);
    write_register(0x6E, 0x0F);
    write_register(0x70, 0x02);
    write_register(0x4A, 0x2A);
    write_register(0x60, 0x26);

    write_register(0x7F, 0x06);
    write_register(0x6D, 0x70);
    write_register(0x6E, 0x60);
    write_register(0x6F, 0x04);
    write_register(0x53, 0x02);
    write_register(0x55, 0x11);
    write_register(0x7A, 0x01);
    write_register(0x7D, 0x51);

    write_register(0x7F, 0x07);
    write_register(0x41, 0x10);
    write_register(0x42, 0x32);
    write_register(0x43, 0x00);

    write_register(0x7F, 0x08);
    write_register(0x71, 0x4F);

    write_register(0x7F, 0x09);
    write_register(0x62, 0x1F);
    write_register(0x63, 0x1F);
    write_register(0x65, 0x03);
    write_register(0x66, 0x03);
    write_register(0x67, 0x1F);
    write_register(0x68, 0x1F);
    write_register(0x69, 0x03);
    write_register(0x6A, 0x03);
    write_register(0x6C, 0x1F);
    write_register(0x6D, 0x1F);
    write_register(0x51, 0x04);
    write_register(0x53, 0x20);
    write_register(0x54, 0x20);
    write_register(0x71, 0x0C);
    write_register(0x72, 0x07);
    write_register(0x73, 0x07);

    write_register(0x7F, 0x0A);
    write_register(0x4A, 0x14);
    write_register(0x4C, 0x14);
    write_register(0x55, 0x19);

    write_register(0x7F, 0x14);
    write_register(0x4B, 0x30);
    write_register(0x4C, 0x03);
    write_register(0x61, 0x0B);
    write_register(0x62, 0x0A);
    write_register(0x63, 0x02);

    write_register(0x7F, 0x15);
    write_register(0x4C, 0x02);
    write_register(0x56, 0x02);
    write_register(0x41, 0x91);
    write_register(0x4D, 0x0A);

    write_register(0x7F, 0x0C);
    write_register(0x4A, 0x10);
    write_register(0x4B, 0x0C);
    write_register(0x4C, 0x40);
    write_register(0x41, 0x25);
    write_register(0x55, 0x18);
    write_register(0x56, 0x14);
    write_register(0x49, 0x0A);
    write_register(0x42, 0x00);
    write_register(0x43, 0x2D);
    write_register(0x44, 0x0C);
    write_register(0x54, 0x1A);
    write_register(0x5A, 0x0D);
    write_register(0x5F, 0x1E);
    write_register(0x5B, 0x05);
    write_register(0x5E, 0x0F);

    write_register(0x7F, 0x0D);
    write_register(0x48, 0xDD);
    write_register(0x4F, 0x03);
    write_register(0x52, 0x49);
    write_register(0x51, 0x00);
    write_register(0x54, 0x5B);
    write_register(0x53, 0x00);
    write_register(0x56, 0x64);
    write_register(0x55, 0x00);
    write_register(0x58, 0xA5);
    write_register(0x57, 0x02);
    write_register(0x5A, 0x29);
    write_register(0x5B, 0x47);
    write_register(0x5C, 0x81);
    write_register(0x5D, 0x40);
    write_register(0x71, 0xDC);
    write_register(0x70, 0x07);
    write_register(0x73, 0x00);
    write_register(0x72, 0x08);
    write_register(0x75, 0xDC);
    write_register(0x74, 0x07);
    write_register(0x77, 0x00);
    write_register(0x76, 0x08);

    write_register(0x7F, 0x10);
    write_register(0x4C, 0xD0);

    write_register(0x7F, 0x00);
    write_register(0x42, 0x00);
    write_register(0x4C, 0x00);
    write_register(0x4F, PAW3395_DPI_REG_VALUE);
    write_register(0x4E, 0x00);
    write_register(0x52, PAW3395_DPI_REG_VALUE);
    write_register(0x51, 0x00);
    write_register(0x54, 0x54);
    write_register(0x5A, 0x00);
    write_register(0x5B, 0x00);
    write_register(0x77, 0x4F);
    write_register(0x47, 0x01);
    write_register(0x5B, 0x40);
    write_register(0x64, 0x60);
    write_register(0x65, 0x06);
    write_register(0x66, 0x13);
    write_register(0x67, 0x0F);
    write_register(0x78, 0x01);
    write_register(0x79, 0x9C);
    write_register(0x40, 0x00);
    write_register(0x55, 0x02);
    write_register(0x23, 0x70);
    write_register(0x22, 0x01);

    delay_us(1000);

    uint8_t read_tmp;
    int i;
    for (i = 0; i < 60; i++) {
        read_tmp = read_register(0x6C);
        if (read_tmp == 0x80)
            break;
        delay_us(1000);
    }

    if (i == 60) {
        rt_kprintf("[PAW3395] ERROR: Sensor not ready (reg 0x6C != 0x80)\n");
        write_register(0x7F, 0x14);
        write_register(0x6C, 0x00);
        write_register(0x7F, 0x00);
        return 0;
    }

    write_register(0x22, 0x00);
    write_register(0x55, 0x00);
    write_register(0x7F, 0x07);
    write_register(0x40, 0x40);
    write_register(0x7F, 0x00);

    return 1;
}

//==============================================================================
// PAW3395 初始化
//==============================================================================
uint8_t PAW3395_Init(void) {
    paw_init_success = 0; // 默认初始化失败
    fast_gpio_init(PAW3395_CS_PIN,      GPO, 1, FAST_GPIO_PIN_CONFIG);
    fast_gpio_init(PAW3395_NRESET_PIN, GPO, 1, FAST_GPIO_PIN_CONFIG);

    spi_init(PAW3395_SPI, SPI_MODE3, PAW3395_SPI_SPEED,
             PAW3395_SCK_PIN, PAW3395_MOSI_PIN, PAW3395_MISO_PIN, SPI_CS_NULL);

    PAW3395_CS_HIGH();
    PAW3395_RESET_HIGH();

    PAW3395_RESET_LOW();
    systick_delay_ms(1);
    PAW3395_RESET_HIGH();
    systick_delay_ms(50);

    CS_Low();
    delay_us(PAW3395_TIMINGS_NCS_SCLK);
    CS_High();
    delay_us(PAW3395_TIMINGS_NCS_SCLK);
    CS_Low();
    delay_us(PAW3395_TIMINGS_NCS_SCLK);

    write_register(PAW3395_REG_POWERUPRESET, PAW3395_POWERUPRESET_POWERON);
    systick_delay_ms(5);

    if (!Power_Up_Initializaton_Register_Setting()) {
        rt_kprintf("[PAW3395] Init Failed: Register Setting Error!\n");
        return 0;
    }

    CS_High();
    delay_us(PAW3395_TIMINGS_BEXIT);

    for (uint8_t reg_it = 0x02; reg_it <= 0x06; reg_it++) {
        read_register(reg_it);
        delay_us(PAW3395_TIMINGS_SRWSRR);
    }
    CS_High();
    delay_us(PAW3395_TIMINGS_BEXIT);

    if (!PAW3395_SelfTest()) {
        rt_kprintf("[PAW3395] Init Failed: Product ID Mismatch!\n");
        return 0;
    }

    PAW3395_Data_t first;
    PAW3395_MotionBurst(&first);

    rt_kprintf("[PAW3395] Init OK. DPI=%d, CPI=%d\n",
               (PAW3395_DPI_REG_VALUE + 1) * 50, (int)PAW3395_CPI_DEFAULT);
    paw_init_success = 1; // 标记初始化成功
    return 1;
}

//==============================================================================
// Burst读取运动数据
//==============================================================================
void PAW3395_MotionBurst(PAW3395_Data_t *data) {
    if (!data) return;

    uint8_t buffer[12] = {0};

    CS_Low();
    delay_us(PAW3395_TIMINGS_NCS_SCLK);

    SPI_SendReceive(PAW3395_REG_MotionBurst);
    delay_us(PAW3395_TIMINGS_SRAD);

    for (int i = 0; i < 12; i++) {
        buffer[i] = SPI_SendReceive(0x00);
    }

    CS_High();
    delay_us(PAW3395_TIMINGS_BEXIT);

    data->motion      = buffer[0];
    data->observation = buffer[1];
    data->delta_x     = (int16_t)((buffer[3] << 8) | buffer[2]);
    data->delta_y     = (int16_t)((buffer[5] << 8) | buffer[4]);
}

//==============================================================================
// 读取运动数据 (带运动有效性判断)
// 返回: 1=有有效运动数据, 0=无运动
//==============================================================================
uint8_t PAW3395_ReadMotion(PAW3395_Data_t *data) {
    PAW3395_MotionBurst(data);
    uint8_t has_motion = (data->motion & 0x80) ? 1 : 0;
    uint8_t has_delta   = (data->delta_x != 0 || data->delta_y != 0) ? 1 : 0;
    return has_motion & has_delta;
}

//==============================================================================
// 读取像素帧
//==============================================================================
void PAW3395_ReadPixelFrame(uint8_t *pFrame) {
    if (!pFrame) return;

    uint8_t reg_tmp;

    CS_Low();
    delay_us(PAW3395_TIMINGS_NCS_SCLK);

    write_register(0x7F, 0x00);
    write_register(0x40, 0x80);

    do {
        reg_tmp = read_register(PAW3395_REG_MOTION);
        delay_us(PAW3395_TIMINGS_SRWSRR);
    } while ((reg_tmp & ((1 << PAW3395_OP_MODE0) | (1 << PAW3395_OP_MODE1))) != 0);

    write_register(0x50, 0x01);
    write_register(0x55, 0x04);
    write_register(0x58, 0xFF);

    do {
        reg_tmp = read_register(0x59);
        delay_us(PAW3395_TIMINGS_SRWSRR);
    } while ((reg_tmp & ((1 << PAW3395_PG_FIRST) | (1 << PAW3395_PG_VALID)))
             != ((1 << PAW3395_PG_FIRST) | (1 << PAW3395_PG_VALID)));

    pFrame[35 * 2] = read_register(0x58);
    delay_us(PAW3395_TIMINGS_SRWSRR);

    for (uint8_t width = 0; width < 36; width++) {
        for (uint8_t height = 0; height < 36; height++) {
            if ((width == 0) && (height == 0))
                continue;
            do {
                reg_tmp = read_register(0x59);
                delay_us(PAW3395_TIMINGS_SRWSRR);
            } while (!((reg_tmp >> PAW3395_PG_VALID) & 0x01));
            pFrame[(height * 36 + (35 - width)) * 2] = read_register(0x58);
            delay_us(PAW3395_TIMINGS_SRWSRR);
        }
    }

    write_register(0x40, 0x00);
    write_register(0x50, 0x00);
    write_register(0x55, 0x00);

    CS_High();
    delay_us(PAW3395_TIMINGS_BEXIT);
}

//==============================================================================
// RT-Thread 线程（与 buzzer.c / motor_control.c 规范一致）
//==============================================================================
#define PAW_THREAD_STACK_SIZE  4096

static rt_thread_t paw_thread = RT_NULL;
ALIGN(RT_ALIGN_SIZE)
static char paw_thread_stack[PAW_THREAD_STACK_SIZE];

//==============================================================================
// 线程入口
//==============================================================================
static void paw3395_thread_entry(void *parameter) {
    (void)parameter;
    PAW3395_Data_t data;
    static uint32_t last_paw_tick = 0;

    rt_kprintf("[PAW3395] Thread started (20ms poll with EKF fusion)\n");

    while (1) {
        if (!paw_init_success) {
            rt_thread_mdelay(100);
            continue;
        }

        uint32_t current_tick = rt_tick_get();
        float dt_paw = (current_tick - last_paw_tick) * 0.001f;
        if (dt_paw <= 0) dt_paw = 0.02f;
        last_paw_tick = current_tick;

        PAW3395_MotionBurst(&data);
        paw_raw_motion = data.motion;
        paw_raw_observation = data.observation;
        paw_raw_dx = data.delta_x;
        paw_raw_dy = data.delta_y;
        paw_raw_tick_ms = current_tick;
        paw_raw_seq++;

        if ((data.motion & 0x80) && (data.delta_x != 0 || data.delta_y != 0)) {

            paw_dx = data.delta_x;
            paw_dy = data.delta_y;
            paw_publish_tick_ms = current_tick;
            paw_publish_seq++;

            paw_x_mm += (float)data.delta_x * PAW3395_MM_PER_COUNTX;
            paw_y_mm += (float)data.delta_y * PAW3395_MM_PER_COUNTY;

        }

        rt_thread_mdelay(20);
    }
}

//==============================================================================
// 启动线程（由 main.c 调用）
//==============================================================================
void paw3395_thread_start(void) {
    if (paw_thread != RT_NULL) {
        rt_kprintf("[PAW3395] Thread already running.\n");
        return;
    }

    paw_thread = rt_thread_create("paw3395",
                                  paw3395_thread_entry,
                                  RT_NULL,
                                  PAW_THREAD_STACK_SIZE,
                                  16,   // 优先级，与 omvmap/paw_rx 一致
                                  10);  // 时间片

    if (paw_thread != RT_NULL) {
        rt_thread_startup(paw_thread);
        rt_kprintf("[PAW3395] Thread created and started.\n");
    } else {
        rt_kprintf("[PAW3395] ERROR: Failed to create thread!\n");
    }
}

//==============================================================================
// 重置累积位置
//==============================================================================
void paw3395_reset_position(void) {
    paw_dx = 0;
    paw_dy = 0;
    paw_x_mm = 0.0f;
    paw_y_mm = 0.0f;
    paw_raw_motion = 0;
    paw_raw_observation = 0;
    paw_raw_dx = 0;
    paw_raw_dy = 0;
    paw_raw_tick_ms = 0;
    paw_raw_seq = 0;
    paw_publish_tick_ms = 0;
    paw_publish_seq = 0;
}
