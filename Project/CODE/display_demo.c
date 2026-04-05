#include "My_all_headfile.h"

// PAW3395 motion data shared with main.c
extern volatile int16_t paw_dx;
extern volatile int16_t paw_dy;
extern volatile float   paw_x_mm;
extern volatile float   paw_y_mm;

#define TOTAL_PAGES  13

uint16 page_id[TOTAL_PAGES];
uint16 label_id[10];
uint16 table_id[2];
uint16 meter_id[2];
uint16 clock_id;
uint16 progress_bar_id[4];
uint16 calendar_id;
uint16 waveform_id;
uint16 image_id;
uint16 container_id[3];

volatile uint32 system_ms_counter = 0;

int16 wave_value = 0;
int8 wave_direction = 1;
uint8 progress_value = 0;
int8 progress_dir = 1;

int8 display_image_tip = 0;
int current_page = 1;
int8 display_image_flag = 0;

void page_display_paw3395(void) {}
void page_display_basic_param(void) {}
void page_display_velocity(void) {}
void page_display_left_island_parameter(void) {}
void page_display_right_island_parameter(void) {}
void page_display_crossroad_parameter(void) {}
void page_display_sensors(void) {}
void page_display_image(void) {}
void page_display_track_translate_approach_box(void) {}

void init_page0_system_info(void)
{
    page_id[0] = ips200pro_page_create("系统信息");

    label_id[0] = ips200pro_label_create(0, 0, 220, 20);
    ips200pro_label_printf(label_id[0], "Angle: %.2f deg", current_angle);

    label_id[1] = ips200pro_label_create(0, 25, 220, 20);
    ips200pro_label_printf(label_id[1], "PosX: %.1f", current_position.x);

    label_id[2] = ips200pro_label_create(0, 50, 220, 20);
    ips200pro_label_printf(label_id[2], "PosY: %.1f", current_position.y);

    label_id[3] = ips200pro_label_create(0, 75, 220, 20);
    ips200pro_label_printf(label_id[3], "Wheel RPM:");

    label_id[4] = ips200pro_label_create(0, 100, 220, 20);
    ips200pro_label_printf(label_id[4], "LF:%.0f RF:%.0f", mecanum_wheel_speed_rpm[0], mecanum_wheel_speed_rpm[1]);

    label_id[5] = ips200pro_label_create(0, 125, 220, 20);
    ips200pro_label_printf(label_id[5], "LB:%.0f RB:%.0f", mecanum_wheel_speed_rpm[2], mecanum_wheel_speed_rpm[3]);

    // PAW3395 motion sensor labels
    label_id[6] = ips200pro_label_create(0, 150, 220, 20);
    ips200pro_label_printf(label_id[6], "PAW dX:%d  dY:%d", 0, 0);
    ips200pro_set_color(label_id[6], COLOR_FOREGROUND, RGB565_CYAN);

    label_id[7] = ips200pro_label_create(0, 175, 220, 20);
    ips200pro_label_printf(label_id[7], "PAW X:%.1fmm Y:%.1fmm", 0.0f, 0.0f);
    ips200pro_set_color(label_id[7], COLOR_FOREGROUND, RGB565_CYAN);

    for(uint8 i = 0; i < 8; i++)
    {
        ips200pro_set_color(label_id[i], COLOR_FOREGROUND, RGB565_WHITE);
        ips200pro_set_color(label_id[i], COLOR_BACKGROUND, COLOR_FOREGROUND);
    }
}

void init_page1_labels(void)
{
    page_id[1] = ips200pro_page_create("文本标签");
    
    label_id[0] = ips200pro_label_create(0, 0, 200, 30);
    ips200pro_label_printf(label_id[0], "Robot Control System");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(label_id[0], COLOR_BACKGROUND, RGB565_BLUE);
    
    label_id[1] = ips200pro_label_create(0, 40, 220, 60);
    ips200pro_label_printf(label_id[1], "Mode=%d\nSpeed=%.2f", 1, 100.5);
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[2] = ips200pro_label_create(0, 110, 220, 50);
    ips200pro_label_printf(label_id[2], "Seekfree Library\nRT1064 Demo");
    ips200pro_set_color(label_id[2], COLOR_FOREGROUND, RGB565_RED);
    ips200pro_set_font(label_id[2], FONT_SIZE_24);
    
    label_id[3] = ips200pro_label_create(0, 170, 100, 50);
    ips200pro_label_printf(label_id[3], "LABEL_5");
    ips200pro_label_mode(label_id[3], LABEL_SCROLL);
    ips200pro_set_color(label_id[3], COLOR_FOREGROUND, RGB565_YELLOW);
}

void init_page2_tables(void)
{
    page_id[2] = ips200pro_page_create("表格");
    
    table_id[0] = ips200pro_table_create(10, 0, 4, 4);
    
    ips200pro_table_cell_printf(table_id[0], 1, 1, "项目");
    ips200pro_table_cell_printf(table_id[0], 1, 2, "当前");
    ips200pro_table_cell_printf(table_id[0], 1, 3, "目标");
    ips200pro_table_cell_printf(table_id[0], 1, 4, "误差");
    
    ips200pro_table_cell_printf(table_id[0], 2, 1, "角度");
    ips200pro_table_cell_printf(table_id[0], 3, 1, "X位置");
    ips200pro_table_cell_printf(table_id[0], 4, 1, "Y位置");
    
    ips200pro_set_color(table_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(table_id[0], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(0x43, 0x4A, 0x61));
}

void init_page3_meters(void)
{
    page_id[3] = ips200pro_page_create("仪表");
    
    meter_id[0] = ips200pro_meter_create(20, 0, 100, METER_ANGLE);
    ips200pro_set_color(meter_id[0], COLOR_FOREGROUND, RGB565_BLACK);
    ips200pro_set_color(meter_id[0], COLOR_BACKGROUND, RGB565_WHITE);
    ips200pro_set_color(meter_id[0], COLOR_MRTER_INDICATOR, RGB565_RED);
    ips200pro_meter_set_value(meter_id[0], 0);
    
    meter_id[1] = ips200pro_meter_create(20, 110, 100, METER_SPEED);
    ips200pro_set_color(meter_id[1], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(meter_id[1], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(0x43, 0x4A, 0x61));
    ips200pro_set_color(meter_id[1], COLOR_MRTER_INDICATOR, RGB565_GREEN);
    ips200pro_meter_set_value(meter_id[1], 50);
}

void init_page4_clock_progress(void)
{
    page_id[4] = ips200pro_page_create("时钟+进度");
    
    ips200pro_set_time(12, 30, 0);
    
    clock_id = ips200pro_clock_create(20, 0, 100, CLOCK_ANALOG);
    ips200pro_set_color(clock_id, COLOR_FOREGROUND, RGB565_BLACK);
    ips200pro_set_color(clock_id, COLOR_BACKGROUND, RGB565_WHITE);
    ips200pro_set_color(clock_id, COLOR_CLOCK_HOUR, RGB565_BLUE);
    ips200pro_set_color(clock_id, COLOR_CLOCK_MINUTE, RGB565_GREEN);
    ips200pro_set_color(clock_id, COLOR_CLOCK_SECOND, RGB565_RED);
    
    progress_bar_id[0] = ips200pro_progress_bar_create(10, 115, 220, 20);
    ips200pro_set_color(progress_bar_id[0], COLOR_FOREGROUND, IPS200PRO_RGB888_TO_RGB565(100, 200, 100));
    ips200pro_set_color(progress_bar_id[0], COLOR_BACKGROUND, RGB565_WHITE);
    
    progress_bar_id[1] = ips200pro_progress_bar_create(10, 145, 220, 20);
    ips200pro_set_color(progress_bar_id[1], COLOR_FOREGROUND, IPS200PRO_RGB888_TO_RGB565(255, 150, 50));
    ips200pro_set_color(progress_bar_id[1], COLOR_BACKGROUND, RGB565_WHITE);
}

void init_page5_calendar_container(void)
{
    page_id[5] = ips200pro_page_create("日历+容器");
    
    calendar_id = ips200pro_calendar_create(20, 0, 200, 120);
    ips200pro_set_color(calendar_id, COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(calendar_id, COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(0x43, 0x4A, 0x61));
    
    ips200pro_calendar_display(2025, 3, IPS200PRO_CALENDAR_CHINESE);
    
    container_id[0] = ips200pro_container_create(10, 130, 100, 40);
    ips200pro_container_radius(container_id[0], 2, 10);
    ips200pro_set_color(container_id[0], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(100, 150, 200));
    ips200pro_set_color(container_id[0], COLOR_BORDER, RGB565_WHITE);
    
    container_id[1] = ips200pro_container_create(120, 130, 100, 40);
    ips200pro_container_radius(container_id[1], 2, 0);
    ips200pro_set_color(container_id[1], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(200, 100, 150));
    ips200pro_set_color(container_id[1], COLOR_BORDER, RGB565_WHITE);
}

void init_page6_waveform(void)
{
    page_id[6] = ips200pro_page_create("波形图");
    
    waveform_id = ips200pro_waveform_create(20, 0, 200, 200);
    ips200pro_set_color(waveform_id, COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(230, 230, 230));
    
    label_id[0] = ips200pro_label_create(0, 210, 220, 20);
    ips200pro_label_printf(label_id[0], "Speed Waveform");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_BLACK);
}

void init_page7_image(void)
{
    page_id[7] = ips200pro_page_create("图像控件");
    
    image_id = ips200pro_image_create(80, 10, 80, 60);
    ips200pro_set_color(image_id, COLOR_BORDER, RGB565_WHITE);
    
    label_id[0] = ips200pro_label_create(0, 80, 220, 20);
    ips200pro_label_printf(label_id[0], "Camera Image Area");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
}

void init_page8_drawing(void)
{
    page_id[8] = ips200pro_page_create("图像绘制");
    
    image_id = ips200pro_image_create(40, 0, 160, 120);
    ips200pro_set_color(image_id, COLOR_BORDER, RGB565_WHITE);
    
    label_id[0] = ips200pro_label_create(0, 130, 220, 20);
    ips200pro_label_printf(label_id[0], "Drawing Demo");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
}

void init_page9_info(void)
{
    page_id[9] = ips200pro_page_create("显示信息");
    
    label_id[0] = ips200pro_label_create(0, 0, 220, 30);
    ips200pro_label_printf(label_id[0], "Robot Status Display");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_CYAN);
    
    label_id[1] = ips200pro_label_create(0, 40, 220, 60);
    ips200pro_label_printf(label_id[1], "IPS200Pro\nRT-Thread Demo\nRT1064 Platform");
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_YELLOW);
}

void init_page10_system(void)
{
    page_id[10] = ips200pro_page_create("系统配置");
    
    label_id[0] = ips200pro_label_create(0, 0, 220, 20);
    ips200pro_label_printf(label_id[0], "IPS200PRO_CRC: %d", IPS200PRO_CRC_ENABLE);
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[1] = ips200pro_label_create(0, 25, 220, 20);
    ips200pro_label_printf(label_id[1], "SPI Speed: %d MHz", IPS200PRO_SPI_SPEED / 1000000);
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[2] = ips200pro_label_create(0, 50, 220, 20);
    ips200pro_label_printf(label_id[2], "WAIT_TIME: %d ms", IPS200PRO_WAIT_TIME);
    ips200pro_set_color(label_id[2], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[3] = ips200pro_label_create(0, 75, 220, 20);
    ips200pro_label_printf(label_id[3], "SPI Index: SPI_%d", IPS200PRO_SPI_INDEX + 1);
    ips200pro_set_color(label_id[3], COLOR_FOREGROUND, RGB565_WHITE);
}

void init_page11_settings(void)
{
    page_id[11] = ips200pro_page_create("配置参数");
    
    label_id[0] = ips200pro_label_create(0, 0, 220, 40);
    ips200pro_label_printf(label_id[0], "System Settings\nBacklight: 255");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    
    label_id[1] = ips200pro_label_create(0, 50, 220, 60);
    ips200pro_label_printf(label_id[1], "Config:\n- SPI: 10MHz\n- CRC: Off\n- Optimize: On");
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_CYAN);
}

void init_page12_summary(void)
{
    page_id[12] = ips200pro_page_create("综合信息");
    
    label_id[0] = ips200pro_label_create(0, 0, 220, 220);
    ips200pro_label_printf(label_id[0], 
        "Robot Control Demo\n\n"
        "Features:\n"
        "- 13 Pages Demo\n"
        "- LABEL, TABLE, METER\n"
        "- CLOCK, PROGRESS\n"
        "- CALENDAR, WAVEFORM\n"
        "- IMAGE, CONTAINER\n\n"
        "RT-Thread OS\n"
        "RT1064 MCU");
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(label_id[0], COLOR_BACKGROUND, IPS200PRO_RGB888_TO_RGB565(50, 50, 80));
}

void ips200pro_demo_init(void)
{
    ips200pro_init("IPS200Pro", IPS200PRO_TITLE_BOTTOM, 25);
    ips200pro_set_default_font(FONT_SIZE_16);
    ips200pro_set_direction(IPS200PRO_PORTRAIT);
    ips200pro_set_format(IPS200PRO_FORMAT_UTF8);
    ips200pro_set_optimize(1);
    
    for(uint8 i = 0; i < TOTAL_PAGES; i++)
    {
        ips200pro_set_color(page_id[i], COLOR_FOREGROUND, RGB565_WHITE);
    }
    
    init_page0_system_info();
    ips200pro_set_backlight(255);
}

void update_meter_values(void)
{
    static int16 meter_value[2] = {0, 50};
    static int8 meter_dir[2] = {1, -1};
    
    int16 target_angle = (int16)((AngleSetpoint - current_angle) * 10);
    if(target_angle > 180) target_angle -= 360;
    if(target_angle < -180) target_angle += 360;
    
    meter_value[0] += meter_dir[0] * 3;
    if(meter_value[0] >= 360) meter_dir[0] = -1;
    if(meter_value[0] <= 0) meter_dir[0] = 1;
    
    float total_speed = 0;
    for(uint8 i = 0; i < 4; i++) total_speed += fabs(mecanum_wheel_speed_rpm[i]);
    meter_value[1] += meter_dir[1] * 2;
    if(meter_value[1] >= 100) meter_dir[1] = -1;
    if(meter_value[1] <= 0) meter_dir[1] = 1;
    
    ips200pro_meter_set_value(meter_id[0], target_angle);
    ips200pro_meter_set_value(meter_id[1], (int16)(total_speed / 4));
}

void update_progress_bar(void)
{
    progress_value += progress_dir;
    if(progress_value >= 100) progress_dir = -1;
    else if(progress_value <= 0) progress_dir = 1;
    
    ips200pro_progress_bar_set_value(progress_bar_id[0], 0, progress_value);
    ips200pro_progress_bar_set_value(progress_bar_id[1], progress_value - 20, progress_value + 20);
}

void update_waveform(void)
{
    wave_value += wave_direction * 3;
    if(wave_value > 140) wave_direction = -1;
    else if(wave_value < 10) wave_direction = 1;
    
    uint16 value_temp = (uint16)(wave_value);
    ips200pro_waveform_add_value(waveform_id, 1, &value_temp, 1, RGB565_BLUE);
}

void update_page0_labels(void)
{
    ips200pro_label_printf(label_id[0], "Angle: %.2f deg", current_angle);
    ips200pro_label_printf(label_id[1], "PosX: %.1f", current_position.x);
	  ips200pro_label_printf(label_id[2], "PosY: %.1f", current_position.y);
    ips200pro_label_printf(label_id[4], "LF:%.1f RF:%.1f", mecanum_wheel_speed_rpm[0], mecanum_wheel_speed_rpm[1]);
    ips200pro_label_printf(label_id[5], "LB:%.1f RB:%.1f", mecanum_wheel_speed_rpm[2], mecanum_wheel_speed_rpm[3]);
    ips200pro_label_printf(label_id[6], "PAW dX:%d  dY:%d", paw_dx, paw_dy);
    ips200pro_label_printf(label_id[7], "PAW X:%.1fmm Y:%.1fmm", paw_x_mm, paw_y_mm);
}

void update_page2_tables(void)
{
    static uint8 update_count = 0;
    update_count++;
    
    ips200pro_table_cell_printf(table_id[0], 2, 2, "%.1f", current_angle);
    ips200pro_table_cell_printf(table_id[0], 2, 3, "%.1f", AngleSetpoint);
    ips200pro_table_cell_printf(table_id[0], 2, 4, "%.1f", AngleSetpoint - current_angle);
    
    ips200pro_table_cell_printf(table_id[0], 3, 2, "%.1f", current_position.x);
    ips200pro_table_cell_printf(table_id[0], 3, 3, "%.1f", 0.0f);
    ips200pro_table_cell_printf(table_id[0], 3, 4, "%.1f", -current_position.x);
    
    ips200pro_table_cell_printf(table_id[0], 4, 2, "%.1f", current_position.y);
    ips200pro_table_cell_printf(table_id[0], 4, 3, "%.1f", 0.0f);
    ips200pro_table_cell_printf(table_id[0], 4, 4, "%.1f", -current_position.y);
}

void display_thread_entry(void *arg)
{
    ips200pro_demo_init();
    while (1) {
				update_page0_labels();
        rt_thread_mdelay(50);
    }
}

void display_demo(void) 
{
    rt_thread_t display_thread = RT_NULL;
    display_thread = rt_thread_create("display", display_thread_entry, RT_NULL, 4096, 19, 20);
    if (display_thread != RT_NULL) {
        rt_thread_startup(display_thread);
    } else {
        rt_kprintf("create display thread failed!\n");
    }
}

void display_page_switch(int page)
{
    if(page >= 0 && page < TOTAL_PAGES)
    {
        ips200pro_page_switch(page_id[page], PAGE_ANIM_ON);
    }
}

MSH_CMD_EXPORT(display_demo, display demo);
MSH_CMD_EXPORT(display_page_switch, display_page_switch [0-12]);
/*
====================================================================================================
                          IPS200PRO 显示模板 - 添加新变量的方法
====================================================================================================

【步骤1】在文件顶部声明标签ID数组（根据需要扩展数量）
    uint16 label_id[10];  // 声明足够数量的标签ID

【步骤2】在初始化函数中创建标签
    void my_init(void)
    {
        // 创建页面
        page_id[0] = ips200pro_page_create("页面标题");
        
        // 创建标签 (x坐标, y坐标, 宽度, 高度)
        label_id[0] = ips200pro_label_create(0, 0, 220, 20);
        ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
        
        label_id[1] = ips200pro_label_create(0, 25, 220, 20);
        ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_GREEN);
        
        // ... 继续创建更多标签
    }

【步骤3】创建更新函数，定期刷新显示
    void my_update(void)
    {
        // printf能用的格式这里都能用！
        ips200pro_label_printf(label_id[0], "整数: %d", my_int);           // int
        ips200pro_label_printf(label_id[1], "浮点: %.2f", my_float);       // float
        ips200pro_label_printf(label_id[2], "多值: %.1f, %.1f", x, y);     // 多变量
        ips200pro_label_printf(label_id[3], "百分比: %d%%", percent);      // 显示%
        ips200pro_label_printf(label_id[4], "十六进制: 0x%02X", byte);    // 十六进制
        ips200pro_label_printf(label_id[5], "带符号: %+d", signed_val);    // 显示+号
    }

【步骤4】在显示线程中定期调用更新函数
    void display_thread_entry(void *arg)
    {
        my_init();
        ips200pro_page_switch(page_id[0], PAGE_ANIM_OFF);
        
        while (1) {
            my_update();
            rt_thread_mdelay(50);  // 50ms更新一次 = 20Hz刷新率
        }
    }

====================================================================================================
                                    常用颜色常量
====================================================================================================
    RGB565_RED      RGB565_GREEN    RGB565_BLUE     RGB565_WHITE
    RGB565_BLACK    RGB565_YELLOW   RGB565_CYAN     RGB565_MAGENTA
    
    自定义颜色: IPS200PRO_RGB888_TO_RGB565(r, g, b)
    例: IPS200PRO_RGB888_TO_RGB565(255, 128, 64)

====================================================================================================
                                    printf格式说明
====================================================================================================
    %d   - 整数           %u   - 无符号整数
    %f   - 浮点数         %.2f - 浮点(2位小数)
    %s   - 字符串         %%   - 显示百分号%
    %02X - 十六进制(补0)  %+d  - 带符号显示
    \n   - 换行

====================================================================================================
*/