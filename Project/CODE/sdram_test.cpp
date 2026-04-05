
#include "common.h"
#include <rtthread.h>

// 1. 定义一个在 SDRAM 中的大数组变量
// 使用 common.h 中的 AT_SDRAM_SECTION 宏
AT_SDRAM_SECTION(char test_sdram_buffer[1024 * 1024]); // 1MB buffer

// 2. 定义一个在 SDRAM 中的函数
// common.h 中没有直接用于函数的 section 宏，但我们可以参考 AT_SDRAM_SECTION_INIT
// 或者直接使用编译器属性。
// 对于 ARMCC/Keil，代码段通常是 .text，我们可以自定义一个段名，然后在 scatter file 中放置该段
// 这里尝试使用 AT_SDRAM_SECTION_INIT (映射到 SDRAM_CACHE.init)
// 注意：这需要 Scatter File 支持 SDRAM_CACHE.init 段放到 SDRAM 执行区域
#if (defined(__CC_ARM) || defined(__ARMCC_VERSION))
__attribute__((section("SDRAM_CACHE_CODE"))) void test_sdram_func(void) {
    rt_kprintf("This function is running in SDRAM! Address: %p\n", test_sdram_func);
    
    // 写入测试
    for(int i=0; i<100; i++) {
        test_sdram_buffer[i] = (char)i;
    }
    rt_kprintf("SDRAM Write Test Done. Buffer Address: %p\n", test_sdram_buffer);
}
#else
void test_sdram_func(void) {
    rt_kprintf("Compiler not supported for section attribute test.\n");
}
#endif

// 3. MSH 命令用于验证
void sdram_check(void) {
    rt_kprintf("Checking SDRAM placement...\n");
    
    // 打印变量地址
    rt_kprintf("Variable 'test_sdram_buffer' address: %p\n", test_sdram_buffer);
    if ((uint32_t)test_sdram_buffer >= 0x80000000 && (uint32_t)test_sdram_buffer < 0x82000000) {
        rt_kprintf("[PASS] Variable is in SDRAM range.\n");
    } else {
        rt_kprintf("[FAIL] Variable is NOT in SDRAM range (0x80000000 - 0x82000000).\n");
        rt_kprintf("Please check your Linker Scatter File (.sct) and ensure 'SDRAM_CACHE' section is mapped to SDRAM.\n");
    }

    // 打印函数地址
    rt_kprintf("Function 'test_sdram_func' address: %p\n", test_sdram_func);
    if ((uint32_t)test_sdram_func >= 0x80000000 && (uint32_t)test_sdram_func < 0x82000000) {
        rt_kprintf("[PASS] Function is in SDRAM range.\n");
    } else {
        rt_kprintf("[WARN] Function is NOT in SDRAM range. (This requires 'SDRAM_CACHE_CODE' section in .sct)\n");
    }

    // 运行函数
    test_sdram_func();
}
MSH_CMD_EXPORT(sdram_check, Check if variables and functions are in SDRAM);
