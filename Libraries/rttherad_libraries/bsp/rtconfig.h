#ifndef RT_CONFIG_H__
#define RT_CONFIG_H__

/* Automatically generated file; DO NOT EDIT. */
/* RT-Thread Configuration */

/* RT-Thread Kernel */

/* ===== Master Debug Switch =====
 * 1 = all debug ON  (console, assertions, LOG_X macros, UART hardware)
 * 0 = all debug OFF (zero runtime overhead — compiled out completely)
 * To disable: change 1 to 0
 */
#define GLOBAL_DEBUG_ENABLE 1

#define RT_NAME_MAX 8
#define RT_ALIGN_SIZE 4	
#define RT_THREAD_PRIORITY_32
#define RT_THREAD_PRIORITY_MAX 32
#define RT_TICK_PER_SECOND 1000
#define RT_USING_OVERFLOW_CHECK
#define RT_USING_HOOK
#define RT_USING_IDLE_HOOK
#define RT_IDLE_HOOK_LIST_SIZE 4
#define IDLE_THREAD_STACK_SIZE 256
#if GLOBAL_DEBUG_ENABLE
#define RT_DEBUG
#define RT_DEBUG_COLOR
#endif

/* Inter-Thread communication */

#define RT_USING_SEMAPHORE
#define RT_USING_MUTEX
#define RT_USING_EVENT
#define RT_USING_MAILBOX
#define RT_USING_MESSAGEQUEUE

/* Memory Management */

#define RT_USING_MEMPOOL
#define RT_USING_MEMHEAP
#define RT_USING_MEMHEAP_AS_HEAP
#define RT_USING_HEAP

/* Kernel Device Object */

//#define RT_USING_DEVICE
#if GLOBAL_DEBUG_ENABLE
#define RT_USING_CONSOLE
#endif
#define RT_CONSOLEBUF_SIZE 128
#define RT_CONSOLE_DEVICE_NAME "uart1"
#define RT_VER_NUM 0x40001

/* RT-Thread Components */

#define RT_USING_COMPONENTS_INIT
#define RT_USING_USER_MAIN
#define RT_MAIN_THREAD_STACK_SIZE 98304 // v30.1-link-fix-retry: 16K 不够 v30_search_state_plan 7 步递归 (5 箱决赛 5 推 + 2 炸 = 7 步 * 10KB/层 = 70KB > 16K 栈溢出 HardFault); 16K -> 96K 装下 70KB 留 26KB 余量, scf Stack_Size 同步 0x4000 -> 0x18000
#define RT_MAIN_THREAD_PRIORITY 10

/* C++ features */

/* Command shell */

#define RT_USING_FINSH
#define FINSH_THREAD_NAME "tshell"
#define FINSH_USING_HISTORY
#define FINSH_HISTORY_LINES 5
#define FINSH_USING_SYMTAB
#define FINSH_USING_DESCRIPTION
#define FINSH_THREAD_PRIORITY 5	//9
#define FINSH_THREAD_STACK_SIZE 49152 // v30-tshell-stack-fix: 4K 不够 v30_search_state_plan 7 步真递归 (tshell 线程跑 sdbg_v30_*, 不在 main 线程), 4K -> 48K 装 7 步 49-56K 紧, push_candidates[10] 改 static 同步省 2.7K/层; B-紧 (.bss 余 ~5K)
#define FINSH_CMD_SIZE 80
#define FINSH_USING_MSH
#define FINSH_USING_MSH_DEFAULT
#define FINSH_USING_MSH_ONLY
#define FINSH_ARG_MAX 10

/* Device virtual file system */


/* Device Drivers */

#define RT_USING_DEVICE_IPC
#define RT_PIPE_BUFSZ 512
#define RT_USING_SERIAL
#define RT_SERIAL_RB_BUFSZ 64
#define RT_USING_CPUTIME
#define RT_USING_PIN

/* Using WiFi */


/* Using USB */


/* POSIX layer and C standard library */

#define RT_USING_LIBC

/* Network */

/* Socket abstraction layer */


/* light weight TCP/IP stack */


/* Modbus master and slave stack */


/* AT commands */


/* VBUS(Virtual Software BUS) */


/* Utilities */


/* RT-Thread online packages */

/* IoT - internet of things */


/* Wi-Fi */

/* Marvell WiFi */


/* Wiced WiFi */


/* IoT Cloud */


/* security packages */


/* language packages */


/* multimedia packages */


/* tools packages */


/* system packages */


/* peripheral libraries and drivers */


/* miscellaneous packages */


/* samples: kernel and components samples */


/* Hardware Drivers Config */

#define BSP_USING_4MFLASH
#define SOC_MIMXRT1064DVL6A

/* On-chip Peripheral Drivers */

#define BSP_USING_GPIO
#define BSP_USING_LPUART
#define BSP_USING_LPUART1

/* Onboard Peripheral Drivers */

/* Board extended module Drivers */


#endif
