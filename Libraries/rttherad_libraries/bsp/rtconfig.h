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
#define RT_CPUS_NR 1
#define RT_ALIGN_SIZE 4
#define RT_THREAD_PRIORITY_32
#define RT_THREAD_PRIORITY_MAX 32
#define RT_BACKTRACE_LEVEL_MAX_NR 32
#define RT_TICK_PER_SECOND 1000
#define RT_USING_OVERFLOW_CHECK
#define RT_USING_HOOK
#define RT_HOOK_USING_FUNC_PTR
#define RT_USING_IDLE_HOOK
#define RT_IDLE_HOOK_LIST_SIZE 4
#define IDLE_THREAD_STACK_SIZE 1024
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
#define RT_VER_NUM 0x50202

/* RT-Thread Components */

#define RT_USING_COMPONENTS_INIT
#define RT_USING_USER_MAIN
#define RT_MAIN_THREAD_STACK_SIZE 16384 // 2026-08-07 5.2.2 升级后实测: 求解器已移出 main 线程(独立 solver 线程 64KB), main() 峰值栈仅 ~1.6KB (list_thread), 96KB 是 v30 求解器递归(70KB)历史遗留 -> 16KB 留 10 倍余量, 释放 80KB DTCM 回默认堆
#define RT_MAIN_THREAD_PRIORITY 19

/* C++ features */

/* Command shell */

#define RT_USING_FINSH
#define FINSH_THREAD_NAME "tshell"
#define FINSH_USING_HISTORY
#define FINSH_HISTORY_LINES 5
#define FINSH_USING_SYMTAB
#define FINSH_USING_DESCRIPTION
#define FINSH_THREAD_PRIORITY 21
// 2026-08-07 5.2.2 升级后: tshell 48KB 是 v30 历史(tshell 跑求解器深递归, 函数已移除), sdbg 命令现为浅栈(实测峰值 ~0.5KB)。
// 固定 8KB: SDBG 开/关均够(16 倍余量), 避免双开关切换麻烦; 比赛仅需 maps.h SDBG_ENABLED=0
#define FINSH_THREAD_STACK_SIZE 8192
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
