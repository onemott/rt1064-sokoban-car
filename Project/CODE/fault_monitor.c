#include "fault_monitor.h"

#include "My_all_headfile.h"
#include <string.h>

#define SCB_CFSR_REG   (*(volatile uint32_t *)0xE000ED28u)
#define SCB_HFSR_REG   (*(volatile uint32_t *)0xE000ED2Cu)
#define SCB_SHCSR_REG  (*(volatile uint32_t *)0xE000ED24u)
#define SCB_MMFAR_REG  (*(volatile uint32_t *)0xE000ED34u)
#define SCB_BFAR_REG   (*(volatile uint32_t *)0xE000ED38u)

typedef struct
{
    uint32_t r0;
    uint32_t r1;
    uint32_t r2;
    uint32_t r3;
    uint32_t r12;
    uint32_t lr;
    uint32_t pc;
    uint32_t psr;
} fault_exception_stack_frame_t;

static volatile fault_monitor_snapshot_t g_fault_snapshot = {0};
static volatile uint32_t g_fault_last_breadcrumb = FAULT_BC_BOOT;
static char g_fault_last_tag[24] = "boot";

static void fault_monitor_copy_tag(char *dst, size_t dst_size, const char *src)
{
    if (dst_size == 0u)
    {
        return;
    }

    if (src == RT_NULL)
    {
        dst[0] = '\0';
        return;
    }

    rt_strncpy(dst, src, dst_size - 1u);
    dst[dst_size - 1u] = '\0';
}

static void fault_monitor_fill_common(uint32_t fault_type, const char *stage_tag)
{
    rt_thread_t self = rt_thread_self();

    g_fault_snapshot.magic = FAULT_MONITOR_MAGIC;
    g_fault_snapshot.fault_type = fault_type;
    g_fault_snapshot.breadcrumb = g_fault_last_breadcrumb;
    g_fault_snapshot.cfsr = SCB_CFSR_REG;
    g_fault_snapshot.hfsr = SCB_HFSR_REG;
    g_fault_snapshot.shcsr = SCB_SHCSR_REG;
    g_fault_snapshot.mmfar = SCB_MMFAR_REG;
    g_fault_snapshot.bfar = SCB_BFAR_REG;
    g_fault_snapshot.exc_return = 0u;
    g_fault_snapshot.r0 = 0u;
    g_fault_snapshot.r1 = 0u;
    g_fault_snapshot.r2 = 0u;
    g_fault_snapshot.r3 = 0u;
    g_fault_snapshot.r12 = 0u;
    g_fault_snapshot.lr = 0u;
    g_fault_snapshot.pc = 0u;
    g_fault_snapshot.psr = 0u;

    fault_monitor_copy_tag((char *)g_fault_snapshot.stage_tag,
                           sizeof(g_fault_snapshot.stage_tag),
                           stage_tag ? stage_tag : g_fault_last_tag);

    if (self != RT_NULL)
    {
        fault_monitor_copy_tag((char *)g_fault_snapshot.thread_name,
                               sizeof(g_fault_snapshot.thread_name),
                               self->name);
    }
    else
    {
        fault_monitor_copy_tag((char *)g_fault_snapshot.thread_name,
                               sizeof(g_fault_snapshot.thread_name),
                               "handler");
    }
}

void fault_monitor_mark(uint32_t breadcrumb, const char *stage_tag)
{
    g_fault_last_breadcrumb = breadcrumb;
    fault_monitor_copy_tag(g_fault_last_tag, sizeof(g_fault_last_tag), stage_tag);
}

const fault_monitor_snapshot_t *fault_monitor_get_snapshot(void)
{
    return (const fault_monitor_snapshot_t *)&g_fault_snapshot;
}

void fault_monitor_print_snapshot(const char *prefix)
{
    const char *tag = (prefix != RT_NULL) ? prefix : "[FAULT]";

    rt_kprintf("%s type=%u bc=0x%08X tag=%s thread=%s\r\n",
               tag,
               (unsigned int)g_fault_snapshot.fault_type,
               (unsigned int)g_fault_snapshot.breadcrumb,
               g_fault_snapshot.stage_tag,
               g_fault_snapshot.thread_name);
    rt_kprintf("%s CFSR=0x%08X HFSR=0x%08X SHCSR=0x%08X MMFAR=0x%08X BFAR=0x%08X\r\n",
               tag,
               (unsigned int)g_fault_snapshot.cfsr,
               (unsigned int)g_fault_snapshot.hfsr,
               (unsigned int)g_fault_snapshot.shcsr,
               (unsigned int)g_fault_snapshot.mmfar,
               (unsigned int)g_fault_snapshot.bfar);
    rt_kprintf("%s PC=0x%08X LR=0x%08X PSR=0x%08X R0=0x%08X R1=0x%08X R2=0x%08X R3=0x%08X R12=0x%08X EXC=0x%08X\r\n",
               tag,
               (unsigned int)g_fault_snapshot.pc,
               (unsigned int)g_fault_snapshot.lr,
               (unsigned int)g_fault_snapshot.psr,
               (unsigned int)g_fault_snapshot.r0,
               (unsigned int)g_fault_snapshot.r1,
               (unsigned int)g_fault_snapshot.r2,
               (unsigned int)g_fault_snapshot.r3,
               (unsigned int)g_fault_snapshot.r12,
               (unsigned int)g_fault_snapshot.exc_return);
}

rt_err_t fault_monitor_exception_hook(void *context)
{
    const fault_exception_stack_frame_t *frame = (const fault_exception_stack_frame_t *)context;

    fault_monitor_fill_common(FAULT_MONITOR_TYPE_HARD, RT_NULL);

    if (frame != RT_NULL)
    {
        g_fault_snapshot.r0 = frame->r0;
        g_fault_snapshot.r1 = frame->r1;
        g_fault_snapshot.r2 = frame->r2;
        g_fault_snapshot.r3 = frame->r3;
        g_fault_snapshot.r12 = frame->r12;
        g_fault_snapshot.lr = frame->lr;
        g_fault_snapshot.pc = frame->pc;
        g_fault_snapshot.psr = frame->psr;
    }

    rt_kprintf("[FAULT] hard fault captured before default handler.\r\n");
    fault_monitor_print_snapshot("[FAULT]");

    /* HardFault 兜底: 直 GPIO bitbang 蜂鸣 (绕过 RTOS, buzzer 线程可能已死)。
     * 不返回, 进入 while(1) 长鸣循环, 跟所有正常错误码区分。
     * 调用方应通过返回 -RT_ERROR 让 RTOS 走 default handler, 但 buzzer 兜底先进入永久警报。 */
    buzzer_hardfault_bitbang();
    return -RT_ERROR;  /* 不会到达, buzzer_hardfault_bitbang 已 while(1) */
}

void fault_monitor_capture_simple(uint32_t fault_type, const char *stage_tag)
{
    fault_monitor_fill_common(fault_type, stage_tag);
    rt_kprintf("[FAULT] synchronous fault handler entered.\r\n");
    fault_monitor_print_snapshot("[FAULT]");
}

void fault_monitor_halt(void)
{
    /* Halt 时也走 GPIO 长鸣兜底, 跟正常错误码区分。
     * 调用方多在 fault_monitor_capture_simple() 之后, 已打 snapshot。 */
    buzzer_hardfault_bitbang();
    while (1)
    {
    }
}

static int fault_monitor_init(void)
{
    fault_monitor_mark(FAULT_BC_BOOT, "boot");
    rt_hw_exception_install(fault_monitor_exception_hook);
    rt_kprintf("[FAULT] monitor installed.\r\n");
    return 0;
}
INIT_APP_EXPORT(fault_monitor_init);

static void fault_status(void)
{
    if (g_fault_snapshot.magic != FAULT_MONITOR_MAGIC)
    {
        rt_kprintf("[FAULT] no captured fault. last_bc=0x%08X tag=%s\r\n",
                   (unsigned int)g_fault_last_breadcrumb,
                   g_fault_last_tag);
        return;
    }

    fault_monitor_print_snapshot("[FAULT]");
}
MSH_CMD_EXPORT(fault_status, print latest captured fault snapshot);
